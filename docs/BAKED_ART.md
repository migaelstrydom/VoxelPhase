# Baked art: a tool makes it, the game loads it

Status: design, 2026-12-27, nothing built. Asked for: a separate tool builds
the spawnables' looks and colliders, and the game only loads what it built.

## Why

Every launch sculpts every look again. On the intro (release, M1 Pro):

| Stage | When measured | Time |
|---|---|---|
| Whole startup | 2026-12-22 | ~26 s |
| Sculpting looks, all cores | 2026-12-22 | 12 s |
| The levels' pop check, since added | 2026-12-24 | +3 s |
| Renderer and textures, mostly one core | 2026-12-22 | ~4 s |

Where the sculpting goes, from a probe on Armadillo (2026-12-26, `quick`,
the intro's 218 sculptures, seconds summed over threads; the machine was
busy and the timings include waiting on other threads, so read the shares):

| Stage of `Sculpture::sculpt` and what follows | Seconds | Share |
|---|---|---|
| Carve: mesh every shape at its finest, shade, tint | 82 | 25% |
| Measure and shade the coarser levels | 115 | 35% |
| Simplify | 39 | 12% |
| See whether a change of level shows (`seen`) | 48 | 15% |
| `SurfaceReducer` and `HullFitter` | 40 | 12% |

Two processes made all 218 bit-identical. The finest meshes come to 123 MB
and the coarser levels to 48 MB, uncompressed.

## Goals

1. Launching or restarting a level sculpts, simplifies and fits nothing
   that is already baked.
2. The shipped game carries baked art and none of the code that makes it.
3. Baking is a tool's work, run on its own, not a stage of loading.
4. Several worktrees and sessions can change art at once without meeting.
5. An edit to a level is still seen by pressing R.
6. Stale art is never drawn without a word.

Not goals: baking terrain; animation (a rig poses baked parts and always
has); meshes that change every frame (`ProceduralMesh`).

## Shape of it

```text
   level file ──▶ LevelObject ──▶ Spawnable
                                     │ recipes(): names and parameters only
             ┌───────────────────────┴───────────────────────┐
             ▼                                               ▼
   bake (tool)                                        game, tools
     Bake::bake(&recipe) ──▶ Baked ──▶ ArtStore ──▶ Artifacts::get(&recipe)
     shapes, sculpting, fitting        on disk               │
                                                     spawn(world, …) ──▶ entities
```

- A **recipe** is plain data: what a piece of art is told apart by. A jar's
  kind and height; an outcrop's form, seed, scale and stone. Today's
  `SculptCache` keys are nearly this already.
- **Baking** turns a recipe into its **baked** form: plain data too.
- **Spawning** may read the recipe, the baked form, and where the object
  stands. It may not ask a form module anything.

```rust
/// What a piece of art is made from. In the game and the tool.
pub trait Recipe: Serialize + Hash + Eq {
    /// Its name in the store, never reused for another kind of art.
    const NAME: &'static str;
    type Baked: Serialize + DeserializeOwned + Send + Sync;
}

/// How it is made. In the tool only.
pub trait Bake: Recipe {
    fn bake(&self) -> Self::Baked;
}
```

`Spawnable::sculpt_looks` becomes `Spawnable::recipes(&self) -> Vec<AnyRecipe>`:
everything `spawn` will ask for, and everything the object may make later in
play (a jar's sherds and chips). `AnyRecipe` is a name and serialized
parameters; the tool finds the baker in a table by name, and a test checks
that every recipe has one. Art no level names (the player, grenades, what a
creature throws) goes in one `ALWAYS` list.

### What belongs in a baked form

Geometry, and measurements taken off geometry. Not tuning: densities,
strengths, finishes and damping stay in `spawn`, so changing how something
plays bakes nothing.

Shared building blocks, all against slots rather than materials:

| Type | Is | Today |
|---|---|---|
| `SlotLook` | every level's meshes by part and slot, with deviations | the data half of `Sculpted`; `model`, `looks` and `rest_mesh` move with it |
| `Fitted`, `Wrapped` | hulls and their frames | as they are |
| `ConvexHull` | corners and faces; the rest is rebuilt by `ConvexHull::new` | as it is |
| `Division` | a held solid's corners, faces and tiles; its index is made on demand | as it is |

## Three worked cases

Chosen because each is hard in a different way.

### Jar: hulls, sherds and a measurement

```rust
struct JarRecipe { kind: JarKind, height_mm: i32 }

struct BakedJar {
    whole: SlotLook,
    hulls: Fitted,
    /// The wall broken along its cracks: each sherd's look about its hull's
    /// middle, the hull, and where that middle was in the jar.
    sherds: Vec<BakedPiece>,
    chips: Vec<SlotLook>,
    /// How far it leans when it comes to rest on its belly, radians.
    lean: f32,
}
```

- `JarDef::rotation` builds a `Wall` to ask for `lean`, which is a
  measurement, so it is baked.
- `rinds::husk` splits: wrapping and centring are baked; the body's origin
  and the surface are given at spawn, since the origin is only known once
  the colliders are on the body.
- Its painted bands are a texture, a recipe of their own by kind (phase 4).

### Outcrop: tiles, skins and bonds

```rust
struct OutcropRecipe { form: OutcropForm, seed: u32, scale_mm: i32, stone: StoneKey }

struct BakedOutcrop {
    parts: Vec<BakedPart>,
    division: Option<Division>,
    joints: Vec<BakedJoint>,
}

struct BakedPart {
    look: SlotLook,
    hull: ConvexHull,
    frame: Isometry3<f32>,
    /// Base, limb or glass; and whether it cleaves.
    hold: Hold,
    brittle: bool,
    /// The tile of the division it stands as.
    tile: Option<TileId>,
    /// For glass: the hull of the air in it, and how far it reaches.
    air: Option<(ConvexHull, Isometry3<f32>)>,
    reach: f32,
}

struct BakedJoint {
    a: usize, b: usize, at: Vector3<f32>, reach: f32,
    /// Between tiles, at a limb's root, or round glass.
    kind: JointKind,
    /// How much harder than two tiles of a shell's wall it holds.
    holds: f32,
}
```

- `Laid::out` is the bake, whole. `Laid` keeps `corners` only to find roots
  and what holds the glass, so they are not stored.
- `JointKind` and `holds` are baked, `TILE_STRENGTH` and `LIMB_STRENGTH` are
  not: strengths are tuned in play.
- `Skin::all` makes the skins from the division at load. If that proves
  slow, skins are baked too.
- The footings read the terrain and stay in `spawn`.
- The whole look is only cut up, never drawn, so it is not stored.

### Mussel: a rig measured off the model

```rust
struct MusselRecipe;

struct BakedMussel {
    look: SlotLook,
    marks: MusselMarks,
}

/// Points found on the sculpted shell.
struct MusselMarks {
    hinge: Vector3<f32>,
    adductor_root: Vector3<f32>,
    adductor_hold: Vector3<f32>,
    /// Where the lips have each leg.
    held: [Vector3<f32>; 2],
}
```

- `MusselDef::rig` marches rays at the shell's clay to place the hinge,
  muscle and legs. The points are baked; breath, lag and kick stay in code,
  and the rig is put together at spawn.
- Cracking (`creature::Shell`) deals out triangles of the drawn model and
  needs no art code.
- Creatures with deformers (the piper's cheeks, the ferry fish's mouth) ask
  for `rest_mesh`, which `SlotLook` has. The stilt walkers' `Dress` needs a
  baked form of its own.

## What cannot leave the game

**Pieces cut in play are sculpted in play.** When a stone, ice or glass
object breaks, its `FaceMesher::look` describes a sculpture of the piece and
calls `.sculpt()` on the spot (`stone/block.rs`, `ice/block.rs`,
`glass_sheet.rs`): finest mesh, simplifier, measuring and pop check. So the
simplifier cannot be dropped from the game as the code stands.

Proposed: a cut piece is drawn from its finest mesh alone
(`Look::single_level`). The game then keeps `shape/` and the tints those
pieces use, and loses the making of levels. It should also make a break
cheaper on the frame it happens. The cost is triangles, when a wall lies in
a hundred pieces far away; phase 0 measures it. If it is too many, the game
keeps the simplifier, a small crate already, without the pop check.

Also staying: `HullFitter::wrap` (rubble and tiles let go in play), the
cutters (`tiling`, `cleave`, `CarvedPieces`, which cut a look they are
given), foliage skins, and terrain.

## The store

```text
  <system cache dir>/VoxelPhase/art/
    blobs/<content hash>            one baked form
    index/<build>/<recipe hash>     names a blob
    memo/<input hash>               the tool's own: coarser levels, fits
  target/<profile>/art.build        the build the game beside it reads
```

- **A recipe's hash** is 128 bits of its name and serialized parameters.
  Lengths are whole millimetres, as in today's keys.
- **`<build>` is the hash of the bake tool's own executable.** Anything that
  could change what it makes (its code, a dependency, the compiler) changes
  the executable, so there is no list of source files to forget one from. It
  errs towards baking again.
- **Sharing.** Blobs are named by content and indexes by build, so sessions
  share what is equal and never see what differs. A file is written under a
  temporary name and renamed.
- **Clearing.** `bake --prune` removes what no bake or launch has used for
  30 days. It goes by age alone, since another session's art looks unused
  from here.
- **Not in the repository.** `~/Sync` is synced between machines.
- **Format.** Structure in a self-describing encoding with field names, so a
  mismatch between tool and game is an error and not garbage; meshes as raw
  little-endian arrays beside it.

### Baking again quickly

A changed executable starts an empty index, so every recipe is baked again.
To make that cheap the tool keeps a memo of the slow steps by their input:

- coarser levels, by the carved finest meshes (and the meshes of shapes that
  make their own levels), slots and part transforms;
- reduced surfaces and fits, by triangles, tolerance and limits.

An unchanged look then costs its carving, about a quarter. The memo's keys
also need the version of the code *after* carving, which is a list of source
files and so can be wrong. So the memo is only ever the tool's: `bake
--fresh` ignores it, `bake --verify` makes everything both ways and
compares, and art to ship is always baked fresh.

## Working with it

| Doing | What happens |
|---|---|
| `./play [level]` | builds the tool and the game, bakes what the level lacks, launches |
| Pressing R after editing a level | the game asks the store for every recipe; if any is missing it runs `bake` for that level and waits, then loads |
| Changing art code | `./play`: every look is carved again, only changed ones are simplified and fitted |
| Changing gameplay code | `./play`: if the tool's executable is unchanged, nothing |
| `cargo run` alone | loads the build named in `art.build`; if the tool's executable is not that build, says so |
| `cargo test` | bakes in memory, as tests sculpt today: no test depends on a store |
| Tools that open levels | as the game |
| Tools that judge art (`level_pops`, `visual_bench sculptures`) | bake in memory |
| Shipping | `bake --fresh --all --pack art.pack`; a missing recipe is an error, and there is no tool to run |

`Artifacts` is an ECS resource with two sources behind it: the store, and
baking in memory. `spawn` cannot tell them apart.

## Rocks and menhirs

Their weathering is read at their place in the world, height included, and
the height comes from the terrain, so their recipe would need the terrain.
Instead, read it at a point made from their seed. Their markings change;
levels place about 30 of them.

## Against it

- **It is a wide change.** About 120 files use shapes or sculptures, 57
  caches are keyed by parameters, and every one splits into recipe, bake and
  spawn.
- **More to go wrong between edit and screen:** a store, an index, a second
  program. Today `cargo run` is always right.
- **A cache is far smaller.** Keeping only the memo above, hooked into
  `Sculpture::sculpt` and the fitters, would save about three quarters of
  the sculpting for one new module and no change to any spawnable. It would
  still carve at every launch, ship all the art code, and miss on players'
  machines where `sin` rounds differently.

The cache is right if startup time is all that matters. Baking is right if
the game should ship without its workshop, load art identical everywhere,
and leave room for art too slow to make at launch. The memo is needed either
way, so building it first loses nothing.

## Order of work

0. **Measure**, on a quiet machine: carving's share, and which looks it goes
   on; a cut piece at one level, in triangles and in frame time; loading
   200 MB of blobs.
1. **The seam, and the three cases.** `Recipe`, `Bake`, `Artifacts`, the
   store, `bake`, `./play`; the jar, the outcrop and the mussel. Everything
   else sculpts as it does now.
   *Gate:* the three spawn the same bodies and bit-identical meshes as
   before, and no `spawn` reaches a form module. If one of them does not
   split cleanly, stop and think again.
2. **The memo**, with `--fresh` and `--verify`.
3. **The rest**, a family at a time; rocks and menhirs; cut pieces. Then a
   test, like the one in `app/sculptures.rs`, refuses art code reached from
   `spawn`.
4. **Textures**, as recipes that bake to images.
5. **Two crates**, so the game cannot link art code and art edits do not
   rebuild it; and the shipped pack.

## Open questions

1. Should the game run the tool when something is missing, or refuse and
   say what to run?
2. Is a content-named store worth it over one directory per worktree?
3. Do the crates come last, or first, so the compiler holds the line while
   120 files are ported?
