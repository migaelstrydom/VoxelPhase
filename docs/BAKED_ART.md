# Baked art: a tool makes it, the game loads it

Status: design, 2026-12-27, reviewed against the code the same day and
reordered since; nothing built. Asked for: a separate tool builds the
spawnables' looks and colliders, and the game only loads what it built.

In short: three stages, each worth having if the next is never built.

1. **The memo.** The slow steps after carving are kept on disk by their
   input. A tool fills it, the game reads it. No spawnable changes.
2. **The pack.** Whole looks and fits, kept by the key each already has. It
   ships with the game, which then carves nothing either.
3. **The split.** Every spawnable in recipe, bake and spawn, and the code
   that makes art out of the game's binary. A wide change, decided on what
   stages 1 and 2 leave.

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

The ~26 s was before terrain filled in parallel (8.4 s to 1.4 s), so it is
to be measured again before anything is judged by it.

Two processes made all 218 bit-identical. The finest meshes come to 123 MB
and the coarser levels to 48 MB, uncompressed.

## Goals

1. Launching a level simplifies and fits nothing already baked, and in the
   end carves nothing either. (Pressing R is already cheap: what a run has
   sculpted it keeps.)
2. The shipped game carries baked art, and as little as possible of the code
   that makes it.
3. Baking is a tool's work, run on its own, not a stage of loading.
4. Several worktrees and sessions can change art at once without meeting.
5. An edit to a level is still seen by pressing R.
6. Stale art is never drawn without a word.

Not goals: baking terrain; animation (a rig poses baked parts and always
has); meshes that change every frame (`ProceduralMesh`).

## Stage 1: the memo

```text
  Sculpture ─▶ carve finest ─▶ key ─▶ memo ─ there ──▶ coarser levels, deviations
                                        └─── not ────▶ simplify, measure, see
  triangles, tolerance, limits ─▶ key ─▶ memo ─▶ SurfaceReducer, HullFitter
```

- **Why it cannot go stale by an art edit:** the key is the carved meshes
  themselves (with slots, part transforms, and the meshes of shapes that
  make their own levels). A changed look has a changed key. Descriptions
  could not be hashed instead: `Sheet`, `Membrane`, `Strands`, `Trimmed`,
  `ByDetail`, every split and several tints hold closures.
- **What it still depends on** is the code after carving. The key includes a
  stamp of it: a hash of whole directories (`sculpture/`, `shape/`, `fit/`,
  `collision/`, `model/`, `geometry/`, `crates/mesh_simplify`), the vertex
  type and `Cargo.lock`. A small crate's own `build.rs` makes it, as the
  main one would compile every shader again. Whole directories err towards
  making again; `bake --verify` makes everything both ways and compares, in
  case something outside them matters.
- **Where:** the system's cache directory, shared by every worktree, since
  equal inputs have equal results. Not the repository: `~/Sync` is synced.
  A file is written under a temporary name and renamed. One that is missing,
  short or damaged is a miss.
- **Who fills it:** `bake [level]`, every level by default: it runs each
  level's `sculpt_looks`, then spawns its objects headless, as rocks and
  menhirs are sculpted as they spawn. The game only reads. On a miss it
  makes the look in memory, as today, and logs how many were not baked.
- **Clearing:** `bake --prune` removes what nothing has read for 30 days, by
  age alone: another session's art looks unused from here.
- **Tests** never read it, so none passes on kept work.

What is left at launch is carving, about a quarter of the sculpting.

## Stage 2: the pack

`bake --pack <file>` makes everything fresh, without the memo, and writes
each look and fit under a stable name and its cache's key. Most looks
already pass through one place, `MadeOnce::get_or_make`
(`sculpture/cache.rs`), which looks in the pack first; `Likeness`, the
`OnceLock` looks, rocks and menhirs are hooked in beside it.

- It skips carving, and gives every player the same art: the memo's keys
  would miss on a machine whose `sin` rounds differently.
- **It is for shipping.** Its keys do not see an art edit, so it is loaded
  only by a build carrying the same art stamp, compiled in, not read off a
  neighbouring file. In development the memo serves.
- **Keys must say all that a look is made from.** Some do not: a
  `StoneBlock`'s key rounds its corners to the millimetre while its closure
  sculpts the exact hull (`stone/block.rs`), and a house's gables likewise.
  Harmless within a run; in a pack two shapes could share an entry. Such
  keys take exact values.

## Stage 3: the split

```text
   level file ──▶ LevelObject ──▶ recipes: names and parameters only
             ┌───────────────────────┴───────────────────────┐
             ▼                                               ▼
   bake (tool)                                        game, tools
     Bake::bake(&recipe) ──▶ Baked ──▶ pack ──▶ Artifacts::get(&recipe)
     shapes, sculpting, fitting                              │
                                                     spawn(world, …) ──▶ entities
```

- A **recipe** is plain data: exactly what a piece of art is made from, in
  exact values, not rounded ones.
- **Baking** turns a recipe into its **baked** form: plain data too.
- **Spawning** may read the recipe, the baked form, and where the object
  stands. It may not ask a form module anything.

```rust
/// What a piece of art is made from.
pub trait Recipe: Serialize {
    /// Its name in the pack, never reused for another kind of art.
    const NAME: &'static str;
    type Baked: Serialize + DeserializeOwned + Send + Sync;
}

/// How it is made. In the tool only.
pub trait Bake: Recipe {
    fn bake(&self) -> Self::Baked;
}
```

`Artifacts` outlives a level: `restart_level` replaces the world, so it is
carried over with the renderer and the texture manager.

### The crates decide whether it works

The tool must turn a level into recipes. Today that goes through
`LevelObject::to_spawnable()`, a `Box<dyn Spawnable>` whose `spawn` drags in
physics and most of the game. A tool built on that is rebuilt by nearly
every gameplay edit, and the game's own tests could not bake without a
dependency cycle. So three crates, settled before anything is ported:

```text
  art_types   recipes, baked forms, LevelObject ──▶ recipes
     ▲    ▲
     │    └──────── workshop   shapes, sculpting, fitting, Bake; the tool
     └── game       spawn, play; its tests are given a baker from outside
```

`model`, `collision` and the vertex type sit under all three.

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
struct JarRecipe { kind: JarKind, height: f32 }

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
- Its painted bands are a texture, a recipe of their own by kind.

### Outcrop: tiles, skins and bonds

```rust
/// `stone` with the colour of its fresh breaks, which are cut into the looks.
struct OutcropRecipe { form: OutcropForm, seed: u32, scale: f32, stone: OutcropStone }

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
- The footings read the terrain and stay in `spawn`, which also asks
  `form.footprint()` and `SUNK`: both go with the form's type, not its
  design.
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
    /// How far it opens: the muscle is modelled as long as that makes it.
    gape: f32,
    hinge: Vector3<f32>,
    adductor_root: Vector3<f32>,
    adductor_hold: Vector3<f32>,
    /// Where the lips have each leg.
    held: [Vector3<f32>; 2],
}
```

- `MusselDef::rig` marches rays at the shell's clay to place the hinge,
  muscle and legs. The points are baked; breath, lag and kick stay in code,
  and the rig is put together at spawn. `GAPE` looks like tuning and is
  not: the muscle is modelled at the length it has with the shell open.
- Cracking (`creature::Shell`) deals out triangles of the drawn model and
  needs no art code.
- Creatures with deformers (the piper's cheeks, the ferry fish's mouth) ask
  for `rest_mesh`, which `SlotLook` has. The stilt walkers' `Dress` needs a
  baked form of its own.

### Harder still

- **The fountain** lays out blocks, bonds, carving and pipe in one `Design`,
  and `spawn_on` reads most of it: its baked form is that design, hulls and
  all.
- **The peeper** pairs each part with how it is worn, breathing included
  (`pieces()`). Split, there are two lists that must stay in one order, so
  parts are named and matched by name.
- **The ferry fish** samples its deck, wing roots and eyes from clay as it
  spawns: marks, as the mussel's.
- **Stone blocks** (arches, trilithons, drums) are weathered by where they
  stand in the world, and an outcrop with no seed takes one from where it
  stands. Nudge an arch and all its stones are new art. Their markings
  should be read in the object's own frame, from a seed.
- **Rocks and menhirs**, some 30 of them, also read the height of the
  terrain: the same cure. All of these change their markings once.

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
a hundred pieces far away; to be measured. If it is too many, the game
keeps the simplifier, a small crate already, without the pop check.

Also staying: `HullFitter::wrap` (rubble and tiles let go in play), the
cutters (`tiling`, `cleave`, `CarvedPieces`, which cut a look they are
given), foliage skins, and terrain.

## Working with it

| Doing | Stage 1 on | Stage 3 |
|---|---|---|
| Changing art | sculpted at launch until `bake` is run | built by the tool before launch |
| Changing gameplay | nothing, unless in a directory the stamp covers (`collision/`, `model/`): then all until `bake` | nothing, unless under all three crates |
| Pressing R after editing a level | a new look is made in memory | the game keeps the present room and says what to run, or runs it |
| `cargo run` alone | always right | refuses art with another stamp, and says so |
| Tests | sculpt fresh | bake in memory |
| Shipping | `bake --pack` | the same; a missing recipe is an error |

## Is stage 3 worth it?

For it: the shipped game has no workshop in it; art edits do not rebuild the
game; form and play cannot be tangled; there is room for art too slow to
make at launch.

Against it: about 120 files use shapes or sculptures and 57 caches are keyed
by parameters, each to be split in three; a crate graph to settle first; and
`cargo run`, always right today, comes to depend on a second program. It
does not empty the game of art code either: see above.

It gains little startup time over stage 2. It is a choice about how the
project is built, not about speed.

## Order of work

1. **Measure** on a quiet machine: startup by stage, and carving's share and
   which looks it goes on.
2. **The memo**, with `bake`, `--verify` and `--prune`.
   *Gate:* every level's looks are bit-identical with and without it.
3. **Measure again**, and with the owner decide on the rest.
4. **The pack**, when there is a build to share.
5. **The split**, if wanted: the three crates; then the jar, the outcrop and
   the mussel. *Gate:* the same bodies and meshes as before, and no `spawn`
   reaches a form module; if one does not split cleanly, stop and think
   again. Then the rest a family at a time, the cut pieces, and textures as
   recipes that bake to images.

## Open questions

1. Should the game also save what it had to make on a miss? It is work
   already done, but then a launch writes the memo as well as the tool.
2. In stage 3, should the game run the tool when something is missing, or
   refuse and say what to run?
