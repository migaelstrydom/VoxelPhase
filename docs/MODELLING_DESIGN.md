# Modelling: shapes, sculptures and levels of detail

Status: steps 1–5 built 2026-12-04 (branch `modelling`). Since 2026-12-05
coarser levels come from a simplifier of our own (`crates/mesh_simplify`),
not from each shape: see "Levels come from the simplifier". Builds on levels
of detail by recipe (`docs/DETAIL_LEVELS.md`).

## Why

Every spawnable and creature builds its own meshes, its own way:

- **Spheres are made seven ways** in models: `geometry::sphere` (UV, and
  a "magic" variant), `icosphere`, `generate_geodesic`,
  `ellipsoid_rings`, `geometry::dome`, the bark's `dome`
  (`plants/bark.rs`), and `sculpt::Ellipsoid` over the UV sphere. Clay's `Lump::Ball` and two private `ball`s describe balls again
  as distance fields.
- **Two tube sweepers** (`geometry::tube`, `sculpt::Strand`), and rings
  made by hand besides (the force field's torus, the ferry fish's mouth,
  the play wheel's disc).
- **Two mesh types**: 40 functions return `(Vec<Vertex>, Vec<u32>)`, 94
  return `MeshPrimitive`. Mesh operations are spread over
  `model/parts.rs`, `model/slice.rs`, `sculpt/warp.rs`
  (`rebuild_normals`), `foliage/skin.rs` (`smooth_normals`) and
  `spawnables/shared/models.rs`; `append` is written out four times.
- **Small helpers copied**: `smoothstep` in 14 files, one-off hashes in
  about ten.
- **37 files make models with `Model::flat`** (about 14 of them runtime
  makers outside `app/`), each with its own caching
  (`OnceLock`), material remapping and post-processing, and none with
  levels of detail but the brazier, whose recipe is written by hand.

Spawnables are about to be built by many agents in parallel. Each will copy
whatever it finds nearest. The goal is that the nearest thing is always
right: **one obvious way to build a model, which gives levels of detail
without being asked, and tests that refuse the old ways.**

## Architecture

```text
  model/          what is drawn
    Mesh (vertices, indices + every operation on them)
    MeshPrimitive = a Mesh in a material
    Model, Look   fields private: made from a recipe, or named as runtime
    Detail, DetailLevel
        ▲
  shape/          geometry that makes itself at its finest
    trait Shape { mesh() -> Mesh, own_levels() -> Option<&dyn OwnLevels> }
    Ovoid · Sweep · Cylinder · Capsule · Dome · Lathe · Sheet   (round)
    Block · BevelledBox · Faceted · HullSolid                  (flat)
    Clay · ByDetail (the override: makes its own levels)
        ▲
  sculpture/      composition: shapes in slots, placed, tinted
    Sculpture ──sculpt()──▶ Sculpted (every level, against slots, cached)
         .model(ids, origin) ──▶ Model with its levels
         .looks(ids)          ──▶ a Look per part, with levels
         .rest_mesh(part, slot) ──▶ the finest Mesh, for a deformer
    Tint (colour only, read at a Spot): Mottle, Grime, Blush, …
        ▲
  app/spawnables, app/creatures   describe, never build
```

Data flows one way: a spawnable describes a `Sculpture`; the sculpture
meshes each shape at each detail, tints it, groups it by part and slot,
and hands back models, looks, or a deformer's rest mesh. Nothing below
`sculpture/` knows about spawnables, and nothing in a spawnable builds a
mesh by hand.

### What makes models, and the one door each comes through

| Kind | Examples | How it makes its model |
|---|---|---|
| Sculpted | every spawnable and creature look | `Sculpted::model` / `looks`: levels of detail |
| Runtime | cut and shattered pieces (`fracture`; a spawnable's `FaceMesher` sculpts its piece's `HullSolid`), rubble, flinders, terrain fragments, the meadow, foliage skins, creature shell debris, stilt dresses | `Model::single_level` / `Look::single_level`: no levels, named as such |
| Deformed | jaws, bulges, ripples, drapes, a trampoline's bed | rest mesh from `Sculpted::rest_mesh`; deformed each frame |
| Not models | terrain, water, particles, debug, `ProceduralMesh` | their own paths |

`Model`'s and `Look`'s fields become private, so the compiler, not a grep,
holds the door: a model is either sculpted or explicitly single-level. The
ratchet test then checks that no file making a look (under `app/` and
`creature/`) calls `single_level`, builds a `Mesh` from raw vertices or
uses an old maker, but the few that cut sculpted meshes into pieces.

### model/: one mesh type

`Mesh` is vertices and indices, with every operation on them (`append`,
`transformed`, `rebuild_normals`, `split_off`, `pieces`,
`euler_characteristic`). It replaces the `(Vec<Vertex>, Vec<u32>)` tuple
(45 functions, and `barrel`'s `MeshData` alias). `MeshPrimitive` is a
`Mesh` in a material, and dereferences to its mesh, so the operations and
the 1000-odd `.vertices`/`.indices` reads need no change.

`smoothstep` lives in `utils/math.rs`. Copies are replaced only where they
compute the same thing, so nothing tuned changes look. (Done: step 1.)

### shape/: geometry that makes its finest

```rust
pub trait Shape: Send + Sync {
    /// Its mesh, in its own frame, coloured as it was described: its finest,
    /// which a sculpture simplifies for its coarser levels.
    fn mesh(&self) -> Mesh;
    /// Roughly how far `point` lies outside it, if it can say: for shade
    /// where shapes meet.
    fn distance_outside(&self, point: Vector3<f32>) -> Option<f32> { None }
    /// Its own coarser meshes, if it makes them: the override.
    fn own_levels(&self) -> Option<&dyn OwnLevels> { None }
}

pub trait OwnLevels: Send + Sync {
    /// Its mesh at `detail`; never asked for coarser than `coarsest`.
    fn mesh_at(&self, detail: Detail) -> Mesh;
    fn coarsest(&self) -> Detail;
}
```

- **A shape is a description.** Its colour and grain are its own fields
  (`Clay::new(..).grain(0.0065)`, `Ellipsoid::new(..).colour(..)`); a
  material is never its business.
- **A shape makes only its finest.** Its counts (sides, rings, columns)
  and its grain are its finest's; its coarser levels are the sculpture's,
  simplified from that finest and measured there (see "Levels come from
  the simplifier" below).
- **`ByDetail`** is the override, and the only one: a closure from
  `Detail` to `Mesh`, with its coarsest (`own_levels`). Whatever reshapes
  geometry by detail goes here: a wall thickened at coarser grains (the
  brazier's bowl, skinned by `Clay::coarsened`), or something laid on
  another shape's surface, which is made in the same closure as its host
  so the two coarsen together (a scroll's figures on its sheet). It is
  for what the simplifier makes worse of, said beside it.
- **One of each.** `Ellipsoid` is geometry (a part's frame, a clay lump,
  a region); the `Ovoid` is an ellipsoid as a shape, coloured and bent by
  `Warp`s, and replaces the other sphere makers. `geometry::tube` and
  the old `Strand` become one `Sweep`, of which a ring is a closed path
  (`Sweep::closed`). `Faceted` is any convex solid by its corners and
  faces (the Platonic solids). A `Lathe` revolves a
  profile (the barrel), a `Sheet` is a parametric surface (the scroll), a
  `HullSolid` meshes a `ConvexHull` with seamed texture coordinates, so a
  look and its collider are made from the same data. A `Cylinder` may be
  `capped()`; a lathe's profile point given twice is a crease (a column's
  rim). `geometry/` keeps
  only what is not a mesh maker (the hull, the Platonic definitions).
- **The set is surveyed before the fan-out** (step 3 added caps and
  creases for it). A shape still missing is added by the agent that needs
  it, in a file of its own under `src/shape/` with a test of its mesh, and
  named in its report, so a port never stalls; duplicates are caught when
  the batches merge. It is never written into a maker file.

### sculpture/: composition that is a recipe for free

```rust
pub fn sculpture() -> Sculpture {
    Sculpture::new()
        .part(Part::new()
            .shape(casting(), BRONZE)
            .shape(bowl(), BRONZE)                 // a ByDetail
            .shape(Sweep::ring(lip, LIP_ROLL), BRONZE)
            .tint(BRONZE, Tarnish))
        .part(Part::new()
            .shape(coals(), CHARCOAL)
            .tint(CHARCOAL, Embers)
            .split(CHARCOAL, smouldering, EMBERS))
}

static SCULPTED: OnceLock<Sculpted> = OnceLock::new();
let sculpted = SCULPTED.get_or_init(|| sculpture().sculpt());
let model = sculpted.model(ids, centre_of_mass);   // Model with its levels
```

- **Slots, not materials.** Shapes go into slots (`Slot`, an index into
  the spawnable's material list); ids are given only at the end, with the
  origin the model is drawn about. Sculpting, the expensive part, runs
  once a run; a level load only remaps ids and offsets vertices. Its
  coarser levels are kept on disk between runs (`BAKED_ART.md`).
- **A sculpture makes every level.** (It replaced V1's `ModelRecipe`,
  now gone.) See "Levels come from the simplifier" below. Every level has
  the same parts and primitives by construction.
- **Tints only tint.** A `Tint` marks colour at a `Spot` (a vertex's
  position, normal and openness to the light), so one tint paints every
  level alike, and can never move a vertex. It is given the level's grain and fades marks
  finer than it, so fine speckle does not alias into a pop between
  levels. `ContactShade` and `shade_relief` capture the forms they shade
  by when they are made, so a tint needs nothing global.
- **Placing.** `.shape_at(shape, isometry, slot)`; a part has a
  `Transform` as a `ModelPart` does, for posed models.
- **Compounds.** `Sculpted::looks(ids)` gives a `Look` per part, in the
  part's own frame, with its levels; `PartLooks::drawn` assembles a model level by
  level. A piece cut at runtime is single-level, and the body it is on is
  drawn at its finest until it has come apart.
- **Deformers.** `Sculpted::rest_mesh(part, slot)` gives the finest mesh of
  a part's slot, for a `Jaw`, `Bulge`, `Ripple` or `Drape` to deform. In
  V1 deformed parts are drawn at their finest.

### Levels come from the simplifier

The first design had every shape make its own coarser meshes and bound how
far they strayed. Measured on the catalogue (2026-12-05), simplifying each
look's finest instead gave creatures a quarter to a tenth of the triangles
at their coarser levels, at the same or less deviation, and gave levels to
the thin walls (egg shells, bells, robes, fins) that had to stay at their
finest; turned shapes with regular rings (a barrel, a ball) stray about
twice as far at equal triangles, which on meshes that small costs nothing.

```text
  finest: every shape meshed, placed, shaded, tinted, split (as before)
  level n+1: each part's slots simplified together from level n, to a
             quarter of its triangles (the slot an attribute that weighs
             nothing, so a split's cut is a seam and stays closed)
             + the shapes that make their own levels, carved at n+1
             ──▶ measured against the finest: that is its deviation
  levels end when one keeps more than three quarters of the one before
```

- **The simplifier** (`crates/mesh_simplify`) is engine-free: positions,
  attributes and indices in, indices into the same vertices out. Edges
  collapse cheapest first by quadric error over positions and weighted
  attributes (colour and shade weigh; texture coordinates, normals and
  slot only mark seams). It keeps topology, seams, borders and facing,
  and leaves no triangle facing away from a corner's normal.
- **The override.** A shape whose `own_levels()` gives its own meshes
  (only `ByDetail`) is drawn at each level as it meshes itself there, joined to
  the simplified rest. It is for what the simplifier makes worse of, said
  beside it.
- **Deviation is measured**, at sculpt time, slot by slot: a slot against
  itself, since a gilt line smeared over the wall behind it is no distance
  from the wall.
- A part whose simplifying would lose a whole slot (a small patch cut out
  of a larger piece) keeps the level before.

### Tests every sculpture gets without writing them

Every maker file has one function, `pub(crate) fn sculptures() ->
Vec<(&'static str, Sculpture)>`, which `app/spawnables/catalogue.rs` and
`app/creatures/catalogue.rs` gather and `app/sculptures.rs` joins (the
maker modules are private). Step 3
writes all of these, stubs returning nothing for files not yet ported, so
that porting a file edits only that file. From the catalogue:

- **Deviation is measured again**: each slot of each part at each level must
  lie no farther from its finest than the deviation the sculpture measured for
  that level, and none may be empty.
- **Levels get cheaper**: each level has fewer triangles than the last.
- `visual_bench sculptures` draws every sculpture's levels side by side.

Sculpting every look takes seconds, so these run in their own suite
(`--features sculpture_scenarios`); the name check and the ratchet run
with the unit tests.

The **door test** fails if a file under `app/` or `creature/` says any of
the patterns only hand-building does (`single_level(`, `Mesh::new(`,
`Vertex {`, `cuboid_model(`, `generate_sphere`, ...: `HAND_BUILT` in
`app/sculptures.rs`), but for phrases that build nothing (`ALLOWED`: a
function returning a mesh) and the files that cut sculpted meshes into
pieces (`CUTTERS`: a creature's shell breaking into shards), each with
its reason. During the port a frozen allowlist held the files not yet
ported; step 5 removed it.

## Building a spawnable: the one way

This is what `src/app/spawnables/README.md` will say, replacing its
"Geometry and models" section:

1. **Describe the look** in the file's `fn sculpture(..) -> Sculpture`,
   from shapes in `crate::shape` and tints in `crate::sculpture`. If a
   shape you need is missing, stop and report it; do not write a mesh.
2. **Fill in the file's `sculptures()`** with every distinct look it can
   have (one entry per kind or variant). The catalogue tests and the
   `visual_bench sculptures` sheet then cover it.
3. **Cache it**: `OnceLock<Sculpted>` for a look that does not depend on
   level parameters; a `SculptCache` keyed by them otherwise.
4. **Get the model with `sculpted.model(ids, origin)`**, `.looks(ids)`
   for a compound, `.rest_mesh(part, slot)` for a deformer's rest
   mesh. The origin is the body's centre of mass from the ground point;
   never edit vertices after.
5. **Check**: `cargo test --profile quick --lib --features
   sculpture_scenarios app::sculptures`, and look at its levels in
   `visual_bench sculptures`.

Anything else (a vertex loop, a `(Vec<Vertex>, Vec<u32>)` function,
`single_level`) does not compile outside the runtime modules, or is
refused by the ratchet test.

## Steps

1. **Mesh operations and helpers into one place**: `MeshPrimitive`'s
   operations in `model/mesh.rs`, one `smoothstep`. (Done.) Then the
   `Mesh` type, `MeshPrimitive` as a mesh in a material.
2. **`shape/`**: the trait and the primitives above, each with a test
   of its declared deviation against its own mesh. Old generators stay
   until their callers move. (Done.)
3. **`sculpture/`**: `Sculpture`, `Sculpted` (model, looks, meshes),
   slots, tints, the catalogue with a stub in every maker file and its
   tests, `Model::single_level` with private fields, the ratchet,
   `visual_bench sculptures`, the README. The brazier is ported as the
   proof. Then a survey of every maker: any shape still missing lands
   here, before the fan-out. (Done.)
4. **Port the makers**, in batches listed by file, so no two agents
   share one: the spawnables, then the creatures (with `creature/shell`,
   `snap_trap`, `lobber`, `animation/stilts/dress`). `stilts/dress` is
   outside the ratchet's reach (`animation/` is mostly deformers) and is
   ported by name. Each port: the file
   leaves no hand-built mesh, its `sculptures()` is filled, its finest
   level looks as it did.
5. **Close the door**: empty the allowlist; the old generators go.
   (The allowlist is gone, 2026-12-04.)

Plants (bark with whole and snapped variants swapped at runtime, a
unique tree per seed, crowns) are not in step 4: they need variants per
part and their own crown reduction, and a tree per seed would build every
level per instance at load. They wait for their own design.

## Open

- Coarser levels for runtime pieces (fracture, cleave).
- Shapes whose whole extent is below a level's deviation could drop out.
- Level-load cost: sculpting every level adds about a seventh to a clay
  look's sculpting time (each step samples an eighth as much); measured
  per batch in step 4.
- Per-pass choice (probes coarsest, shadows by texel) and dithered
  transitions (`docs/DETAIL_LEVELS.md`).
