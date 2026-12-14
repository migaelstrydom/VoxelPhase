# Breakable Solids: What Collides Is What Is Drawn

One pipeline for everything that collides as a sculpted or carved solid, and
for everything that breaks into physics pieces: terrain, outcrops, blocks,
glass, plants, creature shells. It decides what collides for a solid, how the
solid comes apart, and what becomes of each piece. What collides is measured
against what is drawn, both ways, for every kind of collider.

Status: design, not started.

---

## The problem

### Inventory: every collision path today

For each path: what is drawn, what collides, and where the two part. "Seen"
means the mechanism is in the source. "To measure" means a hypothesis that
phase 0 confirms or drops. Paths beginning `outcrop/`, `blocks/`, `ice/` and
`glass_sheet.rs` are under `src/app/spawnables/`.

| # | Path | Drawn | Collides | Where they part |
|---|---|---|---|---|
| 1 | Terrain, standing | Marching-cubes triangles per chunk (`src/terrain/render_cache.rs:61`); the vertex shader moves nothing (`shader/triangle.vert:39`) | The same triangles from the same octrees (`src/terrain/world.rs:806`), through `seam_filter` and a routine per shape | The triangles are identical, so every miss is downstream of them: T1–T8 below. To measure |
| 2 | Terrain cut loose (boulders) | The fragment's own marching-cubes mesh (`src/terrain/fragment_mesh.rs:10`) | At most 16 lattice-aligned 26-sided bricks, each stood in 0.1 voxel (`src/rubble/brick_shaper.rs:5`, `:108-110`) | A brick may hold 1.3 times its solid (`:109`), a volume test. Only enclosed air is tested, at samples (`:453`). Every error is in voxels, and a voxel is 0.125 to 1 m (`levels/test_arena.level.ron:16`, `:441`). Seen; size to measure |
| 3 | Outcrop, hollow base (tiles) | Clay skin cut at 3 cm × scale (`src/app/spawnables/outcrop/form.rs:33`) | One hull per tile (`outcrop/shell.rs`) | Tiles split while a hull holds over 1.4 times its stone (`shell.rs:38`, `:167`), so a tile spanning an opening passes if the rest of it is full. Points are parted by a plane and never checked for connection (`shell.rs:176`): two lumps, one body. Sample spacing scales with the object (`shell.rs:36`): 17.5 cm on the scale-3.5 dome. The inner face is concave, so every hull chords across it. Seen (two of the snapshots) |
| 4 | Outcrop, solid base | Clay with 5 cm × scale of relief (`form.rs:40`) | One hull of the masses' ellipsoid caps (`form.rs:321`) | The hull knows neither the relief nor the hollows where masses blend. Seen |
| 5 | Outcrop limbs | Clay limbs that taper, swell and flare | A cone hull from authored radii (`form.rs:552`); rods of one radius per span, ends rounded (`form.rs:624`, `:698`) | Picked by hand, never compared with the stone. Seen (snapshot) |
| 6 | Blocks | A bevelled or rounded box (`blocks/faced.rs:6`, `blocks/coral/head.rs:7`, `blocks/flesh/block.rs:8`) | The full box (`ashlar/block.rs:141`, `timber/block.rs:130`, `coral/head.rs:153`, `flesh/block.rs:200`) | A stated bargain (`src/collision/hull_bevel.rs:25`). The collider's edge stands bevel/√2 outside a chamfer. Ice bevels 14% of its least half-extent (`ice/block.rs:73`): about 5 cm on a 1 m block, if the bevel is the width taken off each face. Seen; size to measure |
| 7 | Cleaved wedges | The hull, chamfered (`ice/block.rs:379`) | The hull, cut exactly by planes (`src/collision/hull_split.rs`) | As row 6, on every cut edge too. Seen |
| 8 | Glass panes, shards | The pane's polygon, extruded | A box or prism of that polygon (`glass_sheet.rs:236`, `:340`; `src/glass/pane.rs:239`) | None expected for flat glass. To confirm |
| 9 | Creature shells | The shell's triangles, dealt to seeds (`src/creature/shell.rs:7`) | A box per shard at 0.75 of its span, at least 8 mm thick (`shell.rs:45`, `:53`); a dome as a 12 × 4 hull (`:56`) | A box round a curved shard is proud at its middle and sunk at its corners. Seen; size to measure |
| 10 | Plants | Sculpted limbs that taper and flare into roots | One capsule per limb, one radius, lengthened by a radius (`src/plants/limbs.rs:67`) | Proud at the thin end, sunk at the thick one. Leaves do not collide, by design (`docs/FOLIAGE.md`). Seen; size to measure |
| 11 | Movers (player, creatures) | An animated figure | A capsule, declared not to be the look | Out of scope, but it is in every measurement taken with the player. At radius 0.25 m (`src/character/config.rs:149`), on a slope θ the ground under the capsule's axis is r(1/cos θ − 1) below it: 3.9 cm at 30°, 10 cm at 45°. At a brink it stands with its centre up to r past the edge |

**Terrain's hypotheses.** The mesh path collides with the drawn triangles and
gameplay still shows it failing, so the fault is after the triangles.

- **T1, margin.** Contacts begin 2 cm out (`src/physics/world.rs:185`). A
  contact inside the margin gets depth 0 and only its velocity corrected
  (`src/collision/contact.rs:93`), so a body arriving slowly may be stopped
  short. Up to 5 mm of overlap is left alone
  (`src/physics/solver/position_correction.rs:55`). *Signature:* a gap of 0 to
  2 cm on flat ground for any shape, larger at lower approach speed.
- **T2, four points per collider.** A collider gets one manifold of at most
  four points against everything static it touches
  (`src/physics/narrowphase/static_contacts.rs:30`,
  `src/collision/mesh/gjk_patch.rs:3`). *Signature:* sunk, growing with the
  collider's size on uneven ground.
- **T3, a box meets one face.** `obb_patch` builds its manifold on the deepest
  face, plus creases (`src/collision/mesh/obb_patch.rs:8`). *Signature:* a box
  sunk into the second slope of a hollow.
- **T4, a capsule is three samples.** Both ends and one point of the shaft per
  face (`src/collision/mesh/capsule_patch.rs:3`). *Signature:* a lying capsule
  sunk on a ridge between samples.
- **T5, shallow creases are not edges.** Neighbours within 11.5° are one seam
  (`src/collision/mesh/seam_filter.rs:28`), merged into a quad within 1 mm
  (`:40`). That constant's own comment records a 10 cm error of this class.
  *Signature:* errors at gentle folds and crater lips.
- **T6, faces behind the centre.** `solid_side` keeps or drops a face the
  shape's centre has crossed, by rule (`src/collision/mesh/solid_side.rs:4`).
  *Signature:* a wrong push, or none, at fins and cusps thinner than the shape.
- **T7, segment joins.** Adjacency is per segment
  (`src/terrain/world.rs:814`); an edge on a join has no neighbour and counts
  as a boundary (`src/collision/mesh_patch.rs:20`). *Signature:* snags along
  joins on flat ground.
- **T8, not collision at all.** Shading moves the apparent surface without
  moving a triangle: relief carried in a texture's alpha
  (`shader/relief.glsl:1`), gradient normals rounding a crease. And row 11.
  *Signature:* probes agree with the triangles and only the player disagrees.

The source does not rank these. Phase 0 does.

### What the inventory says

1. **Every hull path fails the same way.** It decides by volume (1.4, 1.3) or
   by hand, never by distance to the drawn surface.
2. **The mesh path has the right shape and still fails.** A gauge that only
   compares shapes cannot see that. The gauge needs a second view: what the
   engine does with the collider.
3. **Hulls cannot fit a large concave face.** A hull chords across it, so a
   hull of width w on a face of radius R stands proud by w²/8R, and
   w ≤ √(8·R·tolerance). The scale-3.5 dome's inner face has R ≈ 4.2 m: tiles
   of at most 0.8 m at 2 cm. That is on the order of a hundred hulls for the
   inner face alone, and the lumps on the outer face dimple it at radii near
   1 m, which asks for 0.4 m tiles there. A hull budget and a 2 cm tolerance
   cannot both hold on big hollow stone.

### Fracture today

Compounds share one runtime structure (`PartGraph`), but pieces are made six
ways: hand-built boxes, outcrop tiles, `cleave`'s wedges, glass's craze
cells, creature shells' boxes, and terrain's bricks. What becomes of a small
piece is decided four ways: flinders, glass shards, `DebrisBudget` and
`src/rubble/`. Release is decided by bond loads for compounds and by a flood
through the lattice for terrain. None of this is worth preserving as it is.

## Goals

1. **Fit, measured.** Every collider, of whatever kind, is held to one
   two-sided gauge against the drawn surface:
   - *proud*: no collider more than `proud` outside what is drawn (standing
     on air);
   - *sunk*: no drawn surface more than `sunk` outside its collider
     (clipping).
2. **Clean pieces.** Every piece is one connected lump of a few convex hulls
   with no slivers. Bonded hulls do not overlap.
3. **Bounded cost.** Budgets for colliders per body, bodies per break and
   loose bodies in the world. Collider count is a trade against tolerance,
   reported and never silent.
4. **Chipping.** A big solid loses material locally, a hit at a time, and
   what is left stands or falls by what still holds it.
5. **One pipeline.** A new breakable thing declares a solid, a cutter and its
   materials. It writes no collider code.
6. **Narrow components.** Each stage knows as little as possible about what
   it works on and can be replaced alone.

Not goals: water; plastic deformation; a mover's own collider (row 11);
preserving any current breakage behaviour.

## Decisions

1. **One reference, one gauge, two views.** The reference is the drawn
   surface. The gauge measures any collider against it, as a shape (at build
   time) and as the engine treats it (probes in a physics world).
2. **What stands collides as its drawn triangles. What moves collides as
   hulls.** A solid held rigidly to the world is served to physics as static
   geometry, the way terrain is. Only pieces that move get hulls, and a
   moving piece is small or is a group of small cells, so its chords are
   short. This removes the conflict in point 3 above instead of budgeting
   for it.
3. **Fracture cells are not colliders.** A cutter decides how a solid comes
   apart. A fitter decides what collides for each cell. Tightening a
   tolerance never changes how a thing breaks.
4. **The leaf bond graph is the truth.** Bonds exist between the finest
   cells only. What is lodged in the world is a cover of that graph by the
   coarsest nodes that fit, recomputed when the graph changes. Nothing
   decides to "refine".
5. **One release law for bonded things:** a bond gives way when it cannot
   carry the impulse that would keep its two sides moving together. Blasts
   and blows are the same quantity. The terrain field has no bonds until it
   is cut, so its carve stays its own release owner; it is the one exception.
6. **One back half.** Whatever comes loose, from a compound or from the
   ground, is grouped to the budget, graded, and admitted by one set of
   components.
7. **Cut when it is cheap.** A solid that must be sampled is cut ahead. A
   convex polytope is cut at the blow, in microseconds. Terrain is cut at the
   carve. The same cutter trait serves all three.

---

## Architecture

### Data flow

```text
 BUILD (pure: no ECS, no physics world; cached by design key)
 ─────────────────────────────────────────────────────────────────────────────
  Solid ──▶ Region ──▶ TreeBuilder ─── Cutter.divide(region, strike?) ───┐
  (inside,   (one       (owns the loop,        │ Division               │
   seams)     lump)      cell limits)          ▼                        │
                              ▲         Region.divided ──▶ children, ───┘
                              │                            each one lump
                              ▼
                          CutTree: cells, leaf contacts (area, centre, normal)
                              │
  Look ──▶ Skinner ───────────┼──▶ leaf looks: skin + a cap per leaf contact,
                              │    per level of detail
  Drawn ◀── Look              ▼
    │                     Fitter.fit(cell, drawn, tolerance) ──▶ shapes + Fit
    └──────▶ gauge ◀──────────┘         (hulls for pieces that move)
                              ▼
                       BreakableDesign { tree, fitted, looks, stuff }

 LODGE (spawn)
 ─────────────────────────────────────────────────────────────────────────────
  BreakableDesign + BreakProfile + Placement
        │
        ├─ held rigidly to the world ──▶ Standing: its exposed drawn triangles
        │                                in StandingGeometry (StaticGeometry)
        └─ free, or tied by a joint ───▶ OnBody: a body, colliders for the
                                         cover of its cells, ties as now

 FRAME
 ─────────────────────────────────────────────────────────────────────────────
  blasts ─┐
  hits ───┼─▶ LoadSources ──▶ loads per leaf (N·s) ──▶ live cutters divide
  weight ─┤   (Lodging says                              struck exact leaves
  fiat ───┘    which leaf)                                      │
                                                                ▼
                         ReleaseRule.broken(graph, loads) ───────▶ islands
                                                                │
        islands still held ──▶ Lodging.show(cover) ◀────────────┤
                                                                ▼
  terrain carve ──▶ Fragments ──▶ (a lattice Solid,     freed islands
                                   cut and fitted            │
                                   the same way) ───────────▶┤
                                                             ▼
                              Grouper (to the break budget) ──▶ Fate ──▶
                              body │ flinder │ dust ──▶ WorldBudget
```

### The gauge (`src/fit/`)

```rust
/// What is drawn of one thing or one cell: a closed triangle mesh.
pub struct Drawn { /* triangles, a BVH */ }

impl Drawn {
    /// How far outside the drawn solid `p` is, m; negative inside.
    pub fn outside(&self, p: Point3<f32>) -> f32;
    /// Points on it, `spacing` apart, with outward normals.
    pub fn surface(&self, spacing: f32) -> Vec<SurfacePoint>;
}

/// Anything that collides, as the gauge sees it.
pub trait Collided {
    fn outside(&self, p: Point3<f32>) -> f32;
    fn surface(&self, spacing: f32) -> Vec<SurfacePoint>;
}

pub struct Fit { pub proud: f32, pub sunk: f32, pub worst_proud: Point3<f32>, pub worst_sunk: Point3<f32> }

pub fn gauge(drawn: &Drawn, collided: &dyn Collided, spacing: f32) -> Fit;
```

- **proud** is the largest `drawn.outside(c)` over points `c` of the
  collider's surface.
- **sunk** is the largest `collided.outside(d)` over points `d` of the drawn
  surface, cut faces included.

`gauge` is one function, not a trait, because it defines what "fits" means.
What varies is the collider's view:

| `Collided` | What it is | Where it runs |
|---|---|---|
| `Hulls` | A set of convex hulls; `outside` is exact | Build, tests |
| `Triangles` | A mesh used as a collider, such as a coarser level of detail | Build, tests |
| `Probed` | The engine's answer: sphere casts (`src/physics/sphere_cast.rs`) and small bodies let settle | `fit_probe`, `level_check`, scenario audits |

The **shape view** (`Hulls`, `Triangles`) drives fitting. The **engine view**
(`Probed`) is the only one that can fail the mesh path, and it is what
terrain is held to. `Probed` reports two numbers per point, because they have
different readers: where a *cast* stops (the planner, ledge probes, flinders)
and where a small body *rests* (everything that lies on it).

**What counts as drawn.** A look declares which of its parts are solid.
Leaves, pile, stains and relief in a normal are dressing and are not in
`Drawn`. `Drawn` is closed; a look with open edges fails its build.

**Tests.** The gauge is shown to fail: on a hull bridging an opening, on a
mesh shifted 3 cm, and, in the engine view, on a plane stood 3 cm above a
drawn one.

### Build side (`src/breakable/`)

Pure. Imports nothing of `fracture`, the physics world, the ECS or terrain.

#### `Solid`: where there is stuff

```rust
pub trait Solid: Send + Sync {
    fn inside(&self, p: Point3<f32>) -> bool;
    fn bounds(&self) -> Aabb;
    /// Places its author knows it divides: a limb's root, an ashlar course.
    fn seams(&self) -> &[Seam] { &[] }
}
```

Only the sign is asked for, so `Clay` needs no distance bound: the sign of
`Clay::distance` (`src/shape/clay.rs:491`) is enough. Distances come from
`Drawn`, which is exact geometry.

#### `Region`: one connected lump

```rust
pub trait Region: Send + Sync {
    fn bounds(&self) -> Aabb;
    /// Volume, centre of mass and inertia at unit density.
    fn mass(&self) -> MassProps;
    fn contains(&self, p: Point3<f32>) -> bool;
    /// Its pieces under `division`: one region per connected lump.
    fn divided(&self, division: &dyn Division) -> Vec<Box<dyn Region>>;
    /// Where it meets `other`.
    fn contact(&self, other: &dyn Region) -> Option<Contact>; // area, centre, normal
}
```

A region is always one lump. `divided` returns a region per connected
component, so no cutter can make a piece that is two. The builder never asks
what kind of region it holds. Three backends:

| Backend | For | Connection | Contact area |
|---|---|---|---|
| `Polytope` | Convex solids: blocks, panes, wedges | Always one | The shared face's polygon, exact |
| `Sampled` | Sculpted solids (a grid in metres) and terrain fragments (their own lattice) | Flood fill through face neighbours; a neck thinner than a spacing is a break | Facing sample pairs × spacing² |
| `Sheet` | Thin shells: an eggshell, a bubble | Mesh adjacency of its triangles | Shared edge length × thickness |

`Sampled`'s spacing serves connection, mass and contact area, not fit, so it
is coarse: a fraction of the thinnest wall. The scale-3.5 dome needs about
the 70 thousand samples it takes today, not the 25 million that sampling at
2.5 cm would.

#### `Cutter` and `Division`: where it comes apart

```rust
/// Where and which way a thing was struck.
pub struct Strike { pub at: Point3<f32>, pub push: Vector3<f32> }

pub trait Division: Send + Sync {
    fn children(&self) -> usize;
    /// Which child `p` falls in.
    fn child(&self, p: Point3<f32>) -> usize;
    /// The division as convex cells, if planes alone make it. A `Polytope`
    /// can be divided no other way.
    fn cells(&self) -> Option<&[Cell]> { None }
}

pub trait Cutter: Send + Sync {
    /// How to divide `region`, or `None` to leave it whole. `strike` is
    /// `None` when cutting ahead.
    fn divide(&self, region: &dyn Region, strike: Option<&Strike>) -> Option<Box<dyn Division>>;
}
```

A cutter sees a region and perhaps a strike. It never sees a hull, a look, a
material or a fit.

| Cutter | Divides by | When | Replaces |
|---|---|---|---|
| `Seams` | The solid's seams, then authored ones | Ahead | Hand-placed limbs, courses, a table's legs |
| `Voronoi` | Cells round seeds spread by farthest point, sized in metres; `roughness` lets seams wander on a `Sampled` region | Ahead | Outcrop `Tiling`, rubble's `Cracker` |
| `Strata` | Parallel planes along a grain | Ahead | (new: timber, slate) |
| `Wedges` | A few tilted planes through the strike | At the blow | `CleaveRule` |
| `Craze` | A web round the strike, through a thin polytope | At the blow | `CrazeRule` cells |

Cutters compose: `Seams` then `Voronoi` under each part. Each cutter owns its
own settings (`Voronoi { cell_size, roughness, seed }`).

#### `TreeBuilder` and `CutTree`

`TreeBuilder` owns the loop and `CellLimits` (largest and smallest cell in
metres, greatest aspect, greatest volume ratio between siblings, depth):

1. A cell larger than `largest` is divided by the cutter and its children
   recurse.
2. A child thinner than `smallest` or longer than `max_aspect` is a sliver.
   It is merged into the sibling it shares the most area with.
3. Siblings whose volumes differ by more than the ratio are divided again.

The result is a `CutTree`: the cells, parent to child, and the **leaf
contacts**, every pair of leaves that touch (cousins included) with area,
centre and normal. `CutTree::leaf_at(p)` finds the leaf holding a point.

A tree grows ahead (`Growth::Ahead`) or stops at cells a live cutter will
divide when struck (`Growth::AtBlow`, `Polytope` only).

#### `Fitter`: what collides for a cell

```rust
pub trait Fitter: Send + Sync {
    fn fit(&self, cell: &dyn Region, drawn: &Drawn, tolerance: Tolerance) -> Fitted; // shapes, Fit
}
```

The default, `HullFitter`, owns `HullLimits` (hulls per cell, corners per
hull, inset). It is `shell.rs`'s `corners` and `spread` and `BrickShaper`'s
loop, with the gauge in place of their volume tests:

1. Corners from the *drawn* vertices in the cell: the extremes along a set of
   directions, and others spread over its faces. A hull of drawn vertices
   contains the drawn surface, so sunk starts at zero.
2. Clip to the cell and stand every face in by `inset`, a hairline, so freed
   neighbours never start flush.
3. Gauge it. While proud exceeds the tolerance and hulls remain: split the
   cell's *collider* (not the cell) by the best of several planes through
   the worst point, part the halves into connected lumps, and refit.
4. Merge neighbouring hulls whose joint hull still fits.
5. Prune corners and faces that leave slivers.

It returns the measured `Fit` even when the limits ran out first. The caller
decides whether that fails a test.

Where one hull fits an inner node of the tree within the *coarse* tolerance,
the node keeps it. A big piece then flies as few hulls.

`BrickShaper`'s lattice bricks stay available as a second `Fitter` for
terrain fragments, kept only if they beat `HullFitter` on the gauge at equal
cost.

#### `Skinner`: how each leaf looks

```rust
pub trait Skinner: Send + Sync {
    fn split(&self, parent: &Look, division: &dyn Division, children: &[&dyn Region]) -> Vec<Look>;
}
```

The skinner splits a parent's look into its children's along the division
that made them.

- Each triangle goes to a child **by position**, not by mesh connection.
  Caps are separate primitives, so connection cannot say which lump owns one.
- Each level of detail is cut on its own, along the same division, and its
  caps are made at that level's edge length, so caps meet the skin at every
  level.
- A leaf's look is its **skin** plus one **cap per leaf contact**, named by
  the neighbour it faces.
- Each look carries its **texture frame** and inherits it at every split, so
  a pattern never slides.

`CutMesh` skins sculpted looks. `HullFaces` draws a polytope through a face
style and replaces `FaceMesher`. `split_look`, `BreakFace` and `FaceMesher`
move from `fracture` into `breakable`.

**Exposed faces.** A group of cells shows its skins and the caps that face a
cell not in the group. One function computes that set, and both the draw and
the standing collider read it. While nothing has come off, the group is drawn
as the original, uncut look.

#### `Stuff`, `BreakableDesign`

`Stuff` is build-time material: density, break-face look, texture scale.

A leaf's **mass is its region's**, not its hull's: `Region::mass` × density.
`BulkShape` today weighs shapes at a density (`src/physics/bulk.rs:105`); it
needs a constructor that takes mass, centre and inertia. Children then sum
to their parent exactly and regrouping never shifts a body.

```text
BreakableDesign { tree: CutTree, fitted: per node, looks: per leaf per level, stuff }
```

Built once per **design key** (the solid's identity, seed and scale) and
shared by every placement.

### Standing solids (`src/standing/`)

`StandingGeometry` is a resource that implements `StaticGeometry`. Physics is
handed terrain and it together, as one composite. Every path that already
meets static geometry (contacts, CCD, casts, ledge probes, the planner's
strips, flinders' rays) meets standing solids with no new code.

- A standing group registers its **exposed triangles** at the coarsest level
  of detail whose measured deviation (`Sculpted::deviation`,
  `src/sculpture/sculpted.rs:384`) is inside the tolerance. Triangle density
  is this representation's cost knob, as hull count is the other's.
- Triangles keep their neighbours across cells, stitched at build. When a
  neighbour cell leaves, the cap takes its place along that edge.
- Each triangle carries an opaque `StaticTag`. A `Hit` on static geometry,
  which today names nothing (`src/physics/hit/event.rs:11`), carries the tag
  of what was struck. Physics never interprets it; `standing` maps it to an
  entity and a leaf.

The engine changes are those two: a tag on `PatchTriangle` and on `Hit`, and
the composite.

**What stands.** A group of cells held rigidly to the world: an outcrop on
its footing, a pane in a wall's frame. A group that is free, rides another
body, or is held by a joint that lets it move is a body with ties, as now.

This reverses a rule in `CLAUDE.md`: "Nothing breakable is a static body:
what must not move is welded where it stands." The rule's purpose, that
anything can break, is kept: a standing solid breaks by releasing cells into
bodies. What is given up is in Open questions.

**Why big stone is not simply terrain.** Standing stone now collides exactly
as terrain does. The remaining difference is the medium that breaks. A
lattice cannot carry a sculpted surface finer than a voxel (3 cm skin against
a 12.5 cm finest voxel), and rock resampled onto the lattice reads as
weathered (`src/rubble/budget.rs:18`). So sculpted stone is cut into cells
ahead and keeps its skin; terrain is carved. Both feed the same back half.

### Runtime (`src/fracture/`)

#### `BondGraph`: the truth

```rust
pub struct Leaf { pub id: LeafId, pub mass: f32, pub centre: Point3<f32>, pub held: bool }
pub struct Bond {
    pub a: LeafId, pub b: LeafId,
    pub area: f32,                 // m², from the leaf contact
    pub at: Point3<f32>, pub normal: Vector3<f32>,
    pub weak: f32,                 // 1, or less along an authored seam
    pub health: f32,               // 1 whole, 0 broken
}
```

One graph per compound, over leaves only, keyed by `LeafId`. It replaces
`PartGraph`'s parts and bonds; a share is still a filter. A bond's
**capacity** is `profile.hold × area × weak × health`, in N·s.

**Cover.** `cover(tree, island)` is the coarsest set of tree nodes, each
wholly inside the island and each with fitted shapes, that together hold
every leaf of it. It is a pure function of the island, so the same broken
bonds give the same colliders whatever happened before.

#### `Lodging`: where a group is

```rust
pub trait Lodging {
    /// Make the world collide with, and draw, exactly `cover`.
    fn show(&mut self, cover: &Cover, exposed: &Exposed);
    /// The leaf a hit landed on.
    fn struck(&self, hit: &Hit) -> Option<LeafId>;
}
```

- `Standing` registers exposed triangles in `StandingGeometry` and reads the
  leaf from the hit's tag.
- `OnBody` swaps a body's colliders to the cover's hulls, and finds the leaf
  from the collider's node and `CutTree::leaf_at(hit.point)`.

Loads are attributed to leaves before any collider changes, so a blow is
never lost with the collider it landed on.

#### Loads

```rust
pub struct Load { pub leaf: LeafId, pub impulse: Vector3<f32> } // N·s
pub trait LoadSource { fn loads(&self, compound: &CompoundView, out: &mut Vec<Load>); }
```

| Source | Gives each leaf |
|---|---|
| `Blasts` | The blast's loading at the leaf's centre × the area its hull shows the blast (`ConvexHull::projected_area`, `src/collision/convex_hull.rs:148`) |
| `Blows` | The impulse a hit drove through it (`HitSide::impulse_through`) |
| `Weight` | Its weight, for the support check |
| `Fiat` | Nothing: it marks every bond broken (a creature dies, a bubble bursts) |

Everything is in N·s. Today a bond has two thresholds in two units, a blast
loading per area judged at a point and a spike in N·s
(`src/fracture/parts.rs:50`, `:53`), which `load.rs:21` keeps apart because
they are not the same quantity. Neither knows the bond's area. In a lattice
tied at many feet nearly every bond is in a cycle and is judged at its anchor
(`src/fracture/load.rs:125`), so a grenade, whose loading falls from 2250 to
nothing over 5 m against a tile strength of 1200 (`outcrop/laid.rs:26`,
`:33`), breaks every bond within 2.3 m and frees every tile there singly.

#### `ReleaseRule`: the one owner

```rust
pub trait ReleaseRule: Send + Sync {
    /// The bonds that give way under `loads`.
    fn broken(&self, graph: &BondGraph, loads: &[Load]) -> Vec<BondId>;
}
```

One rule object, owned by `FractureSystem`. Materials differ by the numbers
in their profile, never by the rule. The default is `ImpulseCut`:

- Each leaf has a **surplus**: the impulse it took, less its share of what
  the whole takes if it stays rigid (mass share for a body; nothing for a
  held group, which does not move).
- Bonds can pass surplus between leaves, each up to its capacity. Held
  leaves, and leaves short of their share, absorb it.
- If the bonds can carry every surplus away, nothing breaks. If not, the
  **minimum cut** between the surplus and what would absorb it is where the
  compound parts. This is a maximum-flow problem on the loaded leaves and
  their surroundings.

Consequences, all wanted:

- A blast's demand grows with the area of a patch and the patch's capacity
  with its perimeter, so a blast tears off a *chunk*, the size set by `hold`,
  not a spray of single leaves.
- A neck or a seam has little area, so it is where a limb parts. Narrow
  sections break first without a heuristic for it.
- A blow on a small part of a heavy body loads its bonds with nearly the
  whole blow; a blow on the heavy part barely loads a chip's bonds.
- A table struck from above parts at its legs if a leg's bond cannot carry a
  quarter of the blow down to the floor's push.

A freed island is judged once more as a free body, so a chunk thrown by a
steep blast splits near side from far side.

Approximations: surplus is taken along each load's own direction and added,
and moments are ignored. A quick test skips the solve when the total surplus
is under the weakest bond's capacity, which is every ordinary frame.

A profile may give `hold` two values, one against blasts and one against
blows, for tuning. The law and the units are the same.

#### Support

After the graph changes:

1. An island with no held leaf and no tie is free. It becomes a body.
2. A **weight check** runs the same cut with each leaf's weight as the load
   and `profile.hang` (N/m²) as capacity, so an arch left hanging by a
   sliver of bond falls.

Terrain carved from under a standing solid's footing drops those leaves'
`held`, and the same two steps follow.

#### Live cutters

A struck leaf of a `Growth::AtBlow` tree is divided by its cutter before the
rule runs. Its children take its place in the graph, bonded by their exact
contacts and to the neighbours they touch. Only `Polytope` leaves do this.

#### `Grouper`, `Fate`, `WorldBudget`

`Grouper` owns `BreakBudget` (bodies per break, colliders per body) and turns
freed islands into bodies:

- More islands than the budget: the smallest are **merged** with a freed
  neighbour they touch, their bond restored at reduced health, until the
  count fits. Big pieces are never demoted; they fly together.
- An island with more colliders than a body may carry is first covered
  coarser, then split along its minimum cut.

`Fate` owns a size ladder, generalising rubble's `GradeRules`
(`src/rubble/grade.rs:41`), judged on volume and least extent:

| Size | Becomes |
|---|---|
| ≥ `body` | A physics body |
| ≥ `flinder` | A flinder (`src/flinders/`) |
| smaller | Dust: particles, and a stain if the profile leaves one |

`WorldBudget` is one resource holding a budget per **class** (rock, glass,
shell). It keeps `DebrisBudget`'s per-origin share and its grace period (a
break is made of its small pieces, `src/fracture/debris.rs:71`), and rubble's
reason for a separate rock budget (`src/rubble/budget.rs:6`). Past budget and
grace, the smallest sleeping body with nothing resting on it crumbles.

`BreakProfile` is the runtime material: `hold`, `hang`, the fate ladder, the
flinder and dust kinds, the budget class. Glass, ice, stone, timber and
chitin are rows of data.

### Terrain in the pipeline

- **Standing ground** is the field. It collides as its drawn triangles
  already. It is held to the engine view of the gauge like everything else,
  and phase 1 fixes whichever of T1–T7 the probes show.
- **Release** is the carve and the grounded flood
  (`src/terrain/fragment.rs:9-30`). A field has no cells until it is cut.
- **A fragment** is a `Solid` over its own samples and a `Sampled` region on
  its own lattice. The adapter lives in `src/rubble/`. A fragment larger
  than the cell limit is cut by `Voronoi` with roughness, which is
  `Cracker`'s growth behind the cutter trait. Its `Drawn` is its
  marching-cubes mesh. It is fitted, gauged, grouped, graded and budgeted by
  the shared components.
- **A big fragment is a compound**, lodged `OnBody` with bonds between its
  cells, so a boulder can break again where it lands.

### What each component knows

| Component | Knows | Does not know |
|---|---|---|
| `gauge` | A drawn surface, a `Collided` | What kind of collider, what the thing is |
| `Solid` | Where it is solid, its seams | Regions, colliders, looks, physics |
| `Region` | Its own lump: mass, contacts, how to divide | Which cutter, which collider |
| `Cutter` | A region, perhaps a strike | Hulls, looks, materials, fit |
| `TreeBuilder` | A cutter, cell limits | Colliders, looks, physics |
| `Fitter` | A cell, its drawn surface, a tolerance | How the cell was cut, bonds, bodies |
| `Skinner` | A look, a division | Colliders, bodies |
| `StandingGeometry` | Triangles and tags | Cells, bonds, what a tag means |
| Physics | Triangles, hulls, an opaque tag | Cells, compounds |
| `BondGraph` | Leaves, bonds, health | Colliders, looks, where it is lodged |
| `Lodging` | A cover, where its group is | Why bonds broke |
| `LoadSource` | One kind of load | The rule that judges it |
| `ReleaseRule` | A graph, loads | Materials' names, colliders, entities |
| `Grouper` | Freed islands, the break budget | What they are made of |
| `Fate` | A piece's size, a ladder | What it was part of |
| `WorldBudget` | Live pieces, their class and cost | What any of them is |

A spawnable states what it is:

```rust
pub struct BreakableDesc {
    pub solid: Arc<dyn Solid>,
    pub look: Arc<Look>,
    pub cutter: Arc<dyn Cutter>,
    pub growth: Growth,
    pub fitter: Arc<dyn Fitter>,
    pub skinner: Arc<dyn Skinner>,
    pub stuff: Arc<Stuff>,
    pub profile: Arc<BreakProfile>,
    pub tolerance: Tolerance,       // proud, sunk, m; for standing and for loose
}
```

### Dependencies

```text
spawnables, harm, glass, rubble ──▶ fracture ──▶ breakable ──▶ fit ──▶ collision, geometry
                                       │              └──▶ shape, model
                                       └──▶ standing ──▶ physics (StaticGeometry)
rubble ──▶ terrain          fit_probe (tools) ──▶ fit, physics
```

`fit` and `breakable` import none of `fracture`, `standing`, the physics
world, the ECS or `terrain`. `fracture` reads designs and never builds them.

---

## The questions, answered

**One fracture system or many?** One runtime and one build pipeline, with a
cutter and a profile per material. Materials differ in the pattern of their
cells and in a few numbers. Connection, fit, bonds, release, kicks and
budgets do not differ, and they are where every bug in the inventory lives.

**Compound colliders or runtime fracture?** Both, chosen by what cutting
costs. A sampled solid is cut ahead and lodged as a compound, coarse until
it is damaged. A convex polytope is cut at the blow, where the pattern can
follow the strike. Either way the runtime structure is the same graph.

**Limiting fragments and colliders.** Four levers, in order: cells are sized
in metres, so a design's leaf count is known at build; the cover lodges the
coarsest nodes that fit, so colliders multiply only where there is damage;
`Grouper` merges to the break budget; `Fate` and `WorldBudget` keep small
and old pieces out of the solver. Standing solids cost the solver nothing.

**Chipping.** A hit loads a few leaves. The rule cuts where the bonds cannot
carry it. The freed island leaves; the cover of what remains is recomputed;
the support check drops anything left hanging.

**Heuristics that help the engine.**

| Heuristic | Where it lives |
|---|---|
| Convex, few-cornered hulls for anything that moves | `HullFitter`, `HullLimits` |
| One connected lump per piece | `Region::divided` |
| Hulls inside their cells, stood in by a hairline | `HullFitter` step 2 |
| No slivers | `TreeBuilder` step 2; `HullFitter` step 5 |
| Even masses among siblings | `TreeBuilder` step 3; `Voronoi`'s farthest-point seeds |
| Seams and necks break first | Follows from bond area and `weak` |
| Thin and tiny pieces are not bodies | `Fate` |
| Few bodies per break, few colliders per body | `Grouper` |
| Nothing immovable is a body | `Standing` |

## Tolerances and budgets

Starting values. Phase 0 replaces them with measurements.

| Setting | Start | Notes |
|---|---|---|
| Engine floor | ≤ 1 cm | A small body's rest gap on a flat quad. No collider can beat it |
| Standing: `proud`, `sunk` | 2 cm, 2 cm | Shape view picks the level of detail; engine view adds the floor |
| Loose: `proud`, `sunk` | 3 cm, 2 cm | A chip of 0.5 m on the dome chords 7 mm |
| Gauge spacing | ½ the smaller tolerance | On surfaces only |
| `inset` | 3 mm | |
| Corners per moving hull | ≤ 24 | |
| Colliders per body | 16 | Today's brick limit |
| Bodies per break | 8 | The rest merge |
| Loose bodies, per class | From the bench | |
| Build time | Per level load, from phase 0 | A disk cache by design key if a level's designs take over a second |

When a design cannot meet its tolerance within its limits, its catalogue
test fails with the measured `Fit`. The fix is a seam, a different cutter, a
looser tolerance stated for that object, or a simpler look (a narrower
bevel). In play the budget wins.

---

## Phases

Each phase leaves main working, with tests, and deletes the route it
replaces.

0. **Measure, and decide.**
   - `fit`: `Drawn`, `Collided`, `gauge`, with the tests that it fails.
   - `fit_probe`, and `level_check --fit`: the engine view over a level, per
     object and per terrain chunk, with the worst points.
   - The engine floor on the bench's quad, ramp, step and bowl
     (`src/physics/bench_harness/geometry.rs`) for a sphere, capsule, box and
     hull, arriving slow and fast.
   - The shape view on today's colliders for every row of the inventory, and
     the chord arithmetic per catalogue form.
   - A drawn-gap audit at contacts in `character_viewer` and `rubble_viewer`:
     the distance between the two *drawn* surfaces along each held contact's
     normal. The player is reported apart from everything else.
   - Cost: patch triangles per query, hull pairs, casts (`traversal_perf`).
   - Spike A: one dome standing in a composite `StaticGeometry`.
   - Spike B: `ImpulseCut` offline on a dome's, a bridge's and a pane's
     graphs.

   **Kill criteria.**
   - *K1.* If the engine floor exceeds 1 cm and phase 1 cannot bring it
     under, the tolerances are restated from the floor.
   - *K2.* If spike A does not beat tiles on engine-view fit at equal or
     lower frame cost with the player on it, standing stone stays hulls on a
     welded body, with a hull count from the chord arithmetic and a looser
     tolerance on faces nothing stands on.
   - *K3.* If spike B's pieces are wrong or its cost shows in a frame, the
     rule starts as a threshold per bond in the new units, behind the same
     trait.
1. **Fix what is measured, where it is.**
   - *Terrain:* whichever of T1–T7 the probes show, in `collision/mesh/` and
     the narrowphase. Terrain passes the engine view on every shipped level.
   - *Hulls:* `HullFitter` extracted from `shell.rs` and `BrickShaper` and
     used in place by both. Outcrop tiles gain the flood fill and the gauge;
     the solid base and limbs take fitted hulls for rods and cones; boulders
     are gauged.
   - The four snapshots become scenarios that pass, on today's runtime.
2. **Standing solids** (if K2 holds). `StandingGeometry`, the composite, the
   tag on hits. Outcrops stand as their triangles; `CLAUDE.md`'s rule is
   rewritten.
3. **Cells and the graph, for stone.** The build side (`Sampled`,
   `Polytope`, `Seams`, `Voronoi`, `TreeBuilder`, `CutMesh`), `BondGraph`,
   cover, `Lodging`, the rule, support, `Grouper`, `Fate`, `WorldBudget`.
   Outcrops and terrain fragments move together; `Tiling`, `Cracker`'s
   caller and the two budgets go.
4. **Polytopes.** Blocks and ice (`Wedges`), glass (`Craze`, held edges as
   `held`), timber, the table and the bridge (`Seams`, `Strata`). Each
   bevelled look is decided by its measured `Fit`. `cleave` and glass's cell
   making go.
5. **Sheets and plants.** Creature shells and bubbles (`Sheet`, `Fiat`);
   trees.

## Done

- **Fit**
  - The gauge fails on its three known-bad cases.
  - Shape view: every design, at several scales and seeds, holds its
    tolerance in every cell, cut faces included, or its test names the
    measured `Fit`.
  - Engine view: every shipped level holds the standing tolerance plus the
    floor, terrain included, by `level_check --fit`.
  - The drawn-gap audit holds over a walk across every outcrop and through
    the `room_*` and rubble scenarios, for everything but the player.
  - No piece is two lumps. No bonded hulls overlap.
- **Feel**
  - Crossing a dome costs no more speed and no more snags than flat ground,
    by the traversal summary's measures.
- **Breaking**
  - The same broken bonds give the same colliders in any order.
  - A blow is attributed to the same leaf whatever is lodged.
  - A regroup conserves mass, centre of mass and each neighbour's bond area.
  - A grenade on the big dome makes at most the break budget in bodies, and
    no piece above the flinder size vanishes.
  - Each of N separated small hits frees between 1 and k pieces.
  - After any break nothing stands unheld, and nothing fails the weight
    check.
- **Looks**
  - Caps are watertight at every level of detail; a pattern does not move
    across a regroup.
- **Cost**
  - The worst blast on the busiest level stays inside a physics time, a cast
    time and a draw re-merge time stated in phase 0.
  - A pile from that blast is asleep within a stated time.
  - Every level's designs build within the load budget.
  - Budgets hold under `physics_fuzz`.
- **One pipeline**
  - No spawnable makes a collider for a breakable part.
  - Each replaced route is gone and its object fits better or costs less, by
    the numbers above.

## Where this departs from what was asked or settled

- **A rule is reversed.** Rigidly held things become static geometry, against
  `CLAUDE.md`. K2 decides it by measurement.
- **The player is not evidence about terrain.** Gameplay tests with the
  player mix row 11 into every result. Some of terrain's reported misfit may
  be the capsule. The audit keeps them apart; closing the player's gap
  belongs to foot placement, not here.
- **The shape view says nothing about a mesh collider.** A mesh against
  itself measures zero. Holding every representation to "the same gauge" is
  only meaningful with the engine view, which is why it exists.
- **Terrain keeps its own release.** One law for bonded things; the carve for
  the field.
- **Flat glass and plain boxes already fit.** They move for the single
  runtime, not for fit, so they move late and must show a gain in budget or
  behaviour.

## Open questions

- **Which of T1–T8 are real**, and can the margin's rest gap be removed
  without unsettling stacks? The margin exists for a reason I have not
  traced.
- **Can the mesh path carry sculpted triangles?** They are denser than
  terrain's. The level of detail chosen by tolerance may still be too many
  triangles per patch, and four points per collider (T2) matters more on a
  fine mesh.
- **What standing gives up.** A standing thing cannot rock, settle or pass a
  load on. I have not checked whether any weld today is meant to break under
  load, nor how a standing solid on terrain that moves should behave; it is
  probably a body there.
- **`ImpulseCut` is unproven.** Adding magnitudes overstates opposed loads;
  ignoring moments understates a lever. Whether its chunks look right, and
  how two `hold` values tune, is spike B's to show.
- **The weight check has no moment.** A long cantilever fails by bending
  first. A lever factor for bonds whose torn side is known may be needed.
- **Glass fatigue.** Wear on `health` from sustained load is the natural
  place, but it is a second input to the rule and is not designed here.
- **Does `Sheet` suffice** for an eggshell, and must its shards be bodies at
  all?
- **Fragments as compounds** cost a graph per boulder. Worth it only if
  boulders breaking on landing is wanted.
- **`HullFitter` or bricks** for fragments: undecided until gauged.
- **Build and draw cost.** Cutting every level of detail per leaf, the
  memory of leaf looks, and the re-merge on a blast frame are unmeasured.
- **Bevels.** A chamfered hull fits a bevelled block but stacks worse than a
  box. Which blocks keep the box is a per-block decision from its `Fit`.
- **Rooted trees.** Standing triangles for the wood, or a body as now? The
  crown's core and `FoliageDrag` assume a body.
- **A hit's impulse on a static side** (`HitSide::impulse_through`) is
  assumed to be readable; `HitSide` is built from a body today.
- **Very big stone as lattice.** At scale 3 and above an outcrop's skin is
  about a fine voxel. Carving it might then be the better medium.
