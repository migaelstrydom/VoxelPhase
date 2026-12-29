# Breakable Solids: What Collides Is What Is Drawn

One pipeline for everything that collides as a sculpted or carved solid, and
for everything that breaks into physics pieces: terrain, outcrops, blocks,
glass, plants, creature shells. It decides what collides for a solid, how the
solid comes apart, and what becomes of each piece. What collides is measured
against what is drawn, both ways, for every kind of collider.

Status: phases 0 and 1 (the gauge, the fitter, the checks) are built. Of
phase 2, the outcrops are built on their own code (`app/spawnables/outcrop/`:
one look cut where it breaks, base and limbs laid in tiles, each tile a hull
wrapped round its look); the shared build side (`src/breakable/`), the
battery and the artist trial are not started. Phase 2's measurements triggered
gate A, and spike A is run (see gate A): stone colliding as triangles is
within 1 cm of what is drawn where tiles are up to 15 cm out, at an equal or
lower frame cost. Gate A is answered (2026-12-18) by the plan below, which
is phase 3; its steps 1 to 7 are built but for islands wrapped in one hull:
an outcrop stands as a static body and collides as its skin. Phases 0 to 2 as built are on main
(`1c3dfb91`). The fracture runtime is a design behind
gate B.

## A finding since: hulls have one face per plane

Found in play (2026-12-18): freed tiles jittered in place for tens of
seconds after a blast, which kept the rock and the pile awake at 2 to 10 ms
of physics a frame. Fitted hulls handed each flat side over as several
triangles; the hull-against-hull contact picks the face that best faces
the other hull, and between triangles of one plane that choice fell to
rounding, frame by frame, so a resting tile lost its support, fell and was
shoved back out. `ConvexHull::new` now refuses neighbouring faces in one
plane, and the fitter merges them first (`collision::coplanar_faces`,
`1c3dfb91`). Six blasts that took 1.1 to 22 s to come to rest take 0.6 to
8.4 s. A hull in this document is therefore polygon-faced: where older
sections say a tile's hull has triangle faces, read one face per plane.

## The plan, in brief

Settled 2026-12-18. The options weighed, and the scenarios a player will
try, are in `COLLIDER_FIT_OPTIONS.md`.

**A held rock is a body that collides as its triangles.** An outcrop stays
what it is today, one ordinary body welded where it stands, made of tiles.
While the weld holds, each tile collides as a triangle surface: its share
of the look, reduced to within 3 cm. Whatever meets it (the player, a box,
a loose piece) is convex and meets those triangles through the routines
terrain's triangles use. While held, the body is the engine's static type:
it cannot move, and takes no part in the solve. When its weld goes it is
made dynamic again and falls.

**What comes loose collides as hulls.** A tile keeps the hull wrapped
round its look, as it has today, and collides as that hull once it is
loose. A part that loses its path to the ground, or the whole rock when
its ground is blasted away, leaves as one body if one hull wraps it within
the loose tolerance (a spire) or its tiles fit the collider budget, and is
split to the break budget if not (a dome's shell). Triangles never move.

**Three rules of thumb stand in for harder problems.**

| Rule | What it stands in for |
|---|---|
| **Topple test.** What a lone joint or a footing holds up lets go when its centre of mass is outside that support, or the support has shrunk below a fraction of what it was | A stress solve |
| **Creak before a collapse.** About a second of dust and noise before anything big lets go for want of support. A blast frees what it frees at once, with its push | Budget for making many bodies in one frame |
| **Tough against knocks after the first break.** A piece that has broken off needs a much harder landing or ram to break again. Blasts chip it as before | A rule for when a landing breaks a piece; a cap on chain reactions |

**The price of a true fit on fallen pieces is their number.** Tiles are
sized so that each one's hull fits it within the loose tolerance (3 cm), so
a player who jumps on a fallen piece is within 3 cm of what is drawn. A
curved shard's inner face and the pits in its skin are what a hull fills
in, and both shrink as tiles do. Today's tiles are not held to this (about
7 cm on a typical one): at 3 cm a plain dome is 130 hulls against today's
31. Fitting loose hulls further inside the stone was considered and
dropped: small feet sinking into a piece show.

**What is measured and what is not.** Spike A measured stone as triangles
inside terrain, with no body. Its fit carries over. Its frame cost does
not: a surface on a body takes a different route through the engine, and
phase 3's first step measures it again before anything else is built.

**Given up:** riding a big hollow part down as it falls (it breaks up), and
a true arch (the topple test knows no thrust).

**Left open:** a triangle surface on a body that moves (options 3a to 3c in
the note). The surface is built as a collider shape on a body, not as a
sibling of terrain, so that motion is one more capability later and nothing
here is thrown away. "Breaks up when loose" would then remain the rule for
parts too awkward to move whole.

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
| 2 | Terrain cut loose (boulders) | The fragment's own marching-cubes mesh (`src/terrain/fragment_mesh.rs:10`) | At most 16 lattice-aligned 26-sided bricks, each stood in 0.1 voxel (`src/rubble/brick_shaper.rs:5`, `:108-110`) | A brick may hold 1.3 times its solid (`:109`), a volume test. Only enclosed air is tested, at samples (`:453`). Every error is in voxels, and a voxel is 0.125 to 1 m (`levels/test_arena.level.ron:16`, `:441`). Seen. Since replaced by a fitted hull a cell (`docs/terrain_rubble/ISSUES.md`, R46) |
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

### What was seen

Three snapshots from `levels/test_arena.level.ron` are the complaint this
design answers. Phase 0 reproduces each as a number before anything is
built.

| Where the player was | What it shows |
|---|---|
| (−10.5, 1.3, 57.9) | The player standing in the air in an opening of the scale-3.5 dome |
| (−12.0, 1.6, 47.7) | The player standing above the base of the horns |
| (−28.5, 0.5, 48.0) | A tile and a length of limb, cut loose by a blast, at rest in the air |

### What the gauge says

Phase 0's first measurements: `fit_probe levels/test_arena.level.ron
--spacing 0.02 --burst`, the shape view of every body as it spawns, judged
above ground. The worst of each kind, cm, as first measured (phase 1 then
fitted the menhir, and mended two faults in the gauge that move the plants
and the spires: see phase 1):

| Kind | Bodies | Proud | Sunk | Proudest part alone | Most sunk part alone |
|---|---|---|---|---|---|
| Outcrop | 8 | 85.8 | 26.8 | 85.8 | 149.0 |
| Brazier | 1 | 35.8 | 14.1 | | |
| Voussoir arch | 17 | 34.7 | 0 | 34.7 | 0 |
| Menhir | 1 | 15.1 | 0 | | |
| Ice box | 4 | 8.1 | 0 | 8.1 | 0 |
| Trilithon | 3 | 7.4 | 0 | 7.4 | 0 |
| Rock | 20 | 4.7 | 0 | | |
| Ice wall, igloo | 28 | 3.2 | 0 | 3.2 | 0 |
| Temple, metal cube | 42 | 1.6 | 0 | | |
| Pump, banana | 4 | 4.3 | 22.2 | | |
| Cypress, tree, shrub | 9 | 16.3 | 30.5 | 16.3 | 30.5 |
| Hover sled | 1 | 13.4 | 1.8 | | |
| Play wheel | 1 | 0 | 3.8 | | |
| Boxes, planks, dominoes, jenga, the Platonic solids, glass, honeycomb, balls, capsules and the like | 105 | ≤ 0.5 | 0 | | |

Plants are gauged with their leaves, which are dressing: their numbers
wait for looks that say what is solid. A pendulum's arm (115 cm sunk) is
drawn and does not collide; a roller is a mover.

The eight outcrops, as they stand:

| Outcrop | Colliders | Proud | Sunk |
|---|---|---|---|
| Dome, scale 3.5 | 11 | 85.8 | 13.2 |
| Dome | 12 | 30.5 | 4.7 |
| Egg, grey-green | 16 | 29.9 | 14.9 |
| Egg | 17 | 27.2 | 15.4 |
| Dome, scale 0.6 | 27 | 22.8 | 26.8 |
| Thorns | 5 | 10.2 | 9.7 |
| Horns | 37 | 5.2 | 12.5 |
| Spires | 6 | 4.5 | 20.1 |

The snapshots:

- **The dome's opening is reproduced.** With the glass burst, the player's
  capsule there is 3.8 cm from the dome's colliders and 26.0 cm from
  anything drawn. At spawn a glass bubble fills that opening.
- **The horns and the loose pieces are replayed in kind** (`fit_probe
  --blast`; where the snapshots' grenades went off is not known). A grenade
  beside the horns frees the ring and both horns and leaves the base.
  - The base's hull stands 40 cm proud of the base's own look. Where the
    snapshot's player stood the hull is 18 cm outside the stone. The capsule
    there overlaps the hull by 12 cm, so the snapshot's base did not lie
    quite as this one does.
  - The ring comes to rest on the ground with 72 cm of air under it where
    its colliders touch, and with what is drawn of it 41 cm into the ground
    elsewhere. Each horn lies 3 to 4 cm up, its look 32 to 41 cm into the
    ground.
  - A grenade beside the egg at (−15.5, 52.6) frees 23 of its tiles. Those
    on the ground lie 1 to 4 cm up, their looks up to 2.6 cm into it. Those
    lying on other tiles are not judged yet: that takes the drawn-gap audit
    between bodies.

What breaking costs today, from the same runs (a quick-profile build, one
thread; the first blast of a run also pays the world's first step, so each
range is over two orders of blasts):

| Grenade | Bodies freed | Flinders | Break pipeline, blast frame | Worst physics frame after | Still after |
|---|---|---|---|---|---|
| Beside the egg | 23, one part left standing | 9 | 50 to 66 ms | 11.5 ms | 4 s |
| Beside the horns | 3 | 0 | 1 to 13 ms | 2 to 12 ms | 8 to 25 s |
| Against the big dome's wall, outside | 0 | 0 | | | |
| Inside the big dome, 1.2 m from its wall | 0 | 9 (its glass) | | | |

What the numbers change:

1. **The big dome is laid in eleven tiles.** No budget was reached; the
   tiling stops far short of what the chord arithmetic asks for. Gate A's
   bar, fitted tiles, has not been tried yet.
2. **The largest errors are bookkeeping, not fit.** A limb's look is cut
   out by a coarse region (`outcrop/form.rs:647`: a ball round each horn,
   a ball round the ring) and the regions overlap, so a horn's look takes
   pieces of the ring while the ring keeps all sixteen of its colliders.
   Tiles show the same (a tile's look up to 1.25 m from its hull; cause not
   traced). A part's look and its colliders must be cut by one division.
3. **A rod shorter than it is wide is a malformed capsule**
   (`outcrop/design.rs:103`): the ring's sixteen are. The engine collides
   each as a longer one (`Capsule::segment_endpoints`).
4. **Rows the inventory missed:** voussoirs (34.7 cm, cause not traced),
   the brazier (35.8), the menhir (15.1). Ice's bevel costs 8.1 cm, not the
   5 guessed.
5. **A look derived from its collider still drifts.** The menhir's collider
   is its egg hull, and its look is that hull weathered (`weathered_stone`,
   `stone/mesh.rs`), which wears the surface inward. At a half-height of
   2 m the drawn tip is 15.2 cm under the hull's, the foot 5.9 cm above it
   and the flank 3.4 cm inside. The wear was written for blocks of a few
   arrises; on an egg every facet's edge is rounded and many meet at the
   pole (my reading, not traced). Rocks (4.7 cm) and trilithons (7.4) are
   drawn the same way and are likely the same.
6. **A grenade frees nothing or everything.** The big dome loses nothing to
   one, inside or out. The egg loses every tile but one, in a frame that
   spends 50 to 66 ms breaking. Chipping (goal 4) fails at both ends, and
   the second is on gate B's list already.
7. **Most sculpted looks are not closed** (up to 9494 open edges on one
   outcrop's parts together): "a look with open edges fails its build" has
   work behind it.

### The engine floor

`fit_probe --floor`: a ball, a capsule lying down, a box and a box-shaped
hull, each 0.3 m across, set down from 0.3 m and thrown down at 8 m/s, on
the physics bench's grounds and on a block that is itself a body at rest.
The gap is from the collider's surface to the triangles, or to the block,
once it lies still.

| Where | Set down | Thrown |
|---|---|---|
| One flat face, or a grid of 25 cm faces | 19.3 to 19.8 mm | 13.5 to 15.4 mm |
| A slope of 1 in 4 (box and hull at rest; ball and capsule rolling) | 13.6 to 19.5 mm | 14.7 to 17.9 mm |
| A step's brink | 19.3 to 19.8 mm | 13.5 to 18.5 mm |
| A bowl's bottom | 5.4 to 16.1 mm | 11.7 to 19.7 mm |
| A block at rest, under a ball or a capsule | 18.6 to 18.8 mm | 16.1 to 18.9 mm |
| A block at rest, under a box or a hull, face to face | 34.4 mm | 37.6 mm |
| A ball cast down at any of the grounds | 0.0 mm | |

- **The floor is the contact margin (T1).** A body is arrested as soon as
  it comes within 2 cm of what it meets, and rests there. Two flat faces
  rest 3.5 cm apart. A cast stops on the surface itself, so a cast and a
  body disagree by the same 2 cm. Every loose piece in the replays above
  lies 1.7 to 2.0 cm off the ground for this reason.
- **K1 is met.** The floor is above 1 cm, on every ground and for every
  shape, and it is not the mesh path's doing: a body on a body has it too.
- **A trial, not kept.** A margin contact was given its true separation as
  the `gap` the solver already lets a speculative contact close
  (`ContactPoint::new`, one line). Every row on flat ground, at the brink
  and between bodies then reads within 0.1 mm; a ball rolls 6 mm into the
  slope, and a thrown capsule ends 5 mm into the bowl. Of the 2809 unit,
  physics-scenario and level-scenario tests, 2803 still pass. The six that
  fail:
  - `shipped_levels_are_at_rest_where_authored`: every level was laid with
    the gap, so everything in it settles by it;
  - `a_bridge_that_is_stood_on_or_nudged_keeps_its_planks`;
  - `a_heavy_cube_on_a_tall_light_column_stands`;
  - `velocity_driven_sphere_against_wall_no_bounce`;
  - `crate_push` (the traction drive);
  - `a_knocked_arch_regains_no_energy`.

  The cure is small in code and wide in what it moves: authored
  placements, the traction drive's ride, and whatever reads a contact with
  a gap as not yet touching (`pair.rs`, the statics gate, the drive's
  support). It is a piece of work of its own and is left as a decision.
- **Until then** tolerances are stated for the shape view, which is what
  fitting controls. The engine view adds 2 cm on the ground and 3.5 cm
  between flat faces, and nothing fitted can be seen to fit better.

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
4. **An author states one solid several times.** An outcrop's files say its
   look, its colliders, the regions that cut the look into parts, and its
   bonds, each by hand and each by its own rule. Nothing holds them
   together. The largest errors measured are two of those statements
   disagreeing (a part's look and its colliders, 0.8 to 1.5 m apart) or a
   statement nobody measured (eleven tiles on the big dome, 86 cm). None
   has been shown to be a hull that could not be made to fit. The next
   object's author will state theirs again, and differently.
5. **Stating it once is necessary and not enough.** The menhir has one
   statement and drifts 15 cm, because what derives its look moves the
   surface and nothing measures the result. The check has to be the gauge
   on what is finally drawn, for every object, whether or not its author
   thought of it.

### Fracture today

Compounds share one runtime structure (`PartGraph`), but pieces are made six
ways: hand-built boxes, outcrop tiles, `cleave`'s wedges, glass's craze
cells, creature shells' boxes, and terrain's bricks. What becomes of a small
piece is decided four ways: flinders, glass shards, `DebrisBudget` and
`src/rubble/`. Release is decided by bond loads for compounds and by a flood
through the lattice for terrain. The ways of making pieces are what the
measurements fault, and the sculpted ones are replaced (phases 1 and 2). The
runtime has not been measured against anything yet: the battery does that,
and gate B decides what of it is rebuilt.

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
5. **Stated once.** A new sculpted thing says what it is, where it comes
   apart and what it is made of. Its colliders, its parts' looks and its
   bonds are derived from that. It writes no collider code, and one that
   never breaks says only what it is.
6. **Narrow components.** Each stage knows as little as possible about what
   it works on and can be replaced alone.
7. **Held without opting in.** Every spawnable is gauged and broken by tests
   its author did not write. A mistake this design has already met cannot
   be written, or fails with a number.

Not goals: water; plastic deformation; a mover's own collider (row 11);
preserving any current breakage behaviour.

## Decisions

1. **One reference, one gauge, two views.** The reference is the drawn
   surface. The gauge measures any collider against it, as a shape (at build
   time) and as the engine treats it (probes in a physics world). The
   surface is the one finally drawn, after every wear and bevel, so the
   order is solid, then look, then collider. Where a collider must keep a
   plain shape (a block that stacks), the look's wear is held to the
   tolerance instead, and the gauge checks either.
2. **What moves collides as hulls. What is held collides as its drawn
   triangles.** Fitted cells on a welded body were tried first (phase 2)
   and cannot hold the tolerance within the collider budget. So a sculpted
   solid held rigidly to the world carries a triangle surface on its body,
   which convex things meet as they meet terrain, and the body is treated
   as immovable while its weld holds. Only what comes loose gets hulls, and
   a loose piece is small, or nearly convex, or is broken up until it is.
   That removes the conflict in point 3 above instead of budgeting for it.
   The rock is a body throughout: static in type while it is held,
   dynamic the moment its weld goes. `CLAUDE.md`'s rule is reworded to what
   it was for: nothing is static that cannot break or fall. Triangles on a
   body that moves are left for later (see The plan, in brief).
3. **Fracture cells are not colliders.** A cutter decides how a solid comes
   apart. A fitter decides what collides for each cell. Tightening a
   tolerance never changes how a thing breaks, with one stated exception:
   the size of a sculpted solid's cells is chosen at build so that one hull
   fits each within the loose tolerance, because what comes loose is hulls.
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
8. **A solid is stated once.** One division cuts a part's look and bounds
   its colliders, and the bonds are that division's contacts. No second
   rule says which part owns a triangle or a hull.
9. **The fitter stands alone.** "Fit colliders to this look" is the smallest
   thing an author needs, and things that never break need it too (the
   brazier, the menhir). It sits beside the gauge, below the build side,
   and a cell is only the bound it clips to.
10. **Nothing is exempt in silence.** A tolerance stated for one object, a
    default of `BreakableDesc` overridden, a collider made by hand for a
    sculpted look: each is allowed, each is one line in one list with its
    reason, and the list is counted.

Decisions 1, 3, 7 (for sampled solids) and 8 to 10 are committed to.
Decision 2 was settled after gate A (2026-12-18); 4, 5 and 6 wait on
gate B.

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
        ├─ held rigidly to the world ──▶ Held: a body, immovable while its
        │                                weld holds, colliding as a triangle
        │                                surface of its exposed look
        └─ free, or tied by a joint ───▶ Loose: a body, hulls for the cover
                                         of its cells, ties as now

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
`gauge_where` is the same over the points a caller says count: for a thing
standing part buried, those in the open.
What varies is the collider's view:

| `Collided` | What it is | Where it runs |
|---|---|---|
| `Shapes` | The engine's convex shapes, each placed (hulls, boxes, capsules, balls); `outside` is exact | Build, tests, `fit_probe` |
| `Triangles` | A mesh used as a collider, such as a coarser level of detail | Build, tests |
| `Standing` | A body as it is touched where it stands: the triangles of its held tiles, taken together as one solid, and the `Shapes` beside them | `fit_probe` |
| `Probed` | The engine's answer: sphere casts (`src/physics/sphere_cast.rs`) and small bodies let settle | Not built |

The **shape view** (`Shapes`, `Triangles`) drives fitting. The **engine view**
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
`Clay::distance` (`src/shape/clay/form.rs`) is enough. Distances come from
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
    fn fit(&self, drawn: &Drawn, tolerance: Tolerance) -> Fitted; // hulls, Fit
}
```

The default, `HullFitter`, owns `HullLimits` (hulls per fit, corners per
hull). *Built in phase 1* (`src/fit/hull_fitter.rs`), for a whole look:

1. The drawn triangles are parted into the lumps that hang together. A
   look of several shells gets a hull for each.
2. A lump's hull is made of its own drawn corners: the extremes along a
   few directions and four far-flung ones (so a lump whose peak no
   direction finds still starts as a solid), then whichever corner stands
   furthest out of the hull so far, until none stands out by half the
   sunk tolerance or the limit on corners is met. A corner the hull
   refuses is passed over for the next, and the turns are bounded. A hull
   of drawn corners is inside the drawn hull, so it starts sunk and never
   proud of a convex look.
3. Each hull is gauged against everything drawn. While one is proud past
   the tolerance and hulls remain, the proudest lump is cut by a plane
   through the bottom of the hollow it bridges (the drawn point straight
   in under the hull's worst point). Nineteen planes are tried: across
   the axes and the diagonals, and round the line out to the worst point.
   The one kept leaves the least hull in all, or of those as good, the
   fewest pieces. A cut that takes under 0.2% off the hull is not worth
   one.
4. Lumps whose hull as one fits no worse than they do apart are joined,
   and while there are more than the limit, the two whose joining adds
   the least. If no two left make a hull as one, the least lump goes
   without: the limit on hulls always holds.
5. A hull with a sliver face, or a face its middle is not clearly behind,
   loses the corner that makes it. A hull thinner across any of its faces
   than a fiftieth of its size is no hull, whichever way it lies.

It returns the measured `Fit` even when the limits ran out first, and when a
lump got no hull: what that lump draws is then sunk by its whole thickness,
and the fit says so. The caller decides whether that fails a test. A kind
left with no collider at all is found by the catalogue gauge; the fitter
does not invent a hull for it.

A cell already cut small enough for one hull takes `HullFitter::wrap`: step
2 alone, over everything drawn, with nothing gauged. It answers with the
hull and what its corners left out, in milliseconds where a fit takes
tenths of a second, which is what a spawn of a hundred cells can afford.
Whether one hull does fit such a cell is the cutter's to see to and the
catalogue gauge's to check.

One thing the gauge leaves as it is, known: a look wound inside out reads as
its own outside (the gauge trusts the winding).

`Fitter` and `HullFitter` live in `src/fit/`, beside the gauge. Still to
come with phase 2, where a cell first needs them: a `Bound` to clip to (how
far outside it a point is, which a `Region` answers) and the `inset` that
stands every face in by a hairline, so freed neighbours never start flush.
A capsule shorter than it is wide is not refused anywhere yet; the gauge
measures it as the longer capsule the engine collides.

What it cannot do:

- **Follow a shallow dish in a surface that is convex over all.** The
  menhir's worn look has dishes several centimetres deep and half a metre
  across; no plane takes 0.2% off its hull, and cutting anyway buys
  little. A menhir is worn by where it stands, so its numbers are a
  range, measured at forty places for each of three sizes with one hull
  of 128 corners:

  | Menhir (height, foot) | Proud, worst | Sunk, worst | Fitting, each |
  |---|---|---|---|
  | 2 m, 0.8 m | 3.5 cm | 1.0 cm | 48 ms |
  | 4 m, 1.6 m (the arena's) | 7.2 cm | 2.1 cm | 92 ms |
  | 6 m, 1.2 m | 5.8 cm | 2.5 cm | 134 ms |

  Proud is the depth of the deepest dish, which is 4.5% to 4.8% of the
  foot's width at every size. Sunk passes the 2 cm tolerance at one place
  in forty for the two larger: 128 corners are as many as a hull has.
  Where the arena's stands it is 6.4 proud and 1.8 sunk; the egg it is
  worn from stood 15.1 cm over its tip. Fewer corners trade the other
  way: 48 give 4.5 cm proud and 5.1 cm sunk there, 24 give 13.8 cm sunk.
  The time is paid at each spawn (quick profile).
- **Cut a thin shell or a shallow dome into what one hull each fits.** A
  cut is worth making by the hull volume it saves, and a shell's hull is
  mostly its hollow either side of any plane. Gate A's table below is
  what that costs: an outcrop's tile fitted alone takes nine to fourteen
  hulls. Cells must be cut small enough for one hull each before they
  reach the fitter.
- **Bring a round thing within the sunk tolerance at few corners.** At 24
  corners a ball or a limb's rounded end is sunk about a tenth of its
  radius.
- **Be quick.** 0.4 to 1 s for a tile a metre across, several seconds for
  a big one, in the quick profile. Candidate cuts are compared by the
  volume of their hulls, and only the chosen one's pieces are gauged.
  Nothing fits at spawn but the menhir.

Where one hull fits an inner node of the tree within the *coarse* tolerance,
the node keeps it. A big piece then flies as few hulls.

Terrain fragments take `HullFitter::wrap_triangles`, cell by cell
(`src/rubble/hulls.rs`). Their lattice bricks lost to it on the gauge at equal cost
and are gone (`docs/terrain_rubble/NOTEBOOK.md`, E33).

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
the held collider read it. While nothing has come off, the group is drawn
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

### Held solids

A held solid is an ordinary body, welded where it stands, built on today's
runtime: a part is a tile, and a part is a set of colliders
(`src/fracture/parts.rs`). What changes is what a tile's collider is while
the body is held.

```text
  tile ── look ─────────────────────────────── drawn per collider, as now
       ── hull, wrapped round the look ─────── its mass, what a blast sees,
       │                                       and its collider once loose
       └─ surface: its skin, reduced, and ──── its collider while held
          a cap towards each tile that left

  body, welded ── immovable while the weld holds ── a pair with each
       │                                            collider that meets it
       └─ a tile freed, or the weld let go ──▶ that tile's collider becomes
                                               its hull, in the same step
```

**The triangle surface is a contact shape and nothing else.** It is a new
collider shape, allowed only on a held body. Mass, inertia, bulk, buoyancy,
drag and a blast's area all come from the tile's hull, which the surface
carries (`physics::SolidSurface`). An
audit (2026-12-18, `docs/collider_fit/PHASE3_AUDIT.md`) found 55
places that depend on a collider's shape: 23 are never reached for a held
body, 17 need a new branch, 15 need a decision. About a dozen have a
catch-all arm that would mishandle a surface in silence (the hull-pair
manifold falls to GJK, `cleave::hull_of` severs a struck tile whole). The
types keep a surface out of them: a collider's shape is a `ConvexShape` or a
surface, the convex routines take only the first, and a reader of contacts
matches on a `ColliderView`.

**It reaches the engine as a body pair.** A convex collider against a held
body is an ordinary pair of two bodies. Its contacts are made by gathering
the surface's triangles near the collider, in the held body's frame, into a
patch and handing it to the routine terrain's patches go to
(`collision::dispatch::generate_mesh_manifold`, which takes any patch). So
a hit names the body, as any hit on a body does, and the tile struck is
the owner of the triangle. This is a new branch in the body narrowphase,
not terrain's path: terrain's contacts carry no body
(`src/physics/narrowphase/static_contacts.rs`).

**Readers come through two queries.** Camera clearance, traversal strips,
the ledge sensor, suspension casts and a creature's rush all cast through
`PhysicsWorld::cast_sphere`, which already sweeps bodies
(`src/physics/sweep.rs`); flinders, aiming, grabbing and foot probes go
through `raycast_bodies`. A surface branch in those two covers every
reader. Continuous collision sweeps surfaces by the routine terrain's
triangles go to (`ccd/surface_sweep.rs`, over `ccd/triangle_sweep.rs`).
Only a static body holds a surface, and the engine keeps that rule, so no
reader asks: `attach_collider` panics on a surface for any other body, and
whatever may move from now on has its surfaces become their solids (see
*The hand-over*).

**One surface per tile, and seams known.** A tile's surface is its own
skin. The whole look is reduced once and the reduced surface then divided
along the planes the look is cut by (`fit::Division`), so neighbouring
tiles' surfaces meet at the very same corners. A pair of a convex collider and one tile's surface fits the
narrowphase as it is: its sweep-and-prune, its manifold key and a hit's
collider all work per collider. What a tile alone lacks is its neighbours
across a seam, which the seam filter and the crease contacts need, or
every seam reads as an open edge. So a tile's surface also carries the
triangles of its neighbours that border it, for reference only: they give
its edges their neighbours and make no contacts of their own. When a tile
leaves, its triangles go and each tile that bordered it gains its cap
towards the gap, on the plane they were cut along; bodies resting there
are woken. A contact's identity across frames hashes its triangle's corners in the world, which
holds because a held body does not move.

Cutting leaves slivers, up to half a metre long and thinner than 20 µm.
Each triangle of a tile therefore carries the normal of the face or the cut
it came from (`collision::Facet`), and is met along that and not along what
its own corners say. Only a closed surface is divided: `Division::of`
refuses one with a hole in it, and a cut that cannot be walled over is
refused too (`fit::Unclosed`), leaving the tile in one. Such a solid keeps
its hulls.

*Known limit: a landing flat across a seam.* Each tile has its own contacts,
solved and bounced as pairs of their own, so a small box landing flat across
a seam can be sent spinning where the whole surface would stop it dead.
Measured (2026-12-19, 200 landings a case, a 10 cm and a 30 cm box at 2, 5
and 8 m/s on a flat bar in tiles): 14 to 44 spun, at most 13 rad/s, against
none on the whole, and 16 to 173 on today's hulls, at most 84 rad/s. It is
the stone's bounce: without it, 0 to 2 spun, at most 1.5 rad/s. Accepted for
now.

**Held is the static body type.** The engine has a body type that cannot
move, and 53 places ask whether a body can. For a held rock 42 of them
want the static answer and none the dynamic one, so a held rock is created
static and made dynamic when its weld goes, through a new call that
changes a body's type. The other 11 are decisions, taken in the step that
builds this: a world weld on a body that cannot move divides by zero, so
welds are inactive while held; recentring; what a split piece inherits;
waking at the hand-over. Spike A's welded tiles gave under the player (301
light hits in ten seconds against 2); a static body does not.

Three things differ for outcrops from the welded dynamic bodies they were:
the camera no longer passes through them, traversal reads them as firm
footing and not loose, and a blast no longer shoves the whole rock. All
three are wanted.

**Who knows the tiling.** `held::HeldTiles`, on the solid's entity and on
each piece of it still held: the shared `Division` and which collider is
which tile. Whether a tile has left is read from the world, where it
collides as a surface for as long as it is held, so a tile on another held
piece counts as there. `HeldTilesSystem` runs after the fracture and the
terrain anchor's release and before the next step, and gives the tiles
beside one that has left their walls. It knows nothing of outcrops.

**One set of cuts.** Where a solid is cut into tiles is a `CutPlan`
(`src/tiling/`): a tree of planes. A plan is dealt
by a `Cutter`: one cuts the look, the other the division, and `TileBuilder`
wraps each tile's hull. Whoever knows the solid makes its plan; the module
does not know how. An outcrop samples its clay for one for its base and one
for each limb (`outcrop/shell.rs`), and cuts each limb off at its neck first,
by the same cutters. `sculpt_looks` lays a rock out
whole, look, hulls and division, and keeps it, so spawning only places it.
A rock whose surface cannot be divided as its look was keeps its hulls
standing too, and says so in the log; a test holds that no form of the
catalogue does.

**The hand-over.** A tile's collider changes from surface to hull in the
step that frees it, before the solve. Parts, looks, cleaving, glass and
blows are all keyed by a collider's handle, so the shape is swapped in
place. The engine does it, through `PhysicsWorld`:

| Call | What becomes of the surfaces |
|---|---|
| `set_body_type(body, Dynamic)` | All become their solids |
| `split_off`, a dynamic piece | The piece's become their solids |
| `split_off`, a static piece (`BodyTraits::body_type`), of a static body only | Kept |
| `loosen_collider(body, collider)` | That one becomes its solid, the body staying static: a struck tile, before it is cleaved |
| `set_collider_surface(body, collider, triangles)` | That one has new triangles: a tile gains its wall. Refused once it is loosened |

Each keeps the handle, the place and the mass, drops the collider's cached
contacts and wakes the bodies at it.

A compound follows (`src/fracture/`): of a static one, the group that stays
and each piece are static while they keep a tie, and dynamic otherwise.
Whatever lets a static body go does it through `fracture::let_go`, since it
is then re-centred: the bonds' anchors follow its new origin, and its looks
are drawn again about it.

- A hull is clipped to its cell, so it does not reach across a seam into a
  neighbour that stays held, whose cap lies on the same plane a hairline
  away. Nothing pushes a body out of a surface, so a piece must begin
  outside it.
- A body resting on a tile that becomes a hull may overlap the hull by up
  to the loose tolerance. Two bodies push apart in the ordinary way; it is
  woken and settles.
- When the weld goes (`TerrainAnchorSystem`, which also lets the
  body meet static geometry again), every tile changes over in that step,
  and the body's mass and centre are what its hulls already gave it.
- An island that leaves is wrapped in one hull if that fits the loose
  tolerance (`HullFitter::wrap`, milliseconds), keeps its tiles' hulls if
  they are within the collider budget, and is otherwise split along its
  weakest bonds to the break budget.

**What is held.** A sculpted solid welded rigidly to the world: an outcrop
on its footing. A polytope fits its hull exactly, so a pane in a wall's
frame keeps its hulls, as does anything free, riding another body, or held
by a joint that lets it move.

**Glass in a held shell** is a convex collider on the shell's static body,
a part of it bonded to the tiles round it, as it was on the dynamic one. It
needs no body of its own. The player stopped at a glazed doorway in spike A
because the plugs stood as the level's geometry, whose contacts name no
body: no hit landed on a bubble, and a bubble bursts by its hits. On a
static body the hits name the plug, and over 17 plugs a walking player, a
running one and a thrown box burst 11, 16 and 7, against 10, 15 and 7 on the
welded hulls (2026-12-19). A plug never touches the stone it is set in,
being of the same body. It weighs what its 6 mm wall does, though it collides
as a solid ball. A piece of stone that breaks off with a bubble still
bonded to it carries the bubble off whole. A bubble a break leaves with no
stone, alone or with others of its kind, bursts there and then
(`glass::BubbleShareSystem`): it is set into the stone round it and, at a
dome's foot, into the ground, and as a ball of its own it would start inside
both and be thrown out of them.

**A struck tile** is cleaved as its hull (`cleave`), which lies behind the
cuts that bound it, so no wedge starts inside the wall a neighbour gains. A
base tile is stood in from a limb's neck too, but only where it was cut: the
neck's plane runs on over the rest of the base. The base may rise past the
neck round a limb's foot, and one hull of it would take in some of the foot
(up to 4 cm where it was measured); such a hull is cut back along the face of
the limb's hull that leaves the most of it, so a little of the tile's look
may stand out past its collider there.

**A tile that leaves** starts flush with its neighbours, 1.5 mm off their
surfaces, beside them and not in them. Nothing is done to let it out: mesh
contacts claim a depth only of a shape that is in the solid
(`collision/mesh/way_out.rs`), so it starts where it stood and falls as its
weight takes it.

**Footings.** Every tile that reaches more than 10 cm into the real terrain
at spawn has a footing of its own, a weld tied to it (`src/footing/`), so one
whose bonds all go stands where it did, as a stump. A footing goes with the
ground under it and takes nothing else with it. When one has gone, or pieces
have split off, what is left is judged: it stands while its centre of mass,
seen from above, is over the ground round its footings and they bear on at
least a quarter (`ToppleRule::least_bearing`) of the area they were built to.
Otherwise it falls: at once with no footing left or under 1.5 t
(`creak_mass`), else after a second of dust from round its footings. A tile
that is cleaved passes its footing on to each piece still in the ground.

The quarter is from the catalogue (2026-12-20, five forms at 0.6, 0.7, 1, 1.2
and 3.5). Standing whole, a rock's centre is 80 to 96 % of the way in from the
edge of its support. Its ground swept away from one side, the centre is first
left hanging with 25 to 61 % of the bearing left in the middle case, so a
quarter catches only slivers the centre's rule lets by.

**Let go in the ground.** What is let go while part of it is in the ground
stays where it stands: ground holds what already stood in it, and does not push
it out (*bedding*, `physics/narrowphase/bedding.rs`; `PHYSICS_ARCHITECTURE.md`,
"Narrowphase"). It goes no deeper than it was, tips and lifts out freely, and
is an ordinary body once out. Undermined on one side, the dome at 1 tips 21°
into its hole, the spires 68° and the horns 69°, and none rises first; before
bedding they came up by 0.36, 0.42 and 0.10 m, and the dome at 3.5 by 1.30 m.
Of the tiles in the ground cut loose alone, none rises.

*Known limits.* A collider is bedded by one depth, the deepest of its contacts.
A tile that tips out past a crater's wall touches the wall first, shallowly,
and is then found deeper in the flat ground above it: that much of it is
pushed out. The spires at 1.2 rise 7 cm as they go over, 5.6 of them in one
frame. Nor has that depth a direction: a rock set deep that slides along stays
sunk as deep in ground it never stood in. The topple test counts footings, not
all that a rock touches. The dome at 3.5 with the ground swept from under its
east half fails the test and is let go of, yet stays: its walls sit round the
ground it encloses, and its east plug stands on the crater's far side. With
those dug too it tips 13°. And a capsule standing on end in unbroken ground has
no depth in it (its ends are spheres), so a tree let go with the ground round
its foot whole goes straight down to its crown. In play a tree is let go when
the ground at its foot goes, and falls into the hole.

**Why big stone is not simply terrain.** A held solid collides as terrain
does. The remaining difference is the medium that breaks. A lattice cannot
carry a sculpted surface finer than a voxel (3 cm skin against a 12.5 cm
finest voxel), and rock resampled onto the lattice reads as weathered
(`src/rubble/budget.rs:18`). So sculpted stone is cut into cells ahead and
keeps its skin; terrain is carved. Both feed the same back half.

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

- `Held` gives the body the triangle surface of what is exposed, and finds
  the leaf from `CutTree::leaf_at(hit.point)`. (Phase 3 does this on
  today's runtime, tile by tile: see Held solids. This trait is the form
  it takes if gate B rebuilds the runtime.)
- `Loose` swaps a body's colliders to the cover's hulls, and finds the leaf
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

1. An island with no held part and no tie is free. It comes loose (see
   Held solids), at once, with the push of whatever freed it.
2. A **topple test** judges what each lone support holds up. A lone support
   is the body's footing, or a bond that alone joins two sides (the runtime
   already finds these, with the mass and centre of what hangs off each:
   `src/fracture/torn_side.rs`). What it holds lets go when its centre of
   mass, seen from above, lies outside the support, or when the support's
   area has fallen below `least_bearing` of what it was built with. Built
   for footings (`footing::ToppleRule`), not for bonds. So a cap left
   on one leg of three falls, as a rock left on a sliver of ground does.
   This is a rule of thumb, not statics: an arch gives no thrust, and a
   mass balanced over one leg stays up. A solve through loops of parts is
   not built.
3. A **creak** comes before a release the topple test orders, for anything
   above `creak_mass`: about a second of dust and sound, which also spreads
   the making of many bodies over frames. A blast's or a blow's own release
   has no creak.

Terrain carved from under a held solid's footing shrinks that footing, and
the same steps follow.

#### A rule of thumb for loose pieces

**Tough against knocks after the first break.** A piece that breaks off and
that nothing holds takes a blow `PieceTraits::toughened` times as hard as the
whole would before it breaks further: 20 for an outcrop, 1 for every other
compound. The factor is set when the piece's share of the compound is made
(`CompoundFracture::share`), never multiplied, so a piece of a piece is no
tougher. Blasts are judged as before, so a fallen piece still chips. A rock
whose ground was blasted away was not made by a break: it lands at its built
strength, and the landing may break it.

It covers cleaving as well as bonds. Most spires are a single tile, with no
bond in them to break: it is the cleave of the struck tile
(`SolidCleaveSystem`, 1,750 N·s) that shatters them, under landing blows of
up to 30,000 N·s. Limbs cut at the neck and pushed over, how many of those
that fell landed whole (2026-12-20, three seeds of each form, several copies
of each limb; those left balanced on the cut are not counted, so the totals
differ):

| Limb | As built | Bonds ×20 only | Cleaving ×20 only | Both ×5 | Both ×10 | Both ×20 |
|---|---|---|---|---|---|---|
| Under 1.2 m | 30/30 | 30/30 | 30/30 | 30/30 | 30/30 | 30/30 |
| Spires, 1.2 to 3 m | 0/58 | 0/58 | 63/63 | 61/63 | 63/63 | 63/63 |
| Horns, 1.2 to 3 m | 45/70 | 45/70 | 58/77 | 77/77 | 77/77 | 77/77 |
| Spires over 3 m | 0/22 | 0/22 | 32/36 | 1/36 | 17/36 | 36/36 |
| Horns over 3 m | 0/18 | 0/18 | 21/42 | 6/42 | 42/42 | 42/42 |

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
  and whichever of T1–T7 the probes show is fixed if the engine floor says
  so (K1).
- **Release** is the carve and the grounded flood
  (`src/terrain/fragment.rs:9-30`). A field has no cells until it is cut.
- **A fragment** is a `Solid` over its own samples and a `Sampled` region on
  its own lattice. The adapter lives in `src/rubble/`. A fragment larger
  than the cell limit is cut by `Voronoi` with roughness, which is
  `Cracker`'s growth behind the cutter trait. Its `Drawn` is its
  marching-cubes mesh. It is fitted, gauged, grouped, graded and budgeted by
  the shared components.
- **A big fragment is a compound**, lodged `Loose` with bonds between its
  cells, so a boulder can break again where it lands.

### What each component knows

| Component | Knows | Does not know |
|---|---|---|
| `gauge` | A drawn surface, a `Collided` | What kind of collider, what the thing is |
| `fit_probe` | A level's bodies, their looks and colliders | Why any of them fits or does not |
| `Solid` | Where it is solid, its seams | Regions, colliders, looks, physics |
| `Region` | Its own lump: mass, contacts, how to divide | Which cutter, which collider |
| `Cutter` | A region, perhaps a strike | Hulls, looks, materials, fit |
| `TreeBuilder` | A cutter, cell limits | Colliders, looks, physics |
| `Fitter` | A drawn surface, a bound to clip to, a tolerance | What the bound is, how it was cut, bonds, bodies |
| `Skinner` | A look, a division | Colliders, bodies |
| Triangle surface | Triangles and their neighbours | Cells, bonds, what is held |
| Physics | Triangles, hulls | Cells, compounds |
| `BondGraph` | Leaves, bonds, health | Colliders, looks, where it is lodged |
| `Lodging` | A cover, where its group is | Why bonds broke |
| `LoadSource` | One kind of load | The rule that judges it |
| `ReleaseRule` | A graph, loads | Materials' names, colliders, entities |
| `Grouper` | Freed islands, the break budget | What they are made of |
| `Fate` | A piece's size, a ladder | What it was part of |
| `WorldBudget` | Live pieces, their class and cost | What any of them is |

A spawnable answers three questions and leaves the rest alone:

```rust
pub struct BreakableDesc {
    // What it is.
    pub solid: Arc<dyn Solid>,
    pub look: Arc<Look>,
    // Where it comes apart.
    pub cutter: Arc<dyn Cutter>,
    // What it is made of.
    pub stuff: Arc<Stuff>,
    pub profile: Arc<BreakProfile>,
    // Defaults, chosen by the kind of solid. Changing one is an exemption.
    pub growth: Growth,
    pub fitter: Arc<dyn Fitter>,
    pub skinner: Arc<dyn Skinner>,
    pub tolerance: Tolerance,       // proud, sunk, m; for standing and for loose
}
```

`BreakableDesc::new(solid, look, cutter, stuff, profile)` is the whole of
what an author writes. Nothing on it attaches a collider.

### Dependencies

```text
spawnables, harm, glass, rubble ──▶ fracture ──▶ breakable ──▶ fit ──▶ collision, geometry
                                       │              └──▶ shape, model
                                       └──▶ physics (hulls; a triangle surface while held)
rubble ──▶ terrain          fit_probe (tools) ──▶ fit, physics
spawnables that never break ──▶ fit (the fitter alone)
```

`fit` and `breakable` import none of `fracture`, the physics world, the ECS or `terrain`. `fracture` reads designs and never builds them.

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
and old pieces out of the solver. A held solid costs the solver nothing.

**Chipping.** A hit loads a few leaves. The rule cuts where the bonds cannot
carry it. The freed island leaves; the cover of what remains is recomputed;
the support check drops anything left without a path to the ground, and
the topple test anything left without footing.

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
| What is held rigidly takes no part in the solve | `Held` |
| What comes loose is hulls, whole only if they fit it | The hand-over (Held solids) |
| Footing, not stress, decides what falls | The topple test |
| A beat before a collapse | The creak |
| A broken-off piece is tough against knocks | `toughened` |

## Tolerances and budgets

Starting values. Phase 0 replaces them with measurements.

| Setting | Start | Notes |
|---|---|---|
| Engine floor | 2 cm on triangles, 3.5 cm between flat faces (measured) | The contact margin (T1). No collider can be seen to fit better |
| Held: `proud`, `sunk` | 3 cm, 3 cm | The bound the triangle surface is reduced to; engine view adds the floor |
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

A tolerance stated for one object is an exemption (decision 10), with the
surface it covers named. One worst point is a blunt measure: the menhir's
15 cm is at a tip nothing rests on, its 3 cm on the flank the player
brushes. The whole surface is held all the same, because a thrown body
finds the tip. Whether a second, looser tolerance for faces nothing can
rest on earns its keep is decided by how many exemptions ask for it.

---

## Phases

Each phase leaves main working, with tests, and deletes the route it
replaces. Phases 0 to 2 are committed to: they are what an author uses, and
they run on today's fracture runtime. Whether stone stands is decided at
gate A, and whether the runtime is rebuilt at gate B.

0. **Measure.**
   - *Done:* `fit`: `Drawn`, `Collided`, `gauge`, with the tests that it
     fails (the engine view's is still owed).
   - *Done, as far as spawn allows:* the snapshots, each reproduced as a
     number that fails, before anything else is measured. If the gauge
     passes what was seen to be wrong, the instrument or the hypothesis is
     at fault, and the plan changes here.
   - *Done for `test_arena`:* `fit_probe`, the shape view on today's
     colliders for every row of the inventory.
   - *Done:* the survey after a blast (`fit_probe --blast`): each piece
     gauged where it lies, and against the ground it lies on. Pieces lying
     on other pieces wait for the battery's drawn-gap audit.
   - *Done in part:* a baseline of today's breaking, kept for every later
     comparison: a grenade on the big dome, the egg and the horns (bodies
     made, time on the blast frame, time for the pile to sleep). Still
     owed: a bridge, and the times from a release build.
   - *Done:* the engine floor (`fit_probe --floor`): small bodies let
     settle, and a sphere cast, on the bench's quad, grid, ramp, step and
     bowl (`src/physics/bench_harness/geometry.rs`) and on a body, for a
     ball, capsule, box and hull, set down and thrown. Its known-bad case
     is ground that collides 3 cm above where it is drawn.

   **Kill criterion.**
   - *K1.* A floor above 1 cm puts the engine in scope: what the probes
     show is fixed there, and if that cannot bring it under, the tolerances
     are restated from the floor. *Met:* the floor is the contact margin,
     2 cm, and is the same on a body as on triangles, so T2–T7 are not
     shown and terrain's mesh path is left alone. The cure for T1 was
     tried and is a decision of its own ("The engine floor"); the
     tolerances stand restated meanwhile.
1. **The fitter and the checks.** What every author gets, before anything
   is cut. *Built, but for what is marked.*
   - *Done:* `Fitter` and `HullFitter` in `src/fit/`, fitting a whole look
     within `HullLimits` and returning the measured `Fit` ("`Fitter`"
     above says how, and what it cannot do).
   - *Done for the menhir:* its hull is fitted to its worn look, not the
     look worn from its hull: where the arena's stands, 15.1 cm proud
     becomes 6.4, with 1.8 sunk. A sweep of forty places at three sizes
     holds proud under 5% of the foot's width and sunk under 2.6 cm
     (`fit_scenarios`).
     *Not done for the brazier:* its one hull from feet to lip is meant
     (a walker pushes it and does not wedge under the bowl), so it has a
     line in `BY_HAND` and one in the exemptions. The pump and the
     hover sled take theirs from the fitter. *Not done* for the rock and
     the rest that fail with no parts: each is let off at what it measures.
   - *Done: the catalogue gauge* (`fit_probe --catalogue`; the
     `fit_scenarios` suite). `levels/every_kind.catalogue.ron` places one
     of each of the 75 kinds a level can place (and each outcrop form);
     each is gauged every 2 cm, whole against the standing tolerance and
     part by part against the loose one. A unit test refuses a kind that
     is not placed there, and the kinds are read from `LevelObject`
     itself, so no file opts in. It judges by kind: the outcrop's line is
     its worst form.
   - *Done: the refusal* (`app::colliders`). A file under `app/` or
     `creature/` fails a test unless it is listed, if it makes a hull by
     any of the five routes there are to one (`ColliderDesc::convex_hull`,
     `build_convex_hull`, `ConvexHull::new`, a `ConvexShape::Hull`
     or a `StoneShape::Hull` written out), makes more than one ball, box
     or capsule, or makes one in a loop its body is not made in. One
     primitive that is its own look is free, and so is whatever comes
     from the fitter. The door reads source: a sixth route to a hull, or a
     layout it cannot tell from one collider to a body, passes it, and is
     held by the catalogue gauge alone.
   - *Done: the exemptions list* (decision 10), in `app::colliders`, in
     four parts, every line with its reason:

     | List | Lines | What it lets off |
     |---|---|---|
     | `EXEMPTIONS` | 27 | A kind past the tolerance, to four ceilings in cm: proud and sunk as it stands, proud and sunk part by part. The gauge fails it past any of them, and fails a ceiling more than 1 cm over what it now measures. With one ceiling a way over both, a whole could get worse under cover of a worse part |
     | `NOT_GAUGED` | 17 | A kind the gauge cannot judge: twelve creatures (contact envelopes by design), two pickups, the rooted shrub, and the two driven bodies the survey does not reach |
     | `BY_HAND` | 13 | A file whose hand-made collider is meant: the voussoir arch and the trilithon (flat bearing faces hold them up), the fountain's turned stone and its wedges, the brazier, the five solids whose hull is what they draw, the menhir (the egg its look is worn from), the hull builder the old files share, and the creature shells that re-shape a body as it breaks |
     | `PREDATES` | 26 | A file that made colliders by hand before the fitter. It only shrinks |

   - *Done in part: seeded faults.* Held now, each by a test that fails
     on it: a hull bridging an opening (the gauge; the fitter's L), a look
     worn away from its collider (the menhir against its egg), a kind
     astray, got worse, not gauged or let off for nothing (the catalogue's
     judge), a collider made by hand (the door). A look with open edges
     is counted and not judged; a capsule shorter than it is wide is
     measured and not refused. The rest wait for `BreakableDesc`.

   Found on the way:
   - **The gauge had two faults.** Inside was told by the parity of
     crossings, so where two shells of a look overlap read as outside;
     and a point on one of two hull faces in a plane could be measured
     from the other. Both are fixed and tested. In the arena they move
     the plants (leaves overlap), the spires (4.5 cm proud becomes 2.2)
     and one part of an egg; no other row changes.
   - **How well an outcrop fits depends on where it stands.** Its seed is
     its ground. Moving the catalogue's four forms one grid cell took the
     worst from 44 cm proud and 228 cm sunk (a part alone) to 69 and 130.
     The catalogue judges one of each where it stands; a ceiling says
     nothing about the same form elsewhere.
   - **The survey reads dynamic bodies only.** The moving platform and
     the ferry fish, which the player stands on, are not gauged. The
     thistle's deck has a test of its own that gauges it
     (`moving_platform/thistle/deck.rs`).
   - **The shared hull builder could fold.** `geometry::convex_hull` took
     every face a new point saw. Along a cut edge, where points lie a
     rounding off a plane, the faces a point sees need not hang together;
     their rim was then two loops and the surface crossed itself. The
     collision hull made from it had a face wound the wrong way, or the
     fitter threw it away and the lump got none: 190 of one dome's tiles
     and their candidate cuts. The builder now takes only the faces that
     hang together with the one the point is furthest outside, and leaves
     out a point whose rim is not one loop or whose new faces would face
     in. Seven points from a real tile hold it (the old builder fails
     them); every other hull in the game comes out as before.
   - **A cut through a hollow was faced right across it.** `model::cap`
     closed every loop a slice left, so a plane through a shell drew a
     membrane of fresh stone over the hollow, and each tile carried its
     slice of that membrane: the "plates thin as card" the eye refused in
     the egg's rubble, and half a metre of proud on a tile's own gauge. A
     loop the mesh winds the other way is a hollow's rim and is now cut
     out of the face it lies in. Solids wound alike, one through another,
     are each faced as before.
   - **A form's field reads short in a fold.** Where two masses are
     blended into one another, the distance the clay gives for a point in
     the fold between them falls short of the truth by up to a quarter of
     the blend and the depth of the lumps. A tiling that trusted it left
     hulls bridging the folds between a plinth's stumps by 20 cm at a
     12 cm dial. A point the field puts well off the stone is now measured
     against the tile's own surface points, with the grid's error allowed
     for, or a big outcrop (whose dial in the form's metres is smaller
     than the grid) is split to slivers.
   - **Limbs set close run together.** Spikes rooted a hand apart are
     webbed by the blend that flares their feet, and one plane across a
     neck frees them as one piece or frees nothing. Each neck is lifted
     past where there is stone near both limbs; a limb with no free
     length left stays stone of the base (two spikes in thirty, over six
     seeds).
   - **A limb held by one tile hangs from it.** With the base one part,
     bonding a limb to "the base part nearest its root" was right. With
     the base in tiles it bonded a spike to a tile up to 1.4 m from it,
     and the spike hung in the air when a grenade took the tiles between.
     No number caught it; the second eye on the sheet did.
   - **An independent review of the limbs and tiles** (a fresh agent,
     given the commits and not their author's view of them) found five
     more, each now fixed with a test that fails on the old code:
     - *A coarser level hangs together differently.* The limb's cut asked
       of each level's mesh afresh which piece was the limb's, and a
       simplified mesh webs two thorns that the finest parts: at three or
       four centimetres of deviation one thorn drew its neighbour's stone
       and the neighbour next to nothing, in the catalogue level's own
       thorns. Whole, nothing shows, since the parts still sum to the
       look; broken off and seen from afar, a thorn would carry its
       neighbour or vanish. `sever_look` now takes the finest level's
       lump as what the limb is, and a level whose lump reaches elsewhere
       by more than twice what the level strays is drawn as the level
       finer was cut. Over 507 limbs that redraws no first or second
       level, 4 third levels, 19 fourth and 83 fifth (the coarsest, which
       strays 0.3 to 1.4 m and has often lost the limb altogether).
     - *A bare majority frees two limbs as one.* A piece 53% one thorn's
       and the rest its neighbour's was taken as the limb, and collided
       as one hull over both and the air between: 0.14 m³ of stone in a
       0.53 m³ hull. Of 2264 pieces voted on, 879 were a limb's own to
       99% or more, 13 were between 30% and 89%, and none between 89%
       and 99%; the vote is now nineteen in twenty. One of the limb
       test's own six seeds had been freeing such a piece unnoticed.
     - *A slit has two sides.* `model::cap` joins each hollow to its
       outline by a slit, and a second hollow that looked along its line
       of sight onto the first's slit was joined to whichever of the
       slit's two coincident edges came first, and to whichever copy of
       a slit's corner had the lower index: triangles flipped and laid
       over the hollow, in 82 of 627 lids with two hollows. A hollow now
       sees only an edge that faces it, and is joined to the copy of a
       corner whose side of the slit it is on. No outcrop's cut makes
       such a lid; any cleave may.
     - *A shell closed all round has every face of its one hull on
       stone.* The stray rule looked only at a hull's faces, so an egg
       asked for with no openings was one tile, a solid ball that would
       cleave as a block. The rule now also looks inside a hull, for air
       further from the stone than the dial.
     - *A test that counts pieces passes when the wrong piece comes
       away.* The spike test asked only for more than one piece, which a
       corner of the tiled plinth satisfies with the spike made
       unbreakable. It now asks that the spike's own colliders have left.

     What it measured and left: a base tile's hull runs 2 to 12 cm into a
     limb's at the neck, since base tiles are not stood in from necks
     (freed limbs were not thrown by it); `parted` judges the un-skinned
     form at scale 1, so a seed may give up a limb at one scale and not
     another; and the eggs' coarsest level, half a metre off the finest,
     has caps that face the wrong way.

     The fixes left the arena's eight as they were gauged: the same parts
     in each, and every number within 0.3 cm.
   - **A cleave could panic the hull builder, found in play.** A cut that
     passes a hair from a corner leaves slivers there, and closing one
     (drawing its shortest edge to a point) can draw a neighbouring face's
     last corner onto the cutting plane. That face then lies flat on the
     cap with every edge still shared by two faces, so the cutter's check
     passed it; the builder, which winds each face away from the hull's
     middle, wound it the cap's way and against the faces it came with,
     and asserted. Any hull could do it; a wrapped tile's, all triangles
     with several lying nearly flat together, did it once in 1,300 cuts
     (340 of 452,792 thrown at every tile of the catalogue's forms), which
     in play is a crash every few dozen blasts at an outcrop. The cutter
     now asks the builder's own question of a piece before building it
     (`convex_hull::closes`) and refuses the cut, as it refuses a wafer;
     the same 452,792 cuts panic nowhere and 439,063 of them cut. The
     failing tile and plane are a test in `hull_split.rs`.
   - **An independent review of the fitter** (a fresh agent, given the
     code and not its author's view of it) found it could panic on a flat
     hull at a slant, leave a lump without a hull in four ways, stop
     joining at the first pair that did not fit, exceed its limit on
     hulls, and loop without bound; that the menhir's numbers were one
     stone's; that the door missed hulls and layouts made by other
     routes; that one ceiling a way let a whole hide behind a part; and
     that three tests could not fail. Each is fixed with a test that
     fails on the old code, or stated above as a limit.
2. **Cells, for outcrops, on today's runtime.**
   - The build side for sampled solids: `Sampled`, `Seams`, `Voronoi`,
     `TreeBuilder`, `CutMesh`, and `BreakableDesc` with its defaults. One
     division cuts a part's look and bounds its colliders.
   - It emits what today's runtime takes: parts with their colliders
     (`PartGraph`), their looks (`PartLooks`), and a bond for each leaf
     contact, by its area.
   - Every outcrop form moves onto it. `Tiling`, `form.rs`'s limb regions,
     the hand-laid rods and cones and `shell.rs`'s own fitting go, and
     with them the outcrops' lines in the exemptions list.
   - The hull side of gate A, measured: cell size against `Fit` and
     collider count for the big dome and a small outcrop, tabulated beside
     the chord arithmetic; and what a whole body of that many colliders
     costs a frame under the player and under a pile at rest, since
     today's runtime has no cover to keep an unbroken solid coarse.

     *Measured first, on today's parts:* what the fitter makes of each
     part's own look, cut as the part is cut today (`fit_probe
     levels/test_arena.level.ron --only Outcrop --burst --parts --refit
     16x24`: up to 16 hulls of 24 corners a part). Centimetres, the worst
     part of each outcrop alone against its own look:

     | Outcrop | Parts | Today: proud | sunk | Fitted: hulls in all | proud | sunk | Fitting |
     |---|---|---|---|---|---|---|---|
     | Dome, scale 3.5 | 11 | 85.8 | 124.9 | 169 | 30.0 | 8.0 | 65 s |
     | Dome | 12 | 30.5 | 9.9 | 129 | 5.3 | 2.3 | 9 s |
     | Egg, grey-green | 16 | 30.3 | 113.5 | 121 | 10.1 | 9.8 | 16 s |
     | Egg | 17 | 27.2 | 117.4 | 130 | 9.8 | 8.9 | 16 s |
     | Dome, scale 0.6 | 27 | 22.8 | 56.4 | 58 | 22.6 | 3.9 | 7 s |
     | Thorns | 5 | 30.8 | 30.4 | 41 | 25.3 | 11.8 | 4 s |
     | Horns | 4 | 82.3 | 149.0 | 53 | 16.5 | 12.9 | 6 s |
     | Spires | 6 | 52.8 | 52.1 | 75 | 21.3 | 11.7 | 9 s |

     Fitting each part to its own look takes the worst sunk from over a
     metre to a tenth of one: the colliders made beside the looks were the
     larger fault. It does not make today's parts fit. A tile of the plain
     dome comes within 5 cm only as nine to fourteen hulls, ten times the
     colliders, and the big dome's tiles do not come within 30 cm at
     sixteen each: a tile is a piece of shell, and no few hulls follow a
     shell. The limbs stay 16 to 25 cm proud because each is cut out with
     a ball of the base round its root, which no hull follows either.

     So the cells are what must change, as the chord arithmetic says: a
     tile of chord c on a wall of radius R bridges it by c²/8R, and one
     hull fits it when that is within the tolerance. For 3 cm that is a
     chord under 0.49 m at R = 1 m and under 0.92 m at R = 3.5 m; for 5 cm,
     0.63 m and 1.18 m. Tiles that size are 25 to 40 on a plain dome and
     about 100 on the big one, of one hull each, against 129 and 169 hulls
     above for a worse fit.

     *Built: a shell laid by that rule* (`outcrop/shell.rs`,
     `outcrop/laid.rs`), on today's runtime and ahead of the generic
     `src/breakable/`, to have the numbers. A shell is split while a
     tile's hull stands further than a dial off its stone, in metres on
     the ground, so a big outcrop gets more tiles than a small one of the
     same form; each cut goes across the way the tile is spread furthest,
     which keeps tiles as wide as they are long; and a tile collides as
     one hull wrapped round its own share of the look
     (`HullFitter::wrap`, 32 corners), stood in 1.5 mm from its cuts. How
     many tiles the dial costs:

     | Dial | Dome ×0.6 | Dome | Dome ×3.5 | Egg ×0.6 | Egg | Egg ×3.5 |
     |---|---|---|---|---|---|---|
     | 3 cm | 74 | 130 | 411 | 112 | 162 | 495 |
     | 5 cm | 49 | 74 | 271 | 63 | 112 | 373 |
     | 8 cm | 30 | 50 | 170 | 40 | 65 | 223 |
     | 12 cm | 23 | 36 | 113 | 31 | 44 | 157 |
     | 20 cm | 11 | 23 | 71 | 12 | 31 | 104 |

     These are two to three times the chord arithmetic, for three
     reasons: the skin's lumps (5 cm deep at scale 1, 0.77 m apart) stand
     under any hull and use up the dial before the curve does; halving
     overshoots, since a tile just over the dial becomes two well under
     it; and every opening's rim is bridged too.

     The dial is set to 12 cm.

     *Built next: limbs and solid bases, the same way* (`outcrop/design.rs`,
     `outcrop/laid.rs`). An outcrop's stone is sculpted as one look. A limb
     says only where it breaks off, the plane across its neck, and which
     clay is its own; the look is cut there (`fracture::sever_look`), and
     of what lies ahead of the plane the limb takes each piece that hangs
     together and is its own all but all over (nineteen corners in
     twenty), so a plane that also crosses a neighbour leaves the
     neighbour whole, and a piece that is two limbs run together is
     neither's and stays on the base, unless cutting another limb off
     parts them. The finest level says what the limb
     is; a coarser level whose cut frees something else draws the cut of
     the level finer. Base and limbs are then each
     laid in tiles by the stray rule and wrapped, a solid plinth and a
     curved horn like a shell's wall. The limb regions, the rods, the cones
     and the hull over a base's masses are gone from `form.rs`, and with
     them the cracks the two skins were overlapped to hide. Tiles that
     meet over more stone hold harder in proportion, so a solid base loses
     the corners nearest a blast and stands; only a shell's tiles and a
     limb's cleave.

     The arena's eight, each part against its own look, centimetres:

     | Outcrop | Parts, was | now | Proud: worst was | median | nine in ten | worst | Sunk: worst was | now |
     |---|---|---|---|---|---|---|---|---|
     | Dome, scale 3.5 | 11 | 112 | 85.8 | 8.4 | 12.7 | 21.5 | 124.9 | 2.2 |
     | Dome | 12 | 31 | 30.5 | 7.3 | 11.5 | 12.3 | 9.9 | 1.8 |
     | Egg, grey-green | 16 | 43 | 30.3 | 7.2 | 11.7 | 12.9 | 113.5 | 1.1 |
     | Egg | 17 | 46 | 27.2 | 7.4 | 10.9 | 12.3 | 117.4 | 1.1 |
     | Dome, scale 0.6 | 27 | 16 | 22.8 | 7.5 | 8.6 | 9.0 | 56.4 | 1.0 |
     | Spires, scale 1.2 | 6 | 53 | 52.8 | 6.8 | 14.0 | 19.3 | 52.1 | 5.4 |
     | Thorns, scale 0.7 | 5 | 26 | 30.8 | 2.9 | 10.8 | 13.2 | 30.4 | 2.4 |
     | Horns, scale 1.1 | 4 | 27 | 82.3 | 3.1 | 12.2 | 13.2 | 149.0 | 6.4 |

     Sunk is within the tolerance on all but a few parts: the largest
     solid tiles, which 32 corners do not quite go round (5 to 6 cm, at
     the foot), and a few of the big dome's. That is what wrapping the
     look and not the form buys. Proud is what the dial allows and no
     better, and past it on the odd tile too small to split: at an
     opening's rim, or in a fold between a plinth's stumps. As they stand,
     the three with limbs are now further proud than they were (19.0,
     13.1 and 12.9 cm against 2.2, 10.2 and 5.2) and much less sunk (5.4,
     2.3 and 6.0 against 20.1, 9.7 and 12.5): the one hull over a
     plinth's masses stood nowhere off it and left every lump, flare and
     root standing out of it.

     The catalogue's ceilings for outcrops move with it: 16.5 / 8.5 cm as
     they stand (from 14.5 / 16.5) and 20.0 / 35.5 cm part by part (from
     69.5 / 130.5). The first of the four rises, against the list's rule
     that a ceiling only falls, and is flagged for that: 14.5 was what the
     shells' tiles happened to measure, and the folds of a solid base
     measure 16. The 35.5 is glass at a dome's foot, drawn whole below the
     floor its hull stops at, under the ground; the limbs' 130 hid it.

     A frame, from `render_perf` in the quick profile, one run each (so
     for comparison, not as a budget). A quiet frame of the arena is 3.0
     to 3.2 ms against 2.9 to 3.1: the difference is within a run's noise.
     A grenade, mean / 95th / worst frame of the second after it:

     | Blast | Was | Now |
     |---|---|---|
     | Dome | 21.0 / 48.4 / 61.1 ms | 5.4 / 10.7 / 25.3 ms |
     | Egg | 10.4 / 11.6 / 93.3 ms | 7.2 / 13.3 / 37.2 ms |
     | Dome, scale 3.5 | 5.5 / 5.5 / 23.9 ms | 6.3 / 6.5 / 26.4 ms |
     | Spires | 18.2 / 32.1 / 55.9 ms | 7.5 / 10.7 / 13.5 ms |
     | Horns | 3.6 / 3.8 / 11.4 ms | 4.5 / 5.5 / 11.9 ms |

     Spawning is dearer, and is the cost to watch. Laying one out, with
     its look already sculpted, takes 0.35 to 0.9 s at scale 1 (the
     shells least, the spires most) and 1.5 to 4.7 s at scale 3.5, every
     time one is placed: tiling the stone, cutting the look along the
     trees and wrapping each tile. Nothing keeps a layout for the next
     outcrop of the same form, scale and seed. Still owed here: the
     release figures, a pile at rest under the player, and that cache.

     **What this says for gate A.** Fitted cells do not hold the tolerance
     within the collider budget: 3 cm takes 130 hulls on a plain dome and
     over 400 on the big one, against a budget of 16, and even 20 cm takes
     23 and 71. The lumps alone are past the tolerance under any hull. So
     the gate is to be asked. The recommendation is to ask it: standing
     stone that collides as its drawn triangles fits exactly at any size
     and costs no hulls until it breaks, and the tiles then need only be
     good enough for loose pieces, which 12 cm and a sound sunk already
     are by eye. Until it is answered the outcrops stay on 12 cm tiles.
   - The battery (see Done), every row. Outcrops run on the new build
     side; glass, blocks, timber, shells, trees and terrain's boulders run
     as they are today. What fails is gate B's list.
   - The three snapshots become scenarios that pass.
   - The first artist trial.

   **Gate A: does stone stand?** Asked only if phase 2's table shows that
   fitted cells cannot hold the tolerance within the collider budget, or
   that a whole body of them costs too much, at a scale the catalogue
   uses. Then spike A: the big dome and a small outcrop standing as
   members of a composite `StaticGeometry`, against the same two on
   phase 2's cells, which are the bar. Probed with a sphere, a box and a
   boulder's hull at the foot, on the crown and against the inside of the
   wall; crossed by the player; and with a blast's pile at rest on it.
   The engine view over a level (`level_check --fit`, per object and per
   terrain chunk) and the query costs (patch triangles, hull pairs and
   casts, by `traversal_perf`) are built for this spike and not before.
   - *K2.* If standing does not beat fitted cells on engine-view fit at
     equal or lower frame cost, standing stone stays hulls on a welded
     body, with a looser tolerance stated for the faces nothing stands on,
     and phase 3 is dropped.

   **Spike A, run (2026-12-15).** Branch `spike-standing` (`d008a99d`, not
   for landing). One level (`scratch/spike_a.level.ron` there): the arena's
   landmark dome at ×3.5, a dome at ×0.6 and spires at ×1.2 on flat ground,
   stood two ways by one switch. As it is they are phase 2's tiles; with
   `VP_STANDING=1` each is a mesh of triangles the terrain world answers
   physics with, and has no body. Measured by `standing_spike`,
   `character_viewer spike_*` and `traversal_perf`, in the quick profile,
   on the stone alone.

   *What stands is not a drawn level.* A look is drawn far finer than
   anything collides: the big dome's finest is 328,000 triangles, and its
   first coarser level already strays 11 cm at that scale, so the rule
   "the coarsest level inside tolerance" picks the finest. Standing on the
   finest fits exactly and costs: 276 triangles a cast, and a heap lying
   on the small dome (a level of 20,700 triangles on 1.8 m) took 2.3 ms a
   frame against the tiles' 1.8. So the spike reduces the finest for
   colliding with the simplifier, positions only, to stray no more than
   3 cm, measured both ways: 13,900 triangles (2.2 cm), 1,600 (1.2 cm) and
   5,200 (2.6 cm), every one a closed surface. The rest is measured on
   those. Reducing took 5.3 s for the big dome and about 1 s for each of
   the others, uncached; with it the level spawns in 9.5 s against the
   tiles' 4.6 s, and without it in 2.4 s.

   *Fit, the engine's view.* Where a 15 cm ball cast at the stone stops,
   off the drawn surface, cm: mean, 95th percentile, furthest off, furthest
   in, and the share within 3 cm.

   | cast | tiles | standing |
   |---|---|---|
   | spires, down | 1.7, 6.2, +15.1, −4.3, 83% | 0.2, 0.4, +0.5, −0.8, 100% |
   | spires, in at the foot | 1.7, 6.4, +15.3, −4.0, 88% | 0.2, 0.5, +0.4, −0.7, 100% |
   | big dome, down | 0.3, 0.8, +2.2, −1.1, 100% | 0.2, 0.4, +0.8, −0.8, 100% |
   | big dome, in at the foot | 0.3, 0.8, +1.6, −1.6, 100% | 0.2, 0.4, +0.4, −0.9, 100% |
   | big dome, out from inside | 5.2, 10.2, +12.8, +0.5, 24% | 0.2, 0.5, +0.6, −0.5, 100% |
   | small dome, down | 0.3, 0.7, +0.1, −0.9, 100% | 0.2, 0.6, +0.2, −0.7, 100% |

   Tiles hold a broad convex face within 2 cm already. They are out where
   no hull can follow: the inside of a wall, where a hull across the
   hollow stands up to 13 cm into it, and limbs, up to 15 cm. Standing is
   within 1 cm everywhere. Of 256 boxes set down over the big dome, 19
   stayed on the tiles, 3.1 cm off the stone on average (2.0 to 3.7), and
   11 on the standing stone, 1.6 cm off (1.0 to 1.9), which is the
   engine's own floor. Nothing ended inside the standing stone: not of
   the probes set down, not of four heaps of 50 boulders at each foot, and
   not of balls and shards (8 by 12 by 20 cm) thrown level at the walls
   from outside and from inside at 10, 25 and 50 m/s. On tiles two shards
   did, of 61 thrown out from inside the big dome at 10 m/s, lying more
   than 2 cm inside the drawn wall; nothing else.

   *Cost.* A physics frame, ms, unless said:

   | | tiles | standing |
   |---|---|---|
   | 256 boxes settling on the big dome | 2.93 | 0.44 |
   | 256 boulders, the same | 1.86 | 0.58 |
   | 256 balls, the same | 1.32 | 0.72 |
   | 90 boxes on the spires | 0.52 | 0.37 |
   | 36 boxes on the small dome | 0.60 | 0.28 |
   | 112 shards in flight at the big dome, 25 m/s | 1.23 | 0.65 |
   | 112 shards at the spires, 50 m/s | 1.51 | 2.13 |
   | 50 boulders heaped at the spires' foot, lying awake | 2.02 | 2.03 |
   | the same at the small dome's foot | 2.05 | 1.99 |
   | one cast at the spires, big dome, small dome, µs | 6.4, 5.6, 4.3 | 9.0, 5.5, 5.5 |
   | traversal planning walked at the big dome, median and 99th (the plugs still standing as stone) | 0.67, 2.54 | 0.61, 1.17 |
   | the same at the spires | 0.33, 3.31 | 0.32, 2.38 |

   Bodies on the stone cost less standing, because a hull against a
   compound's hulls costs more than a hull against a few triangles; a heap
   that mostly lies on the ground costs the same. Two rows go the other
   way and neither shows in a frame: a cast at small or spiky stone meets
   24 to 50 triangles where the tiles' ground gives 3, and is 1 to 3 µs
   dearer, and shards at 50 m/s past the spires sweep more triangles.
   Nothing costs anything in either arm while nothing is near. Drawn, the
   big dome whole is 328,000 triangles at its finest and its tiles
   579,000, for the faces each cut adds.

   *The player*, the plan driving: light hits the meter read, and how much
   the body's vertical speed churned (the sum of its changes, m/s).

   | | tiles | standing |
   |---|---|---|
   | inside the big dome, held against its wall 6 s, then the far wall 4 s | 301, 7.7 | 2, 0.3 |
   | from outside, into the wall | 15, 20.1 | 2, 4.6 |
   | past it, meeting the wall aslant | 7, 2.8 | 3, 5.8 |
   | over the small dome | 5, 16.6 | 2, 15.1 |
   | through the spires | 10, 10.4 | 4, 12.2 |

   Every crossing went the same way in both, ending up to 3 m apart by
   how far the body slid along a wall; none snagged. Pressing on tiles
   reads as a light hit every frame, the welded body giving and coming
   back; pressing on standing stone is still.

   *Reading against K2.* Standing beats tiles on the engine's view of fit
   wherever tiles are out, and matches them where they are not, at an
   equal or lower frame cost in every row a frame shows. K2 is not met;
   the recommendation is to build phase 3.

   *What the spike found that phase 3 carries:*
   - **The colliding surface is its own reduction of the look**, made by
     the simplifier to the tolerance and measured, baked once and kept
     with the look. It is not a drawn level, and not the finest.
   - **Glass must be hit.** The spike first stood the plugs as stone,
     and the player stopped at a glazed doorway they burst through on
     tiles (why, and what was built: "Held solids"); a hull's misfit on a bubble (12 cm) also read as the tiles'
     until the glass was taken out of both arms.
   - **Nothing pushes a body out of standing stone**, as nothing pushes
     one out of the ground: of 200 boulders let fall half over the big
     dome's wall, some begun inside it, 12 ended in the stone (20 on the
     tiles, the glass still in both arms then). What a break makes must
     be made in the open.
   - **What the spike did not build or try:** breaking (a blast does
     nothing to standing stone), the hand-over from standing to pieces,
     a member on hits, the composite (the meshes sit inside
     `TerrainWorld`), a surface of the stone's own (it borrows rock's),
     `edge_rounding_at` (the ground's voxel is answered for stone meshed
     exactly), and every reader that asks the ground directly and not
     through `StaticGeometry` (water, stains, probes, a spawnable's foot).
     `level_check --fit` was not built: the spike's own tool gauges the
     engine's view.

   **Gate A, answered (2026-12-18).** Stone held to the ground collides as
   its triangles; what comes loose collides as hulls. The surface is a
   collider shape on the outcrop's own body, not a member of static
   geometry as the spike had it, so that the rock stays a body and a
   surface that moves can be added later.

3. **Held solids,** on today's runtime. In order, each with its tests:
   1. **The shape.** The new variant, its triangle index, bounds and rank;
      an arm that refuses it wherever it must not be reached; its hull
      required beside it for mass and envelope.
   2. **Held is static.** The call that changes a body's type, welds
      inactive while held, the terrain anchor's release, outcrops created
      static, and the eleven decisions.
   3. **The pair.** A convex collider against a surface in the body
      narrowphase, through the patch routines; one surface for the whole
      stone at this step. Spike A's fit and cost rows are measured again.
      - *K4.* If a frame costs more than today's tiles in the rows spike A
        won, the work stops here and the route is reconsidered (a held
        surface served beside terrain, as the spike had it, is the
        fallback).
      - *K4, answered (2026-12-19): not triggered.* A static body with one
        surface for the whole stone, 3 cm, against today's welded tiles, on
        spike A's level, glass off in both. A physics frame, ms, median of
        six runs, quick profile, other programs open on the machine:

        | | tiles | surface | ratio |
        |---|---|---|---|
        | 256 boxes settling on the big dome | 2.62 | 0.89 | 0.34 |
        | 256 boulders, the same | 1.67 | 1.00 | 0.60 |
        | 256 balls, the same | 1.25 | 0.96 | 0.77 |
        | 90 boxes on the spires | 0.48 | 0.39 | 0.82 |
        | 36 boxes on the small dome | 0.58 | 0.31 | 0.52 |
        | heap lying at the spires | 2.12 | 2.09 | 0.98 |
        | heap lying at the small dome | 2.05 | 2.08 | 1.02 |

        The last row is inside the runs' spread. While that heap falls, its
        first 2 s cost 5% more than on tiles, which is outside it. Boxes
        come to rest sooner on the surface, so part of their gain is fewer
        awake; per awake body the big dome's is 0.46. On the big dome a
        surface on a body costs 1.3 to 2 times what the spike's stone
        inside terrain did. Every body that came to rest touching the
        surface was within 3 cm of the drawn stone (2.6 at worst) and none
        ended inside; on tiles, up to 11.7 cm. Shards, casts, planning and
        the player are not measured until the queries are built.
   4. **Queries:** the surface in `cast_sphere`'s sweep and in
      `raycast_bodies`, and in continuous collision's sweep.
      - *Built (2026-12-19).* A cast, a ray and a fast body meet a static
        body's surface where they meet the same triangles as terrain, and
        name the body. Before, of 24 balls of 5 cm thrown at a surface, 6
        went through at 10 m/s and 21 at 40 and 80; now none does.
      - A query costs what it costs on terrain, within 5%: on a dome of
        14,040 triangles, µs each, a 5 cm ball cast 0.5, 2 and 10 m takes
        4.8, 21 and 254, and a ray 1.8, 8.9 and 123. Casts in a world with
        no surface in it measured 2 to 4% slower than before the step
        (10 m: 5.65 to 5.88 µs); a physics frame did not.
      - Open, on terrain and surfaces alike: continuous collision sweeps
        what is fast for its bounding radius, not its thickness, so at
        10 m/s a thin plate or rod can still pass through.
      - For step 5: its impacts name the body and no collider, so not the
        tile.
   5. **A surface per tile,** with seams known and caps, and its triangle
      count against the single reduction's. Tiles sized by the loose
      tolerance.
      - *Surfaces, seams and caps built (2026-12-19).* `Division::cut_off` cuts as `fracture::sever_look` and
        `split_look` cut a look, so a cut look's tiles and its surfaces'
        are the same. `Division::surface` is a tile's surface given which
        others have left, and `neighbours` those to ask for again when one
        does (0.1 to 0.3 ms each).
      - Why reduced whole, then cut: reduced tile by tile, every border
        edge would have to be kept as it is drawn, 95,516 of them on the
        big dome.

        | | whole | tiles | their own | bordering | fit, cm proud/sunk |
        |---|---|---|---|---|---|
        | big dome | 13,892 | 112 | 24,306 | 17,473 | 2.16 / 2.12 |
        | small dome | 1,620 | 16 | 2,832 | 2,029 | 1.04 / 1.28 |
        | spires | 5,196 | 42 | 9,428 | 5,167 | 1.22 / 2.65 |

      - *Cost, against K4's rows.* ms a physics frame until at rest, median
        of six runs, the three arms taking turns at going first:

        | | hulls | whole | tiles | tiles/hulls |
        |---|---|---|---|---|
        | 256 boxes on the big dome | 1.93 | 0.62 | 0.86 | 0.45 |
        | 256 boulders, the same | 1.20 | 0.74 | 0.85 | 0.71 |
        | 256 balls, the same | 1.23 | 0.83 | 0.92 | 0.74 |
        | 90 boxes on the spires | 0.48 | 0.40 | 0.42 | 0.87 |
        | 90 boulders, the same | 0.54 | 0.46 | 0.55 | 1.01 |
        | 36 boxes on the small dome | 0.60 | 0.30 | 0.30 | 0.50 |
        | 36 boulders, the same | 0.34 | 0.31 | 0.38 | 1.12 |
        | heap lying at the small dome | 2.07 | 2.11 | 2.12 | 1.02 |

        Small tiles cost more than their hulls under boulders, by 0.04 ms;
        that heap's first 2 s of falling cost 4% more, as on the whole.
      - *Seams.* Over a flat sheet and down a valley, at 1.5 and 8 m/s, a
        box and a ball sent along go over tiles as over the whole, to
        0.1 mm and 0.04°; landing flat on a seam is another matter (see
        "Held solids"). On the domes a tumbling box does not: it parts from its path
        on the whole by more than one started 0.1 mm away does, riding
        0.8 cm higher on average. Of 6,972 poses it took, 5 had a contact
        the whole would not give. The rest is that each tile keeps four
        points where the whole keeps four in all; given eight, the whole
        does the same.
      - For step 6: a face of a thin wall is ruled out by the face it
        stands back to back with (`solid_side`) only when both are one
        tile's.
      - *Time.* The big dome reduces in 2.2 s, from 10.8, and divides in
        0.1. `sculpt_looks` does both, on the threads that sculpt a level's
        looks.
   6. **The hand-over:** a collider's shape swapped in place, hulls clipped
      to their cells, the weld's release, an island leaving whole or
      split; what the swap means to cleaving (`cleave` leaves a struck
      surface as it is), a piece's volume (its solid's) and a glass hole's
      radius.
      *The engine's part is built* (2026-12-19): the calls under *The
      hand-over* above, and the compound's and the anchor's use of them.
      *Outcrops stand on them* (2026-12-19): the owner of the tiling, the
      glass and the cleaving are under "Held solids" above, and the debug
      overlay draws what stands. Open: an island that leaves keeps its
      tiles' hulls, however many.

      Against the welded hulls it replaced, in the `quick` profile:

      | | welded hulls | static skins |
      |---|---|---|
      | a ball of 10 cm radius cast at the spires (1.2), off what is drawn, 95th and worst, cm | 7.2, 14.8 | 0.5, 0.7 |
      | the same at the thorns (1.0) | 4.6, 7.9 | 0.4, 0.7 |
      | the same at the big dome, its glass in both | 9.6, 12.1 | 9.6, 12.1 |
      | the same at the big dome's stone, its glass taken out | | 0.4, 1.0 |
      | a blast that frees 7 tiles of the big dome, its frame and the next, ms | 7.5, 23.8 | 14.1, 1.7 |
      | one that cleaves more, freeing 6 and 7 | 23.1, 26.9 | 27.9, 1.9 |
      | laying out the big dome ahead, then spawning it, ms | 1,850, 1,260 | 5,600, 9 |
      | loading the test arena and drawing it once, s, middle of three | 14.3 | 12.8 |

      Blasts near, on and under 11 rocks freed the same tiles but for a few
      at the domes, and 300 and 1,500 kg balls broke off what they had to
      within a piece or two a side.
   7. **The fit gauge reads a surface's triangles.** *Built* (2026-12-20).
      `fit_probe` and the catalogue gauge read what a body touches as it
      stands (`fit::Standing`): the triangles of a held tile, the solid of
      anything else. A compound's parts alone are gauged by their solids, as
      the loose pieces they would be. A tile's triangles are an open shell, so
      a held solid is gauged whole; and bodies of it that a blast parted and
      left standing are one row, since nothing walls the seam between them.

      The catalogue's outcrops as they stand, cm proud / sunk, every 2 cm:

      | | by their solids | by their triangles | the same, glass out |
      |---|---|---|---|
      | Dome | 12.1 / 3.9 | 1.9 / 3.9 | 1.9 / 2.5 |
      | Egg | 14.0 / 4.7 | 1.8 / 4.7 | 1.8 / 1.8 |
      | Spires | 16.0 / 8.4 | 2.2 / 1.8 | |
      | Horns | 12.3 / 3.1 | 1.6 / 2.1 | |
      | Thorns | 12.9 / 3.5 | 1.1 / 1.6 | |

      The arena's eight fall from 8.4 to 19.1 proud to 1.4 to 2.4; its big
      dome is 13.7 sunk before and after, at the glass in its foot. What is
      left past 3 cm is glass, drawn past the ball it collides as. The ceilings
      as they stand fall from 16.5 / 8.5 to 2.5 / 5.0; part by part nothing
      moved (19.6 / 35.0).

      `fit_probe <level>` is what `level_check --fit` was to be, for every
      body of a level, so no second tool is built. Neither it nor anything
      else gauges the terrain, or where a cast stops and a small body rests
      (`Probed`).
   8. **The topple test and the creak.**
      *Half of it is built* (2026-12-20): for footings, as *Footings* under
      "Held solids" above says. Of 24 tiles in the ground of the big dome,
      their bonds cut, 10 were squeezed up by more than 0.1 m, at most 0.90;
      with footings 3 were, at most 0.33, and with bedding none is. Judging the big dome costs 0.1 to 0.2 ms in the
      frame its ground goes (`release`); the frame after it is let go of takes
      14.5 ms, 6.6 of them physics and 7.5 its looks drawn again. What is let
      go of in the ground is held there, not squeezed up (bedding, as above).
      Open: lone bonds as supports.
   9. **Tough against knocks after the first break.** *Built* (2026-12-20), as
      "A rule of thumb for loose pieces" says. The plan was a factor on bonds
      alone, which changed nothing: cleaving had to take it too.

   The four scenarios of `COLLIDER_FIT_OPTIONS.md` are scenario tests
   (`src/footing/scenarios/play.rs`), each stepped with nothing hanging and no
   piece leaping at any frame. `fit_probe <level>` gauges every body of a
   level as it is touched. What they and the runs around them leave open:

   - **A dome with two of its three legs blasted away does not look as if it
     fell.** The topple test lets go of it, but it sits down on its own rubble
     and the stubs of its wall and stays level, 2 cm lower. Of seven such
     domes at scales 1 to 3, the grenades broke one up, one leant 10°, four
     stayed level and one was not let go of. Grenades at the rubble bring it
     down.
   - A horn comes off in two or three pieces, broken by the blast that fells
     it: its own tiles are bonded hardly harder (1,200 N·s/m²) than its neck
     (1,100).
   - A big spire severed at its neck often stays standing on the flat cut,
     loose, until something pushes it.
   - The stone a first grenade frees from a dome can stay wedged where it was,
     so the dome looks whole but for its seams.
   - The dome at 3.5, and most rocks at 2.0, are let go of when dug on one
     side, and do not move (*Known limits*, above).
   - On slopes of 15° and 25°, 30 of 32 rocks at about 1, dug from uphill,
     downhill and across, go over or down into the hole, each with 95 % or
     more of its mass in one piece. Two of the spires are let go of and stay.
   - Riding a rock down, or standing on one as it lets go, gives the player
     light blows only. A 3 t spire falling on them knocks them down; a 2.5 t
     horn coming down on their head at 4 m/s does not.

   **Gate B: is the runtime worth rebuilding?** The list is the battery's
   failing cells, the baseline's comparisons and what play shows: pieces
   that are two lumps, breaks over budget, a blast that frees every cell
   singly, a whole solid that costs too much for want of a cover. Each
   item is first tried on today's runtime, which has bonds by area after
   phase 2. Phases 4 to 6 go ahead for what is left, a kind at a time, and
   a kind whose row passes does not move. An empty list ends the work
   here.
   - Spike B, for what is left: `ImpulseCut` offline on the graphs of a
     dome, a solid standing stone, a bridge and a pane, with a picture of
     each result, its cells coloured by island. Whether the chunks look
     right is judged by eye.
   - *K3.* If spike B's pieces are wrong or its cost shows in a frame, the
     rule starts as a threshold per bond in the new units, behind the same
     trait.
4. **The graph, for stone.** `BondGraph`, cover, `Lodging`, the rule and
   support on one outcrop, beside today's runtime and judged against the
   baseline. Then `Grouper`, `Fate` and `WorldBudget`, every outcrop and
   terrain's fragments; `Cracker`'s caller and the two budgets go.
5. **Polytopes.** Blocks and ice (`Wedges`), glass (`Craze`, held edges as
   `held`), timber, the table and the bridge (`Seams`, `Strata`). Each
   bevelled look is decided by its measured `Fit`. `cleave` and glass's cell
   making go.
6. **Sheets and plants.** Creature shells and bubbles (`Sheet`, `Fiat`);
   trees.

## Done

The aim is that the next author does not repeat these mistakes, and that
breaking works for every kind of thing with no work per object. Neither is a
number. Each is held by a test that stands in for it, and two counts say
whether the tests are being kept honest.

### A new object cannot make these mistakes

- **Nothing opts in.** The catalogue gauge, the refusal and the battery run
  over every kind of spawnable. A kind none of them reaches fails a test.
- **Seeded faults.** Every mistake found so far is written on purpose into a
  fixture. Each either cannot be written through `BreakableDesc` and the
  fitter, or fails a check with its number:

  | Fault | Where it was met |
  |---|---|
  | Two parts' regions overlap, so a look and its colliders are owned apart | The horns and their ring |
  | A hull bridges an opening | The big dome |
  | A capsule shorter than it is wide | The ring's rods |
  | A look worn away from its collider | The menhir's tip |
  | A look with open edges | Most sculpted looks |
  | A piece in two lumps | Goal 2 |
  | A sliver | Goal 2 |
  | Bonded hulls that overlap, or freed neighbours that start flush | Goal 2; shards frozen by CCD |

  The score is faults caught of faults seeded, and it is all of them. A
  mistake met later is seeded before it is fixed.
- **The artist trial.** At the end of phase 2 and of each later phase, a
  fresh agent is given `src/app/spawnables/README.md` and a brief for an
  object it has not seen: three briefs, of kinds the framework covers by
  then. The brief tells it to escalate when a step does not fit. Recorded
  for each:
  - whether it passed every check on its first run;
  - the lines it wrote that are not the look, against today's outcrop
    counted the same way (`laid.rs` and `shell.rs` alone are 773);
  - whether it changed the framework, worked round it, or escalated.

  A workaround or an escalation is a gap, and is closed in the framework,
  not in the object.

### Breaking works for every kind

One battery, a scenario suite of its own (`breakage_scenarios`, stepped
through `app::breakage`): a row for each kind, a column for each insult, the
same checks in every cell, and no test code per object.

- **Kinds:** flat glass, a glass bubble, a convex block, timber, a small
  sculpted stone, the big dome, a terrain boulder, a creature's shell, a
  tree.
- **Insults:** a light knock, a heavy blow, a grenade close by, a grenade
  further off, its footing carved away, small hits one after another.
- **Held in every cell, once the pile sleeps:**
  - every loose piece holds the loose tolerance against its own look,
    gauged where it lies;
  - the drawn-gap audit: along each held contact's normal the two *drawn*
    surfaces are no further apart, and no deeper in each other, than the
    tolerance and the floor (the player is reported apart);
  - no piece is two lumps, none is a sliver, and bonded hulls do not
    overlap;
  - nothing stands unheld;
  - mass is conserved, flinders and dust counted;
  - bodies per break, colliders per body and loose bodies stay in budget;
  - the blast frame's physics time and the time to sleep stay inside the
    times stated with the baseline;
  - proportion, judged by order and not by number: a light knock frees
    nothing, no insult frees more than a harder one of its kind, a grenade
    close by frees something from anything that can break, and on a kind
    that chips each small hit frees between 1 and k pieces.

A new kind is a new row and gets every column. The battery first runs on
today's code in phase 2, where its failing cells are gate B's list.

### Also held

- **The gauge** fails on its known-bad cases, in both views.
- **Feel.** Crossing a dome costs no more speed and no more snags than flat
  ground, by the traversal summary's measures.
- **Looks.** Caps are watertight at every level of detail. A pattern does
  not move when a piece comes off.
- **Cost.** The worst blast on the busiest level stays inside a physics
  time, a cast time and a draw re-merge time stated with the baseline.
  Every level's designs build within the load budget. Budgets hold under
  `physics_fuzz`.
- **Routes.** Each replaced route is gone, and its object fits better or
  costs less by the numbers above.
- **Phase 3:** every shipped level holds the held tolerance plus the
  floor, by `fit_probe <level>`; terrain too, which nothing gauges yet. A
  big dome whose footing is carved away comes down as at most the break
  budget in bodies. The four scenarios of `COLLIDER_FIT_OPTIONS.md` pass: chipping by repeated
  blasts, the last leg, the neck, and the ground blasted away.
- **Through gate B:** the same broken bonds give the same colliders in any
  order. A blow is attributed to the same leaf whatever is lodged. A
  regroup conserves mass, centre of mass and each neighbour's bond area.

### Two counts

- **Exemptions.** The length of decision 10's list, reported at each gate.
  It should fall as routes are ported and stay flat as objects are added.
  If it grows with each new object the framework has failed, whatever the
  tests say. At the end of phase 1: 27 kinds let off and 17 not gauged
  (`fit_probe --catalogue` prints the 44), 9 files by hand on purpose and
  33 that predate the fitter.
- **Fixes after landing.** How many collider or fracture fixes the next
  real object needs once it is in. Only the trial estimates this
  beforehand, so it is tallied as it happens.

### By eye

Whether a break looks right is not a number. At each gate there is one
contact sheet per kind, before and after each insult, rendered headless and
accepted or refused by eye, as the block families were. The eye is the
agent's doing the work and a fresh agent's who has not seen the code; the
sheets go to the maintainer with the verdicts, to overrule.

A sheet is frames of the real game: the thing whole, and ten seconds after
a grenade dropped beside it, from the same camera and again from one a
quarter-turn round and low, since one camera cannot tell a piece lying on
the lawn behind from one hanging in the air:

```bash
render_perf --snapshot before.png --seconds 0.5 --eye X,Y,Z --look X,Y,Z
render_perf --snapshot after.png --at X,Z --drop-at 0.5 --seconds 10 --eye X,Y,Z --look X,Y,Z
render_perf --snapshot side.png --at X,Z --drop-at 0.5 --seconds 10 --eye X2,1.2,Z2 --look X,Y,Z
```

**The baseline, the arena's outcrops as phase 1 left them:**

| Form | Verdict | What the eye sees |
|---|---|---|
| Dome, scale 1 | Good; the bar | Eight or so thick curved shards round a crater, wall thickness showing, fresh stone on the cut faces. Reads as a broken pot |
| Egg | Refused | A flattened heap of plates lying through one another, thin as card: the plates' colliders are smaller than the plates, so they sink into each other and the ground |
| Horns with a ring | Refused | The crown comes off with a horn as a disc on its root, like the bell of a trumpet, and leaves the base scooped. The ring goes to dust whole. Cut faces are the skin's colour |
| Spires | Refused | The scoops where spikes came off read well, as conchoidal breaks. Their rims are saw-toothed, and each spike carries a thin brim of the base's skin. The base, its ground carved, falls over whole |
| Dome, scale 3.5 | Refused | One slab of wall two metres across stands out of the dome like a hatch ajar, its edges ruled straight. Glass a metre from the blast is whole. Eleven tiles are too few to take a bite from |

Three causes cover the refusals: tiles laid by a rule that does not know
the outcrop's size (the big dome), colliders made beside the look and not
from it (the egg), and a limb's region drawn as a ball round its root (the
horns, the spires). Phase 2 is judged against this table as well as the
numbers.

**After phase 2's tiles** (every outcrop's stone sculpted whole, limbs cut
off at their necks, base and limbs laid in tiles by the stray rule at
12 cm), the same five, same cameras, same grenades. Whole, none shows a
seam: a limb and its base are one skin until they break.

| Form | Verdict | What the eye sees |
|---|---|---|
| Dome, scale 1 | Good, still | Thirty or so thick curved shards strewn in an arc round the crater, one stretch of wall still standing. Smaller shards than before and more of them; less of a broken pot, more of a broken wall |
| Egg | Accepted | Thick blocks of stone strewn round the crater, each with a curved outer face and flat fresh breaks. The card-thin plates are gone: they were the faces drawn across the hollow at each cut |
| Dome, scale 3.5 | Accepted | A breach a couple of metres across low on one flank, blocks of wall tumbled in it, the rest standing with its glass whole |
| Spires | Accepted | The near side of the plinth comes away in a heap of angular blocks, the far side stands with its stumps, and the spikes lie about whole or in wedges, each cut clean across its neck with fresh stone on the cut. No brims, no saw-teeth |
| Horns with a ring | Accepted | The mound stands in its crater with a corner knocked off. The horns lie by it, whole, curved and tapering, cut clean at the root. The ring lies in short round lengths |

A first try, in which a solid base's tiles cleaved as a shell's do, turned
the whole plinth to crystal wedges in one frame of 300 ms; it was refused
on both counts, and a solid base's tiles now part only along their cuts.

**The second eye** (a fresh agent given the sheet and no code) passed four
and refused the spires for one thing, which was a fault: the top of the
middle spike hung in the air over the broken plinth. A limb was bonded to
the one base tile nearest its root, so it stayed on that tile when the
tiles under it went. It is now bonded to every base tile it stands on,
found as tiles of one tiling are found to meet, and a test holds every
root to the two tiles it joins. Rendered again from two sides, nothing
hangs. What else it saw, none of it built against yet:

- Every break is a ruler-flat plane meeting untouched skin at a razor
  edge: sawn tiles, arch bricks, a polygon for a breach, crystals for a
  plinth's rubble, ovals where a horn came off. A fracture face wants a
  rough surface and a crumbled rim. This is the largest fault in all
  five, and a cutter that wanders is the cure.
- No size hierarchy: the pieces of any one outcrop are within a factor of
  two of each other. A break wants two or three pieces that still read as
  part of the thing, a middle tier, and crumbs.
- The rubble has lost what marked the rock: the egg's pitted skin hardly
  shows on its blocks, a rock made of spikes leaves two pieces that read
  as spike, and the ring, the most recognisable shape there is, leaves an
  arc and crumbs.
- The ground where a rock stood, and the skin beside a breach, are
  spotless; glass an arm's length from a breach is whole.
- One still at ten seconds from one side cannot judge a flight or see the
  blast side. A sheet wants a second camera and a frame a third of a
  second in.

## Where this departs from what was asked or settled

- **Today's outcrop code is replaced, and today's runtime is not.** The
  first measurements fault how pieces and colliders are made, not how bonds
  are judged. The cheapest repair would patch the outcrop's files where
  they stand. That leaves the next author to state a solid four times
  again, so the build side is built first and the outcrops move onto it.
- **A rule is reworded, not reversed.** `CLAUDE.md` had "nothing breakable
  is a static body". A held solid is now static in type while its weld
  holds, and still breaks when hit and falls when its ground goes, so the
  rule reads "nothing is static that cannot break or fall". The spike
  stood stone beside terrain; the plan does not.
- **Rules of thumb stand in for physics, by choice.** The topple test is
  not statics and a hollow part never falls whole. A true arch and a ride
  down on a falling shell are given up for now.
- **The second half is not committed to.** Phases 4–6 replace working
  routes, and pass gate B first, a kind at a time.
- **Part of done is a trial, not a test.** The artist trial costs tokens and
  each run is three samples. It is run at gates only, and its result is
  evidence, not proof.
- **The player is not evidence about terrain.** Gameplay tests with the
  player mix row 11 into every result. Some of terrain's reported misfit may
  be the capsule. The audit keeps them apart; closing the player's gap
  belongs to foot placement, not here.
- **The shape view says nothing about a mesh collider.** A mesh against
  itself measures zero. Holding every representation to "the same gauge" is
  only meaningful with the engine view, which is why it exists.
- **Terrain keeps its own release.** One law for bonded things; the carve for
  the field.
- **Flat glass and plain boxes already fit.** They stay on `cleave` and
  glass's own cells unless their rows of the battery put them on gate B's
  list.

## Open questions

- **Does `PartGraph` take a bond per leaf contact, by its area?** Its API
  looks like a match and I have not tried it. Phase 2 depends on it.
- **What a whole body of a hundred fitted cells costs**, with no cover to
  keep it coarse while unbroken. Phase 2 measures it; it is the first
  evidence for both gates.
- **What the fitter needs of a cell beyond a bound.** Step 3 parts halves
  into connected lumps. If that needs the region, the fitter cannot sit
  below `breakable` as decision 9 has it.
- **How the refusal tells a hand-made collider:** by source, as
  `app/sculptures.rs` tells a hand-built mesh, or by a mark the fitter
  leaves on what it makes.
- **Three causes not traced:** why the weathering takes 15 cm off an egg's
  tip, why a voussoir is 35 cm proud, and why a tile's look reaches 1.25 m
  from its hull. The first is fixed by fitting to the look whatever the
  cause, and the third goes with `Tiling`. A voussoir's hull has to keep
  the faces its arch stands on, so its cause is traced before anything is
  fitted.
- **Is the margin's rest gap to be removed?** T1 is real and is the whole
  of the floor. The one-line trial removes it and unsettles six tests of
  2809, a tall light column and a knocked arch among them. T2–T7 are not
  shown by any measurement so far.
- **What a surface on a body costs.** Spike A showed the mesh path carries
  sculpted triangles at 50 to 180 a square metre, at an equal or lower
  frame cost, for stone inside terrain with no body. One surface for a
  whole stone on a static body also costs no more than its tiles, but for
  a small heap falling at its foot (K4). A surface per tile is measured
  under phase 3's step 5: cheaper in most scenes, up to 12% dearer for
  boulders on the small dome.
- **The eleven decisions of a body that is static while held**, and the
  fifteen of a shape that is not convex, are listed by the audit and taken
  in the steps that build them. None is thought to threaten the plan.
- **What being held gives up.** A held solid cannot rock, settle or pass a
  load on. An outcrop cannot today either: its weld has no give and no
  limit (`def.rs:280`). I have not checked the other welds, nor how a held
  solid on terrain that moves should behave; it is probably loose there.
- **The topple test's numbers.** For footings they are settled, and a test
  holds that every outcrop of the catalogue stands as built. What a lone
  bond may lose is not.
- **How many pieces a true fit makes.** Holding loose pieces to 3 cm means
  a whole dome coming down is over a hundred hulls. What today's tiles
  cost, on the arena after the fix below (`fit_probe --blast`, quick
  profile, one run each):

  | Blast on | Pieces | Still after | Its frame, breaking | Worst physics frame after |
  |---|---|---|---|---|
  | Dome, scale 3.5, east | 9 | 2.0 s | 34 ms | 5.7 ms |
  | Dome, scale 3.5, west | 9 | 1.3 s | 23 ms | 6.5 ms |
  | Dome, scale 3.5, south | 0 | 0.6 s | 8 ms | 6.6 ms |
  | Dome | 17 | 3.3 s | 8 ms | 4.1 ms |
  | Egg | 45 | 8.4 s | 39 ms | 8.6 ms |
  | Dome, scale 0.6 | 33 | 1.8 s | 23 ms | 6.1 ms |

  A pile now sleeps within seconds, so what is left is the blast's own
  frame (cutting looks and making bodies, 8 to 39 ms) and a few
  milliseconds of physics while pieces fly. Forty-five pieces is already
  8 s and 8.6 ms; a hundred would need neighbouring freed tiles to leave
  together, the smallest to be flinders, or the making spread over frames.
  If none of that is enough the loose tolerance has to give, and a piece at
  rest could then collide as its triangle surface until it is woken.
- **Pecking.** If damage is ever built up on bonds, it needs a floor, or a
  small thing thrown a hundred times fells a tower.
- **A held group has no mass in `ImpulseCut`.** It takes no rigid share, so a
  standing five-tonne stone parts at its foot under the same blast as a post
  with the same foot, though that blast would move it at under half a metre
  a second. Today's unbreakable weld hides this. A held leaf's own inertia
  probably has to take its share first; spike B's standing stone shows
  whether it matters.
- **Rough cells are not convex.** With `roughness` above zero a cell's hull
  reaches into its neighbour, against "bonded hulls do not overlap". Either
  the hull is clipped to the seam's mean plane, or rough seams are drawn
  and not collided.
- **`ImpulseCut` is unproven.** Adding magnitudes overstates opposed loads;
  ignoring moments understates a lever. Whether its chunks look right, and
  how two `hold` values tune, is spike B's to show.
- **Loops of parts.** The topple test cannot fail an arch by its thrust or
  a cantilever by bending. A solve over a skeleton of big members and their
  joints would; it is only worth building for structures made of members.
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
- **Rooted trees.** A triangle surface for the wood, or hulls as now? The
  crown's core and `FoliageDrag` assume a body.
- **A hit's impulse on an immovable side** (`HitSide::impulse_through`).
  `Hit` already carries what the pair's solve passed (`carried`) and an
  infinite mass for a side that cannot move (`src/physics/hit/event.rs`).
  A held body is a body, so `HitSide` has one to be built from; whether its
  figures are right while it is immovable is not checked.
- **Very big stone as lattice.** At scale 3 and above an outcrop's skin is
  about a fine voxel. Carving it might then be the better medium.
