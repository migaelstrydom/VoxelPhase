# Phase 3 audit: a triangle-surface collider on a held body

Read-only audit of branch `outcrops` (591ad9b5), 2026-12-18. Verdicts: **NR** never reached, **NB** needs a new branch, **ND** needs a decision. List 2: **S** static side, **D** dynamic side, **ND** needs a decision.

## Read this first: where the brief's framing does not fit

1. **"Immovable" is cheaper as a body-type switch than as a held state.** Of the 53 places in List 2 that ask whether a body can move, 42 should take the static side, none the dynamic side, and 11 need a decision. The doc counts sixteen such places; there are about fifty (16 `is_static()`, about 35 `is_dynamic()`/`inv_mass` tests). If a held body is `BodyType::Static` while held, and is turned back to `Dynamic` when the weld goes, all 42 static-side rows hold with no edit. The engine has no `set_body_type` today, but adding one is a small change next to editing fifty sites. That route has traps of its own, listed in the List 2 ND rows: weld rows going to 1/0 (row 27), `recenter_on_colliders` skipping static bodies (row 9), `split_off` always making dynamic pieces (row 46), and wake on hand-over (row 29).
2. **The readers that take `&dyn StaticGeometry` do not need a merged view.** Camera clearance, traversal strips, `WorldCaster` (ledge sensor), `section_capture`, suspension casts and creature rush all cast through `PhysicsWorld::cast_sphere`, which sweeps bodies as well as terrain (`BodySweep`, `src/physics/sweep.rs:654-672`). Flinders' rays, aim, grab and foot probes go through `raycast_bodies` (`world.rs:1928`). They see held surfaces once those two body paths learn the surface (List 1 rows 24, 28). Camera clearance also needs the held body to count as static (`scenery_only`, List 2 row 35).
3. **There is no mesh shape and no reusable body-side triangle index.** `collision/triangle_tree.rs` gives distance, closest point and ray winding, but no region query and no neighbours. Terrain's adjacency is private to `src/terrain/adjacency.rs`. The surface needs its own index that answers `query_region(aabb) -> MeshPatch` with `neighbors` filled in.

## Summary

### Counts

| List | Verdict | Count |
|---|---|---|
| 1 (shape kind), 55 rows | never reached | 23 |
| | needs a new branch | 17 |
| | needs a decision | 15 |
| 2 (can it move), 53 rows | static side | 42 |
| | dynamic side | 0 |
| | needs a decision | 11 |

These `match`es over `ColliderShape` are exhaustive, so the compiler will find them once the variant exists: `collider.rs` (5 methods), `shape_view.rs` (3), `dispatch::shape_rank`, `sweep::cast_against_collider`, `world::raycast_bodies`, `rest_pose`, `fluid_drag` (2), `silhouette`, `pressure`, `buoyancy` (2), `foliage/drag` (2), `fit/shape_surface` (2), `gjk_patch::face_planes` and `bench_viewer`.

These are silent (`_ =>` or `let … else`): they would quietly do the wrong thing with a surface: `dispatch::generate_manifold` (falls to GJK/EPA), `dispatch::generate_mesh_manifold` (falls to `gjk_patch`), `requires_gjk_fallback`, the SAT-cache match, `sweep::cast_against_triangle`, the mover `let … else` in `cast_against_collider`, `sphere_inside`, `ccd/static_sweep`, `sweep_clamp`, the debug overlay, `cleave::plan::hull_of` (returns `None`, so the tile is severed whole) and `glass::pane::polygon_of`.

### Pieces of work, smallest first

Piece A comes first: everything else uses it. After that, the order is by size.

| # | Piece | Files |
|---|---|---|
| A | **Shape plumbing.** The variant, behind `Arc`. Its own triangle index with neighbours and a `query_region`. Bluntness, bounding and footprint radius, `query_aabb`. `shape_rank` puts it highest. Explicit arms that cannot be reached in `generate_manifold`, `generate_mesh_manifold` and `support`. A constructor that requires bulk mass and envelope (the hull beside it), with `Volume` refusing a surface. Arms in the bench viewer and debug overlay. An entry in the colliders door test | `physics/collider.rs`, `physics/bulk.rs`, `collision/shape_view.rs`, `collision/dispatch.rs`, new `collision/` index, `bin/bench_viewer.rs`, `physics/debug.rs`, `app/colliders.rs` |
| B | **Scene queries.** The sweep obstacle branch (triangles from the surface, front faces only, `cast_against_triangle`). The ray branch in `raycast_bodies` (`collision/ray_triangle.rs`). A choice for `sphere_inside` (`TriangleTree::winding` can say "inside"). This covers camera, traversal, ledge, suspension, rush, flinders, aim, grab and foot probes | `physics/sweep.rs`, `physics/world.rs` |
| C | **CCD against a held surface.** The body sweep's target, through static_sweep's per-triangle routine fed from the surface. A choice on the box refinement | `physics/ccd/dynamic_sweep.rs`, `physics/ccd/static_sweep.rs` (extract the routine), `physics/ccd/sweep_clamp.rs` |
| D | **Held means immovable.** A type switch, or a flag at each List 2 site. Welds inactive while held. Recentre and wake when it lets go. Split pieces that keep a weld stay held. Release in `TerrainAnchorSystem`. Outcrops created held | `physics/body.rs`, `physics/world.rs`, `physics/constraint/expand.rs`, `physics/split.rs`, `fracture/systems.rs`, `systems/terrain_anchor.rs`, `app/spawnables/outcrop/def.rs` |
| E | **Hand-over and breakage readers.** Swap a collider's shape in place, keeping its `ColliderHandle` (no such API exists; attach and detach make new handles). Drop its cached manifolds, bump `pose_epoch`, wake what rests on it. `piece_volume` from the hull. Cleave the hull beside it. The glass hole radius. Caps on the neighbouring tiles' surfaces | `physics/world.rs`, `physics/pipeline/manifold.rs`, `fracture/systems.rs`, `cleave/plan.rs`, `cleave/systems.rs`, `glass/systems.rs`, `app/spawnables/outcrop/*` |
| F | **Gauge.** Measure a held tile's surface against its look, or gauge only its hull | `fit/shape_surface.rs`, `fit_probe/floor.rs`, `fit_probe/survey.rs` |
| G | **Narrowphase pair.** Route surface pairs to patch generation by reusing `shape_vs_static` and `collider_vs_static`, generalised over a patch source. Keep surface pairs out of the GJK cache and out of the normals debug assert. Speculative contacts as the static path makes them. Contact identity and which tile a contact names (see below) | `physics/narrowphase/dynamic_contacts.rs`, `physics/narrowphase/static_contacts.rs`, `physics/narrowphase/speculative.rs`, `physics/pipeline/manifold.rs`, `physics/pipeline/pair.rs`, `collision/contact.rs`, `physics/hit/recorder.rs`, `fracture/contact_blow.rs` |

### Readers that take terrain as `&dyn StaticGeometry`

| Reader | Where its geometry comes from | Sees held surfaces? |
|---|---|---|
| Camera clearance `camera/clearance.rs:222` | `cast_sphere(Scenery)`: terrain plus bodies that are `is_static()` | After piece B, and only if held counts as static |
| Traversal strips `traversal/strip_scenery.rs:28`, `planning.rs:301`, `physics_caster.rs`, `world_caster.rs:82` | Terrain triangles cached in `SceneryView`, handed to `cast_sphere(Settled)`, which also sweeps bodies | After piece B. Footing (`world_caster.rs:96`) reads today's welded outcrops as Loose |
| Ledge probes `character/ledge/*` | Through `WorldCaster` | After piece B |
| `section_capture` | Through `PhysicsCaster` | After piece B |
| Suspension casts `constraint/suspension/cast.rs:55` | `cast_sphere(Everything)` | After piece B |
| Creature rush and melee `creature/rush.rs:120`, `melee.rs:196` | `cast_sphere` | After piece B |
| `WorldCaster::edge_rounding_at` `world_caster.rs:53` | Terrain only for static hits; 0 on bodies | Fine: a surface is not voxel-rounded |
| CCD static sweep and patch cache `ccd/static_sweep.rs`, `ccd/patch_cache.rs` | Terrain only | Bodies go through `dynamic_sweep`: piece C |
| Static narrowphase `narrowphase/static_contacts.rs` | Terrain only | By design: the held pair is a body pair |
| Debug patch overlay `physics/debug.rs:361` | Terrain only | No |
| Spawn placement (`mesh_surface_height_at` in `app/spawnables/*`, `app/creatures/*`) | Terrain heights | No: nothing can be authored to stand on an outcrop |
| Water field `water/geometry/rasteriser.rs:684` (`is_mesh_solid_at`) | Terrain solidity | No, the same as welded outcrops today |
| `level_check` placement and disturb (`placement.rs:248`, `disturb.rs:188`), `fit_probe` lying and floor (`lying.rs:60`, `floor.rs:159`) | Terrain | No (tools) |

### What threatens the plan, or makes it larger than it reads

1. **Per-tile pairs against one body-wide index.** The dynamic narrowphase as it stands takes "one pair per (convex collider, surface collider)" with no restructuring. The per-collider sweep-and-prune gives the pair. `ManifoldKey(collider_a, collider_b)` (`pipeline/manifold.rs:50`) keys it. The SAT and GJK caches are keyed by collider handles and are not used. `PairHeader.collider_a` names the tile, so hits, `contact_blows` and cleave name the right tile. A per-tile patch, though, cuts the neighbours at every tile seam: the seam filter (`collision/mesh/seam_filter.rs`) and crease contacts see each seam as an open edge, and a collider over a seam gets two manifolds. The doc's alternative, "one index over all its tiles … neighbours across tiles", means **one pair per (convex collider, held body)**. That needs four changes:
   - de-duplicating the tile pairs the sweep-and-prune yields;
   - a body-keyed `ManifoldKey` (today `collider_a: None` means terrain);
   - a per-contact owner, because `PairHeader` carries one `collider_a` but a manifold over a seam touches two tiles. The owner would run through `ContactPoint` → `SolverContact` → the hit recorder → `contact_blows`;
   - or, instead of the last two, a "context-only" class of triangle in `filter_patch` (neighbours without contacts) for per-tile pairs.

   Each of these is new machinery, not "a new branch".
2. **Contact identity across frames.** Patch `FeatureId`s are `PatchTriangle::key()`, a hash of the world-space vertex bits (`collision/mesh_patch.rs:36`). They stay stable only while the held pose is bit-identical from frame to frame. A static body is never integrated, so its pose holds. A dynamic body flagged held must have velocities zeroed and no integration, or warm-starting is lost every frame. At hand-over the cached mesh features match nothing; drop them with `manifold_cache.remove_collider`.
3. **Cost.** Terrain contacts are generated in parallel (`static_contacts.rs:61`, rayon). The dynamic pair loop is serial (`dynamic_contacts.rs:156`). Patch query plus seam filter per pair in that loop is a new serial cost. The doc already plans to measure it first.
4. **The hand-over needs a shape swap that keeps the `ColliderHandle`.** PartGraph parts, `PartLooks`, `BrittleSolid`/`Cuttable`, `GlassBubbles` and `contact_blows` are all keyed by collider handle. `attach_collider` and `detach_collider` (`world.rs:1054`, `1079`) are the only way to change a collider today, and they make new handles.
5. **A rigid world weld on an immovable body is a division by zero.** `constraint/primitives.rs:91` builds eff_mass = 1/(Σ inverse masses + compliance), and the outcrop welds have compliance 0 (`outcrop/def.rs:282`). Welds must be inactive, or their rows skipped, while held. `held_by_world` (`world.rs:2323`) then stops listing the body, which changes the hit recorder's `backed` (List 2 row 11).
6. **Behaviour changes that come with "immovable".** Today a welded outcrop is dynamic. The camera passes through it (`scenery_only` needs `is_static`, `sweep.rs:742`), traversal reads it as Loose footing (`world_caster.rs:96`), and it takes blast shoves (`world.rs:547`). Held-as-static changes all three. The blast change is harmless: fracture's `kick` gives each piece its own full share when `BlastMotion` is `NONE` (`fracture/systems.rs:374`).
7. **Outcrops hold more than tiles.** Glass bubbles are colliders on the outcrop body today (`outcrop/laid.rs:376`); the plan makes each one a body of its own, which is a change to how outcrops are created. Brittle tiles cleave through `hull_of`, which returns `None` for a surface (`cleave/plan.rs:194`), so a struck held tile would be severed whole without notice.
8. **Nothing is serialised.** No serde on `ColliderShape`, `ColliderDesc` or `BulkShape`.

---

## List 1: places that depend on a collider's shape kind

| # | Site | What it does | Verdict for a surface on a held body |
|---|---|---|---|
| 1 | `physics/collider.rs:23` enum; clones at `narrowphase/collider_state.rs:113`, `ccd/dynamic_sweep.rs:204`, `ccd/candidate.rs:135`, `sweep.rs:717` | The shape type, cloned into per-frame snapshots | NB: new variant, data behind `Arc` as hulls are |
| 2 | `collider.rs:40` `default_bluntness` (read by `hit/recorder.rs:306`) | Sharpest feature, for hit severity | NB: `CORNER_ROUNDING`, as for a hull |
| 3 | `collider.rs:48`, `:73` `compute_mass` and `compute_inertia`; fallback in `Collider::new` `:351-358` | Mass and inertia from shape and density unless bulk declares them | ND: a surface has no volume. Require bulk mass (`BulkShape::solid` of the hull) at construction, so these are never called, and make the arm unreachable |
| 4 | `collider.rs:88` `projected_area` | Area facing a flow | NR, given row 7: reached only through envelope `Volume`s |
| 5 | `collider.rs:111` `bounding_radius` (readers: `dynamic_contacts.rs:137`, `static_contacts.rs:106`, `speculative.rs:47`, `ccd/candidate.rs:95`, `debug.rs:306`, `grab/probe.rs:167`, `glass/systems.rs:349`, `fire/light.rs:135`, `systems/render.rs:146`) | Reach from the collider's origin | NB: the tile's reach from its triangles |
| 6 | `collider.rs:121` `footprint_radius` | XZ radius | NB: the same as row 5. The only body-collider reader is row 45 |
| 7 | `physics/bulk.rs:36` `Volume.shape: ColliderShape`; `:75` `MassPart::new`; `:385`/`:395` `envelope`/`mass_parts` fall back to the collider's shape | Mass parts and envelope | ND: `Volume` takes a convex-only shape, or a surface without declared mass and envelope is refused. With that, rows 29-36 are NR |
| 8 | `collision/shape_view.rs:31` `query_aabb` (readers: `collider_state.rs:51`, `collider_bounds.rs:81`, `sweep.rs:111`, `ccd/dynamic_sweep.rs:62`, `debug.rs:360`) | World AABB | NB: the tile's local box, transformed (as a hull's `box_center`/`box_half_extents`) |
| 9 | `shape_view.rs:70` `support`, `:93` | GJK support | ND: a surface has none. Make it unreachable (panic); answering with the hull's support would collide as the hull without notice |
| 10 | `shape_view.rs:146` `support_face` | Face for EPA clipping | NR: only on convex pairs; same guard as row 9 |
| 11 | `collision/dispatch.rs:42` `generate_manifold` (`_ =>` GJK/EPA at `:177`) | Convex-pair dispatch | ND: route surface pairs out before dispatch (row 18), and make the fallback refuse them |
| 12 | `dispatch.rs:192` `shape_rank` | Which side is body A | NB: the surface ranks highest, so the held body is A and mesh-to-shape normals run A→B |
| 13 | `dispatch.rs:205` `generate_mesh_manifold` (`_ =>` `gjk_patch`) | Convex shape against a patch | ND: a surface as the *shape* would reach `gjk_patch` without notice; add an explicit unreachable arm. The convex side's arms are the terrain routines, reused as they are |
| 14 | `collision/mesh/gjk_patch.rs:89` `face_planes` | Convex side's planes | NR: the convex side only |
| 15 | `discrete/hull_hull.rs:57`, `discrete/hull_obb.rs:55`, `hull_capsule` | Hull fast paths | NR: reached only from hull arms |
| 16 | `narrowphase/dynamic_contacts.rs:169` SAT-cache match | Cache for box and hull pairs | NR (`_ => None`) |
| 17 | `dynamic_contacts.rs:182`, `:242` `requires_gjk_fallback` | Allocates a GJK warm-start entry | NB: true for any surface pair; exclude them |
| 18 | `dynamic_contacts.rs:191` call to `generate_manifold` | Pair contacts | NB: surface pair → the surface's triangles near the convex view's `query_aabb` as a `MeshPatch` → `filter_patch` → `generate_mesh_manifold`. Existing routine: `static_contacts.rs:167` `shape_vs_static`, given a patch source in place of `StaticGeometry` |
| 19 | `dynamic_contacts.rs:211` → `speculative.rs:29` `time_of_impact` (`gjk_raycast`) | Speculative contacts | NB: predict as `collider_vs_static` does (`static_contacts.rs:106-116`: move the view, query again, `rewind_to_now`, `merge_uncovered`). Existing routine |
| 20 | `dynamic_contacts.rs:214`, `:268` `normals_point_from_a_to_b` debug assert | Normal against the line between collider centres | NB: skip for surface pairs. A tile's centre says nothing about a non-convex surface's normals; the assert would fire in a hollow |
| 21 | `dynamic_contacts.rs:293` `make_pair_header` (`collider_a`); `hit/recorder.rs:288`; `fracture/contact_blow.rs:102`; cleave `hit.child` | Which collider a contact names | ND: which tile a manifold names (threat 1) |
| 22 | `pipeline/manifold.rs:50` `ManifoldKey`; `collision/mesh_patch.rs:36` `PatchTriangle::key` | Contact identity across frames | ND: per-tile pairs key as they are; a body-wide pair needs a new key. Feature keys need a bit-stable held pose (threat 2) |
| 23 | `narrowphase/static_contacts.rs:38-176` | Terrain contacts | NR: a held body never starts static pairs. This is the template for rows 18-19 |
| 24 | `physics/sweep.rs:169` `cast_against_collider`, including the mover `let … else` at `:174` | Sweep a shape onto a body collider | NB: an obstacle surface → its triangles in the swept bounds, front faces only, `cast_against_triangle` (`:139`, as in the terrain loop `:675-690`). Covers `cast_sphere` (camera, traversal, ledge, suspension, rush) and `BodySweep::cast` |
| 25 | `sweep.rs:263` `sphere_inside` (`solid_bodies`) | Start-inside test | ND: `_ => None`, so a sphere starting inside held stone goes unreported. Answer with `TriangleTree::winding`, or test the hull beside it |
| 26 | `sweep.rs:305`, `:363`, `:429` hull and box helpers | Closed-form sphere casts | NR |
| 27 | `sweep.rs:703` `mover_shapes` | A body cast as a mover | ND: no caller casts a held body (`level/drop.rs` casts loose ones). Refuse, or cast its hulls |
| 28 | `physics/world.rs:1964` `raycast_bodies` (probes, `raycast_excluding`, `raycast_as`, `ProbeTarget`; flinders `flinders/flinder.rs:103`, aim `aim/probe.rs:45`, grab `grab/probe.rs:201`) | Ray against body colliders | NB: ray against the surface's triangles (`collision/ray_triangle.rs`) |
| 29 | `world.rs:724` `reach` | Envelope reach | NR (envelope) |
| 30 | `physics/fluid_drag.rs:60`, `:214` | Drag coefficient, area, furthest point | NR (envelope) |
| 31 | `physics/silhouette.rs:314` | Blast and flow silhouette | NR (envelope) |
| 32 | `physics/pressure.rs:80` | Centre of pressure | NR (envelope) |
| 33 | `water/buoyancy.rs:130`, `:308`, `:796` | Submersion | NR (envelope; held bodies are skipped anyway, List 2 row 38) |
| 34 | `foliage/drag.rs:239`, `:401`, `:452`, `:485` | Leaf drag sampling | NR (envelope and foliage volumes) |
| 35 | `systems/water.rs:273` | Wake footprint | NR (envelope) |
| 36 | `world.rs:1835` `recompute_mass_properties`, `:502` `impulse_on_colliders`, `:519` `mass_centre_of` | Mass and blast share | NR (collider mass and envelope from bulk) |
| 37 | `ccd/candidate.rs:95`, `:135` | CCD candidate radius and shape | NR: a held body is never a candidate |
| 38 | `ccd/dynamic_sweep.rs:55-73`, `:204` | Sweep entries include every collider | NR beyond row 8 (bounds) |
| 39 | `ccd/dynamic_sweep.rs:243` `sweep_pair` (`gjk_raycast` against the target) | Body-pair CCD | NB: an obstacle surface → per-triangle sweep as `ccd/static_sweep.rs:63-` (`sweep_shape_against_static` and the sphere fallback), fed from the surface. Header `body_a` = held, `collider_a` = tile |
| 40 | `ccd/static_sweep.rs:33` | Terrain CCD | NR |
| 41 | `ccd/sweep_clamp.rs:167`, `:202` box refinement keyed on `body_a == None` | Full manifold for a box clamped onto terrain | ND: a box clamped onto a held surface gets one point and pivots. Extend the refinement to the surface's patch, or accept it |
| 42 | `physics/rest_pose.rs:56` | Resting face of a one-collider body (`level/drop.rs`) | NR |
| 43 | `physics/debug.rs:400` collider overlay `_ => {}` (`:306`, `:358` NR) | Debug drawing | ND: whether to draw surfaces |
| 44 | `physics/collider_bounds.rs:75-81` | Scene-query index bounds | NR beyond row 8 (and the `pose_epoch` bump on a shape swap, row 52) |
| 45 | `glass/systems.rs:276` `radius_of` (the striker's `footprint_radius`) | Hole size a striker punches | ND: a pane landing on a held tile would punch a hole the tile's size. Use a contact-patch radius for a surface |
| 46 | `glass/systems.rs:333`, `:349`, `:412`, `:551`, `:738`; `glass/pane.rs:95` `polygon_of` | Glass cells | NR: glass keeps hulls, and the plug is its own body |
| 47 | `cleave/systems.rs:256` → `cleave/plan.rs:194` `hull_of` (`_ => None`) | Cleaving a brittle block | ND: a struck held brittle tile is severed whole instead of cleaving. Cleave the hull beside it; a cleaved piece that stays held needs surfaces made for it |
| 48 | `fracture/systems.rs:390` `piece_volume` (`compute_mass(1.0)`) | Debris budget ranking | NB: the volume of the hull beside it |
| 49 | `creature/shell.rs:541`, `:581`, `:704`, `:736`; `foliage/leaf_core.rs:269`; `level_check/rest.rs:672`; `physics/split.rs` tests; `fit/hull_fitter.rs`, `fit/shapes.rs`; spawner and creature constructors | Creatures, plants, fence posts, builders | NR |
| 50 | `character/grab/probe.rs:167`, `fire/light.rs:135`, `systems/render.rs:146` | Bounding radius of a first or dynamic collider | NR: held bodies are excluded by `is_dynamic`, and they carry no fire |
| 51 | `fit/shape_surface.rs:19`, `:40` (outside distance, surface samples); `fit_probe/floor.rs:170`, `fit_probe/survey.rs:230` | The fit gauge | ND: gauge a held tile's surface against its look (new: triangle distance, area samples), or gauge only its hull |
| 52 | `world.rs:1054`, `:1079` attach and detach only | Changing a collider | NB: an in-place shape swap that keeps the handle, drops cached manifolds, bumps `pose_epoch` and invalidates drag area (threat 4) |
| 53 | `app/colliders.rs:262` source-text door test | Where colliders may be made | ND: list the surface constructor, so a surface is made only from a look |
| 54 | `bin/bench_viewer.rs:553` exhaustive draw match | Bench drawing | NB: an arm (draw triangles, or nothing) |
| 55 | `app/spawnables/outcrop/def.rs:707`, `:723` test helpers ("a tile is a hull") | Test reads tile hulls | NB: read the hull beside the surface |

## List 2: places that ask whether a body can move

| # | Site | What it decides | Held body takes |
|---|---|---|---|
| 1 | `physics/body.rs:314-324` `is_dynamic`/`is_kinematic`/`is_static` | The root of every row below | ND: a `Static`↔`Dynamic` type switch makes 42 rows hold with no edit; a held flag means editing each one |
| 2 | `body.rs:649` `set_mass_properties` | Non-dynamic bodies get inverse mass 0 | S |
| 3 | `body.rs:667` `integrate_forces`, `:775` `integrate_velocities` | Integration | S |
| 4 | `world.rs:547` `apply_impulses` | Blast shoves on dynamic bodies only | S. `BlastMotion` becomes `NONE`, and fracture's `kick` (`fracture/systems.rs:374`) then gives each piece its own full share |
| 5 | `world.rs:580` `create_body` | Starts asleep if dynamic | S |
| 6 | `world.rs:889` `set_body_velocity`, `:931` `set_body_drive` | Refuse static bodies | S |
| 7 | `world.rs:1530` CCD `pre_states` | Skips static bodies | S |
| 8 | `world.rs:1687` force accumulation (air, providers) | Zeroes non-dynamic bodies | S |
| 9 | `world.rs:1797` `recenter_on_colliders` | Returns early for static bodies | ND: tiles leaving a held body leave its origin off its centre of mass. Recentre (and recompute mass) when it is released, before it moves |
| 10 | `world.rs:1951` `probe_bodies` `skip_static` (grab) | Sensing probes skip static bodies | S |
| 11 | `world.rs:545` `is_held_by_world`, `:2323` `held_by_world` → `hit/recorder.rs:64`, `:201` `held` | Hits against an anchored body count as backed | ND: with welds inactive while held (row 27), held bodies drop out. The effective mass is infinite anyway, but harm and fracture read `backed` |
| 12 | `narrowphase/scope.rs:56` `role` | Static bodies are only touched | S |
| 13 | `narrowphase/collider_state.rs:40`, `:118` `is_mobile` | Pair skipped if neither side moves | S |
| 14 | `narrowphase/dynamic_contacts.rs:136`, `:154` | Speculative band; sweep-and-prune needs a mobile side | S |
| 15 | `narrowphase/static_contacts.rs:50` | `ignores_static` and role | S (`ignores_static` is redundant while held) |
| 16 | `ccd/candidate.rs:72`, `:143`; `ccd/sweep_clamp.rs:86` | No CCD for static bodies; `ignores_static` | S |
| 17 | `solver/pgs_ngs.rs:116` | Contact-generation positions of movable bodies | S |
| 18 | `solver/contact_row.rs:60` | `ImpulseResponse` dynamic or static | S |
| 19 | `solver/body_pair.rs:87`, `:99` (inverse mass × shock scale), `:142` `is_kinematic_static` | Pair masses | S |
| 20 | `solver/solver_bodies.rs:51-66` | Impulses only where inverse mass > 0 | S |
| 21 | `solver/solver_islands.rs:66` | Islands join only movable bodies | S |
| 22 | `solver/position_correction.rs:195`, `:221`, `:345`, `:531` | Position correction and write-back | S |
| 23 | `position_correction.rs:866`, `:899` | Impact damping of dynamic bodies | S |
| 24 | `shock_propagation/contact_graph.rs:66`, `:75-76`, `:112`, `:166` | Ground nodes and depth. Today an anchored dynamic body is depth 0 | S (ground) |
| 25 | `shock_propagation/statics_gate.rs:353` `is_ground` | Immovable means not dynamic | S |
| 26 | `shock_propagation/warm_start_remap.rs:105` | Remaps only dynamic bodies | S |
| 27 | `constraint/primitives.rs:91` (eff_mass = 1/(Σ inverse masses + compliance)); `constraint/expand.rs:37` | The world-fixed weld's rows | ND: compliance 0 with an immovable body gives 1/0, so inf or NaN rows. The weld must be inactive, or its rows skipped, while held |
| 28 | `sleep/islands.rs:47` | Sleep islands join dynamic bodies | S (they break at held, as at terrain) |
| 29 | `sleep/manager.rs:117` | Wake spreads only from dynamic and kinematic bodies | S. The hand-over must wake bodies resting on a tile that leaves, or on the rock when released (piece E) |
| 30 | `sleep/manager.rs:182`, `:203` | Sleep candidates | S |
| 31 | `hit/recorder.rs:351` `effective_mass` | Only dynamic sides count | S (infinite, as terrain) |
| 32 | `physics/contact_work.rs:129` | Work done on dynamic bodies | S |
| 33 | `drive/allowance.rs:190`, `:374`; `drive/medium.rs:70` | Drive reaction onto a partner | S |
| 34 | `constraint/suspension/cast.rs:72` | Suspension partner (not static) | S |
| 35 | `physics/sweep.rs:742` `scenery_only` (`is_static`) | Camera clearance sees static bodies only | S. Today the camera passes through welded outcrops |
| 36 | `sweep.rs:744` `slower_than` | Non-dynamic bodies are always seen | S |
| 37 | `physics/debug.rs:342`, `:387` | Overlays skip static bodies | ND: held rocks' colliders would stop being drawn |
| 38 | `water/buoyancy.rs:92`; `systems/physics_sync.rs:322`, `:385`; `systems/water.rs:264` | Buoyancy, water sleep, wakes | S |
| 39 | `foliage/drag.rs:252`; `foliage/rustle.rs:146` | Leaf drag and rustle | S |
| 40 | `traversal/world_caster.rs:96` `footing` | Loose or Fixed footing | S (Fixed). Today it is Loose |
| 41 | `traversal/section_cache.rs:173` | Cache invalidation by moving bodies | S |
| 42 | `character/ledge/probe.rs:101` `bears` | Whether a lip bears a hanger | S |
| 43 | `character/grab/probe.rs:154`; `grab/actions.rs:281` | Grabbable | S (not grabbable) |
| 44 | `creature/rush.rs:135` | Rush targets | S |
| 45 | `systems/out_of_world.rs:62` | Fell out of the world | S |
| 46 | `physics/split.rs:36` `BodyTraits::body_desc` (always dynamic), used by `split_off` (`world.rs:1124`) | Type of a split-off piece | ND: a piece split off a held body that takes a weld stays held; one that takes none is dynamic, with hulls |
| 47 | `fracture/systems.rs:302`, `:316`; `fracture/components.rs:41` | Piece `ignores_static` only if it took ties | ND, with row 46 |
| 48 | `systems/terrain_anchor.rs:57-63` | Release: remove welds, `set_ignores_static(false)` | ND: release must also end held (type or flag), swap every tile's surface for its hull, recentre and wake |
| 49 | `systems/terrain_anchor.rs:95-130` `AnchorShareSystem` | A split piece takes its welds | ND, with row 46 |
| 50 | `app/spawnables/outcrop/def.rs:231-237`, `:282-291` | Outcrops created dynamic, `ignores_static`, world-fixed welds (compliance 0, f32::MAX) | ND: create held, with welds inactive |
| 51 | Other welded spawnables with `ignores_static`: `menhir.rs:159`, `rock/def.rs:172`, `fence_post.rs:154`, `fountain/tower.rs:675`, `seesaw.rs:384`, `pump.rs:285`, `pendulum.rs:278`, `plants/bodies.rs:202` | Each holds its own weld or joint | ND: held is opt-in. Those on joints that move must stay dynamic; rigidly welded menhir, rock, post and tower could be immovable too |
| 52 | Tools: `level_check/rest.rs:234`, `level_check/disturb.rs:188`, `physics_perf/runner.rs:78`, `physics_fuzz/structure.rs:102`, `character_viewer/driver.rs:392`, `level/drop.rs:201` | They look at bodies that can move | S |
| 53 | `glass/jolt.rs:39` | Pane body has mass | S (not reached by stone) |
