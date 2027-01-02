# Physics Engine Architecture

How the rigid-body engine in `src/physics/` (with collision primitives in `src/collision/`)
steps a frame, what each stage owns, and the invariants that are easy to break. This
describes the engine as built. The documents listed under "Related documents" record the
reasoning behind individual parts.

Each file's `//!` header is the authority on its own details. This doc is the map that
connects them.

## Boundaries

- **No ECS, no rendering, no terrain types.** The engine is handle-based
  (`RigidBodyHandle`, `ColliderHandle`, `ConstraintHandle` over generational arenas).
  `systems/physics_sync.rs` is the only ECS glue.
- **Static geometry comes through a trait.** `StaticGeometry::query_region(aabb)` returns
  a `MeshPatch` (triangles plus local adjacency), and `StaticGeometry::surface` names what
  each triangle is made of. Queries run from several threads at once, so implementors are
  `Sync`. Terrain implements it; the engine never sees chunks, segments or voxels.
- **Gameplay asks for motion through the drive seam** (`physics::drive`), never by
  writing velocities each frame. See "Drive" below.
- **Media see a body's bulk, not its colliders.** Water, buoyancy, drag, splash and blasts
  read `RigidBody::envelope()`, and mass properties read `mass_parts()`. Both sum the
  body's colliders, each standing for itself (a triangle surface by its solid) unless it
  declares a `BulkShape` (`bulk.rs`,
  `ColliderDesc::bulk`) in its own frame, which then goes wherever the collider goes. A
  blast strikes each solidity among the envelope's parts times the union of those parts'
  silhouettes, summed and capped at the whole union (`silhouette::struck_area`).
- **Drag pulls towards the medium's motion.** A force provider's `MediumDrag` acts
  relative to the medium's velocity (a current, a falling stream) and to a spin it drives
  (zero in still water; where a stream strikes off centre, the spin at which the struck
  side moves with the water). `integrate_forces` relaxes the body towards both exactly,
  `v ← u + (v − u)·e^(−c·dt/m)`, so drag far stiffer than a body's mass or inertia carries
  and turns it at the water's pace and never past it.
- **Media add up.** Every provider's force, torque and medium on a body accumulate; two
  media combine into one as stiff as both, pulling towards their stiffness-weighted
  velocity (`MediumDrag::combined`), which is exact for the linearised drags. A body only
  one medium drags (one provider, or the air alone) gets that medium's output bit for
  bit; one the air drags as well has the two combined.
- **The world has air** (`PhysicsConfig::atmosphere`, `atmosphere.rs`): the ambient
  medium, as gravity is the ambient force. Each substep starts every awake dynamic body's
  drag at the still air's, and providers' media combine with it. It matters only to
  bodies light for their size (a cardboard box, a clump of leaves, a big light crate);
  the air takes a grenade a couple of kilometres to slow by a factor of e.
- **Every fluid drags by one law** (`fluid_drag.rs`): `½ρ·Cd·A·|v|·v` over the silhouette
  the body shows the flow, and `½ρ·Cω·A·R³·|ω|·ω` for spin, its mean silhouette turning
  at its reach `R` about its centre of mass. Air and water call the same
  `DragArea::exposed`, water over the parts it covers. A body's drag is a property of its
  shape, not of how it is cut up (`DragArea::of`), measured on the first substep it is
  awake after its shape changes: the share of their own silhouettes its parts show,
  averaged over directions (the union of their outlines, `silhouette.rs`), which scales
  the parts' own silhouettes along any flow, exact for a body cut on a grid. Its drag
  coefficient is its parts' shapes', except where a collider's bulk declares one
  (`BulkShape::dragging_as`): a porous body, a clump of leaves bounded by spheres, drags
  as what it is in air and water alike. Tests of the solver's energy conservation
  (`physics_fuzz`, `stability.rs`) set `Atmosphere::VACUUM` themselves, since drag only
  takes energy away and could hide what a solver adds. `EnergyAudit` takes whatever world
  it is given, and `level_check`'s disturb pass runs it with the game's air, since it
  checks the game as it plays.
- **A blast strikes a body by the area it shows it.** `PhysicsImpulse::Radial`'s strength
  is an impulse per square metre (N·s/m²); a body is given that times its envelope's
  silhouette seen along the blast (`silhouette::exposed_area`), so a leaf and a boulder of
  a size are struck alike and the lighter flies further (though never faster than the
  blast's gas: `PhysicsImpulse::borne_by` leaves a body `(J/m)/(1 + J/(m·u))`, the
  gas's speed `u` falling off as the strength does), a plate edge-on is barely moved,
  a part behind another of the same body is shielded by it, and a gap between parts lets
  the blast through. Separate bodies do not shield each other. Fracture and glass read the loading per area (`PhysicsImpulse::loading_at`) as
  the blast's strength at a point. The shove acts at the centre of the blast's pressure on
  the envelope (`pressure::centre_of_pressure`), each part sampled across its bounds, so a
  plank struck at one end spins and a standing body struck at its feet is swept; the point
  does not see shielding, so a shielded part still draws it to itself.

## Bodies, colliders, constraints

- `RigidBody` (`body.rs`): `Dynamic`, `Kinematic` or `Static`. **Its origin is its centre
  of mass.** Detaching colliders (fracture, cleaving) breaks that until
  `PhysicsWorld::recenter_on_colliders` is called. Free rotation integrates the gyroscopic
  term implicitly (a few Newton steps), because the explicit form gained energy without
  bound on asymmetric bodies.
- `Collider` (`collider.rs`): a `ColliderShape` with a `ColliderMaterial` (friction,
  restitution, density). The shape (`collider_shape.rs`) is a `ConvexShape` (sphere, box,
  capsule or hull; `collision/convex_shape.rs`) or a `SolidSurface`: triangles, which are
  touched, and the convex solid that stands for them, which is weighed. Whoever asks what a
  collider touches gets a `ColliderView` (`collider_view.rs`) and matches on the kind,
  because collision dispatch takes only the convex one (`ShapeView`); whoever wants the
  solid asks `ColliderShape::solid()`. Colliders attach to and detach from
  bodies at runtime. `detach_collider` swap-removes, so collider order changes after a split.
- Collision filtering (`collision_filter.rs`): each body has a `CollisionFilter`
  (`RigidBodyDesc::filter`), the `Layers` it belongs to and the layers it meets, which its
  colliders carry. A pair makes contact only if each meets the other; the narrowphase,
  CCD and `BodySweep::cast` movers all check it. Queries
  are filtered as colliders (`SphereCast::filter`, `raycast_as`, `BodySweep::as_collider`):
  one cast for a body takes `PhysicsWorld::filter_of` it and touches what the body would
  (a suspension, the traversal planner's casts); one for no body looks for layers
  (`CollisionFilter::seeing`). Static geometry is in no layer and always
  solid. The engine names only `Layers::DEFAULT`; the game names the rest. A piece
  fracture frees keeps its body's filter.
- Constraints (`constraint/`): persistent definitions in an arena, `ConstraintKind` =
  `KeepUpright`, `KeepAttitude`, `Fixed`, `BallJoint`, `Hinge`, `FollowPoint`,
  `SpringSlider`, `MediumDrive`, `Suspension`. Each is expanded every frame into solver `ConstraintRow`s (`expand.rs`,
  built from `primitives.rs`). The enforcement mode is `Iterative` (PGS, optionally NGS) or
  `HardProjection` (a post-solve velocity projection). Compliance rules out hard
  projection. A constraint whose bodies are all asleep is skipped, and
  `ConstraintKind::permits_sleep` decides whether a constrained body may sleep.
- Springs (`constraint/spring.rs`): a `Spring` is stated by frequency and damping ratio
  against a reference mass, and `soft_step` turns it into a soft row's softness and bias
  rate (Box2D v3's soft step). Rows are expanded once a frame, so a spring row carries a
  `RowRefresh` and its bias is recomputed before every substep from the bodies' motion
  since (`solver/row_refresh.rs`); otherwise twelve substeps would all push with the
  compression the frame began with. `SpringSlider` uses it: a prismatic joint whose axis
  is sprung, all of its rows velocity-only because NGS would pin the anchors together and
  undo the travel.
- `Suspension` (`constraint/suspension/`): the raycast wheel of vehicle physics. A body
  held up on a push-only spring above whatever a per-frame sphere cast from it hits
  (`cast_suspensions`, before the narrowphase, waking a sleeping body it stands on), with
  a friction pair and a torsion row at the hit. Those rows carry a `CoupledBound`: their
  bound follows the spring row's live impulse, the pair as one Coulomb cone that includes
  the spring's own share along the surface. The hover sled's pods are suspensions. It is
  not a Support Set source: a body on suspensions is not "supported" for the drive, and
  `PhysicsWorld::suspension` readouts are what gameplay and visuals read.

## A frame

`PhysicsSyncSystem` drives a `Stepper`. The game uses `SequentialStepper` with a fixed
1/240 s substep and at most 12 substeps per frame (`FixedTimestep` clamps the accumulator,
which prevents a spiral of death). A frame is **one contact pass, then N substeps**:

```text
PhysicsWorld::update_contacts(dt, substeps)         once per frame
  ├─ sleep bookkeeping, wake events, one-shot impulses (explosions, strikes)
  ├─ cast_suspensions                                one sphere cast per awake suspension
  ├─ generate_contacts                               static, then dynamic; repeated for
  │     └─ narrowphase (+ speculative contacts)      bodies each pass wakes, until none do
  ├─ ManifoldCache::merge                            match by FeatureId → warm-start impulses
  ├─ drop manifolds between sleepers; record NarrowphaseOwnership per pair
  ├─ ManifoldConditioner::condition                  shock propagation: order + mass scales
  ├─ SupportResolver::resolve                        Support Sets (what holds each body up)
  ├─ stamp_non_support_grip, TractionPlanner::plan   drive targets written onto contacts
  ├─ ConstraintSolver::prepare                       expand constraint rows
  └─ CcdStrategy::begin_frame

PhysicsWorld::substep(dt)                            × N
  ├─ SubstepForceProvider forces (buoyancy), integrate_forces (gravity)
  ├─ apply_allowances                                the drive's non-conservative authority
  ├─ ConstraintSolver::solve                         velocity phase per island + NGS position pass
  ├─ ledgers: impacts, contact work, traction
  ├─ ManifoldCache::write_back / prune, constraint write-back
  ├─ ConstraintSolver::project_velocities            HardProjection constraints
  ├─ integrate_bodies                                positions and rotations
  ├─ CcdStrategy::run                                sweep fast colliders the narrowphase does not own
  └─ SleepManager::watch; after the frame's last substep, fall_asleep
```

**The central fact: contacts are generated once per frame but integrated over up to 12
substeps.** Every safeguard against tunnelling and every contact reference has to cover the
whole frame, not one substep. Speculative contacts, closing allowances, NGS's reference
positions, CCD's frame gate and narrowphase ownership all exist because of this, and so
do contact rows' lever arms, measured from each body's position when the frame's contacts
were made (`LeverOrigins`): from where it is now, a contact point falls behind a rolling
body through the substeps and its push spins it on.

## Narrowphase

`narrowphase/` produces `PairManifold`s (at most 4 points each, with a `FeatureId` per
point) into a `NarrowphaseWorkBuffer` that is reset once per frame.

**Scope** (`scope.rs`): only awake bodies start pairs. When a pass wakes a sleeping body,
another pass generates contacts for exactly the bodies it woke, until a pass wakes nobody.
A stack touched at the top is therefore solved whole, down to the ground, on the frame it
wakes, rather than one layer per frame.

**Against static geometry** (`static_contacts.rs`, in parallel per collider): query the
patch around the collider, then run the mesh pipeline in `collision/mesh/`:

```text
MeshPatch ──seam_filter──▶ FilteredPatch ──shape routine──▶ manifold
            merge coplanar      (faces + boundary/       sphere_patch, capsule_patch,
            triangles into      crease edges)            obb_patch, gjk_patch (hulls)
            convex quads                                  + crease_contacts, solid_side,
                                                            way_out
```

- Mesh contacts take the **face normal**, and depth comes from projecting the shape's
  deepest support point. GJK/EPA is not used against large flat polygons (the extreme
  aspect ratio makes it unstable).
- `solid_side`: a face whose plane the shape's centre has crossed still pushes while the
  centre is within reach behind it, unless a back-to-back face would push the shape out a
  shorter way. A shape always leaves solid on the side its centre is on.
- `crease_edges` / `crease_contacts`: convex ridges that no face contact reaches (a post's
  edge, a hilltop fold) push the shape out along whichever of its face normals clears the
  whole run of the crease.
- `corner_index`: what lies beside a face or carries on from a crease is looked up by shared
  corners, never searched for: a 28 m roof panel on ground a barrage has churned meets several
  thousand faces.
- `way_out`: a face or a crease claims a depth of more than a millimetre only of a shape
  that is in the solid: the shape meets it (or comes in under it through a face that runs on
  to it), and leaves the solid by no shorter way through a face the solid is convex towards.
  A shape standing beside a solid, under its top and across its brink, has no depth in it.
- `border`: a surface that is one tile of a larger one knows its neighbours' triangles at
  the seam (`TriangleSurface::bordered`). They make its seams flat or creased as they are in
  the whole, and what is past a seam is left to the neighbour; nothing ever touches them.
  Terrain's patches have none.
- `static_surface.rs`: friction and restitution come from `StaticSurface::meet`. Ground
  that yields (grass, sand) imposes its own grip; two rigid surfaces combine as two
  colliders do.
- A body with `ignores_static` skips static contacts and CCD. This is used for bodies
  welded to the world whose colliders are bedded in terrain.
- Ground holds what already stood in it, and does not push it out (`bedding.rs`). A body
  that comes to meet static geometry it did not meet before (`set_ignores_static(false)`,
  static made dynamic, a piece split off either) has each collider *bedded* as deep as it is
  then found. That depth is taken off its contacts with static geometry where they are made,
  so the position and velocity solves, the drives and the events all see one depth, and a
  contact less deep than the collider's deepest has the rest as a gap. Bedding only shrinks:
  to the deepest contact each frame, and to nothing once the collider is clear. One wholly
  under the ground has no contacts either, so `StaticGeometry::is_inside` tells the two
  apart. Pieces cut from a collider take its bedding (`bed_as`). A body begun or thrown into
  the ground is not bedded.

**Between bodies** (`dynamic_contacts.rs`): per-collider world bounds, widened over the
frame's travel for colliders in the speculative band, go through `SweepAndPrune`
(`broadphase/`). `collision/dispatch.rs` routes each pair to an analytic or SAT routine
(sphere/capsule/OBB combinations, `obb_obb`, `hull_obb`, `hull_hull`) and falls back to
GJK/EPA. Contacts are reduced to 4 by area (`contact_reducer.rs`).

Pairs are met in parallel, a batch at a time (`PairMeeter`, `pair_contacts.rs`), and the
batches are taken in the pairs' order, so the contacts do not depend on the threads; a pass
of one batch stays on its own thread. Each pair starts from what `PairCaches` remembers of
it from last frame: the axis that kept it apart, the direction GJK ended in. What the tests
find is kept for the next frame, and a pair no pass tested is forgotten.

**Speculative contacts** (`speculative.rs`): a pair that is not touching but will meet
within the frame gets a contact generated at its predicted meeting pose and carried back,
with the **gap** it still has to close. The solver lets the pair approach by that gap and
arrests it only beyond it (`solver/closing_allowance.rs`, recomputed every substep from how
far the bodies have moved), so the pair stops on arrival. A predicted contact without its
gap halts bodies in mid-air. Against static geometry a collider is predicted whether or not
it is touching already: predicted points on surfaces it does not yet touch join its present
ones (a ball rolling along the floor still sees the wall ahead), and the reducer shares the
four points out by surface.

## Manifold cache

`pipeline/manifold.rs` matches new contacts to last frame's by `FeatureId`, using proximity
as the tiebreak among points that share one. Matched contacts inherit their accumulated
impulses (warm start). A contact point survives `manifold_max_age` frames without a
narrowphase refresh before it is pruned.
This persistence is the single largest contributor to stable resting contact.

## Conditioning: shock propagation

`ManifoldConditioner` (`solver/conditioning.rs`) runs once per frame on the active
manifolds. The default is `ShockPropagationConditioner` (`solver/shock_propagation/`). It
runs a BFS outward from static geometry through the contact network (contacts within 45°
of vertical order it), orders manifolds top-down, and scales each pair's lower body so it
appears heavier (`shock_alpha` 0.3). Rigid two-body joints join the graph; a spring does
not (`ConstraintKind::stacks`): a sprung body made to look heavier stops what lands on it
dead instead of taking it into the spring.

- A single-body constraint (`KeepAttitude` on the player) does not make a body
  "ground". Only static geometry roots the BFS.
- Scaled impulses are not equal and opposite, but they move bodies exactly as physical
  impulses would that carry each withheld share down through the supports to the ground.
  Scaling is therefore energy-free wherever those impulses are a contact solution, and
  made energy where they were not: through a contact opening, past a support's friction,
  or past its edge. `StaticsGate` scales a pair only when its lower body is in static
  equilibrium on feasible impulses from its carriers, all the way down, and nothing
  immovable (a sleeper, say) presses on it or on what it holds up; `WarmStartRemap`
  rescales warm starts when scales change, which otherwise pops a stack up. Derivation
  and measurements: `docs/SHOCK_PROPAGATION_STATICS.md`.

## Solver

`ConstraintSolver` is the pluggable trait (`prepare`, `solve`, `write_back`,
`project_velocities`). The only implementation is `PgsNgsSolver` (`solver/pgs_ngs.rs`).

**Velocity phase, per island, in parallel.** `SolverIslands` (union-find over arena slots)
groups rows that share no movable body; static bodies never join islands. Each
`IslandSolver` gathers its own copy of its bodies' velocities (`SolverBodies`), builds
`ContactRow`s, warm-starts, iterates, and scatters velocities back after every island is
done. The result is independent of thread scheduling.

A pile is one island, so a big island is shared out as well (`TeamConfig`: from 60 manifolds,
up to six threads, 30 manifolds a thread at least). `Slabs` cuts it across its longer side, a
slab to a thread, and each body deals its manifolds tickets in the order they are solved: a
manifold is solved when it is its turn at both its bodies. That is all Gauss-Seidel's order
comes to, so the result is the same as one thread's bit for bit, shock propagation's
top-down order included, and thread counts and thresholds are only about speed. Handing
each batch of independent manifolds to the threads in turn was tried first and was slower: a
batch is a few microseconds, about what waiting for the last thread to finish one costs. Only
the velocity phase is shared out. Position correction is not: with everything about a contact
looked up once a substep, its iterations over 1,300 manifolds take 30 microseconds, too little to
wake a team for.

Most of a pile's solve is arithmetic, not waiting for memory. So every direction a contact
pushes in (normal, two tangents, spin) is worked out once a substep as an `ImpulseRow`: how to
read its speed off the pair's twelve velocities, and what a unit impulse does to them. Solving
a row is then a dot product and a scaled add, written to compile to vector instructions.

Within an iteration:

- **Normal impulses per manifold are solved together and exactly** (`normal_block.rs`). A
  manifold has at most 4 contacts, so the LCP is solved by trying sets of active contacts.
  Contacts are not solved one at a time, which converged slowly and left a phantom torque
  between close contacts.
- **Friction** (`friction.rs`): the tangential row is bounded by μ·N and driven toward
  `SolverContact::traction.target`. That target is zero for ordinary friction and nonzero
  for a drive.
- **Torsional** (`torsional.rs`): spin about the normal, bounded by μ·N·r. It is inert
  unless an actuator declares a patch radius.
- **Constraint rows** (`constraint_row.rs`), solved before contacts in slice order. A
  row converges where `J·v + bias` is zero, so a bias of `rate · error` closes its
  error. A rigid joint's rows carry no position bias: the position phase corrects its
  drift, as it does a contact's (`primitives::joint_bias_rate`). A compliant joint's
  bias is its spring. A ball joint's `anchor_velocity` is the speed its owner moves its
  anchor at, which the rows carry the body along at. A row with a `CoupledBound` (`coupled_row.rs`) is
  bounded by its load row's impulse as it stands, a pair of them through the same cone
  projection contact friction uses (`friction::project_onto_cone`).
- Restitution applies only above `restitution_velocity_threshold`. Warm starting is
  whole (`warm_start_scale` 1.0), and fast contacts are not warm-started.
- Iterations: base 3, plus extra passes earned by an island's hardest body (many contacts,
  or disagreeing normals) (`iteration_budget.rs`).

**Position phase.** NGS (`position_correction.rs`, contacts in `contact_correction.rs`) runs after the velocity phase with real
masses (no shock scaling), and corrects penetration beyond `slop` from the positions at
contact generation, with a per-contact correction-speed cap. It also corrects
`PositionAndVelocity` constraint rows and applies contact rolling resistance and damping.
It moves bodies without giving them velocity.

**Hard projection** then removes the velocity that `HardProjection` constraints forbid.

## Drive

How gameplay moves bodies honestly (`physics/drive/`, design in
`docs/TRACTION_DRIVE_DESIGN.md`). Gameplay sets a `DriveCommand` with
`PhysicsWorld::set_body_drive`. Its gameplay half (`DriveIntent`, `Actuator`) lives in
`src/drive/`.

```text
manifolds ──▶ SupportResolver ──▶ SupportSets ──┬──▶ Grounding (what characters read)
                                                ├──▶ stamp_non_support_grip
                                                └──▶ TractionPlanner ──▶ contact traction targets
DriveCommand ─┬─ support-anchored ──▶ traction targets (friction with a non-zero target)
              ├─ medium-anchored  ──▶ 6 world-anchored motor rows (platform motors)
              └─ allowance        ──▶ apply_allowances (jump, air steer: bounded, ledgered)
```

- **Support Set**: which contacts hold a body up, along the gravity axis.
  `grounding.rs` is its boolean projection, plus carry-over for sleeping bodies.
- **Support anchor**: a drive is friction with a target, so the reaction goes into whatever
  the body stands on (a platform is pushed back). Nothing holding the body up means no
  authority.
- **Medium anchor**: the reaction goes into the world, through ordinary constraint rows
  bounded by `max_accel·dt`, solved alongside gravity.
- **Allowance**: the one sanctioned non-conservative authority (jumping, air steering).
  It is opt-in, bounded per entity, and spent before the solve, so contacts still answer it.
  Edge-triggered verbs fire on the first substep only. A supported jump establishes its
  speed relative to what it pushes off, and gives a dynamic partner no more speed than
  the jumper gains: one instant impulse would otherwise fire a light partner (a
  trampoline bed) off at many times the jumper's speed.
- **A strike** (`PhysicsWorld::strike`) is a one-shot impulse on a body with no equal one
  on what struck it: a creature's blow, made up to what it is meant to give after its
  collision (`creature::Punch`). It is kept as a `Shove`, as a blast's is.
- The drive's two cheats (`drive_gain` > 1 and allowances) are measured in `TractionLedger` /
  `AllowanceLedger` and printed under F3.

## CCD

A safety net for motion the frame's contacts cannot catch. `CcdStrategy` is pluggable; the
default is `SweepClampCcd` (`ccd/sweep_clamp.rs`):

```text
                   ┌▶ static_sweep  (terrain) ──────────┐
                   │                                    ├▶ triangle_sweep ─┐
collect_candidates ┼▶ surface_sweep (bodies' surfaces) ─┘                  ├▶ clamp to earliest ──▶ solve contact
                   └▶ dynamic_sweep (convex colliders) ────────────────────┘
```

- **Gate**: a collider is swept if it outruns contact generation across one substep
  (`ccd_threshold` × radius) **or** across the whole frame (`ccd_frame_coverage` × radius).
  A body already clamped this frame is swept to the frame's end, however slow.
- **Ownership is per pair**: a pair with frame-start narrowphase contacts belongs to the
  solver until it drifts away from the separation its manifold was made at
  (`ownership.rs`). A grenade skimming the floor is still swept against the wall ahead.
- **Grazes at t≈0 are rejected** inside the per-triangle search (`is_tunnelling_hit`), so a
  body sliding along a surface is not frozen and a floor graze cannot mask a wall behind it.
  A graze is motion into the surface that a whole frame of would not carry past the
  contact margin: the narrowphase will not see the surface sooner. A triangle is judged by
  its face before its hit is by its normal: the edge of a flat sheet's next triangle can
  report a normal leaning back against the slide.
- **The bounding sphere is a fallback** for a shape whose own sweep misses, because that sweep
  does not turn it. It counts only on faces the body arrives at (30° or steeper); along
  the ground it would stop a slide at every rise ahead.
- Terrain's triangles and a static body's triangle surface are two sources for one search
  (`triangle_sweep.rs`). Static sweeps reuse a per-frame patch cache. Dynamic sweeps use the
  shared `SweepAndPrune` over swept bounds and `collision/continuous/` (analytic or GJK raycast).
- A freed piece exactly flush with a static neighbour is clamped at t=0. Spawn pieces with a
  hairline gap.

## Sleep

`sleep/`: `SleepTracker` counts substeps a body has been still, which means below both
velocity thresholds, **and** not moved in pose, **and** not speeding up. Pose matters
because NGS moves bodies without giving them velocity. Speeding up matters because a body
starting to fall from near a balance (a tall box just past its edge) stays under every
speed threshold for seconds; a body whose speed has risen through a whole window is not
still. Bodies long still fall asleep as a frame closes: an eighth of a second for one on
its own, a second for one touching others that can move, because a pile settles in fits and
stones asleep in a pause prop up what should have slid.

A pile sleeps and wakes a part at a time. `ContactLinks` remembers who touches whom, sleepers
included: they start no contacts, but do not move either. `Reach` says from it whom a moving
body keeps awake: what is within two contacts of it, what holds those up down to the ground,
and the whole of a tall stack any of that is in (a body more than five contacts above the
ground, and all it stands on). The rest sleeps on, and is ground to the solve
(`RigidBody::is_solved`, zero inverse mass) for the frame. Two things wake a sleeper besides:
losing a body that held it up, and a push from a driven body that friction under it would not
hold (`push.rs`), followed from body to body, so a row of crates moves whole. Pushes are
followed only from driven bodies, because the stones of a pile lean on one another for good.
A sleeper never awake has unknown contacts, and wakes when touched. A woken body starts with
no warm-start impulses: keeping them was tried, and piles settled more slowly, since the load
on a sleeper shifts while it sleeps.

Sleeping bodies start no contacts, are skipped by integration and CCD, and are also woken by `apply_impulse` /
`apply_angular_impulse` / `wake_body`, or by a drive being set. **Every created body starts
asleep.** Body-level impulse methods bypass the wake, so use `PhysicsWorld`'s methods.

## Outputs and diagnostics

- `contact_events()`: contacts this frame (narrowphase and CCD), emitted before the solve.
- `impacts()`: `ImpactLedger`, the normal impulse each body (and collider) received this
  frame, used by fracture, damage and grenade fuses.
- `contact_work()`: `ContactWorkLedger`, the work each contact did and on whom. Off by
  default; `EnergyAudit` uses it to catch energy the solver made up.
- `frame_profile()`: `FrameProfile` per `PhysicsStage`. Printed under `Physics/Time/` on F3.
- `raycast_excluding`, `probe_bodies`: queries used by sensing and foot placement.
- `PhysicsDebugger` (`debug.rs`) and env-gated solver diagnostics (`solver/diagnostics.rs`).

## Tools and tests

- `src/physics/bench_harness/`: `PhysicsBenchScenario`s run headlessly by
  `run_scenario()` with assertions in `tests/` (`--features physics_scenarios`, release), and
  in a window by `bench_viewer`.
- `physics_fuzz`: seeded structures disturbed by the real player body, judged by
  `EnergyAudit`.
- `physics_perf`: stage timings on real terrain.
- `level_check`: wakes every level object and reports what doesn't stay at rest.
- When adding a regression test for tunnelling or contact behaviour, check that it **fails
  with the fix reverted**, with frame boundaries straddling the obstacle.

## Extension points

| Trait | Default | Swaps |
|---|---|---|
| `StaticGeometry` | terrain (`TerrainWorld`) | bench geometry in `bench_harness/geometry.rs` |
| `Stepper` | `SequentialStepper` | |
| `ConstraintSolver` | `PgsNgsSolver` | |
| `ManifoldConditioner` | `ShockPropagationConditioner` | `IdentityConditioner` |
| `CcdStrategy` | `SweepClampCcd` | |
| `SubstepForceProvider` | none | `BuoyancyForceProvider` (water) |

## Related documents

- `TRACTION_DRIVE_DESIGN.md`: the drive seam, Support Sets, allowances.
- `BOX3D_SOLVER_COMPARISON.md`: why soft-step substepping was shelved.
- `archive/BLOCK_LCP_POSTMORTEM.md`: an earlier attempt at exact 3–4 contact manifold solves that
  regressed. `normal_block.rs` is the later approach that worked.
- `TERRAIN_BEDDING_DESIGN.md`: `ignores_static` and welded bodies.
- `archive/GJK_EPA_DESIGN.md`, `archive/HULL_SAT_MANIFOLD_PLAN.md`: convex collision.
- `archive/SHOCK_PROPAGATION_PLAN.md`, `CONSTRAINT_SYSTEM_PLAN.md`,
  `archive/SOLVER_CONVERGENCE_ANALYSIS.md`: historical design records. The code has moved on
  since they were written.
