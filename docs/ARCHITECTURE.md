# How the major pieces connect

What no single module states: the seams between subsystems, and the rules that hold across them.
Read the entry for a subsystem before changing how it meets another. What concerns one module only
is in that module's own docs; every top-level module's `mod.rs` opens with a line saying what it is
(`grep -m1 -H '^//!' src/*/mod.rs`).

## Terrain

### Terrain → physics

Physics sees terrain only through the `StaticGeometry` trait (triangle patches by region). Terrain is sparse chunked SVOs grouped into `Segment`s with their own frames; segments are invisible outside `src/terrain/`.

### Grenade → outcome

Three questions, each answered in one place that knows nothing of the others. `ProjectileDetonationSystem` finds when a grenade is spent (its fuse, or a hard blow). What comes of it is the grenade's own data, its `Payload` (`GrenadeConfig::payload`), asked with the `Medium` at the grenade's middle: today's blasts in air and fizzles under water. The `Outcome` then begins as an entity of its own that knows no grenades: an `Explosion`, or a `Fizzle` (`src/fizzle/`), which is only particles. It is first drawn the frame after, so the spent grenade is left to be drawn until then, or a frame would show neither. A new kind of grenade is another payload, and a new `Outcome` if it does something new. What the grenade comes to is asked nowhere else; `GrenadeVisualSystem` asks for the water too, but only to draw a lit fuse's bubbles, whatever the payload.

### A blast over frames

In play a blast is spread a stage a frame, because all of it at once misses 60 fps: `ExplosionSystem` carves, `TerrainWorld::update_in_stages` builds the new meshes unseen, then swaps them in together (a seam holds only between chunks of one moment); on that frame `AftermathSystem` (`src/explosion/aftermath.rs`) lets go the shove, the rubble and the stains, and the water follows two frames later (`WaterWorld::follow`, which the water tools step by too). The rubble is worked out meanwhile, on threads of its own (`RubbleWorks`). Between carve and swap the voxels are ahead of the surface: what must not meet the old ground waits for `TerrainWorld::has_surfaced`. Tools and tests call `update()`, which does it all at once.

### Terrain → rubble

`TerrainWorld::detonate` carves, then lifts out whatever the blast cut loose (`terrain/fragment.rs`) and returns it as `Fragment`s with world poses; `src/rubble/` decides what becomes of them. Callers that ignore the fragments still see them gone from the field. Design and open issues: `terrain_rubble/`.

### Stains

Marks on the ground are strokes (tapered capsules lying in a plane) kept in the `Stains` resource (`src/stains/`) and drawn by the terrain's own shader (`shader/stain.glsl`), which finds the few near a fragment through a hashed grid of cells (`stains::bins`, mirrored in the shader) in a storage buffer at set 0, binding 6 (`rendering::stain_buffer`). A stroke's kind (`StainKind`) picks its look, a row of `StainLook`; `Stroke::reach` bounds what the shader draws of it, or it is cut off at cell edges. Whatever leaves a mark adds strokes: a flinder carrying a `Splash` lays one where it lands on ground; `StainSystem` dries and washes them (`Stains::wash`, through `WaterSurface`); a blast scrapes away those whose ground it carved (`Stains::scrape`). Only terrain takes stains, in world space, so terrain that moves leaves them behind.

### Moss

A look only, on terrain stone. A segment's `moss` patches (`src/terrain/moss.rs`) say where and how densely; the mesher writes it into the terrain vertex colour's fourth part (1 is bare), and `shader/moss.glsl` picks the faces that take it. Air a blast made is marked (`Voxel::opened`), so what it bared is bare (`GROUND_COVER.md`).

## Water and forces

### Water → everything else

`WaterWorld` is the façade and ECS resource, over the shallow-water field (`water/field/`): depths in cells, discharges on faces; an edit re-pairs the columns it touched and carries their water. Physics and gameplay see water only through `WaterQuery`; buoyancy, splash coupling and the sleep tracker read it through the `WaterSurface` trait, which also gives the falling water (`water/falling/`: falls and spring jets) striking a body. Water going over an edge is a `Fall` the field finds after each step (`water/field/falls/`): it flies along its arc and the solver pours it where it lands, not at the cliff's foot; water driven out of a hole by open water over its roof is a jet. The drawn curtain (`rendering/water/curtain.rs`), the streams that strike bodies and the spray all read the same falls. The drawn surface is laid from a snapshot of each chunk (`water/drawn/`), which says once where it runs on from cell to cell, so that neighbouring chunks meet.

### Suspension → force field

A `ForceFieldVisual` on an entity shows any of its suspensions as a field (`src/force_field/`), read from `PhysicsWorld::suspension` readouts every frame: emissive rings (opaque, so they bloom), columns drawn as light by the `force_field` shader in the sorted blended pass (`BlendedShading::ForceField`), kick-up particles and an underglow light. The hover sled (`src/sled/`, spawnable `HoverSled`) is its first wearer.

## Characters

### Intent seam

The player's input and creature brains both write `CharacterIntent`; locomotion systems (walking, rolling, swimming, legged rigs) read it without knowing who wrote it. Four systems rewrite it in between: `EdgeSystem` (`creature::KeepsOffEdges`) turns or stops a creature short of a drop deeper than it takes (the bell-carrier has none, which is how it is beaten); a mussel's hold (`creature::SnapTrap`, a joint at its victim's feet) uses up their jumps until the one that frees them; `SlamSystem` (`creature::Slam`) stands its creature still while it slams, and asks for the hop through `CharacterIntent::leap`; and `HaulSystem` (`creature::Haul`) walks a fish-walker that has bitten somebody backwards to the nearest deep water (`creature::to_water`), over an edge too if water takes it there (`KeepsOffEdges::plunges`). Its hold and the mussel's are one `creature::hold::Hold`, and whom one of them holds the other does not bite.

### Locomotion states

One state machine (`LocomotionState`) says what a character is doing; the planner, legs, arms and pose map it to a role each and never decide for themselves whether the body has left the ground. Being restructured to that shape: `LOCOMOTION_STATES.md`.

### Traversal planning

How the player walks and hops across broken ground is being rebuilt as a pure planner over a strip of ground ahead (`crates/traversal_planner`), which the body tracks through its contacts; the game reads its physics world into the planner's path coordinates in `src/traversal/`. Design and milestones: `traversal/PLANNER_DESIGN.md`.

### Harm

The player has no health. `HarmSystem` (`src/harm/`) judges each step's hits and shoves on their body by how sudden a stop each was, in three bands: a heavy blow sets `Harm::knock`, longer the harder it was, which the next frame's control turns into `LocomotionState::Down` (limp, attitude let go; then gathered on its front or back; then righted), drawn by `animation::humanoid::down` in a posture read from how the body lies and moves; a deadly one also runs a one-second beat, then `LevelRestart`. A blast's shove is heavy at worst: it kills the player only by what it throws them into; a creature says how near a grenade kills it (`HarmConfig::blasted_within`, by `Shove::pressure`). A grenade that lands on a body without going off is heavy at worst. A creature strikes with its body (`creature::Rush`: after a wind-up, a lunge from a run-up away, or a flyer's stoop, dropped on its target with its wings folded), so how it moves and what it touches are real; how hard it hits is authored (`creature::Punch`, a change of speed that `PunchSystem` tops the collision up to through `PhysicsWorld::strike`, and harm judges the strike in place of the collision); the meter counts a body held rigidly upright (a character) whole. No creature strikes a body that is down or being dragged, and none strikes while down. The fish-walker's bite is no blow: it hangs on, by a joint to its victim's shoulders, and hauls them, until enough jumps, a knockdown of either or its own tiring ends it (`creature::Haul`). The bell-carrier also slams the ground (`creature::Slam`): a real hop, whose landing sets off a `creature::ShockRing`, which runs out along terrain and static bodies, up and down slopes, until a wall, a drop or water stops it. It strikes each loose body on the ground once, through `PhysicsWorld::strike`, and passes under what is in the air. Which attack a creature is committed to, when it may begin another and whom it may attack are said once, for the blow, the haul and the slam (`creature::Commitment`, `src/creature/commitment.rs`). The stilt walkers are judged the same way, held by the same `AttitudeControl`, so they go down and get up as the player does (drawn lying by `StiltAnimator::lie`); what a deadly blow ends in is `harm::Death` (the player's room restarts, a creature dies, `damage::Dead`). A creature's `creature::Shell` (its brittle parts) breaks the frame its deadly blow lands, into debris bodies drawn by `PartLooks`: an egg walker's shell into shards, after which it collides as the thinner capsule of what is left; a mussel's valves into shards, its flesh left lying as a lower box (`creature::Remains`); a roller, all shell, in two domes along its seam, its body gone (only rock gives a stop sudden enough). A creature nothing knocks down (the mussel, the flying fish) has no beat (`HarmConfig::death_beat` 0) and dies the frame after its deadly blow. A piper bursts at a hard enough blow, a grenade within 2 m or a fall off its perch. Nothing wears `damage/`'s health.

### The kraken

A level with an ocean has a `Kraken` (`src/kraken/`, `Level::kraken`), in no level file: it takes a player who swims up to the sea's open edge, past which there is no water. It is no `creature`: it has no body, and its arm is only drawn, so nothing hurts it. It holds its victim by a joint to the world, blanks their `CharacterIntent` after everything else that writes it, marks them `Dragged`, and asks for `LevelRestart` itself, as a fall out of the world does: `Harm` judges no blow. Where the water ends is `SpanGraph::occupied_bounds`; `TerrainWorld::bounds` runs on to the end of a chunk.

## Things that are made and broken

### Looks are sculptures

Every spawnable's and creature's look is a `Sculpture` (`src/sculpture/`) of shapes (`src/shape/`), sculpted once at its finest and simplified into every coarser level by our own simplifier (`crates/mesh_simplify`, `-p mesh_simplify`), each level's deviation measured, and a level whose arrival would show held back until it is far enough off not to (`sculpture::seen` draws both on the CPU and compares them; `level_pops` checks from other sides); a shape where the simplifier does worse makes its own levels (`ByDetail`). Nothing under `app/` or `creature/` builds a mesh by hand; a test (`app/sculptures.rs`) refuses it, but for the files that cut sculpted meshes into pieces (`CUTTERS`). How to build one: `src/app/spawnables/README.md`, "Geometry and models"; design: `MODELLING_DESIGN.md`.

### Colliders fit their looks

A sculpted look's colliders come from the fitter (`fit::HullFitter`, given the look; `src/fit/`), never from a hull or a layout made by hand beside it. `app::colliders` holds the door (a test refuses a new file that makes them by hand; it reads source, so the gauge is what cannot be got round), and the one list of what is let off, with reasons and ceilings that may only fall, as it stands and part by part; the catalogue gauge measures every kind against it. A piece already cut small enough for one hull takes `HullFitter::wrap` (nothing gauged, milliseconds); `fit` gauges and takes tenths of a second to seconds. Terrain boulders are wrapped the same way, at the blast: `src/rubble/hulls.rs` wraps each cell's share of the drawn mesh (`HullFitter::wrap_triangles`), cut back off the ground and off its siblings' hulls. How to: `src/app/spawnables/README.md`, "Colliders"; design: `COLLIDER_FIT.md`.

### Colliders vs their bulk

A collider is a contact envelope. Where that is not what it stands for (a character's capsule, a sealed barrel's hull, a clump's core), `ColliderDesc::bulk(BulkShape)` declares, in the collider's frame, what weighs it and what fluids and blasts see; it travels with the collider, and a body sums its colliders'.

### Compounds

Anything that can come apart is a `CompoundFracture` over a `PartGraph` (`src/fracture/`, `COMPOUND_PARTS.md`): parts that never come apart, bonds judged by the load on what they would tear off (`fracture::torn_side`), and ties (constraints holding it up, e.g. a held pane's welds). Fracture never draws: each collider's look is kept in `model::PartLooks` and drawn by `PartDrawSystem`; a group still bonded splits off whole through `PhysicsWorld::split_off`, and owners (glass, cleave, terrain anchoring) add their share on `PieceSplit`. Cutters make new parts through the spawnable's `FaceMesher`. Nothing is static that cannot break or fall: what must not move is welded where it stands, and a sculpted solid held to the ground is a static body while a footing holds it (`src/footing/`: every part that stands in the ground has one, lost with its ground; too few left to carry it and it creaks, then falls), colliding as the triangles of its look, tile by tile (`src/held/`, `COLLIDER_FIT.md`, "Held solids"; the outcrops, and the temple's floor, a body per paving block), cut into its tiles by a `CutPlan` its owner makes (`src/tiling/`). A tile that leaves collides as its hull, and the tiles beside it gain their walls. `app::breakage` runs the break pipeline for tools and tests that step a world by hand.

### Bursting

A `Burstable` body (the giant fruit, the wine jars) is judged each frame by `BurstSystem` (`src/burst/`) on its hardest hit or shove (`Blow`): a hard one splits its skin and it leaks as it rolls (`Leak`: a blot once a turn, a fading smear between), a harder one, or a blast at a lower bar, bursts it into flinders of flesh that each leave a gobbet, a juice spray and a splat. What is hard-skinned gives a `husk`: `HuskPiece`s that are bodies from the moment it bursts (a jar's sherds, a pomegranate's rind), and one that shows its split gives a `SplitLook`. A soft fruit leaves no husk: a model with no body would hang in the air once the ground under it is blasted away.

### Fire

What is `Flammable` catches from a blast with any part of it in reach (`FireIgnitionSystem`), or from another's flames (`Flames`) held within half a metre of it for a second or two (`FireSpreadSystem`, by its `Kindling`). Either makes it `OnFire`, and `BurnSystem` gives it a `Burning` (`src/fire/`): burn points scattered over its look (`burn_points`, leaves and wood each to their own scale), how far each is through its burning, and when the fire reaches those it has not (`creep`). A brazier's is tended: fed in its `FireSeat`, it chars nothing and never burns out.

How near a place is to burning is one number, its `Warmth`: 1 alight, 0 cold and dry, and below that wet, so what is wet has its water to lose before it can warm. Flames push it up and water pulls it down; the air brings it back to 0. A body's points and their warmth are its `Kindling`, a component of its own by a fire and part of the `Burning` once it has one, so wetness has one home. `DouseSystem` asks the water about each point (under it, or by a fall: `Wetting`); what it cools to 0 goes out, in steam, and the creep finds its way afresh over what is dry. A body whose last flame is out loses its `OnFire` and keeps its `Burning`, which it stays charred by, keeps its weakened joints by, and burns on from if it is lit again. Nothing remembers how wet a body is that no fire is near.

Everything seen comes off those points: a tongue of flame on each (`TongueMesh`, the blended pass), straight up a side and leaning in over the top with the air the fire draws (`Draught`), all torn by one turbulence, read by where they are in the air about the body so that it holds still when the camera goes round, so that they read as one fire; the charring between them (`BurnMap`, a coarse grid over the body that the surface shader reads through the burn table, set 0, binding 7), which glows only where the fire is live; smoke, sparks and ash (`PlumeSystem`); and its light. What only drawing needs, the draughts and the charring, is a component of its own, `FireLook`, which `FireLookSystem` works out from the `Burning` and nothing else has to see to. What a fire costs is its pixels, so bodies are not each given their own of everything: those burning side by side share one light (`FireLightSystem`, by hearths), all fires together give off so much smoke and no more, and the noise that tears flames and chars wood comes ready made in one texture (`rendering::fire_noise`, set 0, binding 8). Each body has a seed, or blocks alike would burn in step. What burns is drawn by a pipeline of its own (`ShaderProgram::BurningSurface`), because what has burnt is eaten away by `discard`, which the ordinary surface shader must not hold.

Fire destroys what it burns, and breaks it with the machinery a blow uses. `BurnThroughSystem` runs before the cleaver and fracture, and only says what has given way: a bond, once the wood about its anchor has burnt through (a branch drops at its fork), and a whole block, which `SolidCleaveSystem` then cracks into wedges whose bonds burn through in their turn. Each block goes by the wood that is its own, so a bridge lit at one side loses that side's beam first. Loose wooden things of one piece are `Firewood` (`app/spawnables/shared/`), and a compound names the blocks that fire cracks with `BurnsApart` (a bridge its beams, a table its top); no blow cracks either. Each piece takes its share of the fire, and the remainder keeps its own (`FireShareSystem`, by `PieceSplits`). A tree whose leaves have burnt loses the crowns that stood for them (`PlantBareSystem`). Ties to the ground do not burn, so a trunk stands charred to the last. What has burnt out crumbles to ash, and `BurnSystem` deletes it, body and all.

### Foliage

A shrub is a firm core inside a skin of leaves (`src/foliage/`, `FOLIAGE.md`). Nothing collides with leaves: `PhysicsSyncSystem` hands the step a `FoliageDrag` provider (providers' forces on a body accumulate), and `CharacterControlSystem` shortens a wading character's stride by `leaf_depth`, because a character's drive overpowers honest drag. A rooted shrub has no body until a blast tears it loose. A tree (`src/plants/`) is an ordinary compound (`COMPOUND_PARTS.md`): one body, a part for the trunk with its roots and crown and one per branch with its crown, bonded at the forks, welded into the ground by a tie (`TerrainAnchored`); fracture breaks a branch off at its fork as a piece of its own, which then meets the tree like any other, and `PlantShareSystem` gives it its leaves and snapped bark.

## Rendering

`Renderer` (`src/rendering/renderer.rs`) is a thin Vulkan orchestration layer with no ECS dependencies, delegating to per-pass renderers under `src/rendering/`. Scene descriptor set 0 holds the scene UBO, lights, shadow map, surface, stain and burn tables, grain and fire noise textures, and reflection probes; set 1 holds the material texture (bindings listed in `src/rendering/descriptors.rs`).

The sky, opaque geometry and water are drawn with four samples a pixel (`SCENE_SAMPLES`); what is blended (glass, fields, particles) goes over the resolved scene at one sample, in a pass of its own, because smoke laid over samples costs a blast over 1 ms. With water in view, what is blended beyond it is drawn over the samples too, before the water, and so is what is seen through a fall, between the water's surfaces and its falls (`WaterLayer`); so blended pipelines exist in both forms (`BlendedOver`). Depth resolves to the farthest sample, or water at an object's edge would take the object for ground behind it. The passes are drawn out in `src/rendering/water/README.md`.

Two frames are in flight (`src/rendering/in_flight/`): the CPU records one while the GPU draws the previous one. Anything the CPU writes while recording (mesh and uniform buffers, the surface table, the scene descriptor set, command buffers, the fence, the GPU timer) has one copy per slot (`PerFrame<T>`, `InFlightFrame`), and a slot is rewritten only after its fence is waited on. GPU-only images (depth, HDR target, shadow map) are shared and ordered by the render passes' external dependencies. A descriptor set is never rewritten while a frame may be using it, and a released texture is retired until the frames that might sample it have finished.

Frame profiling (`src/rendering/profile/`): CPU time per `RenderStage`, GPU time per `GpuSpan` from timestamp queries (bounded at render-pass edges only, because a tiled GPU cannot split a pass), and deterministic `RenderCounters`. A frame's profile is published two frames late; `RenderProfile::frame` says which frame it is.

A mesh whose shape changes every frame (a trampoline's bed) is a `ProceduralMesh` component: its owning system rebuilds it, and `RenderSystem` uploads and draws it in its entity's frame with its own material.

Shaders: `build.rs` compiles every `.vert`/`.frag`/`.comp` under `shader/` to `$OUT_DIR/shader/<path>.spv` (with `-I shader`, so shared `.glsl` includes work), and `embedded_spirv!("<path>")` (`src/rendering/shaders.rs`) embeds it. A new shader needs no build change, only the `embedded_spirv!` at its use site. `shader/swell.glsl` mirrors `src/water/surface/swell.rs`, and a test holds them together.
