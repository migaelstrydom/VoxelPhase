# Tools: see and measure instead of guessing

The game window cannot be watched from an agent shell, so these tools are how work is checked.
Each is a binary, `cargo run --profile quick --bin <name> -- ...`; the `//!` header of
`src/bin/<name>.rs` has its usage with examples: read it before running the tool. Perf benches
are always `--release`. Name a tool here when you add one, in a row or two; its options belong
in its header.

## Looking at things

| Tool | Use it to |
|---|---|
| `level_viewer <level>` | Look at a level as authored, through the real pipeline, to a PNG. Interiors need `--eye x,y,z --look x,y,z`; `--blast/--splash/--run` blast or stir the water and run it first; the boulders a blast cuts loose are stepped and drawn too. |
| `visual_bench <scene>` | Render bench scenes (materials, props, terrain forms) headlessly with the real shaders. `stains` lays every kind of stain, impacts at several slants, a trail, drying and washing on a lawn and a crater. `sculptures` draws every look in the sculpture catalogue at each of its levels of detail, side by side; `leaves` does the same for a shrub's and a cypress crown's leaf skins. |
| `level_pops` | Which looks visibly change where a coarser level of detail takes over (no GPU, ~20 s for the whole catalogue): each drawn just before and after at the size it has there and compared as an eye would, the worst first. `--only text` picks looks, `--out dir` writes before, after and difference. Run it on any look you make or change; 10 shows at a glance. A deviation under a pixel does not mean nothing is seen: relief can sink behind what it lies on, and a thin groove be gone. |
| `bake [level…]` | Keep the slow steps of making looks and fits on disk, so that levels start faster (`BAKED_ART.md`; no GPU). Run it after changing how anything looks, on the levels it is in, or on all with none named. Forgetting costs a slow launch and never draws old art. After changing the code that works on what is carved (simplifying, measuring, fitting: `baked::VERSION` in `src/baked/store.rs` lists it), raise that first; `--check` says whether it was needed, against what was baked before the change. |
| `explosion_preview` | The explosion's particle choreography on a CPU rasteriser, to a PNG. |

## Levels and the things in them

| Tool | Use it to |
|---|---|
| `level_check <level>` | Validate a level offline (no Vulkan): placement, reach, open mesh edges (`--mesh-edges`), SVG schematic (`--svg`). It also wakes every object and reports what doesn't stay at rest, and runs the water on to report the level each spring-fed pool comes to rest at: author the pool there. All levels: `cargo test --profile quick --lib --features level_scenarios level_check`. |
| `fit_probe <level>` | See how well each object's colliders fit what it draws (no GPU; `COLLIDER_FIT.md`): every body of a level gauged both ways, *proud* (collider outside the drawn surface: what rests on it floats by that much) and *sunk* (drawn surface outside its collider: what rests on it sinks in), each with the world point where it is worst, and each compound's parts gauged alone, as the loose pieces they would be. Its options are [below](#fit_probe). |
| `rubble_viewer <scenario>` | Scripted blasts on synthetic terrain, the Rubble Garden and the puzzle rooms (`levels/rooms/`): what each cut loose, audited for anything left standing free or paper-thin, every piece of scree flown until it lands, and every boulder stepped as a body until it sleeps. It gauges every boulder's hulls against what is drawn of it, and fails a run whose boulders stray from their look or start in the ground or in each other; the `coarse_*` scenarios run at 1 m voxels. Times each blast's carve, remesh and plan, and a physics frame of its pile at rest. `cargo test --profile quick --lib --features rubble_scenarios rubble_viewer` runs them all. |

## Characters and creatures

| Tool | Use it to |
|---|---|
| `character_viewer <scenario>` | Play the real game headless with a scripted pilot: anything the physics body itself does (swimming, falling in, coming ashore), and how the legs were drawn doing it. Its scenarios and reports are [below](#character_viewer). |
| `anim_viewer <scenario>` | Gait on analytic or moving ground, judged against the foot placer's plan; `--no-render` needs no GPU. |

## Water

| Tool | Use it to |
|---|---|
| `water_viewer <scenario>` | Scripted water scenarios on synthetic terrain and the puzzle rooms (`levels/rooms/`), on the field the game uses (`WATER_FIELD_SPIKE.md`): probe levels, volume, ledger, filmstrip. `--seams` looks for holes in the drawn surface, every frame, with blasts taken in a stage a frame as in play; compare `all --seams` before and after a change to how water is drawn. Its tests are `cargo test --profile quick --lib --features water_scenarios water_viewer`. |
| `water_perf`, `water_fuzz` | The field's CPU cost per frame on every water level, opening included, and a fingerprint of the water (a speed-only change must leave it unchanged); random blasts, taken in a stage a frame as in play and at times hard on each other, checking that the field holds together (depths, ledger, speeds, roofs, landings, coming to rest), that the mesh drawn from it has nothing where there is no water and no holes, and that the water ends up knowing all the ground they dug. Give it 20 seeds or more: rare faults do not show in 6. |

## Physics and speed

| Tool | Use it to |
|---|---|
| `physics_fuzz` | Seeded structures knocked down by the real player body; checks energy, floor and finiteness. |
| `bench_viewer <scenario>` | Physics bench scenarios in a window (the user runs this, not the agent). |
| `physics_perf` | Where a frame's physics time goes (`FrameProfile` stages). |
| `terrain_perf` | What a grenade costs the terrain, stage by stage, plus a mesh fingerprint (a speed-only change must leave it unchanged). |
| `render_perf` | A frame of the real game during a blast: CPU stages, GPU spans, draw counts, slowest systems. `--throw X,Y,Z:VX,VY,VZ` throws the grenade from a point, for a blast on a wall's face; `--snapshot` is the only way to see particles (spray, mist) from a shell. |

The same stage timings print in game on F3 under `Physics/Time/`, `Terrain/LastUpdate/`,
`Render/` and `Systems/Slowest/`.

## Traversal planner

| Tool | Use it to |
|---|---|
| `section_svg <scene.ron>` | The traversal planner on a scene (`--time` for plan times, `--speed v` to plan it at another speed, `--phases` to list the plan's rides, hops and roll-offs) (`crates/traversal_planner`, `-p traversal_planner`): side view over a top-down strip of the lanes, footholds coloured by footing, the body floor and ceiling, and the plan (body path, flights dashed, footfalls by foot) or, for a refusal, how far it got in red. Prints each scene's outcome against the one it expects. Needs no GPU. Scenes and fixtures in `crates/traversal_planner/fixtures/`; tests are `cargo test --profile quick -p traversal_planner`. |
| `plan_fuzz` | Random traversal scenes planned and checked against every planner property (`crates/traversal_planner`, `-p traversal_planner`); `--write <dir>` shrinks each failing scene to a fixture. A 300-seed sweep runs with the planner's tests. |
| `traversal_perf <level>` | What traversal planning costs a frame in the game's physics world (no GPU): a body walked along a heading following its plan (`--turn deg/s` turns the heading steadily), each frame's casts, strip sampling and planning timed, the first frame (a path laid) apart; `--blast` keeps rubble moving, `--verify` checks the kept strip against a fresh one. |
| `section_capture <level>` | A settled physics scene captured as a traversal planner fixture: the level spawned headless (no GPU), optionally blasted, left to come to rest, and sampled into the planner's strip from `--at x,z --heading deg` through `PhysicsCaster` (`src/traversal/`). Writes a scene file `section_svg` reads; the command that made it heads the file. |

## `character_viewer`

`--list` names every scenario with a line on each.

**Reports**

- `traversal --summary` measures crossing the Traversal Garden's stations (lips, plank bridges,
  rough ground, slopes, scree, a ledge, a cave lip): speed lost, snags, bounce, foot slip,
  whether it got across, the feet against the plan's footfalls (plants off their footing, the
  miss, how often the plan moved a footfall a foot was already swinging to). `--starts N`
  crosses each station from N staggered starts and reports the worst and the spread, since one
  crossing is luck; `--back M` starts M metres further back to follow one of them. Baseline:
  `traversal/BASELINE.md`.
- `turning --summary` runs steady turns on the garden's open ground and reports how far the
  plan's path lags the body's travel, relays a second and the feet against the plan.
- `contract` measures the traction drive against the traversal planner's `GaitParams` (slope
  speed, acceleration, takeoff, coyote, ride, short faces met and their brows, what a planned
  hop costs) and fails on any row that does not hold.
- `--audit` judges how the legs were drawn (`pose_audit.rs`): every stretch of frames with a leg
  held out level, a foot over its hip, a foot snapping, feet crossed, a leg folded up, or legs
  that stopped stepping, none of which the rig should ever draw; how often it had to rein a foot
  in from where the gait or a pose asked for it (`reined`, `jump`); one-frame stances
  (`stutter`); and the stride's shape (stances, their mean length, how far ahead of its hip a
  foot was set down and picked up), which is judged against the same run before the change.
- `soak --track --seeds A..B` audits seeded random play in four levels, each run a scenario
  `soak:<level>:<seed>` to play again or film.
- `--feet` ends each report row with the feet against the pelvis.
- `--audit-water` makes `water_fuzz`'s checks (`src/water_audit/`) after every frame of the real
  game, on the mesh the renderer drew, and fails on any fault: run it on `room_o2_raft`, which
  holes a dam, after a change to the water, to how a blast is staged or to the systems' order.
  `--fps 240` takes slow motion's smaller steps.

Run `--audit` and `soak` after any change to the legs (`FOOT_PLACEMENT_PLAN.md`). `--track` has
the plan drive the character, as it does in game unless F8 turns it off.

**Scenarios**

| Scenarios | What happens |
|---|---|
| `ledge_*` | Catch, hang from, shimmy along, drop off, back-jump from and climb the Ledge Garden's walls and box, and its natural lips (`ledge_lip_*`: rounded, swollen, slanting, leaning out, winding) (`LEDGE_GRABS.md`). |
| `outcrop_doorway`, `outcrop_over` | Run through the two glazed arches of the test arena's big dome, bursting both; hop onto a smaller dome and walk over it. |
| `shrub_*` | Wade through the Shrub Garden's hedge, blast a shrub loose, kick a loose clump and shove one off the terrace (`FOLIAGE.md`). |
| `fire_*` | In the Fire Garden: a grenade beside the timber, the hedge, the trees, the bridge and the wood yard, each left to burn until nothing is left; `fire_row` for what the fire jumps to and what it does not; `fire_pond` and `fire_spout` for what water puts out and keeps from catching; and the brazier, which burns from the start. |
| `harm_*` | Walk off a 9.6 m plateau; set off a grenade at a wall close by, walked clear of (knocked onto the front, the back, or over sideways) and stood by (knocked down hardest, down longest) (`src/harm/`). The `harm` transitions name each blow's band and how sudden it was; a knockdown shows as `down`, `gathering` and `rising`; the pose column names the posture the knocked-down figure is drawn in (`animation::humanoid::down`). |
| `room_*`, `crossing`, `high_water` | Play the puzzle rooms (`levels/rooms/`), `levels/peak_to_peak.level.ron` or `levels/high_water.level.ron` through from the first throw to the exit. |
| `fizzle_*` | Throw a grenade into deep water, off a pier and afloat, and into the shallows off a beach, where it goes out (`src/fizzle/`). |
| `garden_weigh` | Carry the sphere and the cone of Archimedes' Garden to the balance's empty pan and wait for the beam to come level against the cylinder. |
| `ferry_ride` | Hop onto the ferry fish as it passes the south cliff of `levels/ferry_fish.level.ron`, ride it round the strait and hop off onto the north cliff. |
| `thistle_ride`, `ferry_tail` | Board the flying thistle of `levels/thistle_strait.level.ron`, ride it over the strait and hop off; or board it the same way, walk back onto its tail stalk and ride there round the strait's east end. |
| `haul_*` | Be caught by the bestiary's fish-walker and stand, pull, run, jump free or throw a grenade. |
| `shock_*` | Meet the bell-carrier's slam close, far, jumped, from a crater, behind a wall and on C4's bridge; `room_c4_*` play that room's ways past it, and `cavalcade_landing` the Cavalcade's. |
| `brink_overhang`, `brink_stand` | Edge off the Traversal Garden's 0.7 m ledge and stand with the centre past the brink (it should slide off), or just behind it (it should stay). |

**Scripts** can aim a throw up or down and carry (`Beat::grabbing`), and wait for a cue (`Cue`: a
platform due at a stop or docked there, a place reached, the solids taken, a shock ring,
`Cue::Shock`). `Beat::boat` gets onto something afloat, wherever it has drifted, and leaps off it at
the nearest solid. A cue that never came is printed as `cue missed` in every report mode, a wait for
a platform where none stops and a script that boards two crafts are refused, and a run judged by its
level's objective that is not won fails the tool.

`--orbit DEG/S` takes the camera round what it watches. Use it on anything drawn turned to the camera (flames, sheets of water): a still camera cannot show that it slides.

## `fit_probe`

- `--only text` picks objects by label; `--burst` gauges compounds with their glass bubbles gone.
- `--player x,y,z` says how far the player's capsule, at a snapshot's `Player/Position`, was from
  each nearby object's colliders and from what is drawn of it.
- `--refit HxC` also fits each object's look and each part's afresh, within H hulls of C corners,
  and prints what that would fit and cost beside what it has.
- `--blast x,y,z` sets a grenade off first (the ground is not carved) and gauges each piece it
  frees where it lies: how far it floats where its colliders touch the ground, how deep its look
  reaches into it, and what the blast made and cost.
- `fit_probe --floor` (no level) prints the engine floor: how far off triangles and off another
  body the engine brings a small ball, capsule, box and hull to rest, and where it stops a cast.
- `fit_probe --catalogue` gauges one of every kind of spawnable (`levels/every_kind.catalogue.ron`)
  and holds each to the tolerance or to what `app::colliders` lets it off; it is also the
  `fit_scenarios` suite.
