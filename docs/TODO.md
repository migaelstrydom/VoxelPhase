# TODO

Tracked future work for Voxel Phase. What is broken is in [BUGS.md](BUGS.md).

---

## Constraint system

Add a generalized constraint system (joints, orientation locks, distance constraints) to the physics solver. Immediate need: keep the player capsule upright.

Design doc: [CONSTRAINT_SYSTEM_PLAN.md](CONSTRAINT_SYSTEM_PLAN.md)

### Deferred work

Items explicitly deferred from the initial implementation. These should be addressed before the corresponding features ship.

- **Constraint islands for sleeping** — constraints must participate in island building so that a sleeping body constrained to an awake body gets woken. Safe to skip only while all constraints are world-anchored on always-awake bodies (keep-upright on player). **Must be wired in before any two-body constraint (distance, hinge) ships.**
- **Constraint-aware shock propagation** — the conditioner may need to see constraint edges to compute correct BFS depths when a constraint bridges two contact sub-graphs. Not needed for world-anchored constraints.
- **Per-substep row re-expansion** — rows are expanded once per frame. A spring row recomputes its bias every substep through `RowRefresh` (`solver/row_refresh.rs`); if multi-substep drift causes visible artifacts with rigid positional constraints (distance, hinge), they can opt in the same way.
- **Hinge, ball-joint, prismatic, motor variants** — add as needed, the row-based infrastructure supports them.
- **Constraint breaking** — max force thresholds for breakable joints.
- **Constraint debug visualization** — rendering constraint axes, limits, error vectors in the debug overlay.

---

## Crouch-walk has a flight phase

Crouch-walking at 2 m/s, both feet are off the ground for three or four
frames of every step (`character_viewer crouch_walk --feet`). The gait takes
its duty factor from the Froude number, and on legs half a metre long 2 m/s
is already a run (`FootPlacerConfig::duty_froude_end`), so a crouch scurries
where it should creep. The stance itself is symmetric (0.23 m ahead to
0.22 m behind). A crouch preset that pins the duty factor above a half
would fix it; `crouch_walk_alternates_with_continuous_support` holds only
at the slower speed the invariant walks at.

---

## Planning costs most while turning

`traversal_perf --turn 90` lays the path afresh every other frame, and each
relay casts the whole strip again: 3000 casts and 3 to 5 ms on those frames,
against a median of 0.3 ms. A cache of cast heights kept in the world, not
along the path, would let a relaid path reuse the casts of the one before
it.

---

## A run over loose crates flies high and lands hard

Running the Traversal Garden's evenly set light crates (z = 74, no longer a
`character_viewer` scenario), the body flies crate to crate with an apex about 0.8 m over
its standing height, loses speed along the path in the air (5.0 to 3.4 m/s
in one flight) and lands at 3–4.4 m/s downward. An 11 kg crate takes the
landing, is thrown out from under the body with spin, and throws the body
back up at about 3 m/s; the landing foot pushes off where the crate was for
2–3 frames. `traversal --summary` counts those plants off footing, since it
reads the floor after the frame's physics. Why the plan chooses such high
flights over light footing, or whether the drive flies higher than planned,
is not known. Running the uneven crates, one start in 30 did not get across;
not looked at.

---

## A rebuilt water surface re-uploads all the water

When any chunk's surface comes to take more or less room than it did
(`RiverParts::sync`, `rendering/water/river_parts.rs`), `RiverParts::join`
copies every surface into the joined mesh again, and `upload_slot`
(`rendering/water/renderer.rs`) uploads the whole of it, vertices and indices, to
the frame's buffers: one chunk's change costs the size of all the level's water.
A surface that fits where it was is copied by itself, but everything is still
uploaded. Keeping each surface at a stable place in the buffers, with room to
grow, and uploading only the ranges that changed would make a change cost its own
size. There is little left to win by it: all the renderer does for the water took
1.1 ms a frame on island_sea at the end of 2026, reading the surfaces included.
Measure with `render_perf --level levels/island_sea.level.ron --seconds 60 --csv`,
column `cpu_water`.

---

## Terrain buffers after a second level

The blocks the terrain's chunks share on the GPU are never freed, so a level
loaded after another keeps the first one's blocks, empty and reused. What that
costs is not measured. Design: `archive/TERRAIN_CHUNK_DRAWS_DESIGN.md`.

---

## A library of what can be placed

A catalogue of the spawnables, creatures and enemies, to consult while
designing a level: what each looks like, what it does, how it behaves and
what it is for in a puzzle.

---

## Platforms that belong in the garden

A moving platform is a yellow and black deck, a hazard sign in a Bosch
painting. The ferry fish fits, and so does the flying thistle (`look: Thistle`
on a `MovingPlatform`), which carries the player and the solid through
`peak_to_peak`; the rooms still have the deck. More like them are wanted, for
levels of peaks and air above all. Whatever they look like, a player must tell
at a glance that they carry, where they may stand, and which way they are going.

---

## Burrowing creatures

Creatures that tunnel through terrain.

---

## More natural terrain primitives

The terrain primitives look geometric. Levels want forms that read as natural
ground.

---

## Grenade variants

Grenades that do something besides blast: a sticky one that holds to what it
hits, a bouncy one, a water grenade that floods where it lands, a freeze
grenade that turns water to ice. Each is a new puzzle verb.

---

## Chain reactions

Things that go off when a blast reaches them: volatile fruit, gas pockets in
the terrain, explosive pods. A room can then be solved by setting up a chain
rather than by aim.

---

## Water that changes state

Ice that melts, and water that freezes: a pool frozen into a bridge, a
dam of ice that melts and lets a lake go.

---

## Creatures that use the terrain

Creatures that work the ground and what lies on it: one that builds dams (in
the Bosch manner), one that digs nests, one that knocks rubble down onto the
player.

---

## A nest for the egg walkers

Make the egg walkers a nest.

---

## Enemy attacks

Blows that punch and aim ahead are in (`creature::Punch`), the stalker's
pounce, the fish-walker's drag (`creature::Haul`), and the bell-carrier's slam
(`creature::Slam`, `creature::ShockRing`). Next, one attack to each of the
others: each needs one as much its own as those are.

- **The shock ring runs over terrain and static bodies only.** A crate, a
  loose boulder, a tree or a menhir gives no shelter from it, and it does not
  run along a moving platform.
- **The drag's animation, and the mussel's.** Nothing is drawn of either hold:
  the player who is held only walks or slides, and the fish-walker's jaw and
  neck do not follow what it has bitten.
- **Egg-walkers: cut off.** Some chase while others run ahead to block.
- **Piper: gust.** A steady wind at whoever is close, or in the air.

---

## A mussel that takes hold of the body

Whoever jumps onto a mussel is stopped dead in the air as it shuts, their
feet over the shell: `creature::snap_trap` pins them where they are at the
moment of the bite, and the upper shell is only drawn, so it meets nobody.
Instead:

- **Physics.** The upper shell is a body on a hinge, which strikes the player
  as it falls. They are then moved into place between the shells, over a few
  frames, and held there.
- **Animation.** The figure is drawn being caught and pulled in, then held
  between the shells and struggling.

---

## A blast that shifts a mussel

A grenade that dug its crater beside a mussel did not move it. It is pushed
today, by the area it shows the blast, but it collides as its lower shell
alone, 10 cm thick, and weighs 470 kg. By a rough sum, one 2.2 m off gives it
0.4 m/s, which its friction (1.5) stops within a centimetre.

- **With what there is:** declare the whole shell as what a blast sees
  (`ColliderDesc::bulk`, which also sets its weight), and lower its weight and
  friction.
- **With the rest of [SURFACE_LOADS.md](SURFACE_LOADS.md)** (phase a is
  built): pressure under and round the shell. As designed it reaches only 1 m,
  where a grenade already cracks a mussel, so by itself it would not have
  moved this one.

---

## Creatures as tools

Creatures the player lures, rides or knocks into place to solve a room. The
roller is the first: something you aim.

---

## A creature that throws grenades back

An enemy that catches a grenade and throws it back at the player.

One way to beat it: the fuse is 2.5 s from the throw and goes on burning in
its hold, so a grenade thrown from far enough off goes off as it is caught.
It could also be a tool, baited into throwing at what the player cannot
reach.

A grenade goes off when a blow changes its speed by 3 m/s, so a catch has to
be a rule of its own and not a collision. No creature has working arms, so
it might catch in its mouth, a basket or a net.

---

## A soft, dissolving terrain type

A soft terrain material that water dissolves: a breached channel deepens as
water runs through it, and a bank washes away under a fall.

---

## A rain cloud

A small cloud, floating about 4 m over the ground, that rains where it is: a
moving water source. It travels either along a preset path, as the moving
platforms do, or after a target, the player or an object in the world.

---

## Checkpoints inside a room

A long room restarts from its start after a death. A checkpoint partway
through would let the player respawn there.

---

## Bubbles

Proper bubbles, in the Bosch manner: light glass spheres that float on the
air, drift, bounce off what they meet and burst on a sharp blow, a blast or
a thorn. Things emit them: creatures that trail or blow them, and pieces of
terrain (a vent, a pool, a mouth in a rock) that let them go. The outcrops'
glass plugs (`glass::BubbleBurstSystem`) already burst into shards and could
share how a bubble bursts.

---

## Big piles of rubble cost too much

A big dome blasted into its tiles, all in one heap, takes the frame past its
budget: 14 to 17 ms of physics, in two snapshots taken in play (2026-12-20,
about 800 contacts). Finding the contacts between pieces is 9.7 ms of that in
both and the solver 3.4 to 5.9 ms. The pieces' hulls have up to 32 corners, and
the heap had not gone to sleep though it looked at rest. To find out: why it
stays awake, what a pair of such hulls costs, and whether pieces in a heap can
do with fewer corners.

---

## A crystal outcrop

A giant, fantastical mass of crystal, fused in one: flat platforms to stand
and fight on, spires, smooth facets. It falls apart into smaller gems when
broken. It stands as the triangles of its look, as the outcrops do, which
suits it: a flat facet takes a couple of triangles. Pieces become hulls as
they break off, and a convex gem is its own hull. Footings, spires that snap
at their necks and the hand-over to hulls are there already. To add:

- **Sharp edges.** Clay smooths its lumps together. This needs flat-faced
  solids joined with their edges kept crisp, in the look and in the surface
  reduced from it. Probably most of the work.
- **Cuts that follow the crystal**: first where crystals meet, then along a
  few fixed directions within each. A tiling cuts only where a hull does not
  fit, which would slice across a crystal, and leaves a convex one whole.
- **Gems within a budget.** A solid outcrop's base that all cleaved at once
  took 300 ms in one frame: only the pieces nearest a blast should split
  further, the smallest of them into flinders.

Cutting shared with the outcrops moves out of `outcrop/` for it.

---

## A geode

After the crystal outcrop, whose crisp facets and cuts it reuses. A giant,
plain, rounded boulder that hides a glittering hollow. Blast through its wall
and there is a room to climb into, lined with crystals that snap off at the
base and break into gems, perhaps the Platonic solids. The shell is laid in
tiles as a hollow outcrop is. Start with a few large crystals, and make the
smallest gems flinders: a shell and dozens of crystals are many parts, and
big heaps already cost too much.

---

## The Cavalcade leaves no room for a fire

From its lake shore (`levels/cavalcade.level.ron`, eye at -39, 8.5, 12.5, looking to
-31, 5, 12) the level takes 14.3 of the 16.7 ms of GPU a frame has, at 2400x1600
on the M1 Pro, before anything burns. Five shrubs alight there come to 17.8 ms
and stay over for about 5 s. The room has to come from the level: fire drawn at
half resolution would give back 1 ms at most. Measure with `render_perf`.

---

## Fire

Fire burns, spreads and destroys (`src/fire/`, `levels/fire_garden.level.ron`).
Still to do:

- **Spread by heat.** The gap fire jumps is the same half metre for every fire.
  It might grow with how big and hot the fire is.
- **Wet wood looks dry.** Only its steam shows that it is wet. Darker wood would
  say why it does not catch, but it has to be all that is wet, not only what a
  fire is near, which is all that fire knows of.
- **Braziers** burn on under water: whether one is lit is the objective's to say
  (`src/objective/brazier.rs`).
- **A third kind of tinder.** What burns as leaves and what as wood is read off
  the material's `FOLIAGE` flag, in `Tinder::of`, the renderer and
  `triangle.frag`. Before there is a third, have the material say what it burns
  as.
- **More that burns.** Jenga and the dominoes are wooden and do not.
- **Harm.** Fire hurts neither the player nor creatures. `src/harm/` judges
  blows, and being burnt is not one, so it needs a kind of its own.
