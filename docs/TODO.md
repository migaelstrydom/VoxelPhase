# TODO

Tracked future work for Voxel Phase.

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

When any river surface has to be built again rather than refreshed in place
(`Refreshed::Reshaped` in `RiverParts::sync`, `rendering/water/river_parts.rs`),
`RiverParts::join` copies every surface into the joined mesh again and
`upload_slot` (`rendering/water/renderer.rs`) uploads the whole of it, vertices
and indices, to the frame's buffers. One chunk's change costs the size of all
the level's water. A refresh that holds copies only its own vertices, but still
uploads everything. Sampled on island_sea while its fountain rebuilt four chunks
every frame (fixed in 73d0a85), the two whole-mesh copies took about half the
water's CPU time, more than meshing the chunks did, and the cost grew as the
water spread. Keeping each surface at a stable place in the buffers, with room
to grow, and uploading only the ranges that changed would make a rebuild cost
what it changed. Measure with `render_perf --level levels/island_sea.level.ron
--seconds 60 --csv`, column `cpu_water`.

---

## Grenades that explode under water

Decide what a grenade that goes off under water should do: whether it carves
the bed, what it does to the water above it (a dome, a plume, a surge), and
what it shoves.

---

## A library of what can be placed

A catalogue of the spawnables, creatures and enemies, to consult while
designing a level: what each looks like, what it does, how it behaves and
what it is for in a puzzle.

---

## Burrowing creatures

Creatures that tunnel through terrain.

---

## Grenade scarcity

How scarce grenades should be. `GAME_DESIGN.md` has a room give a few; one
alternative is to replenish them automatically, one a minute up to a cap
(say 5).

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

## Creatures as tools

Creatures the player lures, rides or knocks into place to solve a room. The
roller is the first: something you aim.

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

## Move the older spawnables onto the collider fitter

Many spawnables' colliders were made by hand beside their looks, before
there was a fitter. `app/colliders.rs` lists the files (`PREDATES`) and how
far each kind strays from what it draws (`EXEMPTIONS`); both lists may only
shrink. Not a sweep of the whole library: take each kind for what it gains.

- **First, what strays far enough to notice**: the fountain (32 cm sunk) and
  the pump (18.5 cm), then the hover sled (13.5 cm proud), the voussoir arch
  (12 cm) and the trilithon (9 cm).
- **To trace before choosing a remedy**: the glazed orb (30.5 cm sunk) and
  the fruit (15 cm). The fitter may not be the answer: round things roll
  best on balls.
- **Worn blocks** (coral, flesh stone, wicker, ice, timber: 2.5 to 9 cm proud
  at their corners): a box is cheap and stacks well, so weigh a closer hull
  against what a stack of them costs and how it stands.
- **Leave by hand, with a line in `BY_HAND` saying why**: what is its own
  look (a ball, a box, a regular solid) or fits already and is simpler as it
  is (a table, a fence post). Creatures, which collide as envelopes by
  design, and leaves, which nothing collides with, stay let off.

Each moves in a commit of its own, gauged before and after
(`fit_probe --only`), and is played where it rolls, stacks or is stood on.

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
