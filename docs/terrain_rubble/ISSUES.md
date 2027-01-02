# Terrain Rubble: Issues

Problems found while building and running the rubble proof of concept
([DESIGN.md](DESIGN.md)). One section per issue, never renumbered. Experiments
cited as E*n* are in [NOTEBOOK.md](NOTEBOOK.md).

An issue's **status** is one of:

- **open**: not understood, or understood but not fixed;
- **pinned**: open, with a scenario that reproduces it (`known_gap` in
  `rubble_viewer`, so the suite stays green and fails when the issue goes away);
- **fixed**, with the commit;
- **won't fix**, with the reason.

| # | Issue | Status | Severity |
|---|---|---|---|
| [R1](#r1) | Pieces longer than about 3 m never fall at 0.5 m voxels | fixed `f3563f3` | blocks the design |
| [R2](#r2) | A grenade's crater shrinks with the voxel size | fixed `61126dd` | high |
| [R3](#r3) | Box edges on the lattice read as loose, paper-thin strips | fixed `45787be` | medium |
| [R4](#r4) | A grenade at a stalactite's root leaves 11 more samples paper-thin | fixed `45787be` | medium |
| [R5](#r5) | Cave-hill blasts leave more samples free or paper-thin | fixed (branch `rubble-phase2`) | low |
| [R6](#r6) | The terrain `Arch` drew its legs as slivers | fixed `f9007f4` | high |
| [R7](#r7) | `level_viewer --blast` did nothing on a level without water | fixed `f9007f4` | low |
| [R8](#r8) | A grenade costs 35 ms at 0.125 m voxels | open | medium |
| [R9](#r9) | Thin curved tubes are joined to themselves only diagonally | not reproduced since R6 | medium |
| [R10](#r10) | `Caves` generates floating rock and paper-thin skins | open | medium |
| [R11](#r11) | Clearing rim flaps changed a water test's timing | fixed `477795b` | low |
| [R12](#r12) | A piece was judged held by its first sample alone | fixed `477795b` | high |
| [R13](#r13) | Authored floating islands would have fallen | fixed `477795b` | high |
| [R14](#r14) | Paper-thin flaps survived as "lips" | fixed `477795b` | high |
| [R15](#r15) | Lifting a piece left new flaps behind it | fixed `477795b` | medium |
| [R16](#r16) | The search stopped one voxel short of what the carve changes | fixed `477795b` | medium |
| [R17](#r17) | Cut loose costs up to 24 ms a grenade on `skyway` | fixed `45b48fa` | medium |
| [R18](#r18) | Scree thrown into the rock over it crumbled on its first frame | fixed (branch `rubble-phase2`) | medium |
| [R19](#r19) | Boulders fly as scree and crumble where they land | fixed (branch `rubble-phase2`), Phase 3 | medium |
| [R20](#r20) | Reflection probes draw a piece's texture by world position | fixed (branch `rubble-phase2`) | low |
| [R21](#r21) | Dust is not in the material's colour | fixed (branch `rubble-phase2`) | low |
| [R22](#r22) | Falling pieces are drawn thinner than they stood | fixed (branch `rubble-phase2`) | high |
| [R23](#r23) | A crumble is a few tiny flecks in one colour, whatever crumbled | fixed (branch `rubble-phase2`) | low |
| [R24](#r24) | A blast's frame is a visible hitch | open, optimisation pass at the end | low |
| [R25](#r25) | Bricks built from sample cubes held a boulder half a voxel off the ground | fixed (branch `rubble-phase2`) | high |
| [R26](#r26) | A boulder's convex brick reached into the ground it broke from | fixed (branch `rubble-phase2`) | high |
| [R27](#r27) | A long boulder's spin swung its end into the ground on its first frame | fixed (branch `rubble-phase2`) | medium |
| [R28](#r28) | Planning a blast with boulders costs up to 5 ms | open, optimisation pass (R24) | low |
| [R29](#r29) | Big tower chunks crumbled where they landed | fixed (branch `rubble-phase2`) | high |
| [R30](#r30) | A boulder's brick spanned a hole or the gaps between stalactites | fixed (branch `rubble-phase2`) | high |
| [R31](#r31) | A hollow shell needed more bricks than one body carries, and rested on its hollow | fixed (branch `rubble-phase2`) | high |
| [R32](#r32) | Parts of one fragment that touched at an edge started overlapping | fixed (branch `rubble-phase2`) | high |
| [R33](#r33) | Shaping a collapse costs up to 230 ms; one fragment makes any number of bodies | open, optimisation pass (R24) | medium |
| [R34](#r34) | The hill's shell came down as horizontal rings | fixed (branch `rubble-phase2`) | medium |
| [R35](#r35) | Three stalactites came down as one body, joined only by air | fixed (branch `rubble-phase2`) | high |
| [R36](#r36) | Large skins vanished as dust where they broke | fixed (branch `rubble-phase2`) | medium |
| [R37](#r37) | Boulders shared the props' 40-piece debris budget and sparkled away | fixed (branch `rubble-phase2`) | medium |
| [R38](#r38) | Two cull systems, two body spawners: rubble repeats fracture's | open, simplification for later | low |
| [R39](#r39) | Cracked pieces carried slivers and hairlines the whole fragment did not | fixed (branch `rubble-phase2`) | high |
| [R40](#r40) | A deposited rock stood free of the ground it lay on | won't fix: Phase 4 dropped (`rubble-phase4`) | — |
| [R41](#r41) | A pile's boulders crowded each other out of depositing | won't fix: Phase 4 dropped (`rubble-phase4`) | — |
| [R42](#r42) | Deposits are not hidden from view | won't fix: Phase 4 dropped (`rubble-phase4`) | — |
| [R43](#r43) | A rock can be deposited onto a boulder that is not | won't fix: Phase 4 dropped (`rubble-phase4`) | — |
| [R44](#r44) | Water ignores deposited rock: hydrology assumes edits only remove material | won't fix: Phase 4 dropped (`rubble-phase4`) | — |
| [R45](#r45) | A different crack can leave a part thrown out of the ground | open; latent | low |
| [R46](#r46) | Boulders collided 5 to 10 cm inside what is drawn of them | fixed (branch `rubble-fit`) | high |
| [R47](#r47) | A hull hung through a ridge of ground between two of its corners | fixed (branch `rubble-fit`) | medium |
| [R48](#r48) | A wrapped hull stood up to 53 cm proud of a boulder's look | open | low |
| [R49](#r49) | Scree spawned in the ground at 1 m voxels and landed on its first frame | fixed: the check misfired | medium |
| [R50](#r50) | A blast left one more sample standing free than before it | open | low |

---

<a id="r1"></a>
## R1. Pieces longer than about 3 m never fall at 0.5 m voxels

**Status:** fixed in `f3563f3` (E14). Was pinned by `garden_tall_columns`,
`garden_table_every_leg`, `garden_short_bridge` and the older `long_bridge`,
which now expect the pieces to fall. **Found by:** E12, E13.

**Symptom.** In the Rubble Garden, a 10 m column cut through at its foot, the
table slab after its fourth leg, and a 6 m bridge deck cut at both ends all stay
where they are, standing on nothing. The whole-terrain audit counts them as
free after the blast (the 6 m table slab adds 451 samples), but `cut_loose`
never lifts them.

**Cause.** The search region is the crater plus a margin of
`clamp(3·radius, 6 voxels, 32 voxels)`, and anything that reaches the region's
edge is held (assumption A). A grenade's crater at 0.5 m voxels is about 0.6 m
in radius (R2), so the margin is the 6-voxel floor: 3 m, about 3.6 m from the
blast. The design accepted assumption A for long bridges; it did not expect
that a 3 m piece is already "long".

**Options.**
- Grow the margin. E3 measured 5.8 ms a grenade at the 32-voxel cap, and a
  bigger box only moves the limit.
- *Proposed:* replace the box with a budgeted flood. Flood outward from the
  crater's shell over solid samples; a piece that reaches fixed ground, or
  exhausts a sample budget, is held, and one that closes off inside the budget
  falls. Cost then scales with the piece, not the crater, and assumption A
  becomes "a piece bigger than the budget is held".

**Fix.** Racing searches (`terrain/split_race.rs`, DESIGN.md "Growing the
region"), a refinement of the budgeted flood: searches start from every
bearing sample around the crater and advance one sample each per round, so the
pieces that close off are walked whole and the largest piece is never walked.
The region grows to take in every closed piece, and the existing rules judge
it. Assumption A is now: held at the region's edge only as the largest piece
racing, or past a 2¹⁸-sample budget.

<a id="r2"></a>
## R2. A grenade's crater shrinks with the voxel size

**Status:** fixed in `61126dd` (E19). First left as won't fix (2026-10-03), then
fixed once E18 showed the fix was small, with craters made as close as possible
to the 1 m ones (2026-10-04). Not introduced by rubble; rubble made it visible.
**Found by:** E12.

**Symptom.** A grenade at 0.5 m voxels cuts about 0.6 m deep. It does not sever
a 1.5 m column, a 1 m × 1 m deck, or a 1.2 m cliff lip.

**Cause.** `blast::effective_radius` spends `charge_yield` (12) per *sample*:
each sample costs `toughness × confinement`, with no factor for the sample's
volume. At 0.5 m voxels a grenade removes an eighth of the volume it removes at
1 m; at 0.125 m voxels, a 512th.

**Options.** Charge per cubic metre (cost × step³). That changes every
crater in every level at any resolution other than 1 m, so it needs a
play-test across the levels and a decision on what a grenade should cut.

**Size of the fix (E18, tried and reverted).** The code is one factor in
`effective_radius` and the `charge_yield` doc. What it moves:

- **Craters.** At 0.5 m voxels a grenade cuts what it cuts at 1 m, about
  1.5 m instead of 0.6 m. That is most play levels: `island_sea`, `water_park`,
  `stack_yard`, `swim_test`, the Rubble Garden, and the 0.5 m segments of
  `skyway`, `subsidence` and `test_segments`. 1 m levels are unchanged. Charging
  per 0.5 m sample instead keeps those and shrinks the 1 m levels' craters.
- **Tests.** Of the whole lib suite, 3 fail. Two `terrain::blast` tests run on
  a 2 m lattice and need their own voxel size changed. In `rubble_viewer`, five
  garden scenarios placed for small craters: four expect a fragment slightly
  larger than the bigger crater now leaves (77 vs 80, 7 vs 8, 41 vs 50, 7 vs
  10), and `garden_hill` no longer shows R5, so it needs pinning again or
  closing. No invariant broke, and the water tests pass.
- **Cost.** At 0.5 m voxels a blast's wall clock goes from 12.7 to 13.4 ms
  (Rubble Garden) and 13.0 to 13.4 ms (`island_sea`). `cut loose` goes from
  0.4–0.5 to 0.8–1.2 ms, because a deeper cut gets a wider margin. The 0.125 m
  segment of `test_arena` would cut 64× the samples, which is R8's ground.

The work for the agent is small: the line, the two blast tests, five scenarios.
What takes time is the play-test and deciding what a grenade should cut.

**Fix.** Everything in `effective_radius` is in metres, tuned at 1 m voxels:
a sample costs toughness × its volume, and a voxel's enclosure is judged over a
1.5 m probe (`voxel_probe_radius`) sampled at 1 m spacing (`probe_points`).
Before, the probe was 1.5 voxels, so finer rock read as more buried. Sampling
it at 1 m keeps its cost at about 19 samples at any resolution. Enclosure is now
read only for the voxels the budget reaches, not for every solid voxel within
`max_radius`. At 1 m every crater is unchanged (`test_arena`, `thin_ice`,
`wrecking_yard` fingerprints), and `detonate` falls from 1.2 to 0.18 ms. On
flat sand and rock, in the open and buried, the radii at 1, 0.5 and 0.25 m
agree to within half a 1 m voxel (`a_charge_cuts_the_same_crater_at_any_voxel_size`).
Three garden scenarios got new grenade sites, and `garden_hill`'s gap moved
(R5).

<a id="r3"></a>
## R3. Box edges on the lattice read as loose, paper-thin strips

**Status:** fixed in `45787be` (E17). **Found by:** E9.

**Symptom.** In the Rubble Garden, as authored, every slab wall, deck, table and
roof had a strip of "free" samples running along its edges: 140 samples on the
2 m wall, 136 on the 1 m wall, 150 on the pavilion roof. The strips were most
of the level's free samples before any blast. They were not drawn paper-thin:
E17 found the paper-thin count before any blast unchanged by the fix.

**Cause.** A face that lies exactly on lattice points writes density
`SURFACE_BAND` (0.01) there: a weak sample. On a flat face it is grounded as a
lip, because its inward neighbour bears. Along a convex edge, its only bearing
neighbour is diagonal, so it is neither bearing nor a lip, and the edge's weak
samples join into one free strip. Faces within a quarter voxel of the lattice
do the same, since their edge samples store less than `BEARING_DENSITY`.

**Effect in play.** Small: when a blast reached such a strip, the lifted samples
chamfered the edge and added one-sample dust puffs. It polluted every audit
count, though, and hid real regressions in the noise. It also caused R4.

**Fix.** A new role, `Role::Rind`: a weak sample that marching cubes draws at
least `PAPER_THIN` across every axis. A rind is a lip if any of its 26
neighbours is grounded and bears; other weak samples still need a face
neighbour, and paper samples are never lips. Thickness is what tells a box's
edge from a flap touching ground at a corner: the edge is drawn whole, the flap
a few hundredths of a voxel. Of the options listed before, the 18-neighbourhood
lip leaves a box's corners free (their bearing neighbour is diagonal across all
three axes), and not counting band samples as matter misses faces just off the
lattice and leaves a falling piece's skin behind in the grid.

<a id="r4"></a>
## R4. A grenade at a stalactite's root leaves 11 more samples paper-thin

**Status:** fixed in `45787be` with R3 (E17). Was pinned by
`garden_stalactite_root`. **Found by:** E13.

**Symptom.** A grenade at (22.2, 7.4, 59) raised the paper-thin count from 718 to
729. That broke the invariant that no blast leaves more terrain paper-thin than
before it. It was reported as dropping the thickest stalactite as an 8-sample
fragment; E17 found it never did. Those 8 samples were the R3 strip on the
0.9 m stalactite next to it, and the grenade's crater (R2) is too small to sever
the 1.2 m one from there.

**Cause (E16, E17).** The 0.9 m stalactite, about 2.3 m from the blast, is a
2 × 2 column of samples with one bearing column. Its corner column, diagonal to
the bearing one, stood free as authored (R3). The blast's search reached it, and
a free piece with nothing bearing in it falls (R13's rule), so it was lifted.
That left the two columns beside it with air on both sides along one axis, drawn
0.02 voxels thick. They lie outside the paper rule's reach (crater radius + 2
voxels, about 1.6 m), so they stayed as lips.

The same showed at the thin arch: a grenade at its foot raised the paper-thin
count by 2.

**Fix.** With R3 fixed, the corner column is a lip and nothing lifts it. The
scenario now puts the grenade at (21.5, 7.6, 59.0), at the 1.2 m stalactite's
root, which drops it as a 44-sample piece and leaves the paper-thin count at 718.

**Left open, since closed by R5's fix.** The paper rule's reach was narrower
than the region the before/after rule judges, so a lift out there could leave
paper behind it the same way.

<a id="r5"></a>
## R5. Cave-hill blasts leave more samples free or paper-thin

**Status:** fixed on `rubble-phase2` (E20). Was pinned by `garden_hill`, since
R2's fix blasts 9 at (59.98, 8.09, 54.51) and 16 at (55.95, 4.38, 53.75).
**Found by:** E13.

**Symptom.** Thirty seeded grenades into the cave hill. Before the R3 fix, blast
18 left one more sample standing free than before it (2,491 → 2,492). Since it
(E17), blast 10 leaves one more (1,186 → 1,187) and blast 18 two more
(1,187 → 1,189). Since R2's fix (E19) the craters are larger and nothing is left
standing free, but blasts 9 and 16 each leave one more sample paper-thin
(716 → 717, 715 → 716). Not yet looked at.

**Cause, partly (E17).** The new free samples are rind left by the carve. They
join a 35-sample piece in which every sample is weak (density at most 0.09),
running 3.7 m down into the caves under the hill, probably left by `Caves`
(R10). The piece reaches past the search region, so the search holds it up
(assumption A), while the whole-terrain audit finds it closed and free.

**Cause of what was left (E20).** Two things, both about passes after the
first. Blast 9 lifted something on all four passes `cut_loose` allowed, and
the fourth bared a rind that no fifth pass judged. Blast 16 lifted a 96-sample
piece 7 m from its crater; the next pass's region no longer took that piece in
(the race runs on the grid as it is now), so the samples it bared sat on the
region's face, held, and out of the paper rule's reach besides. This is R4's
"left open".

**Fix.** The paper rule applies, beyond the undercut, to any sample the blast
made paper-thin: thick in the field before it, thin after. Only a carve or a
lift changes the field, so that is exactly the samples a lift stripped, however
far the piece reached; a strip that was paper as authored is left alone, or a
lift unzips it one sample a pass. Each pass's region takes in everything
earlier passes lifted, padded by 3 samples. `MAX_PASSES` is 8; the most any
scenario uses is 5 lifting passes.

<a id="r6"></a>
## R6. The terrain `Arch` drew its legs as slivers

**Status:** fixed in `f9007f4`. **Found by:** E9, E10.

**Symptom.** Both large arches in the Rubble Garden were entirely free as
authored (368 and 124 samples), so the before/after rule treated them as
islands and cutting their legs brought nothing down.

**Cause.** `apply_arch` measured a point's offset from the arc *vertically*.
Where the legs turn steep, a point beside the leg is far from the arc in y, so
the legs came out as weak slivers. It also skipped everything past the span,
which cut off the outer half of each leg.

**Fix.** `distance_to_arc`: true distance to the half-ellipse (Quilez's
first-order ellipse distance, exact for a circle), and to the feet below the
springing line. No shipped level uses the terrain `Arch` (they use the
`VoussoirArch` object), so only the garden and the `visual_bench` terrain scene
changed. The synthetic arch in `arch_both_legs` became 6 m wide instead of 4, so
both arch scenarios now use 1.5 m blasts.

<a id="r7"></a>
## R7. `level_viewer --blast` did nothing on a level without water

**Status:** fixed in `f9007f4`. **Found by:** E11.

`LevelViewer::stir_water` returned before detonating when the level had no
`WaterWorld`. It now blasts any level and only stirs water when there is some.

<a id="r8"></a>
## R8. A grenade costs 35 ms at 0.125 m voxels

**Status:** open. Not introduced by rubble. **Found by:** E5.

`blast::effective_radius` took 343 ms a grenade on a flat 0.125 m field
(`terrain_perf --level` on a scratch level), before and after Phase 1 alike.

R2's fix (E19) took `detonate` to about 55 ms there: enclosure is read only for
the voxels paid for, at a fixed sample count. Reading the ground outward in
shells, no further than the budget gets, took it to 10 ms. `cut loose` takes
25 ms: a grenade cuts a 1.5 m crater there, 12 voxels deep, so the margin hits
its 32-voxel cap and the search reads about 88³ samples. It searches the field
before the blast only if something stands free after it, which took it from 42.

At 0.25 m, as in the Fire Garden, the two take 6 ms together (15 before), but
11 to 17 where something comes loose: that blast is searched three times, before
it, after it, and once more after the lift. What is left is the search itself
(`classify` and `ground` in `fragment.rs`), which works each sample's
coordinates out of its index and back. A prototype that went by rows and strides
took a blast that cuts something loose from 12.5 ms to 7.5, with the same ground.

Only `test_arena` has a 0.125 m segment; seven levels have one of 0.25 m or finer.

<a id="r9"></a>
## R9. Thin curved tubes are joined to themselves only diagonally

**Status:** not reproduced since the R6 fix (E16). It was seen on the old
`Arch`, whose legs were slivers, so it may have been R6 all along. **Found
by:** Phase 1 `rubble_viewer` arch scenarios.

A tube two voxels thick touches itself only diagonally where it curves, so the
audit finds parts of it standing free as authored, and the before/after rule
then treats it as an island: cutting its feet brings nothing down. The
garden's 0.8 m arch is there to show it. Related to R3: both are about weak
samples joined diagonally.

<a id="r10"></a>
## R10. `Caves` generates floating rock and paper-thin skins

**Status:** open; a generation problem the rubble audit exposes. **Found by:**
E9, E11.

- With a carve threshold below about 0.9 at depth 0, `Caves` hollows out the
  ground under the heightfield's top layer and leaves that layer as sheets one
  sample thick. These are the same zero-thickness shelves the project set out
  to remove, made by generation.
- Under the garden's floor it leaves pieces of rock free-floating inside the
  caves: 146, 56, 31 and 17 samples, among others.

The garden works around both with a solid shell (threshold 1.0 down to 0.8 m).
A generator that ran the same finder over its own output would remove them at
load.

<a id="r11"></a>
## R11. Clearing rim flaps changed a water test's timing

**Status:** fixed in `477795b`; the new capture times were accepted on
2026-10-03, because the change has a clear cause. **Found by:** E8.

`the_sea_pouring_back_over_a_lowland_s_weir_falls_along_its_far_side` failed
after Phase 1. The breach also clears the paper-thin rim flaps, so the lowland
fills in about 12 s instead of 24 s. The backflow sheet the test looks for
still forms, but at 2.5–3 s, so its captures moved to `[2.5, 3.0, 4.0, 8.0,
16.0]`.

<a id="r12"></a>
## R12. A piece was judged held by its first sample alone

**Status:** fixed in `477795b`. `fallen` checked only whether the piece's first
sample had been held before the blast. A piece now falls if any of its samples
was held.

<a id="r13"></a>
## R13. Authored floating islands would have fallen

**Status:** fixed in `477795b`. Judged on the terrain after the blast alone, an
authored island near any blast is free and came down whole. The fix is the
before/after rule: `Crater::survey` reads the region before the carve. A piece
cut from something that was held up falls. Of something that already stood
free, the largest piece that can stand stays.

<a id="r14"></a>
## R14. Paper-thin flaps survived as "lips"

**Status:** fixed in `477795b`. The one-step lip that keeps a shelf's root on
the cliff was itself the paper-thin flap of the original screenshots. Samples
drawn thinner than half a voxel near the blast (`Role::Paper`) are never a lip
and join only each other.

<a id="r15"></a>
## R15. Lifting a piece left new flaps behind it

**Status:** fixed in `477795b`. Removing a piece can strip the last support
from a sample beside it. `cut_loose` now repeats search-and-lift up to
`MAX_PASSES` (4); no scenario has needed more than two.

<a id="r16"></a>
## R16. The search stopped one voxel short of what the carve changes

**Status:** fixed in `477795b`. The carve changes samples one voxel past its
radius, so the sheet and paper rules now reach crater radius + 2 voxels.

<a id="r17"></a>
## R17. Cut loose costs up to 24 ms a grenade on `skyway`

**Status:** fixed in `45b48fa` (E18). Not introduced by the race: the same with it switched off.
**Found by:** E15.

`terrain_perf --level levels/skyway.level.ron`: the `cut loose` stage averages
2.5 ms a grenade, with a p95 of 18 ms and a worst blast of 24 ms. On
`test_arena` and the Rubble Garden it is 0.3–0.45 ms.

**Cause (E18).** Two blasts pay all of it, #9 and #16 at x = 92, in the open
above the canyon floor. A charge always pays for the nearest destructible
sample, so a charge 11 m from rock gets a radius of about 11.5 m and takes a
thin cap off the rock. The survey was sized from the radius, with the margin at
its 32-voxel cap: an 89³ box, read and classified before and after the carve,
for a cut of a few dozen samples. The race visited 229 samples in 0.4 ms.

**Fix.** The survey box is the box around the solid samples the carve changes,
grown by a margin of 3 × the cut's depth into the solid (radius less the
distance to the nearest of them), clamped as before. For a charge on a surface
the depth is about the radius, so the region is unchanged. The race's seeds are
clipped to the changed samples too. `skyway`: mean 2.9 → 0.48 ms, worst 26 →
1.1 ms. Terrain fingerprints on `test_arena`, the Rubble Garden and `skyway`,
and the whole `rubble_viewer all` report, are unchanged.

<a id="r18"></a>
## R18. Scree thrown into the rock over it crumbled on its first frame

**Status:** fixed on `rubble-phase2` (E21). **Found by:** `rubble_viewer`
flying scree, E21.

**Symptom.** In `garden_fins_and_walls`, 13 of 18 pieces of scree crumbled on
their first frame, 0.15 m from where they broke: slivers of 1–3 samples cut
out of the side of a knife-edge fin, under the fin's remaining rock.

**Cause.** The blast's shove has an upward share, so a sliver under an
overhang was thrown into the rock above it, and any hit counted as landing.

**Fix.** Only ground (a hit normal with an upward share of at least 0.4) is
landed on. A wall or a ceiling takes the velocity going into it, and the piece
falls on; one glancing for more than six frames running crumbles where it is.
`rubble_viewer` now fails a run in which any scree lands on its first frame
(it started inside the ground) or never lands. The first-frame check has since
given way to gauging how deep scree's look starts in the ground (R49); the rule
itself is held by `a_piece_thrown_into_a_ceiling_falls_to_the_floor`.

<a id="r19"></a>
## R19. Boulders fly as scree and crumble where they land

**Status:** fixed on branch `rubble-phase2` (Phase 3): a boulder is a rigid
body of carved bricks (`rubble/brick_shaper.rs`, `rubble/boulder.rs`) that
tumbles, lands and sleeps; the debris budget takes it in the end, until Phase 4
deposits it. **Found by:** design, seen in E21.

Until boulders are bodies, every fragment graded `Boulder` flies as scree. A
6 m bridge deck (465 samples) or the table slab (512) falls, lands and bursts
into at most 48 flecks of dust, which reads as the slab vanishing.

<a id="r20"></a>
## R20. Reflection probes draw a piece's texture by world position

**Status:** fixed on `rubble-phase2`. **Found by:** reading `shader/probe.frag`
in Phase 2.

`probe.frag` projects terrain's triplanar texture by world position and has no
`ALBEDO_MODEL_SPACE` branch, so in a reflection a falling piece's texture swims
across it. Pieces fly for about a second and probes are small, so it is not
expected to show.

**Fix.** `probe.vert` passes the model-space position and normal, and
`probe.frag` takes the same `SOURCE_ALBEDO_MODEL_SPACE` branch as
`triangle.frag` (albedo only: probes draw no detail normal). Pipelines build
under validation; no level's probes have yet been seen to catch a piece.

<a id="r21"></a>
## R21. Dust is not in the material's colour

**Status:** fixed on `rubble-phase2`. **Found by:** design (Phase 1 deferred it
to Phase 2).

A crumble is the blast's `Debris` particle effect, scaled down, whatever the
fragment is made of. `ParticleEmitter` has no tint; a crumble of grass and one
of slate look the same.

**Fix.** `ParticleEmitter::with_colour` draws an effect in another hue with
`ColourRamp::recoloured`, which keeps each stop's brightness relative to the
first, and its alpha: the debris still darkens and fades as it ages. A crumble
takes the colour of the fragment's main material.

<a id="r22"></a>
## R22. Falling pieces are drawn thinner than they stood

**Status:** fixed on `rubble-phase2`. **Found by:** play-test, blasting the
garden's pillars (2026-10-04).

**Cause.** `Fragment::cut` wrote every sample around the piece as -1. Beside a
surface, air carries its distance (-0.3, say), and marching cubes places the
surface between a solid sample and its air neighbour by their densities, so -1
pulled the surface in on every side. `a_free_piece_is_drawn_as_the_ground_drew_it`
did not see it: its rock was authored with -1 air too.

**Fix.** The fragment's block keeps the air around it as it was; only solid
that is not the piece (the ground, another piece) becomes -1, so the break
face closes as before. The test's rock now carries a clamped distance on both
sides, and fails without the fix.

<a id="r23"></a>
## R23. A crumble is a few tiny flecks in one colour, whatever crumbled

**Status:** fixed on `rubble-phase2`. **Found by:** play-test (2026-10-04).

A crumble's flecks were capped at 48 and its scale set by the voxel size, so a
500-sample slab landed as the same small burst as a chip. Its colour was the
majority material's, so a rock pillar under grass crumbled grey.

**Fix.** The debris effect's scale follows the cube root of the piece's volume
(0.6 per metre, 0.15–2.0), flecks are capped at 120, and each fleck takes a
colour from the piece's materials in proportion to their samples
(`particles::Palette`). A one-sample chip at 0.5 m voxels crumbles as before.

<a id="r24"></a>
## R24. A blast's frame is a visible hitch

**Status:** improved by the optimisation pass (E31): the cliff lip's blast
frame is 16.9 ms, of which the remesh 9.2 and the carve 3.0. What is left is
the terrain's remesh (AO and the concat), not rubble's. Open. **Found by:**
play-test.

One frame drops visibly when a grenade goes off. `render_perf` on the Rubble
Garden's cliff lip (E21): the blast frame takes 37 ms, of which
`terrain_update` (remesh) is 20 ms and `explosion` (carve and cut loose) 8 ms;
`rubble_spawn` (grade, mesh, AO) is 0.7 ms. Start there, and look again once
Phase 3 adds bodies.

<a id="r25"></a>
## R25. Bricks built from sample cubes held a boulder half a voxel off the ground

**Status:** fixed on branch `rubble-phase2`. **Found by:** E22, before the
first play-test.

The first brick shaper took every sample as a cube 0.8 voxels across and
hulled those. The drawn surface runs close to the outermost samples (the
median mesh vertex sat 0.39 voxels inside the brick faces), so a resting
boulder would hover about 0.2 m at 0.5 m voxels. Bricks are now fitted to the
fragment's mesh vertices, stood in by the inset: every vertex is within 0.1
voxels of a brick face.

<a id="r26"></a>
## R26. A boulder's convex brick reached into the ground it broke from

**Status:** fixed on branch `rubble-phase2`. **Found by:** `rubble_viewer`'s
new first-frame invariant (E22).

A brick is convex and a fragment need not be. A column cut at its foot, or a
table slab, has the ground in a concavity of its hull, and the solver pushed
the body out on its first step: 6.6 cm up for a garden column. A fragment now
records which samples of its block were solid but not its own
(`Sample::Obstacle`); a cell whose brick holds one of them, or the midpoint to
a neighbour, is split first, and one still holding one when the budget is
spent is cut back with a plane. The nearest remeshed terrain vertex to any
brick is now 0.1 voxels or more outside it.

Not covered: the ground's surface can lie further than half a voxel from its
sample when the air beside it carries a mild density (up to 0.83 voxels at
-0.2). No scenario puts a brick there.

<a id="r27"></a>
## R27. A long boulder's spin swung its end into the ground on its first frame

**Status:** fixed on branch `rubble-phase2`. **Found by:** E22.

Pieces leave a blast with a random spin of 0.5–3 rad/s. A 5 m boulder at
3 rad/s swings its end 0.25 m in one frame, through the 0.05 m gap it starts
with. With the spin set to zero the first-frame drift vanished. `Launch` now
caps the speed of a piece's furthest point at 1.5 m/s, which leaves small
scree as it was and slows a long boulder to a fraction of a radian a second.

<a id="r28"></a>
## R28. Planning a blast with boulders costs up to 5 ms

**Status:** fixed for most blasts (E31): a blast with one boulder plans in
0.4–5.5 ms, and one with none in under 1 ms. `garden_long_bridge`'s single
431-sample boulder is still 5.5 ms; its shaping is serial. **Found by:** E22.

`RubblePlanner::plan` (grade, marching cubes and AO for every piece, bricks
for boulders) takes 0.3–5 ms for a blast that makes a boulder, against a
design budget of 1 ms a boulder. The worst is `garden_long_bridge` (431
samples). Each shaper split rebuilds both halves' hulls and rescans their
ground points; the mesh is the other half.

<a id="r29"></a>
## R29. Big tower chunks crumbled where they landed

**Status:** fixed on branch `rubble-phase2`. **Found by:** play-test.

Grading made a fragment with no *core* sample (bearing, all six neighbours
solid) scree, so a column one or two samples across fell and crumbled however
big: an 8 m, 8.5 m³ length of a garden column. The rule was for thin pieces
with nothing to collide as; bricks fitted to the mesh (R25) give them that. A
fragment is now a boulder from 0.25 m³ and 4 samples. Under 4 samples it is
scree: as bodies, 1- and 3-sample pieces started inside the crater wall (E23).

<a id="r30"></a>
## R30. A boulder's brick spanned a hole or the gaps between stalactites

**Status:** fixed on branch `rubble-phase2`. **Found by:** play-test (the
player stood in the air over a hole blown in a table slab, and a slab's
collision enclosed the stalactites under it).

A cell was split only when its brick was more than 1.3 × its solid, and a slab
with a hole, or with stalactites under it, is well inside that: one brick held
32 air samples over the hole; the stalactites spent the 12-brick budget and
still held 188. Air samples are now forbidden like the ground: a brick holding
one is split while the budget (now 16) lasts. A cell is cut where the two
halves' boxes shrink most, not at its longest axis' midpoint, so a deck is
parted from what hangs under it first. Air left once the budget is spent sits
in dents and is kept; cutting bricks back off it carved into the rock.

<a id="r31"></a>
## R31. A hollow shell needed more bricks than one body carries, and rested on its hollow

**Status:** fixed on branch `rubble-phase2`. **Found by:** play-test (the
Rubble Garden's hollow hill came down as one body and rested on air), then
`garden_hill_shell`.

R30's fix split bricks that held air only while a budget of 16 lasted; past
it the air was kept. Terrain takes any shape, and a hollow dome needs far more
convex pieces than that. The shaper now splits every brick that holds air in
a hole, gap or hollow (`Occupancy::encloses`: the fragment on both sides along
a lattice line), however many cells that takes. More than `max_bricks` cells
and it returns `Shape::Parts`: the split tree cut into subtrees of at most
`max_bricks` cells; `Fragment::split` cuts each out, its siblings its
obstacles, and each is graded and planned in turn. The hill's shell (1,370
samples, 171 m³) comes down as 19 bodies, all at rest. Simple shapes are
unchanged: columns, slabs, a slab with a hole stay one body.

Counting every air sample a brick held split a plain ball into 15 parts (a
26-sided brick skims air off any curved surface); only enclosed air counts.
A notch in a re-entrant corner is not enclosed and a brick may fill it.

<a id="r32"></a>
## R32. Parts of one fragment that touched at an edge started overlapping

**Status:** fixed on branch `rubble-phase2`. **Found by:** `garden_hill_shell`
(E24).

With the shell first cut into 49 parts, about 25 were pushed out on their
first frame; settled one at a time, one was. Air beside two parts kept its
mild density, so each part's surface bulged up to 0.83 voxels into it, and
two parts touching only at an edge met inside it. `Fragment::split` now
writes air beside another part as -1, as the ground's is, so each part's
surface stays within half a voxel of its samples.

<a id="r33"></a>
## R33. Shaping a collapse costs up to 230 ms; one fragment makes any number of bodies

**Status:** improved (E31): the shell's blast plans in 24 ms, not 230
(158 before the pass); the table's in 2 ms. `Occupancy::enclosed` sweeps
each line once. Open: the shaper still shapes a whole fragment before it
learns it cracks into parts, and `max_boulders` still caps fragments, not
bodies. **Found by:** E24.

`RubblePlanner::plan` for the hill shell's blast took 94 ms (19 bodies, each
meshed and shaped, the shaper splitting to single cells where the shell
curves), and 230 ms (32 bodies) once R34's ragged seams needed the ground
stood for on all 26 sides of each obstacle sample, and each part is meshed
and shaped again from scratch. The table's blast went from 1.4 ms to 28 ms: `Occupancy::encloses`
walks 13 lines from every air sample of the block. A sweep per line direction
would make it linear. `max_boulders` caps fragments, not the bodies they are
split into.

<a id="r34"></a>
## R34. The hill's shell came down as horizontal rings

**Status:** fixed on branch `rubble-phase2`. **Found by:** play-test.

Parts were subtrees of the shaper's split tree, and the cut that shrinks a
dome's boxes most is horizontal: the first splits sliced it into rings, and
the parts followed. A fragment too intricate for one body is now cracked by
`rubble::Cracker`: seeds spread over its samples by farthest-point sampling,
one piece grown from each at once through face neighbours, each step's cost
jittered by a fixed noise so seams wander. As many pieces as its cells fill
bodies of `max_bricks`. The shell comes down as 32 patches 2 to 5 m across,
like a cracked egg.

Ragged seams interlock: parts that rested fine alone overlapped a sibling by
a corner on their first frame. The ground's stand-in points now include the
point halfway to every one of an obstacle sample's 26 neighbours that is not
more ground, not only its 6 face neighbours.

<a id="r35"></a>
## R35. Three stalactites came down as one body, joined only by air

**Status:** fixed on branch `rubble-phase2`. **Found by:** play-test (the
stalactite table, its legs blasted).

A subtree of the split tree could hold cells that do not touch: three
stalactites whose deck went to other parts made one body. Pieces grown
through face neighbours are connected by construction, and a sample no seed
reaches is a piece of its own. `rubble_viewer` now fails any boulder whose
samples are more than one face-connected piece; `Cracker`'s test fails with
straight-line nearest-seed pieces.

<a id="r36"></a>
## R36. Large skins vanished as dust where they broke

**Status:** fixed on branch `rubble-phase2`. **Found by:** play-test ("decent
sized chunks just disappear"), then a probe over every scenario (E26).

A fragment with no bearing sample was dust whatever its size. Every sizeable
piece in the scenarios that did not become a body was one: the hill's skin
came off in pieces of 21–57 samples (2.6–7.1 m³ by sample count, a
quarter-metre crust over several square metres), each a puff where it broke.
A skin of 8 samples or more now falls as scree and shatters where it lands.
As bodies, skins kept the shell's collapse from settling, and one of 8
samples started inside the cave floor.

<a id="r37"></a>
## R37. Boulders shared the props' 40-piece debris budget and sparkled away

**Status:** fixed on branch `rubble-phase2`. **Found by:** reading the code
after the play-test; no scenario shows it, since each blast's boulders settle
in a world of their own.

Boulders carried `Debris`, ranked with every prop shard against
`DebrisBudget::keep_total` (40), culled 1.5 s after spawning with a glitter
burst. The hill's shell alone is 32 bodies. Boulders now have their own
budget (`BoulderCullSystem`): the largest 120 kept, 4 s grace, the smallest
past it crumbling to dust in its own colours. Phase 4's deposition is the
real answer.

<a id="r38"></a>
## R38. Two cull systems, two body spawners: rubble repeats fracture's

**Status:** open; a simplification for once rubble works (user, 2026-10-05).
**Found by:** review, on the user's question whether pieces are now made
three ways.

Props break through one pipeline (`CompoundFracture` + `FractureSystem`, with
glass cracking and solid cleaving reshaping children in front of it). Rubble
is a second pipeline because its input is voxels, and most of it has nothing
to share: the finder, the brick shaper, the voxel cracker, the terrain-texture
draw. Two parts do repeat fracture's:

- `rubble::BoulderCullSystem` is `fracture::DebrisCullSystem` again, with
  other numbers and a dust burst for glitter. One cull system with pools,
  each with its own budget and its own effect.
- `Boulder::place` and `spawn_freed_piece` share the body-and-entity step.

And one opportunity: a boulder as a `CompoundFracture` (bricks as children,
joined by fracture joints) would break up on a hard landing with the existing
load machinery, rather than with a third system.

<a id="r39"></a>
## R39. Cracked pieces carried slivers and hairlines the whole fragment did not

**Status:** fixed on branch `rubble-phase2`. **Found by:** play-test (the
stalactite pavilion shattered: a piece trailed a hairline sliver, another
had a lip), then `garden_pavilion_piers` and a new invariant (E27).

The terrain is held to drawing nothing new paper-thin; pieces were not. A
crack parts crust from the rock behind it: a low-density sample drawn thick
in the whole fragment, thanks to a deep neighbour, is drawn as a fin once
that neighbour goes to another part. Cracking took the pavilion's roof from
54 paper-thin samples to 202, the hill's shell from 2 to 140.

`Fragment::split` now settles the cut first. A sample it left thin goes to a
neighbouring part that draws it thick (only there: moving it to any part on
its thin side made samples bounce between parts for every pass); a sample
no part draws thick, crust the crack parted from rock on two sides, crumbles
to dust, repeated until nothing changes; a part left in pieces becomes one
part a piece. A few samples crumble: 4 of the shell's 1,425, under 5%
elsewhere. `rubble_viewer` fails a fragment whose drawn pieces draw more of
it paper-thin than the whole did.

Not covered: what a whole fragment draws paper-thin it still carries (the
pavilion roof's 54, from the terrain as authored: the garden draws 718
samples paper-thin before any blast).

## R40. A deposited rock stood free of the ground it lay on

**Status:** won't fix: Phase 4 was dropped after its play-test (E30); the work is on branch `rubble-phase4`.
once every boulder was deposited (E29).

Support travels only through bearing samples (`BEARING_DENSITY`). A rock
resting on the ground touches it at a few points, and no lattice sample need
land near them: the arch's span deposited 76 samples standing free, the
table 332. In play, the next blast near a pile would lift all of it again.

`deposit` now welds: each face-connected piece of the samples it made bear
must touch bearing ground, or a piece already joined; one that does not is
joined along the shortest lattice path to the nearest within 3 samples,
each sample on it raised to bear. Over every scenario 55 welds were needed,
none longer than two samples. A rounded union (smooth maximum) was tried
first: it left 1–12 samples standing free at every radius tried, and made
specks in the creases.

The audit is split to match. A blast is held to leaving nothing more
standing free or paper-thin, measured before anything it cut loose comes
back; its deposits to leaving no more bearing samples standing free. A thin
pebble may deposit with no sample strong enough to bear: it lies on the
ground and the next blast near it crumbles it.

## R41. A pile's boulders crowded each other out of depositing

**Status:** won't fix: Phase 4 was dropped after its play-test (E30); the work is on branch `rubble-phase4`.
before the first run.

A boulder is not deposited while another body is within a voxel of it, so
nothing ends up inside the stamped surface. In a pile every boulder touches
another, so none would ever go. `Settler::ready` now runs over every boulder
first; a boulder is crowded only by bodies not ready with it, and a pile at
rest is deposited in one frame.

## R42. Deposits are not hidden from view

**Status:** won't fix: Phase 4 was dropped after its play-test (E30); the work is on branch `rubble-phase4`.

DESIGN.md Part 5 deposits only out of view or past `DEPOSIT_VIEW_DISTANCE`.
Not built: the pile the player made is the one they are looking at, which
would then never deposit. The surface moves 0.05 voxel on average (E28); the
texture changes from riding with the rock to the terrain's world projection,
and the AO is rebaked. If the swap shows, a view condition is the fix.

## R43. A rock can be deposited onto a boulder that is not

**Status:** won't fix: Phase 4 was dropped after its play-test (E30); the work is on branch `rubble-phase4`.

Boulders ready in the same frame do not crowd each other. If the one
underneath is then refused (it lies across a segment join), the one on top
is terrain resting on a body. Should the body later be culled, the deposited
rock hangs in the air until a blast near it.

## R44. Water ignores deposited rock: hydrology assumes edits only remove material

**Status:** won't fix: Phase 4 was dropped after its play-test (E30); the work is on branch `rubble-phase4`.
river_dam`, the Phase 4 headline: a column blasted on a river's bank and
deposited across the channel.

`docs/archive/WATER_HYDROLOGY_DESIGN.md` §3.2 makes it an invariant that terrain
edits only remove material: floors and saddles only drop, every old span's
floor point is still air after an edit (so the span remap is total), and
fill levels only fall (so drainage repair propagates decreases only). It
names "a future place-terrain feature" as what would break it. A deposit is
that feature. The rasteriser holds every raised floor at its old height and
logs an error per column (`terrain edit raised a floor ... must only remove
material`), so the water flows through the rock as if it were air: upstream
of the dam the level rises 0.2 m, not the 2 m the rock should back up, and
the network stays one basin. Every deposit, on dry ground too, logs these
errors. Nothing panics: §3.2 says the violation is debug-asserted, but the
code only logs it.

<a id="r45"></a>
## R45. A different crack can leave a part thrown out of the ground

**Status:** open; latent. **Found by:** E32.

With the shaper stopped at 64 cells (E32), the hill shell's blast 24
cracked differently and one 38-sample part was thrown out of the ground on
its first frame. The crack in use does not produce that part, so nothing
fails today, but the soundness of a part's bricks depends on where the
crack falls. Reproduce: in `BrickShaper::shape`, stop the first splitting
loop once `cells.len() > 4 * max_bricks`, then `rubble_viewer
garden_hill_shell`.

<a id="r46"></a>
## R46. Boulders collided 5 to 10 cm inside what is drawn of them

**Status:** fixed on branch `rubble-fit` (E33). **Found by:** playing: broken
pieces of terrain never sat quite on what they lay on.

A boulder collided as up to 16 bevelled boxes on its lattice's axes, each stood in
0.1 voxel: 5 cm at 0.5 m voxels, 10 cm at 1 m. Twenty-six fixed directions cannot
follow a fractured surface either, so on average 47% of what was drawn was more
than 5 cm outside the boxes at 0.5 m voxels and 62% at 1 m, and a boulder at rest
was sunk into the ground by that much. The boxes are gone: each cell's hull is
wrapped round what is drawn of it and stands in 1 cm. `rubble_viewer` gauges every
boulder and fails a run whose boulders stray.

<a id="r47"></a>
## R47. A hull hung through a ridge of ground between two of its corners

**Status:** fixed on branch `rubble-fit` (E33). **Found by:** the first-frame
invariant at 1 m voxels, held since by `coarse_fins`.

Wrapped hulls were first kept out of the ground by points alone: its samples, the
midpoints between them and the corners of the break face. A fin one sample thick
breaks off along a ridge, and the planes that cleared two neighbouring corners of
it sloped, leaving a spur of the hull 3 cm through the edge between them. The
solver lifted the fin 8 cm on its first frame. A hull is now cut where the break
face itself, its triangles and the edges that alone face ground, lies deepest in
it, until it is clear.

<a id="r48"></a>
## R48. A wrapped hull stood up to 53 cm proud of a boulder's look

**Status:** open. **Found by:** `garden_hill`, after the Rubble Garden's hill
became a `Swell` (branch `ground-cover`): the slightly different hill cut a
different set of boulders.

One of the three boulders the 30 grenades cut had 40.4% of its hulls' surface
more than 5 cm outside what is drawn of it, and stood 53 cm proud at worst.
Rubble wraps each cell's share of the look in one hull (`rubble/hulls.rs`), so a
cell whose share is concave (a shell round a cave) is spanned by its hull. What
rests on that boulder floats by up to that much. `MOST_FLOATING` in
`rubble_viewer/fit.rs` was set a little over the worst any scenario had shown
(40%); it is 45% now, for this boulder. The fix is in the wrap: cut such a cell
further, or let its hull follow the concavity with more than one.

<a id="r49"></a>
## R49. Scree spawned in the ground at 1 m voxels and landed on its first frame

**Status:** fixed; the invariant misfired, nothing started in the ground.
**Found by:** `coarse_hill` (the cave hill at 1 m voxels), after the Rubble
Garden's hill became a `Swell` (branch `ground-cover`).

Blast 4 of the 30 seeded grenades threw 3 samples of scree, at
(64, 4, 51), that landed on their first frame. Every vertex of its look started
clear of the ground (cast from its centre, none lay past the surface). It lay
flush on a 40° slope with the blast above it, so the shove drove it into the
slope (−0.51 m/s against the ground's normal) and it struck at once: right.

The invariant reads "landed on its first frame" as "started in the ground",
which holds only for scree thrown away from what it lies on; the exemption for
skins pressed flat is the same case, narrower. Once R50 was fixed the run no
longer cuts this piece, so `coarse_hill` passes, but the stand-in can misfire
again.

**Fix.** The harness now gauges how deep scree's look starts in the ground
(`fit::look_depth_in`), held to the same 5 mm as boulders' hulls, and no longer
judges a first-frame landing. Seen from the piece's middle, each vertex is
measured by how far it lies past the first surface crossed on the way out; a
middle in the ground counts its depth. Not by `is_mesh_solid_at`: a look's
vertices lie on the lattice's lines, so its vertical parity ray runs along the
ground's triangle edges, counts one crossing several times, and called three
pieces hanging under a cave roof 24–28 cm deep. (Since mended: its line now
leans off the lattice, `solidity_on_the_lattice_lines_is_what_lines_off_them_say`.) Over every scenario, the
deepest any scree starts is 0.0 cm. Test:
`a_look_is_gauged_by_how_deep_it_starts_in_the_ground`.

<a id="r50"></a>
## R50. A blast left one more sample standing free than before it

**Status:** open. **Found by:** `coarse_hill`, as R49.

Blast 16, at (55.9, 4.4, 53.7), left 642 samples standing free where 641 stood
before it: a blast must never leave more rock floating than it found.

**Status:** fixed. The added sample was a rind (density 0.24) at (54, 2, 62),
held up before the blast by a bearer beside it that a second pass lifted out
with a fragment. Cut loose, it joined a strip of floating rock the caves had
authored, which ran on past the region the search read; a piece reaching the
region's edge is held by whatever it reaches, so nothing fell. The split race,
which grows the region to take in whatever a cut closes off, was seeded only
beside the carve: a lift bares its neighbours as a carve does, and is now raced
from too (`Crater::closed_off`). The rind and the strip now fall together, as
any piece part of which was held up does. Test:
`what_a_lift_cut_loose_is_read_whole`. `terrain_perf` is unchanged, cut-loose
time and mesh fingerprint alike.
