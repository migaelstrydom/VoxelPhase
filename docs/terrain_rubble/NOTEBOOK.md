# Terrain Rubble: Lab Notebook

Experiments run on the rubble proof of concept ([DESIGN.md](DESIGN.md)), in the
order they were run. Problems they turned up are in [ISSUES.md](ISSUES.md).

Rules for this file:

- **Append only.** A result is never edited after the fact. If a later
  experiment overturns it, the later entry says so and links back.
- Each entry gives the **question**, the **setup** (commit, command, level or
  scenario, and anything temporary that was not committed), the **result** as
  numbers, the **conclusion**, and the **issues** it opened or closed.
- Commands are run from the repository root, in `--release`.

Counts are in samples, the lattice points of the voxel field: one sample is
0.125 m³ at 0.5 m voxels and 1 m³ at 1 m voxels. *Free* means standing free
(nothing holds it up) and *paper-thin* means drawn thinner than half a voxel,
both counted over the whole terrain by `TerrainWorld::loose_samples` and
`paper_thin_samples`.

---

## E1. Reproducing the floating strips and shelves (2026-10-02)

**Question.** Do random grenades really leave terrain floating and paper-thin,
and does Phase 1 remove it?

**Setup.** `rubble_viewer rim_cusps`: a flat field at 1 m voxels, 60 seeded
grenades (seed 1) at x, z in ±12 and y in −3..0.5, so their crater rims cross.
Run with lifting switched off, then on, at `477795b`.

**Result.**

| | Free after the run | Paper-thin after the run |
|---|---|---|
| Lifting off | 4 | 7 |
| Lifting on | 0 | 0 |

With lifting on, the run cuts 11–12 fragments of one sample each.

**Conclusion.** Reproduces the screenshots, and Phase 1 removes it on open
ground.

## E2. How far deposition moves the surface (2026-10-02)

**Question.** If a settled boulder is resampled back into the field at an
arbitrary pose, how much does its surface move?

**Setup.** `scratch/deposit_pop.py` and `deposit_pop_corrected.py`
(gitignored, `.venv` with scipy and scikit-image): three fragment shapes, 20
random poses each, marching cubes before and after.

**Result.** The table is in DESIGN.md Part 5, "How big the pop is: measured".
In short, trilinear resampling loses 6–9% of the volume, a constant bias. A
`+0.055` density offset removes the bias exactly (±0.003 across 60 runs). After
that, the mean surface error is 0.10–0.13 voxels, and only sharp tips move by
more than a voxel.

**Conclusion.** Deposition is viable, with `DEPOSIT_BIAS = 0.055`. Not built.

## E3. Search-region margin against cost (2026-10-02)

**Question.** How big a margin around the crater can the search afford?

**Setup.** `terrain_perf`, the `cut loose` stage, one grenade at 1 m voxels, at
different margins.

**Result.**

| Margin | Cut-loose cost per grenade |
|---|---|
| 1.5 crater radii | 0.08 ms |
| 4 crater radii | 0.25 ms |
| 32 voxels (the cap) | 5.8 ms |

**Conclusion.** Chose `clamp(3·radius, 6 voxels, 32 voxels)`. E12 and E13 later
showed that at 0.5 m voxels this is about 3 m, too small (R1).

## E4. What cut loose costs (2026-10-02)

**Setup.** `terrain_perf` at `477795b`, grenade sweeps at 1 m and 0.125 m
voxels.

**Result.** 0.31 ms a grenade at 1 m voxels, 0.32 ms at 0.125 m. The mesh
fingerprint is unchanged on sweeps that cut nothing loose.

## E5. What the carve costs at fine voxels (2026-10-02)

**Setup.** `terrain_perf --level scratch/fine.level.ron`: a flat 0.125 m
field, one grenade, before and after Phase 1.

**Result.** `blast::effective_radius` takes 343 ms a grenade, the same both
times.

**Conclusion.** An existing cost, not rubble's. Opened R8.

## E6. Sweeping `BEARING_DENSITY` (2026-10-02)

**Question.** How dense must a sample be to bear load?

**Setup.** Every `rubble_viewer` scenario at thresholds from 0 to 0.4.

**Result.** From 0 to 0.25, every scenario passes, and `rim_cusps` cuts 11–12
one-sample fragments. At 0.4, `rim_cusps` cuts 57 fragments of up to 8 samples
out of ordinary crater rims, and `arch_both_legs` no longer brings the span
down.

**Conclusion.** 0.25, the highest value that does not erode sound terrain.

## E7. Can the unit tests fail? (2026-10-02)

**Setup.** Disable each rule in `terrain/fragment.rs` in turn (holding at the
region edge, the bearing density, the sheet rule's reach, the island rules)
and run its unit tests.

**Result.** At first, several rules could be removed without any test
noticing. The fixtures were moved so that each depends on its rule: the deck
inside the region, a weak bar two samples thick rooted on a wall, islands
inside the region, and a new paper-flap island. Afterwards, every rule's
removal fails at least one of the 21 tests.

## E8. The water weir test after Phase 1 (2026-10-02)

**Setup.** `water_viewer`'s
`the_sea_pouring_back_over_a_lowland_s_weir_falls_along_its_far_side`, before
and after `477795b`.

**Result.** After Phase 1 the breach also clears paper-thin rim flaps. The
lowland fills in about 12 s instead of 24 s, and the backflow sheet forms at
2.5–3 s.

**Conclusion.** Moved the test's captures to `[2.5, 3.0, 4.0, 8.0, 16.0]`.
Opened R11.

## E9. The Rubble Garden as authored (2026-10-03)

**Question.** Does the play-test level start clean, with nothing free but the
authored island?

**Setup.** `rubble_viewer garden_hoodoo_stem`, reading the "as authored" line,
with the first version of `levels/rubble_garden.level.ron`. To see where the
free samples were, a temporary probe was added and then removed, never
committed: with `LOOSE_DUMP` set, `Search::audit` printed each free piece's
size and world bounds.

**Result.** 2,673 free and 737 paper-thin before any blast.

| Piece | Samples | What it was |
|---|---|---|
| floating island | 976 | authored, expected |
| big arch | 368 | the whole arch (R6) |
| pavilion roof | 150 | the roof's edges (R3) |
| cave pockets under the floor | 146, 56, 31, 17, … | free rock left by `Caves` (R10) |
| 2 m and 1 m slab walls | 140, 136 | the walls' edges (R3) |
| middle arch | 124 | the whole arch (R6) |
| table slab | 80 | the slab's edges (R3) |
| cliff-lip tips | 45, 20, 12 | lips tapering to nothing |
| thin arch | 40 | (R6, R9) |
| stalactites | 10, 8, 8, 6 | thinner than a voxel |

Densities across the 1 m wall: on its faces 0.01 (`SURFACE_BAND`), one bearing
row of 1.0 down its middle, and the faces' samples along every convex edge
touch the bearing row only diagonally.

**Conclusion.** Opened R3, R6, R10.

## E10. The arch with a true distance (2026-10-03)

**Setup.** As E9, after the `distance_to_arc` fix to `apply_arch`.

**Result.** Free 2,673 → 2,175; paper-thin 737 → 720. No arch is free as
authored. The synthetic `arch_both_legs` broke: its arch is now 6 m wide
instead of 4. Its 1 m blasts no longer sever the true legs, and the span then
reaches past the search region. With 1.5 m blasts, the span falls as a
92-sample piece and `arch_one_leg` still stands.

**Conclusion.** Fixed R6.

## E11. The cave hill (2026-10-03)

**Question.** Can `Caves` make a hill of struts and bridges to blast at?

**Setup.** `level_viewer levels/rubble_garden.level.ron --eye 50,12,44 --look
62,5,58`, with the cave thresholds varied.

**Result.**

| Depth curve (depth: threshold) | What it looks like |
|---|---|
| 0: 0.9, 1.5: 0.4, 6: 0.45 | a few holes at the surface |
| 0: 0.55, 1.5: 0.3, 6: 0.35 | the grass layer left as paper-thin strips over open caves |
| 0: 1.0, 0.8: 1.0, 1.6: 0.3, 7: 0.35 | a solid shell; three grenades open skylights |

Along the way `--blast` turned out to do nothing on a level without water.

**Conclusion.** Kept the shell. Opened R7 and R10.

## E12. What a grenade severs at 0.5 m voxels (2026-10-03)

**Question.** The garden's stations were sized by eye. What does a grenade
actually cut through?

**Setup.** `rubble_viewer` garden scenarios with real grenades
(`Blast::grenade`, the game's `BlastConfig::default()`), each placed on the
surface of its target.

**Result.**

| Target | Grenades | Severed? |
|---|---|---|
| columns 4, 3 and 1.5 m across | 1 each | no |
| columns 1 m and 0.7 m across | 1 each | yes; both stay up (R1) |
| stem 1 m across, under a 4 m cap | 1 | yes; the cap falls (233 samples) |
| 1.5 m-wide deck, 1 m thick | 2 at each end, on top | no |
| 1 m-wide deck, 1 m thick | 1 at each end | no |
| 1 m-wide deck, 1 m thick | 2 at each end | yes; the 4 m middle stays up (R1) |
| same deck, `Blast::sized` radius 1 m | 1 at each end | yes; the middle falls (47 samples) |
| cliff lip 1.2 m thick, 5 m long | 3 along its root | no |
| cliff lip 0.7 m thick, 4 m long | 3 along its root | comes away about 15 samples a grenade |

**Conclusion.** A grenade's crater here is about 0.6 m in radius. It spends its
budget per sample, so it shrinks with the voxel size (R2). That leaves the
search margin at its 3 m floor, so anything longer than about 3 m that is cut
free stays up (R1). The search itself is sound: given a 1 m blast, the deck
falls. Stations were resized to the grenade (1 m stem, 1 m short deck, 4 m-deep
lips, a short front row of columns), and those that cannot fall in the current
design were kept, so it is visible in play.

## E13. Every scenario, Rubble Garden included (2026-10-03)

**Setup.** `rubble_viewer all` at `f9007f4`. The garden starts with 2,133 free
and 718 paper-thin; the garden's 6 m bridge deck is 1 m wide, the other two
1.5 m.

**Result.**

| Scenario | Largest fragment | Outcome |
|---|---|---|
| `garden_tall_columns` | 3 | the 1 m and 0.7 m columns cut and left standing: free +98 (R1) |
| `garden_short_columns` | 21 | the 1 m and 0.7 m columns fall; the 1.5 m one is not severed |
| `garden_boundary_column` | 11 | falls |
| `garden_table_one_leg` | 4 | stands |
| `garden_table_every_leg` | 4 | slab cut free and left standing: free +451 (R1) |
| `garden_hoodoo_stem` | 233 | the cap falls |
| `garden_island_chip` | 1 | chipped, stays up |
| `garden_stalactite_root` | 8 | falls; paper-thin +11 (R4) |
| `garden_short_bridge` | 1 | deck cut free and left standing: free +33 (R1) |
| `garden_lip_root` | 15 | the 0.7 m lip comes away piece by piece |
| `garden_lip_underside` | 3 | invariants hold |
| `garden_hill` | 31 | 44 fragments over 30 grenades; blast 18 free +1 (R5) |
| `garden_fins_and_walls` | 9 | invariants hold; one grenade doesn't cut a wall through |

All 19 scenarios pass, with R1, R4 and R5 pinned as `known_gap`. The full
suite, `cargo test --release`, passes: 1,684 tests.

**Conclusion.** Opened R1, R4, R5. R1 is the one the design has to answer
before anything else.

## E14. Racing searches instead of a fixed margin (2026-10-03)

**Question.** If the search region grows to take in every bearing piece that
a race out of the crater closes off, do the pieces R1 left standing fall, and
does anything else change?

**Setup.** `f3563f3`: `terrain/split_race.rs`, called from `Crater::before_in`
(DESIGN.md "Growing the region"). `rubble_viewer all`, then `cargo test
--release`. The race's own unit tests check it on hand-built graphs, including
that it never walks the larger side of a cut.

**Result.** The four R1 known gaps stopped showing, as the suite reported by
failing them:

| Scenario | Before (largest fragment, change in free) | With the race |
|---|---|---|
| `long_bridge` | 20, free +298 | 465, free falls to 0 |
| `garden_tall_columns` | 3, free +98 | 86 (the 1 m column), free −4 |
| `garden_table_every_leg` | 4, free +451 | 547 (the slab, edges and all), free −96 |
| `garden_short_bridge` | 1, free +33 | 65, free −36 |

The unit test that pinned assumption A, a column 58 samples tall cut at its
foot, now drops the column as one 522-sample piece; it became
`a_column_cut_at_its_foot_falls_whole`. The garden's decks became 1 m wide (a
grenade cannot sever 1.5 m, E12), and a new `garden_long_bridge` drops the 28 m
deck's middle as a 461-sample piece. Every other scenario's result is
unchanged, including R4 and R5. All 20 scenarios pass, and so do the 1,690
tests.

**Conclusion.** Fixed R1. The rules that judge a piece are untouched; only
the region they read grew.

## E15. What the race costs (2026-10-03)

**Setup.** `terrain_perf --level <level> --blasts 40 --repeats 3`, at
`f3563f3` and again with `closed_off` returning `None` (the race off), a
temporary edit that was reverted.

**Result.** The `cut loose` stage, ms per grenade:

| Level | Race | Mean | p95 | Max | Fingerprint |
|---|---|---|---|---|---|
| `test_arena` | off | 0.339 | 0.445 | 0.958 | `3ee6e924…` |
| `test_arena` | on | 0.443 | 0.518 | 1.135 | `3ee6e924…` |
| `rubble_garden` | off | 0.300 | 0.334 | 0.373 | `e90c0b86…` |
| `rubble_garden` | on | 0.445 | 0.496 | 1.194 | `e90c0b86…` |
| `skyway` | off | 2.479 | 17.702 | 23.987 | `eab0fd0c…` |
| `skyway` | on | 2.660 | 18.676 | 24.568 | `eab0fd0c…` |

The fingerprints are the same with the race on and off: on these sweeps, which
cut nothing long free, it changes no terrain.

**Conclusion.** The race adds 0.1–0.2 ms a grenade on average, and up to
0.8 ms in the worst blast measured. `skyway`'s cost is there without the race:
opened R17. Not yet measured: a blast on a large authored island that is not
the largest piece racing, which the race walks whole, up to its budget.

## E16. Where R4's paper-thin samples are, and the thin arch (2026-10-03)

**Question.** The play-test showed one stalactite that already looks
paper-thin before any blast. Is that R4? And does R9 still show in the garden
now that `Arch` is fixed?

**Setup.** At `1f58fba`, two temporary probes that were then reverted:
- `PAPER_DUMP` made `Search::paper_thin_samples` print every paper-thin
  sample. `rubble_viewer garden_stalactite_root`, with the lists before and
  after the blast diffed.
- `probe_thin_arch` put two grenades at each foot of the garden's 0.8 m arch,
  at (81, 2.4, 84) and (88, 2.4, 84).

**Result.**
- R4: 11 samples are new, and none went away. All have density 0.01 (skin),
  at x 23.0–23.5, y 5.0–7.5, z 60.5–61.0: the 0.9 m stalactite, 2.3 m from the
  blast at (22.2, 7.4, 59.0), not the one the grenade hit. 22 stalactite
  samples were paper-thin as authored, including the 0.5 m stalactite, which
  is one voxel across and can only be drawn as a sheet. That is the one the
  play-test saw.
- Thin arch: the fragments were 10, 1, 37 and 0 samples across the four
  blasts, and the free count went 2,493 → 2,484: the arch falls, and nothing is
  left free. Blast 0 raised the paper-thin count from 718 to 720.

**Conclusion.** R4 follows from R3: lifting the free skin exposes skin behind
it as paper-thin, outside the paper rule's reach. R9 does not show in the
garden. The paper-thin strip the play-test saw is the sub-voxel stalactite,
there by design.

## E17. A rind is a lip across an edge or a corner (2026-10-04)

**Question.** If a weak sample that marching cubes draws whole may be a lip
through any of its 26 neighbours, do the R3 edge strips go, and does anything
that should fall stop falling or any flap come back?

**Setup.** At `75cdbd0` plus `Role::Rind` in `terrain/fragment.rs` (ISSUES.md
R3, Fix). `rubble_viewer all`, before and after. Two temporary probes, reverted:
`LIFT_DUMP` made `Search::lift` print every lifted sample, and `LOOSE_DUMP` made
`Search::loose_samples` print every free sample at each audit. `terrain_perf
--level levels/rubble_garden.level.ron`, before and after.

**Result.**

| Scenario | Free as authored, before → after | Fragments, before → after |
|---|---|---|
| `rim_cusps` | 0 → 0 | 12 → 11; still nothing left floating or paper-thin |
| `arch_both_legs` | 9 → 0 | 7 → 6, largest 92 → 95 |
| `arch_one_leg` | 9 → 0 | 4 → 3 |
| `long_bridge` | 194 → 0 | 17 → 11, largest 465 both |
| Rubble Garden (every `garden_*`) | 2,493 → 1,186 | as below |
| `garden_short_bridge` | | 19 → 15, largest 65 → 63 |
| `garden_long_bridge` | | 19 → 15, largest 461 → 459 |
| `garden_hill` | | 44 → 33, largest 31 → 2 |

- Paper-thin as authored is 718 in the garden and 24 on `long_bridge`, before
  and after: the edge strips were never drawn paper-thin.
- `garden_stalactite_root`, grenade at (22.2, 7.4, 59.0): before, 2 fragments,
  9 samples. `LIFT_DUMP` showed them all at density 0.01: 8 down the corner of
  the 0.9 m stalactite at x 23.0–23.5, z 60.5–61.0, and 1 at (21.5, 7.5, 58.0)
  on the skin of the 1.2 m one. After, nothing falls and paper-thin stays at
  718. Grenades at the roots: (21.5, 8.0, 59.0) drops nothing; (21.5, 7.6, 59.0)
  drops the 1.2 m stalactite, 3 fragments, largest 44; (25.0, 8.0, 59.0) and
  (23.5, 8.0, 61.0) drop 23 samples each. No invariant breaks at any of them.
- `garden_hill`: blast 18 left one more sample free before; after, blast 10
  leaves one more (1,186 → 1,187) and blast 18 two more (1,187 → 1,189).
  `LOOSE_DUMP` puts the new samples at (66.0, 2.5, 63.5), (66.5, 1.5, 64.0) and
  (66.5, 2.0, 63.5), density 0.02–0.04, drawn whole. Each joins a free piece of
  35–37 samples, none denser than 0.09, spanning x 65–67, y −0.5–2.5,
  z 61–64: into the caves, 3.7 m below the blast.
- `terrain_perf` on the garden: cut loose 0.442 → 0.438 ms mean, 1.194 → 1.214 ms
  worst. Mesh fingerprint `32799680603a21ed` both.
- `cargo test --release --lib`: every test passes once the two scenarios are
  re-pinned. Two new `fragment.rs` tests: `a_box_on_the_lattice_keeps_its_edges`
  fails with the rind lip limited to faces, and
  `a_thin_flap_touching_ground_at_an_edge_falls` fails with every weak sample
  allowed all 26 neighbours. `level_check::rest` fails before and after with the same output.

**Conclusion.** The rind lip removes R3 and with it R4, and `rim_cusps` shows
no flap coming back. E13's reading of `garden_stalactite_root` was wrong: its
grenade never dropped a stalactite, and its fragment was R3's strip. The
scenario now uses (21.5, 7.6, 59.0). The `garden_hill` breaks join a weak-only
piece the search cannot see the end of; they are R5, now at two blasts.

**Issues.** Closes R3, R4. Updates R5.

## E18. Where `skyway`'s cut-loose time goes, and what charging per m³ moves (2026-10-04)

**Question.** Which of `skyway`'s blasts pay R17's 24 ms, and in which part of
`cut_loose`? Separately, how big is R2's fix?

**Setup.** At `689c07b`. `terrain_perf --level levels/skyway.level.ron`, then
temporary probes timing the race, `Crater::before_in`, the post-carve read and
`Search::run`, reverted. After the fix: `terrain_perf` on `test_arena`, the
Rubble Garden and `skyway`, and `rubble_viewer all` against `689c07b`. For R2:
cost × step³ in `effective_radius`, `cargo test --release`, `rubble_viewer
all` and `terrain_perf` on the Rubble Garden and `island_sea`, reverted.

**Result.**

- Blasts #9 (92, 1, 29) and #16 (92, 4, 50) cost 25.6 and 19.9 ms in `cut
  loose` and cut nothing loose. Every other blast is 0.26–0.58 ms.
- At both, the race took 0.4 ms (229 samples) and closed nothing, so the
  region was the survey alone: 89 × 89 × 89 samples, against 17³ elsewhere.
  `Search::run` took 23.6 and 18.6 ms over it.
- 89 samples at 1 m voxels is a radius of about 12 m with the 32-voxel margin:
  the charges are in the open, and `effective_radius` pays for the nearest rock
  however far it is.

| Level | `cut loose` mean / worst, before | after | fingerprint |
|---|---|---|---|
| `test_arena` | 0.48 / 0.52 ms | 0.41 / 0.44 ms | `0d5349cdc69f039f`, unchanged |
| Rubble Garden | 0.49 / 1.25 ms | 0.45 / 1.28 ms | `32799680603a21ed`, unchanged |
| `skyway` | 2.86 / 26.1 ms | 0.48 / 1.08 ms | `48713b9006f02ac8`, unchanged |

- Sizing the box by the changed samples took #9 to 1.25 ms; clipping the race's
  seeds to them, 1.02 ms. What is left is a search over a cap that dirtied six
  chunks.
- `rubble_viewer all`: byte-identical report before and after.
- A new unit test, `a_charge_in_the_open_reads_only_around_what_it_cuts`, reads
  23 × 14 × 23 samples; with the old sizing it read 85³ and fails.
- R2 trial: the results are in ISSUES.md R2, "Size of the fix".

## E19. Craters independent of voxel size (2026-10-04)

**Question.** With the yield charged per cubic metre, what else makes a crater
depend on the voxel size, what does each part cost, and which scenarios move?

**Setup.** At `efa0e6e`. A unit test detonating `BlastConfig::default` on flat
sand and rock at 1, 0.5 and 0.25 m, at the surface and 4 m down. `terrain_perf`
on `scratch/fine.level.ron` (0.125 m), the Rubble Garden, `island_sea`,
`test_arena`, `thin_ice`, `wrecking_yard`. `rubble_viewer all`.

**Result.**

| Material, charge | Radius at 1 / 0.5 / 0.25 m |
|---|---|
| sand, surface | 1.42 / 1.66 / 1.77 |
| sand, buried | 1.42 / 1.59 / 1.54 |
| rock, surface | 1.01 / 1.01 / 1.03 |
| rock, buried | 1.01 / 0.87 / 0.90 |

- Per m³ alone, sand at the surface was 1.42 / 0.79 / 0.39 before it.
- The voxel probe at 1.5 voxels instead of 1.5 m changes these by nothing at
  0.5 m and 6–9% at 0.25 m on flat ground. It matters where the geometry is
  thin, where a 0.75 m probe reads a 1 m ledge as more buried than the 1 m
  lattice does.
- Sampled on the grid's own lattice, the 1.5 m probe made `detonate` take
  1,260 ms on the 0.125 m field. At 1 m spacing: 51 ms.
- Enclosure read only for the voxels paid for: `detonate` 1.20 → 0.16 ms
  (`thin_ice`), 1.21 → 0.18 ms (`wrecking_yard`), about 7 → 1.0–1.4 ms at
  0.5 m. 1 m fingerprints unchanged: `0d5349cdc69f039f`, `041cfc605329ca47`,
  `1c339fa57c62480d`.
- `cut loose` at 0.5 m: 0.4–0.5 → 0.9–1.7 ms, a deeper cut getting a wider
  margin. At 0.125 m: 41 ms (R8).
- Scenarios. `garden_short_bridge`: grenades at x 8.8 and 13.2 left 1.4 m of a
  6 m deck, largest piece 35; one grenade at each end (8.2, 13.8) drops 63.
  `garden_boundary_column`: the crater at y 2.6 left the top 1.4 m, largest 6;
  at y 1.6, 12. `garden_lip_root`: grenades at x 83.6 cut nothing on the third
  blast and left nothing free, largest piece 8. On the cliff top at x 84.4: 22,
  and at 84.8, inside the rock: 41. Taken: 84.4. `garden_tall_columns`, which
  failed in E18's trial, passes. `garden_hill`: nothing is left free any more;
  blasts 9 and 16 each leave one more sample paper-thin (R5).


## E20. Where `garden_hill`'s new paper-thin samples come from (2026-10-04)

**Question.** Which samples do blasts 9 and 16 of `garden_hill` leave
paper-thin (R5), and why does the paper rule miss them?

**Setup.** At `f3d13da`. The paper-thin audit printing every sample with its
six neighbours' densities, diffed blast to blast; probes of those samples'
roles in every pass of `cut_loose`.

**Result.**

- Blast 9 lifted something on all four passes (10, 5, 2, 1 samples). The
  fourth lifted the sample above (61.5, 6.0, 53.0), a 0.019 rind; no fifth
  pass ran, so it stayed, drawn 0.04 voxels thick. Raising the cap to 8 fixes
  blast 9 alone.
- Blast 16's two samples, (62.5, 4.0, 50.5) and (62.5, 4.0, 51.0), are 7 m from
  the crater. Pass 1 lifted a 96-sample piece beside them. Pass 2's region is
  the survey and what the race closes off, and the race runs on the grid as it
  is, so it no longer saw that piece: the region shrank by a voxel and the two
  samples sat on its face, held. Out of the paper rule's reach (crater radius +
  2 voxels) they would have been lips anyway.
- A first fix, paper rule on any sample face-adjacent to a lifted one, fixed
  both but unzipped authored paper: a column's lattice-face strip in
  `garden_tall_columns` lost one sample per pass up to the cap, and three
  blasts ran all 8 passes. Those strips were paper-thin as authored.
- Kept: the paper rule applies within the undercut as before, and anywhere
  else to a sample the blast made paper-thin (thick in the field before it,
  thin after). The region always takes in what earlier passes lifted, padded by
  3 samples. Over every scenario, searches per blast: 1 (55), 2 (55), 3 (19),
  4 (3), 6 (1); the cap is 8. `cut loose` and the fingerprints on `test_arena`,
  the Rubble Garden and `island_sea` unchanged.

## E21. Scree flown against the garden (2026-10-04)

**Question.** Once graded and launched by `RubblePlanner`, does every piece of
scree fall clear of where it broke and land, in every scenario?

**Setup.** `rubble_viewer all`, each blast followed by `TerrainWorld::update`
and every scree `Flight` stepped at 60 Hz against the remeshed terrain. Blast
shove: `Explosion::new(centre).physics_impulse()`. `render_perf` on the Rubble
Garden at (84.4, 50.5), the cliff lip, with synchronization validation.

**Result.**

- No piece expired: every one landed, 22–107 frames after it broke off,
  dropping 0.2–9.5 m.
- First version, any hit a landing: `garden_fins_and_walls` had 13 of 18
  pieces land on their first frame, 0.15 m from where they started (R18), and
  the table legs landed 0.3 m *above* where they broke, two frames in, thrown
  up into the slab. With walls and ceilings glanced off: no first-frame
  landing anywhere, every drop positive, the table legs land 3 m down.
- Most fragments are dust: of `garden_hill`'s 160, 18 are scree; the rest have
  no bearing sample, or are under 0.02 m³ (only at fine voxels: one sample at
  0.5 m is 0.125 m³).
- `render_perf`: draws go from 2 to 5 while three pieces fly and back to 2 once
  they land. `rubble_spawn` (grade, mesh, AO) 0.7 ms for the blast. No
  validation or synchronization messages. A snapshot 0.23 s after the blast
  shows the lip's grass-topped pieces in the air with the terrain's texture.

## E22. Boulders on the garden (2026-10-04)

**Question.** Does every boulder, made a body of carved bricks, come to rest
in the world without starting inside the ground?

**Setup.** `rubble_viewer all`. After each blast and remesh, the blast's
boulders are placed in a fresh `PhysicsWorld` and stepped at the game's
cadence (60 Hz, 1/240 s substeps) on the terrain, the blast's shove thrown on
the first frame, for up to 12 s. A boulder is judged ejected if after its
first frame it is more than 5 mm from where free flight (the shove's velocity
and gravity, integrated as the solver does) would put it: the solver resolves
an overlap by moving the body, not by adding energy, so an energy check (tried
first) cannot see one. Probes, since removed, measured mesh vertices and the
remeshed terrain's vertices against each boulder's bricks.

**Result.**

- Bricks from sample cubes: the median mesh vertex sat 0.39 voxels inside the
  brick faces (R25). Fitted to the mesh: within 0.1 voxels (the inset).
- With bricks overlapping the ground by 0.6 voxels (inset set to -0.6), the
  energy check flagged nothing; the drift check flags them.
- At the real inset, three boulders were ejected, by up to 6.6 cm: their
  bricks held ground samples, up to 1.2 voxels deep (R26). With ground-aware
  shaping none does, and one remaining boulder drifted 9 mm. With its spin
  set to zero the drift was under 0.01 mm: its end swung into the ground
  (R27).
- Now: 11 boulders across 9 scenarios, 1–11 bricks each, all at rest within
  1.3–5.6 s, dropping 1.3–9.7 m. A blast's shove moves a boulder of tens of
  tonnes by millimetres a second, so they fall where they broke.
- `RubblePlanner::plan` for a blast with a boulder: 0.3–5 ms (R28).
- `render_perf` on the garden's columns, with synchronization validation: no
  messages, but a grenade dropped from above at a column's foot cratered
  beside it without cutting it loose, so this run saw no boulder drawn.

## E23. Grading by core, and bricks over holes (2026-10-04)

**Question.** After the Phase 3 play-test: why did big tower chunks crumble,
and why could the player stand over a hole in a fallen slab?

**Setup.** A probe over every scenario listing fragments of 0.25 m³ or more
that did not become boulders. Two new shaper tests: a 16 × 2 × 16 slab with a
4 × 4 hole, and a slab with four stalactites under it, counting air samples
held deeper than the inset.

**Result.**

- `garden_tall_columns` cut an 8.5 m³ piece 8 m long with 64 bearing samples
  and no core sample, graded scree; likewise 2.0 m³ and 1.5 m³ column pieces.
  Without the core rule: 4 boulders on the tall columns, 3 on the lip, all at
  rest; 40 boulders in all.
- Three of those failed the first-frame check, all of 1–3 samples: one at
  1 m voxels on `rim_cusps`, two of 3 samples at 0.5 m. At least 8 samples:
  no failures, but the fins' and hill's pieces of 4–7 samples (0.5–0.9 m³)
  went back to scree. At least 4: no failures, and only 2–3-sample chips are
  scree.
- The slab with a hole: one brick, 32 air samples held. The stalactites: 12
  bricks, 188 held. With air forbidden and the box-shrinking cut, both hold
  none.
- The seeded lumps then fell to 0.58 of their samples' volume, with 7 bricks:
  strands one sample thick, the inset off every face. The surface check holds
  them; the volume floor was dropped from the test.

## E24. The hill's shell as parts (2026-10-04)

**Question.** Can a fragment too intricate for one body come down as several,
each resting on its own bricks?

**Setup.** `garden_hill_shell`: 28 grenades in two rings round the hill's
foot (radius 9 m at 3 m up, 8 m at 4.5 m). A single ring of 10 at 2.5 m cut
only chips. Shaper unit tests: a ball, a hollow dome, 300 seeded lumps shaped
recursively through their parts.

**Result.**

- Blast 24 frees the shell: 1,370 samples, 171 m³.
- Every held air sample counted as a gap: a ball of radius 4.5 cut into 15
  parts. Counting only air between the cell's own samples along an axis: the
  ball is one body, the shell 49 parts.
- 49 parts: about 25 pushed out on their first frame; each settled alone, 1.
  With air beside another part written as -1: 15 parts, 2 failures. Lines
  widened to the 13 of the lattice: one part's bricks still held two air
  samples 0.78 voxels deep, a notch whose far side was another cell. Judged
  against the whole fragment (`Occupancy::encloses`) instead of the cell: 19
  parts, all at rest, none pushed, none holding enclosed air.
- With the shaper's air splitting switched off, the harness flags two bodies
  holding air and two pushed out.
- Cost: 94 ms to plan the shell's blast; the table's 16 ms, from 1.4 (R33).

## E25. Cracking instead of slicing (2026-10-04)

**Question.** Does the shell crack into patches, each one connected, each
resting on its own?

**Setup.** `garden_hill_shell` and every other scenario, with
`rubble::Cracker` (roughness 1.5) choosing the parts. Each part settled in a
world of its own as a control. Part sizes from each part's mesh.

**Result.**

- With face-midpoint ground points: 18 parts, all at rest, but two pairs on
  the shell and one on the hoodoo pushed out on their first frame; settled
  alone, none was. Ragged seams interlock, and a brick slipped into the
  corner of a sibling's tooth.
- With the 26-neighbour ground points: no failures in any scenario; the
  shell is 32 parts of 24–79 samples, 2–5 m across, spread over the dome.
- No boulder anywhere is more than one face-connected piece.
- Planning the shell's blast: 230 ms (R33); the table's: 28 ms.

## E26. What does not become a body, and why (2026-10-05)

**Question.** Which sizeable pieces vanish, and by which rule?

**Setup.** A probe over every scenario listing pieces of 0.5 m³ or more not
planned as boulders, with their measure. Then large skins graded as boulders,
and as scree, through `rubble_viewer all`.

**Result.**

- Every such piece but two was a skin (no bearing sample): 21–57 samples on
  `garden_hill` and `garden_hill_shell`, 5–9 elsewhere. The two others were
  single samples at 1 m voxels on `rim_cusps`, scree for being under 4
  samples.
- Skins as boulders: an 8-sample skin started inside the cave floor, and five
  of the shell's 32 parts never came to rest in 12 s.
- Skins as scree: they fall 0.2–9 m before shattering; one per hill scenario
  lies flat on the floor and crumbles in place (exempt from the first-frame
  landing check). The shell's five still did not rest in 12 s: skins now
  draw spins from the planner's seeded sequence, changing every later spin.
  Given 40 s the pile rests at 12.2 s, so the harness allows 20 s.

## E27. Slivers from cracking (2026-10-05)

**Question.** Where do the slivers on cracked pieces come from, and what
removes them?

**Setup.** `garden_pavilion_piers` (four grenades through the pavilion's
piers) and every scenario, with an invariant comparing a fragment's
paper-thin samples with its drawn pieces'. A debug pass in
`Fragment::split` classifying each thin sample's neighbours and counting
settling passes.

**Result.**

- Before: pavilion roof 54 → 202, shell 2 → 140, hoodoo 5 → 19.
- Moving a thin sample to a part on its thin side: 56, 142, 13, and two
  pavilion parts pushed out on their first frame; on the shell every one of
  the 8 passes still moved samples: they bounced.
- Shared seam air left at its own density instead of -1: 58, 127, 7. Smooth
  cracks (roughness 0): 60, 133, 16. Neither is the cause.
- The thin samples were crust (density 0.02–0.3) with own rock on one side
  of every axis; thick in the whole fragment only through deep neighbours
  now in two other parts. Moving only to a part that draws the sample
  thick: 110 still thin on the shell, held by no part.
- Crumbling those: every scenario passes, no ejections; 4 of the shell's
  1,425 samples crumble, at most 8 of 190 elsewhere.

## E28. The deposit bias in the engine (2026-10-05)

**Question.** Does E3's `+0.055` hold when the engine's own mesher draws both
sides?

**Setup.** `terrain::deposit` tests: a lumpy rock (r ≈ 3), a 7-plane shard
and an 8 × 2.4 × 6 slab built with `union_solid` at metre voxels, off the
lattice, each deposited at 20 seeded random poses into an empty grid. Volume
from `Fragment::mesh` before and after; surface error from each surface's
vertices read in the other side's trilinear field.

**Result.**

| Bias | Rock | Shard | Slab |
|---|---|---|---|
| 0 | −6.4% | −6.5% | −5.3% |
| 0.055 | −0.4% | +0.4% | +3.6% |
| 0.045 | −1.5% | −0.9% | +1.9% |

- The slab loses less per unit of surface than the curved shapes, so a
  constant that fits one overshoots the other; E3's shelf did not show it.
- Correcting each blend with the samples' second differences (the error term
  of linear interpolation) left the rock −1.6% and the slab +2.3%: the clamp
  at ±1 bends a flat face's field too. Not kept.
- Surface error at 0.045: 0.05 voxel mean, ≤ 0.25 at the 99th percentile,
  for every shape.
- `level_viewer --blast 27.9,2.6,84 --deposit 25,3.2,73` on the Rubble
  Garden: the dropped column is stamped back lying at 69°, its sandstone band
  intact, meshed and shaded as ground.

**Conclusion.** `DEPOSIT_BIAS = 0.045`: within 2% on average for every shape,
not 1%.

## E29. Welding deposits to the ground (2026-10-05)

**Question.** Why do deposited boulders stand free, and what joins them?

**Setup.** Every `rubble_viewer` scenario with every resting boulder
deposited through `Settler`, and the standing-free audit after the deposits.
A debug pass listing each loose piece's samples and their densities.

**Result.**

| Union | Scenario failures | Notes |
|---|---|---|
| plain max | 25+ | arch 76 free, table 332, pavilion 379 |
| smooth max, k = 1.0 / 1.5 | 25 / 24 | open mesh edges at 1.5 |
| + band ties to air | 17 | most specks were `SURFACE_BAND` samples |
| + weld only at bearing strength | 12 | hill's 203 gone |
| split audit (finder before deposits; deposits by bearing samples) | 4 | 1–8 bearing samples |
| smooth max k = 2.0 / 2.5 | 4 / 4 | the residue moves, it does not shrink |
| plain max + path weld, reach 2 / 3 | 1 / 0 | 55 welds, 50 of one sample, 5 of two |

- The specks: a near-zero union pushed into the solid by the band rule made
  isolated samples of density 0.010; ties now go to the air.
- The residue under every smooth radius: thin skins of 5–7 samples, one or
  two of them bearing, lying on the ground or on another skin.

**Conclusion.** A plain max and an explicit weld (R40). The weld is decided
on the lattice, so it does not depend on where samples fall near a contact.

## E30. Phase 4 play-tested: deposits read as weathered (2026-10-05)

**Question.** Does a boulder stamped back into the terrain look like the
boulder that was there a frame before?

**Setup.** Branch `rubble-phase4` in the game: boulders deposited after
sleeping 1 s, in the Rubble Garden.

**Result.** The pop is plain to see. Before, the boulder is drawn from its
own samples on the lattice it was cut from, and its edges are crisp. After,
it has been resampled at an angle onto a lattice that cannot hold an edge
sharper than its spacing, and every edge is rounded: the rock looks
weathered for centuries. The volume and the mean surface (E28) are not what
the eye reads; the edges are. Crumbling or dust to cover the swap would be
stranger still on a boulder the player has carried and put down.

**Conclusion.** Phase 4 dropped. Boulders stay bodies, bounded by the
boulder budget; the code is on `rubble-phase4`. What it was for: physics
cost (to measure in the optimisation pass), piles as ground (a boulder that
fractures like a prop would cover it, R38), and dams (blocked anyway by
water assuming terrain edits only remove material, R44).

## E31. The optimisation pass (2026-10-05)

**Question.** Where does a blast's time go once rubble is complete, and how
much of it can go without changing what any blast does?

**Setup.** `rubble_viewer all`, which now times each blast's carve
(`TerrainWorld::detonate`), remesh and plan (`RubblePlanner::plan`), and a
physics frame of each blast's boulders once all are at rest. Profiles of
`garden_hill_shell` with macOS `sample` at 1 ms, five runs merged. Every
change was checked against the previous report: every outcome the same,
fragment by fragment. `terrain_perf`'s fingerprint unchanged.

**Result.** Worst blast of each scenario, before → after:

| scenario | carve ms | plan ms |
|---|---|---|
| `garden_hill_shell` | 62 → 9 | 158 → 24 |
| `garden_pavilion_piers` | 4 → 3.5 | 49 → 14 |
| `garden_hoodoo_stem` | 3.3 → 3.2 | 27 → 4.8 |
| `garden_long_bridge` | 35 → 1.9 | 5.2 → 5.5 |

- The split race was the carve: each round rescanned every search ever
  started, and with an anchor present the hill's search flooded 45,000
  samples breadth-first before it touched bedrock, on each of three passes.
  A running list that only shrinks, and a frontier that takes the lowest
  sample first (terrain is held from below), bring the worst race to 1,153
  samples, 0.7 ms. With an anchor the outcome does not depend on the order
  of the visit; without one, which search is last can.
- Shaping split every cell after building its 26-sided hull with 20
  `HullDraft::trim`s, most of them for cells later split again or thrown away
  when the fragment cracked into parts. Splitting on the planes alone, and
  building the hull only for cells that become bricks (checked exactly then),
  halved it.
- Every boulder was meshed with AO before it was shaped, and the mesh thrown
  away if it cracked into parts. It is now shaped from marching-cubes
  vertices alone (`Fragment::surface`) and meshed once its shape is final.
- `Occupancy::encloses` walked 13 lines from every air sample;
  `Occupancy::enclosed` sweeps each line once.
- Pieces are shaped and meshed in parallel; launches still draw on one
  stream in the same order, so a blast replays the same.
- A pile at rest: 21 boulders cost 0.026 ms a physics frame, about 1.2 µs a
  boulder, so the budget's 120 cost 0.15 ms. Their meshes average 332
  triangles (32–1,524 over 52 boulders): 120 add about 40,000 to the
  garden's 260,000.
- `render_perf` on the garden's cliff lip (E21's site): the blast frame is
  16.9 ms, of which `terrain_update` 9.2, `explosion` 3.0, `rubble_spawn`
  0.8. `terrain_perf` on the garden: the remesh is a 4.1 ms parallel chunk
  build (AO 36% of its CPU) and a 1.2 ms concat.

**What is left.** The shell's 24 ms plan is a serial chain: 8 ms to shape
the whole fragment only to learn it cracks into 13 parts, 4 ms to split it,
then parts that crack again. Stopping the shaper once it has more cells than
a body takes would save most of the 8 ms but crack into fewer parts, which
changes the boulders. A blast that makes no boulder plans in under 1 ms;
the hitch on an ordinary blast is the remesh, which is the terrain's, not
rubble's.

## E32. Stopping the shaper once a fragment must crack (2026-10-05)

**Question.** E31 left 8 ms of the hill shell's plan in shaping the whole
fragment only to learn it cracks into parts. Cells are only ever split, so
once there are more than a body takes it will crack whatever happens next.
Does stopping there save the time, and what does it do to the boulders?

**Setup.** `BrickShaper::shape`'s first splitting loop stopped once the
cells passed k × `max_bricks`, cracking into ⌈cells / max_bricks⌉ parts.
`rubble_viewer all` against E31's code. Only the hill shell's collapse
reaches the cap on a whole fragment; every other scenario was unchanged.

**Result.** `garden_hill_shell`, its worst blast:

| stop at | pieces | bodies | plan ms |
|---|---|---|---|
| never (E31) | 175 | 21 | 22.2 |
| 17 cells (k = 1, 2 parts) | 187 | 22 | 25.1 |
| 33 cells (k = 2) | 176 | 19 | 24.8 |
| 65 cells (k = 4) | 180 | 22 | 22.0, one part thrown out (R45) |
| 129 cells (k = 8) | 184 | 24 | 22.1 |

Timed inside, with k = 1: shaping the 1,366 samples still took 6 ms, of which
the forbidden points (3,817 ground, 1,711 air) 1.5 ms and sixteen splits 2.1
ms; the split into 2 parts 3.7 ms. Shaping and splitting cost in proportion
to the fragment's samples, whatever the number of cells, so cracking into
fewer parts only adds levels, and each level pays again.

**Conclusion.** Not kept: no stopping point is faster. The cost is in
setting up each shaping, not in the splits it saves.

## E33. Colliders that fit the drawn rubble (2026-12-20)

**Question.** Broken terrain never sat quite on what it lay on. Can boulders
collide as what is drawn of them, using the fitter sculpted props use, without
costing more or looking worse?

**Setup.** `rubble_viewer all`, gauging every boulder both ways (5 cm samples),
at the scenarios' 0.5 m voxels and the same terrain at the test arena's 1 m.
*Bare* is the share of what is drawn more than 5 cm outside every hull, *off the
look* the share of hulls' surface as far outside what is drawn. *Pushed* is over
5 mm off free flight after the first frame. Prototypes tried on branch
`rubble-fit` and not kept: pieces cut by flat planes instead of cracked along
the lattice (as they were, and with the breaks in soil worn), each with hulls
wrapped round the result.

**Result.** Before and after, where cm are median / 90th percentile / most:

| | 0.5 m, before | 0.5 m, after | 1 m, before | 1 m, after |
|---|---|---|---|---|
| Proud, cm | 19.5 / 42 / 63 | 17.8 / 32 / 50 | 27 / 53 / 56 | 21 / 56 / 63 |
| Sunk, cm | 28.9 / 33 / 34 | 11.1 / 22 / 42 | 47 / 67 / 68 | 25 / 43 / 64 |
| Bare, mean | 47% | 2% | 62% | 4% |
| Off the look, mean | 10% | 6% | 20% | 14% |
| Pushed | 0 of 63 | 0 of 63 | 3 of 25 | 3 of 25, 0.7 cm at most |
| Boulders / hulls / corners | 63 / 507 / 11,774 | 63 / 511 / 9,057 | 25 / 116 / 2,680 | 25 / 116 / 2,221 |

Planning the 27 blasts that make boulders, ms on all threads in the quick
profile, two alternating runs each: median 1.11–1.21 before and 0.79–0.89
after, worst 23.2–25.2 and 24.8–24.9, all together 85–87 and 88–89. Every blast
cuts the same pieces loose as before and grades them the same.

Flat cuts passed 24 of 27 scenarios (25 with worn breaks), planned the worst
blast in 43.7 ms (47.6 worn, against 24) and drew 52,234 triangles where the
cracks draw 23,300. Both read as slabs sawn from the hill; the wandering cracks
look like broken earth.

**What the speed took.** Wrapping cost 25 to 35% more than the bevelled boxes at
first. Timed on one thread, building the boxes (58 ms over all scenarios) cost
more than wrapping (46 ms), and all they decided was where to split cells, which
their planes tell without a hull. Cells are now chosen by planes alone. Finding a
hull's edges by corner instead of by hash, and its furthest face in one pass,
made up more with every hull unchanged: the catalogue gauge
(`fit_probe --catalogue`) is the same line for line. Two more wastes were
the rubble's own: a thin column, drawn larger than its samples fill, was halved to
eight hulls that fitted no better, so halves that take nothing off are now let go;
and clearing a hull of the ground built four hulls a cut to keep one, chosen now by
volume before any is built. Growing a hull by one corner
instead of finding it again was faster still and not kept: it splits flat sides
into other triangles, and a fitted shape came out worse.

**What turned up.** Hulls reaching through a ridge between its corners (R47). A
cell 16 m long and 0.25 m thick had no hull, its thickness under 2% of its length,
and left a third of `room_e7_corner`'s boulder bare: such a cell is now halved.
The first-frame check predicted free flight without the velocity re-centring a
spinning body gives its middle, and was up to 4 mm out against a limit of 5.
`garden_boundary_column` passed by luck: over 40 spins its column rolled off the
segment's open edge in 19 before this change and 26 after. Rolling off past the
edge is now told from falling through the ground, which still fails.

No plane was ever wanting between two hulls: 124 pairs were parted at 0.5 m voxels
and none at 1 m, and no hull was let go.

**Conclusion.** Kept: the cracks and the look as they were, and hulls wrapped round
what is drawn of each cell. Closes R46 and R47.
