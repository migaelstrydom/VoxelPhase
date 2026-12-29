# Massifs

Ground modelled as clay is, for terrain that reads as the Bosch garden's
sculpted, soft ground rather than as built boxes (`docs/VISUAL_DIRECTION.md`).
A massif is a `VolumeFeature`; code in `src/terrain/massif/`, level format in
`src/level/massif.rs`, a worked example in `levels/massif_garden.level.ron`
(the same room as `Platform` boxes and as a massif, side by side).

## Shape

```text
  Outline (plan) ─┐
  Profile (section): MassProfile | HollowProfile ─┴─▶ Extrusion ─▶ Field ─(Ramp)─▶ Sloped ─▶ Field

  masses  ─┐
  hollows ─┴─▶ Massif (smooth union, smooth subtract) ─▶ Relief ─▶ rasterise ◀─ SkinPaint
```

- **`Field`** (`terrain/field.rs`) is the contract every authored solid meets:
  a signed distance and a box. The route primitives (`terrain/traversal/`)
  meet it too, and `rasterise`/`excavate` turn any field into voxels. What a
  solid is made of is a separate `Paint`.
- **`Outline`**: a closed curve in plan from a few control points, corners cut
  round (Chaikin) unless `sharp`, moved in and out by noise (`warp`).
- **`Profile`**: a cross-section against distance outside the outline and
  height. `Extrusion` carries one round an outline. A new kind of part is a new
  profile.
- **`MassProfile`**: a level `top`, exact wherever farther than `shoulder`
  inland; a rounded `shoulder` (zero is a crisp, catchable lip); a side
  leaning out by `swell` at the `rim`; a belly falling from the rim to `bottom`
  over `taper`, steepest under the rim.
- **`HollowProfile`**: a pit open to the sky, walls down its outline, a level
  `floor`, the bottom corner rounded by `corner`.
- **`Sloped`**: any field with every height lifted by a `Ramp` drawn in plan:
  as authored up to `from`, rising `rise` by `to`, risen beyond, across the
  whole plan. One mass can so be a low terrace, a ramp and a high terrace; the
  top stays exact, the walls upright, the belly leans with the top. A
  hollow's floor slopes the same way. Distances are divided by the shear's
  greatest stretch, so none overstates how far the surface is.
- **`Massif`**: every mass smooth-unioned (fillet `blend`, widening to `fuse`
  under the lowest rim so bellies melt together), then every hollow
  smooth-subtracted. Any `Field` can be a mass or a hollow.
- **`Relief`**: noise swellings over a field's flanks and belly. Surfaces that
  face up enough to stand on are left alone, so tops stay at their heights.
- **`SkinPaint`**: materials by which way the surface faces (top, side,
  under), read off the form before relief, and by depth counted from a voxel
  under the surface (the sample that colours it). `waver` moves the
  boundaries by noise so the bands lie in strokes, not voxel teeth.

## Rules for authors

- A top is exact; its edge is not. Within `shoulder` of the outline (and
  within `blend` of another mass or a hollow) the ground rounds off. Put
  anything that needs an exact height farther in.
- A shoulder up to 0.5 m is a lip a player catches, hangs from and shimmies
  along, on a lip slanting up to 25° along its wall, swollen, leaning out or
  winding in plan (the Ledge Garden's natural lips, `docs/LEDGE_GRABS.md`);
  a rounder one is a slope, not a ledge. That holds at 0.25 m voxels. A
  0.5 m mesh rounds every lip by up to a voxel itself, and the hands look
  for the face as deep as that (`edge_rounding_at`), so there brows to
  about 1.2 m hold, and the intro ridge's 1.5 m one holds in places. Choose
  per edge by splitting the mass. The intro's ledge and pillar and the
  lips of B1 and C2 are rounded 0.35 m; `every_puzzle_lip_is_held_along_its_length`
  (`character/ledge/garden_tests.rs`) walks each.
- A brink at an exact place needs its `rim` 2 m or more under its top and a
  shallow belly: the rim's own rounding reaches a metre up, and more over a
  steep belly, and takes up to half a metre off the edge. Carry a deep belly on
  a second mass under it.
- Two masses with level tops melted together rise where they overlap, by a
  quarter of `blend`. Make them one outline, or two massifs.
- A massif is paid for by its whole box, air included. Give masses far apart a
  massif each.
- A crisp lip is crisp only on the lattice. Marching cubes cuts off any edge
  lying between lattice planes, up to a voxel wide, and the cut faces up
  enough to take turf, so it reads as rounded. Run a lip along x or z on a
  lattice plane, and give its mass no `warp`: a warped edge drifts on and off
  the lattice, crisp in one stretch and rounded in the next. No puzzle needs
  a crisp lip any more: a rounded one is held (above).
- Masses fillet into each other: two tops at different heights closer than
  `blend` grow a ramp between them. Check reach with `level_check` when a
  rise matters.
- A ramp keeps its turf and stays calm under `relief` up to a grade of about
  1:1 (45°); steeper, it reads as a side, earth and swollen. The game's slopes
  are far gentler than that already.
- Wide and shallow reads as ground; deep and narrow reads as a pot. Aim for a
  mass about four times as wide as it is deep (`rim` to `bottom`).
- A hollow cuts only the massif it is in, not other volumes or the
  heightfield.

## Open

From the art review of the garden (`scratch/massif/review*`, not kept):

- The belly reads cold grey in shade: the level's fill light and the
  limestone's palette, not the massif.
- Material boundaries switch per voxel; a shader blend across about half a
  metre would end the speckle where two meet.
- Two masses of similar size still read as twin lobes below; a per-mass
  blend, or authoring one mass to dominate, may be needed.
- A second, broader relief octave for a few large swellings on big bellies.
