# Rolling ground

**Status:** `Swell` is built (`terrain::landform::Swell`) and has replaced `Hill`, with `level_check`'s slope warning. Undulation needs nothing new (`TerrainRoughness`). Reshaping the intro remains.

The look we aim for (`docs/VISUAL_DIRECTION.md`) is a calm, velvet lawn over
ground that rolls. A hill's colour comes from the light on its form: warm
where it faces the sun, deep green on its shaded side, glowing along its
crests against a low sun. Our grass shading already does this
(`shader/pile.glsl`), and the lawn has been calmed so the form can show
(`shader/turf.glsl`). What is missing is the form: the intro's ground is
level lawn with banks on it, and none of our tools makes a soft, rolling
hill.

## What the tools make today

All three tests below were rendered on the intro's hub, in a scratch copy of
the level.

| Tool | What a hill comes out as | Why |
|---|---|---|
| `Massif` mass, even with `shoulder` 10 | A flat-topped loaf with steep sides | A mass's top is level by design: the shoulder only rounds the edge of the plateau. That is right for ledges and islands, wrong for a hill. |
| `Landmass` with `rise` ≥ half its width | A smooth flank, but the top is a point, or a sharp ridge along an elongated outline | Its height is a ramp of the distance to the outline, which peaks in a crease along the outline's middle line. |
| `Hill` | A smooth, perfectly round dome | Its cosine falloff is smooth at the top and the foot, but it has only a centre and a radius, so every hill is the same blister. |

From a distance, the landmass flanks already read much like the
reference's hills. The new feature keeps their smoothness and asymmetry and
removes the crease.

## The feature: `Swell`

A heightfield feature beside `Landmass`, `Channel` and `Basin`
(`terrain::landform`). It raises the ground only, so it composes by order
like a landmass.

```ron
Swell(
    // The hill's backbone in (x, crest height, z). A single point is a
    // dome; two or more points make a long hill or a ridge. Crest heights
    // are absolute, as a landmass's are, so the crest can rise and dip
    // along its length.
    spine: [(-40.0, -30.0, 4.5), (-28.0, -20.0, 5.5), (-18.0, -18.0, 3.0)],
    // Horizontal distance from the spine to the foot.
    width: 13.0,
    // One side steeper than the other: the reach on the side the vector
    // points at is shortened by its length (at most 0.85).
    lean: Some((0.6, 0.3)),
    // Noise on the foot's outline, in metres.
    warp: 2.5,
    seed: 401,
)
```

### How its height is made

- **The profile is smooth at both ends.** A swell lifts the ground so far
  toward the crest by a smooth bump of `t = distance from the spine /
  reach`: `(crest − ground) · (1 − t²)²` for `t < 1`, zero beyond, never
  negative. Its slope is zero on the crest and at the foot, so there is
  no crease on top and no kink where it meets the ground.
- **The steepest slope is known in advance.** It is about `1.54 · height /
  width` (the bump's steepest point is at `t = 1/√3`), so an author knows
  before placing a swell whether it can be walked up. `lean` shortens the
  width on one side; the lint below accounts for it.
- **No crease at a bend.** Within one `Swell`, the spine's segments meet
  by a smooth minimum of their distances (over 0.3 of the width), so a
  bending ridge has no crease along the inside of the bend.
- **Overlapping swells meet in saddles.** Each swell lifts the ground so far
  toward its own crest, so where two overlap the second lifts only what the
  first left short: two hills side by side meet in a saddle below their
  crests instead of stacking into a lump, and a swell on a bank rises out of
  it rather than doubling it.
- **Warp moves the foot in and out,** so no two swells are alike and none
  reads as drawn with a compass.

### Undulation

A field of swells alone is a set of hills on flat ground, and the reference's
ground never lies dead flat between them. No new feature is needed for that:
a level-wide `TerrainRoughness` at a long wavelength and a small amplitude is
undulation. The intro has one first in its feature list (33 m, ±0.4 m), so
the landforms after it (the lake, channels, landmasses) set their own heights
over it, and it shows only on open ground. At ±0.4 m it is too faint to read.
Reshaping the intro raises it, and checks what stands on the ground with
`level_check`.

## Constraints

- **Walkable.** A swell steeper than the character can walk up is a wall.
  `level_check` warns where a swell's steepest flank exceeds the traction
  planner's slope limit (`GaitParams::max_ground_slope_degrees`, 40°): each
  crest's rise over the lowest ground round its foot, on the profile's known
  steepness (`level_check::ground`).
- **Things standing on it.** A swell changes ground that objects are placed
  on. `level_check`'s rest and placement checks already catch anything left
  floating or buried; place objects after the ground is shaped.
- **Water.** Swells raise the ground only, so they can block a stream but
  never open a hole for a lake to drain through. `level_check`'s water rest
  check covers it.
- **Ledges.** Ground soft enough to read as rolling is not ground to climb.
  Ledges stay massif work, and a swell beside a ledge must not fill it in.
- **Islands' tops are heightfield ground too,** so a swell works on any
  landmass: the hub, the walks, the Earth and Water islands. It does not
  work on a massif's top (the hops, the banks). A `Mass` that wants a rolling
  top would need a swell of its own inside the mass's profile; leave that
  until a level needs it.

## Plan

1. **`Swell` in `terrain::landform`,** with unit tests:
   - the slope is continuous across the spine and at the foot (finite
     differences);
   - the steepest slope matches `1.54 · height / width`;
   - a swell never lowers the ground;
   - overlapping swells meet in a saddle lower than either crest.
2. ~~`Undulation`~~: already there as `TerrainRoughness` (see above).
3. **A `level_check` slope warning,** proved able to fail on a swell that is
   too steep.
4. **The intro, reshaped:**
   - a few long swells on the hub's lawn, set back from the lake and the
     temple's sightline;
   - the walks rolling between their banks;
   - gentle undulation everywhere else.

   Rendered from the arrival, the walks and above, then played. Objects are
   re-bedded with `level_check`.

`docs/LEVEL_FILE_FORMAT.md` gets both features when they land.
