# Ground cover

**Status: design, not built.** A throwaway prototype (hard-coded in the
shader, never committed) was rendered to test the vision below.

Every lawn in the game is one olive grass today, and every stone is the
colour of its voxel material, whichever level and area it is in. Ground
cover gives each part of a level a look of its own: a golden pasture, a dark
fen, a heath in flower. It is done by data that an artist can extend, not by
code per level.

## The vision: the intro, area by area

Each area is told apart by **hue and texture scale, not by brightness**.
Every cover keeps the lawn's light level (the albedos are pinned by the
lighting, `docs/VISUAL_DIRECTION.md`), so none goes pale or electric.

| Where | Cover | What it looks like | Why it suits the area |
|---|---|---|---|
| Hub, arrival | **Lawn** | Today's olive lawn: tidy and short, dry and lush in broad patches. | The reference everything else departs from: the civilised middle, round the temple. |
| The walks out to the areas | **Flower meadow** | A fresher green, flecked with small pink blooms that gather in drifts and blend to a faint blush at a distance. | Leaving the hub feels like walking out into the garden. |
| Blocks | **Dry pasture** | Straw and ochre green, sun-bleached, with coarser blades and a few yellow flecks. The stone is warmed toward honey. | Open, level ground for stacking and shoving: a work yard in the sun. |
| Creature | **Fen** | A deep blue-green that is darker and lusher than anything else, with pale tufts of cotton grass. The stone is cooled and greened, as if mossed. | The sunken hollow reads as low, damp ground where something lives. |
| Water island | **Moss** | A vivid emerald velvet with a fine grain and a few rust-red spore heads. The stone is cool grey. | The wettest place; the island's grass reads as moss beside the falls. |
| Earth island | **Heath** | Olive-brown, densely flecked with heather mauve that becomes a purple cast across the whole plateau at a distance. The stone is warmed. | Old, dry, rocky upland over a cave. |

Renders of the prototype (`level_viewer`, intro daylight), in the
scratchpad:

- `q_over.png`: the whole cross from the south-east.
- `p_blocks.png`: the Blocks walk and the pasture.
- `q_creature.png`: the fen round the hollow.
- `q_earth.png`: the heath.
- `p_water.png`: the moss.

From these renders:

- **From above, each area reads apart at a glance.** That is most of what
  was missing. Boundaries run through as soft, wandering blends tens of
  metres wide; they should never be lines.
- **Flecks are cheap and do the most.** At a distance, the heath's mauve and
  the meadow's pink are what tell the ground apart; up close they read as
  flowers. They are one hash per pixel, no geometry.
- **Flecks need slope handling.** They are laid on the ground plane, so on a
  vertical face they smear into stripes (seen on the arch). They must fade
  out on steep ground, as turf already does (`slope_zoning.glsl`).
- **Stone tints are subtle by necessity.** The Earth island stays peach,
  because limestone's own colour under a low warm sun dominates. A cover
  only nudges its stone. Which stone a place is made of stays the level's
  material call.

## Principles

1. **Cover is look; material is substance.** A cover never changes what the
   ground *is*. That stays the voxel material: what destruction spends
   against, how it grips, what breaks out of it. Grass is still Grass under
   heath. The cover changes only how grass, and the bare ground beside it,
   is drawn and what the meadow sows on it. This is the same split
   `turf.glsl` and `slope_zoning.glsl` already keep.
2. **A cover is a named set of parameters, not code.** Adding a cover means
   adding a catalogue entry, not writing a shader. The shader evaluates one
   parametric look; covers differ only in its parameters. That is also what
   makes blending between covers free: blend the parameters, evaluate once.
3. **Levels say where, the catalogue says what.** A level places covers in
   regions; the catalogue defines them. A level may also define covers of
   its own, so an artist can give a level a look that no other level shares
   without touching the shared catalogue.
4. **Light level is pinned.** A test holds every cover's mean albedo
   luminance within a band of the lawn's. Covers vary hue, contrast and
   scale, not exposure.
5. **Cheap where it does not show.** The cost is per terrain pixel: two
   texture fetches, a parameter blend and one fleck hash. No geometry is
   added. Meadow sprigs, which do cost geometry, stay opt-in per cover.

## Architecture

```text
 ground/covers.catalogue.ron        level file
 (named GroundCovers)               ground: (base, regions, covers)
        │                                 │
        └──────────┬──────────────────────┘
                   ▼
            GroundPlan  ── resolves names; ≤ 8 covers in use per level
                   │
                   ▼ rasterise regions (feathered, in order)
            GroundMap  (CPU: cover weights on a 2 m grid over the level's xz)
             │      │                         │
 upload once│      │ cover_at(x, z)          │ looks → GPU table
             ▼      ▼                         ▼
   weights texture   MeadowSystem (sprig     cover table (storage buffer,
   (set 0)           mix and density per     set 0): one TurfLook per cover
                     cover); later dust,     in use
                     footsteps
             │                                │
             └──────────────┬─────────────────┘
                            ▼
              shader/ground_cover.glsl: weights at the fragment (coordinates
              warped by noise so the edges wander) → blended TurfLook
                            ▼
              turf.glsl / slope_zoning.glsl evaluate it once, as today
```

### Components

- **`GroundCover`** (`src/ground_cover/cover.rs`): one look, in groups that
  mirror what the shader draws.
  - `turf`: colour; dry and lush tints and how broad their patches are;
    blade scale and contrast; edge raggedness; the soil that shows through
    on a slope.
  - `flecks`: up to two kinds, each with a colour, size, share, how much
    they gather in drifts, and how steep the ground may be before they go.
  - `bare`: tints on the ground beside the turf, by family: stone (Rock,
    Limestone, Slate, Ite), soil (Dirt) and sand.
  - `meadow`: tufts and blooms to the square metre, and which bloom kinds
    grow. Zero by default, because sprigs cost geometry (see Open).

  Every field defaults to the lawn's value, so a cover that writes only
  `turf: (colour: ...)` is the lawn in another colour. The lawn's defaults
  are today's shader constants, moved, not copied.
- **`CoverCatalogue`** (`src/ground_cover/catalogue.rs`): named covers, read
  from `ground/covers.catalogue.ron`. It ships with the six above. Like the
  sculpture catalogue, it is the place an artist adds to.
- **`GroundSpec`** (`src/level/`, the level file's `ground:` block):
  ```ron
  ground: Some((
      base: "lawn",
      regions: [
          (cover: "flower_meadow", shape: Ring(centre: (0, 0), inner: 30, outer: 75), feather: 10),
          (cover: "dry_pasture",   shape: Polygon([(62,-50), (150,-50), (150,50), (62,50)]), feather: 12),
          (cover: "fen",           shape: Polygon([...]), feather: 12),
          (cover: "heath",         shape: Everywhere, within: Segment("earth")),
      ],
      covers: { "intro_fen": (base: "fen", turf: (colour: (0.04, 0.13, 0.08))) },
  )),
  ```
  - Regions apply in order, so a later one wins where they overlap, as
    terrain volumes do.
  - Shapes: `Everywhere`, `Circle`, `Ring`, `Polygon`, and later `Painted`
    (a greyscale PNG over the level's bounds, for an artist who would rather
    paint than type).
  - `feather` is the blend width in metres. A level-wide `warp` (default
    12 m) sets how far the shader wanders the edges.
  - A cover entry may start from another (`base:`) and override any field.
  - With no `ground:` block, a level is all lawn, so every existing level
    draws exactly as today.
- **`GroundMap`** (`src/ground_cover/map.rs`): the regions rasterised once,
  at level load, into per-cell weights.
  - At most 8 covers per level: two RGBA8 layers, 2 m cells. The intro's
    320 × 320 m is 160 × 160 cells, 200 KB.
  - `cover_at(x, z)` gives the CPU the same answer the GPU draws. The meadow
    uses it, and later anything that wants it: the colour of a footstep's
    dust, a blast's spray.
  - The map is 2D. Ground stacked over ground, such as a cave floor under a
    lawn, takes the cover above it. That is fine while caves have no turf
    (see Open).
- **`GroundCoverBuffer`** (`src/rendering/ground_cover.rs`): uploads the
  weights texture and the cover table to set 0, next to the stain buffer.
  Both are written once per level load; nothing is per-frame.
- **`shader/ground_cover.glsl`**: the per-fragment blend. `turf.glsl` and
  `slope_zoning.glsl` stop reading their `TURF_*` constants and read a
  `TurfLook` instead. Their logic is unchanged.

### Rejected alternatives

- **A voxel material per cover** (Heath, Moss, ...). This breaks principle 1:
  every new look would also be a new substance that physics, rubble,
  hardness, meshing and the material bands all have to know about. It would
  also blend between covers only across a voxel.
- **Cover ids per vertex, baked at meshing.** This changes the vertex format
  and couples remeshing to the cover plan. A map does neither, and it is
  where a painted map would plug in.
- **A shader per cover.** This multiplies pipelines, and blending at an edge
  would need both shaders evaluated.

## The artist's loop

1. Add or edit a cover in `ground/covers.catalogue.ron`, or in the level's
   own `covers:`.
2. `visual_bench ground` draws every cover in the catalogue side by side, on
   flat lawn, a slope, a turf edge and a stone face, near and far, in one
   image. The luminance test runs over the same catalogue.
3. Place it in a level's `ground:` regions. `level_check --svg` draws the
   region outlines on the schematic, and `level_viewer` shows it in place.
4. In game, R reloads the level and the catalogue.

## Plan

Each step is checked before the next starts.

1. **Make the lawn parametric.** Move the `TURF_*` constants into a
   `TurfLook` that the shader receives from a one-cover table and an all-lawn
   map. Check: renders of every level are pixel-identical before and after,
   and GPU time is unchanged within noise (`render_perf`).
2. **Map, catalogue, level block.** `GroundCover`, `CoverCatalogue`,
   `GroundSpec`, `GroundMap`, the upload and the shader blend.
   - Unit tests: region order and feathering; `cover_at` matches the
     rasterised weights; an empty `ground:` is all lawn; the luminance band.
   - `visual_bench ground`.
3. **Flecks**, with fading by slope and by pixel size.
4. **Bare-ground tints** by family.
5. **The intro's covers**: the six above, placed and tuned by eye from game
   screenshots, not only from the bench.
6. **Meadow by cover**: `MeadowSystem` reads `cover_at` for its sprig mix
   and density. This is gated on the meadow's cost (below), so it may wait.

Steps 1 to 5 add no geometry; GPU time is checked with `render_perf` at
each step. The expected cost is two texture fetches and a few dozen ALU
operations per terrain pixel.

## Open

- **Meadow cost.** Sprigs are 6 M of the intro's 11 M triangles a frame,
  which is why the intro has none. A per-cover density lets sprigs go where
  they matter, such as the walks, and nowhere else. A distance cut-off for
  sprigs is the real fix, and a separate piece of work.
- **Stacked ground.** If a level wants turf on a cave floor under a lawn of
  another cover, regions need a height band (`below: y`). It is not needed
  yet.
- **Stone colour itself.** Tints only nudge stone. If an area wants a
  different rock altogether, that is the level's material choice, and
  perhaps a material palette per level, which is a separate design.
- **Water and stains** are untouched. A cover could later tint pool beds or
  set what a fruit's splat looks like on it.
