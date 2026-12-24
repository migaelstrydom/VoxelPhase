# Ground cover

**Status: moss and the lawn's nap are built; the rest is design.** Moss turned out not to need
the machinery below (a condition map, a growth table on the GPU):

- A segment lists its mossy places: `moss: [(outline, feather, density)]`
  (`src/terrain/moss.rs`). The mesher writes the density at each vertex, as
  1 less the colour's fourth part, so it costs no memory and no binding.
- The shader (`shader/moss.glsl`) decides which faces take it: stone, out of
  the sun, in crevices, in patches. It is paint and light: outlines stay the
  rock's. `MOSS_THICKNESS` there says how plump it is.
- Ground a blast has bared stays bare: air a blast made carries
  `Voxel::opened`, and a vertex facing it has no moss. A piece cut loose keeps
  its moss on its old skin, shaded as it stood, whichever way it lies now.
- GPU cost at 1920×1200: 1.6 ms with a mossy wall filling the screen, 0.5 ms
  across the hollow, 0.1 ms on a lawn.

A second growth is the time to ask which of the design below it needs.

**A lawn has a nap** (`shader/nap.glsl`): the terrain's surface field, read
finer and smeared along the way the grass lies, so that it looks combed. It
takes the place of the stone's dents, and like moss it is paint and light:
- The comb wanders slowly over a flat lawn and runs downhill on a slope.
- Tufts half a metre across lean apart. `NAP_STRENGTH` scales the whole look.
- Each size of detail fades by the field's mips, so near and far have no
  border, and a piece cut loose keeps its nap as it stood.
- GPU cost at 1920×1200: 1.0 ms with a lawn filling most of the screen.

**Standing blades are parked** on the branch `grass-blades`: blades found by following
the eye's ray through a thin layer. It looks wrong up close and on slopes, its
fade to the distant lawn shows as a border, and it does not turn with ground
that a blast has moved.

What came before, already on main:

- The lawn has been calmed: a narrow dry/lush drift.
- Turf stays green up gentle hills.

Rolling ground (`docs/ROLLING_GROUND.md`) comes before this, because the
look we aim for is carried more by form than by cover.

Every level today wears the same grass, and each stone is the colour of its
voxel material. Ground cover lets each part of a level look like a
particular kind of place:
- a damp hollow where moss grows on the shaded side of every rock;
- a sunny yard of dry, pale grass;
- a heath in flower.

It is built from data that an artist extends; nothing is coded per level.

## Three layers

What the ground looks like comes from three layers, each with one job:

| Layer | What it is | Who sets it | Physical? |
|---|---|---|---|
| **Substance** | The voxel material: Grass, Dirt, Limestone, ... | The level's terrain (material layers, surface bands, skins) | Yes: toughness, grip, what breaks out. The only layer physics reads. |
| **Growth** | What lies on the substance: turf, moss, lichen, dust, damp. Each kind looks a certain way and grows by rules. | The growth catalogue | No: look only |
| **Conditions** | How wet, how exposed and how kept a place is, which growths it bears, and their strength | The level's regions | No |

- **A different rock** (other properties, other weathering) is a substance
  change. That means a new material, and in time a data-driven material
  catalogue, which is separate and larger work: physics, rubble and meshing
  all read materials. This design leaves room for it: growths key on
  properties the substance exposes (hardness, pile), never on a material's
  name. A new rock therefore takes moss with no change here.
- **Mossy rock** is a growth on stone. It is not a tint of the stone, and
  not a new material.
- **If moss should make rock slippery,** that is substance again: a
  surface condition that physics reads. It is out of scope here.

## Growth

A growth is a named catalogue entry. It has two halves.

**How it looks.** A colour and its variation (drift between two tints), a
texture scale and contrast, flecks (small marks such as blooms, heather,
spore heads or cotton grass: their colour, size, how they gather in drifts,
and fading to their mean colour with distance), and how it changes the
surface's finish (moss dulls the stone's sheen, damp darkens it and adds
gloss).

**Where it grows.** A weight from 0 to 1 built from facts the shader
already has at each terrain pixel, each with a range the growth wants:

| Fact | Source | Example use |
|---|---|---|
| Facing up (n.y) | geometric normal | dust on ledges, moss on tops of rocks |
| Facing the sun | normal · sun direction | moss on the shaded side, lichen on the lit side |
| Enclosure | baked ambient occlusion, already on every terrain vertex | moss and damp in crevices and at a rock's foot |
| Hardness | `VoxelMaterial::hardness`, per vertex | lichen on hard stone only, moss on stone and soil |
| Pile | `VoxelMaterial::pile`, per vertex | turf only where the substance is turf |
| Height | world position | damp below a waterline, frost above a height |
| Wetness | the condition map (below) | moss and damp near water, none on a dry yard |
| Wear | the condition map (below) | bare tracks, a mown lawn |

A growth's weight is the product of its rules, multiplied by the strength
the place's conditions give it. A noise threshold then breaks the weight
into patches with ragged edges, as the turf's edge does now, so moss lies in
cushions, not as a smooth fade.

**Turf is the first growth.** Today's `turf.glsl`, `slope_zoning.glsl` and
`pile.glsl` become one entry in the catalogue (pile > 0, thinning on steep
ground), drawn exactly as now. The calmed lawn is its default.

Existing behaviour moves into the catalogue rather than being rewritten:
- The ledge dust in `slope_zoning.glsl` becomes a growth.
- Turf thinning becomes turf's own rule.

At most four growths are evaluated per pixel: the four strongest in the
place's conditions. That keeps the cost bounded however large the catalogue
grows.

## Conditions

A level's `ground:` block places conditions in regions:

```ron
ground: Some((
    base: (wetness: 0.3, exposure: 0.5, growths: { "turf": 1.0, "ledge_dust": 1.0 }),
    regions: [
        (shape: Polygon([...]), feather: 12.0,
         conditions: (wetness: 0.8, growths: { "moss": 1.0, "turf": (look: "fen_turf") })),
        (shape: Polygon([...]), feather: 12.0,
         conditions: (exposure: 0.9, wear: 0.4, growths: { "turf": (look: "dry_turf") })),
    ],
    wet_near_water: Some(6.0),
))
```

- **Regions apply in order** and are feathered.
  - Shapes: `Everywhere`, `Circle`, `Ring`, `Polygon`, `Segment(name)`, and
    later `Painted(png)` for an artist who would rather paint than type.
  - A level with no `ground:` block is today's look: turf and ledge dust
    everywhere.
- **`wet_near_water`** raises wetness within that distance of the level's
  water bodies, computed at load. Moss then follows the shore without being
  drawn round it.
- **A turf look** (`look:`) is a variant of turf's appearance: the dry
  pasture, the fen, the heath of the first prototype. It is a catalogue
  entry that starts from turf and overrides any field.
- **The condition map.** Conditions are rasterised once at load into a
  small map of 2 m cells:
  - wetness, exposure and wear;
  - the strength of up to eight growths in use.

  The map goes to the GPU in set 0, beside the stain buffer. On the CPU,
  `GroundMap::at(x, z)` gives the same answer, for the meadow and later for
  footstep dust or what a blast throws up. The map is 2D: ground stacked
  over ground takes the conditions above it, which is fine while caves bear
  no growth.

## Data flow

```text
 ground/growths.catalogue.ron ─┐     level file: ground: (base, regions, ...)
 (looks and rules, by name)    │            │      level water bodies
                               ▼            ▼            │
                          GroundPlan ── resolves names, ≤ 8 growths in use
                               │                         │
                               ▼  rasterise regions ◀────┘ wet_near_water
                          GroundMap (CPU, 2 m cells)
                           │          │                 │
                  upload   ▼          ▼ at(x, z)        ▼ growth table
              condition texture   MeadowSystem      storage buffer (set 0)
                   (set 0)        (sprigs by
                           │       conditions)          │
                           └──────────┬─────────────────┘
                                      ▼
   shader/ground.glsl: conditions at the pixel → each active growth's
   weight from its rules → its look → layered over the substance in
   catalogue order (turf first, then moss, damp, dust, ...)
```

## Meadow

Sprigs (tufts, flowers, berries) are the one part that costs geometry. They
are 6 M of the intro's 11 M triangles a frame, which is why the intro has
none. Two changes would let them return:

- **A draw radius.** Sprigs drawn only within some tens of metres of the
  camera. Beyond that the flecks and the lawn carry the look.
- **Sown by conditions.** Each growth may name sprigs: the meadow turf names
  flowers, the fen names cotton grass. They are sown where that growth is
  strong, gathered where the ground changes (the foot of a slope, along
  edges) rather than evenly.

## The artist's loop

1. Add or edit a growth or a turf look in `ground/growths.catalogue.ron`.
2. `visual_bench ground` draws every growth on the same test plot (flat
   lawn, a rolling hill, a boulder, a cliff, a crevice, a pool's edge) at
   three wetness levels, in one image. A test holds every look's mean
   luminance within a band of the lawn's: covers vary hue and texture, not
   exposure.
3. Set conditions in a level's `ground:` regions. `level_check --svg` draws
   them on the schematic.
4. R in game reloads the level and the catalogue.

## Plan

Each step is checked before the next starts.

1. **Turf as a growth.** Move turf, its thinning and the ledge dust into a
   catalogue that the shader reads, with an all-default condition map.
   Check: renders of every level are pixel-identical, and GPU time is
   unchanged (`render_perf`).
2. **The rest of the system:**
   - the condition map, regions, `wet_near_water`, and growth rules over
     the facts above;
   - `visual_bench ground` and the luminance test;
   - unit tests for region order and feathering, `at()` against the
     rasterised map, and an empty `ground:` drawing today's look.
3. **Moss** as the first new growth, in the intro's Creature hollow: on the
   shaded sides of rocks, in crevices and round the pond. Judged in game.
4. **Turf looks and flecks:** the dry pasture, fen, heath and meadow of the
   first prototype, placed by region.
5. **Meadow:** a draw radius, then sowing by conditions.

## Rejected

- **A voxel material per look.** This makes every look a new substance that
  physics, rubble and meshing have to know about. It also blends only across
  a voxel.
- **Look ids baked per vertex at meshing.** This changes the vertex format
  and ties remeshing to the cover plan. The map does neither, and it is
  where a painted map plugs in.
- **Flat tints per area** (the first version of this design). Moss and
  dust follow rules about facing, shade and enclosure, and a tint cannot.
  It reads as paint, not growth.
