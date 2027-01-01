# Water Rendering

This module draws the game's water: the shallow-water field's surface
(`src/water/`, see `docs/WATER_FIELD_SPIKE.md`), one surface per 8 m chunk
whose vertices carry the water's own height, and the sea's ring past the
map's open edges, a still surface whose level is pushed per draw.

---

## Pipeline architecture

Water is drawn into the HDR scene, between the blended surfaces beyond
its surface and those this side of it. It refracts the scene beyond it, so the
scene is drawn in three passes, the first resolved for the water to read:

```
beyond-water pass               water pass                   blended pass
+---------------------------+   +------------------------+   +-----------------------+
| Sky, terrain, models      |   | Water (reads the       |   | Blended + particles   |
| Blended + particles       |──▶|   refraction target)   |──▶|   this side of the    |
|   beyond the water        | ▲ |                        | ▲ |   water               |
+---------------------------+ │ +------------------------+ │ +-----------------------+
     │                    samples kept     ▲            resolved
     └─resolved─▶ RefractionTarget ────────┘
```

What is this side of the water, falls included, goes over the resolved scene, at one sample a
pixel, as it does in a frame with no water: smoke covers much of the screen
several layers deep, and costs a good deal more laid over samples.

The first two passes draw into the same samples, four a pixel, so where the
edge of a jar is seen against water, the water is drawn in the samples the jar
leaves and in no other. Its shader runs once for the pixel, though, and what it
reads is resolved: the depth to the farthest sample, or at such an edge it
would read the jar's and take it for ground right behind the surface.

`WaterDivide` (`divide.rs`) sorts each blended draw and particle by the water
level under it: from above, what is under the surface is beyond it; from
below, the reverse. A mesh crossing the surface (an ice floe) is drawn on both
sides of the water, each half clipped at the level through `gl_ClipDistance`
(`triangle.vert`'s `clipPlane`). So smoke over a lake covers it, the lake shows
through the dry part of a floe, and what is under the water is tinted and
refracted by it. The divide holds the still draws (the sea's ring, a bench's
pool) and the field's water (`WaterScene::surface_patches`): one level for an
8 m tile that stands still, and one for each column of running water.

A fall has no level. What is this side of the surface but seen through a fall
(`FallsInView`, `falls_in_view.rs`: the line from the eye to its middle meets a
triangle the fall is drawn from) is drawn inside the water pass, after the
surfaces and before the falling water (`WaterLayer`), so a fall covers the smoke
behind it, and that smoke covers the pool behind it. A puff goes wholly before
or wholly after the falls: by its middle, or by its sides where no fall lies
along the line to that, so that none jumps to the front as it drifts out past a
fall's edge. Between two falls it goes before both.

`WaterRenderer::prepare` syncs meshes, uploads ripples and plans the frame's
draws, leaving out tiles and river surfaces outside the view: a surface by
the box around its vertices, falls and all (`RiverParts::bounds`), widened by
as far as swell, ripples and a fall's fray draw it past them. A frame with no
water in view is never split.

The water writes scene radiance like everything else in the pass; the resolve
tonemaps it with the rest of the scene.

Surfaces replace the pixel and write depth; they composite with the
refraction target themselves (refraction, absorption, their soft edges). Falls'
curtains and jets are drawn after every surface by a second pipeline, with
vertices and shaders of its own (`FallVertex`, `fall.vert`, `fall.frag`), that
blends by alpha and writes no depth (`Composite` in `pipeline.rs`), so a curtain of strands shows the pool
it falls into, which the target does not hold. It culls back faces: falling water is a body with a top face and an under face, and only
the one turned to the eye is drawn. Falls side by side, or one inside
another's arc, are blended the farthest first, each fall and jet a run of
indices of its own (`Sheet`, `far_to_near` in `renderer.rs`). A fall is lifted
by the ripples and swell of the surface it hangs from, at the point it hangs
from (`FallVertex::hung`, `river_lift.glsl`), so its top never leaves the lip.

## Meshes

Anything implementing `WaterScene` (`scene.rs`) can be drawn: the game's
`WaterWorld` through `FieldScene`, and the visual bench's fixed `ScenePool`.
It offers two kinds of surface:

- **Still surfaces** (`WaterMesh`): one quad per column, grouped into 8 m
  tiles, one draw per (body, tile). The level and swell are push constants,
  so a level change needs no new mesh; the mesh is built again only when its
  key changes. The sea's ring (`ocean_ring.rs`) is one.

  ```
  x, z = column corners (0.5 m lattice)
  y    = the body's level, pushed per draw
  floor (per vertex) = the lowest floor of the column's span
  ```

- **River surfaces** (`RiverMesh`, `river.vert`): every vertex at the water's
  own height, with its depth, its flow and its foam, one draw per surface. The
  water falling from a surface is a mesh of its own beside it (`falls`,
  `fall_indices`, `sheets`), in buffers of its own.

## The field

The game's water is a shallow-water field (`docs/WATER_FIELD_SPIKE.md`), drawn
through the river pipeline, one surface per 8 m chunk.

```
  WaterField ──▶ DrawnWater ──▶ RiverParts ──▶ RiverMesh ──▶ uploaded
                 (water/drawn)  a mesh per     all of them
                 what is seen   chunk          joined
```

**One snapshot.** Everything a surface shows is read from `DrawnWater`: where
each cell's surface lies, its depth, flow and foam, across which faces the
surface runs on, and the falls and jets. Both sides of a chunk's border, and
a fall and the surface it hangs from, are drawn from the same numbers, however
far the field has moved on. A cell is taken again once it differs by more than
can be seen: a millimetre of depth, or two parts in a thousand of it where that
is more, up to half a centimetre, since deep water simmers wherever anything
runs into it. Along a chunk's border that is always a millimetre, and a cell
there stays as its neighbours were told it is until it has moved by that much.

A chunk whose water, or whose neighbours' along the border, is drawn differently
has its *version* moved, and its *shape* too when a cell came or went, water
parted or joined, or a fall began or ended. `RiverParts` brings every surface
whose version moved up to date each frame, on threads: while its shape holds,
each vertex reads its water again from where it was laid (`sources.rs`); else
it is laid out anew. The two go through the same code and give the same mesh to
the last bit, which a test holds them to.

**Corners.** Cells are not drawn each for itself. The surface is laid on the
corners of the lattice of columns (`corners.rs`): the cells round a corner that
the surface runs on between are one water there, and that water lays the corner
once, one vertex for every square and shore that touches it. Two waters at a
corner lay it twice, at their own heights. The surface runs on across a face
(`water/drawn/joins.rs`) unless

- water falls over it;
- the water on one side stands well over the roof of the other: a pocket under
  a slab beside a lake is a surface of its own, and joined to the lake's it
  would ramp up to it;
- next to nothing runs across, down a step it would fall over: a film on a
  ledge above a pool.

A corner stands at the mean of its cells' surfaces, each weighed by its depth,
so a film coming down a bank barely lifts deep water's edge.

**Squares, shores and lips.** A column with water is a square between its
corners (`lips.rs`), ended along its lip where the water goes over an edge. A dry
column beside water is a shore (`shores.rs`): the water carried out over it from
the corners it shares, laid by the column's own chunk, one piece for each water
that washes it. How far it goes depends on the ground there: just past the
middle of a column whose middle is rock at the water's height, so that it ends
inside a thin wall and not beyond it; all the way across one whose ground slopes
up from under the water, or lies just under it, where a front has yet to run
out; and not at all over a drop. These turn on where the water stands, so each is
noted with the heights it holds between (`Stand`), and water leaving them has the
surface laid out again.

Water that fills its hole to the roof has no surface. Open water beside it is
carried out over its column as over rock: on one side a lake against the wall
over the hole, on the other the water the hole runs out into, up against its
roof. Nor is a film drawn on the upper tread of a step while the water at the
step's foot stands in the same column (`perched`): the column is that water's
shore.

`water_viewer <scenario> --seams` looks for places where the surface does not
run on (`audit/gaps.rs`), and `water_fuzz` does on every frame.

Past the map's open edges the sea is the ocean ring.

Where the field's water falls (`water::field::Fall`: one per face it goes
over, with the velocity it leaves at and the arc it flies down to where it
lands), the mesher hangs a curtain from the cell's edge (`curtain.rs`). The
field decides where water falls and where it comes down, and pours it there;
the mesher only draws it.

```
        end 0      middle      end 1       three strands down each fall: its
   lip ───●──────────●──────────●───       own arc from the middle of its lip,
          ┃╲         ┃╲         ┃╲         and at each end the mean of its arc
          ┃ ╲        ┃ ╲        ┃ ╲        and the arc of the fall its lip runs
   foot ~~┃~~●~~~~~~~┃~~●~~~~~~~┃~~●~~     on into (`DrawnWater::beside`)
```

Two falls side by side share the strand between them, straight on or round a
corner, so the falls of one lip are one watertight body. A fall's middle
strand is the mean of its two ends, so each fall's curtain runs straight
from end to end and a lip running across the lattice (a staircase of edges
facing two ways) is smoothed fall by fall: where it runs on at both ends,
half the fall's own water and a quarter of each beside it. Its first row
hangs from the surface, which ends along the same straight lips: at a
corner where the water goes over both edges, the cut halfway between their
middles (`square`); at an inner corner, where the lip turns into the fall
of the cell across the corner, halfway between the two falls' middles, the
notch filled with surface (`end_offset`). Where the lower column's own
floor carries the ledge on, the surface is carried out over it to where the
water really leaves (`carried_out`). Hung from each fall's own water and
the cells' edges, a lip at two columns to one stood out and back by a
fifth of a metre at every step, a row of teeth.

Each strand's top face follows its arc in `CURTAIN_ROWS` rows; its under face
lies below by the water's thickness, the flow over the lip by its speed,
thinning as it falls. A free end is closed by a cap between the two faces, begun
where the water leaves its cell if the lip is carried out past it, so thick water is
seen to be thick from its side, and frays out instead
where the water is thin (`fray`). Water driven out of a hole (`Fall::driven`)
is a jet: its body starts back inside the hole, it is white from the lip
(`air`), and the cell it bursts from draws no surface. A wall in an arc's way is
left to hide the rest of it.

A jet fills the hole it bursts out of, however thin it flies (`Fall::opening`):
its body is drawn from the hole's floor to its roof behind the mouth and
draws in to its own thickness over the first metre of its flight
(`Tongue::plug`), or the far end of the hole showed over its top. One drowned
by the water outside (`Fall::drowned`) is drawn the same for a short way on
into that water, so the hole's mouth is closed over the pool for as long as
its top stands clear; before, the far side showed through a hole half under
water.

A fall whose lip lies well under its cell's surface (`SUNK_LIP`) leaves by an
opening in the water's side: a slot at the foot of a lake. Its curtain hangs
from its own arc, as a jet's out of a hole does, and the surface over it is
laid as if nothing went over that edge. Hung from the surface it was a sheet
from the top of the lake down to the slot.

A fall has a life (`Fall::age`, `Fall::spent`): new, its water has fallen
only as far as its age lets it; once it stops pouring, what is in the air
goes on down. Its vertices carry when it began and when it stopped, on the
water's clock (`life`), and the draw shows only the stretch between its first
water and its last, torn at both ends. A spent fall's curtain hangs from its
own arc, since the surface it left is no longer shaped by it, and runs on only
into other spent falls. Nothing is read again as a fall ages: the clock does it.

Seen from below its lip, a thick fall shows its under face near the top and
its top face lower down. The under face is white from the lip and lit
through from above (`SHEET_THROUGH`), and neither face mirrors the sky whole
where it is seen edge on (`SHEET_MAX_MIRROR`), or the line where one hands
over to the other is drawn across the fall as a bright wire.

A curtain's vertices (`FallVertex`) carry `sheet` = (drop below the lip, whole
fall, side, thickness), the `normal` of their face, where their water left its
lip, the way it flies and its fall's `life`. All the water falling from a surface
is laid again whenever the surface is read (`lay_falling`).

A source's jet (`jet.rs`) is a tube of `JET_ROWS` rings of `JET_RING`
vertices round its path (`water::falling::FallPath`, the jet the physics
strikes bodies with) down to the water it lands in, its section carrying
the discharge at the water's speed there, spreading and flattening as it
falls. It is drawn with the chunk it lands in.

## Swell and ripples

The vertex shader adds the body's swell (`swell.glsl`, a sum of five sines
shared with the CPU so buoyancy floats bodies on the drawn surface), faded
out over the last metre of depth using the vertex's floor. A river surface
(`river.vert`) takes the sea's swell by how near sea level its water stands
(`water::waves::swell_share`), so lakes above the sea stay still.

The field's ripple tiles wake on still and running water alike (the current
carries them, `water/surface/ripple_tiles.rs`), and each is drawn on
its chunk's own river surface (`RippleTileView::surface`): `river.vert`
lifts each vertex by the tile's ripples and `water.frag` takes their normal
per pixel, so a rippling chunk is the same surface as its neighbours: along
their border two tiles have the same ripples, and beside a sleeping one a tile's
come to nothing.

The heights are read from a storage buffer (set 1) the CPU fills each frame: per
awake tile, 32 × 32 heights with a two-cell apron (36 × 36). The
apron reaches as far past an edge as the normal's central difference does,
so two awake tiles take the same slope, not just the same height, along
their shared edge; otherwise the crease shows in the sun's glare. The fragment
shader discards the grid outside the body's columns. One buffer and one
descriptor set per frame slot, both allocated once.

## Push constants

| Offset | Size | Stage    | Contents                                  |
|--------|------|----------|-------------------------------------------|
| 0      | 64   | Vertex   | View matrix (mat4)                        |
| 64     | 64   | Vertex   | Projection matrix (mat4)                  |
| 128    | 16   | Vertex   | Body: level, swell amplitude, phase, clock — per draw; a river surface or its falls: ripple layer or −1, the sea's swell amplitude, phase, clock |
| 144    | 16   | Vertex   | A river surface or its falls: sea level, the band about it that swells, tile origin x, z |
| 160    | 16   | Fragment | Camera position (vec3 + padding)          |
| 176    | 16   | Fragment | Sun direction (vec3 + padding)            |
| 192    | 16   | Fragment | Near, far planes, time                    |
| 208    | 16   | Fragment | Screen size, hue preservation, exposure   |

The near and far planes are extracted from the projection matrix at runtime:

```
near = proj[3][2] / proj[2][2]
far  = proj[3][2] / (proj[2][2] + 1)
```

These are needed by the fragment shader to linearize depth buffer values.

---

## Fragment shader effects

### 1. Volumetric depth (depth buffer sampling)

The key visual effect: water colour and opacity depend on the optical path
length through the water volume, not just the vertical water column height.

The fragment shader reads the depth behind it from the refraction target:

```glsl
float terrainDepthRaw = texture(depthSampler, screenUV).r;
float waterDepthRaw   = gl_FragCoord.z;
```

Both are non-linear depth buffer values in [0, 1]. To compute the actual
distance through water, they must be linearized to view-space distances.

#### Depth linearization

A Vulkan perspective projection maps view-space depth `z_view` to clip depth:

```
z_clip = (far * z_view + near * far) / (z_view * (near - far))
z_ndc  = z_clip  (Vulkan depth range is [0, 1])
```

Inverting this:

```
z_view = near * far / (far - z_ndc * (far - near))
```

The optical path length is then:

```
optical_depth = z_view(terrain) - z_view(water_surface)
```

This is the distance light travels through the water column along the view ray.
At glancing angles the path is much longer than the vertical depth, making
shallow water at the far side of a pond appear darker and more opaque than the
same depth viewed from directly above.

#### Exponential absorption

Real water absorbs light exponentially with distance (Beer-Lambert law):

```
transmittance = e^(-absorption * distance)
```

The shader uses `depth_factor = 1 - e^(-optical_depth * 0.5)` as a [0, 1]
absorption factor that drives both colour and opacity. The coefficient 0.5
gives visible colour at ~1m depth and near-full absorption at ~5m.

### 2. Fresnel reflectance

Water surfaces reflect more light at glancing angles and transmit more when
viewed straight on. This is the Fresnel effect, approximated with the Schlick
formula:

```
F = F0 + (1 - F0) * (1 - cos(theta))^5
```

where:
- `F0` is the reflectance at normal incidence (0.02 for water, derived from
  IOR 1.33 via `F0 = ((n-1)/(n+1))^2`)
- `theta` is the angle between the surface normal and the view direction
- `cos(theta) = dot(N, V)`

At normal incidence (looking straight down), F = 0.02 = 2% reflection. At
grazing angles, F approaches 1.0 = 100% reflection.

The reflected colour is approximated from the reflected view direction:

```
R = reflect(-V, N)
colour = mix(horizon_colour, zenith_colour, max(R.y, 0))
```

This gives bright horizon reflections at shallow angles and blue sky reflections
when looking down at rippled surfaces.

The final colour blends the water body colour with the reflection:

```
colour = mix(water_colour, reflection_colour, F)
```

### 3. Specular highlights

Sun specular is computed with the Blinn-Phong model:

```
H = normalize(L + V)           // half-vector
spec = max(dot(N, H), 0)^256   // sharp highlight
```

The high exponent (256) produces tight, bright glints on wave crests. The
specular term is additive (not multiplied by the base colour) so highlights
remain white regardless of the water tint.

The half-vector `H` is the direction exactly between the light and view
directions. When the surface normal aligns with `H`, the viewer sees a direct
specular reflection of the sun. Ripples from the wave simulation cause the
normal to vary across the surface, breaking the specular into many small
glints rather than a single blob.

### 4. Diffuse lighting

Basic Lambertian diffuse modulates the overall brightness:

```
NdotL = max(dot(N, L), 0)
colour *= 0.5 + 0.5 * NdotL
```

The 0.5 ambient floor prevents water from going fully black on surfaces facing
away from the sun.

### 5. Soft edges

Shorelines are found per pixel, not meshed. The surface runs on over the dry
columns beside the water (`shores.rs`), its depth running out to nothing on the
way, so a front's thin edge ends there even where the floor ahead is level with
it and no bank rises to meet it. The terrain hides
it wherever the ground stands above the water. `water.frag` reads how
far below the surface the ground behind each pixel lies from the scene's
refraction target's depth (`groundDepth`, which needs the 32-bit depth buffer), and how
steeply it rises (`groundSlope`, from the neighbouring pixels on the side
nearer in depth, so a silhouette in front of the water is not read as a
slope). Where the field has the water shallow (`GROUND_TRUSTED_DEPTH`) it
takes that as the water's depth where it is shallower, so a beach's edge
fades to the pixel. Where the field has it deep it keeps the field's depth:
whatever stands shallow in deep water is a body, which stays under the
water, and a wall cuts the water with only the contact softness below.
Shallow water lies on the ground, so where the ground behind it lies well
below the field's depth (`LIFTED_GAP`) the surface is in the air and is not
drawn: a film on a bank steeper than one quad per column can follow stands
its quad out over the slope below it. Surfaces with no field depth of their
own (sea and ripple tiles) are taken as deep.

None is laid over the void past a floating island's rim, where nothing would
hide it: a lip pouring into the void stood a shelf of flat water out over the
fall.

Wherever a surface thins out it fades into the refraction target rather than being cut:

- past the shore depth, over `SHORE_SOFTNESS` of ground (the depth's
  gradient per pixel turns it into depth), so a shoreline does not follow its
  triangles; films thinner than `SHORE_SOFTNESS_DEPTH` read as wet ground;
- over the first `CONTACT_SOFTNESS` of view ray through the water, where it
  meets a bank, a body or the floor under a thin film.

Both edges wander with noise near an edge (`FOAMY_DEPTH`), so they lap
rather than draw lines. The edge's froth fades out as the ground under it
steepens (`FROTHING_SLOPE`): a beach froths, a wall does not.

### 6. Foam

Foam is froth: patches of noise carrying a lace of drifting cells
(`foamLace`), carried by the flow. Where water runs white the lace is drawn
out along the current (`streakedLace`): in fixed frames an eighth of a turn
apart, the two nearest the flow faded into each other, because a frame turned
to the flow at each pixel shears the pattern wherever the flow turns. It frills
the edge where water thins over a beach or an advancing front (measured on
the ground, so it never outlines a wall), and covers water running faster
than `WHITE_WATER_SPEED`. It is worked out only where it can show.

The field also keeps foam of its own (`water::field::foam`): made where falls
land, where fast water runs into slower and at a surge's front, carried with
the water and fading over a few seconds. Each corner of the surface carries
its cells', and the shader lays it as billows that close up where it is thick
(`RIDING_FOAM_FULL`) and break into patches as it thins, laced inside, over
water turned pale by the air churned into it (`AERATED_COLOR`), which follows
the billows too, so its edge is not the straight edge of the cells that hold
it. It moves with the current because the billows' noise is carried by the
flow, like the lace.

### 7. Falling water

Falling water (`shadeSheet`) is clear glass as it leaves the lip, as deep
and as opaque as it is thick, turning to white water over `SHEET_GLASS_DROP`
(at once, where it left its lip already white: `air`): two layers of streaks
falling at their own speeds, with air between them, sparser where little
pours. The streaks hang from where the water left its lip and are laid along
whichever of the world's axes the curtain runs along (both, faded into each
other, between them), so they run straight down however the curtain is thrown
and on from each fall to the next round any lip. Their slope tilts the face
they lie on (`embossed`), so the ropes of white water stand out of the
curtain; seen edge on they are left out before they alias. It is lit by its
face's normal, wrapped (`SHEET_WRAP`), breaks up over its foot, frays out at
the frayed ends of a fall and fades where it runs against rock.

Where falling water lands, a patch of foam lies on the water round its foot
(`curtain::Strand::plunge`, `Jet::plunge`): from behind the foot, under the
fall, to out past it. Its vertices' drop is past their fall by 1 and where
across the patch they lie, which is how the shader tells foam (`shadePlunge`)
from the fall itself: solid at the foot, in billows further out, gone before
its edge. Spray and mist are particles, thrown where the falls land
(`systems/fall_spray.rs`), on a fixed budget shared by every fall.

---

## Colour palette

| Role            | RGB                | Notes                              |
|-----------------|--------------------|------------------------------------|
| Shallow water   | (0.20, 0.55, 0.50) | Light turquoise                   |
| Deep water      | (0.02, 0.12, 0.22) | Dark navy                         |
| Horizon reflect | (0.60, 0.70, 0.80) | Bright grey-blue                  |
| Zenith reflect  | (0.25, 0.40, 0.70) | Mid blue                          |
| Sun specular    | (1.00, 0.95, 0.80) | Warm white                        |

Opacity ranges from 0.15 (shallow, transparent edge) to 0.9 (deep, nearly
opaque).

---

## Module structure

```
src/rendering/water/
    mod.rs          -- re-exports
    scene.rs        -- the WaterScene trait and still-surface meshes
    river_mesh.rs   -- a surface's mesh, and that of the water falling from it
    field_mesher.rs -- the field's surface, per chunk: lays out what the next five say
    hood.rs         -- the columns in and round a chunk, and what is drawn in each
    corners.rs      -- which waters meet at each corner of the lattice
    lips.rs         -- a column's square, and the lips its water goes over
    shores.rs       -- the water carried out over the dry columns beside it
    sources.rs      -- where each vertex reads its water, to read it again in place
    river_parts.rs  -- every chunk's surface kept up to date, on threads, and joined
    audit/          -- a drawn mesh checked against its water: nothing drawn where
                       none is (`strays.rs`), and no holes in it (`gaps.rs`)
    ocean_ring.rs   -- the sea past the map's open edges
    curtain.rs      -- a fall's curtain: strands, top and under faces, caps, foam
    jet.rs          -- a source's jet, drawn as a tube of falling water
    divide.rs       -- which side of the water a blended surface lies on
    falls_in_view.rs -- what is seen through falling water
    pipeline.rs     -- Vulkan pipelines, descriptor set for the refraction target
    renderer.rs     -- mesh sync, frame plan, draw recording
    vertex.rs       -- vertex layouts
```

Shaders:
```
shader/water.vert, river.vert -- surfaces
shader/fall.vert   -- falling water
shader/river_lift.glsl -- how far ripples and swell lift the field's surface, and the
                      tops of its falls with it
shader/water.frag  -- a surface: Fresnel, specular, volumetric depth, refraction
shader/fall.frag   -- falling water, and the foam where it lands
shader/water_scene.glsl -- what both read: the scene beyond the water, and noise
```
