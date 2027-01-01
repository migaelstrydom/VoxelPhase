# Spawnables

Spawnables are prefab objects that can be placed in level files (`.level.ron`).
Each spawnable owns its geometry, materials, and physics setup.

## Adding a new spawnable

### 1. Create the definition struct

Create `src/app/spawnables/my_thing.rs` with a `Deserialize` struct and a
`Spawnable` impl. The struct fields become the parameters available in level
files. Use `#[serde(default = "...")]` for optional parameters.

```rust
#[derive(Deserialize)]
pub struct MyThingDef {
    pub pos: (f32, f32, f32),
    #[serde(default = "MyThingDef::default_size")]
    pub size: f32,
}
```

The `Spawnable` trait (in `spawnable.rs`) has three methods:

- `material_count()` — how many materials this spawnable needs (called during
  pre-allocation).
- `create_materials(ctx)` — generate procedural textures and register materials
  via `ctx.textures` and `ctx.materials`. Must return exactly `material_count()`
  entries.
- `spawn(world, materials)` — create ECS entities and physics bodies. The
  `materials` slice contains the IDs returned by `create_materials`.

### 2. Register in `mod.rs`

Add `mod my_thing;` and `pub use my_thing::MyThingDef;` to
`src/app/spawnables/mod.rs`.

### 3. Add the level-file variant

In `src/level/data.rs`:

1. Add `MyThingDef` to the `use crate::app::spawnables::{...}` import.
2. Add a variant to the `LevelObject` enum with `#[serde(default)]` attributes
   matching your struct's defaults.
3. Add a conversion arm in `LevelObject::to_spawnable()` that constructs your
   `MyThingDef`.

### 4. Place it in a level

```ron
MyThing(
    pos: (5.0, 0.0, 3.0),
    size: 2.0,
),
```

## Required imports

Every spawnable needs a subset of these (copy what you need):

```rust
use std::f32::consts::TAU;
use std::sync::{Arc, OnceLock};

use nalgebra::{Point3, UnitQuaternion, UnitVector3, Vector2, Vector3, Vector4};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::shared::models::{build_convex_hull, SolidFace};
use super::shared::textures::Rgb;
use super::{MaterialCtx, Spawnable};
use crate::components::{
    Flammable, ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::footing::TerrainAnchored;
use crate::model::Model;
use crate::physics::{ColliderDesc, ConstraintKind, RigidBodyDesc};
use crate::rendering::colour::Colour;
use crate::rendering::material::{Material, MaterialId};
use crate::sculpture::{Part, SculptCache, Sculpted, Sculpture, Slot, Spot, Tint};
use crate::shape::{BevelledBox, Block, Cylinder, Faceted, Lathe, Ovoid, Sweep};
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::utils::noise::fbm_2d_periodic;
```

## Geometry and models

Every look is a **sculpture**: shapes (`crate::shape`) placed in parts,
each shape in a material slot, tinted (`crate::sculpture`). A sculpture is
a recipe: `sculpt()` makes it at its finest and simplifies that into every
coarser level (`crates/mesh_simplify`), measuring how far each strays, so a
spawnable is drawn coarser far away without writing anything for it. The design is in
`docs/MODELLING_DESIGN.md`; the brazier (`brazier.rs`) is the worked
example.

### The one way

1. **Describe the look** in the file's own `fn sculpture(..) -> Sculpture`,
   from the shapes below, in slots `Slot(0)`, `Slot(1)`, ... (one per
   material the spawnable's `materials()` lists, in that order):

   ```rust
   const STONE: Slot = Slot(0);
   const BRONZE: Slot = Slot(1);

   fn sculpture(def: &PlinthDef) -> Sculpture {
       Sculpture::new().part(
           Part::new()
               .shape(BevelledBox::new(def.half, 0.02), STONE)
               .shape_at(Cylinder::new(a, b, 0.03, 16).capped(), ring, BRONZE)
               .tint(STONE, Mottle { .. })
               .tint(BRONZE, Tarnish),
       )
   }
   ```

2. **List every look the file makes** in its `sculptures()` (already
   there, empty): one `(name, sculpture)` per kind or variant it can be
   built as, the name the file's own name or `file_variant`. That is all
   it takes for the catalogue's tests and bench sheet to cover it. Never
   edit `catalogue.rs`.

3. **Sculpt it once**: a look that does not depend on the level file in a
   `static OnceLock<Sculpted>`; one that does (sizes, kinds) in a
   `static SculptCache<Key>`, keyed by what changes it (lengths as
   `sculpture::millimetres(..)`). Reach it through one getter, which both
   `spawn` and `Spawnable::sculpt_looks` call: a level's looks are sculpted
   ahead, all at once across threads, and `level_check` reports a look
   that spawning had to sculpt itself.

4. **Take what the spawnable draws from the `Sculpted`**:
   - one body: `sculpted.model(&ids, origin)`, `origin` the body's centre
     of mass in the sculpture's frame (the model is drawn about it);
   - a compound (a part per collider, `PartLooks`): `sculpted.looks(&ids)`,
     a look per part in its own frame;
   - a mesh something reshapes as it runs (a bed, a drape, a jaw):
     `sculpted.rest_mesh(part, slot)`, and reshape that.

   Never edit a model's vertices afterwards: move it with `origin`,
   recolour it with a tint, change a material with `ids`.

5. **Check it**:
   ```bash
   cargo test --profile quick --lib --features sculpture_scenarios app::sculptures
   cargo test --profile quick --lib app::sculptures   # the door: no hand-built mesh
   cargo run --profile quick --bin visual_bench -- sculptures   # its levels side by side
   ```
   and the file's own scenes (`visual_bench`, `level_viewer`) to see its
   finest level looks as it did.

6. **Bake it**, once it is as you want it:
   ```bash
   cargo run --release --bin bake -- levels/<level>.level.ron   # every level it is in; all of them if none is named
   ```
   This keeps the slow steps of making it on disk, so that the game starts
   faster (`docs/BAKED_ART.md`). Any change to a look needs it again.
   Forgetting costs a slow launch and never draws old art. **But** if you
   changed the code that works on what is carved, which `baked::VERSION`
   lists, raise that first, or the old code's results stay in use.

### The shapes

| Shape | For |
|---|---|
| `Block`, `BevelledBox` | boxes, sharp or with rounded edges |
| `Faceted` | any flat-faced convex solid: corners and faces |
| `HullSolid` | a physics `ConvexHull` drawn as it is (pieces of something broken) |
| `Cylinder` (`.capped()`), `Capsule`, `Dome` | rods, posts, pills, caps |
| `Disc` | a flat round face with its texture laid across it (a barrel's head, a wheel's face) |
| `Lathe` | anything turned: a profile of (radius, height) about +Y; a point given twice is a crease |
| `FlutedDrum`, `FlutedShaft` | a drum of a fluted column, and a whole shaft that tapers and swells |
| `Sweep` (`Sweep::closed` for a ring) | tubes along a path, of changing thickness: handles, horns, rope, rims |
| `Ovoid` | balls and eggs (`Ellipsoid`), optionally `warped` |
| `Clay` (`.grain(..)`) | sculpted organic forms: lumps smoothly blended, cut, carved, with relief |
| `Sheet` | a surface over the unit square: paper, cloth, leaves, sails |
| `ByDetail` | the override: a shape that makes its own mesh at each detail (its `own_levels`), drawn as it makes it instead of simplified |

Each is white unless given `.colour(..)`; its material is its slot's. A
shape is placed in its part by `shape_at(shape, isometry, slot)`.

Colour that is not a material's (wear, blotches, soot, ash, moss) is a
**tint** on a slot: `Mottle`, `Spots`, `Veins`, `Blush`, `Grime`, or the
file's own `impl Tint`, which reads a `Spot` (position, normal, how open
it is to the light) and gives either a colour the paint is multiplied by
and how much of it covers there (`mark`), or, for a colour of its own
whatever was under it (rust, nacre, dried ends), the paint after it
(`over`).
Shade where shapes meet is `Sculpture::contact_shade`. Part of a slot that
must be drawn in another material (embers in the coals) is
`Part::split(from, take, into)`.

### What a sculpture must not do

- **Build a mesh by hand.** No `Vertex { .. }`, `Mesh::new`,
  `MeshPrimitive` or `Model::single_level`, no `geometry::generate_*`,
  no `.skin(..)` of clay. A test (`app/sculptures.rs`) refuses any of
  them in a file under `src/app/` or `src/creature/`, but for the few
  that only cut what was sculpted into pieces (`CUTTERS`, each with its
  reason). To check a file before running it:

  ```bash
  grep -nE '(^|[^A-Za-z0-9_])(single_level\(|Mesh::new\(|Mesh \{|MeshPrimitive(::new\(| \{)|Vertex \{|hull_mesh\(|append_tube\(|generate_(sphere|cube|capsule|cylinder|dome|tube|heart|icosphere|geodesic|ellipsoid_rings|fissured_shell))|\.skin\(' <file>
  ```

- **Write a shape into a maker file.** If none of the shapes above makes
  what you need, the shape is missing: add it to `src/shape/` as its own
  file (an `impl Shape`: its finest mesh, with a test of that mesh), or
  ask for it. Never work round it with a mesh.

- **Lay two faces in one plane.** If they differ in colour or material they
  flicker, since nothing says which is in front. This is easiest to do
  where two solids end flush: let one stand a few millimetres out, or stop
  short. A face another part hides counts too, for that part may be knocked
  away. A test (`no_two_faces_of_a_look_fight_over_a_plane`) finds them.

- **Make levels by hand where the simplifier does well.** Levels come from
  the simplifier. Reach for `ByDetail` (a shape's `own_levels`) only
  where its levels are measurably worse for the look, as
  `visual_bench sculptures` and the catalogue's numbers show, and say why
  beside it.

### Creatures

A creature is sculpted the same way; `app/creatures/look.rs` says how,
and `roller.rs` and `mussel.rs` are the examples.

- **Its look.** One `sculpture()` with a slot per thing it is made of,
  and a `PAINTS` row naming the bestiary paint each slot is drawn in. A
  `static LOOK: Likeness` sculpts it once and gives the model at every
  level: `LOOK.model(materials)` in game, `LOOK.exhibited()` on the
  bench. Nothing recolours a level by hand. A creature drawn at another
  size is `Model::scaled`, because a pose replaces its parts' transforms.
- **Anatomy.** Limbs and feet are added to a `Part` by `anatomy::add_flesh`
  and `add_foot`, which bring their skin tints with them (`InFrame` keeps
  a tint in the limb's own frame). A colour worked out from the old
  colour (wear, wetness) is a `Painted` tint.
- **Deformers.** What bends or squashes reads its rest geometry from
  `LOOK.sculpted().rest_mesh(part, slot)`, so a slot must hold exactly
  what the deformer moves.
- **Its shell.** What breaks on a deadly blow is a whole part, named in
  `creature::Shell::parts`. The shell breaks every level of that part
  into shards (or two domes), so the debris has levels too.
- **What is never seen** (a valve's inside under the flesh, a seed sunk
  in its bed) is cut away with `Trimmed`. Give it `without_specks` for
  slivers the cut leaves. Don't cut
  triangles out of a finished mesh.

### When this guide is wrong

This guide is only as current as the last time someone checked it
against the code. If a step doesn't make sense for what you are building,
if following it would make the code worse, if it disagrees with the code,
or if you see a better way: **stop and escalate. Don't follow a step you
think is wrong just because it is written here.** Say what you were
building, which step doesn't fit and why, and what you would do instead.
As a subagent, put it at the top of your report; working with the user
directly, ask them. When the better way is agreed, change this guide in
the same change as the code, so the next reader doesn't hit the same
problem.

A port that works round the guide in silence (a hand-built mesh, a
loosened test, a file added to `CUTTERS` to get past the door) is the debt this guide exists
to prevent; one raised in your report is how the guide gets better.

### Colliders

What collides is what is drawn, to within 2 cm either way: no further
*proud* (collider outside the look: what rests on it floats) and no
further *sunk* (look outside the collider: what rests on it sinks in).
A held rock, which collides as triangles, is let 3 cm (`Tolerance::HELD`).
`docs/COLLIDER_FIT.md` has the reasons. You do not arrange this by eye:

- **A ball, a box or a capsule that is its own look** takes
  `ColliderDesc::sphere`, `box_shape` or `capsule`, one of them. A box is
  the cheapest thing to collide.
- **Anything sculpted** takes its colliders from the fitter, which is
  given the look and nothing else:

  ```rust
  let mut triangles = Vec::new();
  model_triangles(&model, &mut triangles);          // or look_triangles
  let fitted = HullFitter::default().fit(&Drawn::new(triangles), Tolerance::STANDING);
  for collider in fitted.colliders() {
      physics.world.attach_collider(body, collider.density(density));
  }
  ```

  It cuts a look apart where one hull would bridge a hollow, joins what
  fits as one, and keeps within `HullLimits` (16 hulls of 24 corners for
  something that moves; say your own, with the reason, where they do not
  suit). `fitted.fit` is how well it came out, measured. `menhir.rs` is
  the example: its look is worn from an egg, and its collider is fitted
  to the worn look, not to the egg.

  What to know before you rely on it:
  - A part of the look too thin to be a hull (a card, a blade) gets none,
    and `fitted.hulls` can be empty. `fitted.fit.sunk` then says so: it
    is that part's whole thickness. Give such a look some body, or the
    catalogue gauge will find the kind with nothing to stand on.
  - It follows deep hollows, not thin shells or shallow dishes. A shell
    must be cut into pieces small enough for one hull each before it is
    fitted (an outcrop's tiles are; `oyster/tiles.rs` cuts a dish), and a
    piece already that small takes
    `HullFitter::wrap`: one hull, nothing gauged, in milliseconds.
  - `fit` gauges as it goes and takes from a tenth of a second to
    seconds. Fit once for a kind and keep the result; fit at spawn only
    what differs with every spawn, and say what it costs.
  - A round thing needs corners: at 24 a ball is sunk about a tenth of
    its radius. A lone ball or capsule is a primitive, not a fit.
- **A sculpted solid that is laid in tiles and stands welded to the
  ground** collides as its skin while it stands (`src/held/`;
  `outcrop/laid.rs` is the example). To take it up:
  1. In `sculpt_looks`, reduce the look (`Sculpted::collision_surface` with
     `Tolerance::HELD`), make a `fit::Division` of it and cut that by the
     very cuts the look is cut by, in their order: say them once, as a
     `tiling::CutPlan`, and deal both by it (`src/tiling/`, whose
     `TileBuilder` also wraps the hulls step 2 asks for). Keep the result;
     spawning must not do it again.
  2. Spawn a `static_body` with `ignores_static(true)` (a piece that stays
     held stands in the ground too) and give it each tile's `held::Skin` as
     a collider, round the hull the tile collides as once loose. Stand that
     hull in from its cuts by more than `fit::ON_CUT`.
  3. Weld each tile that stands in the ground there, as a footing tied to
     its part ("TerrainAnchored component", below): a body with no tie is
     let go of at the first break.
  4. Put `held::HeldTiles` on the entity beside its `CompoundFracture` and
     `TerrainAnchored`. The rest follows: pieces let go are dynamic and
     hulls, and the tiles beside them gain their walls.
  5. A surface that cannot be divided gives `None`: keep the hulls, say so
     in the log, and hold with a test that your kinds do not come to it.
- **Do not build a hull collider or lay out several colliders by hand.**
  A test refuses a file that does (`app::colliders`): any route to a
  hull, more than one ball, box or capsule, or one made in a loop. If the
  fitter's answer is wrong for your object, say why in `BY_HAND` there;
  if you find yourself computing a collider from the same numbers as the
  look, stop: that is the mistake this replaces, and the two drift apart.
  The test reads your source and can be got round without meaning to;
  the catalogue gauge below cannot, so do not skip it.
- **Place one of your kind in `levels/every_kind.catalogue.ron`.** A test
  refuses a kind that is not there. The catalogue gauge then measures it:

  ```bash
  cargo run --profile quick --bin fit_probe -- levels/every_kind.catalogue.ron --only YourKind
  cargo test --profile quick --lib --features fit_scenarios fit_probe
  ```

  Past the tolerance, fix the look or the limits. Only when the misfit is
  meant, or cannot be helped, add a line to `EXEMPTIONS` in
  `app::colliders` with the reason and the measured ceilings (as it
  stands, and part by part); that list is counted, and a new object
  should not lengthen it. The gauge judges the one you placed, where it
  stands: a kind that differs with its seed or its ground (a menhir, an
  outcrop) needs a sweep of its own, as `menhir.rs` has.

If a step here does not fit your object, or you see a better way, say so
in your report instead of working round it.

## Procedural textures

### Shared helpers (`shared/textures.rs`)

- `Rgb` — colour struct with `scale(f32)`, `lerp(other, t)`, `rgba()` (a texel for `paint`).
- `TextureRng::new(seed)` — a texture's own source of variation. `range(lo, hi)`,
  `unit()`, `u32()`, `pick(n)`, `flip()`. Never draw from the global `rand`: a
  texture that does is a function of how many textures were baked before it, so
  adding an object to a level silently repaints everything after it.
- `seed_from_position(pos, index)` / `seed_from_ground(pos, index)` — the stable
  identity to seed with. `index` separates several textures baked for one
  object, such as the blocks of a stack.
- `hue_to_rgb(h, s, v)` — HSV to RGB. `h` is in 0..6 (not 0..360).
- `edge_vignette(u, v)` — subtle darkening at texture edges.
- `border_band(u, v, width)` — darkening band at a given inset distance.
- `crack_pattern(u, v, seed)` — crack-like noise.
- `rivet_pattern(u, v, size)` — rivet dots.
- `plank_border(u, v, width)` — plank divider.
- `hash_pair(a, b)` — deterministic integer hash for per-element variation
  (e.g. per-brick colour shifts).
- `fbm_2d_periodic(u, v, octaves, persistence, lacunarity, seed, period)` —
  tileable fractal Brownian motion noise (from `crate::utils::noise`). The
  `period` parameter (`Option<u32>`) controls tiling; use `Some(N)` where N
  matches the frequency multiplier for seamless tiling.

### Material consistency

Create one material per visual type and share it across all pieces of that type.
For example, the house uses 3 materials (stone, brick, slate) shared across 18
physics bodies. Don't create a separate material per body — it wastes texture
memory and produces inconsistent visuals.

### See-through materials

A material that lets light through is declared once, on its substance:

```rust
pub const ICE: Substance = Substance {
    // ...
    transparency: Transparency::ICE,   // opacity 0.62, refractive index 1.31
};
```

Nothing else has to change. The material's transparency is what routes its
draws into the sorted blended pass (`src/rendering/transparency/`), so a
spawnable built the ordinary way — `ctx.patterned(&substance, ...)`, or
`substance.material(texture)` — comes out transparent wherever it is drawn, and
no call site can forget. `ice/` is the worked example: one block type,
and a wall and an igloo built out of it.

Three things behave differently for a blended object, all of them deliberate:

- **It casts no shadow.** A shadow map stores one depth per texel, so a
  transmissive caster could only throw a solid shadow — a hard black bite out
  of whatever stands behind something you can see straight through.
- **It writes depth**, unlike most blended geometry. It can, because the
  draws are sorted before they are recorded, and it must, because water, fire
  and particles are drawn after the scene resolves and test against that depth
  — without it the water surface paints straight over an ice cube standing in
  a pond. The cost is the other direction: those effects cannot be seen
  *through* the glass, so water behind an ice cube shows as the riverbed
  behind it rather than as water.
- **Both of its sides are drawn**, so its mesh must be closed and every
  triangle wound outwards. On an opaque object a single inside-out triangle is
  invisible (it is culled); here it is not. Worth a test when you build the
  mesh by hand — see `ice/block.rs`.

What tells two transmissive materials apart is mostly *not* the index — ice
and glass differ by 0.2 there and by a factor of five in opacity. Past that,
it is the pattern: a clear material shows you whatever structure is inside it,
so ice carries directional fracture planes (`Layer::Streak`) and white frost,
and without them a block of ice at any opacity is a block of glass.

Sorting is per draw, by distance to the mesh's centre, plus a back-faces-then-
front-faces split within each mesh. That is exact for a convex shape. Two
blended objects that interpenetrate, or a concave blended mesh, will still
composite wrong where they cross — and now that blended geometry writes depth,
wrong there means hard occlusion rather than a soft blending error.

`visual_bench -- ice` is where all of this is checked: `three_deep` and
`overlap` for the sort, `in_water` for the agreement with the passes drawn
after the scene resolves.

### Texture creation pattern

```rust
fn create_my_material(
    textures: &TextureManager,
    materials: &mut MaterialManagerBuilder,
) -> EngineResult<MaterialId> {
    let pixels = generate_my_texture();  // -> Vec<u8> (RGBA)
    let texture = textures.create_from_rgba(TEXTURE_SIZE, TEXTURE_SIZE, &pixels, true)?;
    Ok(materials.register(Material::textured(texture)))
}
```

The last `bool` parameter enables mipmapping.

### Typical texture generation structure

```rust
const TEXTURE_SIZE: u32 = 256;  // or 128 for simpler materials

fn generate_my_texture(seed: u32) -> Vec<u8> {
    let size = TEXTURE_SIZE;
    let base_colour = Rgb::new(0.5, 0.4, 0.3);

    paint(size, size, |x, y| {
        let u = x as f32 / size as f32;
        let v = y as f32 / size as f32;

        // Use fbm_2d_periodic for natural variation.
        let noise = fbm_2d_periodic(
            u * 6.0, v * 6.0,  // frequency
            3,                  // octaves
            0.5,                // persistence (amplitude falloff)
            2.0,                // lacunarity (frequency multiplier)
            seed,               // PRNG seed
            Some(6),            // period (match frequency for tiling)
        );

        base_colour.scale(0.85 + noise * 0.15).rgba()
    })
}
```

`paint` (`rendering/painting.rs`) paints the rows on every core, so a texel may
depend only on its own place: draw what varies from the seed before it.

Use `seed.wrapping_add(N)` for multiple independent noise layers from the same
base seed.

## Physics

### Body and collider setup

```rust
let mut physics = world.write_resource::<PhysicsResource>();
let body = physics.world.create_body(
    RigidBodyDesc::dynamic()
        .position(pos)              // Point3
        .rotation(orientation)      // UnitQuaternion (optional)
        .linear_damping(0.01)
        .angular_damping(0.005),
);
physics.world.attach_collider(
    body,
    ColliderDesc::box_shape(half_extents)   // sculpted looks: see "Colliders"
        .density(800.0)
        .restitution(0.1)
        .friction(0.7),
);
```

### Collider types

- `ColliderDesc::box_shape(half_extents)` — OBB, cheapest.
  `half_extents: Vector3<f32>`.
- `ColliderDesc::sphere(radius)` — sphere. `radius: f32`.
- `ColliderDesc::capsule(half_height, radius)` — capsule. Both `f32`.
- `ColliderDesc::convex_hull(arc_hull)` — arbitrary convex shape.
  `arc_hull: Arc<ConvexHull>`. Not made by hand in a spawnable: the
  fitter makes them ("Colliders").

All collider types support these builder methods:
- `.density(f32)` — mass = density x volume.
- `.restitution(f32)` — bounciness (0 = no bounce, 1 = perfectly elastic).
- `.friction(f32)` — surface friction (see below).
- `.offset_translation(Vector3<f32>)` — offset the collider relative to the
  body origin. Used for anchored objects where only the exposed portion should
  collide.

### Friction

Friction values are not clamped — any positive `f32` works. The combined
friction between two surfaces is `sqrt(a * b)` (geometric mean). Real-world
static friction coefficients regularly exceed 1.0 (e.g. rubber on concrete is
~1.7). Use higher values for surfaces that need to grip, like roof panels on
sloped entablature.

### Rotated bodies

If a body has an initial rotation (e.g. sloped roof panels), set it on both
the physics body and the ECS component:

```rust
let rotation = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), angle);
// ...
RigidBodyDesc::dynamic().rotation(rotation)
// ...
.with(Orientation(rotation))
```

The `Orientation` component is synced from physics each frame, but the initial
value must match or you get a one-frame visual pop.

### Compound bodies vs separate entities

- **Separate entities** (house, temple): each piece is an independent rigid body.
  Any piece can be knocked loose. Simpler to set up.
- **Compound bodies** (table, plank bridge, igloo): one physics body with
  multiple colliders at offsets. Give the entity a `CompoundFracture` over a
  `PartGraph` if you want pieces to break apart under force: a part per set
  of colliders that never comes apart (`graph.add_part([handle])`), and a
  `Bond` between parts that touch, with where they meet (`anchor`, in the
  body's frame), how far a contact spike there still counts (`reach`), the
  blast loading that breaks it (`threshold`) and the contact spike that
  breaks it (`toughness`, or `None` for the compound's default). Parts name colliders by the
  `ColliderHandle`s `attach_collider` returned, never by their place in the
  body's collider list. `plank_bridge.rs` and `ice/igloo.rs` show it.
- **Give a compound `PartLooks`, not a model of your own.** A look per drawn
  collider, in the collider's own frame: a part of the sculpture per
  collider, and `sculpted.looks(&ids)` (Geometry and models); build the
  spawn-time `ModelInstance` from them with `PartLooks::drawn`. A piece that
  breaks off takes its looks with it, so it looks exactly as it did on the
  object, and `PartDrawSystem` redraws whatever changed.

A compound body is the answer whenever a structure has to stay standing but
must not be part of the world. A static body never falls — blow the terrain out
from under a static shell and it hangs in the air — while a pile of separate
dynamic bodies only stands if friction holds it together, which for ice
(coefficient 0.06) it does not. One dynamic body with bonded parts is rigid
until something breaks it, and falls the moment its ground goes. Something
that must not move at all is a dynamic body welded where it stands, with the
weld recorded as a tie (`graph.tie(constraint, part)`): a held glass sheet is
welded along its long edges, and each piece it breaks into takes the welds
of its own parts.

Things to know when you build one:

- **Put the body origin on the centre of mass.** Colliders are offset from the
  origin, and a body that pivots anywhere but its centre of mass carries the
  inertia of an arm that is not there. `PhysicsWorld::recenter_on_colliders`
  fixes one up after the fact; bond anchors are in the body's frame, so read
  them off the colliders after re-centring.
- **A cuttable object implements `FaceMesher`.** Glass (`GlassCrackSystem`)
  and brittle solids (`SolidCleaveSystem`) replace a part with pieces whose
  shapes nobody authored. The spawnable says how a piece is made — its
  substance, and its look given where it sits in the object's texture frame —
  and hands that to the cutter's component in a `Cuttable`, listing the
  colliders that may be cut and where each sits in that frame. `ice/block.rs`
  (`IceFaces`: chamfered wedges at the block's texture density),
  `stone/block.rs` (`StoneFaces`: weathered old faces, raw breaks) and
  `glass_sheet.rs` (`GlassFaces`) show it. A new look for broken stuff lives
  in the spawnable's file, not in `shared/models.rs`: a one-part sculpture
  of the piece's `HullSolid`, tinted as the object was, sculpted when the
  piece is cut, and its look taken with `looks(&ids)`.
- **Anything with a mesh of its own cracks through `fracture::CarvedPieces`.**
  It is a ready-made `FaceMesher`: give it each breakable block as a
  `CarvedBlock` (the convex hull it is cut as, its frame, and the `Look` it
  wears whole) and a `BreakFace` (the material and colour of the inside).
  A piece is then drawn as its share of the block's own mesh, sliced where
  the hull was cut (`model::slice`) and closed with the break face, so it
  keeps its carving, paint, ornaments and texture coordinates. The mesh may
  stand proud of the hull and may be several closed surfaces; it should be
  closed and wound outward. `fountain/tower.rs` (sculpted blocks of a
  compound) and `temple.rs` (`MarblePiece`: textured columns, beams and
  gables, each a body of its own) show it. A concave thing is several convex
  blocks, bonded.
- **Use per-metre UVs if the texture is the substance and not a decoration.**
  A fragment inherits its parent's material, and a mapping fitted to each face
  changes the pattern's size at the moment the object breaks, by a different
  amount on every face. `SurfaceUvs::PerMetre(coords_per_metre)` fixes the
  density instead, and the faces the fragment kept go on wearing the markings
  they had. `ice/block.rs` derives the number once, in `ice_uvs`, from the
  same spread its texture was baked at.
- **`shedding_debris` is for objects that break into *many* pieces.** The
  debris budget takes the small ones away with a glitter burst once the break
  has been seen, which is right for a pane of glass and wrong for ice: ice
  cleaves into two or three wedges the size of the block, and a piece that
  large glittering out of existence in front of the player reads as a bug.

A bond is judged by **what it would tear off**: the side not held by the
world through a tie, else the lighter (two tied parts are joined through
the world, so a part bonded to both tears nothing off). `Bond::threshold` is measured against the **blast loading
at that side's centre of mass** (at the anchor for a bond in a cycle, which
tears nothing off on its own), in N·s/m², not against contact forces: a
grenade's loading falls off linearly from its centre to nothing at its blast
radius. So a low threshold means "a grenade within a few metres frees this
piece", and nothing a body merely leans on will ever break a bond. Contact
is judged separately, as the largest spike on the torn-off side (either part
for a bond in a cycle) felt at the anchor in N·s, against `Bond::toughness`,
or for a bond that states none against the compound's
`breaking_on_impact_at`; a bond with neither never breaks on contact. The two
numbers are never compared. Groups
still bonded come off as one body, and the group that stays is the tied one,
else the heaviest.

### Realistic densities (kg/m^3)

| Material  | Density |
|-----------|---------|
| Wood      | 500-700 |
| Brick     | 1800    |
| Concrete  | 2400    |
| Granite   | 2700    |
| Marble    | 2700    |
| Steel     | 7800    |

## Terrain-anchored objects

For objects that take their height from the terrain (fence posts, menhirs, rocks, play wheels,
plants, creatures), use a `GroundSpot` for the position. A level writes one as `(x, z)`, the
highest ground there, or as `(x, y, z)`, the ground nearest `y`: a cave's floor.
`shared::ground::named_ground` gives its height. Never look the height up from its `x` and `z`
alone, which finds the hill over a cave:

```rust
pub pos: GroundSpot,

// In spawn():
let Some(surface_y) = named_ground(world, self.pos) else {
    return Vec::new();
};
```

For the ground round it (under a rock's edge, a tree's roots) ask
`TerrainWorld::mesh_surface_height_near` with the height found. A system that asks after
spawning, about a body that has since moved, asks `mesh_surface_height_under`.

### Constraint setup

Use `world_fixed` to pin a body at a fixed world position and orientation
(all 6 DOF locked):

```rust
let fixed_handle = physics.world.create_constraint(
    ConstraintKind::world_fixed(
        body_handle,
        Point3::new(x, buried_y, z),       // world anchor position
        Vector3::new(0.0, -half_height, 0.0), // body-local anchor
        &UnitQuaternion::identity(),        // orientation held (the body's own)
        0.0,                                // compliance (rigid)
        f32::MAX,                           // max impulse (unbreakable)
    )
);
```

### Welded into the ground

A body welded with part of it in the ground (a post's foot, a stone's base)
must pass through the ground while the weld holds it, or the ground pushes it
out and the weld pulls it back, forever. Give it its full collider and
`ignores_static(true)`; release clears the flag:

```rust
let body_handle = physics.world.create_body(
    RigidBodyDesc::dynamic()
        .position(initial_pos)
        .ignores_static(true),   // the weld stands in for the ground
);
physics.world.attach_collider(body_handle, full_collider);
```

Only for a body welded to the world. A body that moves on its joint (a
seesaw's beam, a pendulum's bob, a play wheel) still meets the ground.

### TerrainAnchored component

Attach the `TerrainAnchored` component so the terrain system can release the
constraints when the terrain beneath is destroyed:

```rust
.with(TerrainAnchored::at(
    vec![fixed_handle],       // every constraint holding it down
    vec![Point3::new(         // checked after the terrain changes near
        x,                    // them; released when any one is exposed
        surface_y - 0.1,      // slightly below surface
        z,
    )],
)) // .released_as(model) swaps the visual on release
```

That is one footing: the whole thing is let go of as soon as its ground goes.

**A compound tied into the ground at several parts: tie everything that
stands in the ground.** Every part that reaches more than about 10 cm
(`footing::BEDDED`) into the real terrain at spawn gets a footing of its
own, a weld tied to that part. One that stands in the ground with no footing
comes loose the moment its bonds break, though its ground still holds it. A
part without one must be clear of the ground.

```rust
let bed = Bed::of_collider(&physics.world, body, collider, ground, BEDDED); // None: not in the ground
let footing = Footing::weld(&mut physics.world, body, bed?);
graph.tie(footing.constraints[0], part);
// ... for each such part, then
.with(TerrainAnchored::on(footings))
```

The rest follows (`src/footing/`): a footing goes with the ground under it
and takes nothing else with it; when too few are left to carry what stands
on them (`ToppleRule`) it creaks for a second, if it is heavy, and falls; a
part that is cleaved passes its footing on to each piece still in the
ground. `outcrop/def.rs` is the example. Hold with a test that your kind
stands on its footings as built, with room to spare.

## ECS entity setup

Every spawned entity needs at minimum:

```rust
world.create_entity()
    .with(Position(Vector3::new(pos.x, pos.y, pos.z)))
    .with(Velocity(Vector3::zeros()))
    .with(Orientation::default())       // or Orientation(rotation)
    .with(RigidBodyComponent(body_handle))
    .with(ModelInstance::new(model))
    .with(Renderable)
    .build()
```

Optional components:
- `Flammable` — makes the entity catch fire from a blast or from what burns
  beside it, and burn until nothing is left. Materials made `as_foliage` burn as
  leaves, the rest as wood (`fire::Tinder`). A compound comes apart where its
  bonds burn through. A wooden thing of one piece is spawned as
  `shared::firewood::Firewood`, which also cracks it as it burns; a compound
  names the blocks that crack with `BurnsApart` (`plank_bridge.rs`).
- `TerrainAnchored::at(...)` — terrain-pinned with release on destruction.

## Reference implementations

| Pattern | Example file | Key feature |
|---------|-------------|-------------|
| A look as a sculpture | `brazier.rs` | Clay, a bowl by detail, swept rings, tints and a split; `OnceLock<Sculpted>` |
| Simple free body | `tetrahedron.rs` | ConvexHull collider |
| Terrain-anchored | `fence_post.rs` | Fixed + TerrainAnchored |
| Multi-entity | `pyramid.rs` | Grid of independent bodies from one spawnable |
| Compound body | `table.rs` | Multiple colliders on one body + fracture |
| Welded compound with a pump | `fountain/` | Sculpted parts as `PartLooks`, bonds at the necks, a tie into the bed, `pump::Plumbing`, hull blocks that cleave and keep their carving (`BrittleSolid` + `fracture::CarvedPieces`) |
| Box-based | `box_object.rs` | `ColliderDesc::box_shape` |
| Curved body | `banana.rs` | Hulls fitted to its look, body re-centred on their mass |
