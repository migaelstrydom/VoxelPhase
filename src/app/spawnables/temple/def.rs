//! Greek temple spawnable — classical Doric peristyle temple with columns,
//! entablature, pediments, and pitched roof. Every piece above the stylobate
//! is an independent rigid body; the stylobate is held by the ground, a
//! paving block at a time (`stylobate.rs`). A column, beam or gable that
//! lands hard cracks in two (`cleave::BrittleSolid`), each half keeping its
//! dressed surface; a roof panel, too thin to be cut as one hull, is a few
//! slabs bonded side by side that part at their joints (`roof.rs`).

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, UnitQuaternion, Vector3};
use serde::Deserialize;
use specs::{Entity, World};

use super::ceiling::{ceiling, lengths};
use super::column::{column, FLUTES};
use super::entablature::beam;
use super::layout::{TempleLayout, PHI};
use super::pediment::{figure_gable, solids_gable};
use super::piece::{sculpture, Kind, MarblePiece, Stone, TEXTURE_SPAN};
use super::roof::panel;
use crate::app::spawnables::shared::gilt::gilt;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::core::error::EngineResult;
use crate::fracture::BreakFace;
use crate::model::Look;
use crate::rendering::colour::Colour;
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::{MaterialId, SurfaceFinish};
use crate::rendering::pattern;
use crate::rendering::substance::palette::Palette;
use crate::rendering::substance::{self, Substance};
use crate::sculpture::{millimetres, Sculpture, Slot};

const TEXTURE_SIZE: u32 = 256;

/// Marble where it has just broken, as a tint on its texture: whiter and
/// colder than its weathered face.
const FRESH_MARBLE: Colour = Colour::new(1.04, 1.1, 1.18, 1.0);

/// Most columns a front may have: a wider roof's slabs would be too thin for
/// their width to be hulls.
const MAX_FRONT_COLUMNS: u32 = 12;

const MAT_STONE: usize = 0;
const MAT_MARBLE: usize = 1;
const MAT_FLUTED: usize = 2;
const MAT_GILT: usize = 3;
const MATERIAL_COUNT: usize = 4;

/// The slots of the temple's sculptures, one per material, in the order
/// [`Spawnable::create_materials`] makes them.
pub(super) const STONE: Slot = Slot(MAT_STONE);
pub(super) const MARBLE_SLOT: Slot = Slot(MAT_MARBLE);
pub(super) const FLUTED: Slot = Slot(MAT_FLUTED);
pub(super) const GILT: Slot = Slot(MAT_GILT);

/// Seeds for the three baked surfaces. Fixed rather than random so that a
/// temple looks the same every run, and so that the many pieces cut from one
/// material share one texture rather than baking a near-identical tile each.
const STONE_SEED: u32 = 101;
const MARBLE_SEED: u32 = 202;
/// The flutes are the same marble, differently cut — a separate seed is what
/// keeps a column's shaft from repeating its own capital's markings.
const FLUTED_SEED: u32 = 303;

/// Rough quarried stone, what the floor's blocks are footed with in the
/// ground.
const RUBBLE: Substance = substance::SANDSTONE;

/// The floor's marble: the temple's, with the friction of dry masonry.
/// Much more, and the slabs of a cracked floor wedge in each other over a
/// crater and never drop into it.
pub(super) const PAVING_STONE: Substance = MARBLE.with_coefficients(0.05, 0.6, 2400.0);

/// How rough honed marble is to the light: barely. More, and in a low sun its
/// flutes and flat floor look hammered; none, and they look moulded.
const HONED: GrainSpec = GrainSpec::DRESSED_STONE.with_strength(0.1);

/// Honed marble left out of doors: the columns, the entablature, the
/// pediments and the roof. Warm ivory with a rose cast, veined in grey-rose,
/// and matte: stone that has stood in the weather scatters the sky instead
/// of mirroring it, so its shaded faces stay stone-coloured.
///
/// Denser and slicker than the floor it rests on. How it grips and how it
/// shines are authored apart: the friction is the solver's, the finish the
/// eye's.
///
/// **The roof pitch is the floor under this friction.** The panels are sloped
/// slabs held by friction alone, so one needs `mu >= pediment_h / eave_dist` to
/// stay on: [`ROOF_SLOPE`](super::layout::ROOF_SLOPE), 0.24, at any width.
/// 0.4 clears it by two thirds, and is a real coefficient for dressed stone
/// on dressed stone.
pub const MARBLE: Substance = Substance {
    finish: SurfaceFinish {
        roughness: 0.68,
        metallic: 0.0,
    },
    palette: Palette::from_base_const(Colour::new(0.9, 0.83, 0.74, 1.0), 0.08)
        .with_dark(Colour::new(0.8, 0.7, 0.63, 1.0))
        .with_accent(Colour::new(0.62, 0.52, 0.53, 1.0)),
    grain: HONED,
    ..substance::MARBLE.with_coefficients(0.05, 0.4, 2700.0)
};

/// The marble's markings.
pub const MARBLE_PATTERN: &pattern::Pattern = &pattern::HONED_MARBLE;

#[derive(Deserialize)]
pub struct TempleDef {
    /// World position of the ground-level center of the temple.
    pub pos: (f32, f32, f32),
    /// Height of the columns (everything else scales from this).
    #[serde(default = "TempleDef::default_column_height")]
    pub column_height: f32,
    /// Number of columns along the front (short) side.
    #[serde(default = "TempleDef::default_front_columns")]
    pub front_columns: u32,
    /// Number of columns along the side (long) side, including corners.
    #[serde(default = "TempleDef::default_side_columns")]
    pub side_columns: u32,
}

impl TempleDef {
    pub fn default_column_height() -> f32 {
        8.0
    }
    pub fn default_front_columns() -> u32 {
        6
    }
    pub fn default_side_columns() -> u32 {
        9
    }

    /// Half-extents of the ground the temple stands on, in `(x, z)`.
    ///
    /// The bottom step, which is the widest thing it puts on the terrain.
    /// Exposed because everything here is derived from `column_height` through
    /// ratios that belong in one place: a validator that wants to know how much
    /// ground the temple covers should ask rather than re-derive.
    pub fn ground_half_extents(&self) -> (f32, f32) {
        let lay = TempleLayout::from_def(self);
        (
            lay.half_w + lay.col_base_r + lay.step_margin,
            lay.half_l + lay.col_base_r + lay.step_margin,
        )
    }
}

/// One kind of a temple's loose marble, whole and cracked: for tools that
/// show its broken stone.
pub struct MarbleSample {
    /// How the piece looks whole, about its centre of mass.
    pub whole: Arc<Look>,
    /// Each half it cracks into, and where the half's frame sits in the
    /// whole's.
    pub halves: Vec<(Look, Vector3<f32>)>,
}

/// How the marble shows where it breaks: the same stone, laid flat on the
/// break.
pub(super) fn marble_breaks(marble: MaterialId) -> BreakFace {
    BreakFace {
        material: marble,
        colour: FRESH_MARBLE.to_vec4(),
        texture_span: TEXTURE_SPAN,
    }
}

impl TempleDef {
    /// A column's shaft, a beam's wall and a gable's tympanum of this temple, each
    /// whole and as a blow from `from` (in the piece's frame) cracks it,
    /// drawn in `materials` as [`Spawnable::create_materials`] orders them.
    pub fn marble_samples(
        &self,
        materials: &[MaterialId],
        from: Vector3<f32>,
    ) -> Vec<MarbleSample> {
        let lay = TempleLayout::from_def(self);
        let breaks = marble_breaks(materials[MAT_MARBLE]);
        let samples = [
            self.column(&lay, materials, 0),
            self.end_beam(&lay, materials),
            self.figure_gable(&lay, materials),
        ];
        let samples = samples
            .iter()
            .enumerate()
            .map(|(salt, piece)| MarbleSample {
                whole: piece.first_look(),
                halves: piece.halves(from, salt as u32, breaks),
            });
        samples.collect()
    }

    /// The key a piece is kept by: its kind and what shapes it.
    fn key(&self, kind: Kind, counts: &[u32]) -> (Kind, Vec<i32>) {
        let height = millimetres(self.column_height);
        let counts = counts.iter().map(|&count| count as i32);
        (kind, [height].into_iter().chain(counts).collect())
    }

    fn column(&self, lay: &TempleLayout, materials: &[MaterialId], flute: u32) -> MarblePiece {
        let key = self.key(Kind::Column, &[flute]);
        MarblePiece::new(key, column(lay, flute), materials)
    }

    fn end_beam(&self, lay: &TempleLayout, materials: &[MaterialId]) -> MarblePiece {
        let key = self.key(Kind::EndBeam, &[self.front_columns]);
        MarblePiece::new(key, beam(lay, lay.end_run()), materials)
    }

    fn side_beam(&self, lay: &TempleLayout, materials: &[MaterialId]) -> MarblePiece {
        let key = self.key(Kind::SideBeam, &[self.side_columns]);
        MarblePiece::new(key, beam(lay, lay.side_run()), materials)
    }

    fn solids_gable(&self, lay: &TempleLayout, materials: &[MaterialId]) -> MarblePiece {
        let key = self.key(Kind::SolidsGable, &[self.front_columns]);
        MarblePiece::new(key, solids_gable(lay), materials)
    }

    fn figure_gable(&self, lay: &TempleLayout, materials: &[MaterialId]) -> MarblePiece {
        let key = self.key(Kind::FigureGable, &[self.front_columns]);
        MarblePiece::new(key, figure_gable(lay), materials)
    }

    /// A length of the ceiling, reaching `reach` each way from its beam.
    fn ceiling(
        &self,
        lay: &TempleLayout,
        materials: &[MaterialId],
        reach: [f32; 2],
    ) -> MarblePiece {
        let [back, front] = reach.map(|reach| millimetres(reach) as u32);
        let key = self.key(Kind::Ceiling, &[self.front_columns, back, front]);
        MarblePiece::new(key, ceiling(lay, reach), materials)
    }

    fn roof(&self, lay: &TempleLayout, materials: &[MaterialId], side: f32) -> MarblePiece {
        let kind = if side > 0.0 {
            Kind::EastRoof
        } else {
            Kind::WestRoof
        };
        let key = self.key(kind, &[self.front_columns, self.side_columns]);
        MarblePiece::new(key, panel(lay, side), materials)
    }
}

impl Spawnable for TempleDef {
    fn validate(&self) -> Result<(), String> {
        if self.front_columns < 2 || self.side_columns < 2 {
            return Err(format!(
                "a temple needs at least 2 columns on each side, got front_columns {} and \
                 side_columns {}",
                self.front_columns, self.side_columns
            ));
        }
        if self.front_columns > MAX_FRONT_COLUMNS {
            return Err(format!(
                "a temple's front has at most {MAX_FRONT_COLUMNS} columns, got {}: a wider roof \
                 is too thin to break",
                self.front_columns
            ));
        }
        Ok(())
    }

    fn material_count(&self) -> usize {
        MATERIAL_COUNT
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        Ok(vec![
            // Fixed seeds: every temple in a level should be built of the
            // same quarry's stone, and a shared seed is also what lets the
            // seven columns share one baked texture instead of seven.
            ctx.patterned(&RUBBLE, &pattern::STONE, STONE_SEED, TEXTURE_SIZE)?,
            ctx.patterned(&MARBLE, MARBLE_PATTERN, MARBLE_SEED, TEXTURE_SIZE)?,
            ctx.patterned(&MARBLE, MARBLE_PATTERN, FLUTED_SEED, TEXTURE_SIZE)?,
            ctx.materials.register(gilt()),
        ])
    }

    fn sculpt_looks(&self) {
        let lay = TempleLayout::from_def(self);
        lay.stylobate().laid();
        // The materials the pieces are drawn in do not enter their sculptures.
        self.marble_pieces(&lay, &[MaterialId(0); MATERIAL_COUNT]);
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let px = self.pos.0;
        let py = self.pos.1;
        let pz = self.pos.2;
        let marble = materials[MAT_MARBLE];

        let lay = TempleLayout::from_def(self);

        let breaks = marble_breaks(marble);

        let floor = Point3::new(px, py, pz);
        let mut entities = lay.stylobate().spawn(world, floor, materials);

        for (piece, at) in self.marble_pieces(&lay, materials) {
            entities.push(piece.spawn(world, at, breaks));
        }

        entities
    }
}

impl TempleDef {
    /// The temple's loose marble, laid out as `lay`, drawn in `materials`:
    /// each piece and where the frame it is described in stands, its columns
    /// first, then the entablature, the pediments, the ceiling and the roof.
    fn marble_pieces(
        &self,
        lay: &TempleLayout,
        materials: &[MaterialId],
    ) -> Vec<(MarblePiece, Isometry3<f32>)> {
        let (px, pz) = (self.pos.0, self.pos.2);
        // A piece described facing +z, stood at (x, y, z) from the temple's
        // middle and turned to face `degrees` round from there.
        let facing = |x: f32, y: f32, z: f32, degrees: f32| {
            let turn = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), degrees.to_radians());
            Isometry3::from_parts(Vector3::new(px + x, y, pz + z).into(), turn)
        };
        let mut pieces = Vec::new();

        let across = |i: u32| i as f32 * lay.spacing - lay.half_w;
        let along = |j: u32| j as f32 * lay.spacing - lay.half_l;
        let ends = (0..self.front_columns)
            .flat_map(|i| [(across(i), lay.half_l), (across(i), -lay.half_l)]);
        // The corner columns stand in the end rows.
        let sides = (1..self.side_columns - 1)
            .flat_map(|j| [(-lay.half_w, along(j)), (lay.half_w, along(j))]);
        for (index, (x, z)) in ends.chain(sides).enumerate() {
            // Each column turned to a different flute of the one texture:
            // steps of the golden ratio seldom land two on the same one.
            let flute = ((index as f32 * PHI).fract() * FLUTES as f32) as u32;
            let column = self.column(lay, materials, flute);
            pieces.push((column, facing(x, lay.stylobate_top, z, 0.0)));
        }

        let (w, l) = (lay.half_w, lay.half_l);
        let beams = lay.entab_base_y;
        pieces.extend([
            (self.end_beam(lay, materials), facing(0.0, beams, l, 0.0)),
            (self.end_beam(lay, materials), facing(0.0, beams, -l, 180.0)),
            (self.side_beam(lay, materials), facing(w, beams, 0.0, 90.0)),
            (
                self.side_beam(lay, materials),
                facing(-w, beams, 0.0, -90.0),
            ),
        ]);

        let gables = lay.pediment_base_y;
        pieces.extend([
            (
                self.solids_gable(lay, materials),
                facing(0.0, gables, l, 0.0),
            ),
            (
                self.figure_gable(lay, materials),
                facing(0.0, gables, -l, 180.0),
            ),
        ]);
        for length in lengths(lay) {
            let ceiling = self.ceiling(lay, materials, length.reach);
            pieces.push((ceiling, facing(0.0, gables, length.beam, 0.0)));
        }
        for side in [-1.0, 1.0] {
            let roof = self.roof(lay, materials, side);
            pieces.push((roof, facing(0.0, gables, 0.0, 0.0)));
        }

        pieces
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`). The default temple's pieces:
/// its steps, a column, its beams, its gables and a roof panel.
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    let def = TempleDef {
        pos: (0.0, 0.0, 0.0),
        column_height: TempleDef::default_column_height(),
        front_columns: TempleDef::default_front_columns(),
        side_columns: TempleDef::default_side_columns(),
    };
    let lay = TempleLayout::from_def(&def);
    let of = |stones: Vec<Stone>| sculpture(&stones);
    vec![
        ("temple_stylobate", lay.stylobate().sculpture()),
        ("temple_column", of(column(&lay, 0))),
        ("temple_end_beam", of(beam(&lay, lay.end_run()))),
        ("temple_side_beam", of(beam(&lay, lay.side_run()))),
        ("temple_solids_gable", of(solids_gable(&lay))),
        ("temple_figure_gable", of(figure_gable(&lay))),
        ("temple_ceiling", of(ceiling(&lay, lengths(&lay)[0].reach))),
        ("temple_roof", of(panel(&lay, 1.0))),
    ]
}

#[cfg(test)]
mod tests {
    use specs::{Join, WorldExt};

    use super::super::layout::ROOF_SLOPE;
    use super::super::roof::SLABS;
    use super::*;
    use crate::app::breakage;
    use crate::components::RigidBodyComponent;
    use crate::debug::DebugLines;
    use crate::fracture::gap;
    use crate::model::PartLooks;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::stepping::{SequentialStepper, Stepper};
    use crate::physics::{ColliderDesc, PhysicsConfig, PhysicsWorld, RigidBodyDesc};
    use crate::systems::PhysicsResource;
    use crate::time::Time;

    fn layout_for(front_columns: u32) -> TempleLayout {
        TempleLayout::from_def(&TempleDef {
            pos: (0.0, 0.0, 0.0),
            column_height: TempleDef::default_column_height(),
            front_columns,
            side_columns: TempleDef::default_side_columns(),
        })
    }

    #[test]
    fn the_roof_cannot_slide_off() {
        assert!(
            MARBLE.physics.friction > ROOF_SLOPE * 1.2,
            "the roof needs mu >= {ROOF_SLOPE} and marble offers {}",
            MARBLE.physics.friction
        );
    }

    /// A Doric gable is shallow. Guards the proportion itself, so replacing it
    /// with something golden-ratio shaped fails here rather than in the game.
    #[test]
    fn the_gable_stays_shallow_enough_to_read_as_greek() {
        assert!(ROOF_SLOPE.atan().to_degrees() < 15.0);
    }

    /// A temple of the fewest columns, and of many: every piece has stone in
    /// it, and each stone something drawn.
    #[test]
    fn a_temple_of_any_size_is_whole() {
        for (front_columns, side_columns) in [(2, 2), (4, 5), (12, 3)] {
            let def = TempleDef {
                pos: (0.0, 0.0, 0.0),
                column_height: 5.0,
                front_columns,
                side_columns,
            };
            let lay = TempleLayout::from_def(&def);
            let columns = 2 * (front_columns + side_columns) as usize - 4;
            let beams_gables_and_roof = 8;
            let ceiling = (side_columns as usize - 2).max(1);
            assert_eq!(
                def.marble_pieces(&lay, &MATERIALS).len(),
                columns + beams_gables_and_roof + ceiling
            );
        }
    }

    /// A roof of any width and length is made of slabs that are hulls.
    #[test]
    fn a_roof_of_any_size_parts_into_slabs() {
        for (front_columns, side_columns) in [(2, 2), (2, 40), (12, 2), (12, 3), (12, 40)] {
            let lay = TempleLayout::from_def(&TempleDef {
                pos: (0.0, 0.0, 0.0),
                column_height: 5.0,
                front_columns,
                side_columns,
            });
            for side in [-1.0, 1.0] {
                let stones = panel(&lay, side);
                let corners = 2 * side_columns as usize - 1 + 2;
                let ridge = if side > 0.0 { 2 } else { 0 };
                let slabs = stones.len() - corners - ridge;
                assert!(slabs >= SLABS.min(2 * side_columns as usize - 1));
            }
        }
    }

    const FRAME_DT: f32 = 1.0 / 60.0;
    const FLUTED_MATERIAL: MaterialId = MaterialId(2);
    const MARBLE_MATERIAL: MaterialId = MaterialId(1);
    const MATERIALS: [MaterialId; MATERIAL_COUNT] = [
        MaterialId(0),
        MARBLE_MATERIAL,
        FLUTED_MATERIAL,
        MaterialId(3),
    ];

    /// A world for the break pipeline with nothing in it.
    fn empty_world() -> World {
        let mut world = World::new();
        breakage::register(&mut world);
        world.insert(Time::fixed(FRAME_DT));
        let mut config = PhysicsConfig::default();
        config.sleep.enabled = false;
        world.insert(PhysicsResource::new(
            PhysicsWorld::new(config),
            Box::new(SequentialStepper::new(FRAME_DT, 4)),
        ));
        world
    }

    /// A fluted column of the default temple lying on its side, its lowest
    /// point `drop` metres above a floor.
    fn dropped_column(drop: f32) -> World {
        let mut world = empty_world();
        let lay = layout_for(TempleDef::default_front_columns());
        let key = (Kind::Column, vec![millimetres(lay.col_height), 0]);
        let lying =
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), std::f32::consts::FRAC_PI_2);
        let at = Vector3::new(0.0, lay.col_base_r + drop, 0.0);
        MarblePiece::new(key, column(&lay, 0), &MATERIALS).spawn(
            &mut world,
            Isometry3::from_parts(at.into(), lying),
            marble_breaks(MARBLE_MATERIAL),
        );
        world
    }

    /// Run the game's break pipeline for `frames` frames.
    fn settle(world: &mut World, frames: usize) {
        let geometry = FlatQuadGeometry::new(50.0);
        let mut stepper = SequentialStepper::new(FRAME_DT, 4);
        for _ in 0..frames {
            {
                let mut physics = world.write_resource::<PhysicsResource>();
                let mut debug = DebugLines::default();
                stepper.step(
                    &mut physics.world,
                    FRAME_DT,
                    &geometry,
                    &[],
                    &[],
                    &mut debug,
                );
            }
            breakage::run(world);
        }
    }

    /// The area drawn in `material`, over every piece in the world.
    fn drawn(world: &World, material: MaterialId) -> f32 {
        let looks = world.read_storage::<PartLooks>();
        let physics = world.read_resource::<PhysicsResource>();
        let bodies = world.read_storage::<RigidBodyComponent>();
        let mut area = 0.0;
        for (looks, body) in (&looks, &bodies).join() {
            let colliders = physics.world.body(body.0).unwrap().colliders();
            for mesh in colliders
                .iter()
                .filter_map(|collider| looks.get(*collider))
                .flat_map(|look| look.primitives())
                .filter(|mesh| mesh.material == material)
            {
                for t in mesh.indices.chunks_exact(3) {
                    let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.vertices[i as usize].pos);
                    area += 0.5 * (b - a).cross(&(c - a)).norm();
                }
            }
        }
        area
    }

    fn colliders(world: &World) -> usize {
        let physics = world.read_resource::<PhysicsResource>();
        let bodies = world.read_storage::<RigidBodyComponent>();
        (&bodies)
            .join()
            .map(|body| {
                physics
                    .world
                    .body(body.0)
                    .map_or(0, |b| b.colliders().len())
            })
            .sum()
    }

    /// A length of the ceiling let fall from where it lies comes apart into
    /// its slabs and beam; set down, it stays one piece.
    #[test]
    fn a_ceiling_that_falls_comes_apart() {
        let bodies_after = |drop: f32| {
            let mut world = empty_world();
            let def = TempleDef {
                pos: (0.0, 0.0, 0.0),
                column_height: 5.0,
                front_columns: 4,
                side_columns: 5,
            };
            let lay = TempleLayout::from_def(&def);
            def.ceiling(&lay, &MATERIALS, lengths(&lay)[0].reach).spawn(
                &mut world,
                Isometry3::translation(0.0, drop, 0.0),
                marble_breaks(MARBLE_MATERIAL),
            );
            settle(&mut world, 120);
            let bodies = world.read_storage::<RigidBodyComponent>();
            (&bodies).join().count()
        };
        assert_eq!(bodies_after(0.02), 1);
        assert!(bodies_after(6.0) >= 4);
    }

    /// The default temple's east roof panel, `drop` metres above a floor and
    /// lying on its underside, one end of it lower by `tilt` radians.
    fn dropped_panel(drop: f32, tilt: f32) -> World {
        let mut world = empty_world();
        let def = TempleDef {
            pos: (0.0, 0.0, 0.0),
            column_height: TempleDef::default_column_height(),
            front_columns: TempleDef::default_front_columns(),
            side_columns: TempleDef::default_side_columns(),
        };
        let lay = TempleLayout::from_def(&def);
        let flat = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), ROOF_SLOPE.atan());
        let tilted = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), tilt);
        let underside = lay.pediment_h * ROOF_SLOPE.atan().cos();
        let half = lay.half_l + lay.gable_front() + lay.roof_out;
        let up = half * tilt.sin() - underside * tilt.cos() + drop;
        def.roof(&lay, &MATERIALS, 1.0).spawn(
            &mut world,
            Isometry3::from_parts(Vector3::new(0.0, up, 0.0).into(), tilted * flat),
            marble_breaks(MARBLE_MATERIAL),
        );
        world
    }

    /// How many bodies there are of a tonne or more, which a slab of the
    /// default temple's roof is and a palmette is not.
    fn heavy_bodies(world: &World) -> usize {
        let physics = world.read_resource::<PhysicsResource>();
        let bodies = world.read_storage::<RigidBodyComponent>();
        let mass = |body: &RigidBodyComponent| physics.world.body(body.0).unwrap().mass();
        bodies.join().filter(|body| mass(body) > 1000.0).count()
    }

    #[test]
    fn a_roof_panel_laid_down_gently_stays_whole() {
        let mut world = dropped_panel(0.1, 0.0);
        settle(&mut world, 120);
        assert_eq!(world.read_storage::<RigidBodyComponent>().join().count(), 1);
    }

    /// It comes apart into its few slabs and its palmettes and no more,
    /// however hard it lands, and each is drawn as its share of the panel.
    #[test]
    fn a_roof_panel_that_falls_far_parts_into_a_few_slabs() {
        for tilt in [0.0, 0.3] {
            let mut world = dropped_panel(8.0, tilt);
            assert_eq!(heavy_bodies(&world), 1);
            let (stones, whole) = (colliders(&world), drawn(&world, MARBLE_MATERIAL));
            settle(&mut world, 180);
            let parted = heavy_bodies(&world);
            assert!((2..=SLABS).contains(&parted), "{parted} slabs");
            assert_eq!(colliders(&world), stones);
            let shown = drawn(&world, MARBLE_MATERIAL);
            assert!(
                (shown - whole).abs() < 0.01 * whole,
                "{shown} m² of {whole}"
            );
        }
    }

    #[test]
    fn a_column_laid_down_gently_stays_whole() {
        let mut world = dropped_column(0.1);
        let (standing, capital) = (colliders(&world), drawn(&world, MARBLE_MATERIAL));
        settle(&mut world, 120);
        assert_eq!(colliders(&world), standing);
        let shown = drawn(&world, MARBLE_MATERIAL) - capital;
        assert!(shown.abs() < 1e-3, "a break is showing: {shown} m²");
    }

    /// The bodies of the world made of stones that do not all touch: one
    /// holds the rest across a gap.
    fn bodies_across_a_gap(world: &World) -> usize {
        const APART: f32 = 0.05;
        let physics = world.read_resource::<PhysicsResource>();
        let bodies = world.read_storage::<RigidBodyComponent>();
        bodies
            .join()
            .filter(|body| {
                let body = physics.world.body(body.0).unwrap();
                let mut left = body.colliders().to_vec();
                let mut reached: Vec<_> = left.pop().into_iter().collect();
                while let Some(next) = left
                    .iter()
                    .position(|stone| gap(&physics.world, &[*stone], &reached) < APART)
                {
                    reached.push(left.swap_remove(next));
                }
                !left.is_empty()
            })
            .count()
    }

    /// A blow near the head of a standing column knocks out the upper half
    /// of its shaft, and the capital is not left hanging over the lower one.
    #[test]
    fn a_capital_does_not_hang_over_a_shaft_that_lost_its_head() {
        let lay = layout_for(TempleDef::default_front_columns());
        for up in [0.3, 0.75, 0.9] {
            let mut world = empty_world();
            let key = (Kind::Column, vec![millimetres(lay.col_height), 0]);
            MarblePiece::new(key, column(&lay, 0), &MATERIALS).spawn(
                &mut world,
                Isometry3::identity(),
                marble_breaks(MARBLE_MATERIAL),
            );
            let whole = colliders(&world);
            {
                let mut physics = world.write_resource::<PhysicsResource>();
                let at = Point3::new(-2.0, lay.shaft_h * up, 0.0);
                let ram = physics.world.create_body(
                    RigidBodyDesc::dynamic()
                        .position(at)
                        .linear_velocity(Vector3::new(25.0, 0.0, 0.0)),
                );
                let block = ColliderDesc::box_shape(Vector3::repeat(0.5))
                    .density(4.0 * MARBLE.physics.density);
                physics.world.attach_collider(ram, block);
            }
            let mut broke = false;
            for _ in 0..60 {
                settle(&mut world, 1);
                broke |= colliders(&world) > whole;
                assert_eq!(bodies_across_a_gap(&world), 0, "struck {up} of the way up");
            }
            assert!(broke, "struck {up} of the way up, the shaft held");
        }
    }

    /// The halves share out the column's fluted face between them and show
    /// its section, twice, where they parted.
    #[test]
    fn a_column_that_falls_far_cracks_and_its_halves_keep_their_flutes() {
        let mut world = dropped_column(6.0);
        let (standing, capital) = (colliders(&world), drawn(&world, MARBLE_MATERIAL));
        let fluted = drawn(&world, FLUTED_MATERIAL);
        settle(&mut world, 150);
        assert_eq!(
            colliders(&world),
            standing + 1,
            "the shaft did not crack in two"
        );

        let lay = layout_for(TempleDef::default_front_columns());
        let section = std::f32::consts::PI * lay.col_top_r * lay.col_top_r;
        let broken = drawn(&world, MARBLE_MATERIAL) - capital;
        assert!(broken > 2.0 * section, "{broken} m² of break showing");
        let kept = drawn(&world, FLUTED_MATERIAL);
        assert!(
            (kept - fluted).abs() < 0.01 * fluted,
            "{kept} m² of {fluted}"
        );
    }
}

/// A whole temple brought down, which takes seconds to simulate.
#[cfg(all(test, feature = "physics_scenarios"))]
mod collapse_tests {
    use specs::{Join, WorldExt};

    use super::super::roof::SLABS;
    use super::*;
    use crate::app::breakage;
    use crate::components::RigidBodyComponent;
    use crate::debug::DebugLines;
    use crate::explosion::Explosion;
    use crate::model::PartLooks;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::stepping::{SequentialStepper, Stepper};
    use crate::physics::{PhysicsConfig, PhysicsImpulseQueue, PhysicsWorld};
    use crate::systems::PhysicsResource;
    use crate::time::Time;

    const FRAME_DT: f32 = 1.0 / 60.0;
    const MATERIALS: [MaterialId; MATERIAL_COUNT] =
        [MaterialId(0), MaterialId(1), MaterialId(2), MaterialId(3)];

    /// Every collider in the world, and whether each one on a piece that
    /// keeps looks has something drawn for it.
    fn colliders(world: &World) -> (usize, bool) {
        let physics = world.read_resource::<PhysicsResource>();
        let bodies = world.read_storage::<RigidBodyComponent>();
        let looks = world.read_storage::<PartLooks>();
        let (mut count, mut drawn) = (0, true);
        for (entity, body) in (&world.entities(), &bodies).join() {
            let colliders = physics.world.body(body.0).unwrap().colliders();
            count += colliders.len();
            if let Some(looks) = looks.get(entity) {
                drawn &= colliders.iter().all(|collider| {
                    looks
                        .get(*collider)
                        .is_some_and(|look| !look.primitives().is_empty())
                });
            }
        }
        (count, drawn)
    }

    #[test]
    fn a_temple_shoved_over_cracks_its_marble_and_every_piece_is_drawn() {
        let mut world = World::new();
        breakage::register(&mut world);
        world.insert(Time::fixed(FRAME_DT));
        world.insert(PhysicsResource::new(
            PhysicsWorld::new(PhysicsConfig::default()),
            Box::new(SequentialStepper::new(FRAME_DT, 4)),
        ));
        let temple = TempleDef {
            pos: (0.0, 0.0, 0.0),
            column_height: TempleDef::default_column_height(),
            front_columns: TempleDef::default_front_columns(),
            side_columns: TempleDef::default_side_columns(),
        };
        let pieces = temple.spawn(&mut world, &MATERIALS);
        let (standing, _) = colliders(&world);

        // Every loose piece thrown sideways: columns, beams, gables and roof.
        {
            let bodies = world.read_storage::<RigidBodyComponent>();
            let mut physics = world.write_resource::<PhysicsResource>();
            for body in pieces.iter().skip(1).filter_map(|piece| bodies.get(*piece)) {
                let mass = physics.world.body(body.0).unwrap().mass();
                physics
                    .world
                    .apply_impulse(body.0, Vector3::new(6.0, 0.0, 2.0) * mass);
            }
        }
        let geometry = FlatQuadGeometry::new(200.0);
        let mut stepper = SequentialStepper::new(FRAME_DT, 4);
        for _ in 0..360 {
            {
                let mut physics = world.write_resource::<PhysicsResource>();
                let mut debug = DebugLines::default();
                stepper.step(
                    &mut physics.world,
                    FRAME_DT,
                    &geometry,
                    &[],
                    &[],
                    &mut debug,
                );
            }
            breakage::run(&mut world);
        }

        let (fallen, drawn) = colliders(&world);
        assert!(fallen > standing + 4, "{standing} pieces became {fallen}");
        assert!(drawn, "a piece of marble is not drawn");
    }

    /// The temple whose pieces are blasted alone.
    fn small_temple() -> TempleDef {
        TempleDef {
            pos: (0.0, 0.0, 0.0),
            column_height: 5.0,
            front_columns: 4,
            side_columns: 5,
        }
    }

    /// `piece`, its own frame lifted off the ground, after a
    /// grenade at `at` in that frame: how many bodies it is then, none of its
    /// stones broken.
    fn bodies_after_a_grenade(piece: MarblePiece, at: Point3<f32>) -> usize {
        const UP: f32 = 6.0;
        let mut world = World::new();
        breakage::register(&mut world);
        world.insert(Time::fixed(FRAME_DT));
        world.insert(PhysicsResource::default());
        let entity = piece.spawn(
            &mut world,
            Isometry3::translation(0.0, UP, 0.0),
            marble_breaks(MATERIALS[MAT_MARBLE]),
        );
        let bodies = |world: &World| world.read_storage::<RigidBodyComponent>().join().count();
        assert_eq!(bodies(&world), 1);
        let (stones, _) = colliders(&world);

        {
            // Taken from the queue as a physics step takes it, which is when
            // the break pipeline sees it.
            let mut queue = world.write_resource::<PhysicsImpulseQueue>();
            queue.push(Explosion::new(at + Vector3::y() * UP).physics_impulse());
            assert_eq!(queue.drain().count(), 1);
        }
        breakage::run(&mut world);

        assert!(world.is_alive(entity));
        assert_eq!(colliders(&world), (stones, true), "a stone broke up");
        bodies(&world)
    }

    #[test]
    fn a_blast_knocks_solids_off_the_pediment_whole() {
        let def = small_temple();
        let lay = TempleLayout::from_def(&def);
        let gable = def.solids_gable(&lay, &MATERIALS);
        let before_it = Point3::new(0.0, 0.4, lay.gable_front() + 0.8);
        let bodies = bodies_after_a_grenade(gable, before_it);
        assert!(bodies >= 2, "nothing came off the pediment");
    }

    /// A roof panel loses what stands on it near the blast, and no more.
    #[test]
    fn a_blast_knocks_the_nearest_palmettes_off_the_roof() {
        let def = small_temple();
        let lay = TempleLayout::from_def(&def);
        let roof = def.roof(&lay, &MATERIALS, 1.0);
        let end = lay.half_l + lay.gable_front();
        let by_the_crown = Point3::new(0.0, lay.pediment_h + 0.6, end + 0.8);
        let bodies = bodies_after_a_grenade(roof, by_the_crown);
        let palmettes = panel(&lay, 1.0).len() - SLABS;
        assert!(bodies >= 2, "the crown stayed on");
        assert!(bodies <= palmettes, "the far ones came off too");
    }
}
