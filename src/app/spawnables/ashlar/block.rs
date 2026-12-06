//! An ashlar: a squared block of marble from a fallen temple, dressed as
//! Greek masons dressed them, and overgrown where the garden reached it.
//! Crisp and white against the warm ground, square so it reads as a thing
//! to move, and heavy: it sinks.
//!
//! ```text
//!   AshlarDef ──▶ BevelledBox, its top and marked side split off ──▶ sculpture
//!       │            (one per size; ~44 triangles, detail in texels)
//!       ├──▶ materials: plain, top, marked faces (FaceDressing), the break
//!       ├──▶ body + box collider (ASHLAR)
//!       └──▶ BrittleSolid: cracks in two on a long fall (stone_cleaving),
//!            each half keeping its share of the dressed faces (CarvedPieces)
//! ```

use std::sync::{Arc, LazyLock};

use nalgebra::{Isometry3, Point3, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::dressing::{Face, FaceDressing, MasonMark};
use crate::app::spawnables::shared::orientation::Yaw;
use crate::app::spawnables::shared::textures::seed_from_position;
use crate::app::spawnables::stone::stone_cleaving;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::cleave::BrittleSolid;
use crate::collision::convex_hull::cube_hull;
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::fracture::{
    BreakFace, CarvedBlock, CarvedPieces, CompoundFracture, Cuttable, PartGraph,
};
use crate::model::PartLooks;
use crate::physics::{ColliderDesc, RigidBodyDesc};
use crate::rendering::colour::Colour;
use crate::rendering::material::{MaterialId, SurfaceFinish};
use crate::rendering::pattern;
use crate::rendering::substance::palette::Palette;
use crate::rendering::substance::{self, ColliderSubstance, Substance};
use crate::sculpture::{millimetres, Part, SculptCache, Sculpted, Sculpture, Slot};
use crate::shape::BevelledBox;
use crate::systems::PhysicsResource;

/// Honed marble, whiter than the temple's weathered ivory: the crisp
/// register the garden's warm ground is read against. Warm and matte all the
/// same, as the temple's is, or its shaded faces mirror the sky and read as
/// ice.
///
/// Its density is a gameplay value: heavy enough to sink, light enough to
/// be pushed.
pub const ASHLAR: Substance = Substance {
    finish: SurfaceFinish {
        roughness: 0.72,
        metallic: 0.0,
    },
    palette: Palette::from_base_const(Colour::new(0.9, 0.87, 0.81, 1.0), 0.06)
        .with_dark(Colour::new(0.79, 0.75, 0.7, 1.0))
        .with_accent(Colour::new(0.6, 0.6, 0.62, 1.0)),
    ..substance::MARBLE.with_coefficients(0.05, 0.5, 2000.0)
};

/// Texels across one dressed face: the field's furrows and the letter must
/// hold their shape at a few metres.
const FACE_TEXTURE_SIZE: u32 = 512;

/// Texels across the marble a break shows.
const BREAK_TEXTURE_SIZE: u32 = 256;

/// One marble for every ashlar: blocks from one quarry.
const MARBLE_SEED: u32 = 404;

/// How far each arris is cut back, as a share of the half-edge: a crisp
/// edge that still catches a line of light.
const BEVEL_FRACTION: f32 = 0.025;

/// The colour of fresh marble where a block cracks, and how far across a
/// break one repeat of its texture reaches, m.
const FRESH_MARBLE: Colour = Colour::new(1.05, 1.06, 1.08, 1.0);
const BREAK_TEXTURE_SPAN: f32 = 1.0;

/// Slots of the sculpture, in the order of its first three materials; the
/// fourth material is the break's.
const PLAIN: Slot = Slot(0);
const TOP: Slot = Slot(1);
const MARKED: Slot = Slot(2);
const BREAK: usize = 3;
const MATERIAL_COUNT: usize = 4;

/// The marked face, in the block's own frame.
const MARKED_FACE: Vector3<f32> = Vector3::new(0.0, 0.0, 1.0);

#[derive(Deserialize)]
pub struct AshlarDef {
    /// Centre of the block.
    pub pos: (f32, f32, f32),
    /// Edge length, in metres.
    #[serde(default = "AshlarDef::default_size")]
    pub size: f32,
    /// Rotation about `+Y`, in degrees.
    #[serde(default)]
    pub yaw: f32,
    /// The mason's letter on its `+Z` face, a Greek capital; picked from
    /// where it stands when none is named.
    #[serde(default)]
    pub mark: Option<char>,
}

impl AshlarDef {
    pub fn default_size() -> f32 {
        0.8
    }

    fn half_extents(&self) -> Vector3<f32> {
        Vector3::repeat(self.size * 0.5)
    }

    fn mark(&self) -> MasonMark {
        self.mark
            .and_then(MasonMark::of)
            .unwrap_or_else(|| MasonMark::picked(seed_from_position(self.pos, 0)))
    }
}

impl Spawnable for AshlarDef {
    fn validate(&self) -> Result<(), String> {
        if self.size <= 0.0 {
            return Err(format!(
                "an ashlar needs a size above zero, not {}",
                self.size
            ));
        }
        match self.mark {
            Some(letter) if MasonMark::of(letter).is_none() => Err(format!(
                "an ashlar's mark is one of {}, not {letter}",
                MasonMark::letters()
            )),
            _ => Ok(()),
        }
    }

    fn material_count(&self) -> usize {
        MATERIAL_COUNT
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let face = |ctx: &mut MaterialCtx, face| {
            ctx.carved(
                &ASHLAR,
                &pattern::HONED_MARBLE,
                MARBLE_SEED,
                FACE_TEXTURE_SIZE,
                &FaceDressing(face),
            )
        };
        Ok(vec![
            face(ctx, Face::Plain)?,
            face(ctx, Face::Top)?,
            face(ctx, Face::Marked(self.mark()))?,
            ctx.patterned(
                &ASHLAR,
                &pattern::HONED_MARBLE,
                MARBLE_SEED,
                BREAK_TEXTURE_SIZE,
            )?,
        ])
    }

    fn sculpt_looks(&self) {
        ashlar_sculpted(self.half_extents());
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let centre = Point3::new(self.pos.0, self.pos.1, self.pos.2);
        let rotation = Yaw::degrees(self.yaw).rotation();
        let half_extents = self.half_extents();
        let hull = Arc::new(cube_hull(half_extents));
        let look = Arc::new(
            ashlar_sculpted(half_extents)
                .looks(&materials[..BREAK])
                .swap_remove(0),
        );

        let mut physics = world.write_resource::<PhysicsResource>();
        let body = physics.world.create_body(
            RigidBodyDesc::dynamic()
                .position(centre)
                .rotation(rotation)
                .linear_damping(0.01)
                .angular_damping(0.005),
        );
        let collider = physics
            .world
            .attach_collider(body, ColliderDesc::box_shape(half_extents).of(&ASHLAR))
            .expect("an ashlar attaches to its own new body");
        let looks = PartLooks::new([(collider, look.clone())]);
        let model = looks
            .drawn(&physics.world, body)
            .expect("an ashlar has something to draw");
        drop(physics);

        // Cracked, each half keeps its share of the dressed faces and shows
        // fresh marble where it parted.
        let mass = ASHLAR.physics.density * hull.compute_volume();
        let halves = CarvedPieces::new(
            vec![CarvedBlock {
                hull,
                frame: Isometry3::identity(),
                look,
            }],
            BreakFace {
                material: materials[BREAK],
                colour: FRESH_MARBLE.to_vec4(),
                texture_span: BREAK_TEXTURE_SPAN,
            },
            |hull| ColliderDesc::convex_hull(hull).of(&ASHLAR),
        );
        let mut graph = PartGraph::default();
        graph.add_part([collider]);

        vec![world
            .create_entity()
            .with(Position(centre.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation(rotation))
            .with(RigidBodyComponent(body))
            .with(ModelInstance::new(model))
            .with(Renderable)
            .with(looks)
            .with(CompoundFracture::new(graph))
            .with(BrittleSolid::new(
                stone_cleaving(mass),
                Cuttable::new(Arc::new(halves)).with(collider, Vector3::zeros()),
            ))
            .build()]
    }
}

/// The block [`sculpture`] makes, sculpted once a run for each size.
fn ashlar_sculpted(half_extents: Vector3<f32>) -> Arc<Sculpted> {
    static SCULPTED: LazyLock<SculptCache<[i32; 3]>> = LazyLock::new(SculptCache::new);
    let key = half_extents.map(millimetres).into();
    SCULPTED.get(key, || sculpture(half_extents))
}

/// The block about its centre: a bevelled box, each face's texture laid once
/// across it from edge to edge (the dressing is cut to that), the flat of
/// its top and of its `+Z` face split off for their own dressing.
fn sculpture(half_extents: Vector3<f32>) -> Sculpture {
    let bevel = half_extents.min() * BEVEL_FRACTION;
    let block = BevelledBox::new(half_extents, bevel).uv_scale(0.5 / half_extents.x);
    let top = half_extents.y * (1.0 - 1e-4);
    let side = half_extents.z * (1.0 - 1e-4);
    Sculpture::new().part(
        Part::new()
            .shape(block, PLAIN)
            .split(PLAIN, move |middle| middle.y > top, TOP)
            .split(PLAIN, move |middle| middle.dot(&MARKED_FACE) > side, MARKED),
    )
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    let half = AshlarDef::default_size() * 0.5;
    vec![("ashlar", sculpture(Vector3::repeat(half)))]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::breakage;
    use crate::debug::DebugLines;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::stepping::{SequentialStepper, Stepper};
    use crate::physics::{PhysicsConfig, PhysicsWorld};
    use crate::time::Time;
    use specs::Join;

    const FRAME_DT: f32 = 1.0 / 60.0;

    /// An ashlar dropped from `drop` metres onto a floor, run through the
    /// game's break pipeline for `frames` frames: how many pieces it lies in,
    /// and whether every one is drawn.
    fn dropped(drop: f32, frames: usize) -> (usize, bool) {
        let mut world = World::new();
        breakage::register(&mut world);
        world.insert(Time::fixed(FRAME_DT));
        let mut config = PhysicsConfig::default();
        config.sleep.enabled = false;
        world.insert(PhysicsResource::new(
            PhysicsWorld::new(config),
            Box::new(SequentialStepper::new(FRAME_DT, 4)),
        ));
        let def = AshlarDef {
            pos: (0.0, 0.4 + drop, 0.0),
            size: 0.8,
            yaw: 0.0,
            mark: None,
        };
        let materials: Vec<MaterialId> = (0..MATERIAL_COUNT as u32).map(MaterialId).collect();
        def.spawn(&mut world, &materials);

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
            breakage::run(&mut world);
        }
        let physics = world.read_resource::<PhysicsResource>();
        let bodies = world.read_storage::<RigidBodyComponent>();
        let models = world.read_storage::<ModelInstance>();
        let mut pieces = 0;
        let mut all_drawn = true;
        for (entity, body) in (&world.entities(), &bodies).join() {
            pieces += physics
                .world
                .body(body.0)
                .map_or(0, |b| b.colliders().len());
            all_drawn &= models.get(entity).is_some_and(|m| {
                m.model
                    .parts()
                    .iter()
                    .flat_map(|part| &part.primitives)
                    .any(|primitive| !primitive.indices.is_empty())
            });
        }
        (pieces, all_drawn)
    }

    /// Tipped off something low, it is knocked about whole.
    #[test]
    fn a_short_drop_leaves_an_ashlar_whole() {
        assert_eq!(dropped(0.4, 120).0, 1);
    }

    /// From a height it cracks in two, each half drawn with its share of the
    /// dressed faces.
    #[test]
    fn a_long_fall_cracks_an_ashlar_in_two() {
        let (pieces, all_drawn) = dropped(4.0, 150);
        assert_eq!(pieces, 2, "a fallen ashlar should lie in two pieces");
        assert!(all_drawn, "a piece of the ashlar has no drawing");
    }

    /// The dressing is the detail; the block itself is a box with its edges
    /// cut back, cheap enough that a garden can be strewn with them.
    #[test]
    fn an_ashlar_is_a_handful_of_triangles() {
        let sculpted = sculpture(Vector3::repeat(0.4)).sculpt();
        let triangles: usize = sculpted
            .meshes_at(0)
            .map(|(_, _, mesh)| mesh.indices.len() / 3)
            .sum();
        assert!(triangles <= 64, "{triangles} triangles");
    }

    /// Each dressed face gets its own material: the top, the marked side,
    /// and the rest.
    #[test]
    fn its_top_and_marked_side_are_split_off() {
        let sculpted = sculpture(Vector3::repeat(0.4)).sculpt();
        let slots: Vec<Slot> = sculpted.meshes_at(0).map(|(_, slot, _)| slot).collect();
        for slot in [PLAIN, TOP, MARKED] {
            assert!(slots.contains(&slot), "{slot:?} has no mesh");
        }
    }

    /// It sinks.
    #[test]
    fn an_ashlar_is_denser_than_water() {
        assert!(ASHLAR.physics.density > 1000.0);
    }

    #[test]
    fn an_unknown_mark_is_a_load_error() {
        let def = |mark| AshlarDef {
            pos: (0.0, 0.0, 0.0),
            size: 0.8,
            yaw: 0.0,
            mark,
        };
        assert!(def(Some('Δ')).validate().is_ok());
        assert!(def(Some('D')).validate().is_err());
        assert!(def(None).validate().is_ok());
    }
}
