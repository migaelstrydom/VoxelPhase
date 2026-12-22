//! An oyster shell as a level places it: its body, what it collides as and
//! what water sees of it.

use std::f32::consts::PI;
use std::sync::{Arc, OnceLock};

use nalgebra::{Point3, UnitQuaternion, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::{form, paint, tiles};
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::fit::{model_triangles, HullFitter, HullLimits, Tolerance};
use crate::model::Model;
use crate::physics::{BulkShape, ColliderDesc, RigidBodyDesc, Volume};
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::{Material, MaterialId, SurfaceFinish};
use crate::rendering::reflection::Reflects;
use crate::resources::textures::TextureManager;
use crate::sculpture::{Sculpted, Sculpture};
use crate::systems::PhysicsResource;

/// What it weighs, kg: far less than shell would, so that a runner shoves it
/// along and it carries them over water with its floor dry.
const WEIGHT: f32 = 90.0;
/// Smooth enough to slide on bare stone, and as sure underfoot as turf.
const FRICTION: f32 = 0.25;
const RESTITUTION: f32 = 0.15;

const CHALK: SurfaceFinish = SurfaceFinish {
    roughness: 0.8,
    metallic: 0.0,
};
const PEARL: SurfaceFinish = SurfaceFinish {
    roughness: 0.32,
    metallic: 0.12,
};

/// What a tile's hull may be: corners enough for the steps of the layers
/// across it.
const TILE: HullLimits = HullLimits {
    hulls: 1,
    corners: 40,
};

/// How many materials it is drawn in.
const MATERIAL_COUNT: usize = 2;

static SHELL: OnceLock<Sculpted> = OnceLock::new();
static COLLIDERS: OnceLock<Vec<ColliderDesc>> = OnceLock::new();

/// Half an oyster's shell, 2.6 m long. `pos` is its middle.
#[derive(Deserialize)]
pub struct OysterShellDef {
    pub pos: (f32, f32, f32),
    /// Which way it lies, degrees about +Y: at 0 its beak is to −X.
    #[serde(default)]
    pub yaw: f32,
    /// Whether it lies on its lip, its rough side up.
    #[serde(default)]
    pub overturned: bool,
}

impl OysterShellDef {
    /// About how far it reaches from its middle, seen from above, m.
    pub const RADIUS: f32 = 1.3;

    /// Its materials, in the order its look's slots index them.
    pub fn materials(textures: &TextureManager) -> EngineResult<Vec<Material>> {
        let textured = |pixels: Vec<u8>| {
            textures
                .create_from_rgba(paint::SIZE, paint::SIZE, &pixels, true)
                .map(Material::textured)
        };
        Ok(vec![
            textured(paint::outside())?
                .with_finish(CHALK)
                .with_grain(GrainSpec::STONE.with_scale(1.6).with_strength(0.25)),
            textured(paint::inside())?
                .with_finish(PEARL)
                .with_reflections(Reflects::Surroundings),
        ])
    }

    /// How it looks drawn in `materials`, about its middle, lying open.
    pub fn model(materials: &[MaterialId]) -> Model {
        shell().model(materials, middle())
    }

    /// How it is turned where it is placed.
    pub fn rotation(&self) -> UnitQuaternion<f32> {
        let over = if self.overturned { PI } else { 0.0 };
        UnitQuaternion::from_axis_angle(&Vector3::y_axis(), self.yaw.to_radians())
            * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), over)
    }
}

/// Its middle, in the frame it is sculpted in.
fn middle() -> Vector3<f32> {
    Vector3::y() * 0.5 * form::HEIGHT
}

fn shell() -> &'static Sculpted {
    SHELL.get_or_init(|| form::sculpture().sculpt())
}

/// What it collides as, about its middle: a hull to each tile of it. They
/// weigh what they are, but water and blasts see one solid, the dish with
/// the air it holds: water is taken never to come in over its lip.
fn colliders() -> &'static [ColliderDesc] {
    COLLIDERS.get_or_init(|| {
        let mut triangles = Vec::new();
        model_triangles(
            &OysterShellDef::model(&[MaterialId(0); MATERIAL_COUNT]),
            &mut triangles,
        );
        let fitter = HullFitter::new(TILE);
        let wrap = |triangles| {
            fitter
                .wrap_triangles(triangles, Tolerance::STANDING)
                .map(|wrapped| wrapped.collider())
        };
        let mut hulls: Vec<ColliderDesc> = tiles::cut(&triangles)
            .into_iter()
            .filter_map(wrap)
            .collect();
        let volume: f32 = hulls.iter().map(|h| h.shape.solid().volume()).sum();
        for hull in &mut hulls {
            *hull = hull
                .clone()
                .density(WEIGHT / volume)
                .friction(FRICTION)
                .restitution(RESTITUTION)
                .bulk(BulkShape::displacing(Vec::new()));
        }
        if let (Some(first), Some(dish)) = (hulls.first_mut(), wrap(triangles)) {
            first.bulk = Some(BulkShape::displacing(vec![Volume {
                shape: dish.shape.solid().clone(),
                offset: first.offset.inverse() * dish.offset,
            }]));
        }
        hulls
    })
}

impl Spawnable for OysterShellDef {
    fn material_count(&self) -> usize {
        MATERIAL_COUNT
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        ctx.try_palette("oyster_shell", Self::materials)
    }

    fn sculpt_looks(&self) {
        colliders();
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let placed = Point3::new(self.pos.0, self.pos.1, self.pos.2);
        let rotation = self.rotation();
        let (body, moved) = {
            let mut physics = world.write_resource::<PhysicsResource>();
            let body = physics.world.create_body(
                RigidBodyDesc::dynamic()
                    .position(placed)
                    .rotation(rotation)
                    .linear_damping(0.02)
                    .angular_damping(0.05),
            );
            for collider in colliders() {
                physics.world.attach_collider(body, collider.clone());
            }
            let moved = physics.world.recenter_on_colliders(body);
            (body, moved)
        };
        vec![world
            .create_entity()
            .with(Position(placed.coords + rotation * moved))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation(rotation))
            .with(RigidBodyComponent(body))
            .with(ModelInstance::new(Arc::new(
                shell().model(materials, middle() + moved),
            )))
            .with(Renderable)
            .build()]
    }
}

/// Every look made here, as sculptures: for the sculpture catalogue's tests
/// and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![("oyster_shell", form::sculpture())]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::debug::DebugLines;
    use crate::physics::bench_harness::geometry::{EmptyGeometry, FlatQuadGeometry, RampGeometry};
    use crate::physics::{
        PhysicsWorld, RigidBodyHandle, SequentialStepper, StaticGeometry, Stepper,
        SubstepForceProvider,
    };
    use crate::water::buoyancy::{BuoyancyForceProvider, StillWater};

    const FRAME: f32 = 1.0 / 60.0;
    /// About what the player weighs, kg.
    const RIDER: f32 = 57.0;
    /// Half the height of the block that stands in for them, m.
    const RIDER_HALF: f32 = 0.2;

    /// A shell with its middle at `pos`, in a world of its own.
    fn placed(pos: (f32, f32, f32), overturned: bool) -> (World, RigidBodyHandle) {
        let mut world = World::new();
        world.register::<Position>();
        world.register::<Velocity>();
        world.register::<Orientation>();
        world.register::<RigidBodyComponent>();
        world.register::<ModelInstance>();
        world.register::<Renderable>();
        world.insert(PhysicsResource::default());
        let shell = OysterShellDef {
            pos,
            yaw: 0.0,
            overturned,
        };
        let entity = shell.spawn(&mut world, &[MaterialId(0), MaterialId(1)])[0];
        let body = world
            .read_storage::<RigidBodyComponent>()
            .get(entity)
            .unwrap()
            .0;
        world
            .write_resource::<PhysicsResource>()
            .world
            .wake_body(body);
        (world, body)
    }

    /// A block of a rider's weight, its middle at `at`.
    fn rider(world: &mut PhysicsWorld, at: Point3<f32>) -> RigidBodyHandle {
        let body = world.create_body(RigidBodyDesc::dynamic().position(at));
        let half = RIDER_HALF;
        world.attach_collider(
            body,
            ColliderDesc::box_shape(Vector3::repeat(half))
                .density(RIDER / (2.0 * half).powi(3))
                .friction(0.8),
        );
        world.wake_body(body);
        body
    }

    fn run(
        world: &mut PhysicsWorld,
        seconds: f32,
        ground: &dyn StaticGeometry,
        forces: &[&dyn SubstepForceProvider],
    ) {
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let mut debug = DebugLines::default();
        for _ in 0..(seconds / FRAME) as usize {
            stepper.step(world, FRAME, ground, &[], forces, &mut debug);
        }
    }

    /// How far a body's upright leans, degrees.
    fn lean(world: &PhysicsWorld, body: RigidBodyHandle) -> f32 {
        let up = world.body(body).unwrap().rotation() * Vector3::y();
        up.y.abs().min(1.0).acos().to_degrees()
    }

    #[test]
    fn it_rests_open_and_turned_over() {
        for overturned in [false, true] {
            let (world, body) = placed((0.0, 0.33, 0.0), overturned);
            let mut physics = world.write_resource::<PhysicsResource>();
            run(&mut physics.world, 3.0, &FlatQuadGeometry::new(20.0), &[]);
            let settled = physics.world.body(body).unwrap().position();
            run(&mut physics.world, 3.0, &FlatQuadGeometry::new(20.0), &[]);
            let after = physics.world.body(body).unwrap().position();
            let (lean, drift) = (lean(&physics.world, body), (after - settled).norm());
            assert!(lean < 8.0, "overturned {overturned}: leans {lean:.1}°");
            assert!(drift < 0.02, "overturned {overturned}: drifts {drift:.3} m");
        }
    }

    /// A weight on its side tips it, and does not turn it over.
    #[test]
    fn it_rocks_under_a_step_and_stays_the_right_way_up() {
        let (world, body) = placed((0.0, 0.27, 0.0), false);
        let mut physics = world.write_resource::<PhysicsResource>();
        run(&mut physics.world, 2.0, &FlatQuadGeometry::new(20.0), &[]);
        let still = lean(&physics.world, body);
        rider(&mut physics.world, Point3::new(0.0, 0.75, 0.6));
        let mut tipped = still;
        for _ in 0..30 {
            run(&mut physics.world, 0.1, &FlatQuadGeometry::new(20.0), &[]);
            tipped = tipped.max(lean(&physics.world, body));
        }
        assert!(
            (still + 2.0..35.0).contains(&tipped),
            "from {still:.1}° to {tipped:.1}°"
        );
    }

    /// Someone aboard, off its middle, is carried with the floor under them
    /// dry.
    #[test]
    fn it_carries_a_rider_over_water() {
        let water = StillWater {
            surface: 0.0,
            floor: -10.0,
        };
        let (world, body) = placed((0.0, 0.2, 0.0), false);
        let mut physics = world.write_resource::<PhysicsResource>();
        let rider = rider(&mut physics.world, Point3::new(0.15, 0.5, 0.15));
        let afloat = BuoyancyForceProvider::new(&water, vec![body]);
        run(&mut physics.world, 10.0, &EmptyGeometry, &[&afloat]);
        let feet = physics.world.body(rider).unwrap().position().y - RIDER_HALF;
        let lean = lean(&physics.world, body);
        assert!(feet > 0.0, "its rider's feet are at {feet:.3} m");
        assert!(lean < 10.0, "it leans {lean:.1}°");
    }

    /// Down a steep bare slope it runs away with whoever is in it.
    #[test]
    fn it_slides_down_a_steep_slope_with_a_rider() {
        let ramp = RampGeometry::new(10.0, 20.0, 12.0);
        let (world, body) = placed((0.0, 9.7, 15.0), false);
        let mut physics = world.write_resource::<PhysicsResource>();
        let rider = rider(&mut physics.world, Point3::new(0.0, 9.9, 15.0));
        run(&mut physics.world, 3.0, &ramp, &[]);
        let at = |body| physics.world.body(body).unwrap().position();
        let (slid, apart) = (15.0 - at(body).z, (at(rider) - at(body)).norm());
        assert!(slid > 5.0, "it slid {slid:.1} m");
        assert!(apart < 1.2, "its rider is {apart:.1} m from it");
    }
}
