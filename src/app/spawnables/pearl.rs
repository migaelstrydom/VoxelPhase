//! A giant oyster's pearl: a pale ball that rolls, bounces a little and
//! floats.
//!
//! ```text
//!   Orient (a tint: rose, green and blue drifting over cream)
//!     └──▶ Ovoid ball ──▶ one sculpture ──▶ one sphere to roll on
//! ```
//!
//! `visual_bench oyster` shows it lying in its shell.

use std::sync::{Arc, OnceLock};

use nalgebra::{Point3, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::shared::finish::ColliderSurface;
use super::{MaterialCtx, Spawnable};
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::model::Model;
use crate::physics::{ColliderDesc, RigidBodyDesc};
use crate::rendering::colour::Colour;
use crate::rendering::material::{Emission, Material, MaterialId, SurfaceFinish};
use crate::rendering::physical_finish::PhysicalSurface;
use crate::sculpture::{Part, Sculpted, Sculpture, Slot, Spot, Tint};
use crate::shape::{Ellipsoid, Ovoid};
use crate::systems::PhysicsResource;
use crate::utils::math::smoothstep;
use crate::utils::noise::fbm_perlin_3d;

/// Its one material's slot.
const NACRE: Slot = Slot(0);

/// Hard and lively, and far lighter than nacre: a walker rolls it along, and
/// one lost in a lake comes up again.
const SURFACE: PhysicalSurface = PhysicalSurface {
    restitution: 0.55,
    friction: 0.4,
    density: 350.0,
};

/// A soft shine over milk: any metal in it, or a sharper gloss, and in the
/// open it mirrors the lawn and reads as chrome.
const LUSTRE: SurfaceFinish = SurfaceFinish {
    roughness: 0.36,
    metallic: 0.0,
};

/// The light that comes through it from its bright side: enough that its
/// shaded side is milk and not slate, and too little to seem to glow.
const THROUGH: Colour = Colour {
    r: 1.0,
    g: 0.88,
    b: 0.8,
    a: 1.0,
};
const THROUGH_STRENGTH: f32 = 0.16;

/// Cream, and what it shifts towards (linear).
const CREAM: Vector3<f32> = Vector3::new(0.88, 0.83, 0.76);
const ROSE: Vector3<f32> = Vector3::new(0.90, 0.66, 0.65);
const GREEN: Vector3<f32> = Vector3::new(0.66, 0.82, 0.70);
const BLUE: Vector3<f32> = Vector3::new(0.65, 0.72, 0.88);

static PEARL: OnceLock<Sculpted> = OnceLock::new();

/// A giant pearl. `pos` is its centre.
#[derive(Deserialize)]
pub struct PearlDef {
    pub pos: (f32, f32, f32),
}

impl PearlDef {
    pub const RADIUS: f32 = 0.3;

    pub fn material() -> Material {
        Material::coloured(Colour::WHITE)
            .with_finish(LUSTRE)
            .with_emission(Emission {
                colour: THROUGH,
                strength: THROUGH_STRENGTH,
                ..Emission::default()
            })
    }

    /// How it looks drawn in `materials`, about its centre.
    pub fn model(materials: &[MaterialId]) -> Model {
        pearl().model(materials, Vector3::zeros())
    }
}

fn pearl() -> &'static Sculpted {
    PEARL.get_or_init(|| sculpture().sculpt())
}

fn sculpture() -> Sculpture {
    let ball = Ellipsoid::ball(PearlDef::RADIUS, Vector3::zeros());
    Sculpture::new().part(
        Part::new()
            .shape(Ovoid::new(ball, Colour::WHITE), NACRE)
            .tint(NACRE, Orient),
    )
}

/// A pearl's orient: soft clouds of colour over cream, strong enough that it
/// is seen to roll.
struct Orient;

impl Tint for Orient {
    fn over(&self, spot: &Spot, _paint: Vector3<f32>) -> Vector3<f32> {
        let at = spot.pos / PearlDef::RADIUS * 1.3;
        let cloud = |seed| smoothstep(0.0, 0.45, fbm_perlin_3d(at.x, at.y, at.z, 2, 0.4, seed));
        CREAM
            .lerp(&ROSE, 0.75 * cloud(301))
            .lerp(&GREEN, 0.55 * cloud(302))
            .lerp(&BLUE, 0.65 * cloud(303))
    }
}

impl Spawnable for PearlDef {
    fn material_count(&self) -> usize {
        1
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        Ok(vec![ctx.materials.register(Self::material())])
    }

    fn sculpt_looks(&self) {
        pearl();
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let centre = Point3::new(self.pos.0, self.pos.1, self.pos.2);
        let body = {
            let mut physics = world.write_resource::<PhysicsResource>();
            let body = physics.world.create_body(
                RigidBodyDesc::dynamic()
                    .position(centre)
                    .linear_damping(0.1)
                    .angular_damping(0.3),
            );
            physics.world.attach_collider(
                body,
                ColliderDesc::sphere(Self::RADIUS).with_physical_surface(SURFACE),
            );
            body
        };
        vec![world
            .create_entity()
            .with(Position(centre.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation::default())
            .with(RigidBodyComponent(body))
            .with(ModelInstance::new(Arc::new(Self::model(materials))))
            .with(Renderable)
            .build()]
    }
}

/// Every look made here, as sculptures: for the sculpture catalogue's tests
/// and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![("pearl", sculpture())]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::spawnables::OysterShellDef;
    use crate::debug::DebugLines;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::{SequentialStepper, Stepper};

    const FRAME: f32 = 1.0 / 60.0;

    /// How long it may roll about before it sleeps, s. Touching a shell that
    /// can move, it sleeps only once it has been still for a second, which a
    /// ball rocking in a dish is slow to be: of 48 drops and nudges the
    /// slowest took 26 s and half took 14 s. The path it takes, and so the
    /// time, differs from one platform to another.
    const SETTLES_WITHIN: f32 = 40.0;

    /// Dropped off centre into a shell, it rolls about and comes to rest
    /// there; a nudge does not have it out.
    #[test]
    fn it_lies_in_its_shell() {
        let mut world = World::new();
        world.register::<Position>();
        world.register::<Velocity>();
        world.register::<Orientation>();
        world.register::<RigidBodyComponent>();
        world.register::<ModelInstance>();
        world.register::<Renderable>();
        world.insert(PhysicsResource::default());
        let shell = OysterShellDef {
            pos: (0.0, 0.27, 0.0),
            yaw: 0.0,
            overturned: false,
        };
        let pearl = PearlDef {
            pos: (0.4, 0.9, 0.2),
        };
        let ids = [MaterialId(0), MaterialId(1)];
        let [shell, pearl] =
            [shell.spawn(&mut world, &ids), pearl.spawn(&mut world, &ids)].map(|made| {
                world
                    .read_storage::<RigidBodyComponent>()
                    .get(made[0])
                    .unwrap()
                    .0
            });

        let mut physics = world.write_resource::<PhysicsResource>();
        let physics = &mut physics.world;
        physics.wake_body(shell);
        physics.wake_body(pearl);
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let ground = FlatQuadGeometry::new(20.0);
        let mut debug = DebugLines::default();
        for nudge in [0.0, 1.0] {
            let mass = physics.body(pearl).unwrap().mass();
            physics.apply_impulse(pearl, Vector3::x() * nudge * mass);
            let asleep = (0..(SETTLES_WITHIN / FRAME) as usize).any(|_| {
                stepper.step(physics, FRAME, &ground, &[], &[], &mut debug);
                physics.is_sleeping(pearl)
            });
            let (ball, dish) = (physics.body(pearl).unwrap(), physics.body(shell).unwrap());
            let apart = (ball.position() - dish.position()).xz().norm();
            let speed = ball.linear_velocity().norm();
            assert!(
                apart < 0.6,
                "nudged {nudge}, it lies {apart:.2} m from the middle"
            );
            assert!(
                ball.position().y > PearlDef::RADIUS + 0.05,
                "it is on the ground"
            );
            assert!(
                asleep,
                "nudged {nudge}, it still moves at {speed:.2} m/s after {SETTLES_WITHIN} s"
            );
        }
    }
}
