//! Beach ball spawnable — bouncy sphere with randomised colour spiral.
//!
//! ```text
//!   pos ──seed──▶ Swirl (a tint: two spirals of hue round the ball)
//!                   └──▶ white ball (Ovoid), swirled ──▶ sculpture, one per seed
//! ```

use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::{MaterialCtx, Spawnable};
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::physics::{ColliderDesc, RigidBodyDesc};
use crate::rendering::colour::Colour;
use crate::rendering::material::{Material, MaterialId};
use crate::rendering::physical_finish::PhysicalSurface;
use crate::sculpture::{Part, SculptCache, Sculpted, Sculpture, Slot, Spot, Tint};
use crate::shape::{Ellipsoid, Ovoid};
use crate::systems::PhysicsResource;

use super::shared::finish::{ColliderSurface, MaterialSurface};
use super::shared::textures::seed_from_position;
use super::shared::textures::TextureRng;

/// The ball's one dimension. Public because a beach ball is a stack item, and
/// working out how much ground a stack covers means knowing how wide its
/// widest item is.
pub const RADIUS: f32 = 0.5;

/// Its one material's slot.
const SKIN: Slot = Slot(0);

/// Light and lively. Declared once so the collider and the material cannot
/// disagree about how bouncy the ball is.
const SURFACE: PhysicalSurface = PhysicalSurface {
    restitution: 0.6,
    friction: 0.5,
    density: 100.0,
};

#[derive(Deserialize)]
pub struct BeachBallDef {
    pub pos: (f32, f32, f32),
}

impl Spawnable for BeachBallDef {
    fn material_count(&self) -> usize {
        1
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let texture = ctx.textures.create_solid_colour(Colour::WHITE)?;
        let material = Material::textured(texture).with_derived_finish(SURFACE);
        Ok(vec![ctx.materials.register(material)])
    }

    fn sculpt_looks(&self) {
        sculpted(seed_from_position(self.pos, 0));
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let initial_pos = Point3::new(self.pos.0, self.pos.1, self.pos.2);
        let model =
            Arc::new(sculpted(seed_from_position(self.pos, 0)).model(materials, Vector3::zeros()));

        let body_handle = {
            let mut physics = world.write_resource::<PhysicsResource>();

            let body_desc = RigidBodyDesc::dynamic()
                .position(initial_pos)
                .gravity_scale(1.0)
                .linear_damping(0.5)
                .angular_damping(0.002);

            let body_handle = physics.world.create_body(body_desc);

            let collider_desc = ColliderDesc::sphere(RADIUS).with_physical_surface(SURFACE);

            physics.world.attach_collider(body_handle, collider_desc);

            body_handle
        };

        vec![world
            .create_entity()
            .with(Position(Vector3::new(
                initial_pos.x,
                initial_pos.y,
                initial_pos.z,
            )))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation::default())
            .with(RigidBodyComponent(body_handle))
            .with(ModelInstance::new(model))
            .with(Renderable)
            .build()]
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`). One swirl stands for them all.
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![("beach_ball", sculpture(0))]
}

/// The ball swirled from `seed`, sculpted once a run for each seed.
fn sculpted(seed: u32) -> Arc<Sculpted> {
    static SCULPTED: LazyLock<SculptCache<u32>> = LazyLock::new(SculptCache::new);
    SCULPTED.get(seed, || sculpture(seed))
}

/// A white ball about its centre, swirled from `seed`.
fn sculpture(seed: u32) -> Sculpture {
    let ball = Ovoid::new(Ellipsoid::ball(RADIUS, Vector3::zeros()), Colour::WHITE);
    Sculpture::new().part(
        Part::new()
            .shape(ball, SKIN)
            .tint(SKIN, Swirl::from_seed(seed)),
    )
}

/// Two spirals of hue wound round a ball the opposite ways, banded with
/// brighter stripes: read by where a point lies round the ball's centre, so
/// it paints a ball of any size the same.
struct Swirl {
    /// Hue the bands start from, 0 to 1 round the wheel.
    base_hue: f32,
    /// Arms of the main spiral; the counter-spiral has half as many again.
    arms: f32,
    /// How far an arm winds round from one pole to the other, turns per
    /// radian of latitude.
    tightness: f32,
    /// How far round the wheel from the base the accent's hue lies.
    accent_offset: f32,
    /// How far the hue drifts over the ball.
    hue_drift: f32,
    /// How bright the paint is, as a share of full.
    brightness: f32,
}

impl Swirl {
    /// A swirl drawn at random from `seed`.
    fn from_seed(seed: u32) -> Self {
        let rng = &mut TextureRng::new(seed);
        Self {
            base_hue: rng.unit(),
            arms: rng.range(2.0, 5.0),
            tightness: rng.range(1.5, 4.0),
            accent_offset: rng.range(0.2, 0.45),
            hue_drift: rng.range(0.1, 0.35),
            brightness: rng.range(0.85, 1.15),
        }
    }
}

impl Tint for Swirl {
    /// Its own colour, whatever was under it.
    fn over(&self, spot: &Spot, paint: Vector3<f32>) -> Vector3<f32> {
        let Some(out) = spot.pos.try_normalize(1e-9) else {
            return paint;
        };
        // From the north pole, and round from +X towards +Z.
        let theta = out.y.clamp(-1.0, 1.0).acos();
        let phi = out.z.atan2(out.x);
        // Whole numbers of arms, so the spirals meet themselves round the
        // ball.
        let arms = self.arms.round();
        let counter_arms = (self.arms * 1.5).round();
        let stripes = (self.arms * 2.0).round();

        let spiral = phi + theta * self.tightness;
        let along = (spiral * arms).sin() * 0.5 + 0.5;
        let counter = ((phi - theta * self.tightness * 0.7) * counter_arms).sin() * 0.5 + 0.5;
        let latitude = (theta * 2.0).sin();
        let pattern = along * 0.6 + counter * 0.3 + latitude * 0.1;

        let drift = pattern * self.hue_drift + (out.y * 0.5 + 0.5) * self.hue_drift;
        let primary = self.base_hue + drift;
        let accent = self.base_hue + self.accent_offset + drift * 0.5;
        let blend = along * along;
        let hue = primary * (1.0 - blend) + accent * blend;
        let saturation = 0.7 + along * 0.3;
        let stripe = ((spiral * stripes).sin() * 0.5 + 0.5).powf(3.0);
        let value = ((0.7 + stripe * 0.3) * self.brightness).min(1.0);
        hsv(hue, saturation, value)
    }
}

/// The colour of `hue` (wrapping round 0 to 1), `saturation` and `value`.
fn hsv(hue: f32, saturation: f32, value: f32) -> Vector3<f32> {
    let sixth = hue.rem_euclid(1.0) * 6.0;
    let sector = sixth.floor();
    let f = sixth - sector;
    let p = value * (1.0 - saturation);
    let q = value * (1.0 - f * saturation);
    let t = value * (1.0 - (1.0 - f) * saturation);
    match sector as u32 % 6 {
        0 => Vector3::new(value, t, p),
        1 => Vector3::new(q, value, p),
        2 => Vector3::new(p, value, t),
        3 => Vector3::new(p, q, value),
        4 => Vector3::new(t, p, value),
        _ => Vector3::new(value, p, q),
    }
}

#[cfg(test)]
mod tests {
    use std::f32::consts::PI;

    use super::*;

    /// Red, green and blue sit a third of the way round the wheel from each
    /// other, and a hue past either end wraps round.
    #[test]
    fn hues_lie_round_the_wheel() {
        let near = |a: Vector3<f32>, b: Vector3<f32>| (a - b).norm() < 1e-5;
        assert!(near(hsv(0.0, 1.0, 1.0), Vector3::new(1.0, 0.0, 0.0)));
        assert!(near(hsv(1.0 / 3.0, 1.0, 1.0), Vector3::new(0.0, 1.0, 0.0)));
        assert!(near(hsv(2.0 / 3.0, 1.0, 1.0), Vector3::new(0.0, 0.0, 1.0)));
        assert!(near(hsv(-0.25, 0.5, 0.8), hsv(0.75, 0.5, 0.8)));
    }

    /// The swirl meets itself across the seam where the angle round wraps.
    #[test]
    fn the_swirl_has_no_seam() {
        let swirl = Swirl::from_seed(7);
        for step in 1..PI as usize * 10 {
            let theta = step as f32 * 0.1;
            let at = |phi: f32| {
                let pos = Vector3::new(
                    theta.sin() * phi.cos(),
                    theta.cos(),
                    theta.sin() * phi.sin(),
                );
                let spot = Spot {
                    pos,
                    normal: pos,
                    open: 1.0,
                };
                swirl.over(&spot, Vector3::repeat(1.0))
            };
            assert!((at(PI - 1e-4) - at(-PI + 1e-4)).norm() < 1e-2);
        }
    }
}
