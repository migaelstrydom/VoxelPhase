//! What a fire gives off into the air: smoke from the tips of its flames, and
//! sparks.

use std::sync::LazyLock;

use nalgebra::{Matrix4, Vector3, Vector4};
use rand::Rng;
use specs::{Entities, Join, Read, ReadStorage, System, Write};

use crate::components::{Orientation, Position};
use crate::particles::{
    ColourRamp, ColourStop, LaunchPattern, ParticlePool, ParticleSpec, Silhouette, Spread,
};
use crate::time::Time;

use super::Burning;

/// Puffs of smoke a second from each flame at its full height.
const PUFFS: f32 = 0.065;
/// Sparks a second from one.
const SPARKS: f32 = 0.11;
/// How far above its point smoke leaves a flame, for each metre between
/// flames, and how big a puff it is.
const SMOKE_RISE: f32 = 2.6;
const PUFF_SCALE: f32 = 3.0;

static SMOKE: LazyLock<ParticleSpec> = LazyLock::new(|| ParticleSpec {
    lifetime: Spread::new(2.0, 3.8),
    size: Spread::new(0.26, 0.5),
    speed: Spread::new(0.8, 1.7),
    launch: LaunchPattern::Upward { up_bias: 2.5 },
    spawn_radius: 0.2,
    ramp: ColourRamp::new(&[
        ColourStop::new(0.0, Vector4::new(0.10, 0.045, 0.02, 0.0)),
        ColourStop::new(0.12, Vector4::new(0.05, 0.04, 0.035, 0.34)),
        ColourStop::new(0.5, Vector4::new(0.07, 0.066, 0.062, 0.18)),
        ColourStop::new(1.0, Vector4::new(0.13, 0.125, 0.12, 0.0)),
    ]),
    growth: 3.6,
    spin: Spread::new(0.1, 0.6),
    additive: 0.0,
    billow: 1.0,
    silhouette: Silhouette::Disc,
    flutter: 0.0,
    gravity_scale: -0.1,
    drag: 0.25,
    turbulence: 1.1,
    stretch: 0.0,
    most_live: None,
});

static SPARK: LazyLock<ParticleSpec> = LazyLock::new(|| ParticleSpec {
    lifetime: Spread::new(0.7, 1.9),
    size: Spread::new(0.006, 0.015),
    speed: Spread::new(1.2, 3.2),
    launch: LaunchPattern::Upward { up_bias: 1.8 },
    spawn_radius: 0.1,
    ramp: ColourRamp::new(&[
        ColourStop::new(0.0, Vector4::new(3.0, 1.2, 0.25, 1.0)),
        ColourStop::new(0.3, Vector4::new(2.2, 0.5, 0.05, 1.0)),
        ColourStop::new(1.0, Vector4::new(0.6, 0.06, 0.0, 0.0)),
    ]),
    growth: 1.0,
    spin: Spread::fixed(0.0),
    additive: 0.35,
    billow: 0.0,
    silhouette: Silhouette::Disc,
    flutter: 0.0,
    gravity_scale: -0.12,
    drag: 0.5,
    turbulence: 3.5,
    stretch: 0.02,
    most_live: None,
});

/// Spawns the smoke and sparks of every fire.
#[derive(Default)]
pub struct PlumeSystem;

impl<'a> System<'a> for PlumeSystem {
    type SystemData = (
        Entities<'a>,
        Read<'a, Time>,
        ReadStorage<'a, Burning>,
        ReadStorage<'a, Position>,
        ReadStorage<'a, Orientation>,
        Write<'a, ParticlePool>,
    );

    fn run(
        &mut self,
        (entities, time, burnings, positions, orientations, mut pool): Self::SystemData,
    ) {
        let dt = time.delta_seconds();
        let mut rng = rand::thread_rng();
        for (entity, fire, position) in (&entities, &burnings, &positions).join() {
            let turned = orientations.get(entity).map(|o| o.0).unwrap_or_default();
            let body_to_world = Matrix4::new_translation(&position.0) * turned.to_homogeneous();
            shed(fire, &body_to_world, dt, &mut pool, &mut rng);
        }
    }
}

fn shed(
    fire: &Burning,
    body_to_world: &Matrix4<f32>,
    dt: f32,
    pool: &mut ParticlePool,
    rng: &mut impl Rng,
) {
    let puffs = if fire.is_tended() { 0.0 } else { PUFFS * dt };
    let sparks = SPARKS * dt;
    for (point, heat) in fire.flames() {
        let root = body_to_world.transform_point(&point.position).coords;
        if rng.gen::<f32>() < puffs * heat {
            let tip = root + Vector3::y() * SMOKE_RISE * point.spacing * heat;
            pool.spawn(SMOKE.sample(tip, PUFF_SCALE * point.spacing.sqrt(), rng));
        }
        if rng.gen::<f32>() < sparks * heat {
            pool.spawn(SPARK.sample(root, 1.0, rng));
        }
    }
}
