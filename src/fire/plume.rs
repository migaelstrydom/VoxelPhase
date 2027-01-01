//! What a fire gives off into the air: smoke from the tips of its flames,
//! sparks, and ash as what has burnt out crumbles.

use std::sync::LazyLock;

use nalgebra::{Isometry3, Vector3, Vector4};
use rand::Rng;
use specs::{Join, LendJoin, Read, ReadStorage, System, Write};

use crate::components::{Orientation, Position};
use crate::particles::{
    ColourRamp, ColourStop, LaunchPattern, ParticlePool, ParticleSpec, Silhouette, Spread,
};
use crate::time::Time;

use super::systems::pose_of;
use super::Burning;

/// Puffs of smoke a second from each flame at its full height.
const PUFFS: f32 = 0.065;
/// The most puffs a second of smoke, and of ash, that all the fires give off
/// together: past it each gives its share. A puff is wide and covers what is
/// behind it many deep, so a great fire smokes no more than can be seen.
const MOST_SMOKE: f32 = 18.0;
const MOST_ASH: f32 = 30.0;
/// Sparks a second from one.
const SPARKS: f32 = 0.11;
/// How big a puff of smoke is, for a metre between flames.
const PUFF_SCALE: f32 = 3.0;
/// Puffs of ash, and sparks, a second from each point of a body as it
/// crumbles.
const ASH: f32 = 0.22;
const CRUMBLING_SPARKS: f32 = 1.2;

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
    growth: 3.0,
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

static ASHES: LazyLock<ParticleSpec> = LazyLock::new(|| ParticleSpec {
    lifetime: Spread::new(1.2, 2.6),
    size: Spread::new(0.2, 0.42),
    speed: Spread::new(0.2, 0.9),
    launch: LaunchPattern::Upward { up_bias: 0.8 },
    spawn_radius: 0.15,
    ramp: ColourRamp::new(&[
        ColourStop::new(0.0, Vector4::new(0.15, 0.135, 0.115, 0.0)),
        ColourStop::new(0.15, Vector4::new(0.15, 0.135, 0.115, 0.38)),
        ColourStop::new(1.0, Vector4::new(0.20, 0.185, 0.16, 0.0)),
    ]),
    growth: 2.4,
    spin: Spread::new(0.1, 0.5),
    additive: 0.0,
    billow: 1.0,
    silhouette: Silhouette::Disc,
    flutter: 0.0,
    gravity_scale: 0.02,
    drag: 0.8,
    turbulence: 0.6,
    stretch: 0.0,
    most_live: None,
});

/// Spawns the smoke, sparks and ash of every fire.
pub struct PlumeSystem;

impl<'a> System<'a> for PlumeSystem {
    type SystemData = (
        Read<'a, Time>,
        ReadStorage<'a, Burning>,
        ReadStorage<'a, Position>,
        ReadStorage<'a, Orientation>,
        Write<'a, ParticlePool>,
    );

    fn run(&mut self, (time, burnings, positions, orientations, mut pool): Self::SystemData) {
        let dt = time.delta_seconds();
        let mut rng = rand::thread_rng();
        let rates = Rates::over((&burnings, &positions).join().map(|(fire, _)| fire));
        for (fire, position, turned) in (&burnings, &positions, (&orientations).maybe()).join() {
            let pose = pose_of(position, turned);
            shed(
                fire,
                &pose,
                rates.smoke * dt,
                SPARKS * dt,
                &mut pool,
                &mut rng,
            );
            if fire.crumbled() > 0.0 {
                crumble(
                    fire,
                    &pose,
                    rates.ash * dt,
                    CRUMBLING_SPARKS * dt,
                    &mut pool,
                    &mut rng,
                );
            }
        }
    }
}

/// How many puffs a second each point gives off, for all the fires there are.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Rates {
    /// Of smoke, from a flame at its full height.
    smoke: f32,
    /// Of ash, from a point that crumbles.
    ash: f32,
}

impl Rates {
    fn over<'a>(fires: impl Iterator<Item = &'a Burning>) -> Self {
        let (mut flames, mut crumbling) = (0.0, 0);
        for fire in fires.filter(|fire| !fire.is_tended()) {
            flames += fire.flames().map(|(_, heat)| heat).sum::<f32>();
            if fire.crumbled() > 0.0 {
                crumbling += fire.points().len();
            }
        }
        Self {
            smoke: PUFFS.min(MOST_SMOKE / flames.max(1.0)),
            ash: ASH.min(MOST_ASH / crumbling.max(1) as f32),
        }
    }
}

/// What the flames of `fire`, whose body stands at `pose`, give off in a
/// frame: each `puffs` of smoke and `sparks`, for its height.
fn shed(
    fire: &Burning,
    pose: &Isometry3<f32>,
    puffs: f32,
    sparks: f32,
    pool: &mut ParticlePool,
    rng: &mut impl Rng,
) {
    // A tended fire burns clean.
    let puffs = if fire.is_tended() { 0.0 } else { puffs };
    for (point, heat) in fire.flames() {
        let root = (pose * point.position).coords;
        if rng.gen::<f32>() < puffs * heat {
            let tip = root + Vector3::y() * point.flame_height(heat);
            pool.spawn(SMOKE.sample(tip, PUFF_SCALE * point.spacing.sqrt(), rng));
        }
        if rng.gen::<f32>() < sparks * heat {
            pool.spawn(SPARK.sample(root, 1.0, rng));
        }
    }
}

/// What the body of `fire` gives off in a frame as it falls to ash: each point
/// `puffs` of it and `sparks`.
fn crumble(
    fire: &Burning,
    pose: &Isometry3<f32>,
    puffs: f32,
    sparks: f32,
    pool: &mut ParticlePool,
    rng: &mut impl Rng,
) {
    for point in fire.points() {
        let at = (pose * point.position).coords;
        if rng.gen::<f32>() < puffs {
            pool.spawn(ASHES.sample(at, PUFF_SCALE * point.spacing.sqrt(), rng));
        }
        if rng.gen::<f32>() < sparks {
            pool.spawn(SPARK.sample(at, 1.0, rng));
        }
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Point3, Vector3};

    use super::*;
    use crate::fire::testing::post;

    fn ablaze() -> Burning {
        let mut fire = Burning::caught(post(2.0), Point3::origin(), Vector3::y());
        fire.advance(3.0, Isometry3::identity());
        fire
    }

    #[test]
    fn many_fires_smoke_no_more_than_the_most_there_may_be() {
        let given_off = |fires: &[Burning]| {
            let flames = fires.iter().flat_map(Burning::flames);
            Rates::over(fires.iter()).smoke * flames.map(|(_, heat)| heat).sum::<f32>()
        };
        let one = [ablaze()];
        assert_eq!(Rates::over(one.iter()).smoke, PUFFS);
        let many: Vec<Burning> = (0..400).map(|_| ablaze()).collect();
        assert!((given_off(&many) - MOST_SMOKE).abs() < 1e-2);
    }
}
