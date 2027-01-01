//! What a fizzle looks like: bubbles on their way up, and the steam and drops
//! they let go at the surface.

use std::f32::consts::TAU;

use nalgebra::{Point3, Vector3, Vector4};
use rand::Rng;

use crate::particles::{ColourRamp, ColourStop, Particle, ParticlePool};

/// Bubbles let go at once, and over the `FIZZ_SECONDS` after.
const BURST_BUBBLES: u32 = 30;
const FIZZ_BUBBLES: u32 = 50;
const FIZZ_SECONDS: f32 = 0.4;

/// How fast the quickest bubbles rise, m/s, and the slowest as a share of it.
const RISE_SPEED: f32 = 4.0;
const SLOWEST: f32 = 0.55;

/// The longest the quickest bubbles take to come up, s: out of deep water they
/// rise faster, or the puff would come too late to belong to what made it.
const LONGEST_RISE: f32 = 0.6;

/// How far from the charge a bubble starts at most, m.
const SPREAD: f32 = 0.35;

/// How far from over it the puff comes up, m.
const PUFF_SPREAD: f32 = 0.7;

/// Steam and drops in the puff.
const PUFF_STEAM: u32 = 16;
const PUFF_DROPS: u32 = 30;

/// Bubbles let go by `age` seconds.
pub(super) fn bubbles_by(age: f32) -> u32 {
    BURST_BUBBLES + (FIZZ_BUBBLES as f32 * (age / FIZZ_SECONDS).min(1.0)) as u32
}

/// Seconds until the puff, from `depth` m down: when the first bubbles are up,
/// but not before the last have been let go.
pub(super) fn puff_after(depth: f32) -> f32 {
    (depth / rise_speed(depth)).max(FIZZ_SECONDS)
}

fn rise_speed(depth: f32) -> f32 {
    RISE_SPEED.max(depth / LONGEST_RISE)
}

/// A bubble let go at `at`, which is gone when it meets the `surface`.
pub(super) fn bubble(at: Point3<f32>, surface: f32, rng: &mut impl Rng) -> Particle {
    let out = outward(rng);
    let start = at.coords
        + out * rng.gen_range(0.0..SPREAD)
        + Vector3::y() * rng.gen_range(0.0..SPREAD.min(surface - at.y));
    let rise = rise_speed(surface - at.y) * rng.gen_range(SLOWEST..1.0);
    let velocity = out * rng.gen_range(0.05..0.45) + Vector3::y() * rise;
    let ramp = ColourRamp::new(&[
        ColourStop::new(0.0, Vector4::new(0.85, 0.95, 1.0, 0.9)),
        ColourStop::new(0.8, Vector4::new(0.9, 0.97, 1.0, 0.8)),
        ColourStop::new(1.0, Vector4::new(0.95, 0.98, 1.0, 0.3)),
    ]);
    // Mostly small, with a few big ones among them.
    let size = 0.06 + 0.16 * rng.gen_range(0.0f32..1.0).powi(3);
    let mut bubble = Particle::new(start, velocity, size, (surface - start.y) / rise, ramp)
        .with_dynamics(0.0, 0.0);
    bubble.growth = 1.8;
    bubble
}

/// Lets the puff go at `at`: a breath of steam, and drops thrown up by the
/// bubbles breaking.
pub(super) fn puff(at: Point3<f32>, pool: &mut ParticlePool, rng: &mut impl Rng) {
    for _ in 0..PUFF_STEAM {
        pool.spawn(steam(at, rng));
    }
    for _ in 0..PUFF_DROPS {
        pool.spawn(drop(at, rng));
    }
}

fn steam(at: Point3<f32>, rng: &mut impl Rng) -> Particle {
    let out = outward(rng);
    let ramp = ColourRamp::new(&[
        ColourStop::new(0.0, Vector4::new(0.9, 0.95, 1.0, 0.0)),
        ColourStop::new(0.1, Vector4::new(0.9, 0.95, 1.0, 0.4)),
        ColourStop::new(1.0, Vector4::new(0.95, 0.97, 1.0, 0.0)),
    ]);
    let mut steam = Particle::new(
        at.coords + out * rng.gen_range(0.0..PUFF_SPREAD) + Vector3::y() * 0.1,
        out * rng.gen_range(0.1..0.8) + Vector3::y() * rng.gen_range(0.5..3.0),
        rng.gen_range(0.2..0.45),
        rng.gen_range(0.8..1.5),
        ramp,
    )
    .with_dynamics(-0.03, 0.8);
    steam.growth = 2.4;
    steam.billow = 1.0;
    steam.angle = rng.gen_range(0.0..TAU);
    steam.seed = rng.gen_range(0.0..1.0);
    steam
}

fn drop(at: Point3<f32>, rng: &mut impl Rng) -> Particle {
    let out = outward(rng);
    Particle::new(
        at.coords + out * rng.gen_range(0.0..PUFF_SPREAD),
        out * rng.gen_range(0.3..1.5) + Vector3::y() * rng.gen_range(2.0..5.0),
        rng.gen_range(0.04..0.1),
        rng.gen_range(0.5..0.9),
        ColourRamp::fade(
            Vector4::new(0.88, 0.94, 1.0, 0.9),
            Vector4::new(0.8, 0.9, 1.0, 0.0),
        ),
    )
    .with_dynamics(1.0, 0.3)
}

/// A level direction, any way round.
fn outward(rng: &mut impl Rng) -> Vector3<f32> {
    let angle = rng.gen_range(0.0..TAU);
    Vector3::new(angle.cos(), 0.0, angle.sin())
}
