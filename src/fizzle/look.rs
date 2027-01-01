//! What a fizzle looks like: bubbles on their way up, and the steam and drops
//! they let go at the surface.

use std::f32::consts::TAU;

use nalgebra::{Point3, Vector3, Vector4};
use rand::Rng;

use crate::particles::{bubble, fleck, ColourRamp, ColourStop, Particle, ParticlePool};

/// Bubbles let go at once, and over the `FIZZ_SECONDS` after.
const BURST_BUBBLES: u32 = 12;
const FIZZ_BUBBLES: u32 = 20;
const FIZZ_SECONDS: f32 = 0.4;

/// How fast the quickest bubbles rise, m/s, and the slowest as a share of it.
const RISE_SPEED: f32 = 4.0;
const SLOWEST: f32 = 0.4;

/// The longest the quickest bubbles take to come up, s: out of deep water they
/// rise faster, or the puff would come too late to belong to what made it.
const LONGEST_RISE: f32 = 0.6;

/// How far from the charge a bubble starts at most, m.
const SPREAD: f32 = 0.5;

/// How far from over it the puff comes up, m.
const PUFF_SPREAD: f32 = 0.56;

/// Flecks the bubbles leave where they break, all in the last `BREAKING`
/// seconds before the puff.
const FLECKS: u32 = 20;
const BREAKING: f32 = 0.15;

/// Steam and drops in the puff.
const PUFF_STEAM: u32 = 16;
const PUFF_DROPS: u32 = 30;

/// Bubbles let go by `age` seconds.
pub(super) fn bubbles_by(age: f32) -> u32 {
    BURST_BUBBLES + (FIZZ_BUBBLES as f32 * (age / FIZZ_SECONDS).min(1.0)) as u32
}

/// Flecks left by `age` seconds, from `depth` m down.
pub(super) fn flecks_by(age: f32, depth: f32) -> u32 {
    let broken = 1.0 - (puff_after(depth) - age) / BREAKING;
    (FLECKS as f32 * broken.clamp(0.0, 1.0)) as u32
}

/// A fleck on the surface at `over`, or near it.
pub(super) fn breaking(over: Point3<f32>, rng: &mut impl Rng) -> Particle {
    fleck(over + outward(rng) * rng.gen_range(0.0..PUFF_SPREAD), rng)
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
pub(super) fn rising(at: Point3<f32>, surface: f32, rng: &mut impl Rng) -> Particle {
    let out = outward(rng);
    let start = at
        + out * rng.gen_range(0.0..SPREAD)
        + Vector3::y() * rng.gen_range(0.0..SPREAD.min(surface - at.y));
    let rise = rise_speed(surface - at.y) * rng.gen_range(SLOWEST..1.0);
    // Mostly small, with a few big ones among them.
    let size = 0.03 + 0.15 * rng.gen_range(0.0f32..1.0).powi(4);
    bubble(start, surface, rise, out * rng.gen_range(0.1..0.9), size)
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

/// Not so bright as to bloom.
fn steam(at: Point3<f32>, rng: &mut impl Rng) -> Particle {
    let out = outward(rng);
    let ramp = ColourRamp::new(&[
        ColourStop::new(0.0, Vector4::new(0.7, 0.74, 0.78, 0.0)),
        ColourStop::new(0.1, Vector4::new(0.7, 0.74, 0.78, 0.4)),
        ColourStop::new(1.0, Vector4::new(0.73, 0.76, 0.79, 0.0)),
    ]);
    let mut steam = Particle::new(
        at.coords + out * rng.gen_range(0.0..PUFF_SPREAD) + Vector3::y() * 0.1,
        out * rng.gen_range(0.08..0.64) + Vector3::y() * rng.gen_range(0.4..2.4),
        rng.gen_range(0.16..0.36),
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
        out * rng.gen_range(0.24..1.2) + Vector3::y() * rng.gen_range(1.8..4.5),
        rng.gen_range(0.03..0.08),
        rng.gen_range(0.5..0.9),
        ColourRamp::fade(
            Vector4::new(0.7, 0.75, 0.79, 0.9),
            Vector4::new(0.66, 0.73, 0.79, 0.0),
        ),
    )
    .with_dynamics(1.0, 0.3)
}

/// A level direction, any way round.
fn outward(rng: &mut impl Rng) -> Vector3<f32> {
    let angle = rng.gen_range(0.0..TAU);
    Vector3::new(angle.cos(), 0.0, angle.sin())
}
