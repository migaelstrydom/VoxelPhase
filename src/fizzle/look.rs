//! What a fizzle looks like: a ball of steam in place of the charge, bubbles
//! round it on their way up, and the steam and drops let go where they break.
//!
//! Steam under water is seen through it, which takes all but the blue and green
//! from anything pale and leaves a flat cyan shape. So each puff of it has a
//! shade of its own, darker low in the ball and lighter at its top, as light
//! from over the water would have it: that difference the water leaves. The
//! deeper it is, the further apart the shades; near the surface there is little
//! water to see it through, and steam that dark would be smoke.

use std::f32::consts::TAU;

use nalgebra::{Point3, Vector3, Vector4};
use rand::Rng;

use crate::particles::spec::random_direction;
use crate::particles::{bubble, fleck, ColourRamp, ColourStop, Particle, ParticlePool};
use crate::water::GRAVITY;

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
const SPREAD: f32 = 0.7;

/// How far from over it the puff comes up, m.
const PUFF_SPREAD: f32 = 0.85;

/// Flecks the bubbles leave where they break, all in the last `BREAKING`
/// seconds before the puff.
const FLECKS: u32 = 20;
const BREAKING: f32 = 0.15;

/// Steam and drops in the puff.
const PUFF_STEAM: u32 = 24;
const PUFF_DROPS: u32 = 36;

/// Puffs in the ball of steam, and those at its heart, which hang back when it
/// rises and hide where the charge lay.
const BALL_STEAM: u32 = 26;
const BALL_HEART: u32 = 8;

/// How far from its middle the ball's puffs are born at most, m.
const BALL_RADIUS: f32 = 0.14;

/// How fast the ball is thrown outward, m/s, and the water's drag that stops
/// it, 1/m: it has most of its size in a quarter of a second.
const BALL_BURST: f32 = 7.0;
const BALL_DRAG: f32 = 4.0;

/// Seconds the ball takes to come up, and the least and most it rises at, m/s.
const BALL_RISE_SECONDS: f32 = 0.9;
const BALL_RISE: (f32, f32) = (0.6, 3.2);

/// The lightest shade of steam, not so bright as to bloom, and the darkest: at
/// the surface, and `DEEP` m down and below.
const LIGHTEST: f32 = 0.78;
const DARKEST: (f32, f32) = (0.58, 0.14);
const DEEP: f32 = 2.5;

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

/// Lets go a ball of steam at `at`, `depth` m down: opaque and wider than the
/// charge from the first, swelling fast, then rising and thinning out.
pub(super) fn ball(at: Point3<f32>, depth: f32, pool: &mut ParticlePool, rng: &mut impl Rng) {
    let rise = (depth / BALL_RISE_SECONDS).clamp(BALL_RISE.0, BALL_RISE.1);
    for _ in 0..BALL_HEART {
        let puff = ball_steam(at, depth, Vector3::zeros(), BALL_RISE.0, rng);
        pool.spawn(Particle {
            size: 0.34,
            growth: 3.5,
            ..puff
        });
    }
    for _ in 0..BALL_STEAM {
        pool.spawn(ball_steam(at, depth, random_direction(rng), rise, rng));
    }
}

/// A puff of a ball `depth` m down, thrown `out` from its middle.
fn ball_steam(
    at: Point3<f32>,
    depth: f32,
    out: Vector3<f32>,
    rise: f32,
    rng: &mut impl Rng,
) -> Particle {
    let light = 0.5 + 0.35 * out.y + rng.gen_range(-0.4..0.4);
    let steam = Particle::new(
        at.coords + out * BALL_RADIUS * rng.gen_range(0.5..1.0),
        out * BALL_BURST * rng.gen_range(0.4..1.0) + Vector3::y() * rise,
        rng.gen_range(0.2..0.28),
        rng.gen_range(0.8..1.4),
        steam_ramp(
            shade(light, depth),
            [(0.0, 0.95), (0.2, 0.85), (0.5, 0.45), (1.0, 0.0)],
        ),
    )
    // Buoyant enough for the drag to hold it at `rise`.
    .with_dynamics(-rise * rise * BALL_DRAG / GRAVITY, BALL_DRAG);
    billowing(steam, 2.4, rng)
}

/// A puff of the steam let go at the surface.
fn steam(at: Point3<f32>, rng: &mut impl Rng) -> Particle {
    let out = outward(rng);
    let steam = Particle::new(
        at.coords + out * rng.gen_range(0.0..PUFF_SPREAD) + Vector3::y() * 0.1,
        out * rng.gen_range(0.1..0.9) + Vector3::y() * rng.gen_range(0.4..2.8),
        rng.gen_range(0.28..0.55),
        rng.gen_range(0.9..1.7),
        steam_ramp(
            shade(rng.gen_range(0.0..1.0), 0.0),
            [(0.0, 0.1), (0.08, 0.5), (0.5, 0.3), (1.0, 0.0)],
        ),
    )
    .with_dynamics(-0.03, 0.8);
    billowing(steam, 2.4, rng)
}

/// The shade of steam `depth` m down, `light` of the way from its darkest to
/// the lightest.
fn shade(light: f32, depth: f32) -> f32 {
    let darkest = DARKEST.0 + (DARKEST.1 - DARKEST.0) * (depth / DEEP).min(1.0);
    darkest + (LIGHTEST - darkest) * light.clamp(0.0, 1.0)
}

/// Steam of a `shade`, its opacity given at four ages.
fn steam_ramp(shade: f32, opacity: [(f32, f32); 4]) -> ColourRamp {
    let colour = Vector3::new(0.95, 0.98, 1.0) * shade;
    ColourRamp::new(&opacity.map(|(age, alpha)| ColourStop::new(age, colour.push(alpha))))
}

/// `steam` with the torn, turning shape of a cloud, swelling to `growth` times
/// its size.
fn billowing(steam: Particle, growth: f32, rng: &mut impl Rng) -> Particle {
    Particle {
        growth,
        billow: 1.0,
        angle: rng.gen_range(0.0..TAU),
        spin: rng.gen_range(-0.8..0.8),
        seed: rng.gen_range(0.0..1.0),
        ..steam
    }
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
