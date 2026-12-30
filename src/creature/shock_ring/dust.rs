//! What a ring throws up as it runs: a line of dust, and grass torn from the
//! turf it crosses.

use std::f32::consts::TAU;

use nalgebra::{Point3, Vector3, Vector4};
use rand::Rng;

use super::ring::{Crossed, ShockRing};
use crate::particles::{ColourRamp, Particle, ParticleConfig, ParticleEffectType, ParticlePool};

/// Puffs of dust, and blades of grass, to the square metre of ground crossed.
const DUST_DENSITY: f32 = 9.0;
const GRASS_DENSITY: f32 = 4.0;
/// How much further out, m, a ring raises as much as: where it is set off, all
/// that is thrown up by what set it off.
const FURTHER_OUT: f32 = 0.6;
/// How much bigger than a leaf a torn-up blade of grass is.
const GRASS_SCALE: f32 = 1.7;

/// How fast the dust runs on with the ring, and the grass, as a share of its
/// speed: the dust keeps up with it for a moment and is left behind.
const DUST_KEEPS_UP: f32 = 0.9;
const GRASS_KEEPS_UP: f32 = 0.35;

/// Colour of the dust: a pale earth, whatever the ground.
const DUST: Vector3<f32> = Vector3::new(0.6, 0.52, 0.4);
/// How solid it is where the ring is set off, and at its reach.
const DUST_NEAR: f32 = 0.6;
const DUST_FAR: f32 = 0.4;

/// Throw up what `ring` raises off the ground it crossed in the last frame.
pub(super) fn raise(
    ring: &ShockRing,
    config: &ParticleConfig,
    pool: &mut ParticlePool,
    rng: &mut impl Rng,
) {
    let round = TAU * (0.5 * (ring.front + ring.before) + FURTHER_OUT);
    let crossed = round * (ring.front - ring.before);
    let speed = ring.config.speed;
    for _ in 0..some(crossed * DUST_DENSITY, rng) {
        if let Some(Crossed { at, way, .. }) = somewhere(ring, rng) {
            let share = ring.front / ring.config.reach;
            let solid = DUST_NEAR + (DUST_FAR - DUST_NEAR) * share;
            pool.spawn(puff(at, way * speed * DUST_KEEPS_UP, solid, rng));
        }
    }
    let grass = config.spec(ParticleEffectType::Leaves);
    for _ in 0..some(crossed * GRASS_DENSITY, rng) {
        if let Some(Crossed {
            at,
            way,
            turf: true,
        }) = somewhere(ring, rng)
        {
            let mut blade = grass.sample(at.coords, GRASS_SCALE, rng);
            blade.velocity += way * speed * GRASS_KEEPS_UP;
            pool.spawn(blade);
        }
    }
}

/// A whole number that is `wanted` on average.
fn some(wanted: f32, rng: &mut impl Rng) -> usize {
    (wanted + rng.gen_range(0.0..1.0)) as usize
}

/// Somewhere on the ground the ring crossed in the last frame, if it ran that
/// way.
fn somewhere(ring: &ShockRing, rng: &mut impl Rng) -> Option<Crossed> {
    let away = ring.before + (ring.front - ring.before) * rng.gen_range(0.0..1.0);
    ring.ground_at(rng.gen_range(0.0..1.0), away)
}

/// A puff of dust at `at`, blown along at `velocity`, `solid` at first.
fn puff(at: Point3<f32>, velocity: Vector3<f32>, solid: f32, rng: &mut impl Rng) -> Particle {
    let colour = |alpha: f32| Vector4::new(DUST.x, DUST.y, DUST.z, alpha);
    let mut puff = Particle::new(
        at.coords + Vector3::y() * 0.08,
        velocity * rng.gen_range(0.7..1.0) + Vector3::y() * rng.gen_range(0.4..2.0),
        rng.gen_range(0.08..0.18),
        rng.gen_range(0.2..0.5),
        ColourRamp::fade(colour(solid), colour(0.0)),
    )
    .with_dynamics(0.1, 1.5);
    puff.growth = 3.0;
    puff.billow = 1.0;
    puff.angle = rng.gen_range(0.0..TAU);
    puff.seed = rng.gen_range(0.0..1.0);
    puff
}
