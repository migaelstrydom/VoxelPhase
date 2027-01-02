//! Steam, off what water puts out and off what is wet and stands in flames.

use std::sync::LazyLock;

use nalgebra::{Point3, Vector4};
use rand::seq::SliceRandom;
use rand::Rng;

use crate::particles::{
    ColourRamp, ColourStop, LaunchPattern, ParticlePool, ParticleSpec, Silhouette, Spread,
};

/// Puffs from a place as it goes out, and a second from one that dries in
/// flames.
const HISS: f32 = 0.7;
const DRYING: f32 = 0.5;
/// The most puffs one body lets go at a time, however much of it steams: they
/// are wide, and hide each other.
const MOST: usize = 10;

/// Not to be seen until it has risen clear of what it comes off, which would
/// cut a puff to its own outline.
static STEAM: LazyLock<ParticleSpec> = LazyLock::new(|| ParticleSpec {
    lifetime: Spread::new(1.1, 2.3),
    size: Spread::new(0.2, 0.4),
    speed: Spread::new(1.1, 2.4),
    launch: LaunchPattern::Upward { up_bias: 2.0 },
    spawn_radius: 0.15,
    ramp: ColourRamp::new(&[
        ColourStop::new(0.0, Vector4::new(0.68, 0.70, 0.72, 0.0)),
        ColourStop::new(0.08, Vector4::new(0.70, 0.72, 0.74, 0.04)),
        ColourStop::new(0.28, Vector4::new(0.72, 0.74, 0.76, 0.34)),
        ColourStop::new(0.6, Vector4::new(0.74, 0.76, 0.78, 0.18)),
        ColourStop::new(1.0, Vector4::new(0.76, 0.78, 0.80, 0.0)),
    ]),
    growth: 2.8,
    spin: Spread::new(0.1, 0.7),
    additive: 0.0,
    billow: 1.0,
    silhouette: Silhouette::Disc,
    flutter: 0.0,
    gravity_scale: -0.05,
    drag: 0.6,
    turbulence: 0.9,
    stretch: 0.0,
    most_live: None,
});

/// Lets steam go from the `places` of one body that have just been put out.
pub fn hiss(places: &[Point3<f32>], pool: &mut ParticlePool, rng: &mut impl Rng) {
    rise(places, HISS, pool, rng);
}

/// Lets go what flames boil in `dt` off the wet `places` of one body.
pub fn dry(places: &[Point3<f32>], dt: f32, pool: &mut ParticlePool, rng: &mut impl Rng) {
    rise(places, DRYING * dt, pool, rng);
}

/// Lets a puff go from each of `places` by `chance`.
fn rise(places: &[Point3<f32>], chance: f32, pool: &mut ParticlePool, rng: &mut impl Rng) {
    let puffs = places.iter().filter(|_| rng.gen::<f32>() < chance).count();
    for at in places
        .choose_multiple(rng, puffs.min(MOST))
        .copied()
        .collect::<Vec<_>>()
    {
        pool.spawn(STEAM.sample(at.coords, 1.0, rng));
    }
}
