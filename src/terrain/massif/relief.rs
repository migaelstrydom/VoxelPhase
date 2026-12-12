//! `Relief`: soft swellings over a solid's flanks, its walkable tops left
//! calm.

use nalgebra::Point3;

use crate::collision::AABB;
use crate::utils::math::smoothstep;
use crate::utils::noise::fbm_perlin_3d;

use super::super::field::{gradient, Field};

/// Octaves of the swellings' noise: broad lumps and a little on them.
const OCTAVES: u32 = 3;
/// Share of each octave's amplitude the next keeps.
const PERSISTENCE: f32 = 0.45;
/// Upward lean of a surface's normal at or above which it is walkable and
/// left calm, and below which it takes the whole relief. Between them the
/// relief fades in, over the shoulders. Calm wherever a skin lays its top
/// layers (`skin::TOP_FROM`), so a swelling never lifts turf off its own
/// shoulder.
const CALM_FROM: f32 = 0.7;
const FULL_BELOW: f32 = 0.35;
/// Step of the differences the surface's direction is found by, m.
const GRADIENT_STEP: f32 = 0.25;
/// Farthest from a surface the density written for it changes with it, m:
/// a voxel, at the coarsest voxels a level uses.
const ENCODED_REACH: f32 = 1.0;

/// Another solid with its surface pushed in and out by smooth noise: clay
/// pressed by hand rather than turned on a wheel.
///
/// Only where the surface leans over: a top a player stands on stays at the
/// height it was authored at, and the swellings fade in over its shoulder.
pub struct Relief<F> {
    /// The solid swollen.
    inner: F,
    /// Most the surface moves in or out, m.
    amplitude: f32,
    /// Breadth of the broadest swellings, m.
    wavelength: f32,
    /// Seed of the noise.
    seed: u32,
}

impl<F: Field> Relief<F> {
    pub fn new(inner: F, amplitude: f32, wavelength: f32, seed: u32) -> Self {
        Self {
            inner,
            amplitude: amplitude.max(0.0),
            wavelength: wavelength.max(f32::EPSILON),
            seed,
        }
    }
}

impl<F: Field> Field for Relief<F> {
    fn distance(&self, p: Point3<f32>) -> f32 {
        let d = self.inner.distance(p);
        // Farther than the relief can move the surface, plus the voxel's
        // worth the density encodes, nothing here changes what is written.
        if d.abs() > self.amplitude + ENCODED_REACH {
            return d;
        }
        let up = gradient(&self.inner, p, GRADIENT_STEP).y;
        let weight = 1.0 - smoothstep(FULL_BELOW, CALM_FROM, up);
        if weight <= 0.0 {
            return d;
        }
        let f = 1.0 / self.wavelength;
        let n = fbm_perlin_3d(p.x * f, p.y * f, p.z * f, OCTAVES, PERSISTENCE, self.seed);
        d - n * self.amplitude * weight
    }

    fn bounds(&self, voxel_size: f32) -> AABB {
        let b = self.inner.bounds(voxel_size);
        AABB::new(
            b.min.map(|v| v - self.amplitude),
            b.max.map(|v| v + self.amplitude),
        )
    }
}
