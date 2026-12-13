//! `Relief`: soft swellings over a solid's flanks, its walkable tops left
//! calm.

use nalgebra::{Point3, Vector3};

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
/// Least step of the differences the surface's facing is found by, m.
const GRADIENT_STEP: f32 = 0.25;
/// Step of those differences per metre of amplitude. Facing is judged over a
/// breadth several times the farthest the relief moves the surface, so that
/// by a crisp edge, where the facing turns at once, the relief fades in no
/// faster than the surface can follow: judged more finely, it would tear
/// pockets under the top's edge where the side's swelling meets the calm top.
///
/// It is judged from a step above the point, so that the fade lies on the
/// side, under the lip: judged at the point, it straddled the edge, and the
/// top's last step was swollen and dug by the side's relief, a trough of
/// shadow along the lip of anything narrow.
const GRADIENT_STEP_PER_AMPLITUDE: f32 = 5.0;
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
        let step = GRADIENT_STEP.max(GRADIENT_STEP_PER_AMPLITUDE * self.amplitude);
        let up = gradient(&self.inner, p + Vector3::y() * step, step).y;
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

#[cfg(test)]
mod tests {
    use super::*;

    /// A crisp edge: a level top at 0 over a wall at x = 0.
    struct Edge;

    impl Field for Edge {
        fn distance(&self, p: Point3<f32>) -> f32 {
            p.y.max(p.x)
        }

        fn bounds(&self, _voxel_size: f32) -> AABB {
            AABB::new(Point3::new(-8.0, -8.0, -8.0), Point3::new(8.0, 8.0, 8.0))
        }
    }

    /// Every seed's relief around a crisp edge, sampled on a fine grid.
    fn around_edge(mut check: impl FnMut(&Relief<Edge>, Point3<f32>)) {
        const STEP: f32 = 0.05;
        for seed in 0..8 {
            let relief = Relief::new(Edge, 0.6, 6.0, seed);
            for i in -40..=10 {
                for j in -40..=10 {
                    for k in 0..4 {
                        let p = Point3::new(i as f32 * STEP, j as f32 * STEP, k as f32 * 1.3);
                        check(&relief, p);
                    }
                }
            }
        }
    }

    #[test]
    fn a_crisp_edge_is_swollen_without_tearing() {
        let mut steepest = 0.0f32;
        around_edge(|relief, p| {
            let d = relief.distance(p);
            for e in [Vector3::x(), Vector3::y()] {
                let rate = (relief.distance(p + e * 0.05) - d).abs() / 0.05;
                steepest = steepest.max(rate);
            }
        });
        assert!(
            steepest < 1.6,
            "relief changes {steepest} per metre by a crisp edge"
        );
    }

    /// The top is calm up to its lip, even a narrow top's last metre.
    #[test]
    fn the_top_of_a_crisp_edge_stays_level_to_its_lip() {
        around_edge(|relief, p| {
            if p.x < -0.3 && p.y.abs() < 0.3 {
                assert_eq!(relief.distance(p), Edge.distance(p), "at {p:?}");
            }
        });
    }

    /// Below the fade under the lip, the side takes the whole relief.
    #[test]
    fn the_side_under_a_crisp_edge_takes_the_relief() {
        let moved = (0..8)
            .map(|seed| {
                let relief = Relief::new(Edge, 0.6, 6.0, seed);
                let p = Point3::new(0.0, -7.0, 0.5);
                (relief.distance(p) - Edge.distance(p)).abs()
            })
            .fold(0.0f32, f32::max);
        assert!(moved > 0.1, "the side moved at most {moved} m");
    }
}
