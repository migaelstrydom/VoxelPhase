//! Where moss may grow on a segment's stone.
//!
//! ```text
//!   level: moss: [patch, ...] ──▶ MossPlan ──at(position)──▶ density
//!                                                              │ meshing
//!   voxel beside the surface: opened by a blast? ── bare ──────┤
//!                                                              ▼
//!                               Vertex::color.w = 1 - density ──▶ moss.glsl
//! ```
//!
//! This says only which places bear moss and how much; which faces of a rock
//! it takes to is the shader's business (`shader/moss.glsl`). It is a look and
//! nothing more: the voxel material, and with it physics, never hears of it.

use nalgebra::Point3;
use serde::Deserialize;

use super::landform::signed_distance_to_outline;

/// One mossy place, seen from above, in its segment's own frame.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MossPatch {
    /// Closed outline in (x, z), in order.
    pub outline: Vec<(f32, f32)>,
    /// Distance in from the outline over which the moss comes to its full
    /// density, m.
    pub feather: f32,
    /// How much of the stone that suits it moss covers, 0 to 1.
    pub density: f32,
}

impl MossPatch {
    fn at(&self, x: f32, z: f32) -> f32 {
        let inside = signed_distance_to_outline(x, z, &self.outline);
        if inside <= 0.0 {
            return 0.0;
        }
        self.density.clamp(0.0, 1.0) * (inside / self.feather.max(f32::EPSILON)).min(1.0)
    }
}

/// Every mossy place in a segment.
#[derive(Debug, Clone, Default)]
pub struct MossPlan {
    patches: Vec<MossPatch>,
}

impl MossPlan {
    pub fn new(patches: Vec<MossPatch>) -> Self {
        Self { patches }
    }

    /// How densely moss grows at a segment-local position, 0 to 1: where
    /// patches overlap, as the densest has it.
    pub fn at(&self, local: Point3<f32>) -> f32 {
        self.patches
            .iter()
            .map(|patch| patch.at(local.x, local.z))
            .fold(0.0, f32::max)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(half: f32, density: f32) -> MossPatch {
        MossPatch {
            outline: vec![(-half, -half), (half, -half), (half, half), (-half, half)],
            feather: 2.0,
            density,
        }
    }

    #[test]
    fn a_patch_comes_to_its_density_over_its_feather() {
        let plan = MossPlan::new(vec![square(10.0, 0.6)]);
        let at = |x| plan.at(Point3::new(x, 5.0, 0.0));
        assert_eq!(at(11.0), 0.0);
        assert!((at(9.0) - 0.3).abs() < 1e-5);
        assert!((at(0.0) - 0.6).abs() < 1e-5);
    }

    #[test]
    fn the_densest_patch_has_the_say_whatever_the_order() {
        let (thin, thick) = (square(10.0, 0.2), square(5.0, 0.9));
        for plan in [
            MossPlan::new(vec![thin.clone(), thick.clone()]),
            MossPlan::new(vec![thick, thin]),
        ] {
            assert!((plan.at(Point3::origin()) - 0.9).abs() < 1e-5);
        }
    }

    #[test]
    fn a_plan_with_no_patches_is_bare() {
        assert_eq!(MossPlan::default().at(Point3::origin()), 0.0);
    }
}
