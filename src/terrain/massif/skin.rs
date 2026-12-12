//! `SkinPaint`: a massif's materials, laid by which way its surface faces.

use nalgebra::Point3;

use crate::level::{MaterialLayer, Skin};
use crate::utils::noise::fbm_perlin_3d;

use super::super::field::{gradient, Field, Paint};
use super::super::generation::to_voxel_material;
use super::super::voxel::VoxelMaterial;

/// Upward lean of the surface's direction at or above which it is a top.
const TOP_FROM: f32 = 0.7;
/// Downward lean at or past which it is an underside.
const UNDER_FROM: f32 = -0.3;
/// Step of the differences the surface's direction is found by, m.
const GRADIENT_STEP: f32 = 0.25;
/// Breadth of the waver's strokes along a boundary, m.
const WAVER_WAVELENGTH: f32 = 5.0;
/// How far the facing thresholds move per metre of waver: a full metre of it
/// carries the line between sides and underside a quarter of the way round.
const FACING_WAVER_PER_METRE: f32 = 0.25;
/// Seed of the waver's noise.
const WAVER_SEED: u32 = 613;
/// Share of the waver the top layers' depth takes: turf hangs over a shoulder
/// a little unevenly, but never down the face below it.
const TOP_WAVER_SHARE: f32 = 0.35;

/// Paints a solid from a [`Skin`]: the layers under whichever surface of its
/// form is nearest, chosen by the way that surface faces, and the core deeper
/// than any of them.
///
/// The facing is read off `form`, the solid's broad shape before any relief
/// is pressed into it: read off the relief, every swelling's upper half would
/// face one way and its lower half another, and the layers would lie over the
/// flanks in blotches instead of in bands.
///
/// Depth is counted from a voxel under the surface. Marching cubes colours a
/// surface from the solid sample nearest it, which can lie up to a voxel
/// deep, so a layer thinner than that counted from the surface itself would
/// show only where the surface happens to lie just over a lattice plane.
pub struct SkinPaint<'a> {
    skin: &'a Skin,
    /// The solid's broad shape, which the facing is read from.
    form: &'a dyn Field,
    /// Edge of a voxel, m.
    voxel_size: f32,
    /// Depth past which every sample is core, m.
    deepest: f32,
}

impl<'a> SkinPaint<'a> {
    pub fn new(skin: &'a Skin, form: &'a dyn Field, voxel_size: f32) -> Self {
        let deepest = [&skin.top, &skin.side, &skin.under]
            .into_iter()
            .flat_map(|layers| layers.iter().map(|layer| layer.depth))
            .fold(0.0, f32::max);
        Self {
            skin,
            form,
            voxel_size,
            deepest,
        }
    }

    /// How far the boundaries at `p` are moved, in `-1..1` of the waver.
    fn waver_at(&self, p: Point3<f32>) -> f32 {
        if self.skin.waver <= 0.0 {
            return 0.0;
        }
        let f = 1.0 / WAVER_WAVELENGTH;
        fbm_perlin_3d(p.x * f, p.y * f, p.z * f, 2, 0.5, WAVER_SEED)
    }

    /// The layers under a surface leaning `up`, the line between the sides
    /// and the underside moved by `waver` m. The line under the tops is not
    /// moved: turf ends where the ground gets too steep to hold it.
    fn layers(&self, up: f32, waver: f32) -> &[MaterialLayer] {
        if up >= TOP_FROM {
            &self.skin.top
        } else if up + waver * FACING_WAVER_PER_METRE <= UNDER_FROM {
            &self.skin.under
        } else {
            &self.skin.side
        }
    }
}

impl Paint for SkinPaint<'_> {
    fn material(&self, p: Point3<f32>, distance: f32) -> VoxelMaterial {
        let waver = self.waver_at(p) * self.skin.waver;
        let depth = (-distance - self.voxel_size).max(0.0);
        if depth - waver.abs() >= self.deepest {
            return to_voxel_material(self.skin.core);
        }
        let up = gradient(self.form, p, GRADIENT_STEP).y;
        let layers = self.layers(up, waver);
        let share = if up >= TOP_FROM { TOP_WAVER_SHARE } else { 1.0 };
        let depth = (depth + waver * share).max(0.0);
        layers
            .iter()
            .find(|layer| depth < layer.depth)
            .map_or(to_voxel_material(self.skin.core), |layer| {
                to_voxel_material(layer.material)
            })
    }
}
