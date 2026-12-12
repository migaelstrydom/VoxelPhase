//! `Massif`: solids melted together, hollows carved out of them.

use nalgebra::Point3;

use crate::collision::AABB;
use crate::utils::math::smoothstep;
use crate::utils::sdf::{smooth_min, smooth_subtract};

use super::super::field::Field;

/// Depth under the lowest rim over which the blend widens to `fuse`, m.
pub const FUSE_DEPTH: f32 = 3.0;

/// Ground modelled as clay is: masses pressed together, the seams between
/// them filled, and hollows cut out with rounded rims.
///
/// The masses' fillet is `blend` wide down to the lowest of their rims and
/// widens to `fuse` [`FUSE_DEPTH`] under it, so bellies can melt into one
/// underside while the tops keep their seams tight.
///
/// ```text
///   masses ──smooth union (blend → fuse)──▶ one solid ──smooth subtract (blend)──▶ massif
///                                                 ▲
///   hollows ──────────────────────────────────────┘
/// ```
///
/// Every mass is unioned before any hollow is carved, so a hollow always
/// stays open, whatever order the parts were listed in. A mass is any
/// [`Field`]; so is a hollow, as the shape of the air it leaves.
pub struct Massif {
    /// Solids melted together.
    masses: Vec<Part>,
    /// Air cut out of them.
    hollows: Vec<Part>,
    /// Width of the fillet where two masses meet, and of the rounding round a
    /// hollow's rim, m.
    blend: f32,
    /// Width of the fillet between bellies, m, no narrower than `blend`.
    fuse: f32,
    /// Height under which the fillet starts widening to `fuse`, m.
    fuse_from: f32,
}

/// One part, with the box outside which it is not evaluated.
struct Part {
    field: Box<dyn Field>,
    /// The part's bounds at no padding.
    bounds: AABB,
}

impl Part {
    fn new(field: Box<dyn Field>) -> Self {
        let bounds = field.bounds(0.0);
        Self { field, bounds }
    }

    /// The part's distance at `p`, or a lower bound for it, its box's, where
    /// that is past `farthest`: far enough that the part cannot matter.
    fn distance_within(&self, p: Point3<f32>, farthest: f32) -> f32 {
        let outside = box_distance(&self.bounds, p);
        if outside > farthest {
            outside
        } else {
            self.field.distance(p)
        }
    }
}

impl Massif {
    /// A massif of `masses` less `hollows`, or `None` with no mass. The
    /// bellies start fusing under `fuse_from`, the lowest rim.
    pub fn new(
        masses: Vec<Box<dyn Field>>,
        hollows: Vec<Box<dyn Field>>,
        blend: f32,
        fuse: f32,
        fuse_from: f32,
    ) -> Option<Self> {
        if masses.is_empty() {
            return None;
        }
        let blend = blend.max(0.0);
        Some(Self {
            masses: masses.into_iter().map(Part::new).collect(),
            hollows: hollows.into_iter().map(Part::new).collect(),
            blend,
            fuse: fuse.max(blend),
            fuse_from,
        })
    }

    /// Width of the masses' fillet at height `y`.
    fn blend_at(&self, y: f32) -> f32 {
        let t = smoothstep(0.0, FUSE_DEPTH, self.fuse_from - y);
        self.blend + (self.fuse - self.blend) * t
    }
}

impl Field for Massif {
    fn distance(&self, p: Point3<f32>) -> f32 {
        let mut d = f32::INFINITY;
        let blend = self.blend_at(p.y);
        for mass in &self.masses {
            d = smooth_min(d, mass.distance_within(p, d + blend), blend);
        }
        for hollow in &self.hollows {
            // A cut matters only where it reaches within a blend of the solid.
            d = smooth_subtract(d, hollow.distance_within(p, self.blend - d), self.blend);
        }
        d
    }

    fn bounds(&self, voxel_size: f32) -> AABB {
        // A fillet fills the seam; it never reaches past the parts' boxes by
        // more than a quarter of its width.
        let pad = self.fuse * 0.25 + voxel_size;
        let mut min = Point3::from([f32::INFINITY; 3]);
        let mut max = Point3::from([f32::NEG_INFINITY; 3]);
        for mass in &self.masses {
            let b = mass.field.bounds(voxel_size);
            min = min.inf(&b.min);
            max = max.sup(&b.max);
        }
        AABB::new(min.map(|v| v - pad), max.map(|v| v + pad))
    }
}

/// Distance from `p` to `bounds`, zero inside it.
fn box_distance(bounds: &AABB, p: Point3<f32>) -> f32 {
    let below = bounds.min - p;
    let above = p - bounds.max;
    below.sup(&above).map(|v| v.max(0.0)).norm()
}
