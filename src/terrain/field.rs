//! The contract every authored solid meets, and the rasteriser that turns one
//! into voxels.
//!
//! ```text
//!   route primitives (traversal/) ─┐
//!   massifs          (massif/)    ─┼─▶ Field ─┬─ rasterise(paint) ─▶ ChunkGrid
//!                                 ─┘          └─ excavate         ─▶ ChunkGrid
//! ```
//!
//! A solid is a signed-distance function in segment-local coordinates and
//! nothing else; what it is made of is a [`Paint`]'s business, and the voxel
//! lattice, the sub-voxel density encoding and the CSG write are the
//! rasteriser's. A new solid is therefore one distance function, and it cannot
//! get the encoding subtly wrong.

use nalgebra::{Point3, Vector3};

use crate::collision::AABB;

use super::chunk_grid::ChunkGrid;
use super::csg::{carve_with_sdf, encodes_solid, index_range, union_solid};
use super::voxel::VoxelMaterial;

/// A solid, as a signed-distance field in segment-local coordinates.
///
/// Two methods is the whole contract: [`bounds`](Self::bounds) says where to
/// look, [`distance`](Self::distance) says what is there.
pub trait Field: Send + Sync {
    /// Signed distance to the surface at a segment-local position: negative
    /// inside, positive outside, in metres.
    ///
    /// Need not be exact, but must not overstate the distance much near the
    /// surface: the density written from it is the distance in voxels, and a
    /// field that grows faster than the true distance puts its surface back on
    /// the lattice's steps.
    fn distance(&self, p: Point3<f32>) -> f32;

    /// Segment-local extent the solid can write within.
    ///
    /// Must be padded by at least one voxel beyond the surface on every side,
    /// or the partial-density shell that marching cubes interpolates through
    /// falls outside the iterated region and the surface snaps back to the
    /// lattice.
    fn bounds(&self, voxel_size: f32) -> AABB;
}

/// A borrowed solid is the same solid: lets a wrapper share the solid it
/// wraps with whatever else reads it.
impl<F: Field + ?Sized> Field for &F {
    fn distance(&self, p: Point3<f32>) -> f32 {
        (**self).distance(p)
    }

    fn bounds(&self, voxel_size: f32) -> AABB {
        (**self).bounds(voxel_size)
    }
}

/// What a solid is made of, sample by sample.
pub trait Paint {
    /// Material of the solid sample at `p`, `distance` inside the surface:
    /// negative, or a hair outside it on the surface itself.
    fn material(&self, p: Point3<f32>, distance: f32) -> VoxelMaterial;
}

/// One material throughout.
impl Paint for VoxelMaterial {
    fn material(&self, _: Point3<f32>, _: f32) -> VoxelMaterial {
        *self
    }
}

/// Outward direction of `field`'s surface nearest `p`: its gradient, by
/// central differences `h` apart. Zero where the field is flat.
pub fn gradient(field: &dyn Field, p: Point3<f32>, h: f32) -> Vector3<f32> {
    let along = |axis: Vector3<f32>| field.distance(p + axis * h) - field.distance(p - axis * h);
    let g = Vector3::new(
        along(Vector3::x()),
        along(Vector3::y()),
        along(Vector3::z()),
    );
    g.try_normalize(f32::EPSILON).unwrap_or_else(Vector3::zeros)
}

/// Add a solid to the grid.
///
/// Samples strictly **on the voxel lattice** (`i * voxel_size`). That is not
/// incidental: a chunk stores one voxel per lattice cell, so a sample taken
/// half a voxel off the lattice is evaluated at one position and stored at
/// another, and the sub-voxel offset the density encodes is wrong by exactly
/// that amount. On-lattice sampling is what makes a deck's surface land at its
/// authored height at any resolution.
pub fn rasterise(grid: &mut ChunkGrid, field: &dyn Field, paint: &dyn Paint, clip: &AABB) {
    let step = grid.voxel_size();
    for_each_lattice_point(field, clip, step, |p, distance| {
        let material = if encodes_solid(distance, step) {
            paint.material(p, distance)
        } else {
            VoxelMaterial::Air
        };
        union_solid(grid, p, distance, step, material);
    });
}

/// Remove a solid from the grid: the same field, subtracted.
pub fn excavate(grid: &mut ChunkGrid, field: &dyn Field, clip: &AABB) {
    let step = grid.voxel_size();
    for_each_lattice_point(field, clip, step, |p, distance| {
        carve_with_sdf(grid, p, distance, step);
    });
}

/// Walk the lattice points inside a field's clipped bounds, evaluating it at
/// each one.
fn for_each_lattice_point(
    field: &dyn Field,
    clip: &AABB,
    step: f32,
    mut visit: impl FnMut(Point3<f32>, f32),
) {
    let region = field.bounds(step);
    let (ix0, ix1) = index_range(
        region.min.x.max(clip.min.x),
        region.max.x.min(clip.max.x),
        step,
    );
    let (iy0, iy1) = index_range(
        region.min.y.max(clip.min.y),
        region.max.y.min(clip.max.y),
        step,
    );
    let (iz0, iz1) = index_range(
        region.min.z.max(clip.min.z),
        region.max.z.min(clip.max.z),
        step,
    );

    // Inclusive on both ends: the padding shell is exactly one voxel wide, so
    // dropping the far plane would drop the partial densities that put the
    // surface between lattice planes.
    for ix in ix0..=ix1 {
        for iy in iy0..=iy1 {
            for iz in iz0..=iz1 {
                let p = Point3::new(ix as f32 * step, iy as f32 * step, iz as f32 * step);
                visit(p, field.distance(p));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Everything below `top`.
    struct Below(f32);

    impl Field for Below {
        fn distance(&self, p: Point3<f32>) -> f32 {
            p.y - self.0
        }

        fn bounds(&self, voxel_size: f32) -> AABB {
            AABB::new(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(2.0, self.0 + voxel_size, 2.0),
            )
        }
    }

    /// A top on a lattice plane puts its sample on the surface itself, which
    /// the encoding moves inside: it must be painted, or the surface meshes
    /// with no material and draws black.
    #[test]
    fn a_sample_on_the_surface_is_painted() {
        let mut grid = ChunkGrid::new(0.5);
        let clip = AABB::new(Point3::new(-1.0, -1.0, -1.0), Point3::new(3.0, 12.0, 3.0));
        rasterise(&mut grid, &Below(10.0), &VoxelMaterial::Grass, &clip);
        let on_top = grid.get(Point3::new(1.0, 10.0, 1.0));
        assert!(on_top.density > 0.0);
        assert_eq!(on_top.material, VoxelMaterial::Grass);
    }
}
