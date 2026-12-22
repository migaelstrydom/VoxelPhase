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

use std::collections::BTreeMap;
use std::ops::RangeInclusive;

use nalgebra::{Point3, Vector3};

use crate::collision::AABB;

use super::chunk::ChunkCoord;
use super::chunk_grid::ChunkGrid;
use super::chunk_slot::ChunkSlot;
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
pub trait Paint: Sync {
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
    write_each_lattice_point(grid, field, clip, |chunk, p, distance| {
        let material = if encodes_solid(distance, step) {
            paint.material(p, distance)
        } else {
            VoxelMaterial::Air
        };
        union_solid(chunk, p, distance, step, material);
    });
}

/// Remove a solid from the grid: the same field, subtracted.
pub fn excavate(grid: &mut ChunkGrid, field: &dyn Field, clip: &AABB) {
    let step = grid.voxel_size();
    write_each_lattice_point(grid, field, clip, |chunk, p, distance| {
        carve_with_sdf(chunk, p, distance, step);
    });
}

/// Walk the lattice points inside a field's clipped bounds, evaluating it at
/// each one and handing it to `write` with the chunk that stores it. Chunks
/// are walked in parallel.
fn write_each_lattice_point(
    grid: &mut ChunkGrid,
    field: &dyn Field,
    clip: &AABB,
    write: impl Fn(&mut ChunkSlot, Point3<f32>, f32) + Sync,
) {
    let step = grid.voxel_size();
    let region = field.bounds(step);
    let spans = [0, 1, 2].map(|axis| {
        let (first, last) = index_range(
            region.min[axis].max(clip.min[axis]),
            region.max[axis].min(clip.max[axis]),
            step,
        );
        spans_by_chunk(grid, first, last)
    });
    let coords: Vec<ChunkCoord> = spans[0]
        .keys()
        .flat_map(|&x| spans[1].keys().map(move |&y| (x, y)))
        .flat_map(|(x, y)| spans[2].keys().map(move |&z| ChunkCoord::new(x, y, z)))
        .collect();

    grid.edit_chunks(&coords, |chunk| {
        let ChunkCoord { x, y, z } = chunk.coord();
        for ix in spans[0][&x].clone() {
            for iy in spans[1][&y].clone() {
                for iz in spans[2][&z].clone() {
                    let p = Point3::new(ix as f32 * step, iy as f32 * step, iz as f32 * step);
                    write(chunk, p, field.distance(p));
                }
            }
        }
    });
}

/// The lattice indices `first..=last` along one axis, split by the chunk that
/// stores each, keyed by its coordinate on that axis.
///
/// Inclusive on both ends: the padding shell is exactly one voxel wide, so
/// dropping the far plane would drop the partial densities that put the
/// surface between lattice planes.
fn spans_by_chunk(grid: &ChunkGrid, first: i32, last: i32) -> BTreeMap<i32, RangeInclusive<i32>> {
    let mut spans: BTreeMap<i32, RangeInclusive<i32>> = BTreeMap::new();
    for index in first..=last {
        // The grid splits every axis alike, so any one of them will do.
        let along = index as f32 * grid.voxel_size();
        let chunk = grid.coord_at(Point3::new(along, 0.0, 0.0)).x;
        spans
            .entry(chunk)
            .and_modify(|span| *span = *span.start()..=index)
            .or_insert(index..=index);
    }
    spans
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

    /// A ball, by centre and radius.
    struct Ball(Point3<f32>, f32);

    impl Field for Ball {
        fn distance(&self, p: Point3<f32>) -> f32 {
            (p - self.0).norm() - self.1
        }

        fn bounds(&self, voxel_size: f32) -> AABB {
            let reach = Vector3::repeat(self.1 + voxel_size);
            AABB::new(self.0 - reach, self.0 + reach)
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

    /// Chunks are filled apart, so a solid across the join of eight must come
    /// out sample for sample as its distance says, and so must a hole in it.
    #[test]
    fn a_solid_across_chunks_is_whole() {
        let ball = |radius: f32| Ball(Point3::new(0.3, 0.2, 0.1), radius);
        let step = 0.5;
        let mut grid = ChunkGrid::new(step);
        let clip = AABB::new(Point3::new(-9.0, -9.0, -9.0), Point3::new(9.0, 9.0, 9.0));
        rasterise(&mut grid, &ball(6.0), &VoxelMaterial::Rock, &clip);
        excavate(&mut grid, &ball(3.0), &clip);
        assert_eq!(grid.chunk_count(), 8);
        for ix in -16..=16 {
            for iy in -16..=16 {
                for iz in -16..=16 {
                    let p = Point3::new(ix as f32, iy as f32, iz as f32) * step;
                    let solid = ball(6.0).distance(p) < 0.0 && ball(3.0).distance(p) > 0.0;
                    let near = |r: f32| ball(r).distance(p).abs() < 0.05;
                    if !near(6.0) && !near(3.0) {
                        assert_eq!(grid.get(p).density > 0.0, solid, "at {p:?}");
                    }
                }
            }
        }
    }
}
