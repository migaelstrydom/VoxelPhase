//! Strokes sorted by where they lie, so a fragment tests only the few near
//! it rather than every stain in the world.
//!
//! ```text
//!   world xz ──floor(/CELL)──▶ cell (cx, cz) ──hash──▶ bucket ──▶ [start, count]
//!                                                                    │
//!                                       indices[start .. start+count] ┘──▶ strokes
//! ```
//!
//! The cells are hashed into a fixed table, so the table covers any level
//! at a fixed size; cells that collide only cost each other a few tests.
//! `shader/stain.glsl` computes the same bucket from a fragment's position
//! and must stay in step with [`bucket_of`].

use nalgebra::Point3;

use super::stroke::Stroke;

/// Side of a cell, m.
pub const STAIN_CELL: f32 = 2.0;

/// Buckets in the table. A power of two, so the shader masks rather than
/// divides.
pub const STAIN_BUCKETS: usize = 4096;

/// The most strokes a bucket lists. Past it the oldest are left out, which
/// bounds what any fragment can cost.
pub const BUCKET_CAPACITY: usize = 32;

/// The most entries all buckets list together.
pub const STAIN_MAX_INDICES: usize = 32768;

/// Each bucket's run in [`StainBins::indices`], and the runs themselves.
#[derive(Debug, Clone)]
pub struct StainBins {
    /// Per bucket, the start of its run and its length.
    pub buckets: Vec<[u32; 2]>,
    /// Stroke indices, in the order [`StainBins::build`] was given them.
    pub indices: Vec<u32>,
}

/// The cell a point lies in.
pub fn cell_of(x: f32, z: f32) -> (i32, i32) {
    (
        (x / STAIN_CELL).floor() as i32,
        (z / STAIN_CELL).floor() as i32,
    )
}

/// The bucket a cell hashes to. Mirrored in `shader/stain.glsl`.
pub fn bucket_of(cx: i32, cz: i32) -> usize {
    let h = (cx as u32).wrapping_mul(73_856_093) ^ (cz as u32).wrapping_mul(19_349_663);
    (h as usize) & (STAIN_BUCKETS - 1)
}

impl StainBins {
    /// Sort `strokes` into buckets. Index `i` is the `i`th stroke given;
    /// later strokes win a full bucket over earlier ones, so the newest
    /// marks are the ones drawn.
    pub fn build<'a>(
        strokes: impl DoubleEndedIterator<Item = &'a Stroke> + ExactSizeIterator,
    ) -> Self {
        let mut lists: Vec<Vec<u32>> = vec![Vec::new(); STAIN_BUCKETS];
        let mut total = 0usize;
        let mut touched: Vec<usize> = Vec::new();

        for (i, stroke) in strokes.enumerate().rev() {
            let reach = stroke.reach();
            let lo = lowest(&stroke.start, &stroke.end, reach);
            let hi = highest(&stroke.start, &stroke.end, reach);
            let (x0, z0) = cell_of(lo.0, lo.1);
            let (x1, z1) = cell_of(hi.0, hi.1);
            touched.clear();
            for cx in x0..=x1 {
                for cz in z0..=z1 {
                    let bucket = bucket_of(cx, cz);
                    if !touched.contains(&bucket) {
                        touched.push(bucket);
                    }
                }
            }
            for &bucket in &touched {
                let list = &mut lists[bucket];
                if list.len() < BUCKET_CAPACITY && total < STAIN_MAX_INDICES {
                    list.push(i as u32);
                    total += 1;
                }
            }
        }

        let mut buckets = Vec::with_capacity(STAIN_BUCKETS);
        let mut indices = Vec::with_capacity(total);
        for list in &mut lists {
            list.reverse();
            buckets.push([indices.len() as u32, list.len() as u32]);
            indices.extend_from_slice(list);
        }
        Self { buckets, indices }
    }

    /// The strokes listed where a point lies.
    pub fn at(&self, point: Point3<f32>) -> &[u32] {
        let (cx, cz) = cell_of(point.x, point.z);
        let [start, len] = self.buckets[bucket_of(cx, cz)];
        &self.indices[start as usize..(start + len) as usize]
    }
}

fn lowest(a: &Point3<f32>, b: &Point3<f32>, reach: f32) -> (f32, f32) {
    (a.x.min(b.x) - reach, a.z.min(b.z) - reach)
}

fn highest(a: &Point3<f32>, b: &Point3<f32>, reach: f32) -> (f32, f32) {
    (a.x.max(b.x) + reach, a.z.max(b.z) + reach)
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector3;

    use super::*;
    use crate::stains::StainKind;

    fn dab(x: f32, z: f32, radius: f32) -> Stroke {
        Stroke::dab(
            Point3::new(x, 0.0, z),
            Vector3::y_axis(),
            radius,
            StainKind::Cherry,
            0.0,
        )
    }

    #[test]
    fn a_stroke_is_listed_everywhere_it_reaches() {
        // Across a cell corner, so it lands in four cells.
        let strokes = [dab(STAIN_CELL, STAIN_CELL, 0.5)];
        let bins = StainBins::build(strokes.iter());
        for (dx, dz) in [(-0.3, -0.3), (0.3, -0.3), (-0.3, 0.3), (0.3, 0.3)] {
            let p = Point3::new(STAIN_CELL + dx, 0.0, STAIN_CELL + dz);
            assert_eq!(bins.at(p), &[0]);
        }
    }

    #[test]
    fn a_stroke_is_not_listed_far_away() {
        let strokes = [dab(0.5, 0.5, 0.3)];
        let bins = StainBins::build(strokes.iter());
        assert!(bins.at(Point3::new(40.5, 0.0, 0.5)).is_empty());
    }

    #[test]
    fn a_full_bucket_keeps_the_newest() {
        let strokes: Vec<_> = (0..BUCKET_CAPACITY + 5)
            .map(|_| dab(1.0, 1.0, 0.2))
            .collect();
        let bins = StainBins::build(strokes.iter());
        let listed = bins.at(Point3::new(1.0, 0.0, 1.0));
        assert_eq!(listed.len(), BUCKET_CAPACITY);
        assert_eq!(*listed.last().unwrap() as usize, strokes.len() - 1);
        assert_eq!(listed[0], 5, "the five oldest were left out");
    }

    #[test]
    fn negative_cells_hash_like_positive_ones() {
        let strokes = [dab(-10.0, -7.0, 0.3)];
        let bins = StainBins::build(strokes.iter());
        assert_eq!(bins.at(Point3::new(-10.0, 0.0, -7.0)), &[0]);
    }
}
