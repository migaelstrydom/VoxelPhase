//! Triangles as corners of a shared list.

use nalgebra::Point3;
use rustc_hash::FxHashMap;

/// The triangles `indices` names among `vertices`, and only the corners they
/// use, in the order they first use them.
pub(super) fn compacted(
    vertices: &[Point3<f32>],
    indices: &[[u32; 3]],
) -> (Vec<Point3<f32>>, Vec<[u32; 3]>) {
    let mut renumbered: FxHashMap<u32, u32> = FxHashMap::default();
    let mut kept = Vec::new();
    let indices = indices
        .iter()
        .map(|corners| {
            corners.map(|c| {
                *renumbered.entry(c).or_insert_with(|| {
                    kept.push(vertices[c as usize]);
                    kept.len() as u32 - 1
                })
            })
        })
        .collect();
    (kept, indices)
}
