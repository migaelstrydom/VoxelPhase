//! Dealing a mesh's triangles out among pieces, for breaking a thin skin
//! (a shell, a bubble of glass) along no cut of its own: each triangle goes
//! whole to the piece whose seed its middle lies nearest.
//!
//! ```text
//!   primitives ──centres──▶ each triangle's middle
//!        │                      │ spread: seeds far apart
//!        ▼                      ▼
//!   the triangles nearest each seed ──gathered──▶ a piece's primitives
//! ```

use nalgebra::Vector3;

use super::mesh::Mesh;
use super::parts::MeshPrimitive;

/// The middle of each triangle of `primitives`, with the primitive and the
/// triangle it is.
pub fn centres(primitives: &[MeshPrimitive]) -> Vec<(usize, usize, Vector3<f32>)> {
    primitives
        .iter()
        .enumerate()
        .flat_map(|(p, primitive)| {
            primitive
                .indices
                .chunks_exact(3)
                .enumerate()
                .map(move |(t, corners)| {
                    let centre = corners
                        .iter()
                        .map(|&i| primitive.vertices[i as usize].pos)
                        .sum::<Vector3<f32>>()
                        / 3.0;
                    (p, t, centre)
                })
        })
        .collect()
}

/// `count` seeds to deal `triangles` among: the first triangle's middle,
/// and then each the middle farthest from those already chosen.
pub fn spread(triangles: &[(usize, usize, Vector3<f32>)], count: usize) -> Vec<Vector3<f32>> {
    let mut distance = vec![f32::MAX; triangles.len()];
    let mut seeds = Vec::new();
    let mut seed = triangles[0].2;
    for _ in 0..count.min(triangles.len()) {
        seeds.push(seed);
        for ((_, _, centre), far) in triangles.iter().zip(&mut distance) {
            *far = far.min((centre - seed).norm_squared());
        }
        let farthest = distance
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1));
        seed = triangles[farthest.map_or(0, |(at, _)| at)].2;
    }
    seeds
}

/// The triangles `mine` of `primitives` (each a primitive and a triangle in
/// it), as primitives of their own; `None` for none.
pub fn gathered(
    primitives: &[MeshPrimitive],
    mine: impl Iterator<Item = (usize, usize)>,
) -> Option<Vec<MeshPrimitive>> {
    let mut pieces: Vec<MeshPrimitive> = primitives
        .iter()
        .map(|primitive| MeshPrimitive::new(Mesh::default(), primitive.material))
        .collect();
    let mut renumbered: Vec<Vec<u32>> = primitives
        .iter()
        .map(|p| vec![u32::MAX; p.vertices.len()])
        .collect();
    for (p, t) in mine {
        for &corner in &primitives[p].indices[3 * t..3 * t + 3] {
            let slot = &mut renumbered[p][corner as usize];
            if *slot == u32::MAX {
                *slot = pieces[p].vertices.len() as u32;
                pieces[p]
                    .vertices
                    .push(primitives[p].vertices[corner as usize]);
            }
            pieces[p].indices.push(*slot);
        }
    }
    pieces.retain(|piece| !piece.indices.is_empty());
    (!pieces.is_empty()).then_some(pieces)
}

/// The triangles of `primitives` dealt out among `count` pieces spread
/// across them: each piece's primitives, in the materials of `primitives`
/// that it has triangles in. Fewer pieces than `count` for a mesh of fewer
/// triangles.
pub fn shattered(primitives: &[MeshPrimitive], count: usize) -> Vec<Vec<MeshPrimitive>> {
    let triangles = centres(primitives);
    if triangles.is_empty() {
        return Vec::new();
    }
    let seeds = spread(&triangles, count);
    let nearest = |centre: Vector3<f32>| {
        (0..seeds.len())
            .min_by(|a, b| {
                (centre - seeds[*a])
                    .norm_squared()
                    .total_cmp(&(centre - seeds[*b]).norm_squared())
            })
            .unwrap_or(0)
    };
    let dealt: Vec<(usize, usize, usize)> = triangles
        .iter()
        .map(|&(p, t, centre)| (p, t, nearest(centre)))
        .collect();
    (0..seeds.len())
        .filter_map(|piece| {
            gathered(
                primitives,
                dealt
                    .iter()
                    .filter(|(_, _, dealt)| *dealt == piece)
                    .map(|&(p, t, _)| (p, t)),
            )
        })
        .collect()
}
