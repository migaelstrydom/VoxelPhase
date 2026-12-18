//! A hull's faces that lie in one plane, made one face.
//!
//! Whatever builds a hull from a mesh or a point cloud tends to hand over a
//! flat side as several triangles. Everything that reads a hull's faces takes
//! each to be the whole of its plane: the hull–hull narrowphase picks the face
//! best facing the other hull and clips against its sides, so a flat side cut
//! into triangles has it clip against whichever triangle floating point
//! favours, and lose the contact wherever the other hull lies over the rest.
//! [`ConvexHull::new`](super::convex_hull::ConvexHull::new) refuses such a
//! hull ([`coplanar_neighbours`]); whatever makes one merges its faces first
//! ([`merge_coplanar`]).
//!
//! ```text
//!   ┌───────┐        ┌───────┐
//!   │ ╲   B │        │       │
//!   │   ╲   │  ──▶   │   B   │   one face, its outline the triangles'
//!   │ A   ╲ │        │       │   edges that no other of them shares
//!   └───────┘        └───────┘
//! ```

use std::collections::hash_map::Entry;

use nalgebra::Vector3;
use rustc_hash::{FxHashMap, FxHashSet};
use smallvec::SmallVec;

use super::convex_hull::HullFace;

/// Cosine of the most a face may turn from the first face of its plane and
/// still be taken to lie in it: 0.25°.
///
/// The triangles of one flat side of a fitted hull meet at a tenth of a
/// degree at most, from rounding in their normals; real folds in a hull
/// fitted to rock start at half a degree.
const COPLANAR_COS: f32 = 0.999_990_5;

/// Cosine of the most two neighbouring faces may turn from each other and
/// be refused as lying in one plane: 0.2°.
///
/// Short of [`COPLANAR_COS`], so that rounding in how a merged face's normal
/// is found again cannot make a pair that was not merged look like one that
/// should have been.
const REFUSED_COS: f32 = 0.999_993_9;

/// `faces`, wound outward with their normals set, with each run of
/// neighbouring faces that lie in one plane made one face, until no two
/// neighbours do.
///
/// A run is grown from its first face, by index, across shared edges, to
/// every neighbour within [`COPLANAR_COS`] of that first face, so that a
/// gently curved surface cannot creep into one face a little at a time. A
/// run whose outline is not one loop is left as it was given, and
/// [`coplanar_neighbours`] may say it still lies in one plane.
pub fn merge_coplanar(vertices: &[Vector3<f32>], mut faces: Vec<HullFace>) -> Vec<HullFace> {
    loop {
        let runs = coplanar_runs(&faces);
        if runs.len() == faces.len() {
            return faces;
        }
        let merged = merge_runs(vertices, &faces, &runs);
        if merged.len() == faces.len() {
            return merged;
        }
        faces = merged;
    }
}

/// Whether any two faces that share an edge lie in one plane: within
/// [`REFUSED_COS`] of each other. Each face is its corners and its outward
/// normal; which way round its corners are given does not matter.
pub fn coplanar_neighbours<'a>(faces: impl IntoIterator<Item = (&'a [u16], Vector3<f32>)>) -> bool {
    let mut first_across: FxHashMap<(u16, u16), Vector3<f32>> = FxHashMap::default();
    for (corners, normal) in faces {
        for k in 0..corners.len() {
            let (a, b) = (corners[k], corners[(k + 1) % corners.len()]);
            match first_across.entry((a.min(b), a.max(b))) {
                Entry::Occupied(other) => {
                    if other.get().dot(&normal) >= REFUSED_COS {
                        return true;
                    }
                }
                Entry::Vacant(slot) => {
                    slot.insert(normal);
                }
            }
        }
    }
    false
}

/// Each run of `faces` made one face, where its outline is one loop.
fn merge_runs(vertices: &[Vector3<f32>], faces: &[HullFace], runs: &[Vec<usize>]) -> Vec<HullFace> {
    runs.iter()
        .flat_map(|run| match run.as_slice() {
            [single] => vec![faces[*single].clone()],
            _ => match outline(faces, run) {
                Some(vertex_indices) => vec![HullFace {
                    vertex_indices,
                    normal: run_normal(vertices, faces, run),
                }],
                None => run.iter().map(|&f| faces[f].clone()).collect(),
            },
        })
        .collect()
}

/// The faces in runs that lie in one plane, each run by its faces' indices,
/// in order of their first face.
fn coplanar_runs(faces: &[HullFace]) -> Vec<Vec<usize>> {
    let holder: FxHashMap<(u16, u16), usize> = faces
        .iter()
        .enumerate()
        .flat_map(|(f, face)| sides(face).map(move |side| (side, f)))
        .collect();

    let mut run_of = vec![None; faces.len()];
    let mut runs = Vec::new();
    for first in 0..faces.len() {
        if run_of[first].is_some() {
            continue;
        }
        run_of[first] = Some(runs.len());
        let mut run = vec![first];
        let mut next = 0;
        while let Some(&face) = run.get(next) {
            next += 1;
            for (a, b) in sides(&faces[face]) {
                let Some(&across) = holder.get(&(b, a)) else {
                    continue;
                };
                if run_of[across].is_none()
                    && faces[across].normal.dot(&faces[first].normal) >= COPLANAR_COS
                {
                    run_of[across] = Some(runs.len());
                    run.push(across);
                }
            }
        }
        runs.push(run);
    }
    runs
}

/// The outline of a run of faces, wound as they are: the sides that no other
/// face of the run runs along the other way, chained into one loop from its
/// lowest corner. `None` if they do not make exactly one loop.
fn outline(faces: &[HullFace], run: &[usize]) -> Option<SmallVec<[u16; 6]>> {
    let inner: FxHashSet<(u16, u16)> = run.iter().flat_map(|&f| sides(&faces[f])).collect();
    let mut after: FxHashMap<u16, u16> = FxHashMap::default();
    for (a, b) in run.iter().flat_map(|&f| sides(&faces[f])) {
        if !inner.contains(&(b, a)) && after.insert(a, b).is_some() {
            return None;
        }
    }
    let start = *after.keys().min()?;
    let mut corners = SmallVec::from_slice(&[start]);
    let mut at = *after.get(&start)?;
    while at != start {
        if corners.len() == after.len() {
            return None;
        }
        corners.push(at);
        at = *after.get(&at)?;
    }
    (corners.len() == after.len()).then_some(corners)
}

/// The normal of a run of faces: their areas' directions, summed.
fn run_normal(vertices: &[Vector3<f32>], faces: &[HullFace], run: &[usize]) -> Vector3<f32> {
    let area: Vector3<f32> = run
        .iter()
        .map(|&f| {
            let corners = &faces[f].vertex_indices;
            let first = vertices[corners[0] as usize];
            corners
                .windows(2)
                .skip(1)
                .fold(Vector3::zeros(), |sum, pair| {
                    sum + (vertices[pair[0] as usize] - first)
                        .cross(&(vertices[pair[1] as usize] - first))
                })
        })
        .sum();
    area.try_normalize(0.0).unwrap_or(faces[run[0]].normal)
}

/// A face's sides, each from a corner to the next as the face is wound.
fn sides(face: &HullFace) -> impl Iterator<Item = (u16, u16)> + '_ {
    let corners = &face.vertex_indices;
    (0..corners.len()).map(move |k| (corners[k], corners[(k + 1) % corners.len()]))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A unit square in the plane z = 0, cut along its diagonal, and a third
    /// triangle folded `fold` radians down off its far side.
    fn square_and_flap(fold: f32) -> (Vec<Vector3<f32>>, Vec<HullFace>) {
        let vertices = vec![
            Vector3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(1.0, 1.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(2.0, 0.5, -fold.sin()),
        ];
        let face = |corners: &[u16]| {
            let [a, b, c] = [0, 1, 2].map(|k| vertices[corners[k] as usize]);
            HullFace {
                vertex_indices: SmallVec::from_slice(corners),
                normal: (b - a).cross(&(c - a)).normalize(),
            }
        };
        let faces = vec![face(&[0, 1, 2]), face(&[0, 2, 3]), face(&[2, 1, 4])];
        (vertices, faces)
    }

    #[test]
    fn two_triangles_of_one_square_become_the_square() {
        let (vertices, faces) = square_and_flap(0.5);
        let merged = merge_coplanar(&vertices, faces);
        assert_eq!(merged.len(), 2);
        assert_eq!(merged[0].vertex_indices.as_slice(), &[0, 1, 2, 3]);
        assert!((merged[0].normal - Vector3::z()).norm() < 1e-6);
        assert_eq!(merged[1].vertex_indices.as_slice(), &[2, 1, 4]);
    }

    #[test]
    fn a_fold_of_half_a_degree_is_kept() {
        let (vertices, faces) = square_and_flap(0.5f32.to_radians());
        let flap = faces[2].clone();
        let merged = merge_coplanar(&vertices, faces);
        assert_eq!(merged.len(), 2);
        assert_eq!(merged[1].vertex_indices, flap.vertex_indices);
    }

    #[test]
    fn a_fold_of_a_tenth_of_a_degree_is_flattened() {
        let (vertices, faces) = square_and_flap(0.1f32.to_radians());
        let merged = merge_coplanar(&vertices, faces);
        assert_eq!(merged.len(), 1);
        assert_eq!(merged[0].vertex_indices.as_slice(), &[0, 1, 4, 2, 3]);
    }

    #[test]
    fn neighbours_in_one_plane_are_found_until_merged() {
        let (vertices, faces) = square_and_flap(0.5f32.to_radians());
        let of = |faces: &[HullFace]| {
            coplanar_neighbours(
                faces
                    .iter()
                    .map(|f| (f.vertex_indices.as_slice(), f.normal)),
            )
        };
        assert!(of(&faces));
        assert!(!of(&merge_coplanar(&vertices, faces)));
    }
}
