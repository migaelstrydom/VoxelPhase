//! A coarser level's normals put right where the surface they shade is gone.
//!
//! ```text
//!   finest:   ▔▔▔╲        a rounded edge, whose normals turn
//!                 ▏
//!   coarser:  ▔▔▔▔│       simplified away: the corner left keeps one that
//!                 │       leans half way, and shades both faces as if round
//!
//!   each corner of a triangle leaning from its facing ──▶ the finest surface
//!   under the triangle near that corner ──▶ do they shade alike?
//!                            no ──▶ the corner takes the normal found there
//! ```
//!
//! A round thing in few triangles leans too, but its finest surface leans the
//! same way there, so it stays smooth.

use nalgebra::Vector3;
use rayon::prelude::*;

use crate::model::Mesh;
use crate::rendering::vertex::Vertex;
use crate::shape::measure::MeasuredAgainst;

/// The least cosine between a corner's normal and its triangle's facing for
/// the corner to be let be: 20 degrees.
const UPRIGHT: f32 = 0.94;

/// The least cosine between how a triangle shades near a corner and how the
/// finest does there for the two to be alike: 15 degrees.
const ALIKE: f32 = 0.966;

/// The least cosine between the normals taken at one vertex for them to be
/// made one, so that a face of several triangles shades as one: 25 degrees.
const ONE_FACE: f32 = 0.906;

/// The least cosine between a triangle's facing and the finest's normal for
/// what was found to be the surface it stands for, and not one behind it.
const SAME_SIDE: f32 = 0.2;

/// Where a triangle is compared near its first corner, as shares of its
/// three.
const NEAR_CORNER: [[f32; 3]; 3] = [[0.7, 0.15, 0.15], [0.5, 0.35, 0.15], [0.5, 0.15, 0.35]];

/// `mesh`, which stands for `finest`, shaded as `finest` is.
pub(super) fn shaded_as(mut mesh: Mesh, finest: &Mesh, measured: &MeasuredAgainst) -> Mesh {
    // Each corner that takes another normal: its vertex, where it is among
    // the indices, and the normal.
    let mut taken: Vec<(u32, usize, Vector3<f32>)> = mesh
        .indices
        .par_chunks_exact(3)
        .enumerate()
        .flat_map_iter(|(triangle, t)| {
            let corners = [0, 1, 2].map(|i| &mesh.vertices[t[i] as usize]);
            let normals = normals_found(corners, finest, measured);
            let t = [t[0], t[1], t[2]];
            (0..3).filter_map(move |i| Some((t[i], triangle * 3 + i, normals[i]?)))
        })
        .collect();
    taken.sort_by_key(|&(vertex, corner, _)| (vertex, corner));
    for of_vertex in taken.chunk_by(|a, b| a.0 == b.0) {
        let mut faces: Vec<(Vector3<f32>, Vec<usize>)> = Vec::new();
        for &(_, corner, normal) in of_vertex {
            let face = faces
                .iter_mut()
                .find(|(sum, _)| sum.normalize().dot(&normal) >= ONE_FACE);
            match face {
                Some((sum, corners)) => {
                    *sum += normal;
                    corners.push(corner);
                }
                None => faces.push((normal, vec![corner])),
            }
        }
        for (sum, corners) in faces {
            let mut vertex = mesh.vertices[of_vertex[0].0 as usize];
            vertex.normal = sum.normalize();
            let index = mesh.vertices.len() as u32;
            mesh.vertices.push(vertex);
            for corner in corners {
                mesh.indices[corner] = index;
            }
        }
    }
    used(mesh)
}

/// The normal each corner of a triangle takes from `finest`, if it shades
/// unlike it there.
fn normals_found(
    corners: [&Vertex; 3],
    finest: &Mesh,
    measured: &MeasuredAgainst,
) -> [Option<Vector3<f32>>; 3] {
    let across = (corners[1].pos - corners[0].pos).cross(&(corners[2].pos - corners[0].pos));
    let Some(facing) = across.try_normalize(1e-12) else {
        return [None; 3];
    };
    [0, 1, 2].map(|first| {
        if corners[first].normal.dot(&facing) >= UPRIGHT {
            return None;
        }
        let ring = [0, 1, 2].map(|i| corners[(first + i) % 3]);
        let (mut shaded, mut stands_for) = (Vector3::zeros(), Vector3::zeros());
        for shares in NEAR_CORNER {
            let mix =
                |of: [Vector3<f32>; 3]| of[0] * shares[0] + of[1] * shares[1] + of[2] * shares[2];
            let normal = finest_normal(finest, measured, mix(ring.map(|v| v.pos)));
            if normal.dot(&facing) < SAME_SIDE {
                continue;
            }
            shaded += mix(ring.map(|v| v.normal));
            stands_for += normal;
            // Alike at the first look, it is not looked at again.
            if alike(shaded, stands_for) {
                return None;
            }
        }
        stands_for.try_normalize(1e-6)
    })
}

/// Whether surfaces of normals `a` and `b`, of any length, shade alike.
fn alike(a: Vector3<f32>, b: Vector3<f32>) -> bool {
    a.dot(&b) >= ALIKE * a.norm() * b.norm()
}

/// The normal `finest` shades with at the nearest of it to `point`.
fn finest_normal(finest: &Mesh, measured: &MeasuredAgainst, point: Vector3<f32>) -> Vector3<f32> {
    let Some((triangle, at)) = measured.nearest(point) else {
        return Vector3::zeros();
    };
    let [a, b, c] = [0, 1, 2].map(|i| &finest.vertices[finest.indices[triangle * 3 + i] as usize]);
    let area = |p: Vector3<f32>, q: Vector3<f32>| (p - at).cross(&(q - at)).norm();
    let mixed = a.normal * area(b.pos, c.pos)
        + b.normal * area(c.pos, a.pos)
        + c.normal * area(a.pos, b.pos);
    mixed.try_normalize(1e-20).unwrap_or(a.normal)
}

/// `mesh` without the vertices no triangle has.
fn used(mesh: Mesh) -> Mesh {
    let mut kept = vec![u32::MAX; mesh.vertices.len()];
    let mut vertices = Vec::with_capacity(mesh.vertices.len());
    let indices = mesh
        .indices
        .iter()
        .map(|&i| {
            if kept[i as usize] == u32::MAX {
                kept[i as usize] = vertices.len() as u32;
                vertices.push(mesh.vertices[i as usize]);
            }
            kept[i as usize]
        })
        .collect();
    Mesh::new(vertices, indices)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sculpture::{Part, Sculpture, Slot};
    use crate::shape::{Capsule, RoundedBox, Shape};

    /// A box whose rounding is simplified away shades each face flat.
    #[test]
    fn a_box_whose_rounding_is_gone_shades_flat() {
        let rounded = RoundedBox::new(Vector3::repeat(0.5), 0.04);
        let part = Part::new().shape(rounded, Slot(0));
        let sculpted = Sculpture::new().part(part).sculpt();
        let (_, _, mesh) = sculpted.meshes_at(sculpted.levels() - 1).next().unwrap();
        for t in mesh.indices.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[t[i] as usize]);
            let facing = (b.pos - a.pos).cross(&(c.pos - a.pos)).normalize();
            let shaded = (a.normal + b.normal + c.normal).normalize();
            assert!(shaded.dot(&facing) > 0.95, "{shaded:?} on {facing:?}");
        }
    }

    /// A round thing in few triangles leans from every one of them, and is
    /// let be.
    #[test]
    fn a_round_thing_in_few_triangles_still_shades_round() {
        let finest = Capsule::new(0.8, 0.5, 64, 24).mesh();
        let few = Capsule::new(0.8, 0.5, 7, 3).mesh();
        let shaded = shaded_as(few.clone(), &finest, &MeasuredAgainst::new(&finest));
        let normals = |mesh: &Mesh| -> Vec<Vector3<f32>> {
            let corners = mesh.indices.iter();
            corners.map(|&i| mesh.vertices[i as usize].normal).collect()
        };
        for (was, is) in normals(&few).into_iter().zip(normals(&shaded)) {
            assert!(was.dot(&is) > 0.99, "{was:?} became {is:?}");
        }
    }
}
