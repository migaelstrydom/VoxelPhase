//! Flat-faced solids: a box, and any convex solid given by its corners and
//! faces. Flat, so they have no coarser form: their finest is their
//! coarsest, and they stray from it by nothing.

use nalgebra::Vector3;

use super::hull::SurfaceUvs;
use super::meshing::Shape;
use crate::geometry::{generate_cube_indices, generate_cube_vertices};
use crate::model::{Detail, Mesh};
use crate::rendering::colour::Colour;
use crate::rendering::vertex::Vertex;

/// A box about the origin, its texture once across each face.
#[derive(Clone, Copy, Debug)]
pub struct Block {
    half: Vector3<f32>,
    colour: Colour,
}

impl Block {
    /// Of `half` extents, in white.
    pub fn new(half: Vector3<f32>) -> Self {
        Self {
            half,
            colour: Colour::WHITE,
        }
    }

    /// In `colour`.
    pub fn colour(mut self, colour: Colour) -> Self {
        self.colour = colour;
        self
    }
}

impl Shape for Block {
    fn mesh(&self, _detail: Detail) -> Mesh {
        Mesh::new(
            generate_cube_vertices(self.half, self.colour),
            generate_cube_indices(),
        )
    }

    fn deviation(&self, _detail: Detail) -> f32 {
        0.0
    }

    fn coarsest(&self) -> Detail {
        Detail::FINEST
    }
}

/// A convex solid of flat faces: its corners, and each face as the corners
/// round it, either way round. Each face is turned to face away from the
/// middle of the corners, so the order a face is listed in does not matter.
#[derive(Clone, Debug)]
pub struct Faceted {
    corners: Vec<Vector3<f32>>,
    faces: Vec<Vec<usize>>,
    uvs: SurfaceUvs,
    colour: Colour,
}

impl Faceted {
    /// Of `corners` and `faces` (each the corners round it, in order),
    /// its texture laid by `uvs`, in white.
    pub fn new(corners: Vec<Vector3<f32>>, faces: Vec<Vec<usize>>, uvs: SurfaceUvs) -> Self {
        Self {
            corners,
            faces,
            uvs,
            colour: Colour::WHITE,
        }
    }

    /// In `colour`.
    pub fn colour(mut self, colour: Colour) -> Self {
        self.colour = colour;
        self
    }
}

impl Shape for Faceted {
    fn mesh(&self, _detail: Detail) -> Mesh {
        let middle = self.corners.iter().sum::<Vector3<f32>>() / self.corners.len().max(1) as f32;
        let colour = self.colour.to_vec4();
        let mut mesh = Mesh::default();
        for face in self.faces.iter().filter(|face| face.len() >= 3) {
            let mut round: Vec<Vector3<f32>> = face.iter().map(|&i| self.corners[i]).collect();
            // Newell's normal: right for any flat polygon, whichever corners
            // happen to lie in a line.
            let mut normal = Vector3::zeros();
            for (index, a) in round.iter().enumerate() {
                let b = round[(index + 1) % round.len()];
                normal += a.cross(&b);
            }
            let centre = round.iter().sum::<Vector3<f32>>() / round.len() as f32;
            if normal.dot(&(centre - middle)) < 0.0 {
                round.reverse();
                normal = -normal;
            }
            let normal = normal.normalize();
            let base = mesh.vertices.len() as u32;
            for (pos, uv) in round.iter().zip(self.uvs.face_uvs(&round, normal)) {
                mesh.vertices.push(Vertex {
                    pos: *pos,
                    color: colour,
                    tex_coords: uv,
                    normal,
                    ao: 1.0,
                });
            }
            for i in 1..round.len() as u32 - 1 {
                mesh.indices.extend([base, base + i, base + i + 1]);
            }
        }
        mesh
    }

    fn deviation(&self, _detail: Detail) -> f32 {
        0.0
    }

    fn coarsest(&self) -> Detail {
        Detail::FINEST
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_tetrahedron_listed_any_way_round_faces_out() {
        let corners = vec![
            Vector3::new(1.0, 1.0, 1.0),
            Vector3::new(1.0, -1.0, -1.0),
            Vector3::new(-1.0, 1.0, -1.0),
            Vector3::new(-1.0, -1.0, 1.0),
        ];
        let faces = vec![vec![0, 1, 2], vec![0, 3, 1], vec![0, 2, 3], vec![1, 2, 3]];
        let mesh = Faceted::new(corners, faces, SurfaceUvs::Fitted).mesh(Detail::FINEST);
        for triangle in mesh.indices.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[triangle[i] as usize]);
            let facing = (b.pos - a.pos).cross(&(c.pos - a.pos));
            assert!(facing.dot(&a.pos) > 0.0, "a face looks inward");
            assert!(facing.normalize().dot(&a.normal) > 0.999);
        }
    }
}
