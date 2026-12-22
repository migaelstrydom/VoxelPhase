//! A stepped block: tiers one on another, each within the one below.

use nalgebra::{Vector2, Vector3};

use super::hull::SurfaceUvs;
use super::meshing::Shape;
use crate::model::Mesh;
use crate::rendering::colour::Colour;
use crate::rendering::vertex::Vertex;

/// One tier of a stepped block.
#[derive(Clone, Copy, Debug)]
pub struct Tier {
    /// Half its size along x and z.
    pub half: Vector2<f32>,
    /// The height of its top.
    pub top: f32,
}

/// A solid of square-cornered tiers about the y axis: one closed surface, its
/// treads and risers and no faces between the tiers, in white.
#[derive(Clone, Debug)]
pub struct Stepped {
    /// The height it stands from.
    foot: f32,
    tiers: Vec<Tier>,
    uvs: SurfaceUvs,
}

impl Stepped {
    /// Standing from height `foot`, of `tiers` from the lowest up, each
    /// smaller and higher than the last; its texture laid by `uvs`.
    pub fn new(foot: f32, tiers: Vec<Tier>, uvs: SurfaceUvs) -> Self {
        Self { foot, tiers, uvs }
    }

    fn face(&self, mesh: &mut Mesh, corners: [Vector3<f32>; 4]) {
        let [a, b, c, _] = corners;
        let normal = (b - a).cross(&(c - a)).normalize();
        let base = mesh.vertices.len() as u32;
        let uvs = self.uvs.face_uvs(&corners, normal);
        mesh.vertices
            .extend(corners.iter().zip(uvs).map(|(&pos, tex_coords)| Vertex {
                pos,
                color: Colour::WHITE.to_vec4(),
                tex_coords,
                normal,
                ao: 1.0,
            }));
        mesh.indices
            .extend([0, 1, 2, 0, 2, 3].map(|corner| base + corner));
    }
}

/// The corners of a rectangle of `half` size at height `y`, anticlockwise
/// seen from above.
fn ring(half: Vector2<f32>, y: f32) -> [Vector3<f32>; 4] {
    [(1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0)]
        .map(|(x, z)| Vector3::new(x * half.x, y, z * half.y))
}

impl Shape for Stepped {
    fn mesh(&self) -> Mesh {
        let mut mesh = Mesh::default();
        let Some(lowest) = self.tiers.first() else {
            return mesh;
        };
        let mut below = ring(lowest.half, self.foot);
        let [a, b, c, d] = below;
        self.face(&mut mesh, [d, c, b, a]);
        // Up each riser and in over each tread, a face to each side.
        for tier in &self.tiers {
            for next in [ring(tier.half, below[0].y), ring(tier.half, tier.top)] {
                if next != below {
                    for (side, along) in [(0, 1), (1, 2), (2, 3), (3, 0)] {
                        let corners = [below[side], below[along], next[along], next[side]];
                        self.face(&mut mesh, corners);
                    }
                }
                below = next;
            }
        }
        self.face(&mut mesh, below);
        mesh
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The volume a closed mesh facing out encloses.
    fn enclosed(mesh: &Mesh) -> f32 {
        let corner = |i: &u32| mesh.vertices[*i as usize].pos;
        let sixfold = mesh
            .indices
            .chunks_exact(3)
            .map(|t| corner(&t[0]).dot(&corner(&t[1]).cross(&corner(&t[2]))));
        sixfold.sum::<f32>() / 6.0
    }

    /// Its volume comes out right only if it is closed, faces out and has
    /// nothing inside it.
    #[test]
    fn it_encloses_its_tiers_and_faces_out() {
        let tier = |x, z, top| Tier {
            half: Vector2::new(x, z),
            top,
        };
        let tiers = vec![
            tier(3.0, 4.0, 0.5),
            tier(2.5, 3.5, 1.0),
            tier(2.0, 3.0, 1.5),
        ];
        let mesh = Stepped::new(-0.5, tiers, SurfaceUvs::Fitted).mesh();
        let tiers = 48.0 * 1.0 + 35.0 * 0.5 + 24.0 * 0.5;
        assert!((enclosed(&mesh) - tiers).abs() < 1e-3);
        // A bottom, a top, three tiers' risers and two treads.
        assert_eq!(mesh.indices.len(), 6 * (2 + 4 * 3 + 4 * 2));
        for t in mesh.indices.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[t[i] as usize]);
            assert!((b.pos - a.pos).cross(&(c.pos - a.pos)).dot(&a.normal) > 0.0);
        }
    }
}
