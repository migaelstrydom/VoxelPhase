//! The shaft of a fluted column: a tall round form of changing radius, cut
//! from foot to head into concave flutes that meet in sharp arrises.
//!
//! ```text
//!   profile: (height, radius at the arrises) from the foot up
//!   per flute its own columns of vertices, a ring at each height ──▶ an
//!   arris keeps two normals and stays sharp; along the shaft it is smooth
//! ```
//!
//! Its axis is +Y. A flute is sunk by a share of the radius, so it narrows
//! and shallows with the shaft. Its texture runs once round it and once from
//! foot to head.

use std::f32::consts::TAU;

use nalgebra::{Vector2, Vector3};

use super::meshing::Shape;
use crate::model::Mesh;
use crate::rendering::colour::Colour;
use crate::rendering::vertex::Vertex;

/// Columns of vertices across each flute.
const STEPS: u32 = 6;

/// A fluted column's shaft, as a shape.
#[derive(Clone, Debug)]
pub struct FlutedShaft {
    /// Heights from the foot up, each with the radius at the arrises there, m.
    profile: Vec<(f32, f32)>,
    flutes: u32,
    /// How far a flute's middle is sunk below the arrises, as a share of the
    /// radius.
    depth: f32,
    colour: Colour,
}

impl FlutedShaft {
    /// Through `profile`, at least a foot and a head, each a height and the
    /// radius there, from the foot up; cut into `flutes` flutes sunk `depth`
    /// of the radius.
    pub fn new(profile: Vec<(f32, f32)>, flutes: u32, depth: f32) -> Self {
        assert!(profile.len() >= 2, "a shaft has a foot and a head");
        Self {
            profile,
            flutes: flutes.max(3),
            depth: depth.clamp(0.0, 0.5),
            colour: Colour::WHITE,
        }
    }

    /// In `colour`.
    pub fn colour(mut self, colour: Colour) -> Self {
        self.colour = colour;
        self
    }

    /// The radius `t` across a flute, 0 to 1 from arris to arris, as a share
    /// of the arrises', and its rate of change per radian.
    fn across(&self, t: f32) -> (f32, f32) {
        let from_middle = 2.0 * t - 1.0;
        let radius = 1.0 - self.depth * (1.0 - from_middle * from_middle);
        let per_t = 4.0 * self.depth * from_middle;
        (radius, per_t * self.flutes as f32 / TAU)
    }

    /// How fast the radius grows with height at ring `ring`.
    fn flare(&self, ring: usize) -> f32 {
        let low = self.profile[ring.saturating_sub(1)];
        let high = self.profile[(ring + 1).min(self.profile.len() - 1)];
        (high.1 - low.1) / (high.0 - low.0)
    }
}

impl Shape for FlutedShaft {
    fn mesh(&self) -> Mesh {
        let color = self.colour.to_vec4();
        let mut mesh = Mesh::default();
        let mut push = |pos: Vector3<f32>, normal: Vector3<f32>, tex_coords: Vector2<f32>| {
            mesh.vertices.push(Vertex {
                pos,
                color,
                tex_coords,
                normal,
                ao: 1.0,
            });
            mesh.vertices.len() as u32 - 1
        };
        let rings = self.profile.len();
        let (foot, head) = (self.profile[0], self.profile[rings - 1]);
        let height = head.0 - foot.0;
        let middle = Vector2::new(0.5, 0.5);
        let beds = [(foot, -Vector3::y()), (head, Vector3::y())];
        let centres = beds.map(|((y, _), normal)| push(Vector3::y() * y, normal, middle));

        let mut columns: Vec<(Vec<u32>, [u32; 2])> = Vec::new();
        for flute in 0..self.flutes {
            for step in 0..=STEPS {
                let t = step as f32 / STEPS as f32;
                let round = (flute as f32 + t) / self.flutes as f32;
                let (sin, cos) = (round * TAU).sin_cos();
                let (share, turning) = self.across(t);
                let out = Vector3::new(cos, 0.0, sin);
                let along = Vector3::new(-sin, 0.0, cos);
                let at = |(y, radius): (f32, f32)| out * radius * share + Vector3::y() * y;
                let side = (0..rings)
                    .map(|ring| {
                        let level = self.profile[ring];
                        let normal = out * share
                            - along * turning
                            - Vector3::y() * self.flare(ring) * share * share;
                        let up = (level.0 - foot.0) / height;
                        push(at(level), normal.normalize(), Vector2::new(round, up))
                    })
                    .collect();
                let rims = beds.map(|(level, normal)| {
                    let pos = at(level);
                    push(
                        pos,
                        normal,
                        middle + Vector2::new(pos.x, pos.z) / (2.0 * foot.1),
                    )
                });
                columns.push((side, rims));
            }
        }
        for flute in columns.chunks(STEPS as usize + 1) {
            for pair in flute.windows(2) {
                let ((a, a_rims), (b, b_rims)) = (&pair[0], &pair[1]);
                for low in 0..rings - 1 {
                    let high = low + 1;
                    mesh.indices
                        .extend([a[low], a[high], b[high], a[low], b[high], b[low]]);
                }
                mesh.indices.extend([centres[0], a_rims[0], b_rims[0]]);
                mesh.indices.extend([centres[1], b_rims[1], a_rims[1]]);
            }
        }
        mesh
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::*;

    fn shaft() -> FlutedShaft {
        FlutedShaft::new(vec![(0.0, 0.5), (2.0, 0.48), (4.0, 0.4)], 20, 0.05)
    }

    #[test]
    fn every_triangle_faces_as_its_normals_do() {
        let mesh = shaft().mesh();
        for t in mesh.indices.chunks_exact(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.vertices[i as usize]);
            let facing = (b.pos - a.pos).cross(&(c.pos - a.pos)).normalize();
            for corner in [a, b, c] {
                assert!(facing.dot(&corner.normal) > 0.9);
            }
        }
    }

    #[test]
    fn it_is_closed() {
        let mesh = shaft().mesh();
        let key = |i: u32| {
            let pos = mesh.vertices[i as usize].pos;
            [pos.x, pos.y, pos.z].map(|c| (c * 1e4).round() as i32)
        };
        let mut edges: HashMap<_, i32> = HashMap::new();
        for t in mesh.indices.chunks_exact(3) {
            for (from, to) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                let (a, b) = (key(from), key(to));
                *edges.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
            }
        }
        assert!(edges.values().all(|&uses| uses == 0));
    }

    #[test]
    fn its_flutes_sink_a_share_of_the_radius() {
        for vertex in shaft().mesh().vertices {
            let radius = vertex.pos.xz().norm();
            let full = match vertex.pos.y {
                y if y == 0.0 => 0.5,
                y if y == 2.0 => 0.48,
                _ => 0.4,
            };
            let centre = radius == 0.0;
            assert!(centre || (radius <= full + 1e-5 && radius >= 0.95 * full - 1e-5));
        }
    }
}
