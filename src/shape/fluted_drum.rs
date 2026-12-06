//! A drum of a fluted column: a short cylinder whose rim is cut into
//! concave flutes meeting in sharp arrises, its ends chamfered and closed by
//! beds that follow the fluted outline (a rosette). The flutes are geometry,
//! not texture: at a distance a fluted drum is told from a can by its
//! outline.
//!
//! ```text
//!   radius at each bearing: full at an arris, sunk by `depth` at a flute's
//!   middle (a shallow arc) ──▶ per flute its own columns of vertices, so an
//!   arris keeps two normals and stays sharp
//!   each column: bed rim ─ chamfer ─ shaft ─ chamfer ─ bed rim, beds fanned
//! ```
//!
//! Its axis is +Y, its middle at the origin. The shaft's texture repeats a
//! whole number of times round it and as often per metre along it; each bed
//! wears its texture once across the drum's diameter.

use std::f32::consts::TAU;

use nalgebra::{Vector2, Vector3};

use super::meshing::Shape;
use crate::model::Mesh;
use crate::rendering::colour::Colour;
use crate::rendering::vertex::Vertex;

/// Columns of vertices across each flute.
const STEPS: u32 = 6;

/// A fluted column drum, as a shape.
#[derive(Clone, Copy, Debug)]
pub struct FlutedDrum {
    radius: f32,
    half_height: f32,
    flutes: u32,
    /// How far a flute's middle is sunk below the arrises, m.
    depth: f32,
    /// How far each end's arris is cut back, m.
    chamfer: f32,
    /// Texture repeats round the shaft.
    repeats: u32,
    colour: Colour,
}

impl FlutedDrum {
    /// Of `radius` at its arrises and `half_height`, cut into `flutes` flutes
    /// sunk `depth`, its ends unchamfered, its texture once round it.
    pub fn new(radius: f32, half_height: f32, flutes: u32, depth: f32) -> Self {
        Self {
            radius,
            half_height,
            flutes: flutes.max(3),
            depth: depth.clamp(0.0, radius * 0.5),
            chamfer: 0.0,
            repeats: 1,
            colour: Colour::WHITE,
        }
    }

    /// With each end's arris cut back by `chamfer`, m.
    pub fn chamfer(mut self, chamfer: f32) -> Self {
        self.chamfer = chamfer.clamp(0.0, self.half_height.min(self.radius * 0.5));
        self
    }

    /// With its shaft's texture repeating about once every `span` metres
    /// round it (a whole number of times, so it meets itself), and as often
    /// along it.
    pub fn texture_span(mut self, span: f32) -> Self {
        self.repeats = ((TAU * self.radius / span).round() as u32).max(1);
        self
    }

    /// In `colour`.
    pub fn colour(mut self, colour: Colour) -> Self {
        self.colour = colour;
        self
    }

    /// Radius at `t` (`0..1` across a flute, arris to arris) and its rate of
    /// change per radian.
    fn profile(&self, t: f32) -> (f32, f32) {
        let across = 2.0 * t - 1.0;
        let radius = self.radius - self.depth * (1.0 - across * across);
        let per_t = self.depth * 2.0 * across * 2.0;
        (radius, per_t * self.flutes as f32 / TAU)
    }
}

impl Shape for FlutedDrum {
    fn mesh(&self) -> Mesh {
        let colour = self.colour.to_vec4();
        let (h, c) = (self.half_height, self.chamfer);
        let per_metre = self.repeats as f32 / (TAU * self.radius);
        let mut vertices = Vec::new();
        let mut indices = Vec::new();
        let mut push = |pos: Vector3<f32>, normal: Vector3<f32>, uv: Vector2<f32>| {
            vertices.push(Vertex {
                pos,
                color: colour,
                tex_coords: uv,
                normal,
                ao: 1.0,
            });
            vertices.len() as u32 - 1
        };
        let bed_uv = |p: Vector3<f32>| {
            Vector2::new(
                p.x / (2.0 * self.radius) + 0.5,
                p.z / (2.0 * self.radius) + 0.5,
            )
        };
        let top_centre = push(
            Vector3::new(0.0, h, 0.0),
            Vector3::y(),
            Vector2::new(0.5, 0.5),
        );
        let bottom_centre = push(
            Vector3::new(0.0, -h, 0.0),
            -Vector3::y(),
            Vector2::new(0.5, 0.5),
        );

        for flute in 0..self.flutes {
            // Each column: bottom bed rim, chamfer foot and head, shaft foot
            // and head, chamfer foot and head, top bed rim.
            let mut columns: Vec<[u32; 8]> = Vec::new();
            for step in 0..=STEPS {
                let t = step as f32 / STEPS as f32;
                let bearing = (flute as f32 + t) / self.flutes as f32 * TAU;
                let (cos, sin) = (bearing.cos(), bearing.sin());
                let (r, dr) = self.profile(t);
                let out = Vector3::new(r * cos + dr * sin, 0.0, r * sin - dr * cos).normalize();
                let at = |radius: f32, y: f32| Vector3::new(radius * cos, y, radius * sin);
                let u = bearing / TAU * self.repeats as f32;
                let uv = |y: f32| Vector2::new(u, y * per_metre + 0.5);
                let slope = |up: f32| (out + Vector3::y() * up).normalize();
                let (inner, low, high) = (r - c, -h + c, h - c);
                columns.push([
                    push(at(inner, -h), -Vector3::y(), bed_uv(at(inner, -h))),
                    push(at(inner, -h), slope(-1.0), uv(-h)),
                    push(at(r, low), slope(-1.0), uv(low)),
                    push(at(r, low), out, uv(low)),
                    push(at(r, high), out, uv(high)),
                    push(at(r, high), slope(1.0), uv(high)),
                    push(at(inner, h), slope(1.0), uv(h)),
                    push(at(inner, h), Vector3::y(), bed_uv(at(inner, h))),
                ]);
            }
            for pair in columns.windows(2) {
                let (a, b) = (pair[0], pair[1]);
                for (lo, hi) in [(1, 2), (3, 4), (5, 6)] {
                    indices.extend([a[lo], a[hi], b[hi], a[lo], b[hi], b[lo]]);
                }
                indices.extend([bottom_centre, a[0], b[0]]);
                indices.extend([top_centre, b[7], a[7]]);
            }
        }
        Mesh::new(vertices, indices)
    }

    fn distance_outside(&self, point: Vector3<f32>) -> Option<f32> {
        let radial = Vector2::new(point.x, point.z).norm() - self.radius;
        let axial = point.y.abs() - self.half_height;
        let outside = Vector2::new(radial.max(0.0), axial.max(0.0)).norm();
        Some(outside + radial.max(axial).min(0.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn drum() -> FlutedDrum {
        FlutedDrum::new(0.5, 0.25, 20, 0.02).chamfer(0.01)
    }

    /// Every triangle faces the way its corners' normals do.
    #[test]
    fn every_triangle_faces_out() {
        let mesh = drum().mesh();
        for t in mesh.indices.chunks(3) {
            let [a, b, c] = [0, 1, 2].map(|k| &mesh.vertices[t[k] as usize]);
            let facet = (b.pos - a.pos).cross(&(c.pos - a.pos));
            if facet.magnitude() < 1e-9 {
                continue;
            }
            assert!(facet.dot(&(a.normal + b.normal + c.normal)) > 0.0);
        }
    }

    /// Welded by position, every edge is shared by two triangles wound
    /// opposite ways: the drum is closed.
    #[test]
    fn it_is_watertight() {
        let mesh = drum().mesh();
        let key = |i: u32| {
            let p = mesh.vertices[i as usize].pos;
            [p.x, p.y, p.z].map(|c| (c * 1e4).round() as i32)
        };
        let mut edges = std::collections::HashMap::new();
        for t in mesh.indices.chunks(3) {
            for e in 0..3 {
                let (a, b) = (key(t[e]), key(t[(e + 1) % 3]));
                if a == b {
                    continue;
                }
                let (lo, hi, sign) = if a < b { (a, b, 1) } else { (b, a, -1) };
                *edges.entry((lo, hi)).or_insert(0) += sign;
            }
        }
        let open = edges.values().filter(|&&n| n != 0).count();
        assert_eq!(open, 0, "{open} edges are open");
    }

    /// Its arrises reach the full radius and its flutes sink below it: the
    /// outline is fluted.
    #[test]
    fn its_outline_is_fluted() {
        let shape = drum();
        assert!((shape.profile(0.0).0 - 0.5).abs() < 1e-6);
        assert!((shape.profile(0.5).0 - 0.48).abs() < 1e-6);
        for v in shape.mesh().vertices {
            assert!(Vector2::new(v.pos.x, v.pos.z).norm() <= 0.5 + 1e-5);
        }
    }
}
