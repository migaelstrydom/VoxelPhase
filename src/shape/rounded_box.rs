//! A box with its edges and corners rounded off, smooth-shaded, its faces
//! optionally swollen: the shape of anything soft or worn enough that a
//! chamfer would read as machined (a basket, a sea-worn stone, a fruit-like
//! flesh).
//!
//! ```text
//!   each face a grid, finer across the rounded band at its rim ──▶ every
//!   point pulled onto the box rounded by `radius` (the nearest point of the
//!   inner box, pushed out by `radius`) ──▶ swollen along the face's normal,
//!   most at its middle, not at all at its rim
//! ```
//!
//! Each face is its own sheet of vertices with its texture laid once across
//! it from edge to edge, as [`super::BevelledBox`] lays it; neighbouring
//! sheets meet along the diagonal of the rounded band, where their points
//! and normals agree.

use nalgebra::{Vector2, Vector3};

use super::hull::tangent_axes;
use super::meshing::Shape;
use crate::model::Mesh;
use crate::rendering::colour::Colour;
use crate::rendering::vertex::Vertex;

/// Grid steps across a face's rounded band, and across each half of its
/// flat middle.
const BAND_STEPS: u32 = 3;
const MIDDLE_STEPS: u32 = 3;

/// A box with rounded edges, as a shape.
#[derive(Clone, Copy, Debug)]
pub struct RoundedBox {
    half: Vector3<f32>,
    radius: f32,
    /// How far the middle of each face stands out past the box, m.
    swell: f32,
    /// Texture coordinates per metre across its faces.
    uv_scale: f32,
    colour: Colour,
}

impl RoundedBox {
    /// Of `half` extents, its edges rounded to `radius` (at most the smallest
    /// half-extent), its texture once a metre, in white.
    pub fn new(half: Vector3<f32>, radius: f32) -> Self {
        Self {
            half,
            radius: radius.clamp(0.0, half.min()),
            swell: 0.0,
            uv_scale: 1.0,
            colour: Colour::WHITE,
        }
    }

    /// With the middle of each face swollen out by `swell`, m.
    pub fn swollen(mut self, swell: f32) -> Self {
        self.swell = swell;
        self
    }

    /// With `per_metre` texture coordinates a metre across its faces.
    pub fn uv_scale(mut self, per_metre: f32) -> Self {
        self.uv_scale = per_metre;
        self
    }

    /// In `colour`.
    pub fn colour(mut self, colour: Colour) -> Self {
        self.colour = colour;
        self
    }

    /// The grid's coordinates across a face from `-half` to `half`: finer in
    /// the rounded band at each rim, where the surface turns.
    fn steps(&self, half: f32) -> Vec<f32> {
        let flat = half - self.radius;
        let band = (0..BAND_STEPS).map(|i| -half + self.radius * i as f32 / BAND_STEPS as f32);
        let middle = (0..MIDDLE_STEPS).map(|i| -flat + flat * i as f32 / MIDDLE_STEPS as f32);
        let mut lower: Vec<f32> = band.chain(middle).collect();
        lower.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        let upper: Vec<f32> = lower.iter().rev().map(|s| -s).collect();
        lower.push(0.0);
        lower.extend(upper);
        lower
    }

    /// The surface point and its normal for a point `p` on the box.
    fn surface(&self, p: Vector3<f32>, axis: usize, sign: f32) -> (Vector3<f32>, Vector3<f32>) {
        let inner_half = self.half.map(|h| h) - Vector3::repeat(self.radius);
        let inner = Vector3::new(
            p.x.clamp(-inner_half.x, inner_half.x),
            p.y.clamp(-inner_half.y, inner_half.y),
            p.z.clamp(-inner_half.z, inner_half.z),
        );
        let face_normal = {
            let mut n = Vector3::zeros();
            n[axis] = sign;
            n
        };
        let out = (p - inner).try_normalize(1e-9).unwrap_or(face_normal);
        let mut pos = inner + out * self.radius;
        let mut normal = out;

        if self.swell > 0.0 {
            let (a_axis, b_axis) = tangent_axes(axis);
            let (a, b) = (p[a_axis] / self.half[a_axis], p[b_axis] / self.half[b_axis]);
            let (fa, fb) = (1.0 - a * a, 1.0 - b * b);
            pos += face_normal * self.swell * fa * fb;
            let mut slope = Vector3::zeros();
            slope[a_axis] = self.swell * -2.0 * a / self.half[a_axis] * fb;
            slope[b_axis] = self.swell * -2.0 * b / self.half[b_axis] * fa;
            normal = (normal - slope).normalize();
        }
        (pos, normal)
    }
}

impl Shape for RoundedBox {
    fn mesh(&self) -> Mesh {
        let colour = self.colour.to_vec4();
        let mut vertices = Vec::new();
        let mut indices = Vec::new();
        for axis in 0..3 {
            let (a_axis, b_axis) = tangent_axes(axis);
            let a_steps = self.steps(self.half[a_axis]);
            let b_steps = self.steps(self.half[b_axis]);
            for sign in [1.0_f32, -1.0] {
                let base = vertices.len() as u32;
                for &b in &b_steps {
                    for &a in &a_steps {
                        let mut p = Vector3::zeros();
                        p[axis] = sign * self.half[axis];
                        p[a_axis] = a;
                        p[b_axis] = b;
                        let (pos, normal) = self.surface(p, axis, sign);
                        vertices.push(Vertex {
                            pos,
                            color: colour,
                            tex_coords: Vector2::new(
                                a * self.uv_scale + 0.5,
                                b * self.uv_scale + 0.5,
                            ),
                            normal,
                            ao: 1.0,
                        });
                    }
                }
                // Counter-clockwise seen from outside: a then b is
                // right-handed about +axis, so the far side flips.
                let row = a_steps.len() as u32;
                for j in 0..b_steps.len() as u32 - 1 {
                    for i in 0..row - 1 {
                        let (p00, p10) = (base + j * row + i, base + j * row + i + 1);
                        let (p01, p11) = (p00 + row, p10 + row);
                        if sign > 0.0 {
                            indices.extend([p00, p10, p11, p00, p11, p01]);
                        } else {
                            indices.extend([p00, p11, p10, p00, p01, p11]);
                        }
                    }
                }
            }
        }
        Mesh::new(vertices, indices)
    }

    fn distance_outside(&self, point: Vector3<f32>) -> Option<f32> {
        let inner = self.half - Vector3::repeat(self.radius);
        let q = point.abs() - inner;
        let outside = q.map(|c| c.max(0.0)).norm();
        Some(outside + q.max().min(0.0) - self.radius)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn shape() -> RoundedBox {
        RoundedBox::new(Vector3::new(0.4, 0.3, 0.5), 0.1).swollen(0.02)
    }

    /// Every triangle faces the way its corners' normals do: the box is
    /// right side out on every face.
    #[test]
    fn every_triangle_faces_out() {
        let mesh = shape().mesh();
        for t in mesh.indices.chunks(3) {
            let [a, b, c] = [0, 1, 2].map(|k| &mesh.vertices[t[k] as usize]);
            let facet = (b.pos - a.pos).cross(&(c.pos - a.pos));
            if facet.magnitude() < 1e-9 {
                continue;
            }
            assert!(facet.dot(&(a.normal + b.normal + c.normal)) > 0.0);
        }
    }

    /// Nothing reaches past the box but the swell, and every normal points
    /// away from the middle.
    #[test]
    fn it_stays_within_its_box_and_faces_out() {
        let half = Vector3::new(0.4, 0.3, 0.5);
        for v in shape().mesh().vertices {
            for axis in 0..3 {
                assert!(v.pos[axis].abs() <= half[axis] + 0.02 + 1e-5);
            }
            assert!(v.normal.dot(&v.pos) > 0.0);
        }
    }

    /// Neighbouring faces meet edge to edge: welded by position, every edge
    /// is shared by two triangles wound opposite ways, so the box has no
    /// cracks.
    #[test]
    fn it_is_watertight() {
        let mesh = shape().mesh();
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
}
