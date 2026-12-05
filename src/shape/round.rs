//! Round primitives: a cylinder between two points, a capsule standing on
//! its axis, a dome.

use std::f32::consts::TAU;

use nalgebra::{Point3, Vector2, Vector3};

use super::meshing::{perpendicular, Shape};
use crate::geometry::{generate_capsule, generate_cylinder, generate_dome, DomeSpec};
use crate::model::Mesh;
use crate::rendering::colour::Colour;
use crate::rendering::vertex::Vertex;

/// An open tube of one radius from `start` to `end`.
#[derive(Clone, Debug)]
pub struct Cylinder {
    start: Vector3<f32>,
    end: Vector3<f32>,
    radius: f32,
    sides: u32,
    /// Whether each end is closed by a flat disc.
    capped: bool,
    colour: Colour,
}

impl Cylinder {
    /// From `start` to `end`, of `radius`, with `sides` round it, in white.
    pub fn new(start: Vector3<f32>, end: Vector3<f32>, radius: f32, sides: u32) -> Self {
        Self {
            start,
            end,
            radius,
            sides,
            capped: false,
            colour: Colour::WHITE,
        }
    }

    /// With each end closed by a flat disc, its texture laid flat across it
    /// once per diameter.
    pub fn capped(mut self) -> Self {
        self.capped = true;
        self
    }

    /// In `colour`.
    pub fn colour(mut self, colour: Colour) -> Self {
        self.colour = colour;
        self
    }

    /// The disc closing the end at `centre`, facing `out`, of `sides`.
    fn cap(&self, centre: Vector3<f32>, out: Vector3<f32>, sides: u32) -> Mesh {
        let u = perpendicular(out);
        let v = out.cross(&u);
        let colour = self.colour.to_vec4();
        let rim = |i: u32| {
            let (sin, cos) = (TAU * i as f32 / sides as f32).sin_cos();
            (
                u * cos + v * sin,
                Vector2::new(0.5 + 0.5 * cos, 0.5 + 0.5 * sin),
            )
        };
        let mut vertices = vec![Vertex {
            pos: centre,
            color: colour,
            tex_coords: Vector2::new(0.5, 0.5),
            normal: out,
            ao: 1.0,
        }];
        vertices.extend((0..sides).map(|i| {
            let (way, uv) = rim(i);
            Vertex {
                pos: centre + way * self.radius,
                color: colour,
                tex_coords: uv,
                normal: out,
                ao: 1.0,
            }
        }));
        let indices = (0..sides)
            .flat_map(|i| [0, 1 + i, 1 + (i + 1) % sides])
            .collect();
        Mesh::new(vertices, indices)
    }
}

impl Shape for Cylinder {
    fn mesh(&self) -> Mesh {
        let sides = self.sides;
        let (vertices, indices) = generate_cylinder(
            Point3::from(self.start),
            Point3::from(self.end),
            self.radius,
            sides,
            self.colour,
        );
        let mut mesh = Mesh::new(vertices, indices);
        if self.capped {
            let axis = (self.end - self.start).normalize();
            mesh.append(self.cap(self.start, -axis, sides));
            mesh.append(self.cap(self.end, axis, sides));
        }
        mesh
    }
}

/// A capsule standing on +Y about the origin: a tube with a half ball on
/// each end.
#[derive(Clone, Debug)]
pub struct Capsule {
    /// Half its whole height, caps included, m.
    half_height: f32,
    radius: f32,
    sides: u32,
    /// Rings from each pole to the tube.
    cap_rings: u32,
    colour: Colour,
}

impl Capsule {
    /// Of `half_height` (caps included) and `radius`, with `sides` round it
    /// and `cap_rings` from each pole to the tube, in white.
    pub fn new(half_height: f32, radius: f32, sides: u32, cap_rings: u32) -> Self {
        Self {
            half_height,
            radius,
            sides,
            cap_rings,
            colour: Colour::WHITE,
        }
    }

    /// In `colour`.
    pub fn colour(mut self, colour: Colour) -> Self {
        self.colour = colour;
        self
    }
}

impl Shape for Capsule {
    fn mesh(&self) -> Mesh {
        let (vertices, indices) = generate_capsule(
            self.half_height,
            self.radius,
            self.sides,
            self.cap_rings,
            self.colour,
        );
        Mesh::new(vertices, indices)
    }
}

/// A dome with a wall, its pole on +Y, as [`DomeSpec`] gives it.
#[derive(Clone, Debug)]
pub struct Dome {
    spec: DomeSpec,
}

impl Dome {
    pub fn new(spec: DomeSpec) -> Self {
        Self { spec }
    }
}

impl Shape for Dome {
    fn mesh(&self) -> Mesh {
        let (vertices, indices) = generate_dome(&self.spec);
        Mesh::new(vertices, indices)
    }
}

#[cfg(test)]
mod tests {
    use std::f32::consts::PI;

    use super::*;

    #[test]
    fn a_capped_cylinder_is_closed_and_faces_out() {
        let rod = Cylinder::new(Vector3::zeros(), Vector3::new(0.2, 0.5, 0.1), 0.08, 32).capped();
        let mesh = rod.mesh();
        let volume: f32 = mesh
            .indices
            .chunks_exact(3)
            .map(|t| {
                let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[t[i] as usize].pos);
                a.dot(&b.cross(&c)) / 6.0
            })
            .sum();
        let solid: f32 = PI * 0.08 * 0.08 * Vector3::new(0.2f32, 0.5, 0.1).norm();
        assert!(
            (volume - solid).abs() < solid * 0.02,
            "encloses {volume} m³, not {solid}"
        );
    }
}
