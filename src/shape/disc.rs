//! A disc: one flat round face, a barrel's head or a wheel's painted face,
//! with a texture of its own laid flat across it.
//!
//! ```text
//!   radius, sides ──▶ a fan from the middle, facing +Y in the XZ plane;
//!                     texture once across its diameter, u along +X,
//!                     v along +Z (along -Z mirrored)
//! ```
//!
//! A capped [`super::Cylinder`] closes its ends in its own slot and turns
//! their texture with its axis; a disc is for an end drawn in a material of
//! its own whose texture must lie one way on it. Placed by its sculpture,
//! so turned to face down it reads as seen from below.

use std::f32::consts::TAU;

use nalgebra::{Vector2, Vector3};

use super::meshing::{sagitta, Divisions, Shape};
use crate::model::{Detail, Mesh};
use crate::rendering::colour::Colour;
use crate::rendering::vertex::Vertex;

/// The fewest sides round a disc at its coarsest.
const LEAST_SIDES: u32 = 6;

/// A flat round face about the origin, facing +Y.
#[derive(Clone, Debug)]
pub struct Disc {
    radius: f32,
    sides: Divisions,
    /// Whether its texture's `v` runs along -Z rather than +Z: the texture
    /// as a mirror shows it.
    mirrored: bool,
    colour: Colour,
}

impl Disc {
    /// Of `radius`, with `sides` round it at the finest, in white, its
    /// texture once across its diameter, `u` along +X and `v` along +Z.
    pub fn new(radius: f32, sides: u32) -> Self {
        Self {
            radius,
            sides: Divisions::new(sides, LEAST_SIDES),
            mirrored: false,
            colour: Colour::WHITE,
        }
    }

    /// With its texture's `v` along -Z: its texture mirrored.
    pub fn mirrored(mut self) -> Self {
        self.mirrored = true;
        self
    }

    /// In `colour`.
    pub fn colour(mut self, colour: Colour) -> Self {
        self.colour = colour;
        self
    }
}

impl Shape for Disc {
    fn mesh(&self, detail: Detail) -> Mesh {
        let sides = self.sides.at(detail);
        let colour = self.colour.to_vec4();
        let along_v = if self.mirrored { -0.5 } else { 0.5 };
        let vertex = |x: f32, z: f32| Vertex {
            pos: Vector3::new(x * self.radius, 0.0, z * self.radius),
            color: colour,
            tex_coords: Vector2::new(0.5 + 0.5 * x, 0.5 + along_v * z),
            normal: Vector3::y(),
            ao: 1.0,
        };
        let mut vertices = vec![vertex(0.0, 0.0)];
        vertices.extend((0..sides).map(|i| {
            let (sin, cos) = (TAU * i as f32 / sides as f32).sin_cos();
            vertex(cos, sin)
        }));
        // Round from +X towards +Z is clockwise seen from above: each
        // triangle is listed the other way, to face up.
        let indices = (0..sides)
            .flat_map(|i| [0, 1 + (i + 1) % sides, 1 + i])
            .collect();
        Mesh::new(vertices, indices)
    }

    fn deviation(&self, detail: Detail) -> f32 {
        if detail == Detail::FINEST {
            0.0
        } else {
            sagitta(self.radius, self.sides.at(detail))
        }
    }

    fn coarsest(&self) -> Detail {
        self.sides.coarsest()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shape::measure::assert_honest;

    #[test]
    fn a_disc_is_honest_about_its_levels() {
        assert_honest(&Disc::new(0.3, 48));
    }

    #[test]
    fn a_disc_faces_up() {
        let mesh = Disc::new(0.3, 16).mesh(Detail::FINEST);
        for triangle in mesh.indices.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[triangle[i] as usize].pos);
            assert!((b - a).cross(&(c - a)).y > 0.0, "a triangle faces down");
        }
    }

    #[test]
    fn its_texture_lies_once_across_it_and_mirrors_in_v() {
        let rim_uv = |disc: Disc| {
            let mesh = disc.mesh(Detail::FINEST);
            let at = |x: f32, z: f32| {
                mesh.vertices
                    .iter()
                    .find(|v| (v.pos - Vector3::new(x, 0.0, z)).norm() < 1e-5)
                    .unwrap()
                    .tex_coords
            };
            (at(0.3, 0.0), at(0.0, 0.3))
        };
        let (east, south) = rim_uv(Disc::new(0.3, 16));
        assert!((east - Vector2::new(1.0, 0.5)).norm() < 1e-5, "{east:?}");
        assert!((south - Vector2::new(0.5, 1.0)).norm() < 1e-5, "{south:?}");
        let (_, south) = rim_uv(Disc::new(0.3, 16).mirrored());
        assert!((south - Vector2::new(0.5, 0.0)).norm() < 1e-5, "{south:?}");
    }
}
