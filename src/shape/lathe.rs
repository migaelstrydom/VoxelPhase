//! A lathe: a profile turned about +Y. A barrel's staves, a vase, a
//! column's shaft: anything round whose outline is a curve.
//!
//! ```text
//!   profile (radius, height) points, bottom to top ──turned──▶ a ring of
//!   vertices per point, `sides` round; smooth-shaded along the profile
//! ```
//!
//! Texture runs once round it in `u`, and along the profile in `v` by the
//! distance walked up it, so a texture keeps its scale on a bulge.
//!
//! A point given twice in a row is a crease: the ring below it is shaded
//! as the span below, the ring above as the span above (a column's rim,
//! where its cap meets its side).

use std::f32::consts::TAU;

use nalgebra::{Vector2, Vector3};

use super::meshing::{sagitta, Divisions, Shape};
use crate::model::{Detail, Mesh};
use crate::rendering::colour::Colour;
use crate::rendering::vertex::Vertex;

/// The fewest sides round a lathe at its coarsest.
const LEAST_SIDES: u32 = 6;

/// A profile turned about +Y.
#[derive(Clone, Debug)]
pub struct Lathe {
    /// The outline, bottom to top: radius out from the axis and height, m.
    /// An end at radius zero closes it there; a point given twice is a
    /// crease.
    profile: Vec<(f32, f32)>,
    sides: Divisions,
    /// Texture repeats per metre up the profile.
    uv_per_metre: f32,
    colour: Colour,
}

impl Lathe {
    /// `profile` (radius, height), bottom to top, with `sides` round it at
    /// the finest, in white, its texture once round and once a metre up.
    pub fn new(profile: Vec<(f32, f32)>, sides: u32) -> Self {
        Self {
            profile,
            sides: Divisions::new(sides, LEAST_SIDES),
            uv_per_metre: 1.0,
            colour: Colour::WHITE,
        }
    }

    /// With its texture repeating `per_metre` times a metre up its profile.
    pub fn uv_per_metre(mut self, per_metre: f32) -> Self {
        self.uv_per_metre = per_metre;
        self
    }

    /// In `colour`.
    pub fn colour(mut self, colour: Colour) -> Self {
        self.colour = colour;
        self
    }

    /// Out from the axis and up, square to the profile at each of its
    /// points: the mean of the two spans' at a point between them, or the
    /// one that is not of zero length at a crease.
    fn profile_normals(&self) -> Vec<Vector2<f32>> {
        let points: Vec<Vector2<f32>> = self
            .profile
            .iter()
            .map(|&(r, y)| Vector2::new(r, y))
            .collect();
        let last = points.len() - 1;
        let across = |from: usize, to: usize| {
            let run = points[to] - points[from];
            Vector2::new(run.y, -run.x).try_normalize(1e-9)
        };
        (0..=last)
            .map(|index| {
                let before = (index > 0).then(|| across(index - 1, index)).flatten();
                let after = (index < last).then(|| across(index, index + 1)).flatten();
                match (before, after) {
                    (Some(a), Some(b)) => (a + b).try_normalize(1e-9).unwrap_or(b),
                    (Some(a), None) => a,
                    (None, Some(b)) => b,
                    (None, None) => Vector2::x(),
                }
            })
            .collect()
    }
}

impl Shape for Lathe {
    fn mesh(&self, detail: Detail) -> Mesh {
        let sides = self.sides.at(detail);
        let normals = self.profile_normals();
        let colour = self.colour.to_vec4();
        let mut walked = 0.0;
        let mut vertices = Vec::with_capacity(self.profile.len() * (sides as usize + 1));
        for (index, (&(radius, height), normal)) in self.profile.iter().zip(&normals).enumerate() {
            if index > 0 {
                let (r0, y0) = self.profile[index - 1];
                walked += Vector2::new(radius - r0, height - y0).norm();
            }
            for step in 0..=sides {
                let angle = step as f32 / sides as f32 * TAU;
                let (sin, cos) = angle.sin_cos();
                vertices.push(Vertex {
                    pos: Vector3::new(radius * sin, height, radius * cos),
                    color: colour,
                    tex_coords: Vector2::new(
                        step as f32 / sides as f32,
                        walked * self.uv_per_metre,
                    ),
                    normal: if radius == 0.0 {
                        // A pole faces along the axis, whichever way the
                        // profile leaves it.
                        Vector3::new(0.0, normal.y.signum(), 0.0)
                    } else {
                        Vector3::new(normal.x * sin, normal.y, normal.x * cos)
                    },
                    ao: 1.0,
                });
            }
        }
        let stride = sides + 1;
        let mut indices = Vec::with_capacity((self.profile.len() - 1) * sides as usize * 6);
        for ring in 0..self.profile.len() as u32 - 1 {
            for step in 0..sides {
                let (a, b) = (ring * stride + step, ring * stride + step + 1);
                let (c, d) = (a + stride, b + stride);
                indices.extend([a, b, c, b, d, c]);
            }
        }
        Mesh::new(vertices, indices)
    }

    fn deviation(&self, detail: Detail) -> f32 {
        if detail == Detail::FINEST {
            return 0.0;
        }
        let widest = self.profile.iter().map(|p| p.0).fold(0.0, f32::max);
        sagitta(widest, self.sides.at(detail))
    }

    fn coarsest(&self) -> Detail {
        self.sides.coarsest()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shape::measure::assert_honest;

    /// A barrel's outline, closed top and bottom.
    fn barrel() -> Lathe {
        Lathe::new(
            vec![(0.0, 0.0), (0.25, 0.0), (0.3, 0.3), (0.25, 0.6), (0.0, 0.6)],
            32,
        )
    }

    #[test]
    fn a_closed_lathe_faces_out() {
        let mesh = barrel().mesh(Detail::FINEST);
        let volume: f32 = mesh
            .indices
            .chunks_exact(3)
            .map(|t| {
                let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[t[i] as usize].pos);
                a.dot(&b.cross(&c)) / 6.0
            })
            .sum();
        assert!(volume > 0.0, "encloses {volume} m³");
        let side = mesh
            .vertices
            .iter()
            .find(|v| v.pos.y == 0.3 && v.pos.z > 0.29)
            .unwrap();
        assert!(
            side.normal.z > 0.9,
            "the bulge faces out: {:?}",
            side.normal
        );
    }

    #[test]
    fn a_point_given_twice_is_a_crease() {
        let column = Lathe::new(
            vec![
                (0.0, 0.0),
                (0.2, 0.0),
                (0.2, 0.0),
                (0.2, 1.0),
                (0.2, 1.0),
                (0.0, 1.0),
            ],
            16,
        );
        let mesh = column.mesh(Detail::FINEST);
        let at_rim = |y: f32| {
            mesh.vertices
                .iter()
                .filter(|v| v.pos.y == y && v.pos.z > 0.19)
                .map(|v| v.normal)
                .collect::<Vec<_>>()
        };
        let rim = at_rim(0.0);
        assert!(
            rim.iter().any(|n| n.y < -0.999),
            "the cap's ring faces down: {rim:?}"
        );
        assert!(
            rim.iter().any(|n| n.z > 0.999),
            "the side's ring faces out: {rim:?}"
        );
        assert_honest(&column);
    }

    #[test]
    fn a_barrel_is_honest_about_its_levels() {
        assert_honest(&barrel());
    }

    /// A flat ring of many rings: a disc's face turned.
    #[test]
    fn a_flat_ring_turned_is_honest_about_its_levels() {
        let profile = (0..9).map(|i| (0.004 + i as f32 * 0.0025, 0.0)).collect();
        assert_honest(&Lathe::new(profile, 48));
    }
}
