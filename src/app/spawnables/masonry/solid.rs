//! A convex flat-faced solid, given once and used as both what a stone
//! collides as and what it is drawn as.

use std::f32::consts::TAU;

use nalgebra::{UnitQuaternion, Vector2, Vector3};

use crate::app::spawnables::shared::models::{build_convex_hull, SolidFace};
use crate::collision::convex_hull::ConvexHull;
use crate::geometry::Polyhedron;
use crate::rendering::colour::Colour;
use crate::shape::{Faceted, SurfaceUvs};

/// A convex solid by its corners and the corners round each face.
#[derive(Clone, Debug)]
pub struct Solid {
    corners: Vec<Vector3<f32>>,
    faces: Vec<Vec<usize>>,
}

impl Solid {
    /// The box from `low` to `high`.
    pub fn block(low: Vector3<f32>, high: Vector3<f32>) -> Self {
        let profile = [
            Vector2::new(low.x, low.y),
            Vector2::new(high.x, low.y),
            Vector2::new(high.x, high.y),
            Vector2::new(low.x, high.y),
        ];
        Self::prism(&profile, low.z, high.z)
    }

    /// A convex `profile` in x and y, its corners in order round it, drawn
    /// out along z from `back` to `front`.
    pub fn prism(profile: &[Vector2<f32>], back: f32, front: f32) -> Self {
        Self::prism_between(profile, |_| back, |_| front)
    }

    /// A convex `profile` drawn out along z between two flat ends: how far
    /// along each is, over a place in x and y.
    pub fn prism_between(
        profile: &[Vector2<f32>],
        back: impl Fn(&Vector2<f32>) -> f32,
        front: impl Fn(&Vector2<f32>) -> f32,
    ) -> Self {
        let n = profile.len();
        let backs = profile.iter().map(|p| Vector3::new(p.x, p.y, back(p)));
        let fronts = profile.iter().map(|p| Vector3::new(p.x, p.y, front(p)));
        let corners = backs.chain(fronts).collect();
        let sides = (0..n).map(|i| vec![i, (i + 1) % n, n + (i + 1) % n, n + i]);
        let faces = [(0..n).collect(), (n..2 * n).collect()]
            .into_iter()
            .chain(sides)
            .collect();
        Self { corners, faces }
    }

    /// A block from `low` to `high` whose top reaches `flare` further than
    /// its foot, along x both ways and along z toward the front.
    pub fn flared(low: Vector3<f32>, high: Vector3<f32>, flare: Vector2<f32>) -> Self {
        let mut block = Self::block(low, high);
        for corner in &mut block.corners {
            if corner.y == high.y {
                corner.x += if corner.x == high.x {
                    flare.x
                } else {
                    -flare.x
                };
                corner.z += if corner.z == high.z { flare.y } else { 0.0 };
            }
        }
        block
    }

    /// A round form of `sides` sides about +Y through `levels`, from the
    /// foot up: heights, each with the radius to its corners there.
    pub fn round(levels: &[(f32, f32)], sides: u32) -> Self {
        let n = sides as usize;
        let corners = levels
            .iter()
            .flat_map(|&(y, radius)| {
                (0..n).map(move |i| {
                    let (sin, cos) = (i as f32 * TAU / n as f32).sin_cos();
                    Vector3::new(radius * cos, y, radius * sin)
                })
            })
            .collect();
        let head = (levels.len() - 1) * n;
        let walls = (0..head).map(|corner| {
            let next = corner - corner % n + (corner + 1) % n;
            vec![corner, next, next + n, corner + n]
        });
        Self {
            corners,
            faces: [(0..n).collect(), (head..head + n).collect()]
                .into_iter()
                .chain(walls)
                .collect(),
        }
    }

    /// A cone of `sides` sides about +Y, its foot at the origin: `radius` to
    /// the corners of its foot, and `height` to its point.
    pub fn cone(radius: f32, height: f32, sides: u32) -> Self {
        let n = sides as usize;
        let foot = (0..n).map(|i| {
            let (sin, cos) = (i as f32 * TAU / n as f32).sin_cos();
            Vector3::new(radius * cos, 0.0, radius * sin)
        });
        let walls = (0..n).map(|i| vec![i, (i + 1) % n, n]);
        Self {
            corners: foot.chain([Vector3::y() * height]).collect(),
            faces: [(0..n).collect()].into_iter().chain(walls).collect(),
        }
    }

    /// The solid between two flat rings of as many corners, `head` and
    /// `foot`, each corner of one over its own of the other, whose sides are
    /// flat.
    pub fn between(head: &[Vector3<f32>], foot: &[Vector3<f32>]) -> Self {
        let n = head.len();
        let sides = (0..n).map(|i| vec![i, (i + 1) % n, n + (i + 1) % n, n + i]);
        Self {
            corners: head.iter().chain(foot).copied().collect(),
            faces: [(0..n).collect(), (n..2 * n).collect()]
                .into_iter()
                .chain(sides)
                .collect(),
        }
    }

    /// `polyhedron`, as it is.
    pub fn of(polyhedron: Polyhedron) -> Self {
        Self {
            corners: polyhedron.vertices,
            faces: polyhedron.faces,
        }
    }

    pub fn corners(&self) -> &[Vector3<f32>] {
        &self.corners
    }

    /// Turned about the origin.
    pub fn turned(self, by: UnitQuaternion<f32>) -> Self {
        self.each_corner(|corner| by * corner)
    }

    /// Moved.
    pub fn moved(self, by: Vector3<f32>) -> Self {
        self.each_corner(|corner| corner + by)
    }

    /// Grown about the origin.
    pub fn scaled(self, by: f32) -> Self {
        self.each_corner(|corner| corner * by)
    }

    fn each_corner(mut self, to: impl Fn(Vector3<f32>) -> Vector3<f32>) -> Self {
        for corner in &mut self.corners {
            *corner = to(*corner);
        }
        self
    }

    /// It as a hull, in its own frame.
    pub fn hull(&self) -> ConvexHull {
        let faces: Vec<SolidFace> = self
            .faces
            .iter()
            .map(|face| SolidFace {
                vertex_indices: face.clone(),
                opposite_vertex: (0..self.corners.len())
                    .find(|corner| !face.contains(corner))
                    .expect("a solid has a corner off each of its faces"),
            })
            .collect();
        build_convex_hull(&self.corners, &faces)
    }

    /// It as a shape in `colour`, its texture laid by the metre.
    pub fn shape(&self, uvs: SurfaceUvs, colour: Colour) -> Faceted {
        Faceted::new(self.corners.clone(), self.faces.clone(), uvs).colour(colour)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_block_is_a_hull_of_its_volume() {
        let block = Solid::block(Vector3::new(1.0, 0.0, -1.0), Vector3::new(3.0, 1.0, 2.0));
        assert!((block.hull().compute_volume() - 6.0).abs() < 1e-4);
    }

    #[test]
    fn a_solid_turned_and_moved_keeps_its_volume() {
        let profile = [
            Vector2::new(-3.0, 0.0),
            Vector2::new(3.0, 0.0),
            Vector2::new(0.0, 1.0),
        ];
        let turn = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 0.7);
        let gable = Solid::prism(&profile, 0.0, 2.0)
            .turned(turn)
            .moved(Vector3::new(1.0, 2.0, 3.0));
        assert!((gable.hull().compute_volume() - 6.0).abs() < 1e-3);
    }
}
