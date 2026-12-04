//! Round primitives: a cylinder between two points, a capsule standing on
//! its axis, a dome. Each has fewer sides at each step coarser, and strays
//! by the sag of its facets.

use std::f32::consts::PI;

use nalgebra::{Point3, Vector3};

use super::meshing::{facet_sag, sagitta, Divisions, Shape};
use crate::geometry::{generate_capsule, generate_cylinder, generate_dome, DomeSpec};
use crate::model::{Detail, Mesh};
use crate::rendering::colour::Colour;

/// The fewest sides round anything round at its coarsest.
const LEAST_SIDES: u32 = 6;
/// The fewest rings from a pole to the edge of a cap or a dome.
const LEAST_RINGS: u32 = 2;

/// An open tube of one radius from `start` to `end`.
#[derive(Clone, Debug)]
pub struct Cylinder {
    start: Vector3<f32>,
    end: Vector3<f32>,
    radius: f32,
    sides: Divisions,
    colour: Colour,
}

impl Cylinder {
    /// From `start` to `end`, of `radius`, with `sides` round it at the
    /// finest, in white.
    pub fn new(start: Vector3<f32>, end: Vector3<f32>, radius: f32, sides: u32) -> Self {
        Self {
            start,
            end,
            radius,
            sides: Divisions::new(sides, LEAST_SIDES),
            colour: Colour::WHITE,
        }
    }

    /// In `colour`.
    pub fn colour(mut self, colour: Colour) -> Self {
        self.colour = colour;
        self
    }
}

impl Shape for Cylinder {
    fn mesh(&self, detail: Detail) -> Mesh {
        let (vertices, indices) = generate_cylinder(
            Point3::from(self.start),
            Point3::from(self.end),
            self.radius,
            self.sides.at(detail),
            self.colour,
        );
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

/// A capsule standing on +Y about the origin: a tube with a half ball on
/// each end.
#[derive(Clone, Debug)]
pub struct Capsule {
    /// Half its whole height, caps included, m.
    half_height: f32,
    radius: f32,
    sides: Divisions,
    /// Rings from each pole to the tube.
    cap_rings: Divisions,
    colour: Colour,
}

impl Capsule {
    /// Of `half_height` (caps included) and `radius`, with `sides` round it
    /// and `cap_rings` from each pole to the tube at the finest, in white.
    pub fn new(half_height: f32, radius: f32, sides: u32, cap_rings: u32) -> Self {
        Self {
            half_height,
            radius,
            sides: Divisions::new(sides, LEAST_SIDES),
            cap_rings: Divisions::new(cap_rings, LEAST_RINGS),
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
    fn mesh(&self, detail: Detail) -> Mesh {
        let (vertices, indices) = generate_capsule(
            self.half_height,
            self.radius,
            self.sides.at(detail),
            self.cap_rings.at(detail),
            self.colour,
        );
        Mesh::new(vertices, indices)
    }

    fn deviation(&self, detail: Detail) -> f32 {
        if detail == Detail::FINEST {
            return 0.0;
        }
        let across = PI / self.sides.at(detail) as f32;
        let along = PI / (4 * self.cap_rings.at(detail)) as f32;
        facet_sag(self.radius, across, along)
    }

    fn coarsest(&self) -> Detail {
        self.sides.coarsest().max(self.cap_rings.coarsest())
    }
}

/// A dome with a wall, its pole on +Y: [`DomeSpec`]'s counts are its
/// finest.
#[derive(Clone, Debug)]
pub struct Dome {
    spec: DomeSpec,
    sides: Divisions,
    rings: Divisions,
}

impl Dome {
    pub fn new(spec: DomeSpec) -> Self {
        Self {
            sides: Divisions::new(spec.segments, LEAST_SIDES),
            rings: Divisions::new(spec.rings, LEAST_RINGS),
            spec,
        }
    }
}

impl Shape for Dome {
    fn mesh(&self, detail: Detail) -> Mesh {
        let (vertices, indices) = generate_dome(&DomeSpec {
            segments: self.sides.at(detail),
            rings: self.rings.at(detail),
            ..self.spec
        });
        Mesh::new(vertices, indices)
    }

    fn deviation(&self, detail: Detail) -> f32 {
        if detail == Detail::FINEST {
            return 0.0;
        }
        let across = PI / self.sides.at(detail) as f32;
        let along = self.spec.half_angle / (2 * self.rings.at(detail)) as f32;
        facet_sag(self.spec.outer_radius, across, along)
    }

    fn coarsest(&self) -> Detail {
        self.sides.coarsest().max(self.rings.coarsest())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shape::measure::assert_honest;

    #[test]
    fn a_leaning_cylinder_is_honest_about_its_levels() {
        let rod = Cylinder::new(Vector3::zeros(), Vector3::new(0.2, 0.5, 0.1), 0.08, 32);
        assert_honest(&rod);
    }

    #[test]
    fn a_capsule_is_honest_about_its_levels() {
        assert_honest(&Capsule::new(0.4, 0.15, 32, 8));
    }

    #[test]
    fn a_dome_is_honest_about_its_levels() {
        assert_honest(&Dome::new(DomeSpec {
            outer_radius: 0.3,
            thickness: 0.02,
            half_angle: PI * 0.6,
            segments: 32,
            rings: 12,
            colour: Colour::WHITE,
        }));
    }
}
