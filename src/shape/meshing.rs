//! What a shape is, and what round shapes share: how finely they are
//! divided at each detail, and how far a facet sags inside the surface it
//! stands for.

use std::f32::consts::PI;

use nalgebra::Vector3;

use crate::model::{Detail, Mesh};

/// Geometry that can mesh itself at any detail from the finest to its
/// coarsest, and says how far each mesh strays from its finest.
///
/// A shape is a description: its dimensions, its colour, its grain. What it
/// is drawn in is a sculpture's business (`crate::sculpture`), never its
/// own.
pub trait Shape: Send + Sync {
    /// Its mesh at `detail`, in its own frame, coloured as it was described.
    /// Never asked for coarser than [`Shape::coarsest`].
    fn mesh(&self, detail: Detail) -> Mesh;

    /// How far its mesh at `detail` may stray from its finest, m: zero at
    /// the finest. A bound the catalogue's tests measure, so it must hold.
    fn deviation(&self, detail: Detail) -> f32;

    /// How far `mesh`, its mesh at `detail`, strays from `finest`, its
    /// finest mesh, m: what it declares, unless it measures itself, in
    /// which case it measures these, already made, rather than meshing
    /// itself again. What a sculpture asks, holding both.
    fn strays(&self, detail: Detail, _mesh: &Mesh, _finest: &Mesh) -> f32 {
        self.deviation(detail)
    }

    /// The coarsest detail at which it still holds together and is still
    /// getting cheaper.
    fn coarsest(&self) -> Detail;

    /// Whether a sculpture draws it at each level as it meshes itself
    /// there, rather than simplifying its finest: the override for a shape
    /// the simplifier makes worse of.
    fn makes_own_levels(&self) -> bool {
        false
    }

    /// How far its Euler characteristic may stray from the finest's at a
    /// coarser level: zero for a shape whose topology never changes; two
    /// for each loop a coarser grid may close up (the eye of a volute). A
    /// wall worn through strays by far more.
    fn topology_slack(&self) -> i64 {
        0
    }

    /// Roughly how far `point`, in its frame, lies outside it, m (negative
    /// inside), if it can say: what shade baked where shapes meet is
    /// judged by.
    fn distance_outside(&self, _point: Vector3<f32>) -> Option<f32> {
        None
    }
}

/// How finely a shape is divided (sides round it, rings along it, columns
/// across it): the finest count, halved at each step coarser, never below
/// the least.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Divisions {
    finest: u32,
    least: u32,
}

impl Divisions {
    /// `finest` at the finest, never fewer than `least` (nor than `finest`,
    /// if that is fewer).
    pub fn new(finest: u32, least: u32) -> Self {
        Self {
            finest,
            least: least.min(finest),
        }
    }

    /// The count at `detail`.
    pub fn at(self, detail: Detail) -> u32 {
        detail.count(self.finest, self.least)
    }

    /// The first detail at which the count is as low as it will go.
    pub fn coarsest(self) -> Detail {
        let mut detail = Detail::FINEST;
        while self.at(detail) > self.least {
            detail = detail.coarser();
        }
        detail
    }
}

/// Some unit vector square to `direction`.
pub(super) fn perpendicular(direction: Vector3<f32>) -> Vector3<f32> {
    let aside = if direction.x.abs() < 0.8 {
        Vector3::x()
    } else {
        Vector3::y()
    };
    direction.cross(&aside).normalize()
}

/// How far inside a circle of `radius` the middle of each side of a regular
/// polygon of `sides` round it lies.
pub fn sagitta(radius: f32, sides: u32) -> f32 {
    radius * (1.0 - (PI / sides as f32).cos())
}

/// How far inside a round surface of `radius` the middle of a facet lies
/// whose corners are `across` radians one way and `along` radians the other
/// from its middle: a facet of a sphere cut into rings and segments.
pub fn facet_sag(radius: f32, across: f32, along: f32) -> f32 {
    radius * (1.0 - across.cos() * along.cos())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn divisions_halve_to_their_least_and_stop() {
        let sides = Divisions::new(48, 8);
        let counts: Vec<u32> = Detail::coarsened(4).up_to().map(|d| sides.at(d)).collect();
        assert_eq!(counts, vec![48, 24, 12, 8, 8]);
        assert_eq!(sides.coarsest(), Detail::coarsened(3));
    }

    #[test]
    fn a_shape_already_at_its_least_has_no_coarser_form() {
        assert_eq!(Divisions::new(6, 8).coarsest(), Detail::FINEST);
    }

    #[test]
    fn a_square_in_a_unit_circle_sags_by_one_less_root_half() {
        assert!((sagitta(1.0, 4) - (1.0 - 0.5f32.sqrt())).abs() < 1e-6);
    }
}
