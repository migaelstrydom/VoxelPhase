//! What a grenade is in.

use nalgebra::Point3;

use crate::water::WaterQuery;

/// What surrounds a point.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Medium {
    /// In the open, the air of a fall or its spray included.
    Air,
    /// Below the surface of standing or running water.
    Water,
}

impl Medium {
    /// What surrounds `point`, which is in no solid, in a level whose water is
    /// `water`, if it has any.
    pub fn at(point: Point3<f32>, water: Option<WaterQuery<'_>>) -> Self {
        match water.and_then(|water| water.surface_over(point)) {
            Some(_) => Self::Water,
            None => Self::Air,
        }
    }
}
