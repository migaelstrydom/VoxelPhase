//! Where an entity stands.

use nalgebra::Isometry3;

use crate::components::{Orientation, Position};

/// The pose of an entity at `position`, turned by `orientation` if it has one.
pub fn pose_of(position: &Position, orientation: Option<&Orientation>) -> Isometry3<f32> {
    let turned = orientation.map(|o| o.0).unwrap_or_default();
    Isometry3::from_parts(position.0.into(), turned)
}
