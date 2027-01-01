//! What the fire tests burn.

use nalgebra::{Point3, Vector3};

use super::burn_points::BurnPoint;
use super::tinder::Tinder;

/// A wooden post `height` tall standing at the origin, its points 0.1 m
/// apart, lowest first.
pub fn post(height: f32) -> Vec<BurnPoint> {
    let count = (height / 0.1).round() as usize;
    (0..=count)
        .map(|i| point(Point3::new(0.0, i as f32 * 0.1, 0.0)))
        .collect()
}

/// A point of wood at `position`, 0.1 m from the next.
pub fn point(position: Point3<f32>) -> BurnPoint {
    BurnPoint {
        position,
        normal: Vector3::x(),
        tinder: Tinder::Wood,
        spacing: 0.1,
        seed: 0.2,
        patch: 0.2,
    }
}
