//! A character's capsule stood at a point: how far it is from what
//! collides and from what is drawn.

use nalgebra::{Isometry3, Point3, Vector3};

use crate::character::LocomotionConfig;

/// How many balls up its axis a capsule is judged as.
const BALLS: usize = 9;

/// A character's capsule, upright, by where its middle is in the world.
#[derive(Debug, Clone, Copy)]
pub struct Stand {
    pub at: Point3<f32>,
    radius: f32,
    /// How far each way from its middle its axis runs between its round
    /// ends.
    reach: f32,
}

impl Stand {
    /// The player's capsule with its middle at `at`.
    pub fn player(at: Point3<f32>) -> Self {
        let config = LocomotionConfig::default();
        Self {
            at,
            radius: config.collider_radius,
            reach: config.collider_half_height - config.collider_radius,
        }
    }

    /// How far the capsule is from a solid whose frame in the world is
    /// `to_world`, `outside` saying how far outside it a point of that
    /// frame is, m: nothing if it rests on it, negative if it is sunk in.
    pub fn clearance(
        &self,
        to_world: &Isometry3<f32>,
        outside: impl Fn(Point3<f32>) -> f32,
    ) -> f32 {
        (0..BALLS)
            .map(|ball| {
                let up = self.reach * (2.0 * ball as f32 / (BALLS - 1) as f32 - 1.0);
                let centre = to_world.inverse_transform_point(&(self.at + Vector3::y() * up));
                outside(centre) - self.radius
            })
            .fold(f32::INFINITY, f32::min)
    }
}
