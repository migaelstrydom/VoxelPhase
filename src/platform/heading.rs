//! What a platform turns its nose to: the way it is going, as a creature
//! does, or the heading it was built with, as a deck does.
//!
//! ```text
//!   commanded velocity ─┐
//!   (the seek's, smooth) ├─Facing─► yaw error ──× stiffness, capped──► yaw rate
//!   heading as built ───┘          (from the body's nose)              (DriveIntent::angular_target)
//! ```
//!
//! It asks the motor for a rate of turn and nothing else, so it is as
//! honest as the rest of the drive: a passenger on the deck is carried round
//! by the deck, a deck slewed by a corner that caught on something is turned
//! back, and a motor with no angular authority simply never turns.

use std::f32::consts::{PI, TAU};

use nalgebra::{UnitQuaternion, Vector3};
use specs::{Component, DenseVecStorage};

/// Turns a platform's nose (its body's +Z) to what it faces.
#[derive(Component, Debug, Clone, Copy, PartialEq)]
#[storage(DenseVecStorage)]
pub struct Turning {
    /// The fastest it turns, rad/s.
    pub turn_rate: f32,
    /// How hard it turns, in 1/s: the rate it turns at for each radian it
    /// is off.
    pub stiffness: f32,
    /// What it turns to.
    pub toward: Facing,
}

/// What a platform's nose is kept to. Headings are about the world's up, in
/// radians, from +Z toward +X.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Facing {
    /// The way it travels. Slower than `moving`, m/s, it holds still, so that
    /// a turnaround's pause does not set it spinning after a bearing that is
    /// nothing but noise.
    Travel { moving: f32 },
    /// This heading, wherever it goes.
    Heading(f32),
}

impl Facing {
    /// The heading a platform turned as `facing` has.
    pub fn heading_of(facing: &UnitQuaternion<f32>) -> Self {
        Self::Heading(heading(facing * Vector3::z()))
    }

    /// The heading it wants of a platform sent along at `travel`, if it wants
    /// one.
    fn wanted(&self, travel: Vector3<f32>) -> Option<f32> {
        match *self {
            Self::Travel { moving } => (travel.xz().norm() >= moving).then(|| heading(travel)),
            Self::Heading(heading) => Some(heading),
        }
    }
}

impl Turning {
    /// The rate of turn about the world's up, rad/s (positive turns the nose
    /// from +Z toward +X), that brings a platform turned as `facing` and sent
    /// along at `travel` round the short way.
    pub fn yaw_rate(&self, facing: &UnitQuaternion<f32>, travel: Vector3<f32>) -> f32 {
        self.toward.wanted(travel).map_or(0.0, |wanted| {
            let off = (wanted - heading(facing * Vector3::z()) + PI).rem_euclid(TAU) - PI;
            (off * self.stiffness).clamp(-self.turn_rate, self.turn_rate)
        })
    }
}

/// The heading of `way`.
fn heading(way: Vector3<f32>) -> f32 {
    way.x.atan2(way.z)
}

#[cfg(test)]
mod tests {
    use std::f32::consts::FRAC_PI_2;

    use super::*;

    const TURNING: Turning = Turning {
        turn_rate: 0.6,
        stiffness: 2.0,
        toward: Facing::Travel { moving: 0.3 },
    };

    /// Turned this far from +Z toward +X.
    fn turned(yaw: f32) -> UnitQuaternion<f32> {
        UnitQuaternion::from_axis_angle(&Vector3::y_axis(), yaw)
    }

    #[test]
    fn it_turns_the_short_way_toward_its_travel_and_no_faster_than_it_can() {
        let ahead = UnitQuaternion::identity();
        // Travel off to +X: a positive turn, capped.
        assert_eq!(TURNING.yaw_rate(&ahead, Vector3::new(2.0, 0.0, 0.0)), 0.6);
        assert_eq!(TURNING.yaw_rate(&ahead, Vector3::new(-2.0, 0.0, 0.0)), -0.6);
        // A little off: in proportion.
        let slightly = Vector3::new(0.1f32.sin(), 0.0, 0.1f32.cos()) * 2.0;
        assert!((TURNING.yaw_rate(&ahead, slightly) - 0.2).abs() < 1e-4);
        // Facing −X, travelling +Z: a quarter turn, the positive way.
        let west = turned(-FRAC_PI_2);
        assert!((west * Vector3::z() - Vector3::new(-1.0, 0.0, 0.0)).norm() < 1e-6);
        assert_eq!(TURNING.yaw_rate(&west, Vector3::new(0.0, 0.0, 2.0)), 0.6);
    }

    #[test]
    fn it_holds_its_heading_when_it_is_hardly_moving_or_going_straight_up() {
        let ahead = UnitQuaternion::identity();
        assert_eq!(TURNING.yaw_rate(&ahead, Vector3::new(0.2, 0.0, -0.1)), 0.0);
        assert_eq!(TURNING.yaw_rate(&ahead, Vector3::new(0.0, 3.0, 0.0)), 0.0);
        assert_eq!(TURNING.yaw_rate(&ahead, Vector3::new(0.0, 0.0, 2.0)), 0.0);
    }

    #[test]
    fn it_turns_back_to_a_heading_whichever_way_it_goes() {
        let built = 3.0;
        let kept = Turning {
            toward: Facing::heading_of(&turned(built)),
            ..TURNING
        };
        for travel in [Vector3::zeros(), Vector3::x() * 3.0, Vector3::y() * 3.0] {
            assert!(kept.yaw_rate(&turned(built), travel).abs() < 1e-5);
            assert!((kept.yaw_rate(&turned(built - 0.1), travel) - 0.2).abs() < 1e-4);
            // Across the back, the short way round, and capped.
            assert_eq!(kept.yaw_rate(&turned(built + 0.5), travel), -0.6);
        }
    }
}
