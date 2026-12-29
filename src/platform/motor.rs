//! The motor a deck patrols under: how hard it may push the deck, and how hard
//! it may turn it.

use nalgebra::Vector3;

use crate::drive::Actuator;

/// What a deck's motor can do to it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeckMotor {
    /// The most it changes the deck's velocity by, m/s².
    pub accel: f32,
    /// The most it changes the deck's spin about the world's up by, rad/s².
    pub turn_accel: f32,
}

impl DeckMotor {
    /// Must clear gravity with room to spare, or the deck sags on every upward
    /// leg; the lower it is, the more a heavy load drags the patrol off its
    /// cruise speed.
    pub const ACCEL: f32 = 40.0;

    /// How many times over it can turn a deck held by the friction of a corner
    /// its own push digs into a stop.
    const TURN_MARGIN: f32 = 1.5;

    /// The motor of a box deck with these half extents and this coefficient of
    /// friction.
    ///
    /// It holds the deck to its heading firmly: a knock is stopped within a
    /// few degrees. The turn it is given is what gets a deck square again that
    /// lies turned against a stop. There the push, `ACCEL` for each kilogram,
    /// presses a corner `r` out from the centre into the stop, whose friction
    /// resists with up to `μ · ACCEL · r` for each kilogram; the deck's inertia
    /// about its up axis is `r² / 3` for each.
    pub fn of_deck(half_extents: &Vector3<f32>, friction: f32) -> Self {
        let r = half_extents.x.hypot(half_extents.z);
        Self {
            accel: Self::ACCEL,
            turn_accel: Self::TURN_MARGIN * 3.0 * friction * Self::ACCEL / r,
        }
    }

    pub fn actuator(&self) -> Actuator {
        Actuator::medium(self.accel, self.turn_accel)
    }
}
