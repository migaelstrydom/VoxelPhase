//! What the rest of the game says to fire, and is told by it, as ECS
//! components.

use nalgebra::{Point3, Vector3};
use specs::{Component, NullStorage, VecStorage};

/// Catches fire when a blast reaches it or something burns beside it, and is
/// destroyed by it. What of it burns as leaves and what as wood is read from
/// its look.
#[derive(Component, Debug, Default)]
#[storage(NullStorage)]
pub struct Flammable;

/// On fire. `BurnSystem` gives it a [`Burning`](super::Burning), which says
/// where on it the fire is.
#[derive(Component, Clone, Copy, Debug)]
#[storage(VecStorage)]
pub enum OnFire {
    /// Caught, and burning until nothing is left.
    Caught {
        /// Where in the world the fire reached it from.
        from: Point3<f32>,
    },
    /// Kept fed in its [`FireSeat`] for as long as it has this: a brazier's.
    Tended,
}

/// Where on its entity a tended fire burns: the bowl of a brazier, not the
/// brazier.
#[derive(Component, Clone, Copy, Debug)]
#[storage(VecStorage)]
pub struct FireSeat {
    /// The middle of the fire's base, in the entity's frame, m.
    pub base: Vector3<f32>,
    /// The fire's extent: width, height and depth, m.
    pub size: Vector3<f32>,
}

impl FireSeat {
    /// The point its light seems to come from, in the entity's frame: low
    /// in the flame, where it is brightest.
    pub fn light_offset(&self) -> Vector3<f32> {
        self.base + Vector3::new(0.0, self.size.y * 0.3, 0.0)
    }

    /// How far its light reaches.
    pub fn light_range(&self) -> f32 {
        self.size.x.max(self.size.z) * LIGHT_RANGE_PER_WIDTH
    }
}

/// Reach of a seated fire's light for each metre of the fire's width.
const LIGHT_RANGE_PER_WIDTH: f32 = 14.0;
