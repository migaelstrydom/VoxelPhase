//! Fire-related ECS components.

use nalgebra::{Point3, UnitQuaternion, Vector3};
use specs::{Component, NullStorage, VecStorage};

/// Catches fire when a blast reaches it. What of it burns as leaves and what
/// as wood is read from its look (`BurnSystem`).
#[derive(Component, Debug, Default)]
#[storage(NullStorage)]
pub struct Flammable;

/// On fire. `BurnSystem` gives it a [`Burning`](super::Burning), which says
/// where on it the fire is, and takes this away when that is out.
#[derive(Component, Clone, Debug)]
#[storage(VecStorage)]
pub struct OnFire {
    /// Time the fire has been burning, s.
    pub burn_time: f32,
    /// Where in the world the fire reached it from: the blast that lit it.
    /// `None` for a fire tended in its [`FireSeat`], which never burns out.
    pub from: Option<Point3<f32>>,
}

impl OnFire {
    /// A fire that caught from a blast at `from`.
    pub fn caught(from: Point3<f32>) -> Self {
        Self {
            burn_time: 0.0,
            from: Some(from),
        }
    }

    /// A fire that is kept fed and never burns out: a brazier's.
    pub fn everlasting() -> Self {
        Self {
            burn_time: 0.0,
            from: None,
        }
    }
}

/// Where on its entity a fire burns, when that is not the whole body: the
/// bowl of a brazier, not the brazier.
///
/// Without one, a burning body's fire fills its bounds from its origin up.
#[derive(Component, Clone, Copy, Debug)]
#[storage(VecStorage)]
pub struct FireSeat {
    /// The middle of the fire's base, in the entity's frame, m.
    pub base: Vector3<f32>,
    /// The fire's volume: width, height and depth, m.
    pub size: Vector3<f32>,
}

impl FireSeat {
    /// Where its base is in the world, for an entity at `position` turned by
    /// `orientation`.
    pub fn world_base(
        &self,
        position: Vector3<f32>,
        orientation: UnitQuaternion<f32>,
    ) -> Vector3<f32> {
        position + orientation * self.base
    }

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
