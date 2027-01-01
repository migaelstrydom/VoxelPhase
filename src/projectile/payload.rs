//! What a grenade comes to once it is spent: what kind of grenade it is, as
//! data.
//!
//! ```text
//!   Payload ──outcome(Medium)──▶ Outcome ──begin──▶ an entity of its own,
//!                                                   which the outcome's own
//!                                                   system carries out
//! ```

use nalgebra::Point3;
use specs::{Builder, Entity};

use super::medium::Medium;
use crate::explosion::Explosion;
use crate::fizzle::Fizzle;

/// What a grenade comes to, by what it is in when it is spent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Payload {
    /// What comes of it in the open.
    pub in_air: Outcome,
    /// What comes of it under water.
    pub in_water: Outcome,
}

impl Payload {
    /// What this grenade comes to in `medium`.
    pub fn outcome(&self, medium: Medium) -> Outcome {
        match medium {
            Medium::Air => self.in_air,
            Medium::Water => self.in_water,
        }
    }
}

impl Default for Payload {
    /// A charge of powder: it blasts, and water puts it out.
    fn default() -> Self {
        Self {
            in_air: Outcome::Blast,
            in_water: Outcome::Fizzle,
        }
    }
}

/// What can come of a grenade.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// It explodes.
    Blast,
    /// It goes out.
    Fizzle,
}

impl Outcome {
    /// Begin this outcome at `at`, as the entity `builder` makes.
    pub fn begin<B: Builder>(self, builder: B, at: Point3<f32>) -> Entity {
        match self {
            Self::Blast => builder.with(Explosion::new(at)),
            Self::Fizzle => builder.with(Fizzle::new(at)),
        }
        .build()
    }
}
