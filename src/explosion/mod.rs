//! Explosion system for handling detonations and their effects.
//!
//! This module provides components and systems for explosions that
//! destroy terrain and apply knockback to entities.

mod aftermath;
mod components;
pub mod systems;
pub mod visuals;

pub use aftermath::{Aftermath, AftermathQueue, AftermathSystem};
pub use components::{grenade_pressure, Explosion};
pub use systems::ExplosionSystem;
pub use visuals::{BlastLight, BlastLightSpec, BlastLightSystem, ExplosionVisuals, Stage};
