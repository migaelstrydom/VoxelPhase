//! Harm: how hard a body was struck, the player's or a creature's, read
//! from the physics' hits and shoves and judged in three bands: light
//! (shoved, and staggered if it was no landing or bump of the body's own),
//! heavy (knocked down, for longer the harder the
//! blow) and deadly (knocked down, and a beat later the room restarts or the
//! creature dies). A shove, a blast's or a creature's punch, is heavy at
//! worst: it kills only by what it throws the body into. There is no health.
//! Design: `docs/GAME_DESIGN.md` *Harm*; the meter it reads:
//! `docs/IMPACT_METER.md`.
//!
//! ```text
//!   PhysicsWorld::hits_on, shoves_on ─► Blow ─► Band ─► Harm
//!                                                        ├─ staggering ─► CharacterControlSystem ─► DriveIntent::slack
//!                                                        ├─ knock ─► CharacterControlSystem ─► LocomotionState::Down
//!                                                        └─ dying runs out ─► Death
//!                                                             ├─ the player's: LevelRestart
//!                                                             └─ a creature's: damage::Dead
//! ```
//!
//! A blow is judged by how sudden a stop it was: its change of speed over
//! what it was spread across (`Blow::sudden`). A body braced for it, moving
//! into it while in control, spreads it over its limbs.

mod blow;
mod component;
mod config;
mod system;

#[cfg(test)]
mod tests;

pub use blow::{Band, Blow};
pub use component::{Death, Harm};
pub use config::{HarmConfig, FLESH_GIVE};
pub use system::{worst_blow, HarmSystem};
