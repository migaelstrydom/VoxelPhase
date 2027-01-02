//! The kraken: what keeps the edge of the sea. One arm of it reaches up out
//! of the deep for a player who swims out to where the map ends, and drowns
//! them, where they would have swum off the edge of the water.
//!
//! ```text
//!   Immersion, SeaEdge ─▶ Quarry ─▶ Hunt ─┬─▶ Grip: a joint that carries the quarry under
//!                                         ├─▶ drowned ─▶ LevelRestart
//!                                         └─▶ Reach ─▶ Centreline ─▶ ArmRig ─▶ ProceduralMesh
//! ```
//!
//! `KrakenSystem` decides and holds, before the physics step; `KrakenArmSystem`
//! draws the arm after it, where the step has left the quarry. A level with a
//! sea has one (`Level::kraken`); its look is `app::creatures::KrakenDef`.

mod arm;
mod centreline;
mod component;
mod config;
mod grip;
mod hunt;
mod quarry;
mod rig;
mod sea_edge;
mod system;
#[cfg(test)]
mod testing;

pub use arm::{girth_at, ARM_LENGTH};
pub use component::Kraken;
pub use config::KrakenConfig;
pub use rig::ArmRig;
pub use system::{KrakenArmSystem, KrakenSystem};
