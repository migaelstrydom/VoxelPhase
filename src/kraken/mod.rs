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

mod centreline;
mod config;
mod grip;
mod hunt;
mod rig;
mod sea_edge;
mod system;

pub use config::KrakenConfig;
pub use rig::{girth_at, ArmRig, ARM_LENGTH};
pub use system::{Kraken, KrakenArmSystem, KrakenSystem};
