//! Fire's ECS systems.
//!
//! ```text
//!   Explosion ─▶ FireIgnitionSystem ─┐
//!   a fire close by ─▶ Kindling ─▶ FireSpreadSystem ─┴▶ OnFire
//!                                                         │
//!        ┌──────────────── Burning ◀── BurnSystem ◀───────┘
//!        ▼                    ▲            └─▶ a body burnt up is removed
//!   BurnThroughSystem ─▶ bonds give way, blocks crack
//!                             │
//!   FractureSystem ─PieceSplit▶ FireShareSystem: each piece its share
//! ```

mod burn;
mod burn_through;
mod ignition;
mod pose;
mod share;
mod spread;

pub use burn::BurnSystem;
pub use burn_through::BurnThroughSystem;
pub use ignition::FireIgnitionSystem;
pub use pose::pose_of;
pub use share::FireShareSystem;
pub use spread::{FireSpreadSystem, Kindling};
