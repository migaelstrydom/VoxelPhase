//! Fire's ECS systems.
//!
//! ```text
//!   Explosion ─▶ FireIgnitionSystem ─────────────────┐
//!   a fire close by ─▶ Kindling ─▶ FireSpreadSystem ─┴▶ OnFire
//!                          ▲                              │
//!   WaterWorld ─▶ DouseSystem ──┐                         ▼
//!                               ▼                     BurnSystem ─▶ a body burnt up is removed
//!        ┌─────────────────── Burning ◀───────────────────┘
//!        │                  ▲   ├─▶ FireLookSystem ──▶ FireLook
//!        ▼                  │   ├─▶ PlumeSystem ─────▶ smoke, sparks, ash
//!   BurnThroughSystem       │   └─▶ FireLightSystem ─▶ PointLight
//!     │ bonds give way,     │
//!     │ blocks crack        │
//!     ▼                     │
//!   FractureSystem ─PieceSplit▶ FireShareSystem: each piece its share
//! ```

mod burn;
mod burn_through;
mod douse;
mod fuel;
mod ignition;
mod light;
mod look;
mod plume;
mod share;
mod spread;

pub use burn::BurnSystem;
pub use burn_through::BurnThroughSystem;
pub use douse::DouseSystem;
pub use ignition::FireIgnitionSystem;
pub use light::{FireLight, FireLightSystem};
pub use look::FireLookSystem;
pub use plume::PlumeSystem;
pub use share::FireShareSystem;
pub use spread::FireSpreadSystem;
