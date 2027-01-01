//! Fire's ECS systems.
//!
//! ```text
//!   Explosion ─▶ FireIgnitionSystem ─┐
//!   a fire close by ─▶ Kindling ─▶ FireSpreadSystem ─┴▶ OnFire
//!                                                         │
//!        ┌──────────────── Burning ◀── BurnSystem ◀───────┘
//!        │                  ▲   │       └─▶ a body burnt up is removed
//!        ▼                  │   ├─▶ FireLookSystem ──▶ FireLook
//!   BurnThroughSystem       │   ├─▶ PlumeSystem ─────▶ smoke, sparks, ash
//!     │ bonds give way,     │   └─▶ FireLightSystem ─▶ PointLight
//!     │ blocks crack        │
//!     ▼                     │
//!   FractureSystem ─PieceSplit▶ FireShareSystem: each piece its share
//! ```

mod burn;
mod burn_through;
mod ignition;
mod light;
mod look;
mod plume;
mod share;
mod spread;

pub use burn::BurnSystem;
pub use burn_through::BurnThroughSystem;
pub use ignition::FireIgnitionSystem;
pub use light::{FireLight, FireLightSystem};
pub use look::FireLookSystem;
pub use plume::PlumeSystem;
pub use share::FireShareSystem;
pub use spread::FireSpreadSystem;
