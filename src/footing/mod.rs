//! What holds things to the ground: the footings a body stands on, each lost with its ground, and the rule by which what is left of them still carries it.
//!
//! ```text
//!   a solid and the ground ──▶ Bed (how it stands in it) ──▶ Footing, a weld
//!                                                              │
//!   TerrainAnchored: the footings a body stands on ◀───────────┘
//!        │  ground gone, or pieces split off
//!        ▼
//!   TerrainAnchorSystem ── ToppleRule ──▶ stands
//!                                    ├──▶ creaks a while (dust), then falls
//!                                    └──▶ falls: let go of
//! ```
//!
//! Nothing here knows what it is that stands. A thing on one footing (a
//! fence post, a tree) is let go of with its ground; one that may stand on
//! what is left gives each footing its outline.

mod bed;
mod components;
#[cfg(all(test, feature = "physics_scenarios"))]
mod scenarios;
mod support;
mod systems;

pub use bed::{Bed, BEDDED};
pub use components::{Footing, TerrainAnchored};
pub use support::{Held, Outline, ToppleRule, Verdict};
pub use systems::{AnchorShareSystem, TerrainAnchorSystem};
