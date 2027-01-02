//! Fire: bodies that burn from points over their surface, and are destroyed by it, flames standing on each point and the surface charring between them.
//!
//! ```text
//!   a blast, a fire close by ─▶ OnFire ─▶ Burning ──┬─▶ FireLook ─┬─▶ TongueMesh ─▶ flame shader
//!                                (systems) ▲  │     │             └─▶ BurnMap ─▶ surface shader
//!   water puts out, and wets ──────────────┘  │     ├─▶ PlumeSystem    smoke, sparks, ash
//!                                             │     └─▶ FireLightSystem
//!                                             ▼
//!                          joints burn through, blocks crack (fracture, cleave),
//!                          and what has burnt out crumbles and is gone
//! ```
//!
//! A [`Burning`] is how far each of a body's burn points ([`burn_points`],
//! scattered over its look) is through its burning, which takes as long as its
//! [`Tinder`] has it, and when the fire reaches the rest ([`creep`]). How near
//! each is to catching, or how wet, is its [`Warmth`](warmth::Warmth), in the
//! body's [`Kindling`]. Everything seen of a fire, and everything it does, is
//! read off those points; [`FireLook`] keeps what only drawing it needs.
//! `systems` has the order.

pub mod burn_map;
pub mod burn_points;
pub mod burning;
pub mod components;
pub mod creep;
pub mod draught;
pub mod flames;
pub mod kindling;
pub mod look;
pub mod steam;
pub mod systems;
pub mod tinder;
pub mod tongues;
pub mod warmth;
pub mod wetting;

#[cfg(all(test, feature = "fire_scenarios"))]
mod scenarios;
#[cfg(test)]
pub mod testing;

pub use burn_map::{BurnMap, PackedCell, BURN_MAP_CELLS};
pub use burn_points::BurnPoint;
pub use burning::Burning;
pub use kindling::Kindling;
pub use look::FireLook;
pub use tinder::Tinder;
pub use tongues::TongueMesh;
