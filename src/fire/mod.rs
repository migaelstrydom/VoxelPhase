//! Fire: bodies that burn from points over their surface, flames standing on each and the surface charring between them.
//!
//! ```text
//!   Explosion ─▶ FireIgnitionSystem ─▶ OnFire ─▶ BurnSystem ─▶ Burning
//!                                                                │
//!             PlumeSystem ─▶ ParticlePool    smoke, sparks ◀────┤
//!             TongueMesh ─▶ flame shader (blended, blooms) ◀─────┤
//!             BurnMap ─▶ burn table ─▶ surface shader ◀──────────┘
//! ```
//!
//! `pipeline`, `renderer` and `volume` are the volumetric simulation this
//! replaces. Nothing lights one any more; they go once the new look is
//! settled.

pub mod burn_map;
pub mod burn_points;
pub mod burning;
pub mod components;
pub mod draught;
pub mod light;
pub mod pipeline;
pub mod plume;
pub mod renderer;
pub mod systems;
pub mod tinder;
pub mod tongues;
pub mod volume;

pub use burn_map::{BurnCell, BurnMap, BURN_MAP_CELLS, BURN_MAP_SIDE};
pub use burn_points::{BurnPoint, BurnPoints};
pub use burning::Burning;
pub use tinder::Tinder;
pub use tongues::TongueMesh;
