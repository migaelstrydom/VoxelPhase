//! A shock that runs out along the ground in a ring, and knocks about
//! whatever stands in its way.
//!
//! ```text
//!   ShockRing::set_off ─▶ ShockRingSystem, each frame
//!                           │
//!                           ├─ ShockRing::advance ─▶ Ray: the ground felt a
//!                           │                        step ahead (`Land`), up
//!                           │                        to a wall, a drop or
//!                           │                        water
//!                           ├─ ShockRing::struck ──▶ PhysicsWorld::strike
//!                           │                        ─▶ harm and burst judge it
//!                           └─ dust::raise ────────▶ ParticlePool
//! ```
//!
//! Whoever sets one off says how fast it runs, how far, and how hard it hits
//! ([`ShockRingConfig`]). It runs along the terrain and static bodies, and
//! strikes what is loose on them, once: not a body held to the ground, and one
//! in the air is passed under. Nothing dynamic shelters anybody from it.

mod dust;
mod land;
mod ring;
mod system;

pub use ring::{ShockRing, ShockRingConfig};
pub use system::ShockRingSystem;
