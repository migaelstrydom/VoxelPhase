//! A charge going out under water: a ball of steam where it lay, bubbles
//! round it, flecks and a puff where they come up, and nothing else.
//!
//! ```text
//!   Fizzle (an entity, made by anything) ──▶ FizzleSystem ──▶ ParticlePool
//!                                                 ▲
//!                            WaterQuery ── the surface over it
//! ```

mod component;
mod look;
mod system;

pub use component::Fizzle;
pub use system::FizzleSystem;
