//! A charge going out under water: bubbles where it lay, flecks and a puff
//! where they come up, and nothing else.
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
