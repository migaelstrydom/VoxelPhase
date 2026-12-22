//! A giant pomegranate: a leathery ball with a crown, that a firm knock
//! cracks open on its seeds and a hard one bursts into rind and seeds.
//!
//! ```text
//!   Rind (the ball's skin) ──cut along jagged cracks──▶ Patch
//!     ├─ whole   the skin in one, the crown on it
//!     ├─ cracked the cracks from the crown gaping, seeds in them
//!     └─ broken  a piece each: crown, four shoulders, four of the bowl
//!   PomegranateDef ──spawn──▶ WeightedBall, crown up, Burstable:
//!                  splits ──▶ the cracked look
//!                  bursts ──▶ the pieces as its husk, the seeds as flinders
//! ```
//!
//! `visual_bench pomegranate` shows it whole, cracked and broken.

mod def;
mod form;
mod rind;

pub(crate) use def::sculptures;
pub use def::PomegranateDef;
