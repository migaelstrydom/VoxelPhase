//! Bursting: a body full of juice (a giant fruit) that a hard blow splits
//! or bursts, flinging its flesh and leaving its stain.
//!
//! ```text
//!   PhysicsWorld::hits_on / shoves_on ──▶ Blow::hardest ──▶ Verdict
//!                                                             │
//!     Splits ── Rind::Split, juice squeezed where it struck ◀─┤
//!               then, rolling, a Leak: a blot once a turn     │
//!               where the split meets the ground, a smear     │
//!               between, until it runs dry                    │
//!     Bursts ── splat (Stains), pieces as flinders that each ◀┘
//!               leave a gobbet, a spray of juice, the Husk left
//!               lying in the splat until it washes thin; body removed
//! ```

mod blow;
mod burstable;
mod husk;
mod leak;
mod scatter;
mod system;

pub use blow::{Blow, Verdict};
pub use burstable::{BurstShape, BurstThresholds, Burstable, Juice, Rind};
pub use husk::{Husk, HuskSystem};
pub use leak::{Leak, Rolling};
pub use system::BurstSystem;
