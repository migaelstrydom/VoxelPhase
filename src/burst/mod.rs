//! Bursting: a body full of juice (a giant fruit) that a hard blow splits
//! or bursts, flinging its flesh and leaving its stain.
//!
//! ```text
//!   PhysicsWorld::hits_on / shoves_on ──▶ Blow::hardest ──▶ Verdict
//!                                                             │
//!     Splits ── Rind::Split, juice squeezed where it struck ◀─┤
//!               and its SplitLook, if it has one;             │
//!               then, rolling, a Leak: a blot once a turn     │
//!               where the split meets the ground, a smear     │
//!               between, until it runs dry                    │
//!     Bursts ── splat (Stains), pieces as flinders that each ◀┘
//!               leave a gobbet, a spray of juice, and its husk's
//!               pieces, if it has one, as bodies; body removed
//! ```

mod blow;
mod burstable;
mod husk;
mod leak;
mod scatter;
mod system;

pub use blow::{Blow, Verdict};
pub use burstable::{BurstShape, BurstThresholds, Burstable, Juice, Rind, SplitLook};
pub use husk::{Bursting, HuskPiece};
pub use leak::{Leak, Rolling};
pub use system::BurstSystem;
