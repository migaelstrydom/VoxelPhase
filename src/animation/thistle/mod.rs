//! A flying thistle's rig: petals that sweep back in flight, spread as it
//! stops, shiver when it is struck and fold off what they would run into; and
//! beaded tendrils that stream behind.
//!
//! ```text
//!   Velocity ──────────────► Felt ──► ThistleRig::advance ──► pose ──► PosedModel
//!   Player ───(treads on)──►  ▲        ├─ PetalRow: a spring to a petal
//!   PhysicsWorld ─(blows)──►  │        └─ Tendril:  a joint to a bead, each
//!   feelers, a ray to a petal ┘                     following the one before
//! ```
//!
//! Every part is rigid: only poses change from frame to frame. The rig only
//! draws: the body is whatever moves it, and nothing it moves collides.

mod petals;
mod rig;
mod system;
mod tendrils;

pub use petals::{Petal, PetalRoom, PetalRow};
pub use rig::{Blow, Feeler, Felt, ThistleRig};
pub use system::ThistleRigSystem;
pub use tendrils::Tendril;
