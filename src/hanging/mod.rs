//! Things hung from something that can fall: a body on a ball joint or an axle, let go once what it hangs from gives way.
//!
//! ```text
//!   Hanging (on the hung body) ── hook: a collider of the body it hangs from
//!        │ HangSystem, each frame, after the breaks
//!        ├─ the hook has stirred ──▶ the joint's anchor moved along with it
//!        ├─ the body is out of plumb ──▶ kept awake, so it swings to rest
//!        └─ the hook is gone, or well off where it was ──▶ the joint removed
//! ```
//!
//! The joint's other end is the world, not the hook's body, though it follows
//! the hook. A joint between two bodies keeps both awake for good, and with
//! them all they stand on; one to the world lets a hung body sleep once it is
//! still. So the hook's body never feels the weight that hangs from it.

mod component;
mod system;

pub use component::Hanging;
pub use system::HangSystem;
