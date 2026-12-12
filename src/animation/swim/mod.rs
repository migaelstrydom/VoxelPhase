//! A small swimmer drawn swimming: a wave run down its body and whatever
//! trails from it, and whatever it holds out at its sides flapped, both in
//! time with the beat its locomotion keeps and harder the faster it goes.
//!
//! ```text
//!   Swimmer::beat_phase ─┐
//!   Velocity ──effort────┴─► SwimRig::shape(Stroke) ─► ProceduralMesh
//!                            (its finest mesh, as sculpted, reshaped)
//!   body pose, dt ─────────► SwimRig::follow: streamers (TrailState)
//!                            trail behind; shape bends them along
//!   camera far ────────────► ModelInstance: still, at its distance's detail
//! ```
//!
//! For the decorative swimmers (the fish, the shieldback), which are many and
//! cheap: one rest mesh a slot, every vertex moved by a rule of where it
//! lies, no bones; a streamer is a chain led by its root (`trail`). Only those near the camera are reshaped: one too far
//! off to be seen moving is drawn still, as cheap as any prop. The rig only
//! draws: the body is whatever moves it.

mod rig;
mod stroke;
mod system;
mod trail;

pub use rig::SwimRig;
pub use stroke::{Flap, Stroke, Wave};
pub use system::SwimRigSystem;
pub use trail::TrailLine;
