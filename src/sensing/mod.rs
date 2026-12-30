//! Generic sensing system for terrain probes.
//!
//! This module provides terrain sensing without any knowledge of what
//! the probes are used for. The probe system executes probes and returns
//! results - interpretation is left to the caller.

mod bodies;
mod probe;
mod system;

pub use bodies::BodiesExcept;
pub use probe::{
    ContactCandidate, ContactCandidates, Probe, ProbeHit, ProbeSet, ProbeTarget, SensorSet,
};
pub use system::SensorProbeSystem;
