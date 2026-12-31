//! Water as a shallow-water field: one cell per span, depths in cells and
//! discharges on the faces between them.

mod activity;
mod breaking;
mod cells;
mod conduits;
mod currents;
mod dropped;
mod faces;
mod falls;
mod field;
mod fill;
mod flows;
mod foam;
mod fronts;
mod ground;
mod limits;
mod open_sea;
mod pumps;
mod remap;
mod solver;
mod sources;
#[cfg(test)]
pub(super) mod testing;

pub use cells::{ChunkFlow, ChunkWater, FieldCells, CELL_AREA};
pub use conduits::Conduit;
pub use faces::{past_edge, Axis, BoundaryFace, Face, FaceRef, Flight, Inbound, Push, SeaBoundary};
pub use falls::{beside, Fall, Falls};
pub use field::{FieldFrame, FieldLedger, Settled, WaterField, WET_DEPTH};
pub use fill::{pool_seed, SpillLevels};
pub use fronts::Front;
pub use ground::ChunkGround;
pub use pumps::{Jet, PumpId, PumpPlacement};
pub use solver::{FlowParams, StepStats, Stepped};
pub use sources::{Sink, Source};
