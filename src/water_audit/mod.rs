//! Whether a level's water holds together and is drawn whole, a frame at a time, for the tools that run it: `water_fuzz`, `water_viewer --seams` and the game itself in `character_viewer --audit-water`.

mod audit;
mod faults;
mod torn;

#[cfg(all(test, feature = "water_scenarios"))]
mod tests;

pub use audit::WaterAudit;
pub use faults::{field_faults, ground_faults, mesh_faults};
pub use torn::{SeamAudit, Torn};
