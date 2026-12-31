//! Every check on a frame of water, kept over a run.

use std::fmt;

use crate::rendering::water::RiverMesh;
use crate::terrain::TerrainWorld;
use crate::water::WaterWorld;

use super::faults::{field_faults, ground_faults, mesh_faults};
use super::torn::SeamAudit;

/// Faults a report lists; more are only counted.
const LISTED: usize = 8;

/// What was found over a run.
#[derive(Debug, Clone, Default)]
pub struct WaterAudit {
    /// Every fault, and when it was, s.
    pub faults: Vec<(f32, String)>,
    /// Where the drawn surface did not run on.
    pub seams: SeamAudit,
}

impl WaterAudit {
    /// Check the frame at `time`, s: `water` over `terrain`, drawn as `mesh`.
    pub fn look(
        &mut self,
        time: f32,
        mesh: &RiverMesh,
        water: &WaterWorld,
        terrain: &TerrainWorld,
    ) {
        let found = field_faults(water)
            .into_iter()
            .chain(mesh_faults(mesh, water));
        self.faults.extend(found.map(|fault| (time, fault)));
        self.seams.look(time, mesh, water, terrain);
    }
    /// Check at the end of a run, at `time`, s, that `water` has taken in all
    /// that was done to `terrain`, unless it still had a blast to follow.
    pub fn close(&mut self, time: f32, water: &WaterWorld, terrain: &TerrainWorld) {
        if terrain.surface_is_current() && !water.is_behind() {
            let left = ground_faults(water, terrain);
            self.faults
                .extend(left.into_iter().map(|fault| (time, fault)));
        }
    }

    pub fn is_sound(&self) -> bool {
        self.faults.is_empty()
    }
}

impl fmt::Display for WaterAudit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(f, "  settled    {}", self.seams.settled)?;
        if self.seams.following.frames > 0 {
            writeln!(f, "  following  {}", self.seams.following)?;
        }
        writeln!(f, "  {} faults", self.faults.len())?;
        for (time, fault) in self.faults.iter().take(LISTED) {
            writeln!(f, "  t {time:.2}: {fault}")?;
        }
        Ok(())
    }
}
