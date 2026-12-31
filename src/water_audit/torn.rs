//! Where the drawn surface does not run on, summed over a run.

use std::fmt;

use crate::rendering::water::{gaps, Gap, GapKind, RiverMesh};
use crate::terrain::TerrainWorld;
use crate::water::WaterWorld;

/// How far down one must look through a hole for it to be seen, m.
const SEEN: f32 = 0.05;

/// What of the drawn surface did not run on, over some frames.
#[derive(Debug, Clone, Default)]
pub struct Torn {
    pub frames: usize,
    /// Frames with a hole tall enough to be seen.
    pub torn: usize,
    /// What stood open, summed over the frames, m².
    area: f64,
    /// Stretches of edge a ripple would part, summed over the frames.
    parted: usize,
    /// The tallest hole, and when it was, s.
    pub worst: Option<(f32, Gap)>,
}

impl Torn {
    fn add(&mut self, time: f32, gaps: &[Gap]) {
        self.frames += 1;
        self.torn += gaps.iter().any(|gap| gap.tall > SEEN) as usize;
        for &gap in gaps {
            self.area += (gap.wide * gap.tall) as f64;
            self.parted += (gap.kind == GapKind::Loose) as usize;
            if gap.tall > self.worst.map_or(0.0, |(_, worst)| worst.tall) {
                self.worst = Some((time, gap));
            }
        }
    }

    /// How much stood open in a frame, on average, m².
    pub fn open(&self) -> f64 {
        self.area / self.frames.max(1) as f64
    }

    /// Stretches of edge a ripple would part in a frame, on average.
    pub fn loose(&self) -> f64 {
        self.parted as f64 / self.frames.max(1) as f64
    }

    /// The share of frames with a hole that is seen.
    pub fn torn_share(&self) -> f64 {
        self.torn as f64 / self.frames.max(1) as f64
    }
}

impl fmt::Display for Torn {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "torn in {:>5.1} % of {} frames, {:.4} m² open and {:.1} edges loose a frame",
            100.0 * self.torn_share(),
            self.frames,
            self.open(),
            self.loose()
        )?;
        if let Some((time, gap)) = self.worst {
            write!(
                f,
                "; tallest {:.2} m, at {time:.2} s at ({:.2}, {:.2}, {:.2})",
                gap.tall, gap.at.x, gap.at.y, gap.at.z
            )?;
        }
        Ok(())
    }
}

/// The drawn surface looked over for holes, a frame at a time, as a blast
/// goes by:
///
/// ```text
///   carved       the ground is still drawn as it was, and so is the water:
///                nothing new to see, and nothing is looked at
///   dug          the crater is drawn, the water not yet carried over it:
///                `following`
///   caught up    the water knows the ground it is drawn over: `settled`
/// ```
#[derive(Debug, Clone, Default)]
pub struct SeamAudit {
    pub settled: Torn,
    pub following: Torn,
}

impl SeamAudit {
    /// Look over `mesh`, `water`'s as drawn over `terrain` at `time`, s.
    pub fn look(
        &mut self,
        time: f32,
        mesh: &RiverMesh,
        water: &WaterWorld,
        terrain: &TerrainWorld,
    ) {
        if !terrain.surface_is_current() {
            return;
        }
        let torn = if water.is_behind() {
            &mut self.following
        } else {
            &mut self.settled
        };
        torn.add(time, &gaps(mesh, water, terrain));
    }
}
