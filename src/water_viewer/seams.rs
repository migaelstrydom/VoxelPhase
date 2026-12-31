//! Whether a scenario's water is drawn whole: its surface as the game would
//! have it on screen, audited every frame for places where it does not run
//! on (`rendering::water::gaps`).

use crate::rendering::water::{gaps, Gap, GapKind, RiverParts};
use crate::water::WaterWorld;

use super::driver::{apply, TICK_RATE};
use super::scenario::Scenario;

/// How long after a scenario's last beat its surface is still audited, s:
/// what parts it is a blast, and the torrent the blast lets loose.
const AFTERMATH: f32 = 15.0;

/// How far down one must look through a hole for it to be seen, m.
const SEEN: f32 = 0.05;

/// What the audit found over a scenario.
#[derive(Debug, Clone, Default)]
pub struct Seams {
    pub scenario: &'static str,
    pub frames: usize,
    /// Frames with a hole tall enough to be seen.
    pub torn: usize,
    /// How much stands open in a frame, on average, m².
    pub open: f64,
    /// Stretches of edge a ripple would part, in a frame, on average.
    pub loose: f64,
    /// The tallest hole, and when it was, s.
    pub worst: Option<(f32, Gap)>,
}

impl Seams {
    /// The share of frames with a hole that is seen.
    pub fn torn_share(&self) -> f64 {
        self.torn as f64 / self.frames.max(1) as f64
    }
}

impl std::fmt::Display for Seams {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "{:<16} torn in {:>5.1} % of {} frames, {:.4} m² open and {:.1} edges loose a frame",
            self.scenario,
            100.0 * self.torn_share(),
            self.frames,
            self.open,
            self.loose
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

/// Run `scenario` as the game runs its water, until its last blast is well
/// past, and audit every frame of it.
pub fn seams(scenario: &Scenario) -> Result<Seams, String> {
    let (level, mut terrain) = scenario.terrain()?;
    let config =
        (level.water.as_ref()).ok_or_else(|| format!("scenario {} has no water", scenario.name))?;
    let mut water = WaterWorld::from_config(config, &terrain);
    let mut parts = RiverParts::default();
    let mut beats = scenario.beats.clone();
    beats.sort_by(|a, b| a.at.total_cmp(&b.at));
    let last = beats.last().map_or(0.0, |beat| beat.at);
    let seconds = scenario.duration.min(last + AFTERMATH);
    let mut beats = beats.into_iter().peekable();
    let mut found = Seams {
        scenario: scenario.name,
        ..Seams::default()
    };
    let dt = 1.0 / TICK_RATE;
    for tick in 1..=(seconds * TICK_RATE).round() as usize {
        let time = tick as f32 * dt;
        while let Some(beat) = beats.next_if(|beat| beat.at <= time) {
            apply(&mut terrain, beat.action);
        }
        terrain.update();
        water.on_terrain_update(&terrain);
        water.step(dt);
        parts.sync(&water);
        found.frames += 1;
        let gaps = gaps(parts.mesh(), &water, &terrain);
        found.torn += gaps.iter().any(|gap| gap.tall > SEEN) as usize;
        for gap in gaps {
            found.open += (gap.wide * gap.tall) as f64;
            found.loose += (gap.kind == GapKind::Loose) as u32 as f64;
            if gap.tall > found.worst.map_or(0.0, |(_, worst)| worst.tall) {
                found.worst = Some((time, gap));
            }
        }
    }
    let frames = found.frames.max(1) as f64;
    found.open /= frames;
    found.loose /= frames;
    Ok(found)
}

#[cfg(all(test, feature = "water_scenarios"))]
mod tests {
    use rayon::prelude::*;

    use super::*;
    use crate::water_viewer::find;

    fn audited(name: &str) -> Seams {
        let scenario = find(name).unwrap_or_else(|| panic!("no scenario {name}"));
        seams(&scenario).unwrap()
    }

    /// Water that nothing disturbs is drawn whole on every frame: a river and
    /// a stream in their beds, pools, a spring's, and a slot in a wall.
    #[test]
    fn undisturbed_water_is_drawn_whole() {
        let names = [
            "river",
            "island_pool",
            "spring_pools",
            "slot",
            "room_w4_stream",
        ];
        names.into_par_iter().for_each(|name| {
            let found = audited(name);
            assert_eq!(found.torn, 0, "{found}");
            assert_eq!(found.loose, 0.0, "{found}");
        });
    }

    /// A torrent through rubble is drawn all but whole: what little stands open
    /// is where a hole's broken rim and the columns of water in it part, m².
    #[test]
    fn a_breach_is_drawn_all_but_whole() {
        let most_open = [
            ("intro_breach", 1.0),
            ("water_park_dam", 0.2),
            ("island_sea", 0.45),
            ("room_w1_breach_chest", 0.25),
            ("room_w2_breach_low", 0.2),
        ];
        most_open.into_par_iter().for_each(|(name, most)| {
            let found = audited(name);
            assert!(found.open < most, "{found}");
            assert!(found.loose < 10.0, "{found}");
        });
    }
}
