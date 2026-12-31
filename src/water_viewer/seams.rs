//! Whether a scenario's water is drawn whole: its surface as the game would
//! have it on screen, audited every frame for places where it does not run
//! on (`rendering::water::gaps`).

use crate::rendering::water::RiverParts;
use crate::water::WaterWorld;
use crate::water_audit::SeamAudit;

use super::driver::{apply, TICK_RATE};
use super::scenario::Scenario;

/// How long after a scenario's last beat its surface is still audited, s:
/// what parts it is a blast, and the torrent the blast lets loose.
const AFTERMATH: f32 = 15.0;

/// What the audit found over a scenario.
#[derive(Debug, Clone)]
pub struct Seams {
    pub scenario: &'static str,
    pub found: SeamAudit,
}

impl std::fmt::Display for Seams {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{:<16} {}", self.scenario, self.found.settled)?;
        if self.found.following.frames > 0 {
            write!(f, "\n{:<16} {}", "  following", self.found.following)?;
        }
        Ok(())
    }
}

/// Run `scenario` as the game runs its water, a blast a stage a frame and the
/// water after it, until its last blast is well past, and audit every frame.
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
    let mut found = SeamAudit::default();
    let dt = 1.0 / TICK_RATE;
    for tick in 1..=(seconds * TICK_RATE).round() as usize {
        let time = tick as f32 * dt;
        while let Some(beat) = beats.next_if(|beat| beat.at <= time) {
            apply(&mut terrain, beat.action);
        }
        terrain.update_in_stages();
        water.follow(&terrain);
        water.step(dt);
        parts.sync(&water);
        found.look(time, parts.mesh(), &water, &terrain);
    }
    Ok(Seams {
        scenario: scenario.name,
        found,
    })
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
            assert_eq!(found.found.settled.torn, 0, "{found}");
            assert_eq!(found.found.settled.loose(), 0.0, "{found}");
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
            assert!(found.found.settled.open() < most, "{found}");
            assert!(found.found.settled.loose() < 10.0, "{found}");
        });
    }
}
