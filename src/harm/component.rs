use nalgebra::Vector3;
use specs::{Component, DenseVecStorage};

use super::blow::{Band, Blow};
use super::config::HarmConfig;

/// What a deadly blow ends in, once its beat has run out.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum Death {
    /// The room restarts: the player's.
    #[default]
    RestartsRoom,
    /// The body dies where it lies (`damage::Dead`), and is cleared away
    /// `lingers` seconds later: a creature's.
    Dies { lingers: f32 },
}

/// A body harm can befall, the player's or a creature's: how its blows are
/// judged, and what has befallen it.
#[derive(Component, Debug, Clone, Default)]
#[storage(DenseVecStorage)]
pub struct Harm {
    /// The bands, and how blows are read.
    pub config: HarmConfig,
    /// What a deadly blow ends in.
    pub death: Death,
    /// A knockdown for the character to take, at least this many seconds
    /// down: set by `HarmSystem`, taken by `CharacterControlSystem`.
    pub knock: Option<f32>,
    /// Seconds of a stagger left: counted down by `HarmSystem`, read by
    /// `CharacterControlSystem`.
    pub staggering: f32,
    /// Seconds left before a deadly blow ends in `death`.
    pub dying: Option<f32>,
    /// The body's velocity at the end of the last frame: what it moved into
    /// this frame's blows at.
    pub last_velocity: Vector3<f32>,
    /// The worst blow of the last frame that had one, m/s sudden, and its
    /// band: for the debug readout.
    pub last_blow: Option<(f32, Band)>,
}

impl Harm {
    /// Suffer `blow`: a light one the body was not braced for makes it
    /// stagger, if it is sudden enough (`HarmConfig::staggers`); a heavy one knocks the body down, for longer the
    /// more sudden it was (`HarmConfig::time_down`); a deadly one too, and
    /// starts the beat before it ends in `death`. A second deadly blow does
    /// not restart the beat.
    pub fn suffer(&mut self, blow: &Blow) {
        let config = self.config;
        let time_down = config.time_down(blow.sudden(&config));
        let down = match blow.band(&config) {
            Band::Light => {
                if !blow.braced && blow.sudden(&config) >= config.staggers {
                    self.staggering = config.stagger;
                }
                return;
            }
            Band::Heavy => time_down,
            Band::Deadly => {
                self.dying.get_or_insert(config.death_beat);
                time_down.max(config.death_beat)
            }
        };
        self.knock = Some(self.knock.map_or(down, |knock| knock.max(down)));
    }

    /// Count a stagger down by `dt`.
    pub fn steady(&mut self, dt: f32) {
        self.staggering = (self.staggering - dt).max(0.0);
    }

    /// Count the beat down by `dt`: whether it ran out this frame. A beat of
    /// none runs out the frame after the blow.
    pub fn beat_out(&mut self, dt: f32) -> bool {
        let Some(left) = self.dying.filter(|left| *left >= 0.0) else {
            return false;
        };
        let left = left - dt;
        self.dying = Some(left);
        left < 0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1.0 / 60.0;

    /// A blow as sudden as `sudden`, m/s, from a hit.
    fn blow(sudden: f32) -> Blow {
        Blow {
            delta_v: sudden,
            give: HarmConfig::default().sudden_give,
            braced: false,
            at_worst: Band::Deadly,
            pressure: 0.0,
        }
    }

    /// Frames until the beat runs out, counting how many times it says so.
    fn beat_frames(harm: &mut Harm, frames: usize) -> Vec<usize> {
        (0..frames).filter(|_| harm.beat_out(DT)).collect()
    }

    #[test]
    fn a_light_blow_befalls_nothing() {
        let mut harm = Harm::default();
        harm.suffer(&blow(4.0));
        assert_eq!(harm.knock, None);
        assert_eq!(harm.dying, None);
    }

    /// A light blow that comes at the body makes it stagger for a moment,
    /// and one it braced for, or that hardly moved it, does not.
    #[test]
    fn a_shove_staggers_and_a_landing_does_not() {
        let staggering = |blow: Blow| {
            let mut harm = Harm::default();
            harm.suffer(&blow);
            harm.staggering
        };
        let config = HarmConfig::default();
        assert_eq!(staggering(blow(4.0)), config.stagger);
        assert_eq!(staggering(blow(1.0)), 0.0);
        let landing = Blow {
            braced: true,
            ..blow(4.0)
        };
        assert_eq!(staggering(landing), 0.0);

        let mut harm = Harm::default();
        harm.suffer(&blow(4.0));
        harm.steady(0.5 * config.stagger);
        assert!(harm.staggering > 0.0);
        harm.steady(config.stagger);
        assert_eq!(harm.staggering, 0.0);
    }

    #[test]
    fn a_heavy_blow_knocks_down_for_the_longer_of_two() {
        let mut harm = Harm::default();
        harm.suffer(&blow(5.0));
        assert_eq!(harm.knock, Some(harm.config.least_down));
        harm.knock = Some(6.0);
        harm.suffer(&blow(5.0));
        assert_eq!(harm.knock, Some(6.0));
        assert_eq!(harm.dying, None);
    }

    /// The more sudden a heavy blow, the longer it keeps the body down: from
    /// the least time at the heavy threshold to the most at the deadly one,
    /// and no longer for a shove past it.
    #[test]
    fn a_harder_blow_keeps_the_body_down_longer() {
        let config = HarmConfig::default();
        let knock = |blow: Blow| {
            let mut harm = Harm::default();
            harm.suffer(&blow);
            harm.knock.unwrap()
        };
        let midway = 0.5 * (config.heavy + config.deadly);
        assert_eq!(knock(blow(config.heavy)), config.least_down);
        assert!((knock(blow(midway)) - 0.5 * (config.least_down + config.most_down)).abs() < 1e-5);
        let blast = Blow {
            at_worst: config.shove_at_worst,
            ..blow(2.0 * config.deadly)
        };
        assert_eq!(knock(blast), config.most_down);
    }

    /// A deadly blow knocks the body down and the room restarts once, a
    /// second later; a second deadly blow in the beat does not put it off.
    #[test]
    fn a_deadly_blow_restarts_the_room_a_beat_later() {
        let mut harm = Harm::default();
        harm.suffer(&blow(9.0));
        assert!(harm.knock.unwrap() >= harm.config.death_beat);
        let half = beat_frames(&mut harm, 30);
        assert!(half.is_empty());
        harm.suffer(&blow(9.0));
        let rest = beat_frames(&mut harm, 120);
        assert_eq!(rest.len(), 1, "restarted once");
        assert!(
            rest[0] + 30 >= 59 && rest[0] + 30 <= 61,
            "at frame {}",
            rest[0] + 30
        );
    }

    /// A body nothing holds down through a beat dies the frame after its
    /// deadly blow, and only once.
    #[test]
    fn a_beat_of_none_runs_out_the_frame_after() {
        let mut harm = Harm {
            config: HarmConfig {
                death_beat: 0.0,
                ..HarmConfig::default()
            },
            ..Harm::default()
        };
        harm.suffer(&blow(9.0));
        assert_eq!(beat_frames(&mut harm, 60), vec![0]);
    }
}
