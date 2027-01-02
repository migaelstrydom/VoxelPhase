//! What the kraken is about.
//!
//! ```text
//!              quarry within `rises_within`        within `strikes_within`
//!   Watching ───────────────────────────▶ risen ──────────────▶ Striking
//!      ▲  sinks again once they have gone                          │  │
//!      └──────────────── out of the water before it lands ─────────┘  │ lands
//!                                                                     ▼
//!                       drowned ◀── squeezed, pulled under, held ── Holding
//! ```

use super::config::KrakenConfig;

/// How far up the arm must be to strike, as a share of its rise.
const STRIKES_FROM: f32 = 0.6;

/// What it is about.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Phase {
    /// Down in the deep, or up over the water with a swimmer near.
    Watching,
    /// Its arm is on its way to them.
    Striking,
    /// It has them: seconds since it took hold.
    Holding(f32),
}

/// The kraken's hunt.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hunt {
    /// How far its arm has risen out of the deep, 0 to 1.
    pub risen: f32,
    /// How far its strike has come, 0 to 1: at 1 it is wound round them.
    pub struck: f32,
    pub phase: Phase,
}

impl Default for Hunt {
    fn default() -> Self {
        Self {
            risen: 0.0,
            struck: 0.0,
            phase: Phase::Watching,
        }
    }
}

impl Hunt {
    /// `dt` seconds on, with a swimmer `offing` m from the sea's edge, or
    /// nobody it could take.
    pub fn advance(&mut self, dt: f32, offing: Option<f32>, config: &KrakenConfig) {
        let watching = self.phase == Phase::Watching;
        let near = offing.is_some_and(|offing| offing <= config.rises_within);
        let rise = if near || !watching {
            dt / config.rise_time
        } else {
            -dt / config.sink_time
        };
        self.risen = (self.risen + rise).clamp(0.0, 1.0);
        let strike = if watching { -dt } else { dt } / config.strike_time;
        self.struck = (self.struck + strike).clamp(0.0, 1.0);

        let in_reach = offing.is_some_and(|offing| offing <= config.strikes_within);
        self.phase = match self.phase {
            Phase::Watching if in_reach && self.risen >= STRIKES_FROM => Phase::Striking,
            Phase::Striking if offing.is_none() => Phase::Watching,
            Phase::Striking if self.struck >= 1.0 => Phase::Holding(0.0),
            Phase::Holding(held) => Phase::Holding(held + dt),
            unchanged => unchanged,
        };
    }

    /// Let go of whoever it holds, and watch again.
    pub fn let_go(&mut self) {
        self.phase = Phase::Watching;
    }

    /// Whether whom it holds has drowned.
    pub fn has_drowned(&self, config: &KrakenConfig) -> bool {
        let Phase::Holding(held) = self.phase else {
            return false;
        };
        held >= config.squeeze_time + config.plunge_time + config.drown_time
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1.0 / 60.0;

    /// A hunt after `seconds` of a swimmer `offing` m from the edge.
    fn watched(mut hunt: Hunt, seconds: f32, offing: Option<f32>) -> Hunt {
        let config = KrakenConfig::default();
        for _ in 0..(seconds / DT).round() as usize {
            hunt.advance(DT, offing, &config);
        }
        hunt
    }

    /// Between the two distances, as near the far one as the near.
    fn warned_at() -> f32 {
        let config = KrakenConfig::default();
        0.5 * (config.rises_within + config.strikes_within)
    }

    #[test]
    fn it_rises_as_a_warning_and_sinks_when_they_turn_back() {
        let warned = watched(Hunt::default(), 10.0, Some(warned_at()));
        assert_eq!((warned.risen, warned.phase), (1.0, Phase::Watching));
        let far = KrakenConfig::default().rises_within + 1.0;
        assert_eq!(watched(warned, 10.0, Some(far)), Hunt::default());
        assert_eq!(watched(warned, 10.0, None), Hunt::default());
    }

    #[test]
    fn it_takes_who_comes_on_and_drowns_them() {
        let config = KrakenConfig::default();
        let mut hunt = watched(Hunt::default(), 3.0, Some(warned_at()));
        hunt = watched(hunt, config.strike_time + 3.0 * DT, Some(1.0));
        assert!(matches!(hunt.phase, Phase::Holding(_)), "{hunt:?}");
        assert!(!hunt.has_drowned(&config));
        let under = config.squeeze_time + config.plunge_time + config.drown_time;
        // Held, they are its own wherever they are.
        assert!(watched(hunt, under, None).has_drowned(&config));
    }

    #[test]
    fn a_strike_misses_who_has_left_the_water() {
        let warned = watched(Hunt::default(), 3.0, Some(warned_at()));
        let striking = watched(warned, 2.0 * DT, Some(1.0));
        assert!(striking.phase == Phase::Striking);
        assert_eq!(watched(striking, DT, None).phase, Phase::Watching);
    }
}
