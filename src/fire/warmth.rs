//! How near a place is to burning, or how far from it: one number, which water
//! and flames pull opposite ways.
//!
//! ```text
//!   −2 soaked ◀── water ── 0 cold and dry ── flames ──▶ 1 alight
//!              ──────────▶      air      ◀─────────
//! ```
//!
//! What is wet has its water to lose before it can warm, so it takes the longer
//! to catch the wetter it is.

use super::tinder::Tinder;

/// That of what has taken up all the water it can.
const SOAKED: f32 = -2.0;
const ALIGHT: f32 = 1.0;
/// How much of its warmth what no flame is near loses in a second.
const COOLS: f32 = 0.25;
/// How long what is soaked takes to dry in the air, s.
const DRIES_IN: f32 = 30.0;

/// How warm a place is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Warmth(f32);

impl Warmth {
    /// Dry, and as cold as the air.
    pub const COLD: Self = Self(0.0);
    pub const ALIGHT: Self = Self(ALIGHT);
    pub const SOAKED: Self = Self(SOAKED);

    /// Whether it has water to lose before it can warm.
    pub fn is_wet(self) -> bool {
        self.0 < 0.0
    }

    /// Whether it is as hot as what burns.
    pub fn is_alight(self) -> bool {
        self.0 >= ALIGHT
    }

    /// Its heat as a share of what burns has, in 0..1: 0 for what is wet.
    pub fn heat(self) -> f32 {
        (self.0 / ALIGHT).clamp(0.0, 1.0)
    }

    /// Stands in flames for `dt`, as `tinder`.
    pub fn warm(&mut self, dt: f32, tinder: Tinder) {
        self.0 = (self.0 + dt / tinder.catches_in()).min(ALIGHT);
    }

    /// Loses `amount` to water.
    pub fn quench(&mut self, amount: f32) {
        self.0 = (self.0 - amount).max(SOAKED);
    }

    /// Stands in the air for `dt`, and cools, or dries.
    pub fn air(&mut self, dt: f32) {
        self.0 = if self.is_wet() {
            (self.0 - SOAKED / DRIES_IN * dt).min(0.0)
        } else {
            (self.0 - COOLS * dt).max(0.0)
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Seconds in flames until it is alight.
    fn catches_after(mut warmth: Warmth, tinder: Tinder) -> f32 {
        let dt = 0.01;
        let steps = (0..10_000).take_while(|_| {
            warmth.warm(dt, tinder);
            !warmth.is_alight()
        });
        steps.count() as f32 * dt
    }

    #[test]
    fn what_is_wet_dries_in_the_flames_before_it_catches() {
        for tinder in [Tinder::Leaves, Tinder::Wood] {
            let dry = catches_after(Warmth::COLD, tinder);
            assert!((dry - tinder.catches_in()).abs() < 0.05);
            let soaked = catches_after(Warmth::SOAKED, tinder);
            assert!((soaked / dry - 3.0).abs() < 0.05, "{soaked} s, {dry} s dry");
        }
    }

    #[test]
    fn air_brings_it_back_to_cold_and_dry_from_either_side() {
        let (mut soaked, mut hot) = (Warmth::SOAKED, Warmth::ALIGHT);
        soaked.air(0.5 * DRIES_IN);
        hot.air(1.0);
        assert!(soaked.is_wet() && hot.heat() > 0.0);
        soaked.air(DRIES_IN);
        hot.air(10.0);
        assert_eq!((soaked, hot), (Warmth::COLD, Warmth::COLD));
    }
}
