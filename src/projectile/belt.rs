//! The grenades a character carries: a beltful, each one thrown coming back
//! after a while.
//!
//! ```text
//!   throw ──take──▶ GrenadeBelt ◀──one every `refill_seconds`── refill
//!                        │ count
//!                        ├──▶ GrenadeSpawnSystem: whether a click throws
//!                        ├──▶ AimPredictionSystem: whether there is an arc to show
//!                        └──▶ GrenadeBeltDrawSystem: what is drawn at the waist
//! ```
//!
//! The refill keeps a player from throwing without pause; it is not a count to
//! solve a room by. Whoever waits can blast as much as they like.

use specs::{Component, DenseVecStorage};

use super::config::GrenadeConfig;

/// A character's grenades. The default is a full belt.
#[derive(Component, Debug, Default, Clone)]
#[storage(DenseVecStorage)]
pub struct GrenadeBelt {
    /// How many grenades are missing from a full belt.
    missing: u32,
    /// Seconds since the belt was last full or a grenade last came back,
    /// whichever is later. Zero while it is full.
    refilling: f32,
}

impl GrenadeBelt {
    /// How many grenades are on the belt; one taken to throw is not.
    pub fn count(&self, config: &GrenadeConfig) -> u32 {
        config.belt_size.saturating_sub(self.missing)
    }

    /// Take a grenade off the belt to throw. False if there is none.
    pub fn take(&mut self, config: &GrenadeConfig) -> bool {
        let any = self.count(config) > 0;
        if any {
            self.missing += 1;
        }
        any
    }

    /// Let `dt` seconds go by: one grenade comes back each `refill_seconds`
    /// until the belt is full.
    pub fn refill(&mut self, dt: f32, config: &GrenadeConfig) {
        if self.missing > 0 {
            self.refilling += dt;
        }
        while self.missing > 0 && self.refilling >= config.refill_seconds {
            self.refilling -= config.refill_seconds;
            self.missing -= 1;
        }
        if self.missing == 0 {
            self.refilling = 0.0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Three grenades, one back every 10 s.
    fn config() -> GrenadeConfig {
        GrenadeConfig {
            belt_size: 3,
            refill_seconds: 10.0,
            ..GrenadeConfig::default()
        }
    }

    /// A belt `taken` grenades short of full.
    fn belt_short_of(taken: u32) -> GrenadeBelt {
        let mut belt = GrenadeBelt::default();
        for _ in 0..taken {
            assert!(belt.take(&config()));
        }
        belt
    }

    #[test]
    fn a_belt_starts_full_and_a_throw_takes_one() {
        assert_eq!(GrenadeBelt::default().count(&config()), 3);
        assert_eq!(belt_short_of(1).count(&config()), 2);
    }

    #[test]
    fn an_empty_belt_gives_nothing_and_owes_nothing_for_the_asking() {
        let mut belt = belt_short_of(3);
        assert!(!belt.take(&config()));
        belt.refill(10.0, &config());
        assert_eq!(belt.count(&config()), 1);
    }

    #[test]
    fn grenades_come_back_one_an_interval_until_the_belt_is_full() {
        let mut belt = belt_short_of(2);
        let counts: Vec<u32> = (0..8)
            .map(|_| {
                belt.refill(5.0, &config());
                belt.count(&config())
            })
            .collect();
        assert_eq!(counts, [1, 2, 2, 3, 3, 3, 3, 3]);
    }

    /// The wait already served counts towards the next grenade, however many
    /// are thrown meanwhile.
    #[test]
    fn a_throw_does_not_start_the_wait_over() {
        let mut belt = belt_short_of(1);
        belt.refill(6.0, &config());
        assert!(belt.take(&config()));
        belt.refill(4.0, &config());
        assert_eq!(belt.count(&config()), 2);
    }

    /// Time spent with a full belt is not saved up for the next throw.
    #[test]
    fn a_full_belt_does_not_save_up_time() {
        let mut belt = GrenadeBelt::default();
        belt.refill(9.0, &config());
        assert!(belt.take(&config()));
        belt.refill(9.0, &config());
        assert_eq!(belt.count(&config()), 2);
        belt.refill(1.0, &config());
        assert_eq!(belt.count(&config()), 3);
    }
}
