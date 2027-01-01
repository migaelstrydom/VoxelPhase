//! Projectile-related ECS components.

use specs::{Component, DenseVecStorage, VecStorage};

use super::config::GrenadeConfig;
use super::payload::Payload;

/// Marker component for projectile entities.
///
/// Entities with this component are subject to projectile physics
/// and collision detection.
#[derive(Component, Debug, Default)]
#[storage(DenseVecStorage)]
pub struct Projectile;

/// Component for grenade-specific state.
///
/// A grenade is spent when either of two clocks runs out, and what then comes
/// of it is its payload's answer. The fuse is the primary mechanism and always
/// fires; impact detonation is an override for hits hard enough to matter, and
/// only arms once the grenade has left the thrower's vicinity.
///
/// Deciding "hard enough" from the impulse the solver actually applied — rather
/// than from what was hit — keeps the rule material-agnostic: breakable and
/// yielding surfaces absorb the grenade because they transfer little momentum,
/// not because anything declares a grenade-specific response.
#[derive(Component, Debug)]
#[storage(VecStorage)]
pub struct Grenade {
    /// Seconds left before the fuse burns down and the grenade is spent.
    pub fuse: f32,
    /// Seconds left before impact detonation arms.
    ///
    /// Stops a grenade fumbled against a nearby wall from going off in the
    /// thrower's face.
    pub arm_delay: f32,
    /// How hard a blow sets it off once armed: the change of speed, m/s, it
    /// gives the grenade.
    pub detonation_impact_speed: f32,
    /// What it comes to when it is spent.
    pub payload: Payload,
}

impl Grenade {
    /// A grenade as `config` has it, its fuse just lit.
    pub fn new(config: &GrenadeConfig) -> Self {
        Self {
            fuse: config.fuse_time,
            arm_delay: config.arm_delay,
            detonation_impact_speed: config.detonation_impact_speed,
            payload: config.payload,
        }
    }

    /// Advance both clocks by `dt` seconds.
    pub fn tick(&mut self, dt: f32) {
        self.fuse -= dt;
        self.arm_delay -= dt;
    }

    /// Whether impact detonation is live yet.
    pub fn is_armed(&self) -> bool {
        self.arm_delay <= 0.0
    }

    /// Whether the fuse has burned down.
    pub fn fuse_expired(&self) -> bool {
        self.fuse <= 0.0
    }
}

impl Default for Grenade {
    fn default() -> Self {
        Self::new(&GrenadeConfig::default())
    }
}

/// Generic lifetime component for automatic entity despawn.
///
/// When the remaining time reaches zero, the entity should be deleted.
#[derive(Component, Debug)]
#[storage(VecStorage)]
pub struct Lifetime {
    /// Time remaining before despawn (seconds).
    pub remaining: f32,
}

impl Lifetime {
    /// Create a new lifetime with the given duration.
    pub fn new(seconds: f32) -> Self {
        Self { remaining: seconds }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_fresh_grenade_is_not_yet_armed_for_impact_detonation() {
        let grenade = Grenade::default();
        assert!(!grenade.is_armed());
        assert!(!grenade.fuse_expired());
    }

    #[test]
    fn the_arming_delay_elapses_long_before_the_fuse() {
        let mut grenade = Grenade::default();
        grenade.tick(GrenadeConfig::default().arm_delay + 0.05);
        assert!(grenade.is_armed());
        assert!(!grenade.fuse_expired());
    }

    #[test]
    fn the_fuse_expires_once_burned_down() {
        let fuse = 2.5;
        let mut grenade = Grenade::new(&GrenadeConfig {
            fuse_time: fuse,
            ..GrenadeConfig::default()
        });
        // One tick past the fuse; accumulated float error leaves it a hair
        // above zero at exactly 150.
        for _ in 0..151 {
            grenade.tick(1.0 / 60.0);
        }
        assert!(grenade.fuse_expired());
    }
}
