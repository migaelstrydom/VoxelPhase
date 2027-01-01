//! Configuration for grenade throwing mechanics.

use super::payload::Payload;

/// Configuration for grenade throwing and physics.
///
/// This is an ECS resource that can be tuned without code changes.
#[derive(Debug, Clone)]
pub struct GrenadeConfig {
    /// What a grenade comes to when it is spent: the kind of grenade thrown is
    /// swapped here, the piper's bombs with the player's, as both are thrown
    /// from this one config.
    pub payload: Payload,
    /// Initial throw speed (units/second).
    pub throw_speed: f32,
    /// Upward arc factor added to throw velocity.
    pub arc_factor: f32,
    /// Grenade collision radius.
    pub radius: f32,
    /// Gravity applied to grenades.
    pub gravity: f32,
    /// Maximum time before grenade despawns if it doesn't explode (seconds).
    ///
    /// A backstop only: the fuse normally detonates the grenade well before
    /// this.
    pub max_lifetime: f32,
    /// Seconds the fuse burns before the grenade detonates on its own.
    pub fuse_time: f32,
    /// Seconds after the throw before impact detonation arms.
    pub arm_delay: f32,
    /// How hard a blow must be to detonate the grenade: the change of speed,
    /// m/s, it gives the grenade ([`crate::physics::Hit::delta_v`]).
    ///
    /// Landing square on the ground without a bounce, that is the speed it
    /// arrived at. A glancing blow counts only its speed into the surface,
    /// and a light body gives way and changes it by less, so both stay below
    /// it; a direct throw at `throw_speed` clears it comfortably.
    pub detonation_impact_speed: f32,
    /// How many grenades a character carries at most, and starts with. Read
    /// for the drawing when the level is built.
    pub belt_size: u32,
    /// Seconds until a grenade comes back, while any are missing: one at a
    /// time.
    pub refill_seconds: f32,
    /// Seconds from the click to the grenade leaving the hand: the arm's
    /// wind-up. The aim is taken when it leaves, not on the click.
    pub release_delay: f32,
    /// Base upward angle offset for throws (radians). Added to throw direction.
    pub upward_offset: f32,
    /// How much camera pitch influences throw direction (0.0 = none, 1.0 = full).
    pub pitch_influence: f32,
}

impl Default for GrenadeConfig {
    fn default() -> Self {
        Self {
            payload: Payload::default(),
            throw_speed: 20.0,
            arc_factor: 0.0,
            radius: 0.2,
            gravity: 9.81,
            max_lifetime: 10.0,
            fuse_time: 2.5,
            arm_delay: 0.15,
            detonation_impact_speed: 3.0,
            belt_size: 7,
            refill_seconds: 5.0,
            release_delay: 0.12,
            upward_offset: 0.1,
            pitch_influence: 0.5,
        }
    }
}
