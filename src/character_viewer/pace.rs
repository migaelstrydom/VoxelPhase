use crate::character::LocomotionConfig;

/// The player's walk and run on level ground, m/s.
pub fn player_pace() -> (f32, f32) {
    let player = LocomotionConfig::player();
    (
        player.walk_speed,
        player.walk_speed * player.sprint_speed_mul,
    )
}
