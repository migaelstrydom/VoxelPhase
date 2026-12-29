use serde::Deserialize;

/// Where a level's camera looks as it begins, until the player turns it.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct OpeningView {
    /// Which way it looks: a compass bearing, degrees clockwise from north
    /// seen from above. North is −z and east is +x, so 90 looks east.
    pub bearing: f32,

    /// How far below level it looks, degrees: 0 is level, and negative looks
    /// up. The camera finds the orbit that gives it
    /// ([`CameraConfig::orbit_looking_down`]).
    ///
    /// [`CameraConfig::orbit_looking_down`]: super::CameraConfig::orbit_looking_down
    pub down: f32,
}

impl Default for OpeningView {
    /// Looks north, and down on the player.
    fn default() -> Self {
        Self {
            bearing: 0.0,
            down: 29.4443,
        }
    }
}
