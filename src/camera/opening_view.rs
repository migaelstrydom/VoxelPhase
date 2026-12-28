use serde::Deserialize;

/// Where a level's camera looks as it begins, until the player turns it.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default)]
pub struct OpeningView {
    /// Which way it looks: a compass bearing, degrees clockwise from north
    /// seen from above. North is −z and east is +x, so 90 looks east.
    pub bearing: f32,

    /// How high it orbits its target, degrees: [`FollowTarget::pitch`]. The
    /// camera rises with its distance as well, so it still looks a little
    /// down at 0, and level at about −17.
    ///
    /// [`FollowTarget::pitch`]: super::FollowTarget::pitch
    pub pitch: f32,
}

impl Default for OpeningView {
    /// Looks north, and down on the player.
    fn default() -> Self {
        Self {
            bearing: 0.0,
            pitch: 14.3,
        }
    }
}
