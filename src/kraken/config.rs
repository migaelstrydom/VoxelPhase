/// How the kraken hunts: how near the edge of the sea it stirs and strikes,
/// and how it drowns what it takes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KrakenConfig {
    /// How near the sea's edge a swimmer comes before the arm rises, m: the
    /// warning, in which they can still turn back.
    pub rises_within: f32,
    /// How near the edge they come before it strikes, m.
    pub strikes_within: f32,
    /// The shallowest water it comes into, m.
    pub least_depth: f32,
    /// How far beyond the sea's edge it rises, m.
    pub stands_off: f32,
    /// Seconds it takes to rise, and to sink again once they have gone.
    pub rise_time: f32,
    pub sink_time: f32,
    /// Seconds from the start of its strike to its hold.
    pub strike_time: f32,
    /// Seconds it holds them at the surface before it pulls.
    pub squeeze_time: f32,
    /// Seconds it takes to pull them down.
    pub plunge_time: f32,
    /// How far under the surface it takes them, m, and how far off the sea
    /// floor it stops if that is nearer.
    pub plunge_depth: f32,
    pub floor_clearance: f32,
    /// Seconds it holds them down there before they have drowned.
    pub drown_time: f32,
}

impl Default for KrakenConfig {
    fn default() -> Self {
        Self {
            rises_within: 11.0,
            strikes_within: 5.0,
            least_depth: 2.5,
            stands_off: 1.5,
            rise_time: 1.3,
            sink_time: 2.0,
            strike_time: 0.5,
            squeeze_time: 0.8,
            plunge_time: 1.3,
            plunge_depth: 5.0,
            floor_clearance: 0.8,
            drown_time: 0.8,
        }
    }
}

impl KrakenConfig {
    /// How far under the surface it takes its quarry in water `depth` deep, m.
    pub fn plunge_in(&self, depth: f32) -> f32 {
        self.plunge_depth.min(depth - self.floor_clearance).max(0.0)
    }
}
