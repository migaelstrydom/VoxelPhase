//! What a level asks of a mountain on its horizon.

use serde::Deserialize;

/// More peaks than this would hide each other.
const MOST_PEAKS: u32 = 24;

/// A mountain on the horizon, as a level file writes it. Nothing is drawn
/// farther from the camera than its far plane (`app::spawners::camera`), so it
/// has to be nearer than that from wherever it is to be seen.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DistantMountain {
    /// Middle of its body where that is widest: the height its slopes rise
    /// from. In a level with a sea, the sea's level. A root segment's yaw
    /// carries it round with the rest, but turns the same side of it to the
    /// north.
    pub at: (f32, f32, f32),
    /// Radius of the body there, m.
    pub radius: f32,
    /// Height of its highest peak over `at`, m.
    pub height: f32,
    /// How many peaks it has.
    #[serde(default = "DistantMountain::default_peaks")]
    pub peaks: u32,
    /// Which mountain of all those these measures could make.
    #[serde(default)]
    pub seed: u32,
}

impl DistantMountain {
    pub fn default_peaks() -> u32 {
        4
    }

    /// Whether a mountain can have these measures.
    pub fn validate(&self) -> Result<(), String> {
        for (name, measure) in [("radius", self.radius), ("height", self.height)] {
            if !(measure.is_finite() && measure > 0.0) {
                return Err(format!(
                    "a distant mountain's {name} must be over 0 m, not {measure}"
                ));
            }
        }
        if self.peaks > MOST_PEAKS {
            return Err(format!(
                "a distant mountain has at most {MOST_PEAKS} peaks, not {}",
                self.peaks
            ));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_mountain_without_measures_is_refused() {
        let good = DistantMountain {
            at: (0.0, 0.0, 0.0),
            radius: 30.0,
            height: 80.0,
            peaks: 0,
            seed: 0,
        };
        assert_eq!(good.validate(), Ok(()));
        for bad in [0.0, -5.0, f32::NAN, f32::INFINITY] {
            let flat = DistantMountain {
                height: bad,
                ..good
            };
            let thin = DistantMountain {
                radius: bad,
                ..good
            };
            assert!(
                flat.validate().is_err() && thin.validate().is_err(),
                "{bad}"
            );
        }
        let crowded = DistantMountain {
            peaks: MOST_PEAKS + 1,
            ..good
        };
        assert!(crowded.validate().is_err());
    }
}
