//! What water does to what burns, or might.

use nalgebra::Point3;

use crate::water::WaterQuery;

/// How much warmth a place under water loses in a second: what is alight is
/// out at once.
const UNDER: f32 = 6.0;
/// How much one loses by a fall that carries enough to drench it, and how much
/// that is, m³/s.
const DRENCHED: f32 = 2.5;
const DRENCHES: f32 = 0.05;
/// How far from falling water it wets, m: it runs down what it strikes, and
/// splashes.
const SPLASH: f32 = 0.6;

/// The water about one body.
pub struct Wetting<'a> {
    water: WaterQuery<'a>,
    /// Whether any water falls on the body.
    falls: bool,
}

impl<'a> Wetting<'a> {
    /// That about a body within `reach` of `middle`, m.
    pub fn about(water: WaterQuery<'a>, middle: &Point3<f32>, reach: f32) -> Self {
        Self {
            falls: !water.falling(*middle, reach + SPLASH).is_empty(),
            water,
        }
    }

    /// The warmth a place at `at` loses to water in a second.
    pub fn takes(&self, at: &Point3<f32>) -> f32 {
        if self.surface_over(at).is_some() {
            return UNDER;
        }
        if !self.falls {
            return 0.0;
        }
        let strikes = self.water.falling(*at, SPLASH);
        let falls: f32 = strikes
            .iter()
            .map(|strike| strike.area * strike.velocity.norm())
            .sum();
        DRENCHED * (falls / DRENCHES).min(1.0)
    }

    /// The height of the water that `at` is under, if it is under any.
    pub fn surface_over(&self, at: &Point3<f32>) -> Option<f32> {
        self.water.surface_over(*at)
    }
}

#[cfg(all(test, feature = "fire_scenarios"))]
mod tests {
    use nalgebra::Vector3;

    use super::*;
    use crate::fire::testing::fire_garden;

    /// Down the spout's fall and across it, a block's width over the lawn.
    #[test]
    fn a_fall_wets_what_is_under_it_and_by_it_and_nothing_else() {
        let (_, water) = fire_garden();
        let middle = Point3::new(9.0, 1.0, 62.0);
        let wetting = Wetting::about(water.query(), &middle, 3.0);
        let wettest = (0..40)
            .map(|step| wetting.takes(&Point3::new(9.0, 1.5, 60.5 + 0.05 * step as f32)))
            .fold(0.0, f32::max);
        assert!(wettest > 0.9 * DRENCHED, "{wettest}");
        assert_eq!(wetting.takes(&Point3::new(11.0, 1.5, 62.0)), 0.0);
    }

    #[test]
    fn a_place_is_under_the_pond_or_out_of_it() {
        let (_, water) = fire_garden();
        let middle = Point3::new(-6.0, 0.0, 60.0);
        let wetting = Wetting::about(water.query(), &middle, 3.0);
        assert_eq!(wetting.takes(&(middle - Vector3::y())), UNDER);
        assert_eq!(wetting.takes(&(middle + Vector3::y())), 0.0);
    }
}
