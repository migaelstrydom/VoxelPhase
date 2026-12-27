use nalgebra::{Point3, Vector3};
use specs::{Component, DenseVecStorage};

use super::steering;

/// How near its home a creature with nothing to do comes to rest, m.
const AT_HOME: f32 = 3.0;

/// The ground a creature keeps to: it notices nobody outside it, and with
/// nothing to do it goes back to the middle.
///
/// It bounds what the creature is after, not where its body goes: circling
/// someone at the border, it strays over by as much as it circles.
///
/// ```text
///   PerceptionSystem ── covers ──▶ who it can notice
///   BrainSystem ─────── way_home ▶ where it goes, idle
///   FlyerLocomotionSystem ─ home ▶ the ground a flyer holds its height over
/// ```
#[derive(Component, Debug, Clone, Copy)]
#[storage(DenseVecStorage)]
pub struct Territory {
    /// The ground at its middle.
    pub home: Point3<f32>,
    /// How far from there it reaches, m, level.
    pub radius: f32,
}

impl Territory {
    /// Whether `at` is in it, whatever its height.
    pub fn covers(&self, at: Point3<f32>) -> bool {
        self.level_distance(at) <= self.radius
    }

    /// The way home from `me`, or zero once there.
    pub fn way_home(&self, me: Point3<f32>) -> Vector3<f32> {
        if self.level_distance(me) <= AT_HOME {
            Vector3::zeros()
        } else {
            steering::seek(me, self.home)
        }
    }

    fn level_distance(&self, at: Point3<f32>) -> f32 {
        (at.x - self.home.x).hypot(at.z - self.home.z)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TERRITORY: Territory = Territory {
        home: Point3::new(10.0, 5.0, 0.0),
        radius: 8.0,
    };

    #[test]
    fn it_reaches_as_far_at_any_height() {
        assert!(TERRITORY.covers(Point3::new(17.0, -40.0, 0.0)));
        assert!(!TERRITORY.covers(Point3::new(19.0, 5.0, 0.0)));
    }

    #[test]
    fn the_way_home_ends_there() {
        let way = TERRITORY.way_home(Point3::new(0.0, 5.0, 0.0));
        assert!(way.x > 0.9, "led {way:?}, home being along +x");
        assert_eq!(
            TERRITORY.way_home(Point3::new(11.0, 9.0, 0.0)),
            Vector3::zeros()
        );
    }
}
