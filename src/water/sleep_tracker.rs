//! Tracks water surface levels at sleeping body positions and wakes bodies
//! when the surface changes significantly on them (waves, flow
//! redistribution), or when falling water strikes them.

use std::collections::HashMap;

use super::buoyancy::WaterSurface;
use crate::physics::{PhysicsWorld, RigidBodyHandle};

/// Threshold for water level change that triggers a wake (meters).
const WAKE_THRESHOLD: f32 = 0.01;

/// Tracks the last-known water surface level at each buoyant body's position.
///
/// Each frame, awake bodies have their water level recorded. When a body is
/// sleeping, the tracker compares the current water level against the stored
/// value and says whether it needs waking.
#[derive(Debug, Default)]
pub struct WaterSleepTracker {
    /// Last-known water surface level per body, recorded while the body was awake.
    levels: HashMap<RigidBodyHandle, f32>,
}

impl WaterSleepTracker {
    pub fn new() -> Self {
        Self::default()
    }

    /// Record the current water level at an awake body.
    /// Call this each frame for all awake buoyant bodies.
    pub fn record(
        &mut self,
        world: &PhysicsWorld,
        handle: RigidBodyHandle,
        water: &dyn WaterSurface,
    ) {
        let level = (world.body(handle)).and_then(|body| water.sample(body.position()));
        match level {
            Some(sample) => self.levels.insert(handle, sample.surface_level),
            None => self.levels.remove(&handle),
        };
    }

    /// Whether a sleeping body has to wake for the water: falling water
    /// strikes it, or the water has risen or sunk on it.
    ///
    /// Only what happens between its underside and its top counts. Waves
    /// under a pier are nothing to a crate on it, nor the level of a lake to
    /// a boulder on its bed. Water that has gone stands at its underside, and
    /// so does the water of a body with no level recorded, which has never
    /// been at rest in any: it was created asleep, or fell asleep dry before
    /// the water arrived, and wakes to find where it floats.
    pub fn should_wake(
        &self,
        world: &PhysicsWorld,
        handle: RigidBodyHandle,
        water: &dyn WaterSurface,
    ) -> bool {
        let Some(body) = world.body(handle) else {
            return false;
        };
        let (position, rotation) = (body.position(), body.rotation());
        let reach = world.reach(handle);
        let struck = !water.falling(position, reach).is_empty()
            && world.envelope(handle).any(|part| {
                let at = part.world_transform(position, rotation).translation;
                let within = part.shape.bounding_radius();
                !water.falling(at.vector.into(), within).is_empty()
            });
        if struck {
            return true;
        }
        let now = water.sample(position).map(|s| s.surface_level);
        let then = self.levels.get(&handle).copied();
        let above_reach = |level: Option<f32>| level.is_some_and(|l| l > position.y - reach);
        if !above_reach(now) && !above_reach(then) {
            return false;
        }
        world.envelope_bounds(handle).is_some_and(|bounds| {
            let (underside, top) = (bounds.min.y, bounds.max.y);
            let on_it = |level: Option<f32>| level.map_or(underside, |l| l.clamp(underside, top));
            (on_it(now) - on_it(then)).abs() > WAKE_THRESHOLD
        })
    }

    /// Forget every body `exists` says is gone.
    pub fn retain_existing(&mut self, exists: impl Fn(RigidBodyHandle) -> bool) {
        self.levels.retain(|&handle, _| exists(handle));
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Point3, Vector3};
    use smallvec::{smallvec, SmallVec};

    use super::*;
    use crate::physics::{ColliderDesc, PhysicsConfig, RigidBodyDesc};
    use crate::water::buoyancy::{StillWater, WaterSample};
    use crate::water::falling::Strike;

    /// Water over a floor at −2 m, standing at `surface`.
    fn pool(surface: f32) -> StillWater {
        StillWater {
            surface,
            floor: -2.0,
        }
    }

    struct Dry;

    impl WaterSurface for Dry {
        fn sample(&self, _point: Point3<f32>) -> Option<WaterSample> {
            None
        }
    }

    /// A world holding a 1 m cube with its middle at the origin.
    fn cube() -> (PhysicsWorld, RigidBodyHandle) {
        world_of(&[Vector3::zeros()])
    }

    /// A world holding a body of 1 m cubes at `places` about the origin.
    fn world_of(places: &[Vector3<f32>]) -> (PhysicsWorld, RigidBodyHandle) {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let body = world.create_body(RigidBodyDesc::dynamic());
        for &place in places {
            let cube = ColliderDesc::box_shape(Vector3::repeat(0.5)).offset_translation(place);
            world.attach_collider(body, cube);
        }
        (world, body)
    }

    /// Whether the cube, asleep since the water was `then`, wakes to `now`.
    fn wakes(then: Option<&dyn WaterSurface>, now: &dyn WaterSurface) -> bool {
        let (world, body) = cube();
        let mut tracker = WaterSleepTracker::new();
        if let Some(then) = then {
            tracker.record(&world, body, then);
        }
        tracker.should_wake(&world, body, now)
    }

    #[test]
    fn a_body_wakes_when_the_water_on_it_rises_or_sinks() {
        assert!(!wakes(Some(&pool(0.0)), &pool(0.0)), "still water");
        assert!(wakes(Some(&pool(0.0)), &pool(0.1)), "risen");
        assert!(wakes(Some(&pool(0.0)), &pool(-0.1)), "sunk");
        assert!(wakes(Some(&pool(0.0)), &Dry), "drained away");
        assert!(wakes(Some(&Dry), &pool(0.0)), "come to it");
    }

    #[test]
    fn a_body_created_asleep_wakes_only_in_water() {
        assert!(wakes(None, &pool(0.0)));
        assert!(!wakes(None, &Dry));
        assert!(!wakes(None, &pool(-1.0)), "standing over it");
    }

    #[test]
    fn water_that_does_not_reach_a_body_leaves_it_asleep() {
        assert!(
            !wakes(Some(&pool(-1.0)), &pool(-0.6)),
            "a wave under a pier"
        );
        assert!(wakes(Some(&pool(-1.0)), &pool(-0.4)), "one over its planks");
        assert!(
            !wakes(Some(&pool(5.0)), &pool(3.0)),
            "a lake's level over its bed"
        );
        assert!(
            wakes(Some(&pool(5.0)), &pool(0.4)),
            "a lake drained down to it"
        );
    }

    /// Water falling past a point, which it strikes anything within reach of.
    struct FallingAt(Point3<f32>);

    impl WaterSurface for FallingAt {
        fn sample(&self, _point: Point3<f32>) -> Option<WaterSample> {
            None
        }

        fn falling(&self, centre: Point3<f32>, radius: f32) -> SmallVec<[Strike; 4]> {
            if (centre - self.0).norm() > radius {
                return smallvec![];
            }
            smallvec![Strike {
                at: self.0,
                velocity: Vector3::new(0.0, -5.0, 0.0),
                area: 0.1,
            }]
        }
    }

    #[test]
    fn falling_water_wakes_what_it_strikes_and_not_what_it_passes_between() {
        let (world, body) = world_of(&[Vector3::x() * -3.0, Vector3::x() * 3.0]);
        let tracker = WaterSleepTracker::new();
        let wakes =
            |x: f32| tracker.should_wake(&world, body, &FallingAt(Point3::new(x, 0.0, 0.0)));
        assert!(wakes(3.0));
        assert!(!wakes(0.0));
    }

    #[test]
    fn a_despawned_body_is_forgotten_and_a_live_one_kept() {
        let (mut world, body) = cube();
        let gone = world.create_body(RigidBodyDesc::dynamic());
        let mut tracker = WaterSleepTracker::new();
        tracker.record(&world, body, &pool(0.0));
        tracker.record(&world, gone, &pool(0.0));
        tracker.retain_existing(|handle| handle == body);
        assert_eq!(tracker.levels.len(), 1);
        assert!(!tracker.should_wake(&world, body, &pool(0.0)));
    }
}
