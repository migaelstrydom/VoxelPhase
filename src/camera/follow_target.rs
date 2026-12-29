use specs::{Component, DenseVecStorage, Entity};

use super::clearance::ClearanceState;
use super::config::CameraConfig;
use super::opening_view::OpeningView;

/// Component that makes a camera follow a target entity.
/// Attach this to a camera entity to make it follow another entity.
#[derive(Component, Debug)]
#[storage(DenseVecStorage)]
pub struct FollowTarget {
    /// The entity to follow
    pub target: Entity,

    /// Current orbit angle around the target (radians, 0 = behind target on +Z)
    pub orbit_angle: f32,

    /// Current pitch angle (radians, 0 = horizontal, positive = looking down from above)
    pub pitch: f32,

    /// Current distance from target
    pub distance: f32,

    /// What keeping clear of the scenery carries between frames.
    pub clearance: ClearanceState,
}

impl FollowTarget {
    /// Follows `target` as `config` has a camera do, looking where `opening`
    /// says.
    pub fn new(target: Entity, config: &CameraConfig, opening: OpeningView) -> Self {
        Self {
            target,
            orbit_angle: -opening.bearing.to_radians(),
            pitch: config.orbit_looking_down(opening.down.to_radians()),
            distance: config.default_distance,
            clearance: ClearanceState::default(),
        }
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector3;
    use specs::{Builder, World, WorldExt};

    use super::*;

    #[test]
    fn it_looks_along_the_bearing_it_starts_on() {
        let target = World::new().create_entity().build();
        for (bearing, along) in [
            (0.0, -Vector3::z()),
            (90.0, Vector3::x()),
            (180.0, Vector3::z()),
        ] {
            let opening = OpeningView {
                bearing,
                ..OpeningView::default()
            };
            let orbit = FollowTarget::new(target, &CameraConfig::default(), opening).orbit_angle;
            let looks = -Vector3::new(orbit.sin(), 0.0, orbit.cos());
            assert!((looks - along).norm() < 1e-5, "{bearing}: {looks:?}");
        }
    }
}
