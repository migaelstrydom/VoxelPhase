//! Whether what a script waits for has come, in the level it is played in.

use nalgebra::{Point3, Vector3};
use specs::{Entity, Join, World, WorldExt};

use crate::anim_viewer::{Beat, Cue};
use crate::components::Position;
use crate::objective::LevelProgress;
use crate::platform::MovingPlatform;

/// How far apart two points are at most that are one stop, m.
const SAME_STOP: f32 = 0.01;
/// How near the distance a platform is due at counts as it, m: more than half
/// of what any platform moves in a frame, so that none skips past it.
const DUE_TOLERANCE: f32 = 0.1;

/// Whether `cue` has come for `character`, playing `beat` in `world`.
pub(super) fn given(world: &World, character: Entity, beat: &Beat, cue: Cue) -> bool {
    let positions = world.read_storage::<Position>();
    match cue {
        Cue::PlatformDue { stop, away } => {
            let platforms = world.read_storage::<MovingPlatform>();
            (&platforms, &positions).join().any(|(platform, position)| {
                let bound_for = platform.route.target_point();
                (bound_for - stop.coords).norm() < SAME_STOP
                    && ((position.0 - stop.coords).norm() - away).abs() <= DUE_TOLERANCE
            })
        }
        Cue::SolidsTaken => world.read_resource::<LevelProgress>().solids_outstanding() == 0,
        Cue::AsFarAs(place) => positions
            .get(character)
            .is_some_and(|position| is_as_far_as(position.0, place, beat.direction)),
    }
}

/// Whether one at `position`, going the way `direction` points, has come level
/// with `place` or passed it.
fn is_as_far_as(position: Vector3<f32>, place: Point3<f32>, direction: Vector3<f32>) -> bool {
    (position - place.coords).dot(&direction) >= 0.0
}

#[cfg(test)]
mod tests {
    use specs::Builder;

    use super::*;
    use crate::platform::{RouteLoop, SeekMotion};

    #[test]
    fn a_place_is_reached_however_far_to_its_side() {
        let place = Point3::new(16.0, 10.0, 5.0);
        let west = -Vector3::x();
        assert!(!is_as_far_as(Vector3::new(16.5, 10.0, 5.0), place, west));
        assert!(is_as_far_as(Vector3::new(15.9, 13.0, 9.0), place, west));
    }

    /// A platform is due on its way in, with that far to go: not as it leaves
    /// for its other stop, nor once there is too little time left to meet it.
    #[test]
    fn a_platform_is_due_only_on_its_way_in() {
        let mut world = World::new();
        world.register::<Position>();
        world.register::<MovingPlatform>();
        let [dock, far] = [12.0, 30.0].map(|z| Vector3::new(0.0, 10.0, z));
        let near_the_dock = dock + Vector3::z() * 1.5;
        let character = world.create_entity().with(Position(dock)).build();
        let cue = Cue::PlatformDue {
            stop: dock.into(),
            away: 1.5,
        };
        let mut comes = |at: Vector3<f32>, from: Vector3<f32>, to: Vector3<f32>| {
            let route =
                MovingPlatform::new(vec![from, to], RouteLoop::Shuttle, SeekMotion::default());
            let platform = world.create_entity().with(Position(at)).with(route).build();
            let comes = given(&world, character, &Beat::stand(1.0), cue);
            world.delete_entity(platform).unwrap();
            comes
        };

        assert!(!comes(far, far, dock), "it is on its way, but far off");
        assert!(comes(near_the_dock, far, dock));
        assert!(!comes(near_the_dock, dock, far), "it is leaving");
        assert!(!comes(dock, far, dock), "it is about to turn");
    }
}
