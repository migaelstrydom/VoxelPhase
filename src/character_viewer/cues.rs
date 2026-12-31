//! Whether what a script waits for has come, in the level it is played in.

use nalgebra::{Point3, Vector3};
use specs::{Entity, Join, World, WorldExt};

use crate::anim_viewer::{Beat, Cue, Script};
use crate::character::Dragged;
use crate::components::Position;
use crate::core::error::{EngineError, EngineResult};
use crate::creature::ShockRing;
use crate::objective::LevelProgress;
use crate::platform::{MovingPlatform, Route};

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
            any_bound_for(world, stop, |left| (left - away).abs() <= DUE_TOLERANCE)
        }
        Cue::PlatformIn { stop, within } => any_bound_for(world, stop, |left| left <= within),
        Cue::SolidsTaken => world.read_resource::<LevelProgress>().solids_outstanding() == 0,
        Cue::Caught => world.read_storage::<Dragged>().contains(character),
        Cue::Shock { within } => positions.get(character).is_some_and(|position| {
            let rings = world.read_storage::<ShockRing>();
            let coming = (&rings)
                .join()
                .any(|ring| (0.0..=within).contains(&ring.short_of(Point3::from(position.0))));
            coming
        }),
        Cue::AsFarAs(place) => positions
            .get(character)
            .is_some_and(|position| is_as_far_as(position.0, place, beat.direction)),
        Cue::Near { place, within } => positions
            .get(character)
            .is_some_and(|position| (position.0 - place.coords).xz().norm() <= within),
    }
}

/// Whether a platform is on its way to `stop` with a distance left that is
/// `near` enough, m.
fn any_bound_for(world: &World, stop: Point3<f32>, near: impl Fn(f32) -> bool) -> bool {
    let platforms = world.read_storage::<MovingPlatform>();
    let positions = world.read_storage::<Position>();
    (&platforms, &positions).join().any(|(platform, position)| {
        let route = &platform.route;
        is_stop(route.target_point(), stop) && near(route.remaining(&position.0))
    })
}

/// Refuses a script that waits for a platform at a stop on no platform's
/// route: a cue that could never come.
pub fn check(world: &World, script: &Script) -> EngineResult<()> {
    let platforms = world.read_storage::<MovingPlatform>();
    let calls_at = |route: &Route, stop| route.waypoints().iter().any(|&w| is_stop(w, stop));
    for beat in &script.beats {
        let Some(Cue::PlatformDue { stop, .. } | Cue::PlatformIn { stop, .. }) = beat.until else {
            continue;
        };
        if !platforms.join().any(|p| calls_at(&p.route, stop)) {
            return Err(EngineError::InvalidState(format!(
                "\"{}\" waits for a platform at {stop}, where none stops",
                beat.label
            )));
        }
    }
    Ok(())
}

fn is_stop(waypoint: Vector3<f32>, stop: Point3<f32>) -> bool {
    (waypoint - stop.coords).norm() < SAME_STOP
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

    /// Near is as far as `within` on the map, whatever the height between.
    #[test]
    fn a_place_is_near_by_its_distance_on_the_map() {
        let cue = Cue::Near {
            place: Point3::new(16.0, 0.0, 5.0),
            within: 2.0,
        };
        let comes = |at: Vector3<f32>| {
            let (world, character) = world_with(at, Vector3::zeros(), at);
            given(&world, character, &Beat::stand(1.0), cue)
        };
        assert!(comes(Vector3::new(17.2, 0.0, 6.5)), "1.9 m off");
        assert!(!comes(Vector3::new(17.5, 0.0, 6.5)), "2.1 m off");
        assert!(
            comes(Vector3::new(17.2, 30.0, 6.5)),
            "1.9 m off, high over it"
        );
    }

    /// A world with a character in it and a platform at `at`, on its way from
    /// `from` to `to`.
    fn world_with(at: Vector3<f32>, from: Vector3<f32>, to: Vector3<f32>) -> (World, Entity) {
        let mut world = World::new();
        world.register::<Position>();
        world.register::<MovingPlatform>();
        let route = MovingPlatform::new(vec![from, to], RouteLoop::Shuttle, SeekMotion::default());
        world.create_entity().with(Position(at)).with(route).build();
        let character = world.create_entity().with(Position(to)).build();
        (world, character)
    }

    /// The dock and the far stop of a platform that runs along z.
    fn stops() -> [Vector3<f32>; 2] {
        [12.0, 30.0].map(|z| Vector3::new(0.0, 10.0, z))
    }

    /// A platform is due on its way in, with that far to go: not as it leaves
    /// for its other stop, nor once there is too little time left to meet it.
    #[test]
    fn a_platform_is_due_only_on_its_way_in() {
        let [dock, far] = stops();
        let near_the_dock = dock + Vector3::z() * 1.5;
        let cue = Cue::PlatformDue {
            stop: dock.into(),
            away: 1.5,
        };
        let comes = |at, from, to| {
            let (world, character) = world_with(at, from, to);
            given(&world, character, &Beat::stand(1.0), cue)
        };

        assert!(!comes(far, far, dock), "it is on its way, but far off");
        assert!(comes(near_the_dock, far, dock));
        assert!(!comes(near_the_dock, dock, far), "it is leaving");
        assert!(!comes(dock, far, dock), "it is about to turn");
        let knocked_aside = near_the_dock + Vector3::x() * 2.0;
        assert!(comes(knocked_aside, far, dock), "it has as far to go");
    }

    #[test]
    fn a_platform_is_in_from_there_to_its_stop_and_not_as_it_leaves() {
        let [dock, far] = stops();
        let cue = Cue::PlatformIn {
            stop: dock.into(),
            within: 1.0,
        };
        let comes = |left: f32, from, to| {
            let (world, character) = world_with(dock + Vector3::z() * left, from, to);
            given(&world, character, &Beat::stand(1.0), cue)
        };

        assert!(!comes(1.5, far, dock), "it is still coming");
        assert!(comes(0.9, far, dock));
        assert!(comes(0.5, far, dock), "it lies short of its stop");
        assert!(!comes(0.5, dock, far), "it is leaving");
    }

    #[test]
    fn a_script_may_wait_only_at_a_stop_some_platform_has() {
        let [dock, far] = stops();
        let (world, _) = world_with(far, far, dock);
        let waits_at = |stop: Vector3<f32>| {
            let cue = Cue::PlatformDue {
                stop: stop.into(),
                away: 1.0,
            };
            Script::new().then(Beat::stand(9.0).named("wait for it").until(cue))
        };
        assert!(check(&world, &waits_at(dock)).is_ok());
        let error = check(&world, &waits_at(dock + Vector3::y() * 0.1)).unwrap_err();
        assert!(error.to_string().contains("wait for it"), "{error}");
    }
}
