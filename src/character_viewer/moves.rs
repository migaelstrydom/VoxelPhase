//! What the scripts that ride platforms are made of.
//!
//! Platforms run to a timetable of their own, so a beat here waits for a
//! platform to come, or for the character to get somewhere, and its seconds
//! are the longest it waits ([`Cue`]). Only a jump, a throw and a pause are
//! just seconds. They are the player's own: every step on the ground is
//! [`timed`](Beat::timed).

use nalgebra::{Point3, Vector3};

use crate::aim::Launch;
use crate::anim_viewer::{Beat, Cue, Script};
use crate::character::LocomotionConfig;
use crate::projectile::{grenade_launch, look_along, GrenadeConfig};

use super::pace::player_pace;

/// The longest a wait for a platform lasts, s: more than any of them takes to
/// come round.
const ROUND: f32 = 40.0;
/// How far off a ring of shock is jumped, m: about a third of a second.
const RING_NEAR: f32 = 2.4;
/// The longest a wait for one lasts, s.
const RING_WAIT: f32 = 15.0;
/// The longest a ride on what drifts with the water lasts, s: held up on the
/// way it may never get there.
const DRIFT: f32 = 40.0;
/// The longest a walk lasts, s, over what it needs at the player's pace.
pub const DAWDLE: f32 = 1.5;
/// The longest a swim to a place lasts, s: a swimmer's pace depends on the water.
const SWIM: f32 = 12.0;
/// How finely a lob's aim is searched, rad, and over how many steps to either
/// side of level.
const AIM_STEP: f32 = 0.002;
const AIM_STEPS: i32 = 750;
/// How near its target a lob has to pass, m.
const ON_TARGET: f32 = 0.05;

/// A leg over the ground from `from` to `to`, both `(x, z)`: the way it goes,
/// its length and where it ends.
fn leg(from: (f32, f32), to: (f32, f32)) -> (Vector3<f32>, f32, Cue) {
    let way = Vector3::new(to.0 - from.0, 0.0, to.1 - from.1);
    let end = Cue::AsFarAs(Point3::new(to.0, 0.0, to.1));
    (way.normalize(), way.norm(), end)
}

/// Walk the way from `from` to `to`, `(x, z)`, until level with `to`.
pub fn walk(from: (f32, f32), to: (f32, f32)) -> Beat {
    let (way, length, end) = leg(from, to);
    let (pace, _) = player_pace();
    Beat::walk(length / pace + DAWDLE)
        .timed()
        .towards(way)
        .until(end)
}

/// Run the way from `from` to `to`, `(x, z)`, until level with `to`.
pub fn run(from: (f32, f32), to: (f32, f32)) -> Beat {
    let (way, length, end) = leg(from, to);
    let (_, pace) = player_pace();
    Beat::run(length / pace + DAWDLE)
        .timed()
        .towards(way)
        .until(end)
}

/// Swim the way from `from` to `to`, `(x, z)`, until level with `to`.
pub fn swim(from: (f32, f32), to: (f32, f32)) -> Beat {
    let (way, _, end) = leg(from, to);
    Beat::walk(SWIM)
        .timed()
        .towards(way)
        .until(end)
        .named("swim")
}

/// Stand on what carries them until it has brought them `within` metres of
/// `(x, z)`.
pub fn carried(within: f32, x: f32, z: f32) -> Beat {
    let place = Point3::new(x, 0.0, z);
    Beat::stand(DRIFT)
        .until(Cue::Near { place, within })
        .named("carried")
}

/// Jump towards `(x, z)`, steering that way for `seconds`.
pub fn jump(seconds: f32, x: f32, z: f32) -> Beat {
    Beat::jump(seconds).towards(Vector3::new(x, 0.0, z).normalize())
}

/// Jump at a run towards `(x, z)`, steering that way for `seconds`.
pub fn running_jump(seconds: f32, x: f32, z: f32) -> Beat {
    Beat {
        sprint: true,
        ..jump(seconds, x, z)
    }
}

/// A level's stages played one after another, after a moment to come to rest.
pub fn in_order(stages: impl IntoIterator<Item = Vec<Beat>>) -> Script {
    stages
        .into_iter()
        .flatten()
        .fold(Script::new().then(Beat::stand(0.5)), Script::then)
}

/// Wait for a ring of shock to come, and jump it where they stand.
pub fn jump_the_ring(script: Script) -> Script {
    let ring = Cue::Shock { within: RING_NEAR };
    script
        .then(Beat::stand(RING_WAIT).named("wait").until(ring))
        .then(Beat::hop(1.4).named("jump"))
}

/// Throw towards `(x, y, z)`, and stand for `seconds`.
pub fn throw(seconds: f32, x: f32, y: f32, z: f32) -> Beat {
    Beat::stand(seconds).throwing_at(Vector3::new(x, y, z))
}

/// Throw from the ground at `from` so that the grenade comes down on `to`, by
/// the flattest arc that does, and stand for `seconds`. Panics if no throw
/// gets there.
pub fn lob(seconds: f32, from: [f32; 3], to: [f32; 3]) -> Beat {
    let aim = aim_at(from.into(), to.into())
        .unwrap_or_else(|| panic!("no throw from {from:?} reaches {to:?}"));
    Beat::stand(seconds).throwing_at(aim)
}

/// Where to aim, standing on the ground at `from`, for the flattest throw
/// that passes through `to`.
fn aim_at(from: Point3<f32>, to: Point3<f32>) -> Option<Vector3<f32>> {
    let level = (to - from).xz().normalize();
    (-AIM_STEPS..=AIM_STEPS)
        .map(|step| {
            let (up, along) = (step as f32 * AIM_STEP).sin_cos();
            Vector3::new(level.x * along, up, level.y * along)
        })
        .find(|aim| miss(from, *aim, to).abs() < ON_TARGET)
}

/// How far over `to` a grenade passes, thrown along `aim` from `from`, m.
fn miss(from: Point3<f32>, aim: Vector3<f32>, to: Point3<f32>) -> f32 {
    let launch = launch_from(from, aim);
    let away = (to - launch.origin).xz().norm();
    let there = launch.position_at(away / launch.velocity.xz().norm());
    there.y - to.y
}

/// The throw along `aim` of a player standing on the ground at `from`.
fn launch_from(from: Point3<f32>, aim: Vector3<f32>) -> Launch {
    let body = from + Vector3::y() * LocomotionConfig::player().collider_half_height;
    let (look_angle, camera_pitch) = look_along(aim);
    let config = GrenadeConfig::default();
    grenade_launch(&config, body, look_angle, camera_pitch, -Vector3::y())
}

/// Stand until a platform bound for its stop at `(x, y, z)` has `away` metres
/// still to go.
pub fn await_platform(away: f32, x: f32, y: f32, z: f32) -> Beat {
    let stop = Point3::new(x, y, z);
    Beat::stand(ROUND).until(Cue::PlatformDue { stop, away })
}

/// Stand until a platform bound for its stop at `(x, y, z)` lies `within`
/// metres of it, if it is not there already.
pub fn platform_docked(within: f32, x: f32, y: f32, z: f32) -> Beat {
    let stop = Point3::new(x, y, z);
    Beat::stand(ROUND).until(Cue::PlatformIn { stop, within })
}

#[cfg(test)]
mod tests {
    use super::*;

    const HERE: Point3<f32> = Point3::new(3.0, 10.0, -2.0);

    #[test]
    fn a_lob_passes_through_its_target() {
        for to in [
            Point3::new(3.0, 10.0, 10.0),
            Point3::new(28.0, 13.0, 18.0),
            Point3::new(-9.0, 6.0, -14.0),
        ] {
            let aim = aim_at(HERE, to).unwrap();
            let launch = launch_from(HERE, aim);
            let nearest = (0..3000)
                .map(|ms| (launch.position_at(ms as f32 * 0.001) - to).norm())
                .fold(f32::INFINITY, f32::min);
            assert!(nearest < 2.0 * ON_TARGET, "{nearest} m from {to}");
        }
    }

    #[test]
    fn a_target_out_of_reach_has_no_aim() {
        assert_eq!(aim_at(HERE, HERE + Vector3::new(0.0, 0.0, 200.0)), None);
    }
}
