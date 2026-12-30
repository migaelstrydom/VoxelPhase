use std::f32::consts::PI;

use specs::{Component, DenseVecStorage};

use crate::physics::constraint::keep_attitude;
use crate::physics::{ConstraintHandle, ConstraintKind, PhysicsWorld, Righting, RigidBodyHandle};

/// Within this of its attitude, rad, a body is righted: a rigid hold stands it
/// the rest of the way at once.
pub const RIGHTED: f32 = 8.0 * PI / 180.0;

/// How fast a body that was let go is turned back onto its attitude, rad/s.
/// Quicker than a swimmer is laid over (`SwimConfig::pitch_rate`), which it
/// has to keep up with; and slow enough that what it touches on the way is
/// bumped and no more.
const RIGHTING_RATE: f32 = 4.0;

/// How hard it is turned back, as a multiple of how hard gravity tips it over:
/// enough to stand it up from lying, and too little to do anything but lean
/// on a roof too low to stand under.
const RIGHTING_STRENGTH: f32 = 3.0;

/// The constraint holding a character's body at its attitude, for a character
/// whose body can lie down — to swim, or knocked down.
///
/// A character without one is held upright by whatever its spawner gave it,
/// and swims standing up. `CharacterState::body_pitch` is the pitch asked
/// for; this is where it is handed to the engine.
#[derive(Component, Debug, Clone, Copy)]
#[storage(DenseVecStorage)]
pub struct AttitudeControl {
    /// A `ConstraintKind::KeepAttitude` on the character's body.
    constraint: ConstraintHandle,
    /// Whether the body, held rigidly, has still to be turned back onto its
    /// attitude, having been let go.
    righting: bool,
    /// How it is turned back.
    turned_back: Righting,
}

/// How firmly the attitude is held.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AttitudeHold {
    /// Exactly, at any cost: a character in control of itself. A body that
    /// had been let go is turned back to it first, at a steady rate.
    Rigid,
    /// Sprung toward it, `compliance` rad per N·m: a body righting itself,
    /// which takes time and can be stopped.
    Sprung { compliance: f32 },
    /// Not at all: the body turns however the world turns it.
    Released,
}

impl AttitudeControl {
    /// Of a body at its attitude, held by `constraint`, which gravity tips
    /// over `tipping` N·m per radian it leans.
    pub fn new(constraint: ConstraintHandle, tipping: f32) -> Self {
        Self {
            constraint,
            righting: false,
            turned_back: Righting {
                rate: RIGHTING_RATE,
                torque: RIGHTING_STRENGTH * tipping,
            },
        }
    }

    /// Hold the body at `pitch` from now on, as firmly as `hold` says. A
    /// constraint that has been removed — a corpse's — is left alone.
    pub fn hold(&mut self, physics: &mut PhysicsWorld, pitch: f32, hold: AttitudeHold) {
        self.righting =
            hold != AttitudeHold::Rigid || (self.righting && !self.is_righted(physics, pitch));
        let Some(constraint) = physics.constraint_mut(self.constraint) else {
            return;
        };
        if let ConstraintKind::KeepAttitude {
            pitch: held,
            compliance,
            max_impulse,
            righting,
            ..
        } = &mut constraint.kind
        {
            *held = pitch;
            (*compliance, *max_impulse) = match hold {
                AttitudeHold::Rigid => (0.0, f32::INFINITY),
                AttitudeHold::Sprung { compliance } => (compliance, f32::INFINITY),
                AttitudeHold::Released => (0.0, 0.0),
            };
            *righting = (hold == AttitudeHold::Rigid && self.righting).then_some(self.turned_back);
        }
    }

    /// Whether the body is within `RIGHTED` of its attitude at `pitch`.
    fn is_righted(&self, physics: &PhysicsWorld, pitch: f32) -> bool {
        let Some(ConstraintKind::KeepAttitude { body, .. }) = physics
            .constraint(self.constraint)
            .map(|constraint| &constraint.kind)
        else {
            return true;
        };
        physics.body(*body).map_or(true, |body| {
            let (off, _, _) = keep_attitude::attitude_error(&body.rotation(), pitch);
            off.norm() <= RIGHTED
        })
    }
}

/// How hard gravity tips `body` over as it leans, N·m per radian: its weight
/// times how high its centre stands, m.
pub fn tipping(physics: &PhysicsWorld, body: RigidBodyHandle, centre_height: f32) -> f32 {
    let mass = physics.body(body).map_or(0.0, |body| body.mass());
    mass * physics.config().gravity.norm() * centre_height
}

/// Move `current` toward `target` at no more than `rate` per second.
pub fn approach(current: f32, target: f32, rate: f32, dt: f32) -> f32 {
    let step = rate * dt;
    current + (target - current).clamp(-step, step)
}

#[cfg(test)]
mod tests {
    use std::f32::consts::FRAC_PI_2;

    use nalgebra::{Point3, UnitQuaternion, Vector3};

    use super::*;
    use crate::app::spawners::create_player_body;
    use crate::character::LocomotionConfig;
    use crate::debug::DebugLines;
    use crate::harm::{worst_blow, Band, HarmConfig};
    use crate::physics::bench_harness::geometry::{EmptyGeometry, FlatQuadGeometry};
    use crate::physics::{
        ColliderDesc, PhysicsConfig, RigidBodyDesc, SequentialStepper, StaticGeometry, Stepper,
    };

    const FRAME_DT: f32 = 1.0 / 60.0;

    /// The player's body laid on flat ground turned by `lying`, let go, and held at
    /// `hold` and the pitch `pitch` gives each frame: its rotation and
    /// centre after each of `frames` frames.
    fn held(
        lying: UnitQuaternion<f32>,
        hold: AttitudeHold,
        pitch: impl Fn(usize) -> f32,
        frames: usize,
    ) -> Vec<(UnitQuaternion<f32>, Point3<f32>)> {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let locomotion = LocomotionConfig::player();
        let at = Point3::new(3.0, locomotion.collider_radius + 0.01, 1.0);
        let (body, constraint) = create_player_body(&mut world, at, &locomotion);
        world.body_mut(body).unwrap().set_rotation(lying);
        world.wake_body(body);
        let mut control = AttitudeControl::new(
            constraint,
            tipping(&world, body, locomotion.collider_half_height),
        );
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let ground = FlatQuadGeometry::new(50.0);
        let mut debug = DebugLines::default();
        control.hold(&mut world, 0.0, AttitudeHold::Released);
        (0..frames)
            .map(|frame| {
                control.hold(&mut world, pitch(frame), hold);
                stepper.step(&mut world, FRAME_DT, &ground, &[], &[], &mut debug);
                let body = world.body(body).unwrap();
                (body.rotation(), body.position())
            })
            .collect()
    }

    /// How far a body turned by `rotation` leans from upright, rad.
    fn lean(rotation: &UnitQuaternion<f32>) -> f32 {
        (rotation * Vector3::y()).y.clamp(-1.0, 1.0).acos()
    }

    fn on_its_side() -> UnitQuaternion<f32> {
        UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 1.5)
    }

    /// Let go, a body lying down stays down.
    #[test]
    fn a_released_body_lies_where_it_fell() {
        let held = held(on_its_side(), AttitudeHold::Released, |_| 0.0, 60);
        let lean = lean(&held[59].0);
        assert!(lean > 1.3, "it rose to {lean}");
    }

    /// The player's body lying along +z on its front (`face_up` false) or
    /// its back, rolled a further `roll` about its length.
    fn lying(face_up: bool, roll: f32) -> UnitQuaternion<f32> {
        let pitch = if face_up { -FRAC_PI_2 } else { FRAC_PI_2 };
        UnitQuaternion::from_axis_angle(&Vector3::x_axis(), pitch)
            * UnitQuaternion::from_axis_angle(&Vector3::y_axis(), roll)
    }

    /// Sprung lying along its heading, as a knocked-down body gathering
    /// itself is, a body lying nearly on its side turns onto its front or
    /// its back within `gather_time`, still lying, rocks back no more than a
    /// quarter of the way, and rolls no further than about its width.
    #[test]
    fn a_body_held_lying_turns_from_its_side_onto_its_front_or_back() {
        let config = LocomotionConfig::player();
        let compliance = config.down.gather_compliance;
        let frames = (config.down.gather_time / FRAME_DT).round() as usize;
        for face_up in [false, true] {
            let pitch = if face_up { -FRAC_PI_2 } else { FRAC_PI_2 };
            let start = lying(face_up, 80f32.to_radians());
            let held = held(
                start,
                AttitudeHold::Sprung { compliance },
                |_| pitch,
                2 * frames,
            );
            let off_face = |rotation: &UnitQuaternion<f32>| {
                let belly = (rotation * Vector3::z()).y;
                let facing = if face_up { belly } else { -belly };
                facing.clamp(-1.0, 1.0).acos()
            };
            let (rotation, centre) = held[frames - 1];
            assert!(
                off_face(&rotation) < 0.25,
                "face up {face_up}: {:.2} rad off its face",
                off_face(&rotation)
            );
            let rocked = held[frames..]
                .iter()
                .map(|(rotation, _)| off_face(rotation))
                .fold(0.0, f32::max);
            assert!(rocked < 0.45, "face up {face_up}: rocked {rocked:.2} rad");
            assert!(lean(&rotation) > 1.4, "face up {face_up}: rose");
            let rolled = (centre.x - 3.0).abs();
            assert!(rolled < 0.5, "face up {face_up}: rolled {rolled:.2} m");
        }
    }

    /// Sprung as a knocked-down body getting up is, pitched toward standing
    /// at `rise_rate` from lying on its front or its back, it stands within
    /// `rise_limit`, and does not pop up off its feet on the way.
    #[test]
    fn a_body_pitched_up_from_lying_stands_within_its_rise_limit() {
        let config = LocomotionConfig::player();
        let down = config.down;
        let frames = (down.rise_limit / FRAME_DT).round() as usize;
        for face_up in [false, true] {
            let lying_pitch = if face_up { -FRAC_PI_2 } else { FRAC_PI_2 };
            let step = down.rise_rate * FRAME_DT;
            let pitch = |frame: usize| {
                let rose = step * frame as f32;
                lying_pitch.signum() * (FRAC_PI_2 - rose).max(0.0)
            };
            let held = held(
                lying(face_up, 0.0),
                AttitudeHold::Sprung {
                    compliance: down.rise_compliance,
                },
                pitch,
                frames,
            );
            let stood = held
                .iter()
                .position(|(rotation, _)| lean(rotation) <= down.upright_tilt)
                .unwrap_or_else(|| {
                    panic!(
                        "face up {face_up}: still leaning {:.2}",
                        lean(&held[frames - 1].0)
                    )
                });
            let highest = held[..=stood]
                .iter()
                .map(|(_, centre)| centre.y)
                .fold(0.0, f32::max);
            assert!(
                highest <= config.collider_half_height + 0.03,
                "face up {face_up}: popped up to {highest}"
            );
        }
    }

    /// How far below lying a body hangs head down, rad.
    const HEAD_DOWN: f32 = 0.7;

    /// What a body lies against, let go, when it is held upright again.
    #[derive(Debug, Clone, Copy, PartialEq)]
    enum Against {
        /// The ground alone.
        Ground,
        /// A wall at its head.
        Wall,
        /// A wall it hangs head down beside, afloat: to come upright it has to
        /// pass through lying, for which there is no room.
        WallAfloat,
        /// A roof as high over the ground as this share of the body's height.
        LowRoof(f32),
        /// A roof it floats up against, no ground under it.
        Roof,
        /// A slab afloat that it has come up under.
        Slab,
    }

    /// A body of `locomotion`'s size lying turned by `lying`, let go, and held
    /// upright from now on: its fastest, m/s, and its worst blow, in two
    /// seconds at `frame_rate`.
    fn stood_up_from(
        lying: UnitQuaternion<f32>,
        against: Against,
        locomotion: &LocomotionConfig,
        frame_rate: f32,
    ) -> (f32, Band) {
        let (radius, half) = (locomotion.collider_radius, locomotion.collider_half_height);
        let afloat = matches!(against, Against::WallAfloat | Against::Roof | Against::Slab);
        let mut config = PhysicsConfig::default();
        if afloat {
            config.gravity = Vector3::zeros();
        }
        let mut world = PhysicsWorld::new(config);
        let at = Point3::new(3.0, radius + 0.005, 1.0);
        let (body, constraint) = create_player_body(&mut world, at, locomotion);
        let turned = if against == Against::WallAfloat {
            let head_down = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), HEAD_DOWN);
            head_down * lying
        } else {
            lying
        };
        let reach = (half - radius) * (turned * Vector3::y()).z.abs() + radius;
        world.body_mut(body).unwrap().set_rotation(turned);
        world.wake_body(body);
        let over = at.y + radius + 0.005;
        let (desc, half_extents) = match against {
            Against::Ground => (None, Vector3::zeros()),
            Against::Wall => (
                Some(at + Vector3::z() * (half + 0.51)),
                Vector3::new(5.0, 3.0, 0.5),
            ),
            Against::WallAfloat => (
                Some(at + Vector3::z() * (reach + 0.51)),
                Vector3::new(5.0, 3.0, 0.5),
            ),
            Against::LowRoof(share) => (
                Some(Point3::new(at.x, 2.0 * half * share + 0.5, at.z)),
                Vector3::new(5.0, 0.5, 5.0),
            ),
            Against::Roof => (
                Some(Point3::new(at.x, over + 0.5, at.z)),
                Vector3::new(5.0, 0.5, 5.0),
            ),
            Against::Slab => (
                Some(Point3::new(at.x + 0.3, over + 0.2, at.z)),
                Vector3::new(1.0, 0.2, 1.0),
            ),
        };
        if let Some(centre) = desc {
            let desc = match against {
                Against::Slab => RigidBodyDesc::dynamic(),
                _ => RigidBodyDesc::static_body(),
            };
            let block = world.create_body(desc.position(centre));
            let shape = ColliderDesc::box_shape(half_extents).density(300.0);
            world.attach_collider(block, shape);
            world.wake_body(block);
        }

        let mut control = AttitudeControl::new(constraint, tipping(&world, body, half));
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let flat = FlatQuadGeometry::new(50.0);
        let ground: &dyn StaticGeometry = if afloat { &EmptyGeometry } else { &flat };
        let mut debug = DebugLines::default();
        let harm = HarmConfig::default();
        let (mut fastest, mut worst) = (0.0_f32, Band::Light);
        control.hold(&mut world, 0.0, AttitudeHold::Released);
        for _ in 0..(2.0 * frame_rate) as usize {
            control.hold(&mut world, 0.0, AttitudeHold::Rigid);
            stepper.step(&mut world, 1.0 / frame_rate, ground, &[], &[], &mut debug);
            let now = world.body(body).unwrap();
            fastest = fastest.max(now.linear_velocity().norm());
            if let Some(blow) = worst_blow(&world, body, true, &[], &harm) {
                worst = worst.max(blow.band(&harm));
            }
        }
        (fastest, worst)
    }

    /// Held upright again from lying, as one knocked down in the water is when
    /// its time down is up, a body is not flung by what it lies against, nor
    /// knocked down by it.
    #[test]
    fn a_body_held_upright_from_lying_is_not_flung() {
        let player = LocomotionConfig::player();
        let tall = LocomotionConfig::creature(1.0, 0.4, 0.9);
        for against in [
            Against::Ground,
            Against::Wall,
            Against::WallAfloat,
            Against::LowRoof(0.6),
            Against::LowRoof(0.7),
            Against::LowRoof(0.85),
            Against::LowRoof(0.95),
            Against::Roof,
            Against::Slab,
        ] {
            for locomotion in [&player, &tall] {
                for (face_up, roll) in [(false, 0.0), (true, 0.0), (false, 1.2), (true, 1.2)] {
                    for frame_rate in [60.0, 30.0] {
                        let lying = lying(face_up, roll);
                        let (fastest, worst) =
                            stood_up_from(lying, against, locomotion, frame_rate);
                        assert!(
                            fastest < 4.0 && worst == Band::Light,
                            "{against:?}, face up {face_up}, rolled {roll}, {frame_rate} fps: \
                             {fastest} m/s, {worst:?}"
                        );
                    }
                }
            }
        }
    }

    /// Let go and all but upright, as a body that has just got up is, it is
    /// stood straight as fast as one that was never let go.
    #[test]
    fn a_body_all_but_upright_is_stood_straight_at_once() {
        // Just inside the lean a body getting up is taken to be on its feet at.
        let leaning = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 7.9f32.to_radians());
        let after =
            |frames| lean(&held(leaning, AttitudeHold::Rigid, |_| 0.0, frames)[frames - 1].0);
        let (first, last) = (after(1), after(4));
        assert!(first < 3f32.to_radians(), "after a frame it leans {first}");
        assert!(last < 1f32.to_radians(), "after four it leans {last}");
    }
}
