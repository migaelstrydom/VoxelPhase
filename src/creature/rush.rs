use nalgebra::{Point3, Vector3};

use crate::physics::{CastObstacles, PhysicsWorld, RigidBodyHandle, SphereCast, StaticGeometry};

/// How far above the ground under it a rush is looked along, m, at the
/// least: the striker's body does not meet what it stands on.
const OVER_GROUND: f32 = 0.1;

/// The least gap a striker rushes across, as a share of its run-up: across
/// less, it meets what it strikes at under seven tenths of its speed, and
/// it backs off instead.
const NEAREST_SHARE_OF_RUN_UP: f32 = 0.5;

/// Half the width of what a rush is thrown at, m: the player's.
const TARGET_RADIUS: f32 = 0.25;

/// How far above or below its centre what a rush is thrown at can be met,
/// m: half the player's height.
const TARGET_HALF_HEIGHT: f32 = 0.5;

/// The steepest ground a rush runs up or down, as rise over run: it meets
/// what stands that much higher or lower for each metre it crosses.
const STEEPEST: f32 = 0.8;

/// The step a rush and its target are reckoned ahead in, s.
const RECKONING: f32 = 1.0 / 60.0;

/// The longest a rush is reckoned ahead, s.
const LONGEST: f32 = 4.0;

/// The shortest a leap lasts, s, at a target it is all but on top of.
const SHORTEST_LEAP: f32 = 0.05;

/// Seconds a striker drives on once it has crossed the gap: into what it
/// meets.
const FOLLOW_THROUGH: f32 = 0.1;

/// The same for a stoop, which skims on over the ground past what it missed,
/// and strikes what steps into its way.
const SKIMS_ON: f32 = 0.35;

/// How far past where it lands a leap needs ground, m: it comes down moving.
const LANDS_WITH: f32 = 1.0;

/// A blow struck with the whole body. Its wind-up over, the striker drives
/// itself along a line toward `speed`, as hard as its legs or wings
/// drive it, across the gap to what it strikes: what it
/// gives that is the two bodies colliding, judged as any other hit. Its
/// weight and its speed decide how hard, and it is pushed back by what it
/// gives. The line is the way it faces, level, or straight at what it
/// strikes ([`RushAim`]).
///
/// ```text
///   side view, the striker facing right
///      ┌─┐
///      │ │
///      │✚│ ◯ ────── carry ──────▶ ◯   its body, `radius` wide, swept at
///      │ │                             the height of what it strikes
///      └─┘
///          ├─ run-up ─┤                up to speed; it rushes nothing
///                                      nearer than half of it
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rush {
    /// The speed it drives its body toward, m/s.
    pub speed: f32,
    /// How hard it drives toward it, m/s²: about what its legs or its wings
    /// give it. A leap is at speed as it leaves the ground. It sets how far back it rushes from, and for how long.
    pub grip: f32,
    /// How far ahead of where it stands the rush carries its body, m: what
    /// it can meet.
    pub carry: f32,
    /// Its body's half-width, m.
    pub radius: f32,
    /// How far its body reaches above and below its centre, m.
    pub half_height: f32,
    /// Which way it goes.
    pub aim: RushAim,
}

/// Which way a rush goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RushAim {
    /// Along the way the striker faces, level, at the height of what it
    /// strikes: a lunge or a charge, which it squares up to first.
    Facing,
    /// From where it is straight at what it strikes: a stoop from above.
    AtTarget,
    /// Through the air, to come down where what it strikes will be: a
    /// pounce. `Rush::speed` is how fast it goes over the ground.
    Leap,
}

/// Where a rush meets a target that goes on as it goes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Meeting {
    /// Where the target's centre is then.
    pub at: Point3<f32>,
    /// The gap the rush crosses to it, m.
    pub gap: f32,
    /// Seconds the rush drives to cross it, and on into what it meets.
    pub seconds: f32,
}

impl Rush {
    /// Seconds it drives on once it has crossed the gap.
    fn follow_through(&self) -> f32 {
        match self.aim {
            RushAim::Facing | RushAim::Leap => FOLLOW_THROUGH,
            RushAim::AtTarget => SKIMS_ON,
        }
    }

    /// The gap its body needs to get up to speed from a standstill, m.
    pub fn run_up(&self) -> f32 {
        match self.aim {
            RushAim::Facing | RushAim::AtTarget => self.speed.powi(2) / (2.0 * self.grip),
            RushAim::Leap => 0.0,
        }
    }

    /// The least gap it rushes across, m.
    pub fn nearest(&self) -> f32 {
        self.run_up() * NEAREST_SHARE_OF_RUN_UP
    }

    /// Seconds it drives to cross `gap` from a standstill, and on into
    /// what it meets there.
    pub fn seconds_across(&self, gap: f32) -> f32 {
        let run_up = self.run_up();
        let getting_up = (2.0 * gap.clamp(0.0, run_up) / self.grip).sqrt();
        let at_speed = (gap - run_up).max(0.0) / self.speed;
        getting_up + at_speed + self.follow_through()
    }

    /// Where a rush thrown now at `target` starts and the way it goes (unit
    /// length), for a striker centred at `centre` and facing `facing`
    /// (level, unit length). Along its facing, it goes at the height of its
    /// own nearest the target's, though not so low that it meets its own
    /// ground. `None` for a stoop or a leap at a target
    /// at its centre.
    pub fn line(
        &self,
        centre: Point3<f32>,
        facing: Vector3<f32>,
        target: Point3<f32>,
    ) -> Option<(Point3<f32>, Vector3<f32>)> {
        match self.aim {
            RushAim::Facing => {
                let reach = (self.half_height - self.radius).max(0.0);
                let lowest = (centre.y - reach + OVER_GROUND).min(centre.y);
                let at = target.y.clamp(lowest, (centre.y + reach).max(lowest));
                Some((Point3::new(centre.x, at, centre.z), facing))
            }
            RushAim::AtTarget => Some((centre, (target - centre).try_normalize(1e-4)?)),
            RushAim::Leap => {
                let over = self.landing(target) - centre;
                Some((centre, over.try_normalize(1e-4)?))
            }
        }
    }

    /// Where its centre is, standing where a target centred at `target`
    /// stands.
    fn landing(&self, target: Point3<f32>) -> Point3<f32> {
        target + Vector3::y() * (self.half_height - TARGET_HALF_HEIGHT)
    }

    /// The velocity a leap leaves the ground at, from `centre`, to come down
    /// under `gravity` (m/s²) where a target centred at `target` stands, or
    /// as far that way as it carries. It goes at its full speed however near
    /// that is, so that it hits as hard; steeper than one in one it goes as
    /// fast up or down as it otherwise would across.
    pub fn takeoff(&self, centre: Point3<f32>, target: Point3<f32>, gravity: f32) -> Vector3<f32> {
        let over = self.landing(target) - centre;
        let level = Vector3::new(over.x, 0.0, over.z).cap_magnitude(self.carry);
        let seconds = (level.norm().max(over.y.abs()) / self.speed).max(SHORTEST_LEAP);
        let up = over.y / seconds + 0.5 * gravity * seconds;
        level / seconds + Vector3::y() * up
    }

    /// How far a rush has gone `seconds` after it was thrown, m.
    fn gone(&self, seconds: f32) -> f32 {
        if self.aim == RushAim::Leap {
            return self.speed * seconds;
        }
        let getting_up = seconds.clamp(0.0, self.speed / self.grip);
        0.5 * self.grip * getting_up.powi(2) + self.speed * (seconds - getting_up).max(0.0)
    }

    /// The gap between the striker at `centre` and a target at `at`, m: laid
    /// level for a rush along its facing. Negative where they overlap. A
    /// leap's is all the way to where the target stands.
    fn gap(&self, centre: Point3<f32>, at: Point3<f32>) -> f32 {
        let across = at - centre;
        match self.aim {
            RushAim::Facing => across.xz().norm() - self.radius - TARGET_RADIUS,
            RushAim::AtTarget => across.norm() - self.radius - TARGET_RADIUS,
            RushAim::Leap => across.xz().norm(),
        }
    }

    /// Where a rush thrown `delay` seconds from now from `centre`, whichever
    /// way that takes it, first meets a target at `target` going on at
    /// `velocity`. `None` if the target gets nowhere the rush carries to in
    /// time, or is on top of the striker as it is thrown.
    pub fn meeting(
        &self,
        centre: Point3<f32>,
        target: Point3<f32>,
        velocity: Vector3<f32>,
        delay: f32,
    ) -> Option<Meeting> {
        let steps = (LONGEST / RECKONING) as usize;
        (0..=steps)
            .map(|step| step as f32 * RECKONING)
            .find_map(|rushing| {
                let at = target + velocity * (delay + rushing);
                let gap = self.gap(centre, at);
                (gap <= self.gone(rushing)).then_some(Meeting {
                    at,
                    gap,
                    seconds: rushing + self.follow_through(),
                })
            })
            .filter(|meeting| (0.0..=self.carry).contains(&meeting.gap))
    }

    /// How far the ground must go on, m, for a rush thrown across `gap`. A
    /// stoop needs none.
    pub fn ground_needed(&self, gap: f32) -> f32 {
        match self.aim {
            RushAim::Facing => gap,
            RushAim::AtTarget => 0.0,
            RushAim::Leap => gap + LANDS_WITH,
        }
    }

    /// Whether nothing but `target`'s body stands in a rush's way from
    /// `centre` to `meeting`, and it meets it at its height there, on ground
    /// no steeper than it runs on.
    pub fn is_clear(
        &self,
        world: &PhysicsWorld,
        scenery: &dyn StaticGeometry,
        striker: RigidBodyHandle,
        target: Option<RigidBodyHandle>,
        centre: Point3<f32>,
        meeting: &Meeting,
    ) -> bool {
        let toward = Vector3::new(meeting.at.x - centre.x, 0.0, meeting.at.z - centre.z);
        let Some((origin, direction)) = self.line(
            centre,
            toward.try_normalize(1e-4).unwrap_or(toward),
            meeting.at,
        ) else {
            return false;
        };
        if self.aim == RushAim::Facing
            && (meeting.at.y - origin.y).abs()
                > self.radius + TARGET_HALF_HEIGHT + STEEPEST * meeting.gap
        {
            return false;
        }
        world
            .cast_sphere(
                scenery,
                &SphereCast {
                    origin,
                    direction,
                    length: meeting.gap,
                    radius: self.radius,
                    exclude: &[striker],
                    solid_bodies: true,
                    obstacles: CastObstacles::Everything,
                    filter: world.filter_of(striker),
                },
            )
            .map_or(true, |touch| touch.body.is_some() && touch.body == target)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::bench_harness::geometry::EmptyGeometry;
    use crate::physics::{ColliderDesc, PhysicsConfig, RigidBodyDesc};

    /// A body 1.2 m tall and 0.6 m wide, rushing 0.8 m to 4 m/s, which it
    /// is up to after 0.4 m.
    const RUSH: Rush = Rush {
        speed: 4.0,
        grip: 20.0,
        carry: 0.8,
        radius: 0.3,
        half_height: 0.6,
        aim: RushAim::Facing,
    };

    /// A rush across its run-up gets up to speed on the way, across more
    /// goes on at speed, and either drives on a little into what it meets.
    #[test]
    fn a_rush_lasts_as_long_as_its_gap_takes_to_cross() {
        assert!((RUSH.run_up() - 0.4).abs() < 1e-6);
        assert!((RUSH.nearest() - 0.2).abs() < 1e-6);
        assert!((RUSH.seconds_across(0.4) - (0.2 + FOLLOW_THROUGH)).abs() < 1e-6);
        assert!((RUSH.seconds_across(1.2) - (0.4 + FOLLOW_THROUGH)).abs() < 1e-6);
        assert!((RUSH.seconds_across(0.1) - (0.1 + FOLLOW_THROUGH)).abs() < 1e-6);
    }

    fn ball(world: &mut PhysicsWorld, at: Point3<f32>, radius: f32) -> RigidBodyHandle {
        let body = world.create_body(RigidBodyDesc::dynamic().position(at));
        world.attach_collider(body, ColliderDesc::sphere(radius).density(1000.0));
        body
    }

    /// A world with a striker centred 0.6 m up at the origin and a ball
    /// where `at` says.
    fn yard(at: Point3<f32>) -> (PhysicsWorld, RigidBodyHandle, RigidBodyHandle) {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let striker = ball(&mut world, Point3::new(0.0, 0.6, 0.0), 0.3);
        let target = ball(&mut world, at, 0.3);
        (world, striker, target)
    }

    const CENTRE: Point3<f32> = Point3::new(0.0, 0.6, 0.0);

    /// Whether `rush`, thrown from the striker of `yard` at its ball,
    /// standing at `at`, meets it with nothing else in the way.
    fn meets(
        rush: Rush,
        (world, striker, target): &(PhysicsWorld, RigidBodyHandle, RigidBodyHandle),
        at: Point3<f32>,
    ) -> bool {
        rush.meeting(CENTRE, at, Vector3::zeros(), 0.0)
            .is_some_and(|meeting| {
                rush.is_clear(
                    world,
                    &EmptyGeometry,
                    *striker,
                    Some(*target),
                    CENTRE,
                    &meeting,
                )
            })
    }

    /// A leap comes down where its target will stand, on its own feet: from
    /// where it left the ground, under gravity, its centre is over the
    /// target's place as high as it stands. One out of its carry it goes for
    /// as far as it can, and one close by it leaps at as fast.
    #[test]
    fn a_leap_comes_down_where_its_target_will_be() {
        let leap = Rush {
            aim: RushAim::Leap,
            speed: 8.0,
            carry: 6.0,
            ..RUSH
        };
        let gravity = 9.81;
        let velocity = Vector3::z() * 3.5;
        let from = Point3::new(4.0, 1.5, -2.0);
        let meeting = leap.meeting(CENTRE, from, velocity, 0.3).unwrap();
        assert!(meeting.at.z > 0.0, "{meeting:?}");
        let seconds = meeting.gap / leap.speed;
        assert!((meeting.seconds - FOLLOW_THROUGH - seconds).abs() < 2.0 * RECKONING);
        let up = leap.takeoff(CENTRE, meeting.at, gravity);
        let down = CENTRE + up * seconds - Vector3::y() * (0.5 * gravity * seconds.powi(2));
        let stands = meeting.at + Vector3::y() * (RUSH.half_height - TARGET_HALF_HEIGHT);
        assert!((down - stands).norm() < 1e-4, "{down} {stands}");

        let far = Point3::new(9.0, 0.5, 0.0);
        assert_eq!(leap.meeting(CENTRE, far, Vector3::zeros(), 0.0), None);
        let up = leap.takeoff(CENTRE, far, gravity);
        assert!((up.x - leap.speed).abs() < 1e-4);
        let near = leap.takeoff(CENTRE, Point3::new(0.6, 0.5, 0.0), gravity);
        assert!((near.x - leap.speed).abs() < 1e-4);
        let overhead = leap.takeoff(CENTRE, CENTRE + Vector3::y(), gravity);
        assert!(overhead.norm() < 1.2 * leap.speed, "{overhead}");
    }

    /// What stands within a rush's carry is met across the gap between
    /// them, and what stands past it is not.
    #[test]
    fn a_rush_meets_what_stands_within_its_carry() {
        let at = Point3::new(1.2, 0.6, 0.0);
        assert!(meets(RUSH, &yard(at), at));
        let meeting = RUSH.meeting(CENTRE, at, Vector3::zeros(), 0.0).unwrap();
        assert_eq!(meeting.at, at);
        assert!((meeting.gap - (1.2 - 0.3 - TARGET_RADIUS)).abs() < 1e-5);
        let past = Point3::new(1.8, 0.6, 0.0);
        assert!(!meets(RUSH, &yard(past), past));
    }

    /// A target crossing its front is met where it will be, as the striker
    /// gets there: at no gap wider than the rush has gone by then, and no
    /// more than a step's travel narrower.
    #[test]
    fn a_rush_meets_a_target_where_it_will_be() {
        let velocity = Vector3::z() * 8.0;
        let delay = 0.5;
        let from = Point3::new(1.0, 0.6, -5.5);
        assert_eq!(RUSH.meeting(CENTRE, from, Vector3::zeros(), delay), None);
        let meeting = RUSH.meeting(CENTRE, from, velocity, delay).unwrap();
        let rushing = (meeting.at.z - from.z) / velocity.z - delay;
        assert!(meeting.at.z.abs() < 0.8, "{meeting:?}");
        assert!(rushing > 0.0 && meeting.gap <= RUSH.gone(rushing) + 1e-4);
        assert!(meeting.gap > RUSH.gone(rushing) - 12.0 * RECKONING);
        assert_eq!(RUSH.meeting(CENTRE, from, -velocity, delay), None);
    }

    /// A rush goes at the height of what it strikes, as far as its body
    /// reaches: a small thing low in front is met, though the striker's
    /// middle would pass over it, and one on a ledge over its head is not.
    #[test]
    fn a_rush_meets_what_its_body_reaches_the_height_of() {
        let low = Point3::new(0.9, 0.15, 0.0);
        assert!(meets(RUSH, &yard(low), low));
        let downhill = Point3::new(1.2, -0.3, 0.0);
        assert!(meets(RUSH, &yard(downhill), downhill));
        let high = Point3::new(0.9, 2.4, 0.0);
        assert!(!meets(RUSH, &yard(high), high));
    }

    /// A stoop goes from the striker straight at what it strikes: a body
    /// below it and off to one side, which a rush along its facing would
    /// pass over, is met across the gap between them.
    #[test]
    fn a_stoop_goes_straight_at_what_it_strikes() {
        let at = Point3::new(0.0, -2.4, 1.2);
        assert!(!meets(RUSH, &yard(at), at));
        let stoop = Rush {
            aim: RushAim::AtTarget,
            carry: 4.0,
            ..RUSH
        };
        assert!(meets(stoop, &yard(at), at));
        let meeting = stoop.meeting(CENTRE, at, Vector3::zeros(), 0.0).unwrap();
        let gap = (at - CENTRE).norm() - 0.3 - TARGET_RADIUS;
        assert!((meeting.gap - gap).abs() < 1e-5, "{meeting:?}");
        let seconds = stoop.seconds_across(gap) - SKIMS_ON;
        let reckoned = meeting.seconds - SKIMS_ON;
        assert!(
            (0.0..=RECKONING).contains(&(reckoned - seconds)),
            "{meeting:?}"
        );
    }

    /// A body in the way stops a rush from being thrown.
    #[test]
    fn a_body_in_the_way_is_in_the_way() {
        let at = Point3::new(1.2, 0.6, 0.0);
        let mut yard = yard(at);
        ball(&mut yard.0, Point3::new(0.65, 0.6, 0.0), 0.1);
        assert!(!meets(RUSH, &yard, at));
    }
}
