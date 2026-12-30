//! A ring running out, and whom it strikes.
//!
//! ```text
//!   from above                    along one ray
//!       \  |  /                    ─ ─ ─ ─╮front
//!      ── ( ◎ ) ──  RAYS ways      ┬───┬──┴┬───┬       ground felt every STEP,
//!       /  |  \     round          0   1   2   3│      a step ahead of the front
//!     each runs on by itself                    ╰──    3 is its last: past it the
//!     until something stops it                         ground drops away
//! ```

use std::f32::consts::TAU;

use nalgebra::{Point3, Vector3};
use specs::{Component, DenseVecStorage};

use super::land::{Footing, Land};
use crate::creature::ground::STEP;
use crate::creature::punch::{lifted, Punch};
use crate::physics::{RigidBody, RigidBodyHandle, Shove};

/// How many ways round a ring runs: two are no further apart at 10 m than a
/// body that shelters somebody is wide.
pub(super) const RAYS: usize = 48;

/// Ground this much higher than a step back, m, stops a shock: a wall, and not
/// a slope that can be walked up.
const RISE: f32 = 0.6;

/// Ground this much lower than two steps back, m, stops it: a brink or a
/// crater's side, and not a slope that can be walked down, up to 45°.
const DROP: f32 = 1.0;

/// How high over the ground, m, it must be clear for a shock to run on.
const CLEAR: f32 = 0.35;

/// How far under where it is set off the ground may be, m.
const SET_OFF_WITHIN: f32 = 3.0;

/// How fast, m/s, somebody may run to meet a ring and not slip through it
/// between two frames.
const MET_AT: f32 = 8.0;

/// How high a ring stands over the ground, m: what is further off the ground
/// than this, it passes under.
const HIGH: f32 = 0.3;

/// How far off the ground's height as a ray felt it, m, that under a body may
/// be, for it to be the same ground.
const SAME_GROUND: f32 = 0.6;

/// How a shock runs, and how hard it hits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShockRingConfig {
    /// How fast it runs out, m/s.
    pub speed: f32,
    /// How far, m.
    pub reach: f32,
    /// What it gives where it is set off, and at its reach: in between, it
    /// weakens evenly.
    pub near: Punch,
    pub far: Punch,
}

impl ShockRingConfig {
    /// What it gives `away` m from where it was set off.
    fn at(&self, away: f32) -> Punch {
        let share = (away / self.reach).clamp(0.0, 1.0);
        Punch {
            speed: self.near.speed + (self.far.speed - self.near.speed) * share,
        }
    }
}

/// A ring of shock running out along the ground.
#[derive(Component, Debug, Clone)]
#[storage(DenseVecStorage)]
pub struct ShockRing {
    pub(super) config: ShockRingConfig,
    /// Where it was set off: on the ground, once it has felt for that.
    centre: Point3<f32>,
    /// How far out it has run, m, and how far it had a frame ago.
    pub(super) front: f32,
    pub(super) before: f32,
    /// How far out whoever ran to meet it in the last frame may have got, m.
    met: f32,
    /// The ways it runs; none before it has felt for the ground, nor where
    /// there is none.
    rays: Vec<Ray>,
    /// Whom it does not strike: what set it off, and each it has struck.
    spares: Vec<RigidBodyHandle>,
}

impl ShockRing {
    /// One set off by the body `by`, on the ground under `at`.
    pub fn set_off(config: ShockRingConfig, at: Point3<f32>, by: RigidBodyHandle) -> Self {
        Self {
            config,
            centre: at,
            front: 0.0,
            before: 0.0,
            met: 0.0,
            rays: Vec::new(),
            spares: vec![by],
        }
    }

    /// Run on for `dt`, feeling the ground it comes to.
    pub(super) fn advance(&mut self, dt: f32, land: &Land) {
        if self.rays.is_empty() {
            self.find_ground(land);
        }
        self.before = self.front;
        self.met = self.before - MET_AT * dt;
        self.front = (self.front + self.config.speed * dt).min(self.config.reach);
        for ray in &mut self.rays {
            ray.feel_as_far_as(self.front, self.centre, land);
        }
    }

    /// Stand its ways on the ground where it was set off, if there is dry
    /// ground there.
    fn find_ground(&mut self, land: &Land) {
        let Some(ground) = land.under(self.centre, SET_OFF_WITHIN) else {
            return;
        };
        self.centre.y = ground.height;
        if land.is_wet(self.centre) {
            return;
        }
        self.rays = (0..RAYS)
            .map(|way| {
                let (z, x) = (TAU * way as f32 / RAYS as f32).sin_cos();
                Ray::new(Vector3::new(x, 0.0, z), ground)
            })
            .collect();
    }

    /// How far its front has to go to get to `at`, m, level: less than nothing
    /// once it is past.
    pub fn short_of(&self, at: Point3<f32>) -> f32 {
        (at - self.centre).xz().norm() - self.front
    }

    /// Whether it is over: as far as it goes, or stopped every way, or without
    /// ground to run along.
    pub(super) fn is_spent(&self) -> bool {
        self.front >= self.config.reach || self.rays.iter().all(|ray| !ray.runs_to(self.front))
    }

    /// What it gives each it came to in the last frame, each once.
    pub(super) fn struck(&mut self, land: &Land) -> Vec<Shove> {
        let shoves: Vec<Shove> = land
            .world
            .bodies()
            .iter()
            .map(|(index, body)| (RigidBodyHandle(index), body))
            .filter(|(handle, body)| body.is_dynamic() && !self.spares.contains(handle))
            .filter_map(|(handle, body)| self.shove(land, handle, body))
            .collect();
        self.spares.extend(shoves.iter().map(|shove| shove.body));
        shoves
    }

    /// What it gives `body`, if it came to it in the last frame.
    fn shove(&self, land: &Land, handle: RigidBodyHandle, body: &RigidBody) -> Option<Shove> {
        let at = body.position();
        let off = Vector3::new(at.x - self.centre.x, 0.0, at.z - self.centre.z);
        let away = off.norm();
        let ray = self.ray_towards(off)?;
        if !(self.met..=self.front).contains(&away)
            || !ray.runs_to(away)
            || land.world.is_held_by_world(handle)
        {
            return None;
        }
        let foot = land.world.envelope_bounds(handle)?.min.y;
        let ground = land.under(at, at.y - foot + HIGH)?;
        if (ground.height - ray.height_at(away)).abs() > SAME_GROUND {
            return None;
        }
        let punch = self.config.at(away);
        let mass = body.mass();
        let way = lifted(off.try_normalize(1e-3).unwrap_or(ray.way));
        Some(Shove {
            body: handle,
            impulse: way * punch.speed_for(mass) * mass,
            point: at,
            completes: 0.0,
            by: None,
            judged_at_most: punch.speed,
            pressure: 0.0,
        })
    }

    /// The ray that runs nearest to the way `off` from the centre.
    fn ray_towards(&self, off: Vector3<f32>) -> Option<&Ray> {
        let turn = off.z.atan2(off.x).rem_euclid(TAU) / TAU;
        self.rays.get((turn * RAYS as f32).round() as usize % RAYS)
    }

    /// The ground `away` m off, `turn` of the way round (in `[0, 1)`), where
    /// the ring runs that far that way.
    pub(super) fn ground_at(&self, turn: f32, away: f32) -> Option<Crossed> {
        let (z, x) = (TAU * turn).sin_cos();
        let way = Vector3::new(x, 0.0, z);
        let ray = self.ray_towards(way).filter(|ray| ray.runs_to(away))?;
        let level = self.centre + way * away;
        Some(Crossed {
            at: Point3::new(level.x, ray.height_at(away), level.z),
            way,
            turf: ray.turf,
        })
    }
}

/// Ground a ring has crossed.
#[derive(Debug, Clone, Copy)]
pub(super) struct Crossed {
    pub at: Point3<f32>,
    /// The way the ring runs there: level, unit length.
    pub way: Vector3<f32>,
    /// Whether grass grows on it.
    pub turf: bool,
}

/// One of the ways a ring runs.
#[derive(Debug, Clone)]
struct Ray {
    /// Level, unit length.
    way: Vector3<f32>,
    /// The height of the ground at the centre and at each step out, as far as
    /// it has been felt.
    heights: Vec<f32>,
    /// Whether grass grows at the last of them.
    turf: bool,
    /// How far out it was stopped, m, if it has been.
    stopped: Option<f32>,
}

impl Ray {
    fn new(way: Vector3<f32>, ground: Footing) -> Self {
        Self {
            way,
            heights: vec![ground.height],
            turf: ground.turf,
            stopped: None,
        }
    }

    /// How many steps out the ground has been felt.
    fn steps(&self) -> usize {
        self.heights.len() - 1
    }

    /// Whether it runs as far as `away`.
    fn runs_to(&self, away: f32) -> bool {
        self.stopped.map_or(true, |stopped| away <= stopped)
    }

    /// The height of the ground `away` m out, between the steps either side.
    fn height_at(&self, away: f32) -> f32 {
        let along = (away / STEP).clamp(0.0, self.steps() as f32);
        let step = along as usize;
        let from = self.heights[step];
        let to = self.heights[self.steps().min(step + 1)];
        from + (to - from) * along.fract()
    }

    /// Feel the ground out to `away` m from `centre`, or to what stops it.
    fn feel_as_far_as(&mut self, away: f32, centre: Point3<f32>, land: &Land) {
        while self.stopped.is_none() && self.steps() as f32 * STEP < away {
            self.feel(centre, land);
        }
    }

    /// Feel the ground a step further on. Where it falls away or lies under
    /// water, the ring goes as far as that step, over the brink or the shore.
    fn feel(&mut self, centre: Point3<f32>, land: &Land) {
        let out = |steps: usize, height: f32| {
            let level = centre + self.way * (steps as f32 * STEP);
            Point3::new(level.x, height, level.z)
        };
        let steps = self.steps();
        let (last, before) = (self.heights[steps], self.heights[steps.saturating_sub(1)]);
        let next = steps + 1;
        let Some(ground) = land
            .under(out(next, last + RISE), RISE + DROP)
            .filter(|ground| before - ground.height <= DROP)
            .filter(|ground| !land.is_wet(out(next, ground.height)))
        else {
            self.stopped = Some(next as f32 * STEP);
            return;
        };
        let wall = land.between(out(steps, last + CLEAR), out(next, ground.height + CLEAR));
        if let Some(short) = wall {
            self.stopped = Some(steps as f32 * STEP + short);
            return;
        }
        self.heights.push(ground.height);
        self.turf = ground.turf;
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::UnitQuaternion;

    use super::*;
    use crate::creature::to_water::between_pools;
    use crate::physics::bench_harness::geometry::EmptyGeometry;
    use crate::physics::{ColliderDesc, ConstraintKind, PhysicsWorld, RigidBodyDesc};
    use crate::time::MAX_FRAME_DELTA;

    const CONFIG: ShockRingConfig = ShockRingConfig {
        speed: 8.0,
        reach: 10.0,
        near: Punch { speed: 7.0 },
        far: Punch { speed: 2.0 },
    };
    const DT: f32 = 1.0 / 60.0;
    /// The body that sets it off, on the ground at the origin.
    const SETS_OFF_AT: Point3<f32> = Point3::new(0.0, 0.5, 0.0);

    /// A world of static boxes, each from one corner to the other.
    fn yard(boxes: &[([f32; 3], [f32; 3])]) -> PhysicsWorld {
        let mut world = PhysicsWorld::default();
        for &(from, to) in boxes {
            let (from, to) = (Point3::from(from), Point3::from(to));
            let body = world
                .create_body(RigidBodyDesc::static_body().position(nalgebra::center(&from, &to)));
            world.attach_collider(body, ColliderDesc::box_shape((to - from) * 0.5));
        }
        world
    }

    /// Level ground all round.
    fn floor() -> PhysicsWorld {
        yard(&[([-20.0, -1.0, -20.0], [20.0, 0.0, 20.0])])
    }

    /// A ball of `mass` whose lowest point is at `foot`.
    fn ball(world: &mut PhysicsWorld, foot: Point3<f32>, mass: f32) -> RigidBodyHandle {
        const RADIUS: f32 = 0.4;
        let volume = 2.0 / 3.0 * TAU * RADIUS.powi(3);
        let body =
            world.create_body(RigidBodyDesc::dynamic().position(foot + Vector3::y() * RADIUS));
        world.attach_collider(body, ColliderDesc::sphere(RADIUS).density(mass / volume));
        body
    }

    /// Every shove a ring set off at the origin gives, with how long after,
    /// s, in a world nothing moves in.
    fn run(world: &mut PhysicsWorld) -> Vec<(f32, Shove)> {
        let by = ball(world, SETS_OFF_AT - Vector3::y() * 0.5, 1000.0);
        let land = Land {
            world,
            scenery: &EmptyGeometry,
            water: None,
        };
        let mut ring = ShockRing::set_off(CONFIG, SETS_OFF_AT, by);
        let mut shoves = Vec::new();
        for frame in 1.. {
            ring.advance(DT, &land);
            let now = frame as f32 * DT;
            shoves.extend(ring.struck(&land).into_iter().map(|shove| (now, shove)));
            if ring.is_spent() {
                break;
            }
        }
        shoves
    }

    /// Whether a ball standing at `foot` is struck.
    fn strikes(mut world: PhysicsWorld, foot: [f32; 3]) -> bool {
        let ball = ball(&mut world, foot.into(), 56.0);
        run(&mut world).iter().any(|(_, shove)| shove.body == ball)
    }

    /// Each body on the ground is struck once, as the ring gets to it, out
    /// and a little up, and less the further off it is; not the one that set
    /// it off.
    #[test]
    fn it_strikes_each_body_once_as_it_comes_to_it() {
        let mut world = floor();
        let near = ball(&mut world, Point3::new(2.0, 0.0, 0.0), 56.0);
        let far = ball(&mut world, Point3::new(0.0, 0.0, -8.0), 56.0);
        let shoves = run(&mut world);
        assert_eq!(shoves.len(), 2, "{shoves:?}");

        for ((at, shove), (body, way, away)) in shoves
            .iter()
            .zip([(near, Vector3::x(), 2.0), (far, -Vector3::z(), 8.0)])
        {
            assert_eq!(shove.body, body);
            assert!((at - away / CONFIG.speed).abs() < 2.0 * DT, "at {at} s");
            let speed = shove.impulse.norm() / 56.0;
            assert!((speed - CONFIG.at(away).speed).abs() < 1e-2, "{speed}");
            assert!(shove.impulse.dot(&way) > 0.9 * shove.impulse.norm());
            assert!(shove.impulse.y > 0.0);
        }
        assert!(CONFIG.at(2.0).speed > CONFIG.at(8.0).speed);
    }

    /// What weighs more than a person is moved by as much less.
    #[test]
    fn a_heavy_body_is_moved_less() {
        let mut world = floor();
        ball(&mut world, Point3::new(4.0, 0.0, 0.0), 560.0);
        let (_, shove) = run(&mut world)[0];
        let speed = shove.impulse.norm() / 560.0;
        assert!((speed - 0.1 * CONFIG.at(4.0).speed).abs() < 1e-2, "{speed}");
    }

    /// It passes under what is off the ground, in the air or on something.
    #[test]
    fn it_passes_under_what_is_in_the_air() {
        assert!(strikes(floor(), [5.0, 0.1, 0.0]));
        assert!(!strikes(floor(), [5.0, 0.6, 0.0]));
    }

    /// One who runs to meet it is struck once, wherever they are between two
    /// frames, however slow those are.
    #[test]
    fn one_who_runs_to_meet_it_is_not_missed() {
        for dt in [DT, MAX_FRAME_DELTA] {
            for start in 0..10 {
                let mut world = floor();
                let from = Point3::new(8.0 + 0.1 * start as f32, 0.0, 0.0);
                let runner = ball(&mut world, from, 56.0);
                let by = ball(&mut world, Point3::origin(), 1000.0);
                let mut ring = ShockRing::set_off(CONFIG, SETS_OFF_AT, by);
                let mut struck = 0;
                while ring.front < CONFIG.reach {
                    let at = world.body(runner).unwrap().position() - Vector3::x() * (6.0 * dt);
                    world.body_mut(runner).unwrap().set_position(at);
                    let land = Land {
                        world: &world,
                        scenery: &EmptyGeometry,
                        water: None,
                    };
                    ring.advance(dt, &land);
                    struck += ring.struck(&land).len();
                }
                assert_eq!(struck, 1, "from {from}, {dt} s a frame");
            }
        }
    }

    /// What is fast to the ground is not struck, though it is no static body.
    #[test]
    fn it_does_not_strike_what_is_held() {
        let mut world = floor();
        let post = ball(&mut world, Point3::new(4.0, 0.0, 0.0), 56.0);
        let at = world.body(post).unwrap().position();
        world.create_constraint(ConstraintKind::BallJoint {
            body_a: None,
            body_b: post,
            local_anchor_a: at.coords,
            anchor_velocity: Vector3::zeros(),
            local_anchor_b: Vector3::zeros(),
            compliance: 0.0,
            max_impulse: f32::INFINITY,
        });
        assert!(world.is_held_by_world(post));
        assert!(run(&mut world).is_empty());
    }

    /// It runs down a slope one can walk down, and up it.
    #[test]
    fn it_runs_over_a_slope() {
        for (degrees, down) in [(40.0_f32, 7.0), (-40.0, 7.0)] {
            let mut world = yard(&[([-20.0, -1.0, -20.0], [2.0, 0.0, 20.0])]);
            let tilt = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), -degrees.to_radians());
            let slope = world.create_body(
                RigidBodyDesc::static_body()
                    .position(Point3::new(2.0, 0.0, 0.0) + tilt * Vector3::new(10.0, -0.5, 0.0))
                    .rotation(tilt),
            );
            world.attach_collider(
                slope,
                ColliderDesc::box_shape(Vector3::new(10.0, 0.5, 20.0)),
            );
            let height = -(down - 2.0) * degrees.to_radians().tan();
            assert!(strikes(world, [down, height, 0.0]), "{degrees} degrees");
        }
    }

    /// Behind a wall, down a hole and across a gap are out of its reach; a
    /// step and a slope are not.
    #[test]
    fn a_wall_a_hole_and_a_gap_stop_it() {
        let west = ([-20.0, -1.0, -20.0], [4.0, 0.0, 20.0]);
        let ground = |top: f32| ([4.0, -9.0, -20.0], [20.0, top, 20.0]);
        let wall = ([4.0, 0.0, -20.0], [4.3, 1.5, 20.0]);
        let (behind, before) = ([7.0, 0.0, 0.0], [3.0, 0.0, 0.0]);

        let walled = || yard(&[west, ground(0.0), wall]);
        assert!(!strikes(walled(), behind));
        assert!(strikes(walled(), before));

        assert!(!strikes(yard(&[west, ground(-1.2)]), [7.0, -1.2, 0.0]));
        assert!(!strikes(
            yard(&[west, ([6.0, -9.0, -20.0], [20.0, 0.0, 20.0])]),
            behind
        ));
        assert!(strikes(yard(&[west, ground(-0.3)]), [7.0, -0.3, 0.0]));
        assert!(strikes(yard(&[west, ground(0.3)]), [7.0, 0.3, 0.0]));
    }

    /// What stops it one way does not stop it another.
    #[test]
    fn a_post_shelters_only_what_is_behind_it() {
        let yard = || {
            yard(&[
                ([-20.0, -1.0, -20.0], [20.0, 0.0, 20.0]),
                ([3.0, 0.0, -1.0], [4.0, 2.0, 1.0]),
            ])
        };
        assert!(!strikes(yard(), [7.0, 0.0, 0.0]));
        assert!(strikes(yard(), [7.0, 0.0, 4.0]));
        assert!(strikes(yard(), [-7.0, 0.0, 0.0]));
    }

    /// It is over at once in the air.
    #[test]
    fn it_needs_ground_to_run_along() {
        let mut world = PhysicsWorld::default();
        let by = ball(&mut world, Point3::origin(), 1000.0);
        let land = Land {
            world: &world,
            scenery: &EmptyGeometry,
            water: None,
        };
        let mut ring = ShockRing::set_off(CONFIG, SETS_OFF_AT, by);
        ring.advance(DT, &land);
        assert!(ring.is_spent());
    }

    /// It does not cross a pool, though it would its bed, and goes on where
    /// there is none.
    #[test]
    fn water_stops_it() {
        let (terrain, water) = between_pools([5.5, 3.0, -0.4, -0.1], [12.0, 2.0, -0.4, -0.1]);
        let mut world = PhysicsWorld::default();
        let by = ball(&mut world, Point3::origin(), 1000.0);
        let beyond = ball(&mut world, Point3::new(9.3, 0.0, 0.0), 56.0);
        let beside = ball(&mut world, Point3::new(0.0, 0.0, 9.3), 56.0);
        for (water, reaches) in [
            (None, vec![beyond, beside]),
            (Some(water.query()), vec![beside]),
        ] {
            let land = Land {
                world: &world,
                scenery: &terrain,
                water,
            };
            let mut ring = ShockRing::set_off(CONFIG, SETS_OFF_AT, by);
            let mut struck = Vec::new();
            while ring.front < CONFIG.reach {
                ring.advance(DT, &land);
                struck.extend(ring.struck(&land).iter().map(|shove| shove.body));
            }
            assert_eq!(struck.len(), reaches.len());
            assert!(reaches.iter().all(|body| struck.contains(body)));
        }
    }
}
