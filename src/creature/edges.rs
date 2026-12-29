//! What keeps a creature from going over an edge.
//!
//! ```text
//!   side view, going right
//!      o ──▶                        a sample every STEP of the way: where the
//!   ───┬───┬───┬╮                   ground is under it, from the last one's
//!      0   1   2│                   height
//!               │                   2 is the last firm one: past it there is
//!               ╰──3───4            no ground, or it is DROP lower within
//!                                   the length of two steps
//!
//!   BrainSystem, MeleeAttackSystem ─▶ CharacterIntent
//!                                          │ EdgeSystem: turned along the edge,
//!                                          │ stopped short of it, or backed off
//!                                          ▼ one it is all but over
//!        CharacterControlSystem, RollerLocomotionSystem
//! ```
//!
//! A slope is no edge, however long: what counts is how sharply the ground
//! falls, not how far. It does count towards how soon a creature must stop.
//!
//! Nor is a drop into deep water, for a creature that is let go into it
//! (`KeepsOffEdges::plunges`): a fish-walker hauling somebody in.

use std::f32::consts::TAU;

use nalgebra::{Point3, Rotation3, Vector3};
use specs::{Component, DenseVecStorage, Join, LendJoin, Read, ReadStorage, System, WriteStorage};

use crate::character::{CharacterIntent, CharacterState};
use crate::components::RigidBodyComponent;
use crate::damage::Dead;
use crate::physics::bench_harness::geometry::EmptyGeometry;
use crate::physics::{CastObstacles, PhysicsWorld, RigidBodyHandle, SphereCast, StaticGeometry};
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::water::{WaterQuery, WaterWorld};

/// How far apart the ground is felt for along a way, m.
const STEP: f32 = 0.5;

/// Ground this much lower, m, than two steps back is over an edge, for a
/// creature that says nothing else: steeper than anything it walks down, and
/// further than it steps.
const DROP: f32 = 1.2;

/// How much higher than the last step the ground is looked for, m: what a
/// creature might climb. More than that is a wall, which stops it by itself.
const RISE: f32 = 1.0;

/// How far under a creature's centre its own ground may be, m, for it to be
/// standing: further, it is in the air, and goes where it goes.
const STANDS_WITHIN: f32 = 3.0;

/// The width of what feels for the ground, m: it does not fall through a
/// crack.
const FEELER: f32 = 0.1;

/// How fast, m/s, a body the ground is made of may move: a loose thing at
/// rest carries a creature, one flying past does not.
const SETTLED: f32 = 0.5;

/// How far short of an edge a creature stops, m, besides its own half-width,
/// and how near one it backs off it: an edge is seldom sharp, and what
/// stands where the ground begins to go slides off.
const MARGIN: f32 = 0.7;
const TOO_NEAR: f32 = 0.2;

/// How many ways round it a creature feels for an edge too near.
const WAYS_ROUND: usize = 8;

/// The slowest, m/s, a creature counts as going somewhere.
const GOING: f32 = 0.3;

/// Down a slope it stops less well, but never worse than this share of how it
/// does on the level.
const WORST_GRIP: f32 = 0.35;

/// The furthest a creature looks ahead for an edge, m, however fast it goes.
const LOOKS_AHEAD: f32 = 10.0;

/// How far aside it turns to go along an edge rather than over it, radians,
/// and how much further than it needs to stop in, m, the ground must go on
/// that way: a way that only slants at the edge is no way along it. Straight
/// at one, it stops.
const TURNS: [f32; 2] = [0.5, 0.95];
const ALONG_CLEAR: f32 = 1.5;

/// The least water, m, that takes what falls into it further than it would
/// step, and the furthest down its surface may be, m: neither the water nor its bed knocks
/// down what falls that far into it.
const PLUNGE_DEPTH: f32 = 1.2;
const PLUNGE_FALL: f32 = 6.0;

/// The ground a creature could go over, as `me` stands on it.
pub(super) struct Ground<'a> {
    pub world: &'a PhysicsWorld,
    pub scenery: &'a dyn StaticGeometry,
    pub me: RigidBodyHandle,
    /// How much lower, m, than two steps back ground is over an edge for it.
    pub drop: f32,
    /// The water it would go over an edge into; `None` for one that would
    /// not.
    pub water: Option<WaterQuery<'a>>,
}

/// What a creature going some way finds a step further on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Step {
    /// Ground, here.
    Firm(Point3<f32>),
    /// A drop into water that takes it, its surface here. It goes no further
    /// that way on foot.
    Plunge(Point3<f32>),
    /// No ground it would go onto.
    Off,
}

/// An edge that lies on a creature's way.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Edge {
    /// How far off the last firm ground before it is, m, level.
    distance: f32,
    /// How much lower that is than where the creature stands, m.
    fall: f32,
}

impl Ground<'_> {
    /// How high the ground is at most `below` under `from`.
    fn under(&self, from: Point3<f32>, below: f32) -> Option<f32> {
        self.world
            .cast_sphere(
                self.scenery,
                &SphereCast {
                    origin: from,
                    direction: -Vector3::y(),
                    length: below,
                    radius: FEELER,
                    exclude: &[self.me],
                    solid_bodies: false,
                    obstacles: CastObstacles::Settled {
                        fastest: SETTLED,
                        seen: &[],
                    },
                    filter: self.world.filter_of(self.me),
                },
            )
            .map(|touch| touch.point.y)
    }

    /// The height of the ground it stands on at `from`; `None` in the air.
    pub(super) fn standing(&self, from: Point3<f32>) -> Option<f32> {
        self.under(from, STANDS_WITHIN)
    }

    /// What it finds each `STEP` along `way` (level, unit length) from
    /// `from`, where the ground is at `stands`, as far as `reach` m or to
    /// where it ends.
    pub(super) fn steps(
        &self,
        from: Point3<f32>,
        stands: f32,
        way: Vector3<f32>,
        reach: f32,
    ) -> impl Iterator<Item = Step> + '_ {
        // The ground's height two steps back and at the last one, while it
        // goes on.
        let mut heights = Some((stands, stands));
        (1..=(reach / STEP).ceil() as usize).map_while(move |step| {
            let (before, last) = heights?;
            let at = from + way * (step as f32 * STEP);
            let over = Point3::new(at.x, last + RISE, at.z);
            let here = self
                .under(over, RISE + self.drop)
                .filter(|here| before - here <= self.drop);
            heights = here.map(|here| (last, here));
            Some(match here {
                Some(here) => Step::Firm(Point3::new(at.x, here, at.z)),
                None => self
                    .plunge(Point3::new(at.x, last, at.z))
                    .map_or(Step::Off, Step::Plunge),
            })
        })
    }

    /// The surface of the water under `brow`, if it would go into it from
    /// there.
    fn plunge(&self, brow: Point3<f32>) -> Option<Point3<f32>> {
        let water = self.water?.sample(brow)?;
        let fall = brow.y - water.surface;
        let deep = water.surface - water.floor >= PLUNGE_DEPTH;
        // A fall no longer than a step down needs no depth under it: the rest
        // of the drop is under water.
        let taken = fall <= self.drop || (deep && fall <= PLUNGE_FALL);
        taken.then(|| Point3::new(brow.x, water.surface, brow.z))
    }

    /// The first edge within `reach` m of `from` along `way` (level, unit
    /// length). `None` where the ground goes on, and for a body in the air.
    fn edge(&self, from: Point3<f32>, way: Vector3<f32>, reach: f32) -> Option<Edge> {
        let stands = self.standing(from)?;
        let mut last = Edge {
            distance: 0.0,
            fall: 0.0,
        };
        for step in self.steps(from, stands, way, reach) {
            match step {
                Step::Firm(here) => {
                    last = Edge {
                        distance: last.distance + STEP,
                        fall: (stands - here.y).max(0.0),
                    }
                }
                Step::Plunge(_) => return None,
                Step::Off => return Some(last),
            }
        }
        None
    }

    /// Whether the ground goes on for `distance` m from `from` toward `to`.
    pub(super) fn goes_on(&self, from: Point3<f32>, to: Point3<f32>, distance: f32) -> bool {
        Vector3::new(to.x - from.x, 0.0, to.z - from.z)
            .try_normalize(1e-4)
            .map_or(true, |way| self.edge(from, way, distance).is_none())
    }
}

/// A creature that will not go over an edge of its own accord. Without it,
/// one follows whatever it is after wherever that leads.
#[derive(Component, Debug, Clone)]
#[storage(DenseVecStorage)]
pub struct KeepsOffEdges {
    /// Its body's half-width, m.
    half_width: f32,
    /// How hard it can brake on the level, m/s².
    brakes: f32,
    /// How far a drop it takes in its way, m, within the length of two steps.
    drop: f32,
    /// Whether it goes over an edge into deep water now, as over any other
    /// ground: set by what sends it there.
    pub(super) plunges: bool,
    /// The side it last turned to along an edge, so that it keeps to it.
    side: f32,
    /// The way back (level, unit length) from an edge it must stop short of
    /// now, as fast as it goes, or is too near to.
    back: Option<Vector3<f32>>,
}

impl KeepsOffEdges {
    /// A creature `half_width` m from its middle to its side, that brakes at
    /// `brakes` m/s² on the level.
    pub fn new(half_width: f32, brakes: f32) -> Self {
        Self {
            half_width,
            brakes,
            drop: DROP,
            plunges: false,
            side: 1.0,
            back: None,
        }
    }

    /// One that takes a drop of up to `drop` m in its way.
    pub fn taking_drops_of(mut self, drop: f32) -> Self {
        self.drop = drop;
        self
    }

    /// The ground as it stands on it, as `me`: with no edges over `water`,
    /// if it is given.
    pub(super) fn ground<'a>(
        &self,
        world: &'a PhysicsWorld,
        scenery: &'a dyn StaticGeometry,
        me: RigidBodyHandle,
        water: Option<WaterQuery<'a>>,
    ) -> Ground<'a> {
        Ground {
            world,
            scenery,
            me,
            drop: self.drop,
            water,
        }
    }

    /// The way back (level, unit length) from an edge it must stop short of
    /// now to stay on its ground; `None` where it is free to go on.
    pub fn back(&self) -> Option<Vector3<f32>> {
        self.back
    }

    /// How far it needs, m, to stop from `speed` before an edge where the
    /// ground falls `slope` for each metre on the way there.
    fn stops_within(&self, speed: f32, slope: f32, gravity: f32) -> f32 {
        let grip = (self.brakes - gravity * slope).max(self.brakes * WORST_GRIP);
        self.half_width + MARGIN + speed * speed / (2.0 * grip)
    }

    /// Whether going at `speed` along `way` takes it over an edge it could
    /// not stop short of any later.
    fn goes_over(
        &self,
        ground: &Ground,
        from: Point3<f32>,
        way: Vector3<f32>,
        speed: f32,
        gravity: f32,
    ) -> bool {
        let furthest = self
            .stops_within(speed, f32::INFINITY, gravity)
            .min(LOOKS_AHEAD);
        ground.edge(from, way, furthest).is_some_and(|edge| {
            let slope = edge.fall / edge.distance.max(STEP);
            edge.distance < self.stops_within(speed, slope, gravity)
        })
    }

    /// The way off the edges it is all but over, standing at `from`. `None`
    /// where there are none, or they are as near on every side.
    fn off(&self, ground: &Ground, from: Point3<f32>) -> Option<Vector3<f32>> {
        let too_near = self.half_width + TOO_NEAR;
        (0..WAYS_ROUND)
            .map(|way| {
                let (z, x) = (TAU * way as f32 / WAYS_ROUND as f32).sin_cos();
                Vector3::new(x, 0.0, z)
            })
            .filter(|way| {
                ground
                    .edge(from, *way, too_near + STEP)
                    .is_some_and(|edge| edge.distance < too_near)
            })
            .map(|way| -way)
            .sum::<Vector3<f32>>()
            .try_normalize(1e-2)
    }

    /// The way it goes, at `from` and moving at `velocity`, for one that
    /// wants to go along `wanted` (level, unit length): that way, or aside
    /// from it along the edge it leads to, or none.
    fn way(
        &mut self,
        ground: &Ground,
        from: Point3<f32>,
        velocity: Vector3<f32>,
        wanted: Vector3<f32>,
        gravity: f32,
    ) -> Option<Vector3<f32>> {
        let open = |way: Vector3<f32>| {
            let speed = velocity.dot(&way).max(0.0);
            !self.goes_over(ground, from, way, speed, gravity)
        };
        if open(wanted) {
            return Some(wanted);
        }
        let (way, side) = TURNS.iter().find_map(|turn| {
            [self.side, -self.side].into_iter().find_map(|side| {
                let way = Rotation3::from_axis_angle(&Vector3::y_axis(), turn * side) * wanted;
                let clear = self.stops_within(0.0, 0.0, gravity) + ALONG_CLEAR;
                (open(way) && ground.edge(from, way, clear).is_none()).then_some((way, side))
            })
        })?;
        self.side = side;
        Some(way)
    }
}

/// Turns each creature that keeps off edges along the one it is about to go
/// over, or stops it short.
///
/// Runs once the brain and the blow it throws have said where the creature
/// goes, and before anything takes it there.
pub struct EdgeSystem;

impl<'a> System<'a> for EdgeSystem {
    type SystemData = (
        Read<'a, PhysicsResource>,
        Option<Read<'a, TerrainWorld>>,
        Option<Read<'a, WaterWorld>>,
        ReadStorage<'a, RigidBodyComponent>,
        ReadStorage<'a, CharacterState>,
        ReadStorage<'a, Dead>,
        WriteStorage<'a, KeepsOffEdges>,
        WriteStorage<'a, CharacterIntent>,
    );

    fn run(&mut self, data: Self::SystemData) {
        let (physics, terrain, water, bodies, states, deads, mut keepers, mut intents) = data;
        let scenery: &dyn StaticGeometry = match terrain.as_deref() {
            Some(terrain) => terrain,
            None => &EmptyGeometry,
        };
        let world = &physics.world;
        let gravity = world.config().gravity.norm();

        for (keeper, intent, rb, state, _) in (
            &mut keepers,
            &mut intents,
            &bodies,
            (&states).maybe(),
            !&deads,
        )
            .join()
        {
            keeper.back = None;
            let in_control = state.map_or(true, |state| state.locomotion.in_control());
            let Some(body) = world.body(rb.0).filter(|_| in_control) else {
                continue;
            };
            let level = |v: Vector3<f32>| Vector3::new(v.x, 0.0, v.z);
            let (from, velocity) = (body.position(), level(body.linear_velocity()));
            let water = water.as_ref().filter(|_| keeper.plunges);
            let ground = keeper.ground(world, scenery, rb.0, water.map(|water| water.query()));

            let speed = velocity.norm();
            let wanted = level(intent.direction).try_normalize(1e-4);
            if speed <= GOING && wanted.is_none() {
                continue;
            }
            if let Some(off) = keeper.off(&ground, from) {
                keeper.back = Some(off);
                intent.direction = off;
                intent.sprint = false;
                if let Some(wanted) = wanted {
                    intent.face.get_or_insert(wanted);
                }
                continue;
            }
            if speed > GOING {
                let along = velocity / speed;
                keeper.back = keeper
                    .goes_over(&ground, from, along, speed, gravity)
                    .then_some(-along);
            }
            let Some(wanted) = wanted else {
                continue;
            };
            let way = Some(wanted)
                .filter(|wanted| keeper.back.map_or(true, |back| wanted.dot(&back) > 0.0))
                .and_then(|wanted| keeper.way(&ground, from, velocity, wanted, gravity));
            match way {
                Some(way) if way == wanted => {}
                Some(way) => intent.direction = way * intent.direction.norm(),
                // Stopped at the edge, it still looks where it would go.
                None => {
                    intent.direction = Vector3::zeros();
                    intent.face.get_or_insert(wanted);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::{ColliderDesc, PhysicsConfig, RigidBodyDesc};

    const GRAVITY: f32 = 9.81;

    /// A creature standing at the origin, 1 m up, on a slab reaching
    /// `ahead` m along +x, with a lower one `lower` m under it beyond.
    fn yard(ahead: f32, lower: f32) -> (PhysicsWorld, RigidBodyHandle) {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let mut slab = |from: f32, to: f32, top: f32| {
            let half = Vector3::new(0.5 * (to - from), 0.5, 20.0);
            let at = Point3::new(0.5 * (from + to), top - 0.5, 0.0);
            let body = world.create_body(RigidBodyDesc::static_body().position(at));
            world.attach_collider(body, ColliderDesc::box_shape(half));
        };
        slab(-20.0, ahead, 0.0);
        slab(ahead, 40.0, -lower);
        let me = world.create_body(RigidBodyDesc::dynamic().position(FROM));
        world.attach_collider(me, ColliderDesc::sphere(0.5).density(1000.0));
        (world, me)
    }

    const FROM: Point3<f32> = Point3::new(0.0, 1.0, 0.0);

    fn ground(&(ref world, me): &(PhysicsWorld, RigidBodyHandle)) -> Ground<'_> {
        Ground {
            world,
            scenery: &EmptyGeometry,
            me,
            drop: DROP,
            water: None,
        }
    }

    /// A drop is found at the last firm ground before it, and a step down is
    /// none.
    #[test]
    fn an_edge_is_a_drop_and_not_a_step() {
        let cliff = yard(3.2, 6.0);
        let edge = ground(&cliff).edge(FROM, Vector3::x(), 8.0).unwrap();
        assert!((edge.distance - 3.0).abs() < 1e-3, "{edge:?}");
        assert_eq!(ground(&cliff).edge(FROM, -Vector3::x(), 8.0), None);
        assert_eq!(ground(&cliff).edge(FROM, Vector3::x(), 2.0), None);

        let step = yard(3.2, 1.0);
        assert_eq!(ground(&step).edge(FROM, Vector3::x(), 8.0), None);
    }

    /// It stops for an edge straight ahead, sooner the faster it goes, and
    /// turns along one it comes at aslant, away from the drop.
    #[test]
    fn it_stops_short_or_goes_along() {
        let cliff = yard(2.0, 6.0);
        let ground = ground(&cliff);
        let mut keeper = KeepsOffEdges::new(0.5, 5.0);
        let over = |speed| keeper.goes_over(&ground, FROM, Vector3::x(), speed, GRAVITY);
        assert!(!over(1.0));
        assert!(over(4.0));

        let near = FROM + Vector3::x() * 0.95;
        let still = Vector3::zeros();
        assert_eq!(
            keeper.way(&ground, near, still, Vector3::x(), GRAVITY),
            None
        );
        let aslant = Vector3::new(0.8, 0.0, 0.6);
        let way = keeper.way(&ground, near, still, aslant, GRAVITY).unwrap();
        assert!(way.x < 0.1 && way.z > 0.9, "{way:?}");
        assert_eq!(keeper.off(&ground, near), None);
        let brink = FROM + Vector3::x() * 1.6;
        let off = keeper.off(&ground, brink).unwrap();
        assert!(off.x < -0.99, "{off:?}");
        let back = -Vector3::x();
        assert_eq!(keeper.way(&ground, near, still, back, GRAVITY), Some(back));
    }
}

#[cfg(all(test, feature = "water_scenarios"))]
mod over_water {
    use std::path::Path;

    use super::*;
    use crate::level::load_level;
    use crate::level_check::build_terrain;
    use crate::physics::{ColliderDesc, RigidBodyDesc};

    /// The brow of the Cavalcade's quay, over its lake, is an edge to what
    /// keeps off edges, and none to what is let plunge into the lake.
    #[test]
    fn a_brow_over_deep_water_is_no_edge_to_what_plunges() {
        let level = load_level(Path::new("levels/cavalcade.level.ron")).unwrap();
        let terrain = build_terrain(&level);
        let lake = WaterWorld::from_config(level.water.as_ref().unwrap(), &terrain);
        let mut world = PhysicsWorld::default();
        let from = Point3::new(-22.0, 4.5, 4.0);
        let me = world.create_body(RigidBodyDesc::dynamic().position(from));
        world.attach_collider(me, ColliderDesc::sphere(0.3).density(500.0));
        let keeper = KeepsOffEdges::new(0.3, 5.0);
        let edge = |water| {
            let ground = keeper.ground(&world, &terrain, me, water);
            assert!(ground.standing(from).is_some());
            ground.edge(from, Vector3::x(), 8.0)
        };
        assert!(edge(None).is_some());
        assert_eq!(edge(Some(lake.query())), None);

        let ground = keeper.ground(&world, &terrain, me, Some(lake.query()));
        let stands = ground.standing(from).unwrap();
        let last = ground.steps(from, stands, Vector3::x(), 8.0).last();
        let surface = lake.query().level_at(Point3::new(-15.0, stands, 4.0));
        let Some(Step::Plunge(at)) = last else {
            panic!("it ends in {last:?}");
        };
        assert!(
            (at.y - surface.unwrap()).abs() < 0.2,
            "into the lake at {at:?}"
        );
    }
}
