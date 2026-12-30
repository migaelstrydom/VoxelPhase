//! The ground ahead of a creature, felt for a step at a time.
//!
//! ```text
//!   side view, going right
//!      o ──▶                        a sample every STEP of the way: where the
//!   ───┬───┬───┬╮                   ground is under it, from the last one's
//!      0   1   2│                   height
//!               │                   2 is the last firm one: past it there is
//!               ╰──3───4            no ground, or it is DROP lower within
//!                                   the length of two steps
//! ```
//!
//! A slope is no edge, however long: what counts is how sharply the ground
//! falls, not how far.
//!
//! Nor is a drop into water, for a creature that would go into it: deep water
//! takes it from metres up (`Step::Plunge`), and off a low bank it goes on
//! along the bed of a shallow one.

use nalgebra::{Point3, Vector3};

use crate::physics::{CastObstacles, PhysicsWorld, RigidBodyHandle, SphereCast, StaticGeometry};
use crate::water::WaterQuery;

/// How far apart the ground is felt for along a way, m.
pub(super) const STEP: f32 = 0.5;

/// Ground this much lower, m, than two steps back is over an edge, for a
/// creature that says nothing else: steeper than anything it walks down, and
/// further than it steps.
pub(super) const DROP: f32 = 1.2;

/// How much higher than the last step the ground is looked for, m: what a
/// creature might climb. More than that is a wall, which stops it by itself.
const RISE: f32 = 1.0;

/// How far under a creature's centre its own ground may be, m, for it to be
/// standing: further, it is in the air, and goes where it goes.
const STANDS_WITHIN: f32 = 3.0;

/// The width of what feels for the ground, m: it does not fall through a
/// crack.
pub(super) const FEELER: f32 = 0.1;

/// How fast, m/s, a body the ground is made of may move: a loose thing at
/// rest carries a creature, one flying past does not.
const SETTLED: f32 = 0.5;

/// The least water, m, that takes what falls into it, and the furthest down
/// its surface may be, m: neither the water nor its bed knocks down what falls
/// that far into it.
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
pub(super) struct Edge {
    /// How far off the last firm ground before it is, m, level.
    pub distance: f32,
    /// How much lower that is than where the creature stands, m.
    pub fall: f32,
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
            if let Some(here) = here {
                heights = Some((last, here));
                return Some(Step::Firm(Point3::new(at.x, here, at.z)));
            }
            let onto = self.over_an_edge(Point3::new(at.x, last, at.z));
            heights = match onto {
                Step::Firm(bed) => Some((bed.y, bed.y)),
                Step::Plunge(_) | Step::Off => None,
            };
            Some(onto)
        })
    }

    /// What it goes off `brow` into, where the ground ends: deep water, or
    /// the bed of shallow water, no further under the brow than it would step
    /// down.
    fn over_an_edge(&self, brow: Point3<f32>) -> Step {
        let Some(water) = self.water.and_then(|water| water.sample(brow)) else {
            return Step::Off;
        };
        let fall = brow.y - water.surface;
        let depth = water.surface - water.floor;
        if depth >= PLUNGE_DEPTH && fall <= PLUNGE_FALL {
            Step::Plunge(Point3::new(brow.x, water.surface, brow.z))
        } else if fall <= self.drop {
            Step::Firm(Point3::new(brow.x, water.floor, brow.z))
        } else {
            Step::Off
        }
    }

    /// The first edge within `reach` m of `from` along `way` (level, unit
    /// length). `None` where the ground goes on, and for a body in the air.
    pub(super) fn edge(&self, from: Point3<f32>, way: Vector3<f32>, reach: f32) -> Option<Edge> {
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

#[cfg(test)]
pub(super) use tests::{ground, yard, FROM};

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::bench_harness::geometry::EmptyGeometry;
    use crate::physics::{ColliderDesc, PhysicsConfig, RigidBodyDesc};

    /// A creature standing at the origin, 1 m up, on a slab reaching
    /// `ahead` m along +x, with a lower one `lower` m under it beyond.
    pub fn yard(ahead: f32, lower: f32) -> (PhysicsWorld, RigidBodyHandle) {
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

    pub const FROM: Point3<f32> = Point3::new(0.0, 1.0, 0.0);

    pub fn ground(&(ref world, me): &(PhysicsWorld, RigidBodyHandle)) -> Ground<'_> {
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
}
