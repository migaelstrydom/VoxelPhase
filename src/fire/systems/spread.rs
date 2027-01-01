//! Fire passing from one body to another.
//!
//! ```text
//!   flammable, and near a fire ─▶ Kindling: its burn points, and its warmth
//!                                    │ a flame within GAP of one of them
//!                                    ▼
//!                       warm enough ─▶ OnFire, from that point
//! ```

use nalgebra::{Isometry3, Point3, Vector3};
use specs::shred::ResourceId;
use specs::{
    Component, DenseVecStorage, Entities, Entity, Join, LendJoin, Read, ReadStorage, System,
    SystemData, World, WriteStorage,
};

use crate::components::{ModelInstance, Orientation, Position};
use crate::fire::burn_points::{self, BurnPoint};
use crate::fire::components::{Flammable, OnFire};
use crate::fire::{Burning, Tinder};
use crate::rendering::material::MaterialManager;
use crate::time::Time;

use super::pose::pose_of;

/// The gap fire jumps, from the side of a flame to what it lights, m.
const GAP: f32 = 0.5;
/// How hot a flame must burn to light anything: one that is catching or dying
/// does not.
const HOT_ENOUGH: f32 = 0.3;
/// How much of its warmth what no flame is near loses in a second.
const COOLS: f32 = 0.25;
/// How near a fire, past its own reach, a body's middle must be for the body
/// to be looked at at all, m.
const NEAR: f32 = 8.0;
/// Each body by a fire is looked at once in this many frames.
const TURNS: u32 = 12;

/// A flammable body near a fire, not yet alight.
#[derive(Component, Debug)]
#[storage(DenseVecStorage)]
pub struct Kindling {
    /// Where it will burn, in the body's frame.
    points: Vec<BurnPoint>,
    /// How near it is to catching: 0 cold, 1 alight.
    warmth: f32,
}

impl Kindling {
    fn new(points: Vec<BurnPoint>) -> Self {
        Self {
            points,
            warmth: 0.0,
        }
    }

    /// Its burn points, for the fire that has caught it.
    pub fn into_points(self) -> Vec<BurnPoint> {
        self.points
    }

    /// Holds it in `flames` for `dt`, standing at `pose`. Where in the world it
    /// has caught, once it has.
    fn hold(&mut self, flames: &[Flame], pose: &Isometry3<f32>, dt: f32) -> Option<Point3<f32>> {
        let nearest = self
            .points
            .iter()
            .map(|point| {
                let place = pose * point.position;
                let off = flames
                    .iter()
                    .map(|flame| flame.distance(&place))
                    .fold(f32::MAX, f32::min);
                (off, place, point.tinder)
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .filter(|(off, ..)| *off < GAP);
        let Some((_, place, tinder)) = nearest else {
            self.warmth = (self.warmth - COOLS * dt).max(0.0);
            return None;
        };
        self.warmth += dt / tinder.catches_in();
        (self.warmth >= 1.0).then_some(place)
    }
}

/// One flame in the world, as what it may light sees it: a line straight up.
struct Flame {
    root: Point3<f32>,
    height: f32,
}

impl Flame {
    fn distance(&self, point: &Point3<f32>) -> f32 {
        let up = (point.y - self.root.y).clamp(0.0, self.height);
        (point - self.root - Vector3::y() * up).norm()
    }
}

/// A fire, as what may be near it is told.
struct Source<'a> {
    fire: &'a Burning,
    pose: Isometry3<f32>,
    /// How far from its body's origin it reaches, m.
    reach: f32,
}

impl Source<'_> {
    fn is_near(&self, at: &Point3<f32>) -> bool {
        (self.pose.translation.vector - at.coords).norm() < self.reach + NEAR
    }

    /// Its flames that are hot enough to light what they touch.
    fn flames(&self) -> impl Iterator<Item = Flame> + '_ {
        self.fire
            .flames()
            .filter(|(_, heat)| *heat >= HOT_ENOUGH)
            .map(|(point, heat)| Flame {
                root: self.pose * point.position,
                height: point.flame_height(heat),
            })
    }
}

/// How far from its body's origin the farthest of `points` is, m.
fn reach(points: &[BurnPoint]) -> f32 {
    points
        .iter()
        .map(|point| point.position.coords.norm())
        .fold(0.0, f32::max)
}

/// Sets alight what is flammable and has been held in another body's flames
/// for long enough.
///
/// Gives at most one body a frame its [`Kindling`], as scattering points over
/// a look is the dear part, and looks at each in its turn.
#[derive(Default)]
pub struct FireSpreadSystem {
    frame: u32,
}

/// Everything [`FireSpreadSystem`] touches.
#[derive(SystemData)]
pub struct SpreadData<'a> {
    entities: Entities<'a>,
    time: Read<'a, Time>,
    materials: Option<Read<'a, MaterialManager>>,
    flammables: ReadStorage<'a, Flammable>,
    models: ReadStorage<'a, ModelInstance>,
    positions: ReadStorage<'a, Position>,
    orientations: ReadStorage<'a, Orientation>,
    burnings: ReadStorage<'a, Burning>,
    kindlings: WriteStorage<'a, Kindling>,
    on_fires: WriteStorage<'a, OnFire>,
}

impl<'a> System<'a> for FireSpreadSystem {
    type SystemData = SpreadData<'a>;

    fn run(&mut self, mut data: Self::SystemData) {
        self.frame = self.frame.wrapping_add(1);
        let sources: Vec<Source> = (
            &data.burnings,
            &data.positions,
            (&data.orientations).maybe(),
        )
            .join()
            .map(|(fire, at, turned)| Source {
                fire,
                pose: pose_of(at, turned),
                reach: reach(fire.points()),
            })
            .collect();

        let turn: Vec<(Entity, Isometry3<f32>)> = (
            &data.entities,
            &data.flammables,
            &data.positions,
            (&data.orientations).maybe(),
            !&data.on_fires,
        )
            .join()
            .filter(|(entity, ..)| entity.id().wrapping_add(self.frame) % TURNS == 0)
            .map(|(entity, _, at, turned, _)| (entity, pose_of(at, turned)))
            .collect();
        let dt = TURNS as f32 * data.time.delta_seconds();
        let mut scattered = false;
        for (entity, pose) in turn {
            let at = Point3::from(pose.translation.vector);
            let near: Vec<&Source> = sources.iter().filter(|s| s.is_near(&at)).collect();
            if near.is_empty() {
                // Nothing to catch from, and cold by the time there is.
                data.kindlings.remove(entity);
                continue;
            }
            if !data.kindlings.contains(entity) && !std::mem::replace(&mut scattered, true) {
                let Some(model) = data.models.get(entity) else {
                    continue;
                };
                let points =
                    burn_points::over(&model.model, |id| Tinder::of(data.materials.as_deref(), id));
                let _ = data.kindlings.insert(entity, Kindling::new(points));
            }
            let Some(kindling) = data.kindlings.get_mut(entity) else {
                continue;
            };
            let within = reach(&kindling.points) + GAP;
            let flames: Vec<Flame> = near
                .iter()
                .flat_map(|source| source.flames())
                .filter(|flame| flame.distance(&at) < within)
                .collect();
            if let Some(from) = kindling.hold(&flames, &pose, dt) {
                let _ = data.on_fires.insert(entity, OnFire::Caught { from });
            }
        }
    }
}
