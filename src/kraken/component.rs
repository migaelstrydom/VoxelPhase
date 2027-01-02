//! The kraken itself: its hunt, its hold and where its arm is.

use nalgebra::Point3;
use specs::{Component, DenseVecStorage, Entity};

use super::centreline::{Knot, Reach};
use super::config::KrakenConfig;
use super::grip::Grip;
use super::hunt::{Hunt, Phase};
use super::quarry::Quarry;
use super::sea_edge::SeaEdge;
use crate::physics::{PhysicsWorld, RigidBodyHandle};

/// How quickly it follows its quarry along the edge, 1/s.
const FOLLOWS: f32 = 2.0;

/// How many drops its arm throws up as it breaks the surface, as it takes
/// hold and as it pulls them under.
const BREACH_DROPS: u32 = 90;
const SNATCH_DROPS: u32 = 50;
const PLUNGE_DROPS: u32 = 80;

/// The kraken of a level's sea.
#[derive(Component, Debug, Default)]
#[storage(DenseVecStorage)]
pub struct Kraken {
    /// How it hunts.
    pub config: KrakenConfig,
    /// What it is about.
    pub(super) hunt: Hunt,
    /// The edge it keeps, found the first time it looks.
    pub(super) edge: Option<SeaEdge>,
    /// Whom it is after or holds.
    pub(super) quarry: Option<Entity>,
    /// Where they last were.
    pub(super) quarry_at: Point3<f32>,
    /// Its hold on them, while it has one.
    grip: Option<Grip>,
    /// Where its arm comes up, at the sea's level.
    pub(super) mouth: Point3<f32>,
    /// Seconds it has lived, for its sway.
    clock: f32,
}

/// Somebody it can take, and who they are.
#[derive(Debug, Clone, Copy)]
pub(super) struct Sighting {
    pub entity: Entity,
    pub body: RigidBodyHandle,
    pub quarry: Quarry,
}

/// Water its arm throws up.
#[derive(Debug, Clone, Copy)]
pub(super) struct Splash {
    /// Where, on the sea's surface.
    pub at: Point3<f32>,
    /// How many drops.
    pub drops: u32,
}

impl Kraken {
    /// `dt` more of its hunt along `edge`, with `sighted` in its water.
    /// Returns the splash as its arm breaks the surface.
    pub(super) fn hunt(
        &mut self,
        dt: f32,
        sighted: Option<&Sighting>,
        edge: &SeaEdge,
    ) -> Option<Splash> {
        self.clock += dt;
        if let (Phase::Watching, Some(sighted)) = (self.hunt.phase, sighted) {
            self.quarry = Some(sighted.entity);
            self.come_up_for(&sighted.quarry, edge.level(), dt);
        }
        let was_sunk = self.hunt.risen <= 0.0;
        let offing = sighted.map(|sighted| sighted.quarry.offing.distance);
        self.hunt.advance(dt, offing, &self.config);
        (was_sunk && self.hunt.risen > 0.0).then_some(Splash {
            at: self.mouth,
            drops: BREACH_DROPS,
        })
    }

    /// `dt` more of holding whom its strike has reached, `sighted` the frame
    /// it does, and of carrying them under. Returns whom it holds, if it does,
    /// and the splash it makes of it.
    pub(super) fn hold(
        &mut self,
        dt: f32,
        sighted: Option<&Sighting>,
        physics: &mut PhysicsWorld,
    ) -> Option<(Entity, Option<Splash>)> {
        let Phase::Holding(held) = self.hunt.phase else {
            return None;
        };
        let mut drops = None;
        if let (None, Some(sighted)) = (&self.grip, sighted) {
            let bottom = self.mouth.y - self.config.plunge_in(sighted.quarry.depth);
            self.grip = Grip::take(physics, sighted.body, bottom);
            self.quarry = Some(sighted.entity);
            self.quarry_at = sighted.quarry.at;
            drops = Some(SNATCH_DROPS);
        }
        let carried = (self.grip.as_mut())
            .and_then(|grip| grip.carry(dt, held, &self.config, physics))
            .and(self.quarry);
        if carried.is_none() {
            // Their body is gone, and the joint with it.
            self.grip = None;
            self.hunt.lose_hold();
        }
        if (held - dt..held).contains(&self.config.squeeze_time) {
            drops = Some(PLUNGE_DROPS);
        }
        let at = Point3::new(self.quarry_at.x, self.mouth.y, self.quarry_at.z);
        carried.map(|victim| (victim, drops.map(|drops| Splash { at, drops })))
    }

    /// Whether whom it holds has drowned.
    pub(super) fn has_drowned_them(&self) -> bool {
        self.hunt.has_drowned(&self.config)
    }

    /// Where its arm lies now.
    pub(super) fn centreline(&self) -> Vec<Knot> {
        Reach {
            mouth: self.mouth,
            quarry: self.quarry_at,
            risen: self.hunt.risen,
            struck: self.hunt.struck,
            clock: self.clock,
        }
        .centreline()
    }

    /// Come up beyond the edge from `quarry`, following them along it while
    /// the arm is up.
    fn come_up_for(&mut self, quarry: &Quarry, level: f32, dt: f32) {
        let beyond = quarry.offing.distance + self.config.stands_off;
        let mut there = quarry.at + quarry.offing.outward * beyond;
        there.y = level;
        let share = if self.hunt.risen > 0.0 {
            1.0 - (-FOLLOWS * dt).exp()
        } else {
            1.0
        };
        self.mouth += (there - self.mouth) * share;
    }
}
