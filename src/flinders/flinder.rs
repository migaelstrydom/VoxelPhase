//! A flinder: a small piece of a break in flight, outside the physics world.

use nalgebra::{Point3, Vector3};
use specs::{Component, VecStorage};

use super::flight::Flight;
use super::shards::Shards;
use crate::particles::ParticleEmitter;
use crate::physics::{PhysicsWorld, RigidBodyHandle};
use crate::sensing::{ProbeHit, ProbeTarget};
use crate::stains::Splash;

/// Seconds a flinder passes through the body it broke off: it starts at that
/// body's broken edge, where its first ray would meet it.
const CLEAR_OF_ITS_BODY: f32 = 0.2;

/// A small piece of a break flying on its own: scree, a sliver of glass.
#[derive(Component, Debug)]
#[storage(VecStorage)]
pub struct Flinder {
    pub flight: Flight,
    /// What it leaves where its flight ends on something: a crumble of dust,
    /// a glitter of glass. Nothing for `None`.
    ending: Option<ParticleEmitter>,
    /// What it breaks into where its flight ends on something, beside its
    /// ending. Nothing for `None`.
    shards: Option<Shards>,
    /// The body it broke off, if it broke off one.
    came_off: Option<RigidBodyHandle>,
    /// The mark it leaves on what it lands on: a gobbet of fruit, a smear
    /// of juice. Nothing for `None`.
    splash: Option<Splash>,
}

impl Flinder {
    /// A piece on `flight` that leaves `ending` where it strikes something.
    pub fn new(flight: Flight, ending: Option<ParticleEmitter>) -> Self {
        Self {
            flight,
            ending,
            shards: None,
            came_off: None,
            splash: None,
        }
    }

    /// This piece, leaving `splash` where it lands.
    pub fn splashing(mut self, splash: Splash) -> Self {
        self.splash = Some(splash);
        self
    }

    /// The mark it leaves where it lands, once.
    pub fn take_splash(&mut self) -> Option<Splash> {
        self.splash.take()
    }

    /// This piece, broken off `body`, which it passes through at first.
    pub fn off(mut self, body: RigidBodyHandle) -> Self {
        self.came_off = Some(body);
        self
    }

    /// This piece, which breaks into `shards` where it strikes something.
    pub fn breaking_into(mut self, shards: Shards) -> Self {
        self.shards = Some(shards);
        self
    }

    /// What it breaks into where it struck, taken once.
    pub fn take_shards(&mut self) -> Option<Shards> {
        self.shards.take()
    }

    /// What it leaves where it struck, taken once.
    pub fn take_ending(&mut self) -> Option<ParticleEmitter> {
        self.ending.take()
    }

    /// The bodies of `world` as this piece meets them now.
    pub fn bodies<'a>(&self, world: &'a PhysicsWorld) -> BodiesBut<'a> {
        let except = self
            .came_off
            .filter(|_| self.flight.age < CLEAR_OF_ITS_BODY);
        BodiesBut { world, except }
    }
}

/// Every body of a world but one.
pub struct BodiesBut<'a> {
    world: &'a PhysicsWorld,
    except: Option<RigidBodyHandle>,
}

impl ProbeTarget for BodiesBut<'_> {
    fn raycast(
        &self,
        origin: Point3<f32>,
        direction: Vector3<f32>,
        length: f32,
    ) -> Option<ProbeHit> {
        self.world
            .raycast_excluding(origin, direction, length, self.except.as_slice())
    }
}
