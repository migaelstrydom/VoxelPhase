//! A flinder: a small piece of a break in flight, outside the physics world.

use nalgebra::{Point3, Vector3};
use specs::{Component, VecStorage};

use super::flight::Flight;
use super::shards::Shards;
use crate::particles::ParticleEmitter;
use crate::physics::{PhysicsWorld, RigidBodyHandle};
use crate::sensing::{ProbeHit, ProbeTarget};
use crate::stains::Splash;

/// Seconds a flinder passes through what it broke off: it starts at that
/// body's broken edge, or among the pieces it broke into, where its first ray
/// would meet them.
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
    /// The bodies it broke off: the one that broke, and any it broke into.
    came_off: Vec<RigidBodyHandle>,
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
            came_off: Vec::new(),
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

    /// This piece, broken off `bodies`, which it passes through at first.
    pub fn off(mut self, bodies: impl IntoIterator<Item = RigidBodyHandle>) -> Self {
        self.came_off.extend(bodies);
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

    /// Its flight, to step, and the bodies of `world` as it meets them now.
    pub fn flight_among<'a>(
        &'a mut self,
        world: &'a PhysicsWorld,
    ) -> (&'a mut Flight, BodiesBut<'a>) {
        let except: &[RigidBodyHandle] = if self.flight.age < CLEAR_OF_ITS_BODY {
            &self.came_off
        } else {
            &[]
        };
        (&mut self.flight, BodiesBut { world, except })
    }
}

/// Every body of a world but a few.
pub struct BodiesBut<'a> {
    world: &'a PhysicsWorld,
    except: &'a [RigidBodyHandle],
}

impl ProbeTarget for BodiesBut<'_> {
    fn raycast(
        &self,
        origin: Point3<f32>,
        direction: Vector3<f32>,
        length: f32,
    ) -> Option<ProbeHit> {
        self.world
            .raycast_excluding(origin, direction, length, self.except)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::{ColliderDesc, RigidBodyDesc};

    /// A seed flies out through the pieces of rind it burst out among, and
    /// strikes them once it has had time to be clear.
    #[test]
    fn it_passes_at_first_through_every_body_it_broke_off() {
        let mut world = PhysicsWorld::default();
        let rind = [1.0, 2.0].map(|x| {
            let body =
                world.create_body(RigidBodyDesc::dynamic().position(Point3::new(x, 0.0, 0.0)));
            world.attach_collider(body, ColliderDesc::sphere(0.2));
            body
        });
        let flight = Flight::new(Point3::origin(), Vector3::x(), Vector3::zeros(), []);
        let mut seed = Flinder::new(flight, None).off(rind);
        let strikes = |seed: &mut Flinder| {
            let (_, bodies) = seed.flight_among(&world);
            bodies
                .raycast(Point3::origin(), Vector3::x(), 5.0)
                .is_some()
        };
        assert!(!strikes(&mut seed));
        seed.flight.age = 2.0 * CLEAR_OF_ITS_BODY;
        assert!(strikes(&mut seed));
    }
}
