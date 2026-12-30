//! A heavy hop on the spot, whose landing sets off a ring of shock.
//!
//! ```text
//!   Ready ──▶ Winding ──────▶ Hopping ─────▶ Recovering ──▶ Ready
//!     │       it stands and   CharacterIntent   it stands      it rests
//!     │       gathers itself  ::leap, straight
//!     │       down            up; as it lands,
//!     │                       a ShockRing
//!     └ its target is on its level, too far off to strike with its body
//!       (`MeleeAttack::reach`) and near enough for the ring
//! ```
//!
//! Its body comes down with it, off its folding legs and onto the ground
//! (`Slam::dropped`), and rises on them again as it recovers. That is drawn
//! only: it collides as tall as it stands.
//!
//! It neither strikes while it slams nor slams while it strikes
//! (`Commitment`). It takes no turns with other creatures, as strikers at one
//! target do: a slam may come while another of them is striking.
//!
//! It hops where it stands, so it slams at a brink as readily as anywhere, and
//! is no further from it. A hop that never got it off the ground, or that ends
//! long after it should have, shakes nothing.

use nalgebra::Vector3;
use specs::{
    Component, DenseVecStorage, Entities, Join, Read, ReadStorage, System, Write, WriteStorage,
};

use super::brain::{Behaviour, Brain};
use super::commitment::{open_to_attack, Attack, Commitment};
use super::melee::MeleeAttack;
use super::perception::Perception;
use super::shock_ring::{ShockRing, ShockRingConfig};
use crate::character::{CharacterIntent, CharacterState, Dragged, LocomotionState};
use crate::components::RigidBodyComponent;
use crate::damage::Dead;
use crate::debug::DebugLog;
use crate::systems::PhysicsResource;
use crate::time::Time;

/// How far over or under it, m, its target may be: further, the ground
/// between them is no way for a ring to run.
const ON_ITS_LEVEL: f32 = 2.0;

/// The least of its rise it has to have got up, as a share, for its landing to
/// shake the ground: held down, it does not.
const GOT_UP: f32 = 0.5;

/// How much longer than its hop takes on the level it waits to land, as a
/// multiple: by then it is held down, or has fallen off something or into
/// water.
const OVERDUE_AFTER: f32 = 1.5;

/// By when it has let its body all the way down on its way down, as a share of
/// its hop: just before it lands, on the level.
const DOWN_BY: f32 = 0.9;

/// How long it stays down once it has landed, as a share of its recovery; it
/// is up again when that is over.
const STAYS_DOWN: f32 = 0.3;

/// How a creature slams the ground.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlamConfig {
    /// How near, m, its target is before it slams.
    pub within: f32,
    /// Seconds it gathers itself down before it hops: the warning.
    pub windup: f32,
    /// How high it hops, m.
    pub rise: f32,
    /// Seconds it stands still after it lands.
    pub recovery: f32,
    /// Seconds after that before it slams again, in which it comes on.
    pub rest: f32,
    /// What its landing sets off.
    pub ring: ShockRingConfig,
}

impl SlamConfig {
    /// How fast it leaves the ground, m/s.
    fn takeoff(&self, gravity: f32) -> f32 {
        (2.0 * gravity * self.rise).sqrt()
    }

    /// Seconds its hop takes on the level.
    fn flight(&self, gravity: f32) -> f32 {
        2.0 * self.takeoff(gravity) / gravity
    }
}

/// Where a creature is in its slam. Every `elapsed` counts up, and every
/// `remaining` down.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Phase {
    /// Free to begin one, in `remaining` seconds.
    Ready { remaining: f32 },
    /// Committed, and cannot be called off.
    Winding { elapsed: f32 },
    /// Pushed off at the height `from`, and got up to `top` since, m.
    Hopping { elapsed: f32, from: f32, top: f32 },
    /// Down again, and standing up.
    Recovering { remaining: f32 },
}

/// What a creature that slams does now.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Now {
    Nothing,
    PushesOff,
    Lands,
}

/// A creature that slams the ground.
#[derive(Component, Debug, Clone)]
#[storage(DenseVecStorage)]
pub struct Slam {
    config: SlamConfig,
    phase: Phase,
    /// How far it has let its body down, in `[0, 1]`, at an even pace.
    let_down: f32,
}

impl Slam {
    pub fn new(config: SlamConfig) -> Self {
        Self {
            config,
            phase: Phase::Ready { remaining: 0.0 },
            let_down: 0.0,
        }
    }

    /// Whether it is in the middle of one, and goes nowhere of its own.
    pub fn is_committed(&self) -> bool {
        !matches!(self.phase, Phase::Ready { .. })
    }

    /// How far it has gathered itself down on its legs to hop, in `[0, 1]`.
    pub fn gathered(&self) -> f32 {
        match self.phase {
            Phase::Winding { elapsed } => (elapsed / self.config.windup).clamp(0.0, 1.0),
            _ => 0.0,
        }
    }

    /// How far it has dropped its body on the ground, in `[0, 1]`: from the top
    /// of its hop until it lands, and up again as it recovers.
    pub fn dropped(&self) -> f32 {
        let t = self.let_down;
        t * t * (3.0 - 2.0 * t)
    }

    /// Let the body down, or up again, `dt` more, whatever broke the hop off.
    fn move_body(&mut self, dt: f32, gravity: f32) {
        let config = &self.config;
        let flight = config.flight(gravity);
        let down = dt / ((DOWN_BY - 0.5) * flight);
        let up = dt / ((1.0 - STAYS_DOWN) * config.recovery);
        let by = match self.phase {
            Phase::Hopping { elapsed, .. } if elapsed >= 0.5 * flight => down,
            Phase::Hopping { .. } => 0.0,
            Phase::Recovering { remaining }
                if self.let_down > 0.0 && remaining > (1.0 - STAYS_DOWN) * config.recovery =>
            {
                down
            }
            _ => -up,
        };
        self.let_down = (self.let_down + by).clamp(0.0, 1.0);
    }

    /// `dt` more of it: `wanted` if there is cause to begin one, on its feet if
    /// `on_foot`, its body at `height` m under `gravity`.
    fn advance(&mut self, dt: f32, wanted: bool, on_foot: bool, height: f32, gravity: f32) -> Now {
        let config = &self.config;
        let recovering = Phase::Recovering {
            remaining: config.recovery,
        };
        let (phase, now) = match self.phase {
            Phase::Ready { remaining } if remaining <= 0.0 && wanted && on_foot => {
                (Phase::Winding { elapsed: 0.0 }, Now::Nothing)
            }
            Phase::Ready { remaining } => (
                Phase::Ready {
                    remaining: (remaining - dt).max(0.0),
                },
                Now::Nothing,
            ),
            Phase::Winding { elapsed } if elapsed + dt < config.windup => (
                Phase::Winding {
                    elapsed: elapsed + dt,
                },
                Now::Nothing,
            ),
            // The ground went from under it.
            Phase::Winding { .. } if !on_foot => (recovering, Now::Nothing),
            Phase::Winding { .. } => (
                Phase::Hopping {
                    elapsed: 0.0,
                    from: height,
                    top: height,
                },
                Now::PushesOff,
            ),
            Phase::Hopping { elapsed, .. } if elapsed > OVERDUE_AFTER * config.flight(gravity) => {
                (recovering, Now::Nothing)
            }
            Phase::Hopping { from, top, .. } if on_foot && top - from >= GOT_UP * config.rise => {
                (recovering, Now::Lands)
            }
            Phase::Hopping { elapsed, from, top } => (
                Phase::Hopping {
                    elapsed: elapsed + dt,
                    from,
                    top: top.max(height),
                },
                Now::Nothing,
            ),
            Phase::Recovering { remaining } if remaining > dt => (
                Phase::Recovering {
                    remaining: remaining - dt,
                },
                Now::Nothing,
            ),
            Phase::Recovering { .. } => (
                Phase::Ready {
                    remaining: config.rest,
                },
                Now::Nothing,
            ),
        };
        self.phase = phase;
        self.move_body(dt, gravity);
        now
    }
}

/// Has creatures slam the ground, and sets off the rings.
///
/// Runs once the creature's brain has said where it goes, which this
/// overrules, and its body's blow has had first call on it; and before
/// anything takes it there.
pub struct SlamSystem;

impl<'a> System<'a> for SlamSystem {
    type SystemData = (
        Entities<'a>,
        Read<'a, Time>,
        Read<'a, PhysicsResource>,
        ReadStorage<'a, Brain>,
        ReadStorage<'a, Perception>,
        ReadStorage<'a, RigidBodyComponent>,
        ReadStorage<'a, CharacterState>,
        ReadStorage<'a, Dragged>,
        ReadStorage<'a, Dead>,
        ReadStorage<'a, MeleeAttack>,
        WriteStorage<'a, Slam>,
        WriteStorage<'a, Commitment>,
        WriteStorage<'a, CharacterIntent>,
        WriteStorage<'a, ShockRing>,
        Write<'a, DebugLog>,
    );

    fn run(&mut self, data: Self::SystemData) {
        let (
            entities,
            time,
            physics,
            brains,
            perceptions,
            bodies,
            states,
            dragged,
            deads,
            attacks,
            mut slams,
            mut commitments,
            mut intents,
            mut rings,
            mut log,
        ) = data;
        let dt = time.delta_seconds();
        let gravity = physics.world.config().gravity.norm();
        let mut landed = Vec::new();

        for (entity, slam, commitment, attack, brain, perception, body, state, intent) in (
            &entities,
            &mut slams,
            &mut commitments,
            &attacks,
            &brains,
            &perceptions,
            &bodies,
            &states,
            &mut intents,
        )
            .join()
        {
            let Some(me) = physics.world.body(body.0) else {
                continue;
            };
            // Knocked down, or dead, it drops what it was doing.
            if deads.contains(entity) || !state.locomotion.in_control() {
                *slam = Slam::new(slam.config);
                commitment.set(Attack::Slam, false);
                continue;
            }
            let fighting = matches!(
                brain.behaviour,
                Behaviour::Chasing | Behaviour::Attacking { .. }
            );
            let wanted = fighting
                && commitment.may_begin()
                && open_to_attack(perception, &states, &dragged).is_some_and(|target| {
                    let off = target.position - me.position();
                    (attack.reach..=slam.config.within).contains(&off.xz().norm())
                        && off.y.abs() <= ON_ITS_LEVEL
                });
            let on_foot = matches!(state.locomotion, LocomotionState::OnFoot(_));

            let now = slam.advance(dt, wanted, on_foot, me.position().y, gravity);
            commitment.set(Attack::Slam, slam.is_committed());
            if !slam.is_committed() {
                continue;
            }
            intent.direction = Vector3::zeros();
            intent.leap =
                (now == Now::PushesOff).then(|| Vector3::y() * slam.config.takeoff(gravity));
            if now == Now::Lands {
                landed.push(ShockRing::set_off(slam.config.ring, me.position(), body.0));
            }
            log.add(
                format!("Creature/{}/Slamming", entity.id()),
                format!("{:?}", slam.phase),
            );
        }
        for ring in landed {
            entities.build_entity().with(ring, &mut rings).build();
        }
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Point3;
    use specs::{Builder, Entity, RunNow, World, WorldExt};

    use super::*;
    use crate::character::locomotion::{Down, Facts, LocomotionInput, Requests};
    use crate::character::{Immersion, LocomotionConfig, WaterAtBody};
    use crate::components::Rotation;
    use crate::creature::{MeleeAttackSystem, PerceivedTarget, Punch, Rush, RushAim};
    use crate::physics::{ColliderDesc, RigidBodyDesc};

    const DT: f32 = 1.0 / 60.0;
    const GRAVITY: f32 = 9.81;
    const CONFIG: SlamConfig = SlamConfig {
        within: 8.0,
        windup: 0.8,
        rise: 0.6,
        recovery: 1.0,
        rest: 3.0,
        ring: ShockRingConfig {
            speed: 8.0,
            reach: 10.0,
            near: Punch { speed: 7.0 },
            far: Punch { speed: 2.0 },
        },
    };

    /// When, s, it pushes off and lands in the first `seconds`, with cause to
    /// slam all the while, landing `lower` m under where it took off.
    fn slammed(seconds: f32, lower: f32) -> Vec<(Now, f32)> {
        let mut slam = Slam::new(CONFIG);
        let mut done = Vec::new();
        let (mut up, mut rising, mut ground) = (0.0_f32, 0.0_f32, 0.0_f32);
        for frame in 0..(seconds / DT) as usize {
            let now = frame as f32 * DT;
            match slam.advance(DT, true, up <= ground, up, GRAVITY) {
                Now::Nothing => {}
                happens => {
                    done.push((happens, now));
                    if happens == Now::PushesOff {
                        rising = CONFIG.takeoff(GRAVITY);
                        ground = up - lower;
                    }
                }
            }
            rising -= GRAVITY * DT;
            up += rising * DT;
            if up <= ground {
                (up, rising) = (ground, 0.0);
            }
        }
        done
    }

    /// It warns, hops, lands, and does not slam again before it has rested.
    #[test]
    fn it_warns_hops_and_rests() {
        let done = slammed(8.0, 0.0);
        let [(Now::PushesOff, off), (Now::Lands, down), (Now::PushesOff, again), ..] = done[..]
        else {
            panic!("{done:?}");
        };
        assert!((off - CONFIG.windup).abs() < 3.0 * DT, "{off}");
        assert!(
            (down - off - CONFIG.flight(GRAVITY)).abs() < 3.0 * DT,
            "{down}"
        );
        let between = CONFIG.recovery + CONFIG.rest + CONFIG.windup;
        assert!((again - down - between).abs() < 5.0 * DT, "{again}");
    }

    /// Its body is all the way down when it lands, or within two frames of it
    /// where the ground met it early, up again when it has recovered, and
    /// never jumps on the way.
    #[test]
    fn its_body_comes_down_as_it_lands_and_rises_as_it_recovers() {
        for early in [0.0, 0.05] {
            let mut slam = Slam::new(CONFIG);
            let flight = CONFIG.flight(GRAVITY) - early;
            let (mut last, mut off, mut since_landing) = (0.0, None, None);
            for frame in 0..(4.0 / DT) as usize {
                let now = frame as f32 * DT;
                let up = off.map_or(0.0, |off: f32| {
                    let t = now - off;
                    if t < flight {
                        (CONFIG.takeoff(GRAVITY) - 0.5 * GRAVITY * t) * t
                    } else {
                        0.0
                    }
                });
                match slam.advance(DT, off.is_none(), up <= 0.0, up, GRAVITY) {
                    Now::PushesOff => off = Some(now),
                    Now::Lands => since_landing = Some(0),
                    Now::Nothing => {}
                }
                let dropped = slam.dropped();
                assert!((dropped - last).abs() < 0.15, "it jumped at {now} s");
                last = dropped;
                if let Some(frames) = &mut since_landing {
                    if *frames == 2 || (*frames == 0 && early == 0.0) {
                        assert!(
                            dropped > 0.99,
                            "{early}: down {dropped}, {frames} frames in"
                        );
                    }
                    *frames += 1;
                } else if up <= 0.0 {
                    assert_eq!(dropped, 0.0, "down before it hopped");
                }
                if since_landing.is_some() && !slam.is_committed() {
                    assert!(dropped < 0.01, "still down {dropped} when it goes on");
                }
            }
            assert!(since_landing.is_some());
        }
    }

    /// Off a brink, it lands as anything does.
    #[test]
    fn it_shakes_nothing_when_it_falls_off_something() {
        let done = slammed(4.0, 8.0);
        assert!(matches!(done[..], [(Now::PushesOff, _)]), "{done:?}");
    }

    /// Fallen off something with its body let down, it draws it up again.
    #[test]
    fn its_body_comes_up_again_when_its_hop_is_broken_off() {
        let mut slam = Slam::new(CONFIG);
        let mut furthest = 0.0_f32;
        for frame in 0..(4.0 / DT) as usize {
            slam.advance(DT, frame == 0, frame as f32 * DT < 0.9, 0.0, GRAVITY);
            furthest = furthest.max(slam.dropped());
        }
        assert!(furthest > 0.99, "it never let itself down: {furthest}");
        assert!(slam.dropped() == 0.0 && !slam.is_committed());
    }

    /// Its hop rises as high as it is meant to.
    #[test]
    fn it_hops_as_high_as_it_says() {
        let speed = CONFIG.takeoff(GRAVITY);
        let half = 0.5 * CONFIG.flight(GRAVITY);
        let rise = speed * half - 0.5 * GRAVITY * half * half;
        assert!((rise - CONFIG.rise).abs() < 1e-4, "{rise}");
    }

    /// How far over the ground its centre stands, m.
    const STANDS: f32 = 1.0;
    /// Where somebody is slammed at, and struck at, from the origin.
    const FAR: Point3<f32> = Point3::new(0.0, STANDS, 5.0);
    const NEAR: Point3<f32> = Point3::new(0.0, STANDS, 0.9);

    /// A creature that strikes and slams, on level ground at the origin, and
    /// somebody it is after. Its body goes through the states every character
    /// does, moved by hand.
    struct Scene {
        world: World,
        it: Entity,
        them: Entity,
        /// How far it is off the ground, m, and how fast it rises, m/s.
        up: f32,
        rising: f32,
        /// How far it can rise before it meets a roof, m.
        headroom: f32,
        /// Whether there is deep water under it, and no ground.
        at_sea: bool,
    }

    impl Scene {
        fn new() -> Self {
            let mut world = World::new();
            System::setup(&mut MeleeAttackSystem, &mut world);
            System::setup(&mut SlamSystem, &mut world);
            world.insert(Time::fixed(DT));
            let mut physics = PhysicsResource::default();
            let slab = physics
                .world
                .create_body(RigidBodyDesc::static_body().position(Point3::new(0.0, -0.5, 0.0)));
            let half = Vector3::new(20.0, 0.5, 20.0);
            physics
                .world
                .attach_collider(slab, ColliderDesc::box_shape(half));
            let bodies = [Point3::new(0.0, STANDS, 0.0), FAR].map(|at| {
                let body = physics
                    .world
                    .create_body(RigidBodyDesc::dynamic().position(at));
                physics
                    .world
                    .attach_collider(body, ColliderDesc::sphere(0.3).density(1000.0));
                RigidBodyComponent(body)
            });
            world.insert(physics);
            let them = world
                .create_entity()
                .with(bodies[1])
                .with(CharacterState::default())
                .build();
            let rush = Rush {
                speed: 4.0,
                grip: 20.0,
                carry: 0.8,
                radius: 0.3,
                half_height: 0.3,
                aim: RushAim::Facing,
            };
            let it = world
                .create_entity()
                .with(bodies[0])
                .with(CharacterState::default())
                .with(CharacterIntent::default())
                .with(Rotation(0.0))
                .with(Brain {
                    behaviour: Behaviour::Chasing,
                    ..Brain::hunter(1.0)
                })
                .with(Perception {
                    target: Some(PerceivedTarget {
                        entity: them,
                        position: FAR,
                        distance: FAR.z,
                        visible: true,
                        since_seen: 0.0,
                    }),
                    ..Perception::ground_creature(20.0)
                })
                .with(MeleeAttack::new(0.0, 2.0, rush, Punch { speed: 4.0 }))
                .with(Commitment::default())
                .with(Slam::new(CONFIG))
                .build();
            Self {
                world,
                it,
                them,
                up: 0.0,
                rising: 0.0,
                headroom: f32::INFINITY,
                at_sea: false,
            }
        }

        /// One frame, in which its brain has it walk on.
        fn frame(&mut self) {
            let walks = CharacterIntent {
                direction: Vector3::x(),
                ..CharacterIntent::default()
            };
            let mut intents = self.world.write_storage::<CharacterIntent>();
            intents.insert(self.it, walks).unwrap();
            drop(intents);
            MeleeAttackSystem.run_now(&self.world);
            SlamSystem.run_now(&self.world);
            self.world.maintain();
            self.move_it();
        }

        fn move_it(&mut self) {
            let (_, leap) = self.asked();
            let water = WaterAtBody {
                level: STANDS,
                surface: STANDS,
                floor: STANDS - 5.0,
                current: Vector3::zeros(),
            };
            let grounded = self.up <= 0.0 && !self.at_sea;
            let position = Point3::new(0.0, STANDS + self.up, 0.0);
            let input = LocomotionInput {
                dt: DT,
                facts: Facts {
                    grounded,
                    ground_normal: grounded.then(Vector3::y),
                    immersion: if self.at_sea {
                        Immersion::in_water(water)
                    } else {
                        Immersion::dry()
                    },
                    position,
                    velocity: Vector3::y() * self.rising,
                    tilt: 0.0,
                    face_up: false,
                    since_contact: 0.0,
                    knocked: None,
                },
                requests: Requests {
                    leap,
                    ..Requests::default()
                },
                config: &LocomotionConfig::creature(1.0, 0.3, 0.6),
            };
            let mut states = self.world.write_storage::<CharacterState>();
            let state = states.get_mut(self.it).unwrap();
            state.locomotion = state.locomotion.tick(&input);

            self.rising = leap.map_or(self.rising, |leap| leap.y) - GRAVITY * DT;
            self.up += self.rising * DT;
            if self.up >= self.headroom {
                (self.up, self.rising) = (self.headroom, self.rising.min(0.0));
            }
            if self.up <= 0.0 {
                (self.up, self.rising) = (0.0, 0.0);
            }
            let body = self.world.read_storage::<RigidBodyComponent>();
            let body = body.get(self.it).unwrap().0;
            let mut physics = self.world.write_resource::<PhysicsResource>();
            let at = Point3::new(0.0, STANDS + self.up, 0.0);
            physics.world.body_mut(body).unwrap().set_position(at);
        }

        /// The way it is asked to go, and the leap.
        fn asked(&self) -> (Vector3<f32>, Option<Vector3<f32>>) {
            let intents = self.world.read_storage::<CharacterIntent>();
            let intent = intents.get(self.it).unwrap();
            (intent.direction, intent.leap)
        }

        fn slams(&self) -> bool {
            let slams = self.world.read_storage::<Slam>();
            slams.get(self.it).unwrap().is_committed()
        }

        fn strikes(&self) -> bool {
            let attacks = self.world.read_storage::<MeleeAttack>();
            attacks.get(self.it).unwrap().is_committed()
        }

        fn rings(&self) -> usize {
            self.world.read_storage::<ShockRing>().count()
        }

        /// Frames until `happens`, at most ten seconds of them.
        fn until(&mut self, happens: impl Fn(&Self) -> bool) -> usize {
            (1..(10.0 / DT) as usize)
                .find(|_| {
                    self.frame();
                    happens(self)
                })
                .expect("it never happened")
        }

        fn put_them(&mut self, at: Point3<f32>) {
            let mut perceptions = self.world.write_storage::<Perception>();
            let target = &mut perceptions.get_mut(self.it).unwrap().target;
            *target = target.map(|target| PerceivedTarget {
                position: at,
                distance: at.z,
                ..target
            });
            let bodies = self.world.read_storage::<RigidBodyComponent>();
            let mut physics = self.world.write_resource::<PhysicsResource>();
            let body = physics.world.body_mut(bodies.get(self.them).unwrap().0);
            body.unwrap().set_position(at);
        }

        fn set_state(&mut self, whose: Entity, locomotion: LocomotionState) {
            let mut states = self.world.write_storage::<CharacterState>();
            states.get_mut(whose).unwrap().locomotion = locomotion;
        }
    }

    fn down() -> LocomotionState {
        LocomotionState::Down(Down::knocked(&LocomotionState::default(), 1.0))
    }

    /// Up and down again, it sets off one ring; held down by a low roof, though
    /// it is in the state of a jump for a moment, none.
    #[test]
    fn a_hop_under_a_low_roof_shakes_nothing() {
        for (headroom, rings) in [(f32::INFINITY, 1), (0.05, 0)] {
            let mut scene = Scene::new();
            scene.headroom = headroom;
            scene.until(|scene| scene.slams());
            scene.until(|scene| !scene.slams());
            assert_eq!(scene.rings(), rings, "with {headroom} m to rise");
        }
    }

    /// Come down in deep water, it is done with its slam, and goes on.
    #[test]
    fn it_does_not_go_on_slamming_in_deep_water() {
        let mut scene = Scene::new();
        scene.until(|scene| scene.up > 0.1);
        scene.at_sea = true;
        for _ in 0..(3.0 / DT) as usize {
            scene.frame();
        }
        assert!(!scene.slams());
        assert_eq!(scene.asked().0, Vector3::x());
        assert_eq!(scene.rings(), 0);
    }

    /// It begins nothing at somebody who is down or hauled off, nor before
    /// they have found their feet.
    #[test]
    fn it_lets_them_find_their_feet() {
        for hauled in [false, true] {
            let mut scene = Scene::new();
            if hauled {
                let by = Dragged {
                    by: Point3::origin(),
                };
                let mut dragged = scene.world.write_storage::<Dragged>();
                dragged.insert(scene.them, by).unwrap();
            } else {
                scene.set_state(scene.them, down());
            }
            for _ in 0..60 {
                scene.frame();
                assert!(!scene.slams(), "hauled: {hauled}");
            }
            scene.world.write_storage::<Dragged>().clear();
            scene.set_state(scene.them, LocomotionState::default());
            let waited = scene.until(|scene| scene.slams()) as f32 * DT;
            assert!(waited > 1.0, "hauled: {hauled}, only {waited} s");
        }
    }

    /// It slams at whom it cannot reach and strikes whom it can, and never
    /// the one while it is at the other.
    #[test]
    fn it_does_not_strike_and_slam_at_once() {
        let mut scene = Scene::new();
        scene.until(|scene| scene.slams());
        scene.put_them(NEAR);
        let slams = scene.until(|scene| scene.strikes());
        assert!(!scene.slams());
        assert!(slams as f32 * DT > CONFIG.windup + CONFIG.recovery);

        let mut scene = Scene::new();
        scene.put_them(NEAR);
        scene.until(|scene| scene.strikes());
        scene.put_them(FAR);
        scene.until(|scene| scene.slams());
        assert!(!scene.strikes());
    }

    /// Knocked down, it drops its slam.
    #[test]
    fn knocked_down_it_drops_its_slam() {
        let mut scene = Scene::new();
        scene.until(|scene| scene.slams());
        scene.set_state(scene.it, down());
        SlamSystem.run_now(&scene.world);
        assert!(!scene.slams());
    }
}
