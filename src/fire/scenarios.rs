//! Whole fires, without a renderer or a step of physics: wooden things burning
//! up, coming apart as they do, and fire passing to the next.

use nalgebra::{Point3, Vector3};
use specs::{Entity, Join, RunNow, World, WorldExt};

use crate::app::breakage;
use crate::app::spawnables::{BarrelDef, BoxDef, CrateDef, PlankBridgeDef, Spawnable, TableDef};
use crate::components::{Position, RigidBodyComponent};
use crate::explosion::Explosion;
use crate::physics::stepping::SequentialStepper;
use crate::physics::{PhysicsConfig, PhysicsImpulseQueue, PhysicsWorld};
use crate::rendering::material::MaterialId;
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::time::Time;

use super::components::{FireSeat, OnFire};
use super::systems::{BurnSystem, DouseSystem, FireSpreadSystem};
use super::testing::fire_garden;
use super::{Burning, Kindling};

const FRAME_DT: f32 = 0.1;
/// Half the edge of every crate here, m.
const HALF: f32 = 0.5;
/// The middle of the top of the Fire Garden's pond.
const POND: (f32, f32, f32) = (-6.0, -0.35, 60.0);

/// A world of wooden things and nothing else, stepped by the fire's systems and
/// the break pipeline.
struct Yard {
    world: World,
    spread: FireSpreadSystem,
    douse: DouseSystem,
}

impl Yard {
    /// With a crate at each of `places` along x.
    fn with_crates<const N: usize>(places: [f32; N]) -> (Self, [Entity; N]) {
        let mut yard = Self::empty();
        let crates = places.map(|x| {
            yard.stand(&CrateDef {
                pos: (x, HALF, 0.0),
                size: HALF,
            })
        });
        (yard, crates)
    }

    fn empty() -> Self {
        let mut world = World::new();
        breakage::register(&mut world);
        world.register::<FireSeat>();
        world.insert(Time::fixed(FRAME_DT));
        world.insert(PhysicsResource::new(
            PhysicsWorld::new(PhysicsConfig::default()),
            Box::new(SequentialStepper::new(1.0 / 60.0, 4)),
        ));
        assert!(world.try_fetch::<TerrainWorld>().is_none());
        Self {
            world,
            spread: FireSpreadSystem::default(),
            douse: DouseSystem::default(),
        }
    }

    /// With a crate in the Fire Garden's pond, its middle `over` the water.
    fn with_a_crate_in_the_pond(over: f32) -> (Self, Entity) {
        let mut yard = Self::empty();
        yard.world.insert(fire_garden().1);
        let it = yard.stand(&CrateDef {
            pos: (POND.0, POND.1 + over, POND.2),
            size: HALF,
        });
        (yard, it)
    }

    /// Carries everything there is by `way`, m.
    fn carry(&mut self, way: Vector3<f32>) {
        for position in (&mut self.world.write_storage::<Position>()).join() {
            position.0 += way;
        }
    }

    fn stand(&mut self, thing: &dyn Spawnable) -> Entity {
        let materials: Vec<MaterialId> =
            (0..thing.material_count() as u32).map(MaterialId).collect();
        thing.spawn(&mut self.world, &materials)[0]
    }

    /// Sets `entity` alight from a place 2 m along x.
    fn light(&mut self, entity: Entity) {
        let from = Point3::new(-2.0, HALF, 0.0);
        let _ = self
            .world
            .write_storage::<OnFire>()
            .insert(entity, OnFire::Caught { from });
    }

    fn frame(&mut self) {
        self.spread.run_now(&self.world);
        self.douse.run_now(&self.world);
        BurnSystem.run_now(&self.world);
        self.world.maintain();
        breakage::run(&mut self.world);
    }

    fn is_alight(&self, entity: Entity) -> bool {
        self.world
            .read_storage::<Burning>()
            .get(entity)
            .is_some_and(Burning::is_going)
    }

    /// How many bodies burn.
    fn fires(&self) -> usize {
        let fires = self.world.read_storage::<Burning>();
        let going = fires.join().filter(|fire| fire.is_going()).count();
        assert_eq!(self.world.read_storage::<OnFire>().count(), going);
        going
    }

    fn bodies(&self) -> usize {
        self.world
            .read_storage::<RigidBodyComponent>()
            .join()
            .count()
    }

    /// How many colliders there are on each side of x = 0.
    fn colliders_by_side(&self) -> [usize; 2] {
        let physics = self.world.read_resource::<PhysicsResource>();
        let mut sides = [0; 2];
        for (_, body) in physics.world.bodies().iter() {
            for collider in body.colliders() {
                let offset = physics.world.collider(*collider).unwrap().offset();
                let at = body.position() + body.rotation() * offset.translation.vector;
                sides[usize::from(at.x > 0.0)] += 1;
            }
        }
        sides
    }

    /// The most bodies there were over `seconds`.
    fn run(&mut self, seconds: f32) -> usize {
        (0..(seconds / FRAME_DT) as usize)
            .map(|_| {
                self.frame();
                self.bodies()
            })
            .max()
            .unwrap_or(0)
    }
}

#[test]
fn a_burning_crate_falls_apart_and_nothing_is_left_of_it() {
    let (mut yard, [it]) = Yard::with_crates([0.0]);
    yard.light(it);
    let most = yard.run(90.0);
    assert!(most >= 3, "it burnt in {most} pieces");
    assert_eq!(yard.bodies(), 0);
    let physics = yard.world.read_resource::<PhysicsResource>();
    assert_eq!(physics.world.bodies().len(), 0);
}

/// However it breaks, every piece is burning, and none of them is set back:
/// the whole is no more burnt than they are.
#[test]
fn every_piece_of_a_burning_crate_burns_on() {
    let (mut yard, [it]) = Yard::with_crates([0.0]);
    yard.light(it);
    let (mut burnt, mut broke) = (0.0, false);
    for _ in 0..(25.0 / FRAME_DT) as usize {
        yard.frame();
        let fires = yard.world.read_storage::<Burning>();
        assert_eq!(fires.count(), yard.bodies(), "a piece has gone out");
        let surface: f32 = fires.join().map(Burning::surface).sum();
        let now = fires.join().map(|f| f.burnt() * f.surface()).sum::<f32>() / surface;
        assert!(now > burnt - 0.05, "{now} burnt, after {burnt}");
        burnt = now;
        broke |= fires.count() > 1;
    }
    assert!(broke);
}

/// Only fire cracks a crate: the blast that lights it leaves it whole.
#[test]
fn a_blast_beside_a_crate_does_not_crack_it() {
    let (mut yard, _) = Yard::with_crates([0.0]);
    let blast = Explosion::new(Point3::new(-2.0 * HALF, HALF, 0.0));
    yard.world
        .write_resource::<PhysicsImpulseQueue>()
        .push(blast.physics_impulse());
    assert_eq!(yard.run(1.0), 1);
}

#[test]
fn a_crate_nobody_lights_stays_whole() {
    let (mut yard, [it]) = Yard::with_crates([0.0]);
    assert_eq!(yard.run(10.0), 1);
    assert!(!yard.is_alight(it));
}

#[test]
fn fire_jumps_a_narrow_gap_and_not_a_wide_one() {
    let gap = |gap: f32| {
        let (mut yard, [first, second]) = Yard::with_crates([0.0, 2.0 * HALF + gap]);
        yard.light(first);
        (0..(60.0 / FRAME_DT) as usize).any(|_| {
            yard.frame();
            yard.is_alight(second)
        })
    };
    assert!(gap(0.35));
    assert!(!gap(1.2));
}

/// Three in a row, each too far from the next but one: it has to be handed on.
#[test]
fn fire_is_handed_on_from_crate_to_crate() {
    let step = 2.0 * HALF + 0.3;
    let (mut yard, [first, _, last]) = Yard::with_crates([0.0, step, 2.0 * step]);
    yard.light(first);
    let caught = (0..(120.0 / FRAME_DT) as usize).any(|_| {
        yard.frame();
        yard.is_alight(last)
    });
    assert!(caught);
}

/// Each comes apart at its joints as well as through its wood, and the joints
/// and the wood both go.
#[test]
fn every_wooden_thing_burns_up_in_pieces() {
    let bridge: PlankBridgeDef = ron::from_str("(pos: (0.0, 0.0, 0.0))").unwrap();
    let table: TableDef = ron::from_str("(pos: (0.0, 0.5, 0.0))").unwrap();
    let barrel = BarrelDef {
        pos: (0.0, 0.5, 0.0),
    };
    let things: [(&str, &dyn Spawnable, usize); 3] = [
        ("the barrel", &barrel, 3),
        ("the table", &table, 5),
        ("the bridge", &bridge, 10),
    ];
    for (name, thing, pieces) in things {
        let mut yard = Yard::empty();
        let it = yard.stand(thing);
        yard.light(it);
        let most = yard.run(120.0);
        assert!(most >= pieces, "{name} burnt in {most} pieces");
        assert_eq!(yard.bodies(), 0, "something is left of {name}");
    }
}

/// A bridge's planks lie across both its beams, and the fire starts beside one.
#[test]
fn the_side_of_a_bridge_that_is_lit_cracks_first() {
    let bridge: PlankBridgeDef = ron::from_str("(pos: (0.0, 0.0, 0.0))").unwrap();
    let mut yard = Yard::empty();
    let it = yard.stand(&bridge);
    yard.light(it);
    let [lit, other] = yard.colliders_by_side();
    let cracked = (0..(60.0 / FRAME_DT) as usize).find_map(|_| {
        yard.frame();
        let [now_lit, now_other] = yard.colliders_by_side();
        (now_lit + now_other > lit + other).then_some([now_lit, now_other])
    });
    let [now_lit, now_other] = cracked.expect("a beam cracks");
    assert!(
        now_lit > lit && now_other == other,
        "{lit} and {other} colliders became {now_lit} and {now_other}"
    );
}

/// The crate stands by the end of a bridge whose middle is far from it.
#[test]
fn fire_passes_to_the_end_of_a_long_bridge() {
    let long: PlankBridgeDef =
        ron::from_str("(pos: (0.0, 0.0, 0.0), length: 40.0, plank_count: 30)").unwrap();
    let (mut yard, [lit]) = Yard::with_crates([0.0]);
    let bridge = yard.stand(&PlankBridgeDef {
        pos: (0.0, 0.0, 20.0 + HALF + 0.2),
        ..long
    });
    yard.light(lit);
    let caught = (0..(60.0 / FRAME_DT) as usize).any(|_| {
        yard.frame();
        yard.is_alight(bridge)
    });
    assert!(caught);
}

/// Nothing cuts a board this thin for its length, and it burns all the same.
#[test]
fn a_board_too_thin_to_crack_burns_whole() {
    let board: BoxDef =
        ron::from_str("(pos: (0.0, 0.5, 0.0), half_extents: (4.0, 0.03, 0.5), style: WoodenCrate)")
            .unwrap();
    let mut yard = Yard::empty();
    let it = yard.stand(&board);
    yard.light(it);
    assert_eq!(yard.run(120.0), 1);
    assert_eq!(yard.bodies(), 0);
}

/// It has not burnt long enough to crack.
#[test]
fn a_burning_crate_goes_out_in_a_pond_and_burns_up_if_it_is_lit_when_it_is_dry() {
    let (mut yard, it) = Yard::with_a_crate_in_the_pond(3.0);
    yard.light(it);
    yard.run(5.0);
    assert!(yard.is_alight(it));
    yard.carry(Vector3::y() * -4.0);
    yard.run(2.0);
    assert_eq!((yard.fires(), yard.bodies()), (0, 1));

    yard.carry(Vector3::y() * 4.0);
    yard.light(it);
    yard.run(2.0);
    assert_eq!(yard.fires(), 0, "it is wet");
    yard.run(30.0);
    yard.light(it);
    yard.run(120.0);
    assert_eq!(yard.bodies(), 0);
}

#[test]
fn a_crate_afloat_burns_above_the_water_and_not_below() {
    let (mut yard, it) = Yard::with_a_crate_in_the_pond(0.0);
    yard.light(it);
    yard.run(2.0);
    {
        let fires = yard.world.read_storage::<Burning>();
        let lowest = |points: Vec<f32>| points.into_iter().fold(f32::MAX, f32::min);
        let fire = fires.get(it).expect("its top is dry");
        let alight = fire.flames().map(|(point, _)| point.position.y).collect();
        assert!(lowest(alight) >= 0.0);
        let all = fire.points().iter().map(|point| point.position.y).collect();
        assert!(lowest(all) < -0.9 * HALF);
    }
    yard.run(120.0);
    assert_eq!(yard.fires(), 0);
    assert!(yard.bodies() > 0, "what was under water is left");
}

#[test]
fn a_blast_lights_nothing_that_is_under_water() {
    let (mut yard, it) = Yard::with_a_crate_in_the_pond(-2.0 * HALF);
    yard.light(it);
    yard.run(1.0);
    assert_eq!((yard.fires(), yard.bodies()), (0, 1));
}

/// Else a second blast would find it dry.
#[test]
fn what_is_too_wet_for_a_blast_to_light_stays_wet() {
    let (mut yard, it) = Yard::with_a_crate_in_the_pond(-2.0 * HALF);
    yard.light(it);
    yard.frame();
    let kindlings = yard.world.read_storage::<Kindling>();
    let kindling = kindlings.get(it).expect("it has been looked at");
    assert!((0..kindling.points().len()).all(|i| kindling.warmth(i).is_wet()));
}
