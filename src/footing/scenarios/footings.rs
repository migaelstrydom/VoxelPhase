//! Rocks on real ground that goes from under them, stepped for seconds:
//! what they still stand on, when they fall and which way, and that a tile
//! in the ground stays in it.

use std::cell::Cell;
use std::sync::Arc;

use nalgebra::{Point3, Vector3};
use specs::{Join, WorldExt};

use super::yard::Yard;
use crate::collision::ConvexShape;
use crate::explosion::Explosion;
use crate::fracture::{replace_part, CompoundFracture, CutPiece, PartGraph, PartId};
use crate::model::{Look, PartLooks};
use crate::particles::ParticleEmitter;
use crate::physics::{ColliderDesc, ColliderHandle, PhysicsImpulseQueue, RigidBody};
use crate::systems::PhysicsResource;

#[test]
fn a_rock_stands_on_when_one_footing_of_several_goes() {
    let mut yard = Yard::dome();
    yard.frame();
    let (footings, at) = (yard.footings(), yard.centre());
    assert!(footings > 5, "{footings} footings");
    let first = Cell::new(true);
    assert_eq!(yard.dig(|_| first.replace(false)), 1);
    yard.run(2.0);
    assert!(yard.stands(), "it fell for one footing of {footings}");
    assert!(yard.footings() < footings, "it lost none");
    assert!((yard.centre() - at).norm() < 1.0e-3, "it moved");
}

#[test]
fn a_rock_undermined_on_one_side_creaks_and_falls_that_way() {
    let mut yard = Yard::dome();
    yard.frame();
    let at = yard.centre();
    yard.dig(|point| point.x > -0.8);
    yard.frame();
    assert!(yard.footings() > 0, "nothing holds it");
    assert!(yard.stands(), "it gave no warning");
    let dusty = yard.world.read_storage::<ParticleEmitter>().join().count();
    assert!(dusty > 0, "no dust");

    let mut creaked = 0;
    while yard.stands() {
        yard.frame();
        creaked += 1;
        assert!(creaked < 90, "it hangs over the hole");
    }
    assert!(creaked > 50, "it fell after {creaked} frames");
    let (mut up, mut highest) = (f32::MIN, f32::MIN);
    for _ in 0..90 {
        yard.frame();
        up = up.max(yard.read(yard.body(), |rigid| rigid.linear_velocity().y));
        highest = highest.max(yard.centre().y);
    }
    let rose = highest - at.y;
    assert!(rose < 0.03, "the ground it stood in threw it up {rose} m");
    let moved = yard.centre() - at;
    assert!(moved.x > 0.1 && moved.y < -0.1, "it went {moved:?}");
    assert!(moved.x > 2.0 * moved.z.abs(), "it went {moved:?}");
    let leaned = yard.read(yard.body(), RigidBody::rotation) * Vector3::y();
    assert!(leaned.x > 0.2, "its top leans {leaned:?}");
    assert!(up < 0.5, "it was thrown up at {up} m/s");
}

#[test]
fn a_rock_with_no_ground_left_falls_at_once() {
    let mut yard = Yard::dome();
    yard.frame();
    yard.dig(|_| true);
    yard.frame();
    assert!(!yard.stands(), "it hangs over the hole");
    assert_eq!(yard.footings(), 0);
}

/// Let go of while its ground is there, what is planted in it stands where
/// it did.
#[test]
fn what_is_let_go_with_its_ground_whole_stays_in_it() {
    for planted in ["Menhir(pos: (0.0, 0.0))", "FencePost(pos: (0.0, 0.0))"] {
        let mut yard = Yard::with(planted);
        yard.frame();
        let at = yard.centre();
        yard.let_go();
        yard.run(2.0);
        let moved = (yard.centre() - at).norm();
        assert!(moved < 0.02, "{planted} moved {moved} m");
    }
}

/// Cut up after it is let go of, what stands in the ground stands there
/// still: its pieces are not pushed out.
#[test]
fn what_is_cut_up_in_the_ground_stays_in_it() {
    let mut yard = Yard::with("Menhir(pos: (0.0, 0.0))");
    yard.frame();
    yard.let_go();
    yard.run(0.2);
    let at = yard.centre();
    let body = yard.body();
    {
        let mut physics = yard.world.write_resource::<PhysicsResource>();
        let whole = physics.world.body(body).unwrap().colliders()[0];
        let mut graph = PartGraph::default();
        let part = graph.add_part([whole]);
        let collider = physics.world.collider(whole).unwrap();
        let ConvexShape::Hull { hull } = collider.shape().solid() else {
            panic!("a menhir is a hull");
        };
        let mut same = ColliderDesc::convex_hull(hull.clone()).density(2600.0);
        same.offset = *collider.offset();
        let piece = CutPiece {
            collider: same,
            look: Arc::new(Look::default()),
            texture_at: Vector3::zeros(),
            centre: Point3::origin(),
            inherits: true,
        };
        let mut fracture = CompoundFracture::new(graph);
        let looks = &mut PartLooks::default();
        let made = replace_part(&mut physics, &mut fracture, looks, body, part, vec![piece]);
        assert_eq!(made.expect("the menhir is cut").len(), 1);
    }
    yard.run(1.0);
    let moved = (yard.centre() - at).norm();
    assert!(moved < 0.02, "it moved {moved} m");
}

/// With its ground gone, what was planted in it goes down into the hole, and
/// does not come up first.
#[test]
fn what_is_planted_in_the_ground_falls_with_it() {
    for planted in [
        "Menhir(pos: (0.0, 0.0))",
        "FencePost(pos: (0.0, 0.0))",
        "Tree(pos: (0.0, 0.0))",
    ] {
        let mut yard = Yard::with(planted);
        yard.frame();
        let at = yard.centre();
        yard.dig(|_| true);
        let mut highest = f32::MIN;
        for _ in 0..180 {
            yard.frame();
            highest = highest.max(yard.centre().y);
        }
        assert_eq!(yard.footings(), 0, "{planted} hangs over the hole");
        let (rose, fell) = (highest - at.y, at.y - yard.centre().y);
        assert!(rose < 0.02, "{planted} rose {rose} m");
        assert!(fell > 0.2, "{planted} fell {fell} m");
    }
}

/// Every tile in the ground with the stone round it blown away: each stands
/// where it did, as a stump, and none is squeezed up out of the ground.
#[test]
fn a_tile_in_the_ground_blasted_loose_does_not_rise() {
    let mut yard = Yard::dome();
    yard.frame();
    let in_ground: Vec<ColliderHandle> = {
        let mut fractures = yard.world.write_storage::<CompoundFracture>();
        let fracture = fractures.get_mut(yard.rock).unwrap();
        fracture.graph.break_bonds(|_| true);
        fracture.split_pending = true;
        let tied: Vec<PartId> = fracture.graph.ties().iter().map(|tie| tie.part).collect();
        fracture.graph.colliders_of(&tied)
    };
    assert!(in_ground.len() > 5, "{} tiles", in_ground.len());
    let before = yard.places();
    yard.run(1.0);
    let after = yard.places();
    for (handle, at) in before.iter().filter(|(c, _)| in_ground.contains(c)) {
        let now = after.iter().find(|(other, _)| other == handle);
        let (_, now) = now.expect("the tile is there");
        assert!(now.y - at.y < 0.01, "a tile at {at:?} rose to {now:?}");
    }
}

/// A grenade's shove against the foot of a dome, its ground left whole:
/// tiles there cleave, and every piece of one that is in the ground still
/// has a footing of its own.
#[test]
fn every_piece_of_a_cleaved_tile_in_the_ground_keeps_a_footing() {
    let mut yard = Yard::dome();
    yard.frame();
    let (tiles, held) = yard.in_ground();
    assert_eq!(held, tiles, "a tile in the ground has no footing");
    let shove = Explosion::new(Point3::new(2.0, 0.1, 0.0)).physics_impulse();
    yard.world
        .write_resource::<PhysicsImpulseQueue>()
        .push(shove);
    yard.frame();
    let (pieces, held) = yard.in_ground();
    assert!(pieces > tiles, "no tile in the ground cleaved");
    assert_eq!(held, pieces, "a piece in the ground has no footing");
}

/// Stumps struck until they come off their footings: whatever is still held
/// in place has a footing that holds it, and what has none is let go of.
#[test]
fn a_stump_struck_off_its_footing_does_not_hang() {
    let mut yard = Yard::dome();
    yard.frame();
    {
        let mut fractures = yard.world.write_storage::<CompoundFracture>();
        let fracture = fractures.get_mut(yard.rock).unwrap();
        fracture.graph.break_bonds(|_| true);
        fracture.split_pending = true;
    }
    yard.run(0.1);
    let (stumps, hanging) = yard.held_bodies();
    assert!(stumps.len() > 5, "{} stumps", stumps.len());
    assert_eq!(hanging, 0, "a stump has no footing");

    for stump in &stumps {
        let shove = Explosion::new(stump + Vector3::y() * 0.6).physics_impulse();
        yard.world
            .write_resource::<PhysicsImpulseQueue>()
            .push(shove);
        yard.frame();
    }
    let (_, hanging) = yard.held_bodies();
    assert_eq!(hanging, 0, "static, with nothing that holds them");
}
