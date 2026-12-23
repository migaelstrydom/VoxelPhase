//! The four things a player will try on a big rock
//! (`docs/COLLIDER_FIT_OPTIONS.md`, "The four to get right"): chipping at it,
//! blasting its legs away, blasting a limb off at its neck, and blasting the
//! ground from under it.

use std::collections::HashMap;

use nalgebra::{Point3, Vector3};
use specs::WorldExt;

use super::yard::Yard;
use crate::glass::GlassBubbles;
use crate::physics::{ColliderHandle, RigidBody, RigidBodyHandle};
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;

/// How far a piece may go in one frame, m: 24 m/s, faster than any grenade
/// sends stone.
const LEAP: f32 = 0.4;
/// How far from a grenade it may still break a piece off, m: its blast
/// reaches 5.
const REACH: f32 = 5.0;
/// The most grenades it may take to bring down what rubble props up.
const MOST_AT_RUBBLE: usize = 12;

/// Watches a yard frame by frame for what no player should see.
struct Watch {
    yard: Yard,
    /// Where each collider was last frame.
    places: HashMap<ColliderHandle, Point3<f32>>,
}

impl Watch {
    fn over(yard: Yard) -> Self {
        let places = yard.places().into_iter().collect();
        Self { yard, places }
    }

    /// Nothing is held up by nothing, and nothing has leapt since the last
    /// look.
    fn look(&mut self) {
        let (_, hanging) = self.yard.held_bodies();
        assert_eq!(hanging, 0, "stone hangs in the air");
        let now = self.yard.places();
        for (collider, at) in &now {
            let moved = self
                .places
                .get(collider)
                .map_or(0.0, |was| (at - was).norm());
            assert!(moved < LEAP, "a piece leapt {moved} m to {at:?}");
        }
        self.places = now.into_iter().collect();
    }

    fn blast(&mut self, at: Point3<f32>) {
        self.yard.blast(at);
        self.look();
    }

    fn run(&mut self, seconds: f32) {
        for _ in 0..(seconds * 60.0).round() as usize {
            self.yard.frame();
            self.look();
        }
    }

    /// The bodies that move.
    fn loose(&self) -> Vec<RigidBodyHandle> {
        let mut bodies = self.yard.bodies();
        bodies.retain(|body| self.yard.read(*body, RigidBody::is_dynamic));
        bodies
    }
}

/// Where a grenade thrown at the rock from the side `from` faces, `height`
/// up, lands: just off the first stone it meets.
fn landing(yard: &Yard, from: Vector3<f32>, height: f32) -> Option<Point3<f32>> {
    let physics = yard.world.read_resource::<PhysicsResource>();
    let start = Point3::new(0.0, height, 0.0) + from * 10.0;
    let hit = physics.world.raycast_excluding(start, -from, 10.0, &[]);
    hit.map(|hit| hit.point + from * 0.1)
}

/// Grenade after grenade at one side of a big dome: each takes some stone
/// from near where it lands and no great share of the rock, what is left
/// stands where it did, and nothing hangs or leaps.
#[test]
fn chipping_takes_a_bite_at_a_time_and_the_rock_stands() {
    let rock =
        "Outcrop(pos: (0.0, 0.0), form: Dome(holes: 3, notches: 1), scale: 2.0, seed: Some(7))";
    let mut watch = Watch::over(Yard::with(rock));
    watch.run(0.1);
    let (whole, start) = (watch.yard.standing(), watch.yard.body_at());
    let mut bites = Vec::new();
    for _ in 0..5 {
        // Four grenades may open a hole clear through the wall they were
        // aimed at; the next goes to the stone beside it.
        let at = [0.0f32, 0.4, -0.4, 0.8, -0.8]
            .iter()
            .map(|bearing| Vector3::new(bearing.cos(), 0.0, bearing.sin()))
            .find_map(|from| landing(&watch.yard, from, 1.0))
            .expect("there is stone left there");
        let (stood, was_loose) = (watch.yard.standing(), watch.loose());
        watch.blast(at);
        for body in watch.loose() {
            let away = (watch.yard.mass_centre(body).1 - at).norm();
            let is_new = !was_loose.contains(&body);
            assert!(!is_new || away < REACH, "it broke stone {away} m off");
        }
        watch.run(1.5);
        bites.push((stood - watch.yard.standing()) / whole);
    }
    assert!(bites[0] > 0.02, "a grenade against it took {bites:?}");
    assert!(bites.iter().all(|bite| *bite < 0.3), "bites of {bites:?}");
    assert!(watch.yard.stands(), "it fell with its ground there");
    assert_eq!(watch.yard.body_at(), start, "what is left moved");
}

/// The legs a dome stands on between its notches, each as the points its
/// footings need ground at.
fn legs(yard: &Yard) -> Vec<Vec<Point3<f32>>> {
    let azimuth = |at: &Point3<f32>| at.z.atan2(at.x);
    let notches: Vec<f32> = {
        let physics = yard.world.read_resource::<PhysicsResource>();
        let glass = yard.world.read_storage::<GlassBubbles>();
        let rigid = physics.world.body(yard.body()).expect("it is there");
        let mut notches: Vec<f32> = glass
            .get(yard.rock)
            .expect("its notches are glazed")
            .bubbles
            .iter()
            .filter_map(|bubble| physics.world.collider(bubble.collider))
            .map(|c| c.world_transform(rigid.position(), rigid.rotation()))
            .map(|pose| Point3::from(pose.translation.vector))
            .filter(|at| at.y < 0.6)
            .map(|at| azimuth(&at))
            .collect();
        notches.sort_by(f32::total_cmp);
        notches
    };
    let mut legs = vec![Vec::new(); notches.len()];
    for point in yard.footing_points() {
        let past = notches.iter().filter(|n| **n < azimuth(&point)).count();
        legs[past % notches.len()].push(point);
    }
    legs
}

/// A dome with three notches through its wall stands on three legs. It
/// stands on two of them, and is let go of when the second goes, though the
/// third still has its ground. Its own rubble may prop it up where it stood:
/// grenades at that bring it down.
#[test]
fn a_rock_with_one_leg_left_of_three_comes_down_off_its_rubble() {
    let rock =
        "Outcrop(pos: (0.0, 0.0), form: Dome(holes: 1, notches: 3), scale: 2.0, seed: Some(7))";
    let mut watch = Watch::over(Yard::with(rock));
    watch.run(0.1);
    let legs = legs(&watch.yard);
    assert_eq!(legs.len(), 3);
    assert!(legs.iter().all(|leg| !leg.is_empty()), "{legs:?}");

    blast_away(&mut watch, &legs[0]);
    watch.run(2.0);
    assert!(watch.yard.stands(), "it fell off two legs");
    blast_away(&mut watch, &legs[1]);
    let left = watch.yard.footing_points();
    assert!(
        left.iter().any(|point| legs[2].contains(point)),
        "no leg left"
    );
    watch.run(2.0);
    assert!(!watch.yard.stands(), "it stands on one leg of three");

    let lean = |yard: &Yard| {
        let up = yard.read(yard.body(), |rigid| rigid.rotation() * Vector3::y());
        up.y.clamp(-1.0, 1.0).acos().to_degrees()
    };
    for at in [&legs[0], &legs[1]]
        .into_iter()
        .flatten()
        .take(MOST_AT_RUBBLE)
    {
        if lean(&watch.yard) < 20.0 {
            watch.blast(at + Vector3::y() * 0.3);
            watch.run(1.0);
        }
    }
    let lean = lean(&watch.yard);
    assert!(lean > 20.0, "its rubble gone, it leans {lean} degrees");
}

/// Grenades at the outside of a leg, until no footing of it is left.
fn blast_away(watch: &mut Watch, leg: &[Point3<f32>]) {
    for _ in 0..12 {
        let footings = watch.yard.footing_points();
        let Some(point) = footings.iter().find(|point| leg.contains(point)) else {
            return;
        };
        let at = point + Vector3::new(point.x, 0.0, point.z).normalize() * 0.4;
        let ground = {
            let terrain = watch.yard.world.read_resource::<TerrainWorld>();
            terrain.mesh_surface_height_at(at.x, at.z)
        };
        watch.blast(Point3::new(at.x, ground.unwrap_or(at.y), at.z));
        watch.run(0.3);
    }
    panic!("a dozen grenades do not take the leg");
}

/// A grenade at the foot of a spire breaks it off at its neck. It comes away
/// as one body, falls, and lies in one piece; the rock it stood on stands.
#[test]
fn a_spire_blasted_off_at_its_neck_comes_down_whole() {
    let rock = "Outcrop(pos: (0.0, 0.0), form: Spires(spikes: 5), scale: 1.2, seed: Some(2))";
    let mut watch = Watch::over(Yard::with(rock));
    watch.run(0.1);
    let spire = watch.yard.limbs().remove(0);
    let start = watch.yard.body_at();
    watch.blast(spire.neck + Vector3::x() * 1.5);
    let of_spire = |watch: &Watch| {
        let mut bodies = watch.loose();
        bodies.retain(|body| {
            let colliders = watch.yard.read(*body, |rigid| rigid.colliders().to_vec());
            colliders.iter().any(|c| spire.colliders.contains(c))
        });
        bodies
    };
    let off = of_spire(&watch);
    assert_eq!(off.len(), 1, "it did not come off in one");
    let high = watch.yard.mass_centre(off[0]).1.y;
    watch.run(4.0);
    assert_eq!(of_spire(&watch), off, "it broke up as it landed");
    let (mass, at) = watch.yard.mass_centre(off[0]);
    assert!(mass > 0.99 * spire.mass, "{mass} kg of {}", spire.mass);
    assert!(high - at.y > 1.0, "it fell {} m", high - at.y);
    assert!(watch.yard.stands(), "the rock fell with it");
    assert_eq!(watch.yard.body_at(), start, "the rock moved");
}

/// The ground blown from under one side of a rock, grenade after grenade: it
/// creaks, then goes over into the hole as one body, that way, and is still
/// nearly all of it in one piece when it has landed.
#[test]
fn a_rock_with_the_ground_blasted_from_under_it_falls_as_one() {
    let rock = "Outcrop(pos: (0.0, 0.0), form: Spires(spikes: 5), scale: 1.2, seed: Some(2))";
    let mut watch = Watch::over(Yard::with(rock));
    watch.run(0.1);
    let mut thrown = 0;
    let mut creaked = false;
    let mut stood = watch.yard.mass_centre(watch.yard.body());
    while watch.yard.stands() {
        let points = watch.yard.footing_points();
        let outermost = points.iter().max_by(|a, b| a.x.total_cmp(&b.x));
        let beside = outermost.expect("it stands on something") + Vector3::new(0.8, 0.0, 0.0);
        assert!(thrown < 24, "it stands through two dozen grenades");
        thrown += 1;
        watch.blast(beside);
        // Time for it to creak through and go.
        for _ in 0..72 {
            if watch.yard.stands() {
                stood = watch.yard.mass_centre(watch.yard.body());
                creaked |= watch.yard.is_creaking();
                watch.run(1.0 / 60.0);
            }
        }
    }
    assert!(creaked, "it gave no warning");
    let (let_go, from) = stood;
    let mut highest = f32::MIN;
    for _ in 0..240 {
        watch.run(1.0 / 60.0);
        highest = highest.max(watch.yard.mass_centre(watch.yard.body()).1.y);
    }
    let (landed, to) = watch.yard.mass_centre(watch.yard.body());
    assert!(
        landed > 0.9 * let_go,
        "{landed} kg of {let_go} in one piece"
    );
    // A tile that tips out from under the crater's wall is found deeper in the
    // ground above it, and lifts the rock by centimetres (`COLLIDER_FIT.md`,
    // "Let go in the ground").
    assert!(highest - from.y < 0.1, "it rose {} m", highest - from.y);
    assert!(from.y - to.y > 0.2, "it fell {} m", from.y - to.y);
}
