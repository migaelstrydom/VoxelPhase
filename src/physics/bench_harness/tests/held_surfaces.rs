//! Triangle surfaces as the solid they are the skin of comes apart: only a
//! static body holds one, so a tile that is loosened, split off or let go
//! touches as its solid from then on, under the same handle and at the same
//! mass, and what rests on it or beside it wakes and settles.

use std::sync::Arc;

use nalgebra::{Point3, Vector3};

use crate::collision::convex_hull::cube_hull;
use crate::collision::{ConvexHull, SurfaceId, TriangleSurface};
use crate::debug::DebugLines;
use crate::physics::bench_harness::geometry::FlatQuadGeometry;
use crate::physics::{
    BodyTraits, BodyType, ColliderDesc, ColliderHandle, ColliderShape, CollisionFilter,
    PhysicsConfig, PhysicsWorld, RigidBodyDesc, RigidBodyHandle, SequentialStepper, Stepper,
};

const FRAME_DT: f32 = 1.0 / 60.0;

/// Half the side of a tile, m: three stand in a row along x.
const HALF: f32 = 0.5;

/// How high over the ground the tiles' middles stand, m.
const UP: f32 = 3.0;

/// How far a tile's solid stands in from the next tile, m.
const STOOD_IN: f32 = 0.0015;

/// How far a tile's solid stands over its triangles' top, m.
const PROUD: f32 = 0.01;

/// Half the side of the box set on the row, m.
const CARGO: f32 = 0.2;

/// How far off what holds it up a body set down on it rests, at most, m.
const ENGINE_FLOOR: f32 = 0.006;

/// The same of one that fell to it, which the engine may leave as far off as
/// its contacts reach.
const CONTACT_MARGIN: f32 = 0.02;

/// The triangles of a hull's faces.
fn skin(hull: &ConvexHull) -> Arc<TriangleSurface> {
    let corners: Vec<Point3<f32>> = hull.vertices.iter().map(|v| Point3::from(*v)).collect();
    let triangles: Vec<[u32; 3]> = hull
        .faces
        .iter()
        .flat_map(|face| {
            let corner = |k: usize| face.vertex_indices[k] as u32;
            (1..face.vertex_indices.len() - 1)
                .map(|k| [corner(0), corner(k), corner(k + 1)])
                .collect::<Vec<_>>()
        })
        .collect();
    Arc::new(TriangleSurface::new(
        &corners,
        &triangles,
        SurfaceId::UNSPECIFIED,
    ))
}

/// A static row of three tiles that each touch as a surface.
struct Row {
    world: PhysicsWorld,
    stepper: SequentialStepper,
    body: RigidBodyHandle,
    tiles: [ColliderHandle; 3],
}

impl Row {
    fn new() -> Self {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let body =
            world.create_body(RigidBodyDesc::static_body().position(Point3::new(0.0, UP, 0.0)));
        let solid = Vector3::new(HALF - STOOD_IN, HALF + PROUD, HALF);
        let tiles = [-1.0, 0.0, 1.0].map(|x| {
            let desc = ColliderDesc::surface(
                skin(&cube_hull(Vector3::repeat(HALF))),
                Arc::new(cube_hull(solid)),
                2500.0,
            );
            world
                .attach_collider(body, desc.offset_translation(Vector3::new(x, 0.0, 0.0)))
                .expect("the body exists")
        });
        Self {
            world,
            stepper: SequentialStepper::new(1.0 / 240.0, 12),
            body,
            tiles,
        }
    }

    /// The row with a box resting on it at `x`, asleep.
    fn carrying(x: f32) -> (Self, RigidBodyHandle) {
        let mut row = Self::new();
        let cargo = row
            .world
            .create_body(RigidBodyDesc::dynamic().position(Point3::new(
                x,
                UP + HALF + CARGO + 0.001,
                0.0,
            )));
        row.world
            .attach_collider(
                cargo,
                ColliderDesc::box_shape(Vector3::repeat(CARGO)).restitution(0.0),
            )
            .expect("the body exists");
        row.world.wake_body(cargo);
        row.step(120);
        assert!(row.world.is_sleeping(cargo), "it has come to rest");
        (row, cargo)
    }

    fn step(&mut self, frames: usize) {
        for _ in 0..frames {
            self.stepper.step(
                &mut self.world,
                FRAME_DT,
                &FlatQuadGeometry::new(20.0),
                &[],
                &[],
                &mut DebugLines::default(),
            );
        }
    }

    /// Steps `frames`, and the fastest `body` went in them, m/s.
    fn fastest(&mut self, body: RigidBodyHandle, frames: usize) -> f32 {
        (0..frames)
            .map(|_| {
                self.step(1);
                let body = self.world.body(body).expect("it exists");
                body.linear_velocity().norm()
            })
            .fold(0.0, f32::max)
    }

    fn at(&self, body: RigidBodyHandle) -> Point3<f32> {
        self.world.body(body).expect("it exists").position()
    }

    fn is_surface(&self, tile: usize) -> bool {
        let collider = self.world.collider(self.tiles[tile]).expect("it exists");
        matches!(collider.shape(), ColliderShape::Surface(_))
    }

    fn masses(&self) -> [f32; 3] {
        self.tiles
            .map(|tile| self.world.collider(tile).expect("it exists").mass())
    }

    /// Where each tile stands in the world.
    fn places(&self) -> [Point3<f32>; 3] {
        self.tiles.map(|tile| {
            let mut bodies = self.world.bodies().iter().map(|(_, body)| body);
            let owner = bodies
                .find(|body| body.colliders().contains(&tile))
                .expect("a body holds it");
            let collider = self.world.collider(tile).expect("it exists");
            collider.world_center(owner.position(), owner.rotation())
        })
    }
}

fn traits(body_type: BodyType) -> BodyTraits {
    BodyTraits {
        body_type,
        linear_damping: 0.0,
        angular_damping: 0.0,
        gravity_scale: 1.0,
        filter: CollisionFilter::DEFAULT,
        ignores_static: false,
    }
}

#[test]
fn what_rests_on_a_loosened_tile_wakes_and_settles_on_its_solid() {
    let (mut row, cargo) = Row::carrying(0.0);
    let (masses, places) = (row.masses(), row.places());
    let total = row.world.body(row.body).unwrap().mass();

    assert!(row.world.loosen_collider(row.body, row.tiles[1]));

    assert_eq!([0, 1, 2].map(|t| row.is_surface(t)), [true, false, true]);
    assert_eq!((row.masses(), row.places()), (masses, places));
    assert_eq!(row.world.body(row.body).unwrap().mass(), total);
    assert!(!row.world.is_sleeping(cargo), "it wakes");
    let fastest = row.fastest(cargo, 120);
    assert!(fastest < 0.2, "it is eased up, not thrown: {fastest} m/s");
    let up = row.at(cargo).y - (UP + HALF + CARGO);
    assert!(
        (up - PROUD).abs() < ENGINE_FLOOR,
        "it rests on the solid, {PROUD} m up: {up}"
    );
}

/// Awake, what rests on a tile has contacts cached with it, which are no
/// contacts of the solid.
#[test]
fn a_reshaped_collider_s_cached_contacts_are_dropped() {
    let (mut row, cargo) = Row::carrying(0.0);
    let [_, tile, _] = row.tiles;
    row.world.wake_body(cargo);
    row.step(1);
    assert!(row.world.has_cached_manifold(tile));
    let same = skin(&cube_hull(Vector3::repeat(HALF)));
    assert!(row.world.set_collider_surface(row.body, tile, same));
    assert!(!row.world.has_cached_manifold(tile));
    row.step(1);
    assert!(row.world.has_cached_manifold(tile));
    assert!(row.world.loosen_collider(row.body, tile));
    assert!(!row.world.has_cached_manifold(tile));
}

/// The box stands on the tile that stays, at the gap's edge.
#[test]
fn what_rests_beside_a_tile_that_leaves_wakes_and_stays_where_it_is() {
    let (mut row, cargo) = Row::carrying(0.25);
    let masses = row.masses();
    let wall = skin(&cube_hull(Vector3::repeat(HALF)));

    row.world
        .split_off(row.body, &[row.tiles[2]], &[], traits(BodyType::Dynamic))
        .expect("the tile comes away");
    row.step(120);
    assert!(row.world.is_sleeping(cargo), "its own tile held it");
    let rests_at = row.at(cargo);
    assert!(row
        .world
        .set_collider_surface(row.body, row.tiles[1], wall.clone()));

    assert_eq!([0, 1, 2].map(|t| row.is_surface(t)), [true, true, false]);
    assert_eq!(row.masses(), masses);
    assert!(!row.world.is_sleeping(cargo), "it wakes");
    let fastest = row.fastest(cargo, 60);
    assert!(fastest < 0.1, "{fastest} m/s");
    let moved = (row.at(cargo) - rests_at).norm();
    assert!(moved < 2e-3, "it stays where it was: {moved} m off");

    let [_, stayed, left] = row.tiles;
    assert!(!row.world.set_collider_surface(row.body, left, wall.clone()));
    row.world.loosen_collider(row.body, stayed);
    assert!(
        !row.world.set_collider_surface(row.body, stayed, wall),
        "once loosened it stays so"
    );
}

/// Nothing wakes a static body, so it is the collider's leaving that wakes
/// what it held up: cut away, as a struck tile is, or split off, when it
/// already touched as its solid.
#[test]
fn what_rests_on_a_tile_that_leaves_wakes_and_falls() {
    let (mut row, cargo) = Row::carrying(0.0);
    let rests_at = row.at(cargo);
    row.world.detach_collider(row.body, row.tiles[1]);
    assert!(!row.world.is_sleeping(cargo), "it hangs where the tile was");
    row.step(30);
    assert!(rests_at.y - row.at(cargo).y > 0.5);

    let (mut row, cargo) = Row::carrying(0.0);
    row.world.loosen_collider(row.body, row.tiles[1]);
    row.step(120);
    assert!(row.world.is_sleeping(cargo), "it has settled on the solid");
    let rests_at = row.at(cargo);
    row.world
        .split_off(row.body, &[row.tiles[1]], &[], traits(BodyType::Dynamic))
        .expect("the tile comes away");
    assert!(!row.world.is_sleeping(cargo), "it hangs where the tile was");
    row.step(30);
    assert!(rests_at.y - row.at(cargo).y > 0.5);
}

/// Taken from between two tiles that stay, with the triangles of their walls
/// a hairline away on either side.
#[test]
fn a_freed_tile_starts_at_rest_and_falls_out_from_between_its_neighbours() {
    let mut row = Row::new();
    let (masses, places) = (row.masses(), row.places());
    let freed = row
        .world
        .split_off(row.body, &[row.tiles[1]], &[], traits(BodyType::Dynamic))
        .expect("the tile comes away")
        .body;
    assert_eq!([0, 1, 2].map(|t| row.is_surface(t)), [true, false, true]);
    assert_eq!((row.masses(), row.places()), (masses, places));
    let piece = row.world.body(freed).unwrap();
    assert!(piece.is_dynamic());
    assert_eq!(piece.linear_velocity(), Vector3::zeros());
    assert!((piece.mass() - masses[1]).abs() < 1e-3 * masses[1]);

    let start = row.at(freed);
    for frame in 1..=30 {
        row.step(1);
        let velocity = row.world.body(freed).unwrap().linear_velocity();
        let aside = velocity.xz().norm();
        assert!(aside < 0.02, "frame {frame}: pushed aside at {aside} m/s");
        assert!(velocity.y <= 0.0, "frame {frame}: thrown up, {velocity:?}");
    }
    let fell = start.y - row.at(freed).y;
    assert!(fell > 1.0, "it fell {fell} m in half a second");
}

#[test]
fn a_piece_still_held_is_static_and_touches_as_it_did() {
    let (mut row, cargo) = Row::carrying(1.0);
    let (masses, places, rests_at) = (row.masses(), row.places(), row.at(cargo));
    let split = row
        .world
        .split_off(row.body, &[row.tiles[2]], &[], traits(BodyType::Static))
        .expect("a static body leaves a static piece");
    assert!(row.world.body(split.body).unwrap().is_static());
    assert!(row.world.body(row.body).unwrap().is_static());
    assert_eq!(split.kept_moved, Vector3::zeros());
    assert_eq!([0, 1, 2].map(|t| row.is_surface(t)), [true; 3]);
    assert_eq!((row.masses(), row.places()), (masses, places));

    row.world.wake_body(cargo);
    row.step(1);
    assert!(
        row.world
            .contact_events()
            .iter()
            .any(|event| event.body_a == Some(split.body)),
        "as its own body"
    );
    row.step(60);
    let moved = (row.at(cargo) - rests_at).norm();
    assert!(moved < 2e-3, "the piece holds up what it did: {moved} m");
}

#[test]
fn a_moving_body_leaves_no_static_piece_and_none_is_kinematic() {
    let mut row = Row::new();
    let tile = [row.tiles[0]];
    let body = row.body;
    let refused = |row: &mut Row, body_type| {
        assert!(row
            .world
            .split_off(body, &tile, &[], traits(body_type))
            .is_none());
        assert_eq!(row.world.body(body).unwrap().colliders().len(), 3);
    };
    refused(&mut row, BodyType::Kinematic);
    assert!(row.is_surface(0), "refused, nothing is loosened");
    row.world.set_body_type(body, BodyType::Dynamic);
    refused(&mut row, BodyType::Static);
}

#[test]
fn a_body_let_go_touches_as_its_solids_and_carries_what_rests_on_it_down() {
    let (mut row, cargo) = Row::carrying(0.0);
    let (masses, places) = (row.masses(), row.places());
    let total = row.world.body(row.body).unwrap().mass();

    row.world.set_body_type(row.body, BodyType::Dynamic);

    assert_eq!([0, 1, 2].map(|t| row.is_surface(t)), [false; 3]);
    assert_eq!((row.masses(), row.places()), (masses, places));
    let rigid = row.world.body(row.body).unwrap();
    assert!(rigid.is_dynamic() && rigid.mass() == total);
    assert!(!row.world.is_sleeping(cargo));
    let (from, cargo_from) = (row.at(row.body), row.at(cargo));
    row.step(30);
    assert!(row.at(row.body).y < from.y - 1.0, "it falls");
    assert!(row.at(cargo).y < cargo_from.y - 1.0, "and what it carried");

    row.step(120);
    let stands = row.at(row.body).y;
    assert!(
        (stands - HALF - PROUD).abs() < CONTACT_MARGIN,
        "it lands on its solids, its middle {stands} m up"
    );
}
