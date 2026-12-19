//! A block cut into tiles about a core, held, as its tiles leave it.

use std::sync::Arc;

use nalgebra::{Point3, Vector3};
use specs::{Builder, Entity, RunNow, World, WorldExt};

use super::{HeldTiles, HeldTilesSystem, Skin};
use crate::collision::convex_hull::cube_hull;
use crate::collision::hull_split::Plane;
use crate::collision::TriangleSurface;
use crate::components::RigidBodyComponent;
use crate::fit::{box_triangles, Division, SurfaceReducer, TileId, Tolerance};
use crate::fracture::{PieceSplit, PieceSplits};
use crate::physics::{
    BodyTraits, BodyType, ColliderHandle, ColliderShape, CollisionFilter, RigidBodyDesc,
    RigidBodyHandle,
};
use crate::systems::PhysicsResource;

/// A block 2 m across with a slab cut off each of its faces in turn: east,
/// west, top, bottom, south, north, and the core they leave, which is none
/// of the block's skin.
struct Block {
    world: World,
    entity: Entity,
    body: RigidBodyHandle,
    /// Each tile's collider, in the order above.
    tiles: Vec<ColliderHandle>,
}

const EAST: usize = 0;
const WEST: usize = 1;
const CORE: usize = 6;

fn block() -> Block {
    let half = Vector3::repeat(1.0);
    let triangles = box_triangles(Point3::from(-half), Point3::from(half));
    let reduced = SurfaceReducer::new(Tolerance::HELD).reduce(&triangles);
    let mut division = Division::of(&reduced).expect("a box is closed");
    let mut tiles: Vec<TileId> = Vec::new();
    for axis in [Vector3::x(), Vector3::y(), Vector3::z()] {
        for out in [axis, -axis] {
            let cut = Plane {
                normal: out,
                offset: 0.5,
            };
            let slab = division.cut_off(Division::WHOLE, &cut, |_| true);
            tiles.push(slab.expect("the cut closes").expect("a slab is cut off"));
        }
    }
    tiles.push(Division::WHOLE);
    let about: Vec<_> = tiles.iter().map(|&tile| (tile, Point3::origin())).collect();
    let skins = Skin::all(&division, &about);

    let mut physics = PhysicsResource::default();
    let body = physics.world.create_body(RigidBodyDesc::static_body());
    let hull = Arc::new(cube_hull(half));
    let colliders: Vec<ColliderHandle> = skins
        .iter()
        .map(|skin| {
            let collider = skin.collider(hull.clone(), 1000.0);
            physics.world.attach_collider(body, collider).unwrap()
        })
        .collect();
    let held = HeldTiles::new(
        Arc::new(division),
        skins.iter().zip(colliders.iter().copied()),
    );

    let mut world = World::new();
    world.register::<HeldTiles>();
    world.register::<RigidBodyComponent>();
    world.insert(PieceSplits::default());
    world.insert(physics);
    let entity = world
        .create_entity()
        .with(RigidBodyComponent(body))
        .with(held)
        .build();
    Block {
        world,
        entity,
        body,
        tiles: colliders,
    }
}

impl Block {
    /// What `tile` is touched as.
    fn skin(&self, tile: usize) -> Arc<TriangleSurface> {
        let physics = self.world.read_resource::<PhysicsResource>();
        match physics.world.collider(self.tiles[tile]).unwrap().shape() {
            ColliderShape::Surface(surface) => surface.triangles().clone(),
            ColliderShape::Convex(_) => panic!("the tile is loose"),
        }
    }

    fn take(&mut self, tile: usize) {
        let mut physics = self.world.write_resource::<PhysicsResource>();
        physics.world.detach_collider(self.body, self.tiles[tile]);
    }

    /// Splits `tiles` off as a piece of `body_type`.
    fn split_off(&mut self, tiles: &[usize], body_type: BodyType) -> Entity {
        let colliders: Vec<_> = tiles.iter().map(|&tile| self.tiles[tile]).collect();
        let traits = BodyTraits {
            body_type,
            linear_damping: 0.0,
            angular_damping: 0.0,
            gravity_scale: 1.0,
            filter: CollisionFilter::default(),
            ignores_static: false,
        };
        let split = self
            .world
            .write_resource::<PhysicsResource>()
            .world
            .split_off(self.body, &colliders, &[], traits)
            .expect("the block splits");
        let piece = self
            .world
            .create_entity()
            .with(RigidBodyComponent(split.body))
            .build();
        let from = self.entity;
        self.world
            .write_resource::<PieceSplits>()
            .push(PieceSplit { from, piece });
        piece
    }

    fn run(&mut self) {
        HeldTilesSystem.run_now(&self.world);
        self.world.write_resource::<PieceSplits>().clear();
    }
}

#[test]
fn the_tiles_beside_one_that_has_gone_gain_their_walls_and_no_other_is_touched() {
    let mut block = block();
    let (core, west) = (block.skin(CORE), block.skin(WEST));
    assert!(core.is_empty(), "the core is none of the skin");

    block.take(EAST);
    block.run();

    assert!(!block.skin(CORE).is_empty(), "the core has no wall");
    assert!(
        Arc::ptr_eq(&west, &block.skin(WEST)),
        "the far slab was made again"
    );
}

#[test]
fn a_departure_is_answered_once() {
    let mut block = block();
    let whole = block.skin(CORE);
    block.run();
    assert!(Arc::ptr_eq(&whole, &block.skin(CORE)), "made again whole");
    block.take(EAST);
    block.run();
    let walled = block.skin(CORE);
    block.run();
    assert!(Arc::ptr_eq(&walled, &block.skin(CORE)));
}

#[test]
fn a_tile_on_another_static_piece_is_still_there_and_the_piece_is_walled_as_the_whole_is() {
    let mut block = block();
    let piece = block.split_off(&[CORE], BodyType::Static);
    block.run();
    assert!(block.skin(CORE).is_empty(), "walled with all there");
    assert!(block.world.read_storage::<HeldTiles>().contains(piece));

    block.take(EAST);
    block.run();
    assert!(!block.skin(CORE).is_empty());
}

#[test]
fn a_piece_let_go_has_left_and_keeps_no_tiling() {
    let mut block = block();
    let piece = block.split_off(&[EAST], BodyType::Dynamic);
    block.run();
    assert!(!block.skin(CORE).is_empty());
    let held = block.world.read_storage::<HeldTiles>();
    assert!(!held.contains(piece));
    assert!(held.contains(block.entity));
}
