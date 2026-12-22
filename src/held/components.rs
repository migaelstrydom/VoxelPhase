//! The component that knows which collider is which tile of a held solid.

use std::sync::Arc;

use nalgebra::Point3;
use rustc_hash::FxHashSet;
use specs::{Component, DenseVecStorage};

use super::skin::Skin;
use crate::collision::SurfaceId;
use crate::fit::{Division, TileId};
use crate::physics::{ColliderHandle, ColliderShape, PhysicsWorld, RigidBodyHandle};

/// A tile of a held solid, as a collider.
#[derive(Debug, Clone, Copy)]
struct HeldTile {
    tile: TileId,
    collider: ColliderHandle,
    /// Where the collider's own origin is in the division's frame: its
    /// surface is asked for about this point.
    origin: Point3<f32>,
}

/// How a held solid is divided, and the collider each of its tiles is.
///
/// Every static piece of the solid has the whole list, its own tiles and
/// those on other pieces alike: a tile on another piece still held is still
/// there. Whether a tile has left is read from the world, where it collides
/// as a surface for as long as it is held.
#[derive(Component, Debug, Clone)]
#[storage(DenseVecStorage)]
pub struct HeldTiles {
    division: Arc<Division>,
    tiles: Arc<[HeldTile]>,
    /// The tiles, by their place in `tiles`, whose leaving is still to be
    /// answered with walls for their neighbours.
    watched: Vec<usize>,
}

impl HeldTiles {
    /// The tiles of `division` whose skins are `skins`, each on the collider
    /// given with it, all of them held.
    pub fn new<'a>(
        division: Arc<Division>,
        skins: impl IntoIterator<Item = (&'a Skin, ColliderHandle)>,
    ) -> Self {
        let tiles: Vec<HeldTile> = skins
            .into_iter()
            .map(|(skin, collider)| HeldTile {
                tile: skin.tile,
                collider,
                origin: skin.origin,
            })
            .collect();
        Self {
            division,
            watched: (0..tiles.len()).collect(),
            tiles: tiles.into(),
        }
    }

    /// For a body that has only `colliders` of the tiles, and is spawned
    /// apart from the bodies with the rest: watches only the tiles beside
    /// those, the others being nothing to it.
    pub fn on_body_of(&self, colliders: &[ColliderHandle]) -> Self {
        let own = self
            .tiles
            .iter()
            .filter(|t| colliders.contains(&t.collider));
        let beside: FxHashSet<TileId> = own
            .flat_map(|own| self.division.neighbours(own.tile))
            .collect();
        let watched = self.watched.iter().copied();
        Self {
            watched: watched
                .filter(|&place| beside.contains(&self.tiles[place].tile))
                .collect(),
            ..self.clone()
        }
    }

    /// Whether `other` is on another piece, or the same one, of this solid.
    pub fn is_of_one_solid_with(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.tiles, &other.tiles)
    }

    /// Gives the tiles on `body` that stand next to one that has left since
    /// this was last asked the walls they have towards it.
    pub fn wall_up(&mut self, world: &mut PhysicsWorld, body: RigidBodyHandle) {
        let mut beside: Vec<TileId> = Vec::new();
        self.watched.retain(|&place| {
            let held = self.tiles[place];
            let there = is_held(world, held.collider);
            if !there {
                beside.extend(self.division.neighbours(held.tile));
            }
            there
        });
        if beside.is_empty() {
            return;
        }
        beside.sort_unstable();
        beside.dedup();
        let there: FxHashSet<TileId> = self
            .tiles
            .iter()
            .filter(|held| is_held(world, held.collider))
            .map(|held| held.tile)
            .collect();
        let on_body: Vec<HeldTile> = {
            let Some(body) = world.body(body) else {
                return;
            };
            let has_lost_a_neighbour = |held: &&HeldTile| {
                beside.binary_search(&held.tile).is_ok()
                    && there.contains(&held.tile)
                    && body.colliders().contains(&held.collider)
            };
            self.tiles
                .iter()
                .filter(has_lost_a_neighbour)
                .copied()
                .collect()
        };
        for held in on_body {
            let surface = self.division.surface(
                held.tile,
                |tile| !there.contains(&tile),
                held.origin,
                SurfaceId::UNSPECIFIED,
            );
            world.set_collider_surface(body, held.collider, Arc::new(surface));
        }
    }
}

/// Whether the tile that is `collider` is still held: once it has left it
/// collides as its solid, or is gone.
fn is_held(world: &PhysicsWorld, collider: ColliderHandle) -> bool {
    world
        .collider(collider)
        .is_some_and(|collider| matches!(collider.shape(), ColliderShape::Surface(_)))
}
