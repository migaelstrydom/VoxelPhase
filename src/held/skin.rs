//! What a tile of a held solid collides as while it is held.

use std::sync::Arc;

use nalgebra::Point3;
use rayon::prelude::*;
use rustc_hash::FxHashSet;

use crate::collision::{ConvexHull, SurfaceId, TriangleSurface};
use crate::fit::{Division, TileId};
use crate::physics::ColliderDesc;

/// A tile's share of its solid's surface, with every tile there.
#[derive(Debug, Clone)]
pub struct Skin {
    pub(super) tile: TileId,
    /// Where the collider's own origin goes, in the division's frame: the
    /// surface is about this point.
    pub(super) origin: Point3<f32>,
    surface: Arc<TriangleSurface>,
}

impl Skin {
    /// The skins of `tiles` of `division`, each about the point given with
    /// it. Any other tile of the division is taken never to have been there,
    /// and theirs have walls towards it.
    pub fn all(division: &Division, tiles: &[(TileId, Point3<f32>)]) -> Vec<Self> {
        let there: FxHashSet<TileId> = tiles.iter().map(|(tile, _)| *tile).collect();
        let gone = |tile: TileId| !there.contains(&tile);
        tiles
            .par_iter()
            .map(|&(tile, origin)| Self {
                tile,
                origin,
                surface: Arc::new(division.surface(tile, gone, origin, SurfaceId::UNSPECIFIED)),
            })
            .collect()
    }

    /// It as a collider, to go at its origin on a static body: round `hull`,
    /// which the tile collides as from when it leaves.
    pub fn collider(&self, hull: Arc<ConvexHull>, density: f32) -> ColliderDesc {
        ColliderDesc::surface(self.surface.clone(), hull, density)
    }
}
