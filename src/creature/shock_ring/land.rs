//! What a shock runs along: the ground and what is fast to it.

use nalgebra::{Point3, Vector3};

use crate::physics::{
    CastObstacles, CollisionFilter, Layers, PhysicsWorld, SphereCast, SphereCastHit,
    StaticGeometry, SweptSurface,
};
use crate::terrain::VoxelMaterial;
use crate::water::WaterQuery;

/// The width of what feels for the ground, m: it does not fall through a
/// crack.
const FEELER: f32 = 0.1;

/// Water shallower than this, m, is a film the shock runs through.
const FILM: f32 = 0.1;

/// The ground as a shock finds it: what moves is no part of it.
pub(in crate::creature) struct Land<'a> {
    pub world: &'a PhysicsWorld,
    pub scenery: &'a dyn StaticGeometry,
    pub water: Option<WaterQuery<'a>>,
}

/// The ground at a place.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Footing {
    pub height: f32,
    /// Whether grass grows on it.
    pub turf: bool,
}

impl Land<'_> {
    /// The ground at most `below` m under `from`.
    pub(super) fn under(&self, from: Point3<f32>, below: f32) -> Option<Footing> {
        self.cast(from, -Vector3::y(), below).map(|hit| Footing {
            height: hit.point.y,
            turf: matches!(
                hit.surface,
                SweptSurface::Static(id)
                    if VoxelMaterial::from_surface_id(id) == Some(VoxelMaterial::Grass)
            ),
        })
    }

    /// How far along the way from `from` to `to` the ground stands in it, m.
    pub(super) fn between(&self, from: Point3<f32>, to: Point3<f32>) -> Option<f32> {
        let way = to - from;
        let length = way.norm();
        self.cast(from, way / length, length)
            .map(|hit| hit.distance)
    }

    /// Whether water stands on the ground at `at`.
    pub(super) fn is_wet(&self, at: Point3<f32>) -> bool {
        self.water
            .and_then(|water| water.sample(at))
            .is_some_and(|water| water.surface - water.floor > FILM)
    }

    fn cast(
        &self,
        origin: Point3<f32>,
        direction: Vector3<f32>,
        length: f32,
    ) -> Option<SphereCastHit> {
        self.world.cast_sphere(
            self.scenery,
            &SphereCast {
                origin,
                direction,
                length,
                radius: FEELER,
                exclude: &[],
                solid_bodies: false,
                obstacles: CastObstacles::Scenery,
                filter: CollisionFilter::seeing(Layers::ALL),
            },
        )
    }
}
