//! A world whose triangles are a static body's surface, or terrain.

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, UnitQuaternion};

use super::super::triangle_twin::{AsTerrain, Mesh};
use crate::collision::convex_hull::cube_hull;
use crate::collision::{MeshPatch, AABB};
use crate::debug::DebugLines;
use crate::physics::bench_harness::geometry::{EmptyGeometry, FlatQuadGeometry};
use crate::physics::{
    ColliderDesc, ColliderHandle, PhysicsConfig, PhysicsWorld, RigidBodyDesc, RigidBodyHandle,
    SequentialStepper, StaticGeometry, Stepper,
};

pub const FRAME_DT: f32 = 1.0 / 60.0;

/// Two terrains served as one.
pub struct Together(Box<dyn StaticGeometry>, Box<dyn StaticGeometry>);

impl StaticGeometry for Together {
    fn query_region(&self, aabb: &AABB) -> MeshPatch {
        let mut patch = self.0.query_region(aabb);
        let base = patch.triangles.len() as u32;
        patch.triangles.extend(
            self.1
                .query_region(aabb)
                .triangles
                .into_iter()
                .map(|mut t| {
                    t.neighbors = t.neighbors.map(|n| n.map(|n| n + base));
                    t
                }),
        );
        patch
    }
}

/// How the triangles are met: as a static body's surface, or as terrain.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Served {
    Body,
    Terrain,
}

/// A world with a mesh served one way or the other, over `ground`.
pub struct Scene {
    pub world: PhysicsWorld,
    pub stepper: SequentialStepper,
    pub terrain: Box<dyn StaticGeometry>,
    pub debug: DebugLines,
    /// The static body carrying the surface, when it is served as one.
    pub holder: Option<(RigidBodyHandle, ColliderHandle)>,
}

impl Scene {
    pub fn new(
        mesh: &Mesh,
        pose: Isometry3<f32>,
        served: Served,
        ground: Option<FlatQuadGeometry>,
        configure: impl FnOnce(&mut PhysicsConfig),
    ) -> Self {
        let mut config = PhysicsConfig::default();
        configure(&mut config);
        let mut world = PhysicsWorld::new(config);
        let (terrain, holder): (Box<dyn StaticGeometry>, _) = match served {
            Served::Body => {
                let surface = mesh.surface();
                let bounds = *surface.bounds();
                // A sheet has no thickness; its hull is given some.
                let half = bounds.half_extents().map(|h| h.max(0.1));
                let hull = cube_hull(half).translated(bounds.center().coords);
                let body = world.create_body(
                    RigidBodyDesc::static_body()
                        .position(Point3::from(pose.translation.vector))
                        .rotation(pose.rotation),
                );
                let collider = world
                    .attach_collider(
                        body,
                        ColliderDesc::surface(Arc::new(surface), Arc::new(hull), 2500.0)
                            .friction(0.6),
                    )
                    .expect("the holder exists");
                let terrain: Box<dyn StaticGeometry> = match ground {
                    Some(ground) => Box::new(ground),
                    None => Box::new(EmptyGeometry),
                };
                (terrain, Some((body, collider)))
            }
            Served::Terrain => {
                let mesh = AsTerrain {
                    surface: mesh.surface(),
                    pose,
                };
                let terrain: Box<dyn StaticGeometry> = match ground {
                    Some(ground) => Box::new(Together(Box::new(ground), Box::new(mesh))),
                    None => Box::new(mesh),
                };
                (terrain, None)
            }
        };
        Self {
            world,
            stepper: SequentialStepper::new(1.0 / 240.0, 12),
            terrain,
            debug: DebugLines::default(),
            holder,
        }
    }

    pub fn drop(&mut self, collider: ColliderDesc, at: Point3<f32>) -> RigidBodyHandle {
        let body = self.world.create_body(
            RigidBodyDesc::dynamic()
                .position(at)
                .rotation(UnitQuaternion::from_euler_angles(0.05, 0.3, -0.04)),
        );
        self.world.attach_collider(body, collider.friction(0.6));
        self.world.wake_body(body);
        body
    }

    pub fn step(&mut self) {
        self.stepper.step(
            &mut self.world,
            FRAME_DT,
            self.terrain.as_ref(),
            &[],
            &[],
            &mut self.debug,
        );
    }

    /// This frame's deepest contact on `body`, and whether it has one from
    /// terrain and one from another body.
    pub fn contacts_on(&self, body: RigidBodyHandle) -> (f32, bool, bool) {
        self.world
            .contact_events()
            .iter()
            .filter(|c| c.body_b == body || c.body_a == Some(body))
            .fold((0.0f32, false, false), |(deepest, terrain, other), c| {
                (
                    deepest.max(c.depth),
                    terrain || c.body_a.is_none(),
                    other || c.body_a.is_some(),
                )
            })
    }
}
