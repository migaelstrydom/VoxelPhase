//! Moving shapes along a straight line until they first touch something,
//! without simulating anything.
//!
//! ```text
//!   movers' colliders ─┐
//!   or one cast shape ─┴─translate along `travel`──▶ first contact
//!                              │                      ▲
//!                              ├── other bodies ──────┤ (per pair; a triangle
//!                              │                      │  surface as terrain is)
//!                              └── static geometry ───┘ (front faces only)
//! ```
//!
//! The movers keep their orientation and travel as one rigid group, so a
//! structure of many bodies is swept as the structure: it stops where its
//! first part touches, and every part moves by the same distance. Nothing in
//! the world is changed; the caller decides what to do with the answer.
//!
//! The bodies it tests are those whose bounds meet the sweep's, found by the
//! world's collider index (`collider_bounds.rs`) rather than by testing every
//! collider: a scene query may be cast every frame (the camera's, for one),
//! and a level holds hundreds of bodies.
//!
//! A sphere that arrives on an edge or a corner touches it with a rounded
//! normal, leaning between the faces that meet there. The hit also names the
//! face it arrived on (`face_normal`): of the faces touched first, the one
//! most squarely in the sphere's way.

use nalgebra::{Point3, Vector3};

use crate::collision::shape_view::ShapeView;
use crate::collision::{ConvexShape, SurfaceId, AABB};

use super::collider_view::ColliderView;
use super::collision_filter::{CollisionFilter, Layers};
use super::handle::{ColliderHandle, RigidBodyHandle};
use super::shape_cast::{
    cast_against_collider, cast_against_triangle, sphere_inside, swept_bounds, FaceHit, FirstTouch,
};
use super::static_geometry::StaticGeometry;
use super::world::PhysicsWorld;

/// What a sweep ran into.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SweepObstacle {
    /// The world's static geometry: terrain.
    Static,
    /// Another body.
    Body(RigidBodyHandle),
}

/// The surface a sweep touched, for what it is made of.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SweptSurface {
    /// A static triangle, by the surface the geometry tags it with.
    Static(SurfaceId),
    /// A body's collider.
    Collider(ColliderHandle),
}

/// Where a sweep first touched something.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SweepHit {
    /// Fraction of the travel covered before the touch, in `[0, 1]`. Zero
    /// means the movers already touch or overlap the obstacle where they are.
    pub fraction: f32,
    /// How far the movers travel before the touch.
    pub distance: f32,
    /// Approximate contact point on the obstacle's surface.
    pub point: Point3<f32>,
    /// Contact normal, pointing from the obstacle toward the movers. On an
    /// edge or a corner it is rounded, leaning between the faces there.
    pub normal: Vector3<f32>,
    /// The normal of the face the movers arrived on: `normal` on a face, and
    /// on an edge or a corner the face beside it most squarely in the
    /// travel's way.
    pub face_normal: Vector3<f32>,
    /// What was touched.
    pub obstacle: SweepObstacle,
    /// The surface touched.
    pub surface: SweptSurface,
}

/// One mover collider, as the sweep sees it at its starting pose: a triangle
/// surface by its solid.
struct MoverShape {
    center: Point3<f32>,
    rotation: nalgebra::UnitQuaternion<f32>,
    shape: ConvexShape,
    filter: CollisionFilter,
}

impl MoverShape {
    fn view(&self) -> ShapeView<'_> {
        ShapeView {
            center: self.center,
            rotation: self.rotation,
            shape: &self.shape,
        }
    }
}

/// A straight-line sweep of some bodies, or of a shape, against the rest of
/// the world.
///
/// Built over a world and, optionally, its static geometry; without the
/// latter only bodies are obstacles.
pub struct BodySweep<'a> {
    world: &'a PhysicsWorld,
    static_geometry: Option<&'a dyn StaticGeometry>,
    /// Whether a sphere that starts inside a box or a hull touches it at
    /// once. Otherwise it passes out through the far side unseen, as a
    /// sweep from inside a surface does.
    solid_bodies: bool,
    /// Whether only static bodies are obstacles, so anything that moves is
    /// passed through.
    scenery_only: bool,
    /// Fastest a dynamic body's surface may move, in m/s, for it to be an
    /// obstacle: faster, it is passed through.
    fastest: f32,
    /// Dynamic bodies that are obstacles however fast they move.
    seen: &'a [RigidBodyHandle],
    /// What the swept shapes are, as colliders: obstacles are what meets
    /// it.
    filter: CollisionFilter,
}

impl<'a> BodySweep<'a> {
    pub fn new(world: &'a PhysicsWorld) -> Self {
        Self {
            world,
            static_geometry: None,
            solid_bodies: false,
            scenery_only: false,
            fastest: f32::INFINITY,
            seen: &[],
            filter: CollisionFilter::seeing(Layers::ALL),
        }
    }

    /// Only colliders that meet `filter` are obstacles; the static geometry
    /// always is.
    pub fn as_collider(mut self, filter: CollisionFilter) -> Self {
        self.filter = filter;
        self
    }

    /// Dynamic bodies whose surface moves faster than `fastest` m/s are
    /// passed through: what flies, not what stands.
    pub fn slower_than(mut self, fastest: f32) -> Self {
        self.fastest = fastest;
        self
    }

    /// The bodies in `seen` are obstacles however fast they move, past
    /// [`Self::slower_than`]: what carries, not what flies.
    pub fn seeing(mut self, seen: &'a [RigidBodyHandle]) -> Self {
        self.seen = seen;
        self
    }

    /// Only static bodies are obstacles; dynamic and kinematic ones are
    /// passed through.
    pub fn scenery_only(mut self) -> Self {
        self.scenery_only = true;
        self
    }

    /// A sphere starting inside a box or a hull touches it where it starts:
    /// for a cast asking what is there, not where a mover would stop. A
    /// triangle surface has no inside and is met as terrain is.
    pub fn solid_bodies(mut self) -> Self {
        self.solid_bodies = true;
        self
    }

    /// Include `geometry` among the obstacles.
    pub fn against_static(mut self, geometry: &'a dyn StaticGeometry) -> Self {
        self.static_geometry = Some(geometry);
        self
    }

    /// The first thing `movers` touch when translated together by `travel`,
    /// or `None` if they travel the whole way without touching anything.
    ///
    /// Movers are never obstacles to each other, nor is a collider a mover's
    /// filter does not meet.
    pub fn cast(&self, movers: &[RigidBodyHandle], travel: Vector3<f32>) -> Option<SweepHit> {
        let mut earliest: Option<SweepHit> = None;
        for mover in &self.mover_shapes(movers) {
            if let Some(hit) =
                self.cast_filtered(&mover.view(), travel, movers, Some(&mover.filter))
            {
                if earliest.is_none_or(|e| hit.fraction < e.fraction) {
                    earliest = Some(hit);
                }
            }
        }
        earliest
    }

    /// The first thing `view` touches when translated by `travel`, ignoring
    /// the bodies in `exclude`, or `None` if it travels the whole way.
    pub fn cast_shape(
        &self,
        view: &ShapeView,
        travel: Vector3<f32>,
        exclude: &[RigidBodyHandle],
    ) -> Option<SweepHit> {
        self.cast_filtered(view, travel, exclude, None)
    }

    /// [`Self::cast_shape`] for a shape filtered `mover`, which passes through
    /// colliders it does not meet.
    fn cast_filtered(
        &self,
        view: &ShapeView,
        travel: Vector3<f32>,
        exclude: &[RigidBodyHandle],
        mover: Option<&CollisionFilter>,
    ) -> Option<SweepHit> {
        let length = travel.magnitude();
        let mut first = FirstTouch::new(travel);
        let mut earliest: Option<(SweepObstacle, SweptSurface)> = None;
        let mut keep = |hit: FaceHit, obstacle: SweepObstacle, surface: SweptSurface| {
            if first.offer(hit) {
                earliest = Some((obstacle, surface));
            }
        };

        let bounds = swept_bounds(view, travel);
        for (obstacle, collider) in self.body_obstacles(exclude, &bounds, mover) {
            let Some(obstacle_view) = self.obstacle_view(obstacle, collider) else {
                continue;
            };
            let inside = if self.solid_bodies {
                sphere_inside(view, &obstacle_view)
            } else {
                None
            };
            if let Some(hit) =
                inside.or_else(|| cast_against_collider(view, &obstacle_view, travel))
            {
                keep(
                    hit,
                    SweepObstacle::Body(obstacle),
                    SweptSurface::Collider(collider),
                );
            }
        }
        if let Some(geometry) = self.static_geometry {
            for (triangle, surface) in geometry.query_region_surfaces(&bounds) {
                if let Some(hit) = cast_against_triangle(view, &triangle, travel) {
                    keep(hit, SweepObstacle::Static, SweptSurface::Static(surface));
                }
            }
        }
        let (obstacle, surface) = earliest?;
        let FaceHit { hit, face_normal } = first.into_hit()?;
        Some(SweepHit {
            fraction: hit.t,
            distance: hit.t * length,
            point: hit.point,
            normal: hit.normal,
            face_normal,
            obstacle,
            surface,
        })
    }

    fn mover_shapes(&self, movers: &[RigidBodyHandle]) -> Vec<MoverShape> {
        let mut shapes = Vec::new();
        for &handle in movers {
            let Some(body) = self.world.body(handle) else {
                continue;
            };
            for collider_handle in body.colliders() {
                let Some(collider) = self.world.collider(*collider_handle) else {
                    continue;
                };
                let placed = collider.world_transform(body.position(), body.rotation());
                // Triangles cannot be cast, so a surface's solid is, in their
                // place. It holds them only to within the tolerance it was
                // fitted to, and may stop that much later than they would.
                shapes.push(MoverShape {
                    center: Point3::from(placed.translation.vector),
                    rotation: placed.rotation,
                    shape: collider.shape().solid().clone(),
                    filter: *collider.filter(),
                });
            }
        }
        shapes
    }

    /// Every collider of every body not in `exclude` whose bounds meet
    /// `bounds` that meet the sweep's filter and `mover`'s, in arena order. A
    /// collider gone from the world is no obstacle.
    fn body_obstacles(
        &self,
        exclude: &[RigidBodyHandle],
        bounds: &AABB,
        mover: Option<&CollisionFilter>,
    ) -> Vec<(RigidBodyHandle, ColliderHandle)> {
        let mut near = Vec::new();
        self.world.colliders_meeting(bounds, &mut near);
        let world = self.world;
        near.retain(|(body, collider)| {
            !exclude.contains(body)
                && world.collider(*collider).is_some_and(|c| {
                    self.filter.meets(c.filter()) && mover.is_none_or(|m| m.meets(c.filter()))
                })
                && (!self.scenery_only || world.body(*body).is_some_and(|b| b.is_static()))
                && (self.fastest == f32::INFINITY
                    || world.body(*body).is_some_and(|b| !b.is_dynamic())
                    || self.seen.contains(body)
                    || world.surface_speed(*body) <= self.fastest)
        });
        near
    }

    /// Where `collider` of `body` stands now; `None` if it is gone, or stops
    /// nothing ([`ColliderShape::stops_others`](super::ColliderShape::stops_others)).
    fn obstacle_view(
        &self,
        body: RigidBodyHandle,
        collider: ColliderHandle,
    ) -> Option<ColliderView<'a>> {
        let world = self.world;
        let body = world.body(body)?;
        let collider = world.collider(collider)?;
        collider
            .shape()
            .stops_others(body.is_static())
            .then(|| collider.view(body.position(), body.rotation()))
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use nalgebra::UnitQuaternion;

    use super::*;
    use crate::collision::convex_hull::dodecahedron_hull;
    use crate::collision::ConvexShape;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::bench_harness::triangle_twin::{
        blob_and_twin, paths_round_the_blob, placed,
    };
    use crate::physics::{ColliderDesc, PhysicsConfig, RigidBodyDesc};

    fn world() -> PhysicsWorld {
        PhysicsWorld::new(PhysicsConfig::default())
    }

    fn cube(world: &mut PhysicsWorld, at: Point3<f32>, half: f32) -> RigidBodyHandle {
        let body = world.create_body(RigidBodyDesc::dynamic().position(at));
        world.attach_collider(
            body,
            ColliderDesc::box_shape(Vector3::new(half, half, half)),
        );
        body
    }

    fn down(distance: f32) -> Vector3<f32> {
        Vector3::new(0.0, -distance, 0.0)
    }

    /// A half-metre cube three metres up lands on the ground after 2.5 m.
    #[test]
    fn a_cube_drops_onto_static_ground() {
        let mut world = world();
        let cube = cube(&mut world, Point3::new(0.0, 3.0, 0.0), 0.5);
        let ground = FlatQuadGeometry::new(10.0);

        let hit = BodySweep::new(&world)
            .against_static(&ground)
            .cast(&[cube], down(10.0))
            .expect("the cube is over the ground");

        assert_eq!(hit.obstacle, SweepObstacle::Static);
        assert!(
            (hit.distance - 2.5).abs() < 0.01,
            "dropped {}",
            hit.distance
        );
        assert!(hit.normal.y > 0.99, "normal {:?}", hit.normal);
    }

    /// A cube over another cube stops on its top face, not on the ground.
    #[test]
    fn a_cube_lands_on_the_body_below_it() {
        let mut world = world();
        let base = cube(&mut world, Point3::new(0.0, 0.5, 0.0), 0.5);
        let top = cube(&mut world, Point3::new(0.2, 4.0, 0.0), 0.25);
        let ground = FlatQuadGeometry::new(10.0);

        let hit = BodySweep::new(&world)
            .against_static(&ground)
            .cast(&[top], down(10.0))
            .expect("the base is below");

        assert_eq!(hit.obstacle, SweepObstacle::Body(base));
        // Top's underside 3.75 m up, the base's top 1.0 m up.
        assert!(
            (hit.distance - 2.75).abs() < 0.01,
            "dropped {}",
            hit.distance
        );
    }

    /// Two bodies swept together stop when the lower one lands, and never
    /// count each other as obstacles even though they touch.
    #[test]
    fn movers_travel_as_one_group() {
        let mut world = world();
        let lower = cube(&mut world, Point3::new(0.0, 2.5, 0.0), 0.5);
        let upper = cube(&mut world, Point3::new(0.0, 3.5, 0.0), 0.5);
        let ground = FlatQuadGeometry::new(10.0);

        let hit = BodySweep::new(&world)
            .against_static(&ground)
            .cast(&[lower, upper], down(10.0))
            .expect("the ground is below");

        assert_eq!(hit.obstacle, SweepObstacle::Static);
        assert!(
            (hit.distance - 2.0).abs() < 0.01,
            "dropped {}",
            hit.distance
        );
    }

    /// A body that collides as a triangle surface travels as the surface's
    /// solid: it lands where a body that is the solid does.
    #[test]
    fn a_surface_is_swept_as_its_solid() {
        let ground = FlatQuadGeometry::new(20.0);
        let at = Point3::new(0.0, 8.0, 0.0);
        let drop = |world: &PhysicsWorld, body| {
            BodySweep::new(world)
                .against_static(&ground)
                .cast(&[body], down(10.0))
                .expect("the ground is below")
                .distance
        };

        let mut as_surface = world();
        let (skinned, collider, _) = blob_and_twin(&mut as_surface, RigidBodyDesc::static_body());
        as_surface.body_mut(skinned).unwrap().set_position(at);
        let solid = as_surface.collider(collider).unwrap().shape().solid();

        let mut as_solid = world();
        let body = as_solid.create_body(
            RigidBodyDesc::static_body()
                .position(at)
                .rotation(placed().rotation),
        );
        let ConvexShape::Hull { hull } = solid else {
            panic!("the blob's solid is a hull");
        };
        as_solid.attach_collider(body, ColliderDesc::convex_hull(hull.clone()));

        assert_eq!(drop(&as_surface, skinned), drop(&as_solid, body));
    }

    #[test]
    fn nothing_below_is_a_miss() {
        let mut world = world();
        let cube = cube(&mut world, Point3::new(0.0, 3.0, 0.0), 0.5);
        assert!(BodySweep::new(&world).cast(&[cube], down(10.0)).is_none());
    }

    /// A cube already resting on another reports a zero-length sweep.
    #[test]
    fn touching_at_the_start_is_a_zero_fraction() {
        let mut world = world();
        let base = cube(&mut world, Point3::new(0.0, 0.5, 0.0), 0.5);
        let top = cube(&mut world, Point3::new(0.0, 1.4, 0.0), 0.5);

        let hit = BodySweep::new(&world)
            .cast(&[top], down(10.0))
            .expect("they overlap");

        assert_eq!(hit.obstacle, SweepObstacle::Body(base));
        assert_eq!(hit.fraction, 0.0);
    }

    /// Ground the mover is already below is the far side of a surface it is
    /// inside, and is not where it lands.
    #[test]
    fn ground_met_from_behind_is_not_a_landing() {
        let mut world = world();
        let cube = cube(&mut world, Point3::new(0.0, -2.0, 0.0), 0.5);
        let ceiling = FlatQuadGeometry::new(10.0);

        let hit = BodySweep::new(&world)
            .against_static(&ceiling)
            .cast(&[cube], Vector3::new(0.0, 5.0, 0.0));
        assert!(hit.is_none(), "hit {hit:?}");
    }

    /// A sphere cast down past a box's top edge meets the edge, and the
    /// normal there points from the edge to the sphere's centre, on a box
    /// turned about the vertical as on one square to the world.
    #[test]
    fn a_sphere_cast_onto_a_box_edge_has_the_edge_normal() {
        let radius = 0.1;
        for turn in [0.0f32, 0.7] {
            let mut world = world();
            let rotation = nalgebra::UnitQuaternion::from_euler_angles(0.0, turn, 0.0);
            let base = world.create_body(RigidBodyDesc::dynamic().rotation(rotation));
            world.attach_collider(base, ColliderDesc::box_shape(Vector3::new(0.5, 0.5, 0.5)));
            let sphere = ConvexShape::Sphere { radius };
            let outward = rotation * Vector3::x();
            let view = ShapeView {
                center: Point3::from(outward * 0.55) + Vector3::y() * 2.0,
                rotation: nalgebra::UnitQuaternion::identity(),
                shape: &sphere,
            };

            let hit = BodySweep::new(&world)
                .cast_shape(&view, down(3.0), &[])
                .expect("the sphere passes over the edge");

            let expected = (outward * 0.5 + Vector3::y() * 0.75f32.sqrt()).normalize();
            assert!(
                hit.normal.angle(&expected).to_degrees() < 0.1,
                "turned {turn}: normal {:?}, expected {expected:?}",
                hit.normal
            );
            assert!(
                (hit.distance - (2.0 - 0.5 - radius * 0.75f32.sqrt())).abs() < 1.0e-4,
                "turned {turn}: fell {}",
                hit.distance
            );
        }
    }

    /// A sweep slower than a speed passes through a dynamic body moving
    /// faster, sees one moving slower, and sees a static one whatever.
    #[test]
    fn slower_than_passes_through_what_flies() {
        let sphere = ConvexShape::Sphere { radius: 0.1 };
        let view = ShapeView {
            center: Point3::new(0.0, 3.0, 0.0),
            rotation: nalgebra::UnitQuaternion::identity(),
            shape: &sphere,
        };
        let meets = |body: RigidBodyDesc| {
            let mut world = world();
            let handle = world.create_body(body.position(Point3::new(0.0, 0.5, 0.0)));
            world.attach_collider(handle, ColliderDesc::box_shape(Vector3::new(0.5, 0.5, 0.5)));
            BodySweep::new(&world)
                .slower_than(2.0)
                .cast_shape(&view, down(3.0), &[])
                .is_some()
        };
        let moving = |speed: f32| RigidBodyDesc::dynamic().linear_velocity(Vector3::x() * speed);

        assert!(meets(moving(1.0)), "moving slower than 2 m/s");
        assert!(!meets(moving(3.0)), "in flight");
        assert!(meets(RigidBodyDesc::static_body()), "static");
    }

    /// A body the sweep is told it sees is met however fast it moves.
    #[test]
    fn seeing_meets_a_fast_body() {
        let sphere = ConvexShape::Sphere { radius: 0.1 };
        let view = ShapeView {
            center: Point3::new(0.0, 3.0, 0.0),
            rotation: nalgebra::UnitQuaternion::identity(),
            shape: &sphere,
        };
        let mut world = world();
        let deck = world.create_body(
            RigidBodyDesc::dynamic()
                .position(Point3::new(0.0, 0.5, 0.0))
                .linear_velocity(Vector3::x() * 3.0),
        );
        world.attach_collider(deck, ColliderDesc::box_shape(Vector3::new(0.5, 0.5, 0.5)));
        let meets = |seen: &[RigidBodyHandle]| {
            BodySweep::new(&world)
                .slower_than(2.0)
                .seeing(seen)
                .cast_shape(&view, down(3.0), &[])
                .is_some()
        };

        assert!(!meets(&[]), "in flight");
        assert!(meets(&[deck]), "seen");
    }

    /// A sphere touching a ball from below passes out of it unseen moving
    /// down, as from a box's face, and is stopped at once moving up.
    #[test]
    fn a_sphere_touching_a_ball_is_stopped_only_moving_into_it() {
        let mut world = world();
        let ball = world.create_body(RigidBodyDesc::dynamic().position(Point3::new(0.0, 3.0, 0.0)));
        world.attach_collider(ball, ColliderDesc::sphere(0.5));
        let sphere = ConvexShape::Sphere { radius: 0.25 };
        let view = ShapeView {
            center: Point3::new(0.3, 2.5, 0.0),
            rotation: nalgebra::UnitQuaternion::identity(),
            shape: &sphere,
        };

        assert!(
            BodySweep::new(&world)
                .cast_shape(&view, down(3.0), &[])
                .is_none(),
            "moving away from the ball"
        );
        let hit = BodySweep::new(&world)
            .cast_shape(&view, -down(3.0), &[])
            .expect("moving into the ball");
        assert_eq!(hit.fraction, 0.0);
    }

    /// A sphere cast onto a box's face, across the diagonal that splits it
    /// into triangles, meets it square on.
    #[test]
    fn a_sphere_cast_onto_a_box_face_has_the_face_normal() {
        let mut world = world();
        let base = cube(&mut world, Point3::new(0.0, 0.0, 0.0), 0.5);
        let sphere = ConvexShape::Sphere { radius: 0.1 };
        for x in [0.0, 0.2, -0.3] {
            let view = ShapeView {
                center: Point3::new(x, 2.0, x),
                rotation: nalgebra::UnitQuaternion::identity(),
                shape: &sphere,
            };
            let hit = BodySweep::new(&world)
                .cast_shape(&view, down(3.0), &[])
                .expect("the sphere is over the box");
            assert_eq!(hit.obstacle, SweepObstacle::Body(base));
            assert!(hit.normal.y > 0.99999, "at {x}: normal {:?}", hit.normal);
            assert!(
                (hit.distance - 1.4).abs() < 1.0e-4,
                "at {x}: fell {}",
                hit.distance
            );
        }
    }

    /// The shapes cast at the blob.
    fn cast_shapes() -> [ConvexShape; 4] {
        [
            ConvexShape::Sphere { radius: 0.2 },
            ConvexShape::Box {
                half_extents: Vector3::new(0.3, 0.1, 0.2),
            },
            ConvexShape::Capsule {
                half_height: 0.4,
                radius: 0.15,
            },
            ConvexShape::Hull {
                hull: Arc::new(dodecahedron_hull(0.25)),
            },
        ]
    }

    /// Every shape cast at a static body's surface along paths from outside
    /// it, touching it and inside it touches it where it touches the same
    /// triangles as terrain, and the hit names the body and its collider.
    #[test]
    fn a_surface_stops_a_cast_where_the_same_triangles_as_terrain_do() {
        let mut world = world();
        let (body, collider, twin) = blob_and_twin(&mut world, RigidBodyDesc::static_body());
        let empty = PhysicsWorld::new(PhysicsConfig::default());
        for shape in cast_shapes() {
            let (mut met, mut touching, mut missed) = (0, 0, 0);
            for (k, (start, travel)) in paths_round_the_blob(600).into_iter().enumerate() {
                let view = ShapeView {
                    center: start,
                    rotation: UnitQuaternion::from_euler_angles(k as f32, 0.7 * k as f32, 0.0),
                    shape: &shape,
                };
                let on_body = BodySweep::new(&world).cast_shape(&view, travel, &[]);
                let on_terrain =
                    BodySweep::new(&empty)
                        .against_static(&twin)
                        .cast_shape(&view, travel, &[]);
                let (Some(on_body), Some(on_terrain)) = (on_body, on_terrain) else {
                    assert_eq!(on_body.is_some(), on_terrain.is_some(), "{shape:?} {k}");
                    missed += 1;
                    continue;
                };
                assert_eq!(on_body.obstacle, SweepObstacle::Body(body));
                assert_eq!(on_body.surface, SweptSurface::Collider(collider));
                assert!((on_body.fraction - on_terrain.fraction).abs() < 1e-6);
                assert!((on_body.point - on_terrain.point).norm() < 1e-5);
                assert!((on_body.normal - on_terrain.normal).norm() < 1e-5);
                assert!((on_body.face_normal - on_terrain.face_normal).norm() < 1e-5);
                met += 1;
                touching += (on_body.fraction == 0.0) as usize;
            }
            assert!(
                met > 200 && touching > 10 && missed > 50,
                "{shape:?}: {met} met, {touching} touching at the start, {missed} missed"
            );
        }
    }

    /// A surface met from behind stops no cast, though the cast asks for
    /// bodies to be solid: triangles have no inside.
    #[test]
    fn a_surface_met_from_behind_is_passed_through() {
        let mut world = world();
        blob_and_twin(&mut world, RigidBodyDesc::static_body());
        for shape in cast_shapes() {
            let view = ShapeView {
                center: placed() * Point3::new(1.5, 0.0, 0.0),
                rotation: UnitQuaternion::identity(),
                shape: &shape,
            };
            let sweep = BodySweep::new(&world).solid_bodies();
            assert!(sweep.cast_shape(&view, -down(5.0), &[]).is_none());
            assert!(sweep.cast_shape(&view, down(5.0), &[]).is_none());
        }
    }

    /// What a cast is told to pass through, it passes through, surface or
    /// not; a surface on a body that can move stops nothing.
    #[test]
    fn a_cast_passes_through_a_surface_it_does_not_look_for() {
        let sphere = ConvexShape::Sphere { radius: 0.2 };
        let view = ShapeView {
            center: placed() * Point3::new(1.0, 4.0, 1.0),
            rotation: UnitQuaternion::identity(),
            shape: &sphere,
        };
        let mut world = world();
        let (body, ..) = blob_and_twin(
            &mut world,
            RigidBodyDesc::static_body().filter(CollisionFilter {
                membership: Layers::layer(5),
                meets: Layers::ALL,
            }),
        );
        let meets = |sweep: BodySweep, exclude: &[RigidBodyHandle]| {
            sweep.cast_shape(&view, down(8.0), exclude).is_some()
        };
        let sweep = || BodySweep::new(&world);
        assert!(meets(sweep(), &[]));
        assert!(meets(sweep().scenery_only(), &[]), "static is scenery");
        assert!(meets(sweep().slower_than(0.0), &[]), "static is not flying");
        assert!(!meets(sweep(), &[body]), "excluded");
        let seeing = |n| sweep().as_collider(CollisionFilter::seeing(Layers::layer(n)));
        assert!(meets(seeing(5), &[]));
        assert!(!meets(seeing(6), &[]), "on another layer");

        let mut moving = PhysicsWorld::new(PhysicsConfig::default());
        blob_and_twin(&mut moving, RigidBodyDesc::dynamic());
        assert!(!meets(BodySweep::new(&moving), &[]), "on a dynamic body");
    }
}
