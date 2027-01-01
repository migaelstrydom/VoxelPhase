//! Collider shapes and collision properties.

use std::sync::Arc;

use nalgebra::{Isometry3, Matrix3, Point3, UnitQuaternion, Vector3};

use super::bulk::BulkShape;
use super::collider_shape::{ColliderShape, SolidSurface};
use super::collider_view::ColliderView;
use super::collision_filter::CollisionFilter;
use crate::collision::{ConvexHull, ConvexShape, TriangleSurface};

/// How far a hard material (stone, glass, metal, wood) yields under a blow
/// before it stops it, m: the default [`ColliderMaterial::give`].
pub const HARD_GIVE: f32 = 1.0e-3;

/// Friction law used when resolving a contact.
///
/// One variant today: a single scalar per material. It stays an enum because a
/// material may yet want a law of its own — a genuinely anisotropic surface, a
/// speed-dependent coefficient — but a character's grip is not one of those.
/// What a *body* is allowed to draw at a contact belongs to its actuator's
/// non-support grip (`physics/drive/grip.rs`), not to the surface it touches.
#[derive(Debug, Clone, Copy)]
pub enum FrictionModel {
    /// Constant friction coefficient regardless of contact normal.
    Isotropic(f32),
}

impl FrictionModel {
    /// The coefficient this law yields at a contact.
    pub fn coefficient(&self) -> f32 {
        match self {
            FrictionModel::Isotropic(mu) => *mu,
        }
    }

    /// A simple scalar friction coefficient.
    pub fn isotropic(mu: f32) -> Self {
        FrictionModel::Isotropic(mu)
    }
}

/// Material properties for collision response.
#[derive(Debug, Clone, Copy)]
pub struct ColliderMaterial {
    /// Coefficient of restitution (bounciness). 0 = no bounce, 1 = perfect bounce.
    pub restitution: f32,
    /// Friction law for this material.
    pub friction: FrictionModel,
    /// How far it yields under a blow before it stops it, m. A pair's gives
    /// add (two springs in series), and set how hard a hit is: the same
    /// closing speed stops over a centimetre of soil far more gently than
    /// over a millimetre of stone.
    pub give: f32,
}

impl ColliderMaterial {
    /// This material's friction coefficient.
    pub fn friction(&self) -> f32 {
        self.friction.coefficient()
    }

    /// Combine two materials at a contact: average restitution, geometric mean
    /// friction.
    pub fn combine(a: &Self, b: &Self) -> (f32, f32) {
        let restitution = (a.restitution + b.restitution) * 0.5;
        (restitution, (a.friction() * b.friction()).sqrt())
    }
}

impl Default for ColliderMaterial {
    fn default() -> Self {
        Self {
            restitution: 0.3,
            friction: FrictionModel::Isotropic(0.5),
            give: HARD_GIVE,
        }
    }
}

/// Descriptor for creating a collider.
#[derive(Debug, Clone)]
pub struct ColliderDesc {
    pub shape: ColliderShape,
    /// Local offset from the body's center of mass.
    pub offset: Isometry3<f32>,
    /// Density for computing mass (kg/m³).
    pub density: f32,
    /// Material properties.
    pub material: ColliderMaterial,
    /// What weighs the collider and what fluids and blasts see of it, in its
    /// own frame, where that is not its shape. See [`BulkShape`].
    pub bulk: Option<BulkShape>,
    /// Radius of its sharpest feature, m, where that is not its shape's
    /// [`default_bluntness`](ColliderShape::default_bluntness).
    pub bluntness: Option<f32>,
}

impl ColliderDesc {
    /// A collider of `shape` centred on its body, of water's density.
    fn new(shape: impl Into<ColliderShape>) -> Self {
        Self {
            shape: shape.into(),
            offset: Isometry3::identity(),
            density: 1000.0,
            material: ColliderMaterial::default(),
            bulk: None,
            bluntness: None,
        }
    }

    pub fn convex(shape: ConvexShape) -> Self {
        Self::new(shape)
    }

    pub fn sphere(radius: f32) -> Self {
        Self::new(ConvexShape::Sphere { radius })
    }

    pub fn box_shape(half_extents: Vector3<f32>) -> Self {
        Self::new(ConvexShape::Box { half_extents })
    }

    pub fn convex_hull(hull: Arc<ConvexHull>) -> Self {
        Self::new(ConvexShape::Hull { hull })
    }

    pub fn capsule(half_height: f32, radius: f32) -> Self {
        Self::new(ConvexShape::Capsule {
            half_height,
            radius,
        })
    }

    /// A collider that meets the world as `surface` and is, to everything
    /// else, `hull` at `density`: the hull weighs it, and is what fluids and
    /// blasts see of it. Both are in the collider's frame. For a static body
    /// alone.
    pub fn surface(surface: Arc<TriangleSurface>, hull: Arc<ConvexHull>, density: f32) -> Self {
        let solid = ConvexShape::Hull { hull };
        Self::new(ColliderShape::Surface(Arc::new(SolidSurface::new(
            surface, solid,
        ))))
        .density(density)
    }

    pub fn density(mut self, density: f32) -> Self {
        self.density = density;
        self
    }

    pub fn restitution(mut self, restitution: f32) -> Self {
        self.material.restitution = restitution;
        self
    }

    /// Set isotropic friction (the common case). For direction-dependent
    /// friction use [`Self::friction_model`].
    pub fn friction(mut self, friction: f32) -> Self {
        self.material.friction = FrictionModel::Isotropic(friction);
        self
    }

    /// Set how far the material yields under a blow, m. See
    /// [`ColliderMaterial::give`].
    pub fn give(mut self, give: f32) -> Self {
        self.material.give = give;
        self
    }

    /// Set the radius of the collider's sharpest feature, m: what it presses
    /// into whatever it strikes with a corner or an edge.
    pub fn bluntness(mut self, bluntness: f32) -> Self {
        self.bluntness = Some(bluntness);
        self
    }

    /// Set the friction law.
    pub fn friction_model(mut self, model: FrictionModel) -> Self {
        self.material.friction = model;
        self
    }

    /// Declare the collider's bulk apart from its shape, in its own frame:
    /// what weighs it, and what the media it moves through and blasts see.
    /// Where it declares mass, the density is not used. See [`BulkShape`].
    pub fn bulk(mut self, bulk: BulkShape) -> Self {
        self.bulk = Some(bulk);
        self
    }

    /// Set the offset translation (position relative to body center of mass).
    pub fn offset_translation(mut self, translation: Vector3<f32>) -> Self {
        self.offset.translation.vector = translation;
        self
    }

    /// Set the offset rotation (orientation relative to body frame).
    pub fn offset_rotation(mut self, rotation: UnitQuaternion<f32>) -> Self {
        self.offset.rotation = rotation;
        self
    }
}

/// A collider attached to a rigid body.
#[derive(Debug)]
pub struct Collider {
    /// The collision shape.
    shape: ColliderShape,
    /// Local transform relative to the body.
    offset: Isometry3<f32>,
    /// Material properties.
    material: ColliderMaterial,
    /// Its declared mass parts' total, or else its solid's at its density.
    mass: f32,
    /// Inertia about the collider's origin, in its frame: its declared mass
    /// parts', or else its solid's.
    local_inertia: Matrix3<f32>,
    /// What weighs it and what fluids and blasts see of it, in its frame,
    /// where that is not its shape. `None` for almost every collider. Read
    /// through the body's `mass_parts` and `envelope`, which fall back to
    /// the shape's solid.
    bulk: Option<Box<BulkShape>>,
    /// Its body's filter ([`super::RigidBody::filter`]), carried here for
    /// the narrowphase and casts, which meet colliders.
    filter: CollisionFilter,
    /// Radius of its sharpest feature, m.
    bluntness: f32,
    /// How deep in static geometry it may stand without being pushed out, m:
    /// infinite when just let go of where it stands, until its depth is
    /// found, and zero for one that was never let go of in the ground.
    bedding: f32,
}

impl Collider {
    /// A collider of `desc`, for a body filtered by `filter`.
    pub(crate) fn new(desc: ColliderDesc, filter: CollisionFilter) -> Self {
        let declared = desc
            .bulk
            .as_ref()
            .and_then(|b| Some((b.mass()?, b.inertia()?)));
        let (mass, local_inertia) = declared.unwrap_or_else(|| {
            let solid = desc.shape.solid();
            let mass = solid.compute_mass(desc.density);
            (mass, solid.compute_inertia(mass))
        });

        let bluntness = desc
            .bluntness
            .unwrap_or_else(|| desc.shape.default_bluntness());
        Self {
            bluntness,
            shape: desc.shape,
            offset: desc.offset,
            material: desc.material,
            mass,
            local_inertia,
            bulk: desc.bulk.map(Box::new),
            filter,
            bedding: 0.0,
        }
    }

    pub fn shape(&self) -> &ColliderShape {
        &self.shape
    }

    pub fn material(&self) -> &ColliderMaterial {
        &self.material
    }

    pub fn filter(&self) -> &CollisionFilter {
        &self.filter
    }

    /// Radius of its sharpest feature, m: what a corner or edge of it
    /// presses into whatever it strikes.
    pub fn bluntness(&self) -> f32 {
        self.bluntness
    }

    /// How deep in static geometry it may stand without being pushed out, m.
    pub(super) fn bedding(&self) -> f32 {
        self.bedding
    }

    pub(super) fn set_bedding(&mut self, depth: f32) {
        self.bedding = depth;
    }

    /// What the collider weighs: its declared mass parts' total if its bulk
    /// declares any, its solid's at its density otherwise.
    pub fn mass(&self) -> f32 {
        self.mass
    }

    /// Its inertia about its origin, in its frame: its declared mass parts'
    /// if its bulk declares any, its solid's otherwise.
    pub fn local_inertia(&self) -> &Matrix3<f32> {
        &self.local_inertia
    }

    /// The bulk declared apart from its shape, if any.
    pub fn bulk(&self) -> Option<&BulkShape> {
        self.bulk.as_deref()
    }

    /// Touch as `shape` from now on, weighing what it did: for a shape whose
    /// solid is the one it had.
    pub(super) fn set_shape(&mut self, shape: ColliderShape) {
        self.shape = shape;
    }

    /// Carry the filter of the body it now belongs to.
    pub(crate) fn set_filter(&mut self, filter: CollisionFilter) {
        self.filter = filter;
    }

    /// Local transform relative to the body.
    pub fn offset(&self) -> &Isometry3<f32> {
        &self.offset
    }

    /// Shift this collider's local offset by `delta`, expressed in the body
    /// frame. Used when a body re-centres its origin on its colliders' centre
    /// of mass: the body moves, every collider moves the opposite way, and the
    /// collider stays where it is in the world.
    pub(crate) fn shift_offset(&mut self, delta: Vector3<f32>) {
        self.offset.translation.vector += delta;
    }

    /// Compose the body transform with this collider's local offset.
    pub fn world_transform(
        &self,
        body_position: Point3<f32>,
        body_rotation: UnitQuaternion<f32>,
    ) -> Isometry3<f32> {
        let body_iso = Isometry3::from_parts(body_position.coords.into(), body_rotation);
        body_iso * self.offset
    }

    /// Get the world-space center of the collider given the body's position.
    pub fn world_center(
        &self,
        body_position: Point3<f32>,
        body_rotation: UnitQuaternion<f32>,
    ) -> Point3<f32> {
        Point3::from(
            self.world_transform(body_position, body_rotation)
                .translation
                .vector,
        )
    }

    /// What the collider touches with, where it stands in the world, its body
    /// placed at `body_position` and `body_rotation`.
    pub fn view(
        &self,
        body_position: Point3<f32>,
        body_rotation: UnitQuaternion<f32>,
    ) -> ColliderView<'_> {
        ColliderView::new(
            &self.shape,
            self.world_transform(body_position, body_rotation),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::convex_hull::cube_hull;
    use crate::collision::SurfaceId;
    use crate::debug::DebugLines;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::{
        EnvelopePart, Hit, PhysicsConfig, PhysicsWorld, RigidBodyDesc, SequentialStepper, Stepper,
        Volume,
    };

    /// A box's six faces as twelve triangles, wound outward.
    fn box_surface(half: Vector3<f32>) -> Arc<TriangleSurface> {
        let corner = |i: u32| {
            let sign = |bit: u32| if i & bit == 0 { -1.0 } else { 1.0 };
            Point3::new(sign(1) * half.x, sign(2) * half.y, sign(4) * half.z)
        };
        let vertices: Vec<Point3<f32>> = (0..8).map(corner).collect();
        let faces = [
            [0, 4, 6, 2],
            [1, 3, 7, 5],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 2, 3, 1],
            [4, 5, 7, 6],
        ];
        let indices: Vec<[u32; 3]> = faces
            .iter()
            .flat_map(|[a, b, c, d]| [[*a, *b, *c], [*a, *c, *d]])
            .collect();
        Arc::new(TriangleSurface::new(
            &vertices,
            &indices,
            SurfaceId::UNSPECIFIED,
        ))
    }

    /// A collider meeting the world as a box's surface, weighed as the box's
    /// hull at `density`.
    fn surface_collider(half: Vector3<f32>, density: f32) -> ColliderDesc {
        ColliderDesc::surface(box_surface(half), Arc::new(cube_hull(half)), density)
    }

    #[test]
    fn a_surface_collider_weighs_and_turns_as_its_hull() {
        let half = Vector3::new(1.0, 0.5, 0.25);
        let mut world = PhysicsWorld::default();
        let body = world.create_body(RigidBodyDesc::static_body());
        let handle = world
            .attach_collider(body, surface_collider(half, 2000.0))
            .unwrap();

        let hull = ConvexShape::Hull {
            hull: Arc::new(cube_hull(half)),
        };
        let mass = hull.compute_mass(2000.0);
        let collider = world.collider(handle).unwrap();
        assert!(matches!(collider.shape(), ColliderShape::Surface(_)));
        assert!((collider.mass() - mass).abs() < 1e-3 * mass);
        let inertia = hull.compute_inertia(mass);
        assert!((collider.local_inertia() - inertia).norm() < 1e-3 * inertia.norm());
        assert!((world.body(body).unwrap().mass() - mass).abs() < 1e-3 * mass);
        let envelope: Vec<_> = world.envelope(body).collect();
        assert_eq!(envelope.len(), 1);
        assert!(matches!(envelope[0].shape, ConvexShape::Hull { .. }));
        assert!((collider.shape().bounding_radius() - half.norm()).abs() < 1e-6);
    }

    /// A surface whose bulk declares only what it displaces is weighed by its
    /// solid, as a convex collider is by its shape.
    #[test]
    fn a_surface_whose_bulk_leaves_its_mass_to_it_weighs_as_its_solid() {
        let half = Vector3::repeat(0.5);
        let shown = ConvexShape::Sphere { radius: 0.1 };
        let desc = surface_collider(half, 1000.0)
            .bulk(BulkShape::displacing(vec![Volume::centred(shown)]));
        let mut world = PhysicsWorld::default();
        let body = world.create_body(RigidBodyDesc::static_body());
        world.attach_collider(body, desc);
        assert!((world.body(body).unwrap().mass() - 1000.0).abs() < 1.0);
        let envelope: Vec<_> = world.envelope(body).collect();
        assert!(matches!(
            envelope[..],
            [EnvelopePart {
                shape: ConvexShape::Sphere { .. },
                ..
            }]
        ));
    }

    /// A surface on a static body holds up a ball dropped on it, and the
    /// blow is a hit on that body.
    #[test]
    fn a_surface_in_a_stepped_world_holds_up_what_lands_on_it() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let held =
            world.create_body(RigidBodyDesc::static_body().position(Point3::new(0.0, 3.0, 0.0)));
        world.attach_collider(held, surface_collider(Vector3::new(2.0, 0.5, 2.0), 2500.0));
        let ball =
            world.create_body(RigidBodyDesc::dynamic().position(Point3::new(-1.0, 5.0, 0.0)));
        world.attach_collider(ball, ColliderDesc::sphere(0.1).restitution(0.0));
        world.wake_body(ball);

        let ground = FlatQuadGeometry::new(20.0);
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let names = |hit: &Hit, body| hit.body_a == Some(body) || hit.body_b == body;
        let mut held_struck = false;
        for _ in 0..90 {
            stepper.step(
                &mut world,
                1.0 / 60.0,
                &ground,
                &[],
                &[],
                &mut DebugLines::default(),
            );
            held_struck |= world.hits().iter().any(|h| names(h, held));
        }
        assert!(held_struck, "the ball's landing is a hit on the held body");
        let y = world.body(ball).unwrap().position().y;
        assert!(
            (y - 3.6).abs() < 0.02,
            "the ball rests on the held surface's top, 3.5 m up: at {y}"
        );
    }

    #[test]
    #[should_panic(expected = "a triangle surface on a body that is not static")]
    fn a_body_that_can_move_is_given_no_surface() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let body = world.create_body(RigidBodyDesc::dynamic());
        world.attach_collider(body, surface_collider(Vector3::repeat(0.4), 2500.0));
    }
}
