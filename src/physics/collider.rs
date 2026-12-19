//! Collider shapes and collision properties.

use std::sync::Arc;

use nalgebra::{Isometry3, Matrix3, Point3, UnitQuaternion, Vector3};

use super::bulk::{BulkShape, Volume};
use super::collision_filter::CollisionFilter;
use super::math::{box_inertia_tensor, capsule_inertia_tensor, sphere_inertia_tensor};
use crate::collision::{ConvexHull, ShapeView, TriangleSurface};

/// How far a hard material (stone, glass, metal, wood) yields under a blow
/// before it stops it, m: the default [`ColliderMaterial::give`].
pub const HARD_GIVE: f32 = 1.0e-3;

/// How round a box's or a hull's corners and edges are, m, unless its
/// collider says otherwise: nothing made is knife-sharp. See
/// [`ColliderDesc::bluntness`].
pub const CORNER_ROUNDING: f32 = 0.01;

/// Shape of a collider.
#[derive(Debug, Clone)]
pub enum ColliderShape {
    /// A sphere centered at the collider's local origin.
    Sphere { radius: f32 },
    /// An oriented box (rectangular prism) centered at the collider's local origin.
    Box { half_extents: Vector3<f32> },
    /// A capsule (cylinder + hemisphere caps) along the local Y axis.
    /// `half_height` includes the caps; total height = `2 * half_height`.
    Capsule { half_height: f32, radius: f32 },
    /// A convex hull defined by pre-computed vertices and faces.
    /// `Arc` because hull data is potentially large and shared across cloned colliders.
    ConvexHull { hull: Arc<ConvexHull> },
    /// Triangles in the collider's frame: a contact shape and nothing else.
    /// It has no volume, so its collider's bulk declares its mass and its
    /// envelope (the hull wrapped round it; see [`ColliderDesc::surface`]),
    /// and nothing convex (support, mass, area) is asked of it.
    Surface { surface: Arc<TriangleSurface> },
}

impl ColliderShape {
    /// Radius of the shape's sharpest feature, m, if its collider does not
    /// declare one: a ball and a capsule meet things with their own curve, a
    /// box and a hull with a corner rounded by [`CORNER_ROUNDING`].
    pub fn default_bluntness(&self) -> f32 {
        match self {
            ColliderShape::Sphere { radius } | ColliderShape::Capsule { radius, .. } => *radius,
            ColliderShape::Box { .. }
            | ColliderShape::ConvexHull { .. }
            | ColliderShape::Surface { .. } => CORNER_ROUNDING,
        }
    }

    /// Compute the mass from shape and density.
    pub fn compute_mass(&self, density: f32) -> f32 {
        match self {
            ColliderShape::Sphere { radius } => {
                let volume = (4.0 / 3.0) * std::f32::consts::PI * radius.powi(3);
                volume * density
            }
            ColliderShape::Box { half_extents } => {
                let volume = 8.0 * half_extents.x * half_extents.y * half_extents.z;
                volume * density
            }
            ColliderShape::Capsule {
                half_height,
                radius,
            } => {
                let r = *radius;
                let cyl_h = 2.0 * (half_height - r);
                let pi = std::f32::consts::PI;
                let volume = pi * r * r * (cyl_h + (4.0 / 3.0) * r);
                volume * density
            }
            ColliderShape::ConvexHull { hull } => hull.compute_volume() * density,
            ColliderShape::Surface { .. } => {
                unreachable!("a triangle surface has no volume: its bulk declares its mass")
            }
        }
    }

    /// Compute the local inertia tensor given mass.
    pub fn compute_inertia(&self, mass: f32) -> Matrix3<f32> {
        match self {
            ColliderShape::Sphere { radius } => sphere_inertia_tensor(mass, *radius),
            ColliderShape::Box { half_extents } => box_inertia_tensor(mass, *half_extents),
            ColliderShape::Capsule {
                half_height,
                radius,
            } => capsule_inertia_tensor(mass, *half_height, *radius),
            ColliderShape::ConvexHull { hull } => hull.compute_inertia(mass),
            ColliderShape::Surface { .. } => {
                unreachable!("a triangle surface has no volume: its bulk declares its inertia")
            }
        }
    }

    /// Area of the shape's shadow on a plane perpendicular to `direction`, a
    /// unit vector in the shape's own frame: the area it presents to a flow
    /// along it.
    pub fn projected_area(&self, direction: Vector3<f32>) -> f32 {
        match self {
            ColliderShape::Sphere { radius } => std::f32::consts::PI * radius * radius,
            ColliderShape::Box { half_extents: h } => {
                4.0 * (h.y * h.z * direction.x.abs()
                    + h.x * h.z * direction.y.abs()
                    + h.x * h.y * direction.z.abs())
            }
            ColliderShape::Capsule {
                half_height,
                radius,
            } => {
                // The caps' disc, and the cylinder's rectangle foreshortened
                // by how far the flow is off its axis.
                let cylinder = 2.0 * (half_height - radius).max(0.0);
                let across_axis = direction.cross(&Vector3::y()).norm();
                std::f32::consts::PI * radius * radius + 2.0 * radius * cylinder * across_axis
            }
            ColliderShape::ConvexHull { hull } => hull.projected_area(direction),
            ColliderShape::Surface { .. } => {
                unreachable!("a triangle surface is never an envelope: its bulk declares one")
            }
        }
    }

    /// Get the bounding radius of the shape.
    pub fn bounding_radius(&self) -> f32 {
        match self {
            ColliderShape::Sphere { radius } => *radius,
            ColliderShape::Box { half_extents } => half_extents.norm(),
            ColliderShape::Capsule { half_height, .. } => *half_height,
            ColliderShape::ConvexHull { hull } => hull.bounding_radius,
            ColliderShape::Surface { surface } => surface.reach(),
        }
    }

    /// Get the XZ footprint radius of the shape on a horizontal surface.
    pub fn footprint_radius(&self) -> f32 {
        match self {
            ColliderShape::Sphere { radius } => *radius,
            ColliderShape::Box { half_extents } => {
                (half_extents.x * half_extents.x + half_extents.z * half_extents.z).sqrt()
            }
            ColliderShape::Capsule { radius, .. } => *radius,
            ColliderShape::ConvexHull { hull } => hull.bounding_radius,
            ColliderShape::Surface { surface } => surface.reach(),
        }
    }

    /// Whether a collider of this shape stops what comes to it, be it a body,
    /// a cast or a ray, on a body that is static or not. A convex shape always
    /// does. A triangle surface does only on a static body, its triangles
    /// taken where they stand with no motion of their own; on any other body
    /// it is passed through.
    pub fn stops_others(&self, body_is_static: bool) -> bool {
        body_is_static || !self.is_surface()
    }

    /// Whether this is a triangle surface, which no convex routine takes.
    pub fn is_surface(&self) -> bool {
        matches!(self, ColliderShape::Surface { .. })
    }
}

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
    pub fn sphere(radius: f32) -> Self {
        Self {
            shape: ColliderShape::Sphere { radius },
            offset: Isometry3::identity(),
            density: 1000.0,
            material: ColliderMaterial::default(),
            bulk: None,
            bluntness: None,
        }
    }

    pub fn box_shape(half_extents: Vector3<f32>) -> Self {
        Self {
            shape: ColliderShape::Box { half_extents },
            offset: Isometry3::identity(),
            density: 1000.0,
            material: ColliderMaterial::default(),
            bulk: None,
            bluntness: None,
        }
    }

    pub fn convex_hull(hull: Arc<ConvexHull>) -> Self {
        Self {
            shape: ColliderShape::ConvexHull { hull },
            offset: Isometry3::identity(),
            density: 1000.0,
            material: ColliderMaterial::default(),
            bulk: None,
            bluntness: None,
        }
    }

    pub fn capsule(half_height: f32, radius: f32) -> Self {
        Self {
            shape: ColliderShape::Capsule {
                half_height,
                radius,
            },
            offset: Isometry3::identity(),
            density: 1000.0,
            material: ColliderMaterial::default(),
            bulk: None,
            bluntness: None,
        }
    }

    /// A collider that meets the world as `surface` and is, to everything
    /// else, `hull` at `density`: the hull weighs it, and is what fluids and
    /// blasts see of it. Both are in the collider's frame. Its density is
    /// the hull's and is not set again by [`Self::density`].
    pub fn surface(surface: Arc<TriangleSurface>, hull: Arc<ConvexHull>, density: f32) -> Self {
        let hull = Volume::centred(ColliderShape::ConvexHull { hull });
        Self {
            shape: ColliderShape::Surface { surface },
            offset: Isometry3::identity(),
            density,
            material: ColliderMaterial::default(),
            bulk: Some(BulkShape::solid(hull, density)),
            bluntness: None,
        }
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

    /// Set a custom friction law (e.g. `FrictionModel::AxisBiased`).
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
    /// Its declared mass parts' total, or else its shape's at its density.
    mass: f32,
    /// Inertia about the collider's origin, in its frame: its declared mass
    /// parts', or else its shape's.
    local_inertia: Matrix3<f32>,
    /// What weighs it and what fluids and blasts see of it, in its frame,
    /// where that is not its shape. `None` for almost every collider. Read
    /// through the body's `mass_parts` and `envelope`, which fall back to
    /// the shape.
    bulk: Option<Box<BulkShape>>,
    /// Its body's filter ([`super::RigidBody::filter`]), carried here for
    /// the narrowphase and casts, which meet colliders.
    filter: CollisionFilter,
    /// Radius of its sharpest feature, m.
    bluntness: f32,
}

impl Collider {
    /// A collider of `desc`, for a body filtered by `filter`.
    ///
    /// Panics for a triangle surface whose bulk does not declare both its
    /// mass and its envelope: a surface has neither of its own.
    pub(crate) fn new(desc: ColliderDesc, filter: CollisionFilter) -> Self {
        if desc.shape.is_surface() {
            let hull_beside = desc
                .bulk
                .as_ref()
                .is_some_and(|b| b.mass().is_some() && b.declares_envelope());
            assert!(
                hull_beside,
                "a triangle-surface collider needs a bulk declaring its mass and envelope \
                 (ColliderDesc::surface gives it its hull)"
            );
        }
        let declared = desc
            .bulk
            .as_ref()
            .and_then(|b| Some((b.mass()?, b.inertia()?)));
        let (mass, local_inertia) = declared.unwrap_or_else(|| {
            let mass = desc.shape.compute_mass(desc.density);
            (mass, desc.shape.compute_inertia(mass))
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

    /// What the collider weighs: its declared mass parts' total if its bulk
    /// declares any, its shape's at its density otherwise.
    pub fn mass(&self) -> f32 {
        self.mass
    }

    /// Its inertia about its origin, in its frame: its declared mass parts'
    /// if its bulk declares any, its shape's otherwise.
    pub fn local_inertia(&self) -> &Matrix3<f32> {
        &self.local_inertia
    }

    /// The bulk declared apart from its shape, if any.
    pub fn bulk(&self) -> Option<&BulkShape> {
        self.bulk.as_deref()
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

    /// The collider's shape where it stands in the world, its body placed at
    /// `body_position` and `body_rotation`.
    pub fn view(
        &self,
        body_position: Point3<f32>,
        body_rotation: UnitQuaternion<f32>,
    ) -> ShapeView<'_> {
        let placed = self.world_transform(body_position, body_rotation);
        ShapeView {
            center: Point3::from(placed.translation.vector),
            rotation: placed.rotation,
            shape: &self.shape,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f32::consts::PI;

    use super::*;
    use crate::collision::convex_hull::cube_hull;
    use crate::collision::SurfaceId;
    use crate::debug::DebugLines;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::{
        Hit, PhysicsConfig, PhysicsWorld, RigidBodyDesc, SequentialStepper, Stepper,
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
        let body = world.create_body(RigidBodyDesc::dynamic());
        let handle = world
            .attach_collider(body, surface_collider(half, 2000.0))
            .unwrap();

        let hull = ColliderShape::ConvexHull {
            hull: Arc::new(cube_hull(half)),
        };
        let mass = hull.compute_mass(2000.0);
        let collider = world.collider(handle).unwrap();
        assert!(collider.shape().is_surface());
        assert!((collider.mass() - mass).abs() < 1e-3 * mass);
        let inertia = hull.compute_inertia(mass);
        assert!((collider.local_inertia() - inertia).norm() < 1e-3 * inertia.norm());
        assert!((world.body(body).unwrap().mass() - mass).abs() < 1e-3 * mass);
        let envelope: Vec<_> = world.envelope(body).collect();
        assert_eq!(envelope.len(), 1);
        assert!(matches!(
            envelope[0].shape,
            ColliderShape::ConvexHull { .. }
        ));
        assert!((collider.shape().bounding_radius() - half.norm()).abs() < 1e-6);
    }

    #[test]
    #[should_panic(expected = "needs a bulk declaring its mass and envelope")]
    fn a_surface_collider_without_its_hull_is_refused() {
        let half = Vector3::repeat(0.5);
        let mut desc = surface_collider(half, 1000.0);
        desc.bulk = None;
        let mut world = PhysicsWorld::default();
        let body = world.create_body(RigidBodyDesc::dynamic());
        world.attach_collider(body, desc);
    }

    #[test]
    #[should_panic(expected = "needs a bulk declaring its mass and envelope")]
    fn a_surface_collider_whose_bulk_leaves_its_mass_to_it_is_refused() {
        let half = Vector3::repeat(0.5);
        let hull = Volume::centred(ColliderShape::ConvexHull {
            hull: Arc::new(cube_hull(half)),
        });
        let desc = surface_collider(half, 1000.0).bulk(BulkShape::displacing(vec![hull]));
        let mut world = PhysicsWorld::default();
        let body = world.create_body(RigidBodyDesc::dynamic());
        world.attach_collider(body, desc);
    }

    #[test]
    #[should_panic(expected = "a triangle surface is not a volume")]
    fn a_surface_is_not_a_volume() {
        Volume::centred(ColliderShape::Surface {
            surface: box_surface(Vector3::repeat(0.5)),
        });
    }

    /// A surface on a static body holds up a ball dropped on it, and the
    /// blow is a hit on that body; a surface on a body that can move makes
    /// no contacts, so a loose one falls through the ground, struck by
    /// nothing; and nothing on the way refuses either.
    #[test]
    fn a_surface_in_a_stepped_world_makes_contacts_only_where_it_cannot_move() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let held =
            world.create_body(RigidBodyDesc::static_body().position(Point3::new(0.0, 3.0, 0.0)));
        world.attach_collider(held, surface_collider(Vector3::new(2.0, 0.5, 2.0), 2500.0));
        let ball =
            world.create_body(RigidBodyDesc::dynamic().position(Point3::new(-1.0, 5.0, 0.0)));
        world.attach_collider(ball, ColliderDesc::sphere(0.1).restitution(0.0));
        world.wake_body(ball);
        let loose =
            world.create_body(RigidBodyDesc::dynamic().position(Point3::new(10.0, 1.0, 0.0)));
        world.attach_collider(loose, surface_collider(Vector3::repeat(0.4), 2500.0));
        world.wake_body(loose);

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
            assert!(!world.hits().iter().any(|h| names(h, loose)));
        }
        assert!(held_struck, "the ball's landing is a hit on the held body");
        let y = world.body(ball).unwrap().position().y;
        assert!(
            (y - 3.6).abs() < 0.02,
            "the ball rests on the held surface's top, 3.5 m up: at {y}"
        );
        let y = world.body(loose).unwrap().position().y;
        assert!(
            y < -1.0,
            "the loose surface fell through the ground, at {y}"
        );
    }

    #[test]
    fn a_box_presents_one_face_head_on_and_more_obliquely() {
        let shape = ColliderShape::Box {
            half_extents: Vector3::new(1.0, 0.5, 0.25),
        };
        assert!((shape.projected_area(Vector3::x()) - 0.5).abs() < 1e-6);
        assert!((shape.projected_area(Vector3::z()) - 2.0).abs() < 1e-6);
        let diagonal = Vector3::new(1.0, 0.0, 1.0).normalize();
        assert!((shape.projected_area(diagonal) - 2.5 / 2f32.sqrt()).abs() < 1e-5);
    }

    #[test]
    fn a_hull_presents_the_same_area_as_the_box_it_is() {
        let half = Vector3::new(1.0, 0.5, 0.25);
        let hull = ColliderShape::ConvexHull {
            hull: Arc::new(cube_hull(half)),
        };
        let solid = ColliderShape::Box { half_extents: half };
        for direction in [
            Vector3::x(),
            Vector3::y(),
            Vector3::new(1.0, 2.0, -3.0).normalize(),
        ] {
            let (a, b) = (
                hull.projected_area(direction),
                solid.projected_area(direction),
            );
            assert!((a - b).abs() < 1e-5, "{direction:?}: hull {a}, box {b}");
        }
    }

    #[test]
    fn a_capsule_end_on_presents_its_disc_and_side_on_its_outline() {
        let shape = ColliderShape::Capsule {
            half_height: 0.5,
            radius: 0.2,
        };
        assert!((shape.projected_area(Vector3::y()) - PI * 0.04).abs() < 1e-6);
        let side = PI * 0.04 + 0.4 * 0.6;
        assert!((shape.projected_area(Vector3::x()) - side).abs() < 1e-6);
    }
}
