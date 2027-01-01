//! The convex shapes a solid can have.

use std::sync::Arc;

use nalgebra::{Matrix3, Point3, Vector3};

use super::convex_hull::cube_hull;
use super::solid_inertia::{box_inertia_tensor, capsule_inertia_tensor, sphere_inertia_tensor};
use super::ConvexHull;

/// A convex solid, in its own frame: something with a volume to weigh, a
/// shadow for a flow to see and a support point in every direction.
#[derive(Debug, Clone)]
pub enum ConvexShape {
    /// A sphere centered at the origin.
    Sphere { radius: f32 },
    /// An oriented box (rectangular prism) centered at the origin.
    Box { half_extents: Vector3<f32> },
    /// A capsule (cylinder + hemisphere caps) along the Y axis.
    /// `half_height` includes the caps; total height = `2 * half_height`.
    Capsule { half_height: f32, radius: f32 },
    /// A convex hull defined by pre-computed vertices and faces.
    /// `Arc` because hull data is potentially large and shared across clones.
    Hull { hull: Arc<ConvexHull> },
}

impl ConvexShape {
    /// How much space it fills, m³.
    pub fn volume(&self) -> f32 {
        match self {
            ConvexShape::Sphere { radius } => (4.0 / 3.0) * std::f32::consts::PI * radius.powi(3),
            ConvexShape::Box { half_extents } => {
                8.0 * half_extents.x * half_extents.y * half_extents.z
            }
            ConvexShape::Capsule {
                half_height,
                radius,
            } => {
                let r = *radius;
                let cyl_h = 2.0 * (half_height - r);
                let pi = std::f32::consts::PI;
                pi * r * r * (cyl_h + (4.0 / 3.0) * r)
            }
            ConvexShape::Hull { hull } => hull.compute_volume(),
        }
    }

    /// It as a hull, if it can be one: a sphere and a capsule have no flat
    /// faces, and a box may be too thin for its length.
    pub fn to_hull(&self) -> Option<Arc<ConvexHull>> {
        match self {
            ConvexShape::Box { half_extents } => {
                ConvexHull::is_stout(half_extents).then(|| Arc::new(cube_hull(*half_extents)))
            }
            ConvexShape::Hull { hull } => Some(hull.clone()),
            ConvexShape::Sphere { .. } | ConvexShape::Capsule { .. } => None,
        }
    }

    /// How far outside it `point` is, m: zero inside. Off a hull's edges and
    /// corners, no more than how far it is past the face it is furthest past.
    pub fn distance_to(&self, point: Point3<f32>) -> f32 {
        let outside = match self {
            ConvexShape::Sphere { radius } => point.coords.norm() - radius,
            ConvexShape::Box { half_extents } => (point.coords.abs() - half_extents)
                .sup(&Vector3::zeros())
                .norm(),
            ConvexShape::Capsule {
                half_height,
                radius,
            } => {
                let reach = (half_height - radius).max(0.0);
                let on_axis = Vector3::y() * point.y.clamp(-reach, reach);
                (point.coords - on_axis).norm() - radius
            }
            ConvexShape::Hull { hull } => hull
                .faces
                .iter()
                .map(|face| {
                    let corner = hull.vertices[face.vertex_indices[0] as usize];
                    face.normal.dot(&(point.coords - corner))
                })
                .fold(f32::NEG_INFINITY, f32::max),
        };
        outside.max(0.0)
    }

    /// Compute the mass from shape and density.
    pub fn compute_mass(&self, density: f32) -> f32 {
        self.volume() * density
    }

    /// Compute the local inertia tensor given mass.
    pub fn compute_inertia(&self, mass: f32) -> Matrix3<f32> {
        match self {
            ConvexShape::Sphere { radius } => sphere_inertia_tensor(mass, *radius),
            ConvexShape::Box { half_extents } => box_inertia_tensor(mass, *half_extents),
            ConvexShape::Capsule {
                half_height,
                radius,
            } => capsule_inertia_tensor(mass, *half_height, *radius),
            ConvexShape::Hull { hull } => hull.compute_inertia(mass),
        }
    }

    /// Area of the shape's shadow on a plane perpendicular to `direction`, a
    /// unit vector in the shape's own frame: the area it presents to a flow
    /// along it.
    pub fn projected_area(&self, direction: Vector3<f32>) -> f32 {
        match self {
            ConvexShape::Sphere { radius } => std::f32::consts::PI * radius * radius,
            ConvexShape::Box { half_extents: h } => {
                4.0 * (h.y * h.z * direction.x.abs()
                    + h.x * h.z * direction.y.abs()
                    + h.x * h.y * direction.z.abs())
            }
            ConvexShape::Capsule {
                half_height,
                radius,
            } => {
                // The caps' disc, and the cylinder's rectangle foreshortened
                // by how far the flow is off its axis.
                let cylinder = 2.0 * (half_height - radius).max(0.0);
                let across_axis = direction.cross(&Vector3::y()).norm();
                std::f32::consts::PI * radius * radius + 2.0 * radius * cylinder * across_axis
            }
            ConvexShape::Hull { hull } => hull.projected_area(direction),
        }
    }

    /// Get the bounding radius of the shape.
    pub fn bounding_radius(&self) -> f32 {
        match self {
            ConvexShape::Sphere { radius } => *radius,
            ConvexShape::Box { half_extents } => half_extents.norm(),
            ConvexShape::Capsule { half_height, .. } => *half_height,
            ConvexShape::Hull { hull } => hull.bounding_radius,
        }
    }

    /// Get the XZ footprint radius of the shape on a horizontal surface.
    pub fn footprint_radius(&self) -> f32 {
        match self {
            ConvexShape::Sphere { radius } => *radius,
            ConvexShape::Box { half_extents } => {
                (half_extents.x * half_extents.x + half_extents.z * half_extents.z).sqrt()
            }
            ConvexShape::Capsule { radius, .. } => *radius,
            ConvexShape::Hull { hull } => hull.bounding_radius,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f32::consts::PI;

    use super::*;
    use crate::collision::convex_hull::cube_hull;

    /// Every shape is as far from a point as its nearest face is, and no way
    /// from one inside it.
    #[test]
    fn a_point_is_as_far_from_a_shape_as_from_its_nearest_face() {
        let half_extents = Vector3::repeat(0.5);
        let shapes = [
            ConvexShape::Sphere { radius: 0.5 },
            ConvexShape::Box { half_extents },
            ConvexShape::Capsule {
                half_height: 0.5,
                radius: 0.2,
            },
            ConvexShape::Hull {
                hull: Arc::new(cube_hull(half_extents)),
            },
        ];
        for shape in &shapes {
            assert_eq!(shape.distance_to(Point3::origin()), 0.0, "{shape:?}");
            let above = shape.distance_to(Point3::new(0.0, 2.0, 0.0));
            assert!((above - 1.5).abs() < 1e-5, "{shape:?}: {above}");
        }
        let beside = shapes[2].distance_to(Point3::new(1.0, 0.25, 0.0));
        assert!((beside - 0.8).abs() < 1e-5, "{beside}");
    }

    #[test]
    fn a_box_presents_one_face_head_on_and_more_obliquely() {
        let shape = ConvexShape::Box {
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
        let hull = ConvexShape::Hull {
            hull: Arc::new(cube_hull(half)),
        };
        let solid = ConvexShape::Box { half_extents: half };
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
        let shape = ConvexShape::Capsule {
            half_height: 0.5,
            radius: 0.2,
        };
        assert!((shape.projected_area(Vector3::y()) - PI * 0.04).abs() < 1e-6);
        let side = PI * 0.04 + 0.4 * 0.6;
        assert!((shape.projected_area(Vector3::x()) - side).abs() < 1e-6);
    }
}
