//! A body's colliders as the gauge sees them.

use nalgebra::{Isometry3, Point3};

use super::collided::{Collided, SurfacePoint};
use super::shape_surface;
use crate::collision::{ShapeView, AABB};
use crate::physics::ColliderShape;

/// How deep inside another shape a point of a shape's surface must lie to
/// be no part of the surface they make together, m.
const BURIED: f32 = 1e-3;

/// The engine's convex shapes, each placed: together, what collides.
pub struct Shapes {
    placed: Vec<Placed>,
}

struct Placed {
    shape: ColliderShape,
    /// The shape's frame, in the frame the gauge works in.
    at: Isometry3<f32>,
    /// A box round it, in that frame.
    bounds: AABB,
}

impl Shapes {
    /// Each shape with its frame in the frame the gauge works in.
    pub fn new(placed: impl IntoIterator<Item = (Isometry3<f32>, ColliderShape)>) -> Self {
        let placed = placed
            .into_iter()
            .map(|(at, shape)| {
                let view = ShapeView {
                    center: at.translation.vector.into(),
                    rotation: at.rotation,
                    shape: &shape,
                };
                let bounds = view.query_aabb(0.0);
                Placed { shape, at, bounds }
            })
            .collect();
        Self { placed }
    }

    /// How far outside every shape but the one at `skip` the point `p` is.
    fn outside_all_but(&self, p: Point3<f32>, skip: Option<usize>) -> f32 {
        let mut nearest = f32::INFINITY;
        for (index, placed) in self.placed.iter().enumerate() {
            // Nothing in a box is nearer than the box.
            if Some(index) == skip || (placed.bounds.closest_point(p) - p).norm() >= nearest {
                continue;
            }
            let within = placed.at.inverse_transform_point(&p);
            nearest = nearest.min(shape_surface::outside(&placed.shape, within));
        }
        nearest
    }
}

impl Collided for Shapes {
    fn outside(&self, p: Point3<f32>) -> f32 {
        self.outside_all_but(p, None)
    }

    /// The surface the shapes make together: what one buries of another
    /// is left out.
    fn surface(&self, spacing: f32) -> Vec<SurfacePoint> {
        let mut points = Vec::new();
        let mut own = Vec::new();
        for (index, placed) in self.placed.iter().enumerate() {
            own.clear();
            shape_surface::surface(&placed.shape, spacing, &mut own);
            points.extend(
                own.iter()
                    .map(|point| SurfacePoint {
                        at: placed.at * point.at,
                        normal: placed.at.rotation * point.normal,
                    })
                    .filter(|point| self.outside_all_but(point.at, Some(index)) > -BURIED),
            );
        }
        points
    }
}

#[cfg(test)]
mod tests {
    use crate::collision::ConvexShape;
    use nalgebra::{UnitQuaternion, Vector3};

    use super::*;

    #[test]
    fn a_turned_box_is_measured_in_its_own_frame() {
        let quarter_turn =
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 0.5 * std::f32::consts::PI);
        let shapes = Shapes::new([(
            Isometry3::from_parts(Vector3::new(1.0, 0.0, 0.0).into(), quarter_turn),
            ColliderShape::Convex(ConvexShape::Box {
                half_extents: Vector3::new(0.5, 0.1, 0.1),
            }),
        )]);
        // Its long side stands along Y now.
        let above = shapes.outside(Point3::new(1.0, 0.75, 0.0));
        assert!((above - 0.25).abs() < 1e-5, "{above}");
        let beside = shapes.outside(Point3::new(1.3, 0.0, 0.0));
        assert!((beside - 0.2).abs() < 1e-5, "{beside}");
    }

    #[test]
    fn what_one_ball_buries_of_another_is_not_their_surface() {
        let ball = |x: f32| {
            (
                Isometry3::translation(x, 0.0, 0.0),
                ColliderShape::Convex(ConvexShape::Sphere { radius: 0.5 }),
            )
        };
        let (one, two) = (
            Shapes::new([ball(0.0)]),
            Shapes::new([ball(0.0), ball(0.6)]),
        );
        let (alone, together) = (one.surface(0.05), two.surface(0.05));
        assert!(together.len() < 2 * alone.len());
        assert!(together.len() > alone.len());
        for point in together {
            let on = two.outside(point.at);
            assert!(on < 1e-5 && on > -BURIED, "{on} at {:?}", point.at);
        }
    }
}
