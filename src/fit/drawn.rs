//! What is drawn of a thing: the surface its colliders are held to.

use nalgebra::Point3;

use super::collided::{Collided, SurfacePoint};
use super::division::ON_CUT;
use super::triangles::Triangles;
use crate::collision::hull_split::Plane;
use crate::collision::Triangle;

/// What is drawn of one thing or one piece of it: a closed triangle mesh.
pub struct Drawn {
    solid: Triangles,
}

impl Drawn {
    /// What `triangles` draw, wound anticlockwise seen from outside.
    pub fn new(triangles: Vec<Triangle>) -> Self {
        Self {
            solid: Triangles::new(triangles),
        }
    }

    /// What is drawn, with every corner nearer than `by` behind one of
    /// `cuts`, or ahead of it, moved back to `by` behind it: a hull round
    /// it stands in from each cut by that hairline, so that two cells cut
    /// apart by a plane never collide flush against each other. Each cut
    /// faces away from what is drawn.
    pub fn stood_in(&self, cuts: &[Plane], by: f32) -> Self {
        self.with_corners(|p| {
            cuts.iter().fold(p, |p, cut| {
                let ahead = cut.distance(p.coords) + by;
                if ahead > 0.0 {
                    p - cut.normal * ahead
                } else {
                    p
                }
            })
        })
    }

    /// What is drawn, with every corner on one of `faces`, or nearer than `by`
    /// behind it, moved back to `by` behind it: [`stood_in`](Self::stood_in)
    /// from a cut that ends partway across what is drawn, which runs on ahead
    /// of its plane elsewhere.
    pub fn stood_in_where_cut(&self, faces: &[Plane], by: f32) -> Self {
        self.with_corners(|p| {
            faces.iter().fold(p, |p, cut| {
                let ahead = cut.distance(p.coords);
                if ahead > -by && ahead <= ON_CUT {
                    p - cut.normal * (ahead + by)
                } else {
                    p
                }
            })
        })
    }

    /// What is drawn, with each corner where `moved` puts it.
    fn with_corners(&self, moved: impl Fn(Point3<f32>) -> Point3<f32>) -> Self {
        Self::new(
            self.triangles()
                .iter()
                .map(|t| Triangle::new(moved(t.v0), moved(t.v1), moved(t.v2)))
                .collect(),
        )
    }

    /// How far outside the drawn solid `p` is, m; negative inside.
    pub fn outside(&self, p: Point3<f32>) -> f32 {
        self.solid.outside(p)
    }

    /// Points on it, no more than `spacing` apart, with outward normals.
    pub fn surface(&self, spacing: f32) -> Vec<SurfacePoint> {
        self.solid.surface(spacing)
    }

    /// How many of its edges are open: none, for something drawn closed.
    /// The gauge's `proud` means nothing near a hole.
    pub fn open_edges(&self) -> usize {
        self.solid.open_edges()
    }

    /// Its triangles.
    pub fn triangles(&self) -> &[Triangle] {
        self.solid.triangles()
    }

    /// The point of the drawn surface nearest `p`; `None` if nothing is
    /// drawn.
    pub fn nearest(&self, p: Point3<f32>) -> Option<Point3<f32>> {
        self.solid.nearest(p)
    }

    /// [`Self::outside`], exact only where it is more than `enough`.
    pub(super) fn outside_past(&self, p: Point3<f32>, enough: f32) -> f32 {
        self.solid.outside_past(p, enough)
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector3;

    use super::*;
    use crate::fit::box_triangles;

    #[test]
    fn what_is_drawn_stands_in_from_its_cuts_and_nowhere_else() {
        let unit = Drawn::new(box_triangles(
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 1.0),
        ));
        // Cut where its far side is, and by a plane well clear of it.
        let cuts = [
            Plane::through(Vector3::new(1.0, 0.0, 0.0), Vector3::x()),
            Plane::through(Vector3::new(0.0, 3.0, 0.0), Vector3::y()),
        ];
        let stood_in = unit.stood_in(&cuts, 0.01);
        let corners = |drawn: &Drawn| -> Vec<Point3<f32>> {
            drawn
                .triangles()
                .iter()
                .flat_map(|triangle| [triangle.v0, triangle.v1, triangle.v2])
                .collect()
        };
        // Kept in any order: each corner where it was, but those on the
        // cut, which are a hairline behind it.
        let sorted = |mut corners: Vec<Point3<f32>>| {
            corners.sort_by(|a, b| {
                (a.x, a.y, a.z)
                    .partial_cmp(&(b.x, b.y, b.z))
                    .expect("corners are finite")
            });
            corners
        };
        let expected = sorted(
            corners(&unit)
                .into_iter()
                .map(|was| Point3::new(was.x.min(0.99), was.y, was.z))
                .collect(),
        );
        for (expected, is) in expected.into_iter().zip(sorted(corners(&stood_in))) {
            assert!((expected - is).norm() < 1e-6, "{is}, not {expected}");
        }
    }
}
