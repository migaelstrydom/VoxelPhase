//! A body's colliders as what touches it meets them: a held solid's
//! triangles, and the convex solids of anything else.

use nalgebra::Point3;

use super::collided::{Collided, SurfacePoint};
use super::shapes::{Shapes, BURIED};
use super::triangles::Triangles;
use crate::collision::Triangle;

/// What a body collides as where it stands. Its tiles' triangles are taken
/// together, as one solid: a tile's own are an open shell, which has no
/// inside, and close only with its neighbours'.
pub struct Standing {
    skin: Triangles,
    solids: Shapes,
}

impl Standing {
    /// `skin`, every triangle that collides, wound anticlockwise seen from
    /// outside and closed together, and `solids`, whatever else does.
    pub fn new(skin: Vec<Triangle>, solids: Shapes) -> Self {
        Self {
            skin: Triangles::new(skin),
            solids,
        }
    }

    /// How many edges of the triangles have none on their other side: none,
    /// where nothing of the solid is missing. The gauge means nothing near a
    /// hole.
    pub fn open_edges(&self) -> usize {
        self.skin.open_edges()
    }
}

impl Collided for Standing {
    fn outside(&self, p: Point3<f32>) -> f32 {
        self.solids.outside(p).min(self.skin.outside(p))
    }

    fn outside_past(&self, p: Point3<f32>, enough: f32) -> f32 {
        let solids = self.solids.outside_past(p, enough);
        if solids <= enough {
            return solids;
        }
        solids.min(self.skin.outside_past(p, enough))
    }

    /// The surface they make together: what the solids bury of the skin, or
    /// the skin of them, is left out.
    fn surface(&self, spacing: f32) -> Vec<SurfacePoint> {
        let mut points = self.skin.surface(spacing);
        points.retain(|point| self.solids.outside(point.at) > -BURIED);
        points.extend(
            self.solids
                .surface(spacing)
                .into_iter()
                .filter(|point| self.skin.outside(point.at) > -BURIED),
        );
        points
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Isometry3;

    use super::*;
    use crate::collision::ConvexShape;
    use crate::fit::box_triangles;

    const RADIUS: f32 = 0.3;

    /// A metre block of skin, and a ball set halfway into its east face.
    fn block_and_ball() -> Standing {
        let mut skin = box_triangles(Point3::origin(), Point3::new(1.0, 1.0, 1.0));
        // Wound and closed as one solid, whatever order its tiles come in.
        skin.reverse();
        let ball = Shapes::new([(
            Isometry3::translation(1.0, 0.5, 0.5),
            ConvexShape::Sphere { radius: RADIUS },
        )]);
        Standing::new(skin, ball)
    }

    #[test]
    fn a_point_is_outside_by_the_nearer_of_skin_and_solids() {
        let both = block_and_ball();
        assert_eq!(both.open_edges(), 0);
        for (p, expected) in [
            (Point3::new(0.5, 1.2, 0.5), 0.2),
            (Point3::new(1.5, 0.5, 0.5), 0.2),
            (Point3::new(0.2, 0.5, 0.5), -0.2),
            (Point3::new(1.2, 0.5, 0.5), -0.1),
        ] {
            let outside = both.outside(p);
            assert!((outside - expected).abs() < 1e-5, "{outside} at {p}");
            let past = both.outside_past(p, 0.1);
            assert!(
                past == outside || outside.max(past) <= 0.1,
                "{past} for {outside} at {p}"
            );
        }
    }

    #[test]
    fn what_skin_and_solids_bury_of_each_other_is_not_their_surface() {
        let both = block_and_ball();
        let points = both.surface(0.05);
        let ball = Point3::new(1.0, 0.5, 0.5);
        let on_ball = |p: &SurfacePoint| ((p.at - ball).norm() - RADIUS).abs() < 1e-4;
        assert!(points.iter().any(|p| on_ball(p) && p.at.x > 1.1));
        assert!(points.iter().any(|p| !on_ball(p)));
        for point in &points {
            let on = both.outside(point.at);
            assert!(on > -BURIED - 1e-5 && on < 1e-4, "{on} at {}", point.at);
        }
    }
}
