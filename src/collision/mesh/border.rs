//! Where a patch's surface runs on into another surface: the seams round a
//! tile of a larger surface, each tile met by itself.
//!
//! Past a seam the surface is the neighbour's to meet, and it is met there,
//! in a manifold of its own. What a tile would make of it alone is a brink:
//!
//! ```text
//!        ●  ← over the neighbour: nearest this tile at the seam, but held
//!   ▓▓▓▓▓│░░░░░  up by the neighbour's face, square to it
//!    tile │ neighbour
//! ```

use nalgebra::{Point3, Vector3};
use smallvec::SmallVec;

use crate::collision::mesh::seam_filter::ContactEdge;
use crate::collision::segment::closest_point_on_segment;

/// How near a seam a point is on it, m.
const ON_SEAM: f32 = 1e-4;

/// What is known of the surfaces a patch runs on into. Empty for a patch of
/// a mesh that is all one surface.
#[derive(Debug, Clone, Default)]
pub struct Border {
    /// The patch's edges with a triangle of another surface across them,
    /// flat or creased.
    pub seams: SmallVec<[ContactEdge; 4]>,
    /// The creases of the bordering triangles, for a crease of the patch to
    /// be followed on over a seam. Not contact features.
    pub creases: SmallVec<[ContactEdge; 4]>,
}

impl Border {
    /// Whether a shape met at `point`, `towards` it from there, is past a
    /// seam and over what lies across it, which meets it instead.
    pub fn leads_on(&self, point: Point3<f32>, towards: &Vector3<f32>) -> bool {
        self.seams.iter().any(|seam| {
            let into_neighbour = seam
                .normal_b
                .map(|normal_b| (seam.b - seam.a).cross(&normal_b));
            into_neighbour.is_some_and(|into| towards.dot(&into) > 0.0)
                && (closest_point_on_segment(point, seam.a, seam.b) - point).norm() < ON_SEAM
        })
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Isometry3, UnitQuaternion};

    use crate::collision::mesh::capsule_patch::capsule_patch_manifold;
    use crate::collision::mesh::crease_edges::{convex_creases, PatchRidges};
    use crate::collision::mesh::obb_patch::obb_patch_manifold;
    use crate::collision::mesh::seam_filter::{filter_patch, FilteredPatch, COPLANAR_DOT};
    use crate::collision::mesh::sphere_patch::sphere_patch_manifold;
    use crate::collision::obb::Obb;
    use crate::collision::{Facet, SurfaceId, TriangleSurface, AABB};

    use super::*;

    const MARGIN: f32 = 0.02;

    /// A strip of flat ground 1 m wide along x, its tile ending in a seam at
    /// x = 0 and its neighbour's triangles known beyond, or a brink there.
    fn strip(runs_on: bool) -> FilteredPatch {
        let at = |x: f32, z: f32| Point3::new(x, 0.0, z);
        let corners_at = [
            at(-1.0, -0.5),
            at(-1.0, 0.5),
            at(0.0, 0.5),
            at(0.0, -0.5),
            at(1.0, 0.5),
            at(1.0, -0.5),
        ];
        let facets = |of: [[u32; 3]; 2]| of.map(|corners| Facet::by_corners(&corners_at, corners));
        let beyond = facets([[3, 2, 4], [3, 4, 5]]);
        let tile = TriangleSurface::bordered(
            &corners_at,
            &facets([[0, 1, 2], [0, 2, 3]]),
            if runs_on { &beyond } else { &[] },
            SurfaceId::UNSPECIFIED,
        );
        let round = AABB::from_center_half_extents(Point3::origin(), Vector3::repeat(2.0));
        filter_patch(&tile.patch(&round, &Isometry3::identity()), COPLANAR_DOT)
    }

    /// Just past the seam each is the neighbour's to meet; past a brink the
    /// same place is the tile's edge.
    #[test]
    fn what_is_over_the_neighbour_is_left_to_it() {
        let turn = UnitQuaternion::from_euler_angles(0.0, 0.0, 0.5);
        let cube = Obb::new(
            Point3::new(0.05, 0.141, 0.0),
            turn,
            Vector3::new(0.1, 0.1, 0.1),
        );
        for (runs_on, contacts) in [(true, 0), (false, 1)] {
            let patch = strip(runs_on);
            let ball = Point3::new(0.05, 0.09, 0.0);
            let met = [
                sphere_patch_manifold(ball, 0.1, &patch, MARGIN),
                capsule_patch_manifold(
                    ball - Vector3::z() * 0.2,
                    ball + Vector3::z() * 0.2,
                    0.1,
                    &patch,
                    MARGIN,
                ),
                obb_patch_manifold(&cube, &patch, MARGIN),
            ];
            for (shape, manifold) in ["ball", "capsule", "cube"].iter().zip(&met) {
                let count = manifold.points.len().min(1);
                assert_eq!(count, contacts, "{shape}, running on: {runs_on}");
            }
        }
    }

    #[test]
    fn what_is_over_the_tile_is_its_own() {
        let patch = strip(true);
        let met = sphere_patch_manifold(Point3::new(-0.05, 0.09, 0.0), 0.1, &patch, MARGIN);
        assert_eq!(met.points.len(), 1);
        assert!(met.points[0].normal.y > 0.999);
    }

    /// A ridge along x, cut across at x = 0 and again at x = 1: from the
    /// tile's piece of it the crease runs on over the seam.
    #[test]
    fn a_crease_runs_on_over_a_seam() {
        let at = |x: f32, y: f32, z: f32| Point3::new(x, y, z);
        let corners: Vec<Point3<f32>> = [-1.0, 0.0, 1.0]
            .into_iter()
            .flat_map(|x| [at(x, 0.0, -1.0), at(x, 1.0, 0.0), at(x, 0.0, 1.0)])
            .collect();
        // The two slopes between one cut and the next.
        let slopes = |k: u32| {
            let [a, b, c, d, e, f] = [0, 1, 2, 3, 4, 5].map(|i| 3 * k + i);
            [[a, b, e], [a, e, d], [b, c, f], [b, f, e]]
                .map(|slope| Facet::by_corners(&corners, slope))
        };
        let round = AABB::from_center_half_extents(Point3::origin(), Vector3::repeat(2.0));
        for (beyond, end) in [(&slopes(1)[..], 1.0), (&[][..], 0.0)] {
            let tile =
                TriangleSurface::bordered(&corners, &slopes(0), beyond, SurfaceId::UNSPECIFIED);
            let patch = filter_patch(&tile.patch(&round, &Isometry3::identity()), COPLANAR_DOT);
            let crease = convex_creases(&patch)
                .find(|crease| crease.edge.a.y == 1.0 && crease.edge.b.y == 1.0)
                .expect("the tile's piece of the ridge");
            let run = PatchRidges::of(&patch).straight_run(crease.edge);
            assert_eq!(run, [at(-1.0, 1.0, 0.0), at(end, 1.0, 0.0)]);
        }
    }
}
