//! How well a boulder collides as what it draws, and what its hulls start in.

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, Vector3};

use crate::collision::discrete::gjk::hulls_overlap;
use crate::collision::{ConvexHull, ConvexShape, Triangle, AABB};
use crate::fit::{gauge, Collided, Drawn, Shapes};
use crate::physics::StaticGeometry;
use crate::rubble::{deepest_in, Boulder};
use crate::sensing::ProbeTarget;
use crate::terrain::TerrainWorld;

/// How far apart surfaces are sampled, m.
const SPACING: f32 = 0.05;
/// How far what is drawn and what collides must part to be seen, m.
const SHOWS: f32 = 0.05;

/// The most of a boulder's look that may show bare of its hulls, and of its
/// hulls that may show off its look: a little over the most any scenario's
/// boulder has. A hull spanning a concave cell floats off it most; `garden_hill`
/// cuts one at 40.4% (`docs/terrain_rubble/ISSUES.md`, R48).
const MOST_BARE: f32 = 0.25;
const MOST_FLOATING: f32 = 0.45;
/// The most a run's boulders may be bare on average. Boulders that collided as
/// bevelled boxes, 5 to 10 cm inside what was drawn, were bare by half.
const MOST_BARE_ON_AVERAGE: f32 = 0.10;

/// How far a boulder's hulls and what is drawn of it stray from each other.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fit {
    /// The furthest its hulls stand outside what is drawn, m: what rests on it
    /// floats by that much.
    pub proud: f32,
    /// The furthest what is drawn stands outside its hulls, m: what it rests
    /// on is sunk into by that much.
    pub sunk: f32,
    /// The share of its hulls' surface far enough outside what is drawn to
    /// show.
    pub floating: f32,
    /// The share of what is drawn far enough outside its hulls to show.
    pub bare: f32,
}

impl Fit {
    pub fn of(boulder: &Boulder) -> Self {
        let at = |i: u32| boulder.mesh.origin + boulder.mesh.vertices[i as usize].pos;
        let triangles = boulder
            .mesh
            .indices
            .chunks_exact(3)
            .map(|t| Triangle::new(at(t[0]), at(t[1]), at(t[2])));
        let drawn = Drawn::new(triangles.collect());
        let placed = Placed::of(boulder).hulls;
        let shapes = Shapes::new(
            placed
                .into_iter()
                .map(|(frame, hull)| (frame, ConvexShape::Hull { hull })),
        );
        let worst = gauge(&drawn, &shapes, SPACING);
        let hulls = shapes.surface(SPACING);
        let look = drawn.surface(SPACING);
        Self {
            proud: worst.proud,
            sunk: worst.sunk,
            floating: share_that_shows(hulls.iter().map(|p| drawn.outside(p.at))),
            bare: share_that_shows(look.iter().map(|p| shapes.outside(p.at))),
        }
    }
}

/// How the boulders that fit as `fits` stray further than they may, if they do.
pub(super) fn strays(fits: &[Fit]) -> Option<String> {
    let most = |of: fn(&Fit) -> f32| fits.iter().map(of).fold(0.0, f32::max);
    let (bare, floating) = (most(|f| f.bare), most(|f| f.floating));
    let average = fits.iter().map(|f| f.bare).sum::<f32>() / fits.len().max(1) as f32;
    (bare > MOST_BARE || floating > MOST_FLOATING || average > MOST_BARE_ON_AVERAGE).then(|| {
        format!(
            "boulders stray from what is drawn: {:.0}% of one is bare of its hulls, {:.0}% on \
             average, and {:.0}% of one's hulls is off its look",
            100.0 * bare,
            100.0 * average,
            100.0 * floating
        )
    })
}

/// The share of distances far enough `outside` to show.
fn share_that_shows(outside: impl ExactSizeIterator<Item = f32>) -> f32 {
    let all = outside.len().max(1);
    outside.filter(|&out| out > SHOWS).count() as f32 / all as f32
}

/// A boulder's hulls where they are at the blast.
pub(super) struct Placed {
    hulls: Vec<(Isometry3<f32>, Arc<ConvexHull>)>,
}

impl Placed {
    pub fn of(boulder: &Boulder) -> Self {
        let turn = boulder.hulls.rotation;
        let hulls = boulder.hulls.hulls.iter().map(|piece| {
            let frame = Isometry3::from_parts(piece.centre.coords.into(), turn);
            (frame, Arc::new(piece.hull.clone()))
        });
        Self {
            hulls: hulls.collect(),
        }
    }

    /// How deep the surface of `ground` lies in a hull, m: 0 if it is clear.
    pub fn depth_in(&self, ground: &impl StaticGeometry) -> f32 {
        let depth = |(frame, hull): &(Isometry3<f32>, Arc<ConvexHull>)| {
            let middle = Point3::from(frame.translation.vector);
            let around =
                AABB::from_center_half_extents(middle, Vector3::repeat(hull.bounding_radius));
            ground
                .query_region_triangles(&around)
                .iter()
                .filter_map(|t| {
                    let local =
                        [t.v0, t.v1, t.v2].map(|p| frame.inverse_transform_point(&p).coords);
                    deepest_in(hull, &local)
                })
                .map(|(depth, _)| depth)
                .fold(0.0, f32::max)
        };
        self.hulls.iter().map(depth).fold(0.0, f32::max)
    }

    /// Whether a hull of it overlaps one of `other`'s.
    pub fn overlaps(&self, other: &Self) -> bool {
        self.hulls.iter().any(|(at, hull)| {
            other.hulls.iter().any(|(at_other, hull_other)| {
                let apart = (at.translation.vector - at_other.translation.vector).norm();
                apart < hull.bounding_radius + hull_other.bounding_radius
                    && hulls_overlap((at, hull), (at_other, hull_other))
            })
        })
    }
}

/// How deep a look whose vertices lie `vertices` from `origin` starts in
/// `ground`, m: how far its deepest vertex lies past the ground's surface, seen
/// from `origin`; or, if `origin` is itself in the ground, how far it lies
/// under the surface.
///
/// Seen from the middle, because a look's vertices lie on the lattice's
/// lines, as the ground's do: a vertical line through one runs along the
/// ground's triangle edges, and counting its crossings there is noise.
pub(super) fn look_depth_in(
    origin: Point3<f32>,
    vertices: impl IntoIterator<Item = Vector3<f32>>,
    ground: &TerrainWorld,
) -> f32 {
    if let Some(under) = buried(origin, ground) {
        return under;
    }
    vertices
        .into_iter()
        .filter_map(|v| {
            let reach = v.norm();
            (reach > f32::EPSILON).then(|| {
                ground
                    .raycast(origin, v / reach, reach)
                    .map_or(0.0, |hit| reach * (1.0 - hit.t))
            })
        })
        .fold(0.0, f32::max)
}

/// How far under the surface of `ground` `at` lies, or `None` if it is in the
/// open: whether a line out of it, leaning off the lattice's lines, crosses
/// the surface an odd number of times on its way out of the ground's bounds.
fn buried(at: Point3<f32>, ground: &TerrainWorld) -> Option<f32> {
    const NUDGE: f32 = 1e-4;
    let out = Vector3::new(0.23, 1.0, 0.11).normalize();
    let length = (ground.bounds().max.y - at.y).max(0.0) / out.y + 1.0;
    let mut from = at;
    let mut crossings = 0;
    let mut first = None;
    while let Some(hit) = ground.raycast(from, out, length - (from - at).norm()) {
        first.get_or_insert((hit.point - at).norm());
        crossings += 1;
        from = hit.point + out * NUDGE;
    }
    (crossings % 2 == 1).then(|| first.unwrap_or(0.0))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::level::loader::parse_level;
    use crate::level_check::build_terrain;

    /// Flat ground, its surface at y = 0.3.
    const FLAT: &str = r#"
Level(
    name: "look depth",
    segments: [(
        name: "main",
        terrain: Terrain(
            voxel_size: 0.5,
            bounds: (min: (-4.0, -4.0, -4.0), max: (4.0, 4.0, 4.0)),
            base_height: 0.3,
            material_layers: [(depth: 999.0, material: Dirt)],
            features: [],
        ),
    )],
    placements: [Root(segment: "main")],
    player_spawn: (0.0, 1.0, 0.0),
)
"#;

    /// The corners of a cube `half` across each way from its middle.
    fn cube(half: f32) -> Vec<Vector3<f32>> {
        (0..8)
            .map(|k| {
                let side = |bit: i32| if k & bit == 0 { -half } else { half };
                Vector3::new(side(1), side(2), side(4))
            })
            .collect()
    }

    /// Clear of the ground, poking into it, and buried in it: none, some,
    /// and the whole of the way from its middle to the surface. The middles
    /// lie off the lattice and the corners on it, as a look's do.
    #[test]
    fn a_look_is_gauged_by_how_deep_it_starts_in_the_ground() {
        let level = parse_level(FLAT).expect("the level parses");
        let mut ground = build_terrain(&level);
        ground.update();
        let at = |y: f32| Point3::new(0.2, y, 0.1);

        assert_eq!(look_depth_in(at(1.0), cube(0.3), &ground), 0.0);

        // The lowest corners, 0.2 m under the surface, lie 0.35 m past it
        // along the diagonals out to them.
        let poking = look_depth_in(at(0.6), cube(0.5), &ground);
        assert!((0.25..0.45).contains(&poking), "poking in by {poking} m");

        let buried = look_depth_in(at(-1.0), cube(0.3), &ground);
        assert!(buried > 1.0, "buried by {buried} m");
    }
}
