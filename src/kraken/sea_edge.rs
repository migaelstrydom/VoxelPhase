//! Where the sea ends: the map's edges that open onto it. Past them water is
//! drawn, and there is none.

use nalgebra::{Point3, Vector3};

use crate::collision::AABB;
use crate::water::field::{SeaBoundary, WaterField};
use crate::water::geometry::COLUMN_SIZE;

/// The ways out of the map, in the order `SeaBoundary::open` gives its edges.
const OUTWARD: [Vector3<f32>; 4] = [
    Vector3::new(1.0, 0.0, 0.0),
    Vector3::new(0.0, 0.0, 1.0),
    Vector3::new(-1.0, 0.0, 0.0),
    Vector3::new(0.0, 0.0, -1.0),
];

/// The map's edges that open onto the sea.
#[derive(Debug, Clone, Copy)]
pub struct SeaEdge {
    map: AABB,
    sea: SeaBoundary,
}

/// How a point lies to the nearest open edge.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Offing {
    /// How far inside the edge it is, m; negative beyond it.
    pub distance: f32,
    /// The way out over the edge: level, unit length.
    pub outward: Vector3<f32>,
}

impl SeaEdge {
    /// The edges of `field`'s sea, if it has one, where its water ends: the
    /// terrain's own bounds run on to the end of a chunk.
    pub fn of(field: &WaterField) -> Option<Self> {
        let sea = field.sea()?;
        let (first, last) = field.graph().occupied_bounds()?;
        let corner =
            |i: i32, k: i32| Point3::new(i as f32 * COLUMN_SIZE, sea.level, k as f32 * COLUMN_SIZE);
        let map = AABB::new(corner(first.i, first.k), corner(last.i + 1, last.k + 1));
        Some(Self::new(map, sea))
    }

    /// The sea's level, world y.
    pub fn level(&self) -> f32 {
        self.sea.level
    }

    /// The open edges of the `sea` round `map`.
    fn new(map: AABB, sea: SeaBoundary) -> Self {
        Self { map, sea }
    }

    /// How `point` lies to the nearest open edge, or `None` if none is open.
    pub fn offing(&self, point: Point3<f32>) -> Option<Offing> {
        let corners = [self.map.max, self.map.max, self.map.min, self.map.min];
        OUTWARD
            .iter()
            .zip(corners)
            .zip(self.sea.open)
            .filter(|(_, open)| *open)
            .map(|((&outward, corner), _)| Offing {
                distance: (corner - point).dot(&outward),
                outward,
            })
            .min_by(|a, b| a.distance.total_cmp(&b.distance))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::level::{create_level_water, resolve_placements, Level};
    use crate::level_check::build_terrain;

    /// The edge is where the water ends, on a map that ends partway through a
    /// chunk.
    #[test]
    fn the_sea_ends_where_its_water_does() {
        let mut level: Level = ron::from_str(
            r#"Level(
                name: "A square of sea",
                segments: [(
                    name: "sea",
                    terrain: Terrain(
                        voxel_size: 0.5,
                        bounds: (min: (-21.0, -12.0, -21.0), max: (21.0, 4.0, 21.0)),
                        base_height: -6.0,
                        features: [],
                    ),
                )],
                placements: [Root(segment: "sea")],
                player_spawn: (0.0, 0.0, 0.0),
                water: Some((ocean: Some((level: 0.0)))),
            )"#,
        )
        .expect("the level parses");
        level.frames = resolve_placements(&level).expect("its placement resolves");
        let terrain = build_terrain(&level);
        let water = create_level_water(&level, &terrain).expect("it has a sea");
        let edge = SeaEdge::of(water.field()).expect("its sea has an edge");

        for outward in OUTWARD {
            let wet = |out: f32| {
                let at = Point3::from(outward * out + Vector3::new(0.1, -0.5, 0.1));
                water.query().sample(at).is_some()
            };
            let to_edge = edge.offing(Point3::from(outward * 10.0)).unwrap();
            assert_eq!(to_edge.outward, outward);
            let ends = 10.0 + to_edge.distance;
            assert!(wet(ends - 1.0), "dry short of {ends} m, {outward:?}");
            assert!(!wet(ends + 1.0), "wet past {ends} m, {outward:?}");
        }
    }

    fn edge(open: [bool; 4]) -> SeaEdge {
        let map = AABB::new(
            Point3::new(-10.0, -5.0, -20.0),
            Point3::new(10.0, 5.0, 20.0),
        );
        SeaEdge::new(map, SeaBoundary { level: 0.0, open })
    }

    #[test]
    fn the_nearest_open_edge_is_found_on_every_side() {
        let island = edge([true; 4]);
        for (point, distance, outward) in [
            (Point3::new(7.0, 0.0, 0.0), 3.0, Vector3::x()),
            (Point3::new(-8.0, 0.0, 1.0), 2.0, -Vector3::x()),
            (Point3::new(0.0, 0.0, 16.0), 4.0, Vector3::z()),
            (Point3::new(0.0, 0.0, -21.0), -1.0, -Vector3::z()),
        ] {
            let offing = island.offing(point).unwrap();
            assert!((offing.distance - distance).abs() < 1e-5, "{point:?}");
            assert_eq!(offing.outward, outward);
        }
    }

    #[test]
    fn a_closed_edge_is_no_edge_of_the_sea() {
        let coast = edge([false, false, false, true]);
        let offing = coast.offing(Point3::new(9.0, 0.0, 0.0)).unwrap();
        assert_eq!(offing.outward, -Vector3::z());
        assert_eq!(edge([false; 4]).offing(Point3::origin()), None);
    }
}
