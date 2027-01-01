//! Point queries against the water. Physics and gameplay see water only
//! through here.

use nalgebra::{Point3, Vector3};
use smallvec::SmallVec;

use super::buoyancy::{WaterSample as SurfaceSample, WaterSurface};
use super::falling::{FallingWater, Strike};
use super::field::{WaterField, WET_DEPTH};
use super::geometry::SpanIndex;
use super::waves::SurfaceWaves;

/// The water at a point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WaterSample {
    /// Surface height here, including swell and ripples.
    pub surface: f32,
    /// Floor the water rests on.
    pub floor: f32,
    /// Bulk velocity: the depth-averaged current.
    pub velocity: Vector3<f32>,
    /// How fast the surface rises here, m/s: the swell's heave.
    pub rise: f32,
}

/// Point queries against one [`WaterField`] and the waves over it.
#[derive(Clone, Copy)]
pub struct WaterQuery<'a> {
    field: &'a WaterField,
    waves: &'a SurfaceWaves,
    falling: &'a FallingWater,
    /// Seconds simulated: the swell's clock.
    clock: f32,
}

impl<'a> WaterQuery<'a> {
    pub fn new(
        field: &'a WaterField,
        waves: &'a SurfaceWaves,
        falling: &'a FallingWater,
        clock: f32,
    ) -> Self {
        Self {
            field,
            waves,
            falling,
            clock,
        }
    }

    /// The falling water striking a sphere at `centre` of `radius`.
    pub fn falling(&self, centre: Point3<f32>, radius: f32) -> SmallVec<[Strike; 4]> {
        self.falling.strikes(centre, radius)
    }

    /// The still level of the water at a 3D point, without swell or
    /// ripples. `None` if the point's span holds no water.
    pub fn level_at(&self, point: Point3<f32>) -> Option<f32> {
        self.field.level_at(point)
    }

    /// How deep the deepest water anywhere over or under the point is, m:
    /// under a floating island as well as on it. Zero where there is none.
    pub fn deepest_at(&self, point: Point3<f32>) -> f32 {
        self.field.deepest_at(point)
    }

    /// Water at a 3D point, or `None` if the point's span holds no water.
    ///
    /// The span is the one whose band holds the point: the air it is in, or
    /// for a point just inside the ground, the span resting on that ground.
    /// So a crate under a floating island reads the sea, and one on the
    /// island reads the island's pool. A point under the world's underside
    /// is in no span, and reads no water however much stands above it.
    pub fn sample(&self, point: Point3<f32>) -> Option<WaterSample> {
        self.sample_cell(self.field.cell_at(point)?, point)
    }

    /// The surface of the water a point in the open is under, or `None` if it
    /// is under none.
    ///
    /// [`sample`](Self::sample) reads a point within half a metre of a steep
    /// bank or a sloping roof as in the ground, and answers with what stands on
    /// top of it: the dry shore for a point under water against it, the pond
    /// over a cavern for one under its roof. This looks past the ground to the
    /// span the point is in.
    pub fn surface_over(&self, point: Point3<f32>) -> Option<f32> {
        self.sample_cell(self.field.cell_in_open(point)?, point)
            .map(|water| water.surface)
            .filter(|&surface| point.y < surface)
    }

    /// The water of `cell` at `point`, if it holds any.
    fn sample_cell(&self, cell: SpanIndex, point: Point3<f32>) -> Option<WaterSample> {
        let cells = self.field.cells();
        if cells.depth(cell) <= WET_DEPTH {
            return None;
        }
        let current = cells.velocity(cell);
        let still = cells.surface(cell) as f32;
        let depth = cells.depth(cell) as f32;
        let swell = self.waves.swell_at(still);
        let (x, z, t) = (point.x, point.z, self.clock);
        Some(WaterSample {
            surface: still + swell.height(x, z, t, depth) + self.waves.ripple_at(x, z),
            floor: cells.bed(cell),
            velocity: Vector3::new(current.x, 0.0, current.y),
            rise: swell.rise_rate(x, z, t, depth),
        })
    }
}

impl WaterSurface for WaterQuery<'_> {
    fn sample(&self, point: Point3<f32>) -> Option<SurfaceSample> {
        WaterQuery::sample(self, point).map(|s| SurfaceSample {
            surface_level: s.surface,
            floor_level: s.floor,
            velocity: s.velocity,
            surface_rise: s.rise,
        })
    }

    fn falling(&self, centre: Point3<f32>, radius: f32) -> SmallVec<[Strike; 4]> {
        WaterQuery::falling(self, centre, radius)
    }
}

#[cfg(test)]
mod tests {
    use crate::level::{resolve_placements, Level};
    use crate::level_check::build_terrain;
    use crate::terrain::TerrainWorld;
    use crate::water::WaterWorld;

    use super::*;

    /// A pond round a sheer pillar that stands out of it, and a dry cavern
    /// with a round roof under it. The pillar's sides and the cavern's roof
    /// cross the lattice's columns, so that it has open points near them in
    /// the ground.
    const LEVEL: &str = r#"
        Level(
            name: "Pond over a cavern",
            segments: [(
                name: "main",
                terrain: Terrain(
                    voxel_size: 0.5,
                    bounds: (min: (0.0, -8.0, 0.0), max: (32.0, 16.0, 32.0)),
                    base_height: 6.0,
                    material_layers: [(depth: 999.0, material: Sand)],
                    features: [Plateau(min: (8.0, 8.0), max: (24.0, 24.0), height: 0.0)],
                    volumes: [
                        Platform(center: (16.0, 6.0, 20.0), half_extents: (1.35, 1.35), thickness: 7.0, material: Sand),
                        Tunnel(center: (16.0, 12.0), direction: (1.0, 0.0), length: 10.0, radius: 2.0, depth: -3.0),
                    ],
                ),
            )],
            placements: [Root(segment: "main")],
            player_spawn: (4.0, 7.0, 4.0),
            water: Some((bodies: [Pool(seed: (16.0, 16.0), surface_level: 4.0)])),
        )
    "#;
    /// The pond's still level.
    const SURFACE: f32 = 4.0;

    /// Every point in the open of a slice across the level at `z`, between
    /// two sides and two heights, 0.1 m apart.
    fn in_the_open(
        terrain: &TerrainWorld,
        z: f32,
        x: [f32; 2],
        y: [f32; 2],
    ) -> impl Iterator<Item = Point3<f32>> + '_ {
        let steps = |[from, to]: [f32; 2]| {
            (0..((to - from) / 0.1) as usize).map(move |step| from + 0.1 * step as f32)
        };
        steps(x)
            .flat_map(move |x| steps(y).map(move |y| Point3::new(x, y, z)))
            .filter(|at| !terrain.is_mesh_solid_at(at.x, at.y, at.z))
    }

    #[test]
    fn against_a_bank_or_a_roof_a_point_is_in_what_is_round_it() {
        let mut level: Level = ron::from_str(LEVEL).expect("the pond level parses");
        level.frames = resolve_placements(&level).expect("its placement resolves");
        let terrain = build_terrain(&level);
        let water = WaterWorld::from_config(level.water.as_ref().unwrap(), &terrain);
        let surface_over = |at| water.query().surface_over(at);

        for at in in_the_open(&terrain, 20.1, [7.0, 26.0], [0.1, SURFACE - 0.1]) {
            assert!(surface_over(at).is_some(), "in the pond at {at:?}");
        }
        for z in [10.3, 10.8, 11.3, 12.1, 13.2] {
            for at in in_the_open(&terrain, z, [12.0, 20.0], [-5.0, -0.5]) {
                assert_eq!(surface_over(at), None, "in the cavern at {at:?}");
            }
        }
    }
}
