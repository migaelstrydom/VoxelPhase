//! River surfaces kept apart by id, so that only those whose version moved
//! are touched, and joined into the one mesh the renderer uploads.
//!
//! A surface whose version moved is read again in place
//! (`WaterScene::refresh_river`), or built again if its shape changed. Each
//! reads the water and writes itself alone, so they are taken on threads.

use std::collections::BTreeMap;

use rayon::prelude::*;

use crate::collision::AABB;

use crate::water::ids::SurfaceId;

use super::river_mesh::{MeshSize, RiverMesh};
use super::scene::WaterScene;

/// One surface as built.
#[derive(Debug, Default)]
struct Part {
    /// The version it was read at; none until it is built.
    version: Option<u32>,
    mesh: RiverMesh,
    /// The box around its vertices as they stand (`RiverMesh::bounds`).
    bounds: Option<AABB>,
    /// Where it begins in the joined mesh.
    joined_at: MeshSize,
}

impl Part {
    /// Bring surface `id` up to `version` of `water`. Returns whether it takes
    /// as much room as before.
    fn bring(&mut self, id: SurfaceId, version: u32, water: &dyn WaterScene) -> bool {
        let before = self.mesh.size();
        if self.version.is_none() || !water.refresh_river(id, &mut self.mesh) {
            self.mesh = water.build_river(id);
        }
        self.bounds = self.mesh.bounds();
        self.version = Some(version);
        self.mesh.size() == before
    }
}

/// Every river surface, apart and joined.
#[derive(Debug, Default)]
pub struct RiverParts {
    parts: BTreeMap<SurfaceId, Part>,
    /// Every surface joined, in id order.
    joined: RiverMesh,
}

impl RiverParts {
    /// Drop every surface.
    pub fn forget(&mut self) {
        *self = Self::default();
    }

    /// Bring every surface whose version moved up to date, drop those gone,
    /// and join them all. Returns whether anything changed.
    pub fn sync(&mut self, water: &dyn WaterScene) -> bool {
        let wanted: BTreeMap<SurfaceId, u32> = water.river_key().into_iter().collect();
        let before = self.parts.len();
        self.parts.retain(|id, _| wanted.contains_key(id));
        let gone = self.parts.len() != before;
        for &id in wanted.keys() {
            self.parts.entry(id).or_default();
        }

        // The two are in one order, and now hold the same ids.
        let moved: Vec<(SurfaceId, u32, &mut Part)> = (self.parts.iter_mut())
            .zip(wanted.values())
            .filter(|((_, part), &version)| part.version != Some(version))
            .map(|((&id, part), &version)| (id, version, part))
            .collect();
        let brought: Vec<(SurfaceId, bool)> = (moved.into_par_iter())
            .map(|(id, version, part)| (id, part.bring(id, version, water)))
            .collect();

        if gone || brought.iter().any(|(_, fits)| !fits) {
            self.join();
            return true;
        }
        for (id, _) in &brought {
            let part = &self.parts[id];
            self.joined.overwrite(part.joined_at, &part.mesh);
        }
        !brought.is_empty()
    }

    /// Join every surface again, in id order.
    fn join(&mut self) {
        self.joined.clear();
        for part in self.parts.values_mut() {
            part.joined_at = self.joined.size();
            self.joined.append(&part.mesh);
        }
    }

    /// The box around surface `id`'s vertices as they stand, falls and
    /// all; `None` for a surface it does not hold or one with no vertices.
    pub fn bounds(&self, id: SurfaceId) -> Option<&AABB> {
        self.parts.get(&id)?.bounds.as_ref()
    }

    /// Every surface joined.
    pub fn mesh(&self) -> &RiverMesh {
        &self.joined
    }
}

#[cfg(all(test, feature = "water_scenarios"))]
mod in_a_level {
    use std::path::Path;

    use nalgebra::Point3;

    use super::*;
    use crate::level::load_level;
    use crate::level_check::build_terrain;
    use crate::rendering::water::audit::indexed_within;
    use crate::rendering::water::sources::VertexSource;
    use crate::rendering::water::RiverVertex;
    use crate::terrain::{BlastConfig, TerrainWorld};
    use crate::water::drawn::DrawnWater;
    use crate::water::geometry::Column;
    use crate::water::WaterWorld;

    fn open(path: &str) -> (TerrainWorld, WaterWorld) {
        let level = load_level(Path::new(path)).unwrap();
        let terrain = build_terrain(&level);
        let water = WaterWorld::from_config(level.water.as_ref().unwrap(), &terrain);
        (terrain, water)
    }

    fn frame(terrain: &mut TerrainWorld, water: &mut WaterWorld) {
        terrain.update();
        water.on_terrain_update(terrain);
        water.step(1.0 / 60.0);
    }

    /// Whatever became of the water since each surface was built, and however
    /// it was brought up to date, it is the surface that would be built now:
    /// after a dam is blasted; where water falls off the map; in tunnels run
    /// full, left alone, whose heads move with water far off; and where a pit
    /// floods from its foot.
    #[test]
    fn a_surface_read_again_is_the_one_built_afresh() {
        let dam = vec![Point3::new(-52.2, 2.0, 49.8)];
        let ditch = (0..10).map(|i| Point3::new(42.0, 5.0, 82.0 + 1.5 * i as f32));
        let cases = [
            ("levels/water_park.level.ron", dam, 240),
            ("levels/thin_ice.level.ron", ditch.collect(), 600),
            ("levels/cavalcade.level.ron", vec![], 300),
            (
                "levels/rooms/w1_flood_the_hollow.level.ron",
                vec![Point3::new(12.2, 8.0, 20.0)],
                900,
            ),
        ];
        cases.into_par_iter().for_each(|(level, blasts, frames)| {
            let (mut terrain, mut water) = open(level);
            let mut parts = RiverParts::default();
            let mut off_the_map = false;
            for at in 0..frames {
                if at == 30 {
                    for &blast in &blasts {
                        terrain.detonate(blast, &BlastConfig::default());
                    }
                }
                frame(&mut terrain, &mut water);
                parts.sync(&water);
                if at % 15 != 0 {
                    continue;
                }
                for (id, part) in &parts.parts {
                    let fresh = water.build_river(*id);
                    assert!(
                        fresh == part.mesh,
                        "{level}: {id:?} at frame {at} is another surface"
                    );
                    let now = part.mesh.bounds().map(|b| (b.min, b.max));
                    let held = part.bounds.map(|b| (b.min, b.max));
                    assert_eq!(held, now, "{level}: {id:?}: box behind its vertices");
                }
                let bodies = |mesh: &RiverMesh| mesh.sheets.len();
                let apart: usize = parts.parts.values().map(|p| bodies(&p.mesh)).sum();
                assert_eq!(bodies(parts.mesh()), apart, "{level}: joined once each");
                assert!(indexed_within(parts.mesh()), "{level}");
                let mut falls = water.field().falls().iter();
                off_the_map |= falls.any(|fall| fall.into.is_none() && fall.spent.is_none());
            }
            assert!(
                off_the_map || !level.contains("thin_ice"),
                "no water falls off the map"
            );
        });
    }

    /// The water is looked at again only where it may have changed, and no
    /// change goes unseen: every chunk's version is what it would be if all
    /// were looked at every frame.
    #[test]
    fn no_change_in_the_water_goes_unseen() {
        let cases = [
            (
                "levels/water_park.level.ron",
                Point3::new(-52.2, 2.0, 49.8),
                150,
            ),
            (
                "levels/rooms/w1_flood_the_hollow.level.ron",
                Point3::new(12.2, 8.0, 20.0),
                600,
            ),
        ];
        cases.into_par_iter().for_each(|(level, blast, frames)| {
            let (mut terrain, mut water) = open(level);
            let mut seen = DrawnWater::new(water.field());
            for at in 0..frames {
                if at == 30 {
                    terrain.detonate(blast, &BlastConfig::default());
                }
                terrain.update();
                water.on_terrain_update(&terrain);
                seen.update_all(water.field(), water.clock());
                water.step(1.0 / 60.0);
                seen.update_all(water.field(), water.clock());
                for slot in 0..seen.len() {
                    let (all, some) = (seen.version(slot), water.drawn().version(slot));
                    assert_eq!(all, some, "{level}: chunk {slot} at frame {at}");
                }
            }
            let changed = (0..seen.len()).filter(|&slot| seen.version(slot) > 1);
            assert!(changed.count() > 10, "{level}: little water moved");
        });
    }

    /// Floating Island's brook pours off its rim into the void, and no shore
    /// is laid out over the void beside its lip: no ground stands there to
    /// hide one, and it stood as a shelf of flat water over the fall.
    #[test]
    fn no_shore_is_laid_over_the_void() {
        let (mut terrain, mut water) = open("levels/floating_island.level.ron");
        for _ in 0..60 {
            frame(&mut terrain, &mut water);
        }
        let mut parts = RiverParts::default();
        parts.sync(&water);
        let field = water.field();
        assert!(
            field.falls().iter().any(|fall| fall.into_void),
            "nothing pours into the void"
        );
        let graph = field.graph();
        let mut shores = 0;
        for part in parts.parts.values() {
            let mesh = &part.mesh;
            let sources = &mesh.sources.vertices;
            let shore = |v: &u32| matches!(sources[*v as usize], VertexSource::Shore { .. });
            for triangle in mesh.indices.chunks(3) {
                if !triangle.iter().any(shore) {
                    continue;
                }
                shores += 1;
                let [x, y, z] = [
                    |v: &RiverVertex| v.xz.x,
                    |v: &RiverVertex| v.surface,
                    |v: &RiverVertex| v.xz.y,
                ]
                .map(|of: fn(&RiverVertex) -> f32| {
                    let sum: f32 = (triangle.iter())
                        .map(|&v| of(&mesh.vertices[v as usize]))
                        .sum();
                    sum / 3.0
                });
                let column = Column::containing(x, z);
                assert!(
                    !graph.spans(column).is_empty() && y >= graph.underside(column),
                    "a shore over the void at ({x}, {y}, {z})"
                );
            }
        }
        assert!(shores > 0, "no shores laid at all");
    }
}
