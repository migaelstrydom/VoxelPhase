//! The patches of water the river surfaces hold, kept surface by surface and
//! read again only for a surface whose version moved, as its mesh is
//! (`RiverParts`): most of a level's water is still, and reading every cell
//! of it each frame costs more than the rest of the water's drawing.

use std::collections::BTreeMap;

use crate::water::ids::SurfaceId;

use super::divide::WaterPatch;
use super::scene::WaterScene;

/// A surface's patches, as of the version they were read at.
#[derive(Debug)]
struct Held {
    version: u32,
    patches: Vec<WaterPatch>,
}

/// Every river surface's patches, in id order.
#[derive(Debug, Default)]
pub struct SurfacePatches {
    held: BTreeMap<SurfaceId, Held>,
}

impl SurfacePatches {
    /// Read again the patches of every surface whose version moved, and
    /// forget those of surfaces gone.
    pub fn sync(&mut self, water: &dyn WaterScene) {
        let wanted: BTreeMap<SurfaceId, u32> = water.river_key().into_iter().collect();
        self.held.retain(|id, _| wanted.contains_key(id));
        for (id, version) in wanted {
            if self
                .held
                .get(&id)
                .is_some_and(|held| held.version == version)
            {
                continue;
            }
            let patches = water.surface_patches(id);
            self.held.insert(id, Held { version, patches });
        }
    }

    /// Every surface's patches, in id order.
    pub fn patches(&self) -> impl Iterator<Item = WaterPatch> + '_ {
        self.held
            .values()
            .flat_map(|held| held.patches.iter().copied())
    }

    /// Forget every surface: the water is gone.
    pub fn forget(&mut self) {
        self.held.clear();
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Mutex;

    use super::*;
    use crate::rendering::water::scene::{MeshKey, WaterMesh};

    /// Surfaces at given versions, each a patch at its id's level, counting
    /// the surfaces read.
    struct Scene {
        key: MeshKey,
        reads: Mutex<Vec<SurfaceId>>,
    }

    impl Scene {
        fn at(key: &[(u32, u32)]) -> Self {
            Self {
                key: key.iter().map(|&(id, v)| (SurfaceId(id), v)).collect(),
                reads: Mutex::default(),
            }
        }
    }

    impl WaterScene for Scene {
        fn mesh_key(&self) -> MeshKey {
            MeshKey::new()
        }

        fn build_mesh(&self) -> WaterMesh {
            WaterMesh::default()
        }

        fn level(&self, _: SurfaceId) -> Option<f32> {
            None
        }

        fn river_key(&self) -> MeshKey {
            self.key.clone()
        }

        fn surface_patches(&self, id: SurfaceId) -> Vec<WaterPatch> {
            self.reads.lock().unwrap().push(id);
            let version = self.key.iter().find(|(i, _)| *i == id).unwrap().1;
            vec![WaterPatch::tile(id.0 as i32, 0, version as f32)]
        }
    }

    fn levels(patches: &SurfacePatches) -> Vec<f32> {
        patches.patches().map(|p| p.level).collect()
    }

    #[test]
    fn only_surfaces_whose_version_moved_are_read_again() {
        let mut patches = SurfacePatches::default();
        let scene = Scene::at(&[(1, 10), (2, 20), (3, 30)]);
        patches.sync(&scene);
        assert_eq!(scene.reads.lock().unwrap().len(), 3);
        assert_eq!(levels(&patches), [10.0, 20.0, 30.0]);

        // 1 unchanged, 2 moved, 3 gone, 4 new.
        let scene = Scene::at(&[(1, 10), (2, 21), (4, 40)]);
        patches.sync(&scene);
        assert_eq!(*scene.reads.lock().unwrap(), [SurfaceId(2), SurfaceId(4)]);
        assert_eq!(levels(&patches), [10.0, 21.0, 40.0]);

        patches.forget();
        assert_eq!(patches.patches().count(), 0);
    }
}
