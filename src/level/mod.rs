//! Level files: data model, massifs, daylight, loading, segment placement, object footprints, and spawning a level into the world (dropping objects onto what is below them).

pub mod data;
pub mod daylight;
pub mod drop;
pub mod footprint;
pub mod loader;
pub mod massif;
pub mod placement;
pub mod spawner;

pub use data::*;
pub use daylight::Daylight;
pub use footprint::{Footprint, Support};
pub use loader::{level_files, load_level, LevelError};
pub use massif::{MassifPart, OutlineDef, ReliefDef, Skin, SlopeDef};
pub use placement::{resolve_placements, world_anchor, PlacementError};
pub use spawner::{
    build_segments, create_level_materials, create_level_terrain, create_level_water, sculpt_looks,
    spawn_level_objects, spawn_object, spawn_objects, spawn_order, SpawnEntry, SpawnedObject,
};
