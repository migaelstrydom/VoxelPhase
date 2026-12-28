//! Level files: data model, massifs, daylight, loading, segment placement, object footprints, preparing a level (materials, terrain, water, sculpted looks), and spawning its objects into the world (dropping them onto what is below them).

pub mod data;
pub mod daylight;
pub mod drop;
pub mod footprint;
pub mod loader;
pub mod massif;
pub mod placement;
mod prepared;
pub mod spawner;

pub use data::*;
pub use daylight::Daylight;
pub use footprint::{Footprint, Support};
pub use loader::{level_files, load_level, LevelError};
pub use massif::{MassifPart, OutlineDef, ReliefDef, Skin, SlopeDef};
pub use placement::{resolve_placements, world_anchor, PlacementError};
pub use prepared::{
    build_segments, create_level_water, sculpt_looks, LevelMaterials, PreparedLevel,
};
pub use spawner::{
    spawn_level_objects, spawn_object, spawn_objects, spawn_order, SpawnEntry, SpawnedObject,
};
