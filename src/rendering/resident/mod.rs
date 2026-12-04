//! Geometry kept on the GPU between frames: models and terrain, uploaded when
//! they change rather than every frame they are drawn.

mod arena;
mod chunks;
mod geometry;
mod range_allocator;

pub use arena::{MeshArena, ResidentMesh, UploadTally};
pub use chunks::{MeshChunk, MeshStore, ResidentChunk, ResidentChunks};
pub use geometry::{ResidentGeometry, ResidentPrimitive};
pub use range_allocator::RangeAllocator;
