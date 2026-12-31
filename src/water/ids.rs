//! Identifiers shared across the water layers and the water renderer.

/// A drawn water surface: a chunk of the field's by slot, the sea past the
/// map's edges, a bench's pool.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct SurfaceId(pub u32);
