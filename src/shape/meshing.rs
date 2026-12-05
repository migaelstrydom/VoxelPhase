//! What a shape is, what a shape that makes its own levels adds, and what
//! round shapes share.

use nalgebra::Vector3;

use crate::model::{Detail, Mesh};

/// Geometry that meshes itself at its finest.
///
/// A shape is a description: its dimensions, its colour, its grain. What it
/// is drawn in is a sculpture's business (`crate::sculpture`), never its
/// own, and so are its coarser levels, which a sculpture simplifies from
/// its finest.
pub trait Shape: Send + Sync {
    /// Its mesh, in its own frame, coloured as it was described: its finest,
    /// which a sculpture simplifies for its coarser levels.
    fn mesh(&self) -> Mesh;

    /// Roughly how far `point`, in its frame, lies outside it, m (negative
    /// inside), if it can say: what shade baked where shapes meet is
    /// judged by.
    fn distance_outside(&self, _point: Vector3<f32>) -> Option<f32> {
        None
    }

    /// Its own coarser meshes, if it makes them rather than having its
    /// finest simplified: the override, for what the simplifier makes worse
    /// of.
    fn own_levels(&self) -> Option<&dyn OwnLevels> {
        None
    }
}

/// A shape's own meshes at each detail: the override.
pub trait OwnLevels: Send + Sync {
    /// Its mesh at `detail`; never asked for coarser than `coarsest`.
    fn mesh_at(&self, detail: Detail) -> Mesh;

    /// The coarsest detail it makes.
    fn coarsest(&self) -> Detail;
}

/// Some unit vector square to `direction`.
pub(super) fn perpendicular(direction: Vector3<f32>) -> Vector3<f32> {
    let aside = if direction.x.abs() < 0.8 {
        Vector3::x()
    } else {
        Vector3::y()
    };
    direction.cross(&aside).normalize()
}
