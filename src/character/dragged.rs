use nalgebra::Point3;
use specs::{Component, DenseVecStorage};

/// A character something has hold of and is hauling along: a fish-walker's
/// jaws. On it only while that lasts: whatever hauls says so afresh each
/// frame.
///
/// Hauled, a character faces what has it. One that does not push gives way: its feet slide on the
/// ground's own friction. Pushing, it drives as hard as ever, which slows
/// what hauls it. Its way across the ground is not planned, and no creature
/// strikes it.
#[derive(Component, Debug, Clone, Copy, PartialEq)]
#[storage(DenseVecStorage)]
pub struct Dragged {
    /// Where it is held, in the world.
    pub by: Point3<f32>,
    /// Seconds since it last tugged at the hold, or since it was caught.
    pub since_tug: f32,
}
