use nalgebra::Point3;
use specs::{Component, DenseVecStorage};

/// A character something has hold of and is hauling along: a fish-walker's
/// jaws, the kraken's arm. On it only while that lasts: whatever hauls says so afresh each
/// frame.
///
/// It turns to face what has it. One that does not push gives way: its feet
/// slide on the ground's own friction. Pushing, it drives as hard as ever,
/// which slows what hauls it. It catches no ledge, its way across the ground
/// is not planned, and no creature strikes it.
#[derive(Component, Debug, Clone, Copy, PartialEq)]
#[storage(DenseVecStorage)]
pub struct Dragged {
    /// Where what hauls it is, in the world.
    pub by: Point3<f32>,
}
