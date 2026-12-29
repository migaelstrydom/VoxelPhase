use specs::{Component, NullStorage};

/// A character something has hold of and is hauling along: a fish-walker's
/// jaws. On it only while that lasts: whatever hauls says so afresh each
/// frame.
///
/// One that does not push gives way: its feet slide on the ground's own
/// friction. Pushing, it drives as hard as ever, which slows what hauls it.
/// It catches no ledge, its way across the ground is not planned, and no
/// creature strikes it.
#[derive(Component, Debug, Default, Clone, Copy, PartialEq, Eq)]
#[storage(NullStorage)]
pub struct Dragged;
