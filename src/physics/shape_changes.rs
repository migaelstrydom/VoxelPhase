//! Where colliders have lately been taken away or given another shape: what
//! keeps answers about the world from step to step drops those it kept there.
//!
//! A body that moves says so by its pose. One that stands still and loses a
//! pane, or a tile, says nothing, and what was seen through it is out of date.

use std::collections::VecDeque;

use crate::collision::AABB;

/// How many changes are kept: the tiles of a few big rocks going at once. Who
/// falls further behind has to take everything for changed.
const KEPT: usize = 512;

/// The latest changes to the shape of the world's bodies, each numbered as it
/// comes, so that any number of readers keep up, each from where it left off.
#[derive(Debug, Default)]
pub(super) struct ShapeChanges {
    /// The latest, oldest first: the world-space bounds of what was there and
    /// of what is there now.
    regions: VecDeque<AABB>,
    /// The number the next change gets.
    next: u64,
}

impl ShapeChanges {
    pub fn record(&mut self, region: AABB) {
        if self.regions.len() == KEPT {
            self.regions.pop_front();
        }
        self.regions.push_back(region);
        self.next += 1;
    }

    /// The number the next change gets: what a reader who has seen all there
    /// is asks from next time.
    pub fn next(&self) -> u64 {
        self.next
    }

    /// The changes from the one numbered `from` on; `None` if some of them
    /// are no longer kept.
    pub fn since(&self, from: u64) -> Option<impl Iterator<Item = &AABB>> {
        let oldest = self.next - self.regions.len() as u64;
        let seen = from.checked_sub(oldest)?;
        Some(self.regions.iter().skip(seen as usize))
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Point3, Vector3};

    use super::*;

    fn at(x: f32) -> AABB {
        AABB::from_center_half_extents(Point3::new(x, 0.0, 0.0), Vector3::repeat(0.5))
    }

    #[test]
    fn a_reader_gets_what_came_since_it_last_asked_and_is_told_when_it_missed_some() {
        let mut changes = ShapeChanges::default();
        changes.record(at(1.0));
        let seen = changes.next();
        assert_eq!(changes.since(seen).expect("kept").count(), 0);
        changes.record(at(2.0));
        let since: Vec<AABB> = changes.since(seen).expect("kept").copied().collect();
        assert_eq!(since, [at(2.0)]);

        for _ in 0..KEPT {
            changes.record(at(3.0));
        }
        assert!(changes.since(seen).is_none(), "one is lost");
        assert_eq!(changes.since(seen + 1).expect("kept").count(), KEPT);
    }
}
