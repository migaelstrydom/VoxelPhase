//! What the collision tests remember of each pair from one frame to the next.

use rustc_hash::FxHashMap;

use crate::collision::discrete::gjk::GjkCache;
use crate::collision::sat::SatCache;
use crate::physics::handle::ColliderHandle;

/// Two colliders, whichever way round they are given.
#[derive(Hash, Eq, PartialEq, Clone, Copy, Debug)]
pub(super) struct PairKey(ColliderHandle, ColliderHandle);

impl PairKey {
    pub fn new(a: ColliderHandle, b: ColliderHandle) -> Self {
        if a.raw_parts().0 <= b.raw_parts().0 {
            Self(a, b)
        } else {
            Self(b, a)
        }
    }
}

/// Where the collision tests of one pair start from: what they found last time.
#[derive(Clone, Copy, Default, Debug)]
pub(super) struct PairCache {
    /// The axis that kept the pair apart. While it still does, the pair needs
    /// no full SAT test.
    pub sat: SatCache,
    /// The direction GJK ended in.
    pub gjk: GjkCache,
}

impl PairCache {
    /// Whether the next test would start no better for having it.
    pub fn is_empty(&self) -> bool {
        self.sat.separating_axis.is_none() && self.gjk.last_direction.is_none()
    }
}

/// The [`PairCache`]s of the pairs tested last frame, and of those tested so
/// far this frame, which replace them when it ends.
///
/// Reading takes a shared reference, so pairs tested by several threads can
/// each look up their own.
#[derive(Default)]
pub struct PairCaches {
    last_frame: FxHashMap<PairKey, PairCache>,
    this_frame: FxHashMap<PairKey, PairCache>,
}

impl PairCaches {
    /// What last frame's test of the pair left, or an empty cache.
    pub(super) fn recall(&self, pair: PairKey) -> PairCache {
        self.last_frame.get(&pair).copied().unwrap_or_default()
    }

    /// Keep what this frame's tests left for the next frame's.
    pub(super) fn keep(&mut self, tested: impl IntoIterator<Item = (PairKey, PairCache)>) {
        self.this_frame.extend(tested);
    }

    /// Forget the pairs not tested this frame. Call once a frame, after its
    /// last pass.
    pub fn end_frame(&mut self) {
        std::mem::swap(&mut self.last_frame, &mut self.this_frame);
        self.this_frame.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use generational_arena::Index;
    use nalgebra::Vector3;

    fn pair(a: usize, b: usize) -> PairKey {
        let handle = |i| ColliderHandle(Index::from_raw_parts(i, 0));
        PairKey::new(handle(a), handle(b))
    }

    fn cache() -> PairCache {
        PairCache {
            sat: SatCache {
                separating_axis: Some(Vector3::x()),
            },
            gjk: GjkCache::default(),
        }
    }

    #[test]
    fn a_pair_is_recalled_the_next_frame_whichever_way_round_it_is_given() {
        let mut caches = PairCaches::default();
        caches.keep([(pair(1, 2), cache())]);
        caches.end_frame();
        assert!(!caches.recall(pair(2, 1)).is_empty());
    }

    #[test]
    fn a_pair_from_any_pass_of_the_frame_is_kept() {
        let mut caches = PairCaches::default();
        caches.keep([(pair(1, 2), cache())]);
        caches.keep([(pair(3, 4), cache())]);
        caches.end_frame();
        assert!(!caches.recall(pair(1, 2)).is_empty());
        assert!(!caches.recall(pair(3, 4)).is_empty());
    }

    #[test]
    fn a_pair_not_tested_for_a_frame_is_forgotten() {
        let mut caches = PairCaches::default();
        caches.keep([(pair(1, 2), cache())]);
        caches.end_frame();
        caches.end_frame();
        assert!(caches.recall(pair(1, 2)).is_empty());
    }
}
