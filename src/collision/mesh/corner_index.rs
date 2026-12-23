//! Which of a patch's features have a corner at a point.
//!
//! The features of a mesh meet at shared corners, so what lies beside a face
//! or carries on from an edge is found from its corners:
//!
//! ```text
//!     corner ──▶ every face or edge with a corner exactly there
//! ```
//!
//! A long shape on broken ground has a patch of thousands of faces, and asks
//! this of most of them: searched for through the whole patch, one roof panel
//! would take a fifth of a second.

use nalgebra::Point3;
use smallvec::SmallVec;

/// A corner's position, bit for bit, with the two zeros made one.
type CornerKey = [u32; 3];

/// Features, by number, looked up by the corners they have.
pub struct CornerIndex {
    /// A corner and a feature that has it, in order.
    corners: SmallVec<[(CornerKey, u32); 32]>,
}

impl CornerIndex {
    /// An index of these corners, each with the number of its feature.
    pub fn new(corners: impl Iterator<Item = (Point3<f32>, usize)>) -> Self {
        let mut corners: SmallVec<_> = corners
            .map(|(corner, feature)| (key(&corner), feature as u32))
            .collect();
        corners.sort_unstable();
        Self { corners }
    }

    /// The features with a corner at `corner`, lowest number first.
    pub fn at(&self, corner: &Point3<f32>) -> impl Iterator<Item = usize> + '_ {
        let key = key(corner);
        let first = self.corners.partition_point(|(other, _)| *other < key);
        self.corners[first..]
            .iter()
            .take_while(move |(other, _)| *other == key)
            .map(|(_, feature)| *feature as usize)
    }
}

fn key(corner: &Point3<f32>) -> CornerKey {
    // Adding zero turns -0.0 into 0.0, which it is equal to.
    [corner.x, corner.y, corner.z].map(|x| (x + 0.0).to_bits())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_every_feature_at_a_corner_and_no_other() {
        let shared = Point3::new(1.0, -2.5, 0.0);
        let index = CornerIndex::new(
            [
                (shared, 7),
                (Point3::new(1.0, -2.5, 1.0e-6), 3),
                (Point3::new(1.0, -2.5, -0.0), 2),
                (Point3::origin(), 5),
            ]
            .into_iter(),
        );
        assert_eq!(index.at(&shared).collect::<Vec<_>>(), [2, 7]);
        assert_eq!(index.at(&Point3::new(9.0, 0.0, 0.0)).count(), 0);
    }
}
