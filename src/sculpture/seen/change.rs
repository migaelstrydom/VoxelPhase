//! What is seen as one level of a sculpture gives way to another.

use std::f32::consts::TAU;

use super::camera::{Camera, Drawn, Picture};
use super::eye::difference;

/// The fewest pixels that make a patch large enough to notice.
const NOTICED: usize = 16;
/// How different a pixel must look to count as changed.
const SEEN: f32 = 6.0;

/// A change of level seen from one side.
pub struct Change {
    /// How different the patch that changes most is at least, and the share
    /// of the look that is seen to change.
    pub most: f32,
    pub share: f32,
    /// The look before and after, and how different each pixel is.
    pub before: Picture,
    pub after: Picture,
    pub differs: Vec<f32>,
}

impl Change {
    /// From `before` to `after`, seen from `side`, a pixel to `pixel` metres
    /// and no more than `across` pixels each way.
    pub fn seen(
        before: &[Drawn],
        after: &[Drawn],
        side: (f32, f32),
        pixel: f32,
        across: usize,
    ) -> Self {
        let camera = Camera::round(before, side, 1.0 / pixel, across);
        let (before, after) = (camera.picture(before), camera.picture(after));
        let differs = difference(&before, &after);
        let (most, share) = judged(&before, &differs);
        Self {
            most,
            share,
            before,
            after,
            differs,
        }
    }
}

/// Sides to see a look from: `round` about it at each of `heights`, in
/// degrees, the first `turned` of a step round. Azimuth and elevation,
/// radians.
pub fn sides(round: usize, heights: &[f32], turned: f32) -> impl Iterator<Item = (f32, f32)> + '_ {
    heights.iter().flat_map(move |height| {
        (0..round).map(move |i| {
            (
                TAU * (i as f32 + turned) / round as f32,
                height.to_radians(),
            )
        })
    })
}

/// How different the patch of [`NOTICED`] pixels that differ most looks at
/// least, and the share of what `before` shows that is seen to change.
fn judged(before: &Picture, differs: &[f32]) -> (f32, f32) {
    let sky = before.pixels[0];
    let drawn = before.pixels.iter().filter(|p| **p != sky).count().max(1);
    let mut most: Vec<f32> = differs.to_vec();
    most.sort_by(|a, b| b.total_cmp(a));
    let seen = most.iter().filter(|differs| **differs > SEEN).count();
    let change = most[NOTICED.min(most.len()) - 1];
    (change, seen as f32 / drawn as f32)
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector3;

    use super::*;

    /// A patch that changes is worth the same on a large look as on a small.
    #[test]
    fn a_change_counts_for_its_size_on_the_screen_and_not_on_the_look() {
        let judge = |side: usize| {
            let mut pixels = vec![Vector3::repeat(0.5); side * side];
            pixels[0] = Vector3::zeros();
            let mut differs = vec![0.0; side * side];
            differs[..NOTICED].fill(20.0);
            let before = Picture {
                width: side,
                height: side,
                pixels,
            };
            judged(&before, &differs)
        };
        let (small, large) = (judge(20), judge(400));
        assert_eq!(small.0, 20.0);
        assert_eq!(large.0, 20.0);
        assert!(large.1 < small.1);
    }

    #[test]
    fn a_speck_smaller_than_is_noticed_does_not_count() {
        let before = Picture {
            width: 20,
            height: 20,
            pixels: vec![Vector3::zeros(); 400],
        };
        let mut differs = vec![0.0; 400];
        differs[..NOTICED - 1].fill(50.0);
        assert_eq!(judged(&before, &differs).0, 0.0);
    }
}
