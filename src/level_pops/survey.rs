//! Every look's levels, each judged where it takes over from the one before.

use std::f32::consts::TAU;

use nalgebra::Vector3;
use rayon::prelude::*;

use super::camera::{Camera, Picture};
use super::eye::difference;
use crate::app::sculptures;
use crate::model::ModelPart;
use crate::rendering::material::MaterialId;
use crate::sculpture::{Sculpted, Sculpture};

/// The sides a look is seen from: so many round, at each height, degrees.
const ROUND: usize = 6;
const HEIGHTS: [f32; 3] = [-15.0, 15.0, 50.0];
/// Slots a sculpture may have.
const SLOTS: u32 = 64;
/// The fewest pixels that make a patch large enough to notice.
const NOTICED: usize = 16;
/// How different a pixel must look to count as changed.
const SEEN: f32 = 6.0;
/// Pixels a metre spans a metre away on a screen 1080 px high, as the game
/// sees it: what turns a level's deviation into the distance it is drawn from.
const FOCAL_PX: f32 = 1300.0;

/// What is seen as a level of a look takes over from the one before.
pub struct Pop {
    /// The level that takes over, 1 the first after the finest.
    pub level: usize,
    /// How far off that is, m, on a screen 1080 px high.
    pub distance: f32,
    /// From the worst side: how different the patch that changes most is
    /// at least, and the share of the look that is seen to change.
    pub change: f32,
    pub share: f32,
    /// The look from there before and after, and how different each pixel is.
    pub before: Picture,
    pub after: Picture,
    pub differs: Vec<f32>,
}

/// A look and what is seen at each of its changes of level.
pub struct LookPops {
    pub name: &'static str,
    pub pops: Vec<Pop>,
}

impl LookPops {
    /// How much its worst change of level shows.
    pub fn worst(&self) -> f32 {
        self.pops.iter().map(|pop| pop.change).fold(0.0, f32::max)
    }
}

/// Every look of the catalogue whose name holds `only`, the one that changes
/// most first.
pub fn survey(only: &str) -> Vec<LookPops> {
    let named = sculptures::all()
        .into_iter()
        .filter(|(name, _)| name.contains(only));
    let mut looks: Vec<LookPops> = named
        .collect::<Vec<_>>()
        .par_iter()
        .map(|(name, sculpture)| LookPops {
            name,
            pops: pops(sculpture),
        })
        .collect();
    looks.sort_by(|a, b| b.worst().total_cmp(&a.worst()));
    looks
}

/// What is seen at each change of level of `sculpture`.
pub fn pops(sculpture: &Sculpture) -> Vec<Pop> {
    let sculpted = sculpture.sculpt();
    let model = sculpted.model(
        &(0..SLOTS).map(MaterialId).collect::<Vec<_>>(),
        Vector3::zeros(),
    );
    let levels: Vec<&[ModelPart]> = std::iter::once(model.parts())
        .chain(model.coarser().iter().map(|level| level.model.parts()))
        .collect();
    (1..levels.len())
        .filter_map(|level| pop(&sculpted, &levels, level))
        .collect()
}

/// What is seen as `level` takes over; `None` if it never does, the one after
/// it straying no further.
fn pop(sculpted: &Sculpted, levels: &[&[ModelPart]], level: usize) -> Option<Pop> {
    let strays = sculpted.deviation(level);
    let skipped = level + 1 < levels.len() && sculpted.deviation(level + 1) <= strays;
    if skipped || strays <= 0.0 {
        return None;
    }
    // The level drawn until then: the coarsest that strays less.
    let shown = (0..level).rev().find(|&l| sculpted.deviation(l) < strays)?;
    let sides = HEIGHTS.iter().flat_map(|height| {
        (0..ROUND).map(move |i| (TAU * (i as f32 + 0.3) / ROUND as f32, height.to_radians()))
    });
    sides
        .map(|(azimuth, elevation)| {
            let camera = Camera::round(levels[0], azimuth, elevation, 1.0 / strays);
            let (before, after) = (camera.picture(levels[shown]), camera.picture(levels[level]));
            let differs = difference(&before, &after);
            let (change, share) = judged(&before, &differs);
            Pop {
                level,
                distance: strays * FOCAL_PX,
                change,
                share,
                before,
                after,
                differs,
            }
        })
        .max_by(|a, b| a.change.total_cmp(&b.change))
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
