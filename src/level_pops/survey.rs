//! Every look's levels, each judged where it takes over from the one before.

use rayon::prelude::*;

use crate::app::sculptures;
use crate::sculpture::seen::{sides, Change};
use crate::sculpture::{Sculpted, Sculpture};

/// The sides a look is seen from: so many round, at each height, degrees.
/// More of them than it was made to look right from, and others.
const ROUND: usize = 6;
const HEIGHTS: [f32; 3] = [-15.0, 15.0, 50.0];
const TURNED: f32 = 0.3;
/// Most pixels across a picture: a screen's height.
const ACROSS: usize = 1000;
/// Pixels a metre spans a metre away on a screen 1080 px high, as the game
/// sees it: what turns a level's deviation into the distance it is drawn from.
const FOCAL_PX: f32 = 1300.0;

/// What is seen as a level of a look takes over from the one before.
pub struct Pop {
    /// The level that takes over, 1 the first after the finest.
    pub level: usize,
    /// How far off that is, m, on a screen 1080 px high.
    pub distance: f32,
    /// The change, from the side it shows most.
    pub change: Change,
}

/// A look and what is seen at each of its changes of level.
pub struct LookPops {
    pub name: &'static str,
    pub pops: Vec<Pop>,
}

impl LookPops {
    /// How much its worst change of level shows.
    pub fn worst(&self) -> f32 {
        self.pops
            .iter()
            .map(|pop| pop.change.most)
            .fold(0.0, f32::max)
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
    (1..sculpted.levels())
        .filter_map(|level| pop(&sculpted, level))
        .collect()
}

/// What is seen as `level` takes over; `None` if it never does, the one after
/// it straying no further.
fn pop(sculpted: &Sculpted, level: usize) -> Option<Pop> {
    let strays = sculpted.deviation(level);
    let skipped = level + 1 < sculpted.levels() && sculpted.deviation(level + 1) <= strays;
    if skipped || strays <= 0.0 {
        return None;
    }
    // The level drawn until then: the coarsest that strays less.
    let shown = (0..level).rev().find(|&l| sculpted.deviation(l) < strays)?;
    let (before, after) = (sculpted.drawn_at(shown), sculpted.drawn_at(level));
    let change = sides(ROUND, &HEIGHTS, TURNED)
        .map(|side| Change::seen(&before, &after, side, strays, ACROSS))
        .max_by(|a, b| a.most.total_cmp(&b.most))?;
    Some(Pop {
        level,
        distance: strays * FOCAL_PX,
        change,
    })
}
