//! What each tile is drawn as and, once loose, collides as.

use nalgebra::Isometry3;
use rayon::prelude::*;

use super::cutter::draws_nothing;
use super::plan::CutPlan;
use crate::collision::hull_split::Plane;
use crate::fit::{look_triangles, Drawn, HullFitter, HullLimits, Tolerance, Wrapped, ON_CUT};
use crate::model::Look;

/// How far a tile's hull stands in from each cut that bounds it, m: a tile
/// freed flush against its neighbour is held where it starts by the sweep
/// that stops it tunnelling. It also clears the wall a neighbour that stays
/// gains on the cut, which nothing would push it out of.
pub const STOOD_IN: f32 = 0.0015;
const _: () = assert!(STOOD_IN > ON_CUT);

/// A tile: its share of the look, and what it collides as once loose, both in
/// the solid's frame.
#[derive(Clone)]
pub struct LooseTile {
    pub look: Look,
    /// The hull wrapped round its look; `None` for a look with no body to
    /// wrap, which its owner may have something else for.
    pub hull: Option<Wrapped>,
}

/// Makes tiles of a look that was dealt by a plan.
#[derive(Debug, Clone, Copy)]
pub struct TileBuilder {
    fitter: HullFitter,
}

impl TileBuilder {
    /// Hulls of at most `corners` corners: one a tile, since a plan lays
    /// tiles small enough for one.
    pub fn new(corners: usize) -> Self {
        Self {
            fitter: HullFitter::new(HullLimits { hulls: 1, corners }),
        }
    }

    /// The tiles of `plan`, of the look it dealt as `looks`; `None` for one
    /// with nothing to draw. Their hulls stand in from the cuts that bound
    /// them, and from any of `faces` they were cut at too: planes that run on
    /// past what they cut, so that a tile may lie across one it was not cut
    /// at.
    pub fn build(
        &self,
        plan: &CutPlan,
        looks: Vec<Option<Look>>,
        faces: &[Plane],
    ) -> Vec<Option<LooseTile>> {
        let tiles = plan.bounds().into_par_iter().zip(looks);
        tiles
            .map(|(bounds, look)| {
                let look = look.filter(|look| !draws_nothing(look))?;
                let hull = self.wrap(&look, &bounds, faces);
                Some(LooseTile { look, hull })
            })
            .collect()
    }

    fn wrap(&self, look: &Look, bounds: &[Plane], faces: &[Plane]) -> Option<Wrapped> {
        let mut triangles = Vec::new();
        look_triangles(look, &Isometry3::identity(), &mut triangles);
        let drawn = Drawn::new(triangles)
            .stood_in(bounds, STOOD_IN)
            .stood_in_where_cut(faces, STOOD_IN);
        self.fitter.wrap(&drawn, Tolerance::LOOSE)
    }
}
