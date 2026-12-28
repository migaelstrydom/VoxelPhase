//! Where a solid is cut into tiles.

use nalgebra::Vector3;

use super::cutter::{Cutter, Takes};
use crate::collision::hull_split::Plane;

/// The cuts that part a solid into tiles, each made in what the cuts above it
/// left.
#[derive(Debug, Clone)]
pub enum CutTree {
    /// A tile. Tiles are numbered as they are come to, what is behind a cut
    /// before what is ahead of it.
    Tile,
    /// A cut, and what becomes of the pieces behind and ahead of it.
    Cut {
        plane: Plane,
        behind: Box<CutTree>,
        ahead: Box<CutTree>,
    },
}

/// How a solid is laid in tiles, in the solid's frame.
#[derive(Debug, Clone)]
pub struct CutPlan {
    cuts: CutTree,
    /// The cuts that parted the solid from a larger one before this plan
    /// parts it, each facing away from it.
    within: Vec<Plane>,
}

impl CutPlan {
    /// A solid that lies `within` the planes that parted it from a larger
    /// one, each facing away from it, cut by `cuts`.
    pub fn new(cuts: CutTree, within: Vec<Plane>) -> Self {
        Self { cuts, within }
    }

    /// The cuts that bound each tile, facing away from it: those the solid
    /// lies within, then the tree's from its root down.
    pub fn bounds(&self) -> Vec<Vec<Plane>> {
        let mut bounds = Vec::new();
        self.cuts.bounds(&mut self.within.clone(), &mut bounds);
        bounds
    }

    /// The plan for the same solid `scale` times as large.
    pub fn scaled(self, scale: f32) -> Self {
        Self {
            cuts: self.cuts.scaled(scale),
            within: self.within.into_iter().map(|p| p.scaled(scale)).collect(),
        }
    }

    /// `whole`, the solid in one of its forms, cut by `cutter` into a piece
    /// per tile; `None` for a tile none of it fell to.
    pub fn deal<C: Cutter>(&self, cutter: &mut C, whole: C::Piece) -> Vec<Option<C::Piece>> {
        self.cuts.deal(cutter, Some(whole))
    }

    /// [`deal`](Self::deal), on every core: for a cutter whose copies each cut
    /// a piece as it would, and whose pieces share nothing.
    pub fn deal_at_once<C>(&self, cutter: C, whole: C::Piece) -> Vec<Option<C::Piece>>
    where
        C: Cutter + Clone + Send,
        C::Piece: Send,
    {
        self.cuts.deal_at_once(cutter, Some(whole))
    }
}

impl CutTree {
    /// Slabs across `along`, parted at each of `offsets` along it, which
    /// rise: one more than there are offsets, each laid as `slab` says of
    /// its place among them.
    ///
    /// Halved and halved again, not peeled off one end: every cut splits the
    /// triangles it crosses, so a slab's look grows with the cuts above it.
    pub fn slabs(along: Vector3<f32>, offsets: &[f32], slab: impl Fn(usize) -> Self) -> Self {
        Self::halved(along, offsets, 0, &slab)
    }

    /// [`Self::slabs`], the first of them in place `first`.
    fn halved(
        along: Vector3<f32>,
        offsets: &[f32],
        first: usize,
        slab: &impl Fn(usize) -> Self,
    ) -> Self {
        let middle = offsets.len() / 2;
        let Some(&offset) = offsets.get(middle) else {
            return slab(first);
        };
        let (behind, ahead) = (&offsets[..middle], &offsets[middle + 1..]);
        Self::Cut {
            plane: Plane {
                normal: along,
                offset,
            },
            behind: Box::new(Self::halved(along, behind, first, slab)),
            ahead: Box::new(Self::halved(along, ahead, first + middle + 1, slab)),
        }
    }

    /// Pushes onto `out` the cuts that bound each tile, `above` being those
    /// that bound what this parts.
    fn bounds(&self, above: &mut Vec<Plane>, out: &mut Vec<Vec<Plane>>) {
        match self {
            Self::Tile => out.push(above.clone()),
            Self::Cut {
                plane,
                behind,
                ahead,
            } => {
                above.push(*plane);
                behind.bounds(above, out);
                above.pop();
                above.push(plane.flipped());
                ahead.bounds(above, out);
                above.pop();
            }
        }
    }

    fn scaled(self, scale: f32) -> Self {
        match self {
            Self::Tile => Self::Tile,
            Self::Cut {
                plane,
                behind,
                ahead,
            } => Self::Cut {
                plane: plane.scaled(scale),
                behind: Box::new(behind.scaled(scale)),
                ahead: Box::new(ahead.scaled(scale)),
            },
        }
    }

    /// Cuts `piece` into each tile's share.
    fn deal<C: Cutter>(&self, cutter: &mut C, piece: Option<C::Piece>) -> Vec<Option<C::Piece>> {
        match self {
            Self::Tile => vec![piece],
            Self::Cut {
                plane,
                behind,
                ahead,
            } => {
                let (left, off) = parted(cutter, piece, plane);
                let mut dealt = behind.deal(cutter, left);
                dealt.extend(ahead.deal(cutter, off));
                dealt
            }
        }
    }

    /// [`deal`](Self::deal), what is behind a cut and what is ahead of it at
    /// the same time.
    fn deal_at_once<C>(&self, mut cutter: C, piece: Option<C::Piece>) -> Vec<Option<C::Piece>>
    where
        C: Cutter + Clone + Send,
        C::Piece: Send,
    {
        match self {
            Self::Tile => vec![piece],
            Self::Cut {
                plane,
                behind,
                ahead,
            } => {
                let (left, off) = parted(&mut cutter, piece, plane);
                let other = cutter.clone();
                let (mut dealt, rest) = rayon::join(
                    || behind.deal_at_once(cutter, left),
                    || ahead.deal_at_once(other, off),
                );
                dealt.extend(rest);
                dealt
            }
        }
    }
}

/// What of `piece` lies behind `plane`, and what ahead of it.
fn parted<C: Cutter>(
    cutter: &mut C,
    mut piece: Option<C::Piece>,
    plane: &Plane,
) -> (Option<C::Piece>, Option<C::Piece>) {
    let off = piece
        .as_mut()
        .and_then(|piece| cutter.cut(piece, plane, Takes::All));
    (piece, off)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A stretch of the x axis, cut by planes across it.
    #[derive(Clone)]
    struct Stretch;

    impl Cutter for Stretch {
        type Piece = (f32, f32);

        fn cut(
            &mut self,
            piece: &mut (f32, f32),
            plane: &Plane,
            _: Takes<'_>,
        ) -> Option<(f32, f32)> {
            let (from, to) = *piece;
            let at = plane.offset;
            (to > at).then(|| {
                *piece = (from, at.max(from));
                (at.max(from), to)
            })
        }
    }

    fn across(offset: f32, behind: CutTree, ahead: CutTree) -> CutTree {
        CutTree::Cut {
            plane: Plane {
                normal: Vector3::x(),
                offset,
            },
            behind: Box::new(behind),
            ahead: Box::new(ahead),
        }
    }

    /// Cut at 2, what is behind that at 1 and what is ahead at 3.
    fn plan() -> CutPlan {
        let cuts = across(
            2.0,
            across(1.0, CutTree::Tile, CutTree::Tile),
            across(3.0, CutTree::Tile, CutTree::Tile),
        );
        let floor = Plane {
            normal: -Vector3::y(),
            offset: 0.0,
        };
        CutPlan::new(cuts, vec![floor])
    }

    #[test]
    fn each_tile_is_dealt_what_lies_within_its_bounds() {
        let dealt = plan().deal(&mut Stretch, (0.0, 4.0));
        let bounds = plan().bounds();
        assert_eq!(dealt.len(), 4);
        assert_eq!(bounds.len(), 4);
        for (index, (share, bounds)) in dealt.into_iter().zip(bounds).enumerate() {
            let from = index as f32;
            assert_eq!(share, Some((from, from + 1.0)));
            assert_eq!(bounds.len(), 3, "the floor and two cuts");
            let middle = Vector3::new(from + 0.5, 0.5, 0.0);
            assert!(bounds.iter().all(|cut| cut.distance(middle) < 0.0));
        }
    }

    /// The tiles after one that got nothing keep their numbers.
    #[test]
    fn a_tile_the_solid_does_not_reach_is_dealt_nothing() {
        let dealt = plan().deal(&mut Stretch, (0.0, 1.5));
        assert_eq!(dealt, [Some((0.0, 1.0)), Some((1.0, 1.5)), None, None]);
    }

    #[test]
    fn dealt_at_once_each_tile_gets_what_it_would_in_order() {
        let offsets: Vec<f32> = (1..40).map(|at| at as f32).collect();
        let cuts = CutTree::slabs(Vector3::x(), &offsets, |_| CutTree::Tile);
        let plan = CutPlan::new(cuts, Vec::new());
        // Short of the last tiles, which get nothing.
        let whole = (0.0, 30.5);
        let in_order = plan.deal(&mut Stretch, whole);
        assert_eq!(plan.deal_at_once(Stretch, whole), in_order);
        assert_eq!(in_order.iter().flatten().count(), 31);
    }

    #[test]
    fn a_larger_solid_is_cut_in_the_same_tiles() {
        let larger = plan().scaled(2.0);
        let dealt = larger.deal(&mut Stretch, (0.0, 8.0));
        assert_eq!(dealt[2], Some((4.0, 6.0)));
    }

    #[test]
    fn slabs_are_numbered_the_way_they_lie() {
        let cuts = CutTree::slabs(Vector3::x(), &[1.0, 2.0, 3.0], |_| CutTree::Tile);
        let dealt = CutPlan::new(cuts, Vec::new()).deal(&mut Stretch, (0.0, 4.0));
        let slabs = [(0.0, 1.0), (1.0, 2.0), (2.0, 3.0), (3.0, 4.0)];
        assert_eq!(dealt, slabs.map(Some));
    }

    #[test]
    fn a_slab_is_cut_few_times() {
        let offsets: Vec<f32> = (1..16).map(|at| at as f32).collect();
        let cuts = CutTree::slabs(Vector3::x(), &offsets, |_| CutTree::Tile);
        let bounds = CutPlan::new(cuts, Vec::new()).bounds();
        assert_eq!(bounds.len(), 16);
        assert!(bounds.iter().all(|cuts| cuts.len() == 4));
    }
}
