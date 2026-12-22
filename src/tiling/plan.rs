//! Where a solid is cut into tiles, and where the tiles meet.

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

/// Two tiles that meet.
#[derive(Debug, Clone, Copy)]
pub struct Joint {
    pub a: usize,
    pub b: usize,
    /// The middle of where they do.
    pub at: Vector3<f32>,
    /// About how much they meet over, m².
    pub area: f32,
}

/// How a solid is laid in tiles, in the solid's frame.
#[derive(Debug, Clone)]
pub struct CutPlan {
    cuts: CutTree,
    /// The cuts that parted the solid from a larger one before this plan
    /// parts it, each facing away from it.
    within: Vec<Plane>,
    joints: Vec<Joint>,
}

impl CutPlan {
    /// A solid that lies `within` the planes that parted it from a larger
    /// one, each facing away from it, cut by `cuts` into tiles that meet at
    /// `joints`.
    pub fn new(cuts: CutTree, within: Vec<Plane>, joints: Vec<Joint>) -> Self {
        Self {
            cuts,
            within,
            joints,
        }
    }

    /// Where its tiles meet, each pair told once.
    pub fn joints(&self) -> &[Joint] {
        &self.joints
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
            joints: self.joints.into_iter().map(|j| j.scaled(scale)).collect(),
        }
    }

    /// `whole`, the solid in one of its forms, cut by `cutter` into a piece
    /// per tile; `None` for a tile none of it fell to.
    pub fn deal<C: Cutter>(&self, cutter: &mut C, whole: C::Piece) -> Vec<Option<C::Piece>> {
        let mut dealt = Vec::new();
        self.cuts.deal(cutter, Some(whole), &mut dealt);
        dealt
    }
}

impl Joint {
    /// The joint in a solid `scale` times as large.
    pub fn scaled(self, scale: f32) -> Self {
        Self {
            at: self.at * scale,
            area: self.area * scale * scale,
            ..self
        }
    }
}

impl CutTree {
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
                above.push(Plane {
                    normal: -plane.normal,
                    offset: -plane.offset,
                });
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

    /// Cuts `piece` and pushes each tile's share onto `dealt`.
    fn deal<C: Cutter>(
        &self,
        cutter: &mut C,
        mut piece: Option<C::Piece>,
        dealt: &mut Vec<Option<C::Piece>>,
    ) {
        match self {
            Self::Tile => dealt.push(piece),
            Self::Cut {
                plane,
                behind,
                ahead,
            } => {
                let off = piece
                    .as_mut()
                    .and_then(|piece| cutter.cut(piece, plane, Takes::All));
                behind.deal(cutter, piece, dealt);
                ahead.deal(cutter, off, dealt);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A stretch of the x axis, cut by planes across it.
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
        let joint = Joint {
            a: 0,
            b: 1,
            at: Vector3::x(),
            area: 0.5,
        };
        CutPlan::new(cuts, vec![floor], vec![joint])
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
    fn a_larger_solid_is_cut_in_the_same_tiles() {
        let larger = plan().scaled(2.0);
        let dealt = larger.deal(&mut Stretch, (0.0, 8.0));
        assert_eq!(dealt[2], Some((4.0, 6.0)));
        let joint = larger.joints()[0];
        assert_eq!((joint.at, joint.area), (Vector3::x() * 2.0, 2.0));
    }
}
