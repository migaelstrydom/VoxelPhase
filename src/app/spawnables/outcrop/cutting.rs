//! What an outcrop's stone is cut as: the look it is drawn with, and the
//! surface it collides as while it stands. Whoever says where the cuts go
//! (the limbs' necks, then each tiling) says it once, to a [`Cutter`], so
//! that the two come apart in the same tiles.

use nalgebra::Vector3;

use crate::collision::hull_split::Plane;
use crate::fit::{Division, TileId};
use crate::fracture::{sever_look, split_look, BreakFace};
use crate::model::Look;

/// Which of what lies ahead of a cut is cut off.
#[derive(Clone, Copy)]
pub(super) enum Takes<'a> {
    /// All of it.
    All,
    /// Of the pieces that each hang together there, those this says are, by
    /// their corners.
    Those(&'a dyn Fn(&[Vector3<f32>]) -> bool),
}

/// Cuts stone, in one of the forms it has.
pub(super) trait Cutter {
    /// A piece of stone in that form.
    type Piece;

    /// Cuts `piece` along `plane`, both in the outcrop's frame: `piece`
    /// keeps what is left, and what was cut off is returned, if anything was.
    fn cut(
        &mut self,
        piece: &mut Self::Piece,
        plane: &Plane,
        takes: Takes<'_>,
    ) -> Option<Self::Piece>;
}

/// Cuts looks, each break drawn as `breaks` draws it.
pub(super) struct LookCutter<'a> {
    pub breaks: &'a BreakFace,
}

impl Cutter for LookCutter<'_> {
    type Piece = Look;

    fn cut(&mut self, piece: &mut Look, plane: &Plane, takes: Takes<'_>) -> Option<Look> {
        let (normal, offset) = (plane.normal, plane.offset);
        let (rest, off) = match takes {
            Takes::All => split_look(piece, normal, offset, self.breaks),
            Takes::Those(takes) => sever_look(piece, normal, offset, takes, self.breaks),
        };
        if draws_nothing(&off) {
            return None;
        }
        *piece = rest;
        Some(off)
    }
}

/// Whether `look` draws nothing.
pub(super) fn draws_nothing(look: &Look) -> bool {
    look.primitives().iter().all(|mesh| mesh.indices.is_empty())
}

/// Cuts a surface, a piece being a tile of its division.
pub(super) struct SurfaceCutter {
    division: Division,
    /// Whether every cut so far could be walled over.
    closed: bool,
}

impl SurfaceCutter {
    pub fn new(division: Division) -> Self {
        Self {
            division,
            closed: true,
        }
    }

    /// The surface as it was cut; `None` if a cut could not be walled over,
    /// so that its tiles are not what was asked for.
    pub fn divided(&self) -> Option<Division> {
        self.closed.then(|| self.division.clone())
    }
}

impl Cutter for SurfaceCutter {
    type Piece = TileId;

    fn cut(&mut self, piece: &mut TileId, plane: &Plane, takes: Takes<'_>) -> Option<TileId> {
        let off = match takes {
            Takes::All => self.division.cut_off(*piece, plane, |_| true),
            Takes::Those(takes) => self.division.cut_off(*piece, plane, takes),
        };
        off.unwrap_or_else(|_| {
            self.closed = false;
            None
        })
    }
}
