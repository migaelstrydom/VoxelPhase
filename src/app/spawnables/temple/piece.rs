//! The temple's marble as masonry: what its stones are cut from, and its
//! pieces' sculptures, kept.

use std::sync::LazyLock;

use super::def::{FRESH_MARBLE, MARBLE, MARBLE_SLOT};
use crate::app::spawnables::masonry::{sculpture, Piece, Rock, Solid, Stone};
use crate::rendering::material::MaterialId;
use crate::sculpture::SculptCache;

/// What the temple's loose stones are cut from.
pub(super) const MARBLE_ROCK: Rock = Rock {
    substance: MARBLE,
    slot: MARBLE_SLOT,
    fresh: FRESH_MARBLE,
};

/// The kinds of piece there are.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(super) enum Kind {
    Column,
    /// A beam across an end, and one along a side.
    EndBeam,
    SideBeam,
    /// The gable with the five solids, and the one with Euclid's figure.
    SolidsGable,
    FigureGable,
    /// A length of the ceiling.
    Ceiling,
    /// The roof's panels, east (+x) and west of the ridge.
    EastRoof,
    WestRoof,
}

/// What a piece's sculpture is kept by: its kind, and what shapes it.
pub(super) type Key = (Kind, Vec<i32>);

/// The temple's pieces sculpted: temples of one size share them.
static PIECES: LazyLock<SculptCache<Key>> = LazyLock::new(SculptCache::new);

/// A marble stone colliding as `solid`, with nothing drawn of it yet.
pub(super) fn bare(solid: &Solid) -> Stone {
    Stone::new(MARBLE_ROCK, solid)
}

/// A stone of plain marble, drawn as the `solid` it collides as.
pub(super) fn plain(solid: &Solid) -> Stone {
    Stone::plain(MARBLE_ROCK, solid)
}

/// The piece of `stones`, drawn in `materials`, its sculpture kept by `key`.
pub(super) fn marble_piece(key: Key, stones: Vec<Stone>, materials: &[MaterialId]) -> Piece {
    let sculpted = PIECES.get(key, || sculpture(&stones));
    Piece::new(&sculpted, stones, materials)
}
