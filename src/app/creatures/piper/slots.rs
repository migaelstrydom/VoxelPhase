//! The piper's slots, each named for what it is, and the bestiary paint
//! each is drawn in. A slot is drawn as one mesh in each part that has it.

use crate::app::creatures::palette::Paint;
use crate::sculpture::Slot;

/// The bag's hide, and the thread it is sewn and tied with.
pub(super) const BAG_HIDE: Slot = Slot(0);
pub(super) const BAG_THREAD: Slot = Slot(1);
/// Each leg's thigh, shin and foot, left then right: each painted about
/// itself, so each a slot of its own.
pub(super) const LEGS: [[Slot; 3]; 2] = [[Slot(2), Slot(3), Slot(4)], [Slot(5), Slot(6), Slot(7)]];
/// The head's skin and its neck.
pub(super) const HEAD_SKIN: Slot = Slot(8);
pub(super) const NECK: Slot = Slot(9);
/// A pipe's wood and brass; the blowpipe's second length's wood, in the
/// part with its first.
pub(super) const WOOD: Slot = Slot(10);
pub(super) const BRASS: Slot = Slot(11);
pub(super) const LIP_WOOD: Slot = Slot(12);
/// An eye.
pub(super) const EYE: Slot = Slot(13);
/// The hand on the chanter, and the arm's skin.
pub(super) const HAND: Slot = Slot(14);
pub(super) const ARM: Slot = Slot(15);
/// The cheeks, in a sculpture of their own.
pub(super) const CHEEKS: Slot = Slot(0);

/// The bestiary paint each slot of the piper is drawn in.
pub(super) const PAINTS: [Paint; 16] = [
    Paint::Horn,
    Paint::Husk,
    Paint::Skin,
    Paint::Skin,
    Paint::Skin,
    Paint::Skin,
    Paint::Skin,
    Paint::Skin,
    Paint::Skin,
    Paint::Skin,
    Paint::Wood,
    Paint::Bronze,
    Paint::Wood,
    Paint::Wet,
    Paint::Skin,
    Paint::Skin,
];
/// The paint its cheeks are drawn in.
pub(super) const CHEEK_PAINTS: [Paint; 1] = [Paint::Skin];
