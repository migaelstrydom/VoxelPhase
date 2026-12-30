//! Which attack a creature is in the middle of, when it may begin another,
//! and whom it may attack.
//!
//! ```text
//!   Perception ─▶ open_to_attack ─▶ whom each attack is aimed at
//!                                          │
//!   MeleeAttackSystem ─┐                   ▼
//!   HaulSystem ────────┼─▶ Commitment ─▶ may_begin?
//!   SlamSystem ────────┘   (under way, or waiting)
//! ```
//!
//! A creature with more than one attack makes one at a time. Which of them it
//! begins is up to each: the first system to find cause has it. A haul is no
//! attack of its own here: it follows from a blow that landed, nothing else
//! begins while its victim is `Dragged`, and it only waits once it lets go.

use specs::{Component, DenseVecStorage, ReadStorage};

use super::perception::{PerceivedTarget, Perception};
use crate::character::{CharacterState, Dragged};

/// Seconds after its target gets up, or free of what dragged it, before a
/// creature begins an attack on it: long enough for it to find its feet and
/// get clear.
const FINDS_ITS_FEET: f32 = 1.2;

/// An attack a creature commits itself to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Attack {
    /// A blow with its body (`MeleeAttack`).
    Blow,
    /// A slam of the ground (`Slam`).
    Slam,
}

/// What a creature that attacks is committed to. Every creature with a
/// `MeleeAttack` has one.
#[derive(Component, Debug, Clone, Copy, Default, PartialEq)]
#[storage(DenseVecStorage)]
pub struct Commitment {
    /// The attack under way.
    to: Option<Attack>,
    /// Seconds before it begins one: its target has been down or dragged, or
    /// it has let go of one itself.
    waits: f32,
}

impl Commitment {
    /// Whether it may begin an attack.
    pub fn may_begin(&self) -> bool {
        self.to.is_none() && self.waits <= 0.0
    }

    /// Say whether `attack` is under way.
    pub(super) fn set(&mut self, attack: Attack, under_way: bool) {
        if under_way {
            self.to = Some(attack);
        } else if self.to == Some(attack) {
            self.to = None;
        }
    }

    /// Begin nothing for `seconds` at least.
    pub(super) fn wait(&mut self, seconds: f32) {
        self.waits = self.waits.max(seconds);
    }

    /// `dt` more of waiting, all of it still to come while whom it sees is not
    /// `open` to attack.
    pub(super) fn pass(&mut self, dt: f32, perception: &Perception, open: bool) {
        self.waits = (self.waits - dt).max(0.0);
        if perception.sees_target() && !open {
            self.wait(FINDS_ITS_FEET);
        }
    }
}

/// Whom a creature may attack of what it perceives: whom it sees, unless they
/// are knocked down or another creature is dragging them.
pub(super) fn open_to_attack(
    perception: &Perception,
    states: &ReadStorage<CharacterState>,
    dragged: &ReadStorage<Dragged>,
) -> Option<PerceivedTarget> {
    perception.target.filter(|target| {
        target.visible
            && !dragged.contains(target.entity)
            && !states
                .get(target.entity)
                .is_some_and(|state| state.locomotion.is_down())
    })
}
