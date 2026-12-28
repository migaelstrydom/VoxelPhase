//! What a level asks the player to do: take every Platonic solid it holds,
//! then reach its goal.
//!
//! ```text
//!   Solid, Scroll ──► CollectionSystem ──► LevelProgress ◄── ProgressSystem
//!   (Collectable)                                   ▲               (the clock)
//!        │                                          │
//!   HoverSystem                                     │
//!   (bob, turn, breath)                       GoalSystem ◄── Goal (radius,
//!                                                   │         reached, ruined)
//!                                                   ▼               ▲
//!                                             BrazierSystem ────────┘
//!                                             lights it when reached;
//!                                             ruins it when knocked over
//!
//!   the player safe again ──► KeepSolidsSystem ──► the solids kept
//!                                                      │ a death
//!                                        AfterDeath ───┴──► the next beginning
//! ```
//!
//! A solid hangs where it was authored, or its anchor follows a body: inside
//! one until it bursts ([`Enclosed`]), or in the open over one ([`Carried`]).
//!
//! [`LevelProgress`] is the single piece of state for the run: how many
//! solids exist, how many are taken, how long it has taken, and whether it
//! is won or lost. It counts the scrolls (pages of Euclid's *Elements*) a
//! level scatters too, but no level asks for them. None of it is told in words: a solid taken goes out in
//! a burst of gold, a won level's brazier burns, a lost one lies spilled.
//! The objective is the game's score, kept outside the room's physics
//! (`docs/WORLD_AND_STORY.md`): taking a solid moves nothing, and arriving
//! early does nothing. A death puts the level back as it began but for the
//! solids the player was safe with ([`AfterDeath`]). The brazier itself is an
//! ordinary heavy body, so it can be knocked over, and then the level is
//! lost.

mod attendant;
mod brazier;
mod carried;
mod enclosed;
mod goal;
mod hover;
mod keep;
mod progress;

pub use attendant::{Attendant, AttendantSystem};
pub use brazier::{Brazier, BrazierStage, BrazierSystem};
pub use carried::{Carried, CarriedSystem};
pub use enclosed::{Enclosed, EnclosedSystem};
pub use goal::{Goal, GoalSystem};
pub use hover::{Hover, HoverSystem};
pub use keep::{AfterDeath, KeepSolidsSystem};
pub use progress::{LevelProgress, ProgressSystem};
