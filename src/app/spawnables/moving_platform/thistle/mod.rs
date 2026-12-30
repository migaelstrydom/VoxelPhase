//! A flying thistle: a moving platform in the garden's look. A flat floor of
//! packed florets ringed by thick petals, a blue belly set with blunt thorns,
//! and beaded tendrils that stream behind.
//!
//! ```text
//!        petals that move   ╲__ floor of florets __╱   petals that move
//!                    hinge ●▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒● hinge
//!                            ╲▒▒▒▒▒▒ belly ▒▒▒▒▒▒╱     what is stood on is
//!                              ▾  ▾  ▾ thorns ▾        the floor, the petals
//!       ○∘∘╯○○○○○━━━━━━━━━━━━━━●  tendrils             that lie on its rim,
//!                                                      and the belly
//!   form     its measures, all from the box it fills
//!   blade    the shape of a petal
//!   paint    a petal's skin
//!   sculpt   its look: the body, a part to a petal, a stem and beads
//!   deck     the deck it makes: its look, its collider fitted to that, its rig
//!   states   it posed as it rests, flies and is struck, for tools to show
//! ```

mod blade;
mod deck;
mod form;
mod paint;
mod sculpt;
mod states;

pub(crate) use deck::sculptures;
pub use deck::ThistleDeck;
pub use sculpt::materials;
pub use states::states;
