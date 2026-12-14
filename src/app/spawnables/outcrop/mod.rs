//! Outcrops: sculpted garden rocks from a catalogue of forms (domes, eggs,
//! spires, horns), welded into the ground, whose limbs a blast breaks off,
//! whose hollow shells it bites into and whose glass it bursts.
//!
//! ```text
//!   form     OutcropForm: the catalogue, and the design each form makes
//!   design   Design: the whole form and the pieces it is cut into
//!   shell    Tiling: a hollow base laid in convex tiles
//!   laid     Laid: the pieces as the parts of one body, bonded and welded
//!   stone    OutcropStone: the stone as a level authors it
//!   def      OutcropDef: the spawnable, one welded compound
//! ```

mod def;
mod design;
mod form;
mod laid;
mod shell;
mod stone;

pub(crate) use def::sculptures;
pub use def::OutcropDef;
pub use form::OutcropForm;
pub use stone::OutcropStone;
