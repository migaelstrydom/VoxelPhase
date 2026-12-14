//! Outcrops: sculpted garden rocks from a catalogue of forms (domes, eggs,
//! spires, horns), welded into the ground, whose limbs a blast breaks off.
//!
//! ```text
//!   form     OutcropForm: the catalogue, and the design each form makes
//!   design   Design: the whole form and the pieces it is cut into
//!   def      OutcropDef: the spawnable, one welded compound
//! ```

mod def;
mod design;
mod form;

pub(crate) use def::sculptures;
pub use def::OutcropDef;
pub use form::OutcropForm;
