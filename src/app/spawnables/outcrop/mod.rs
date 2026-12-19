//! Outcrops: sculpted garden rocks from a catalogue of forms (domes, eggs,
//! spires, horns), welded into the ground, whose limbs a blast breaks off,
//! whose hollow shells it bites into and whose glass it bursts.
//!
//! ```text
//!   form     OutcropForm: the catalogue, and the design each form makes
//!   design   Design: the whole form, where each limb breaks off it, its glass
//!   shell    Tilings: the stone of the base and of each limb laid in tiles,
//!            each small enough for one hull
//!   cutting  Cutter: the stone's look, and the surface it collides as,
//!            each cut by the same cuts
//!   laid     Laid: the stone cut along the necks and the tiles, as the parts
//!            of one body, bonded and welded
//!   stone    OutcropStone: the stone as a level authors it
//!   def      OutcropDef: the spawnable, one welded compound
//! ```

mod cutting;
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
