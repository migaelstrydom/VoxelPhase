//! Compound body fracture: the parts a body is made of, the bonds that hold
//! them together, and splitting off whatever has come apart.
//!
//! ```text
//!   CompoundFracture { PartGraph, loads }      on the compound's entity
//!        │
//!        ▼  FractureSystem: loads on what each bond tears off ──▶ broken bonds
//!   groups ──▶ kept: the tied one, else the heaviest
//!              every other: split_off whole, with its ties ──▶ new entity
//!                           (its share of the compound and the looks)
//!                           ──▶ PieceSplit for the owners
//!              one too small to be a body (a compound that sheds debris):
//!                           a flinder, out of the physics world
//!
//!   cutters (glass, cleave) ──▶ replace_part, through the spawnable's
//!                               FaceMesher (CarvedPieces, for anything
//!                               with a mesh of its own)
//! ```
//!
//! Fracture never draws: how a part looks is kept by collider handle in
//! `model::PartLooks` and drawn by `PartDrawSystem`. Design:
//! `docs/COMPOUND_PARTS.md`.

mod blast_motion;
mod carved;
mod components;
mod contact_blow;
mod cutting;
mod debris;
mod depth;
mod gap;
mod let_go;
mod load;
mod parts;
mod piece_split;
pub mod systems;
mod torn_side;

pub use carved::{sever_look, split_look, BreakFace, CarvedBlock, CarvedPieces};
pub use components::{CompoundFracture, PieceTraits};
pub use contact_blow::{contact_blows, ContactBlow};
pub use cutting::{replace_part, CutPiece, Cuttable, FaceMesher, MadePart};
pub use debris::{glitter_emitter, Debris, DebrisBudget, DebrisCullSystem};
pub use depth::BreakDepths;
pub use gap::gap;
pub use let_go::let_go;
pub use load::BondLoads;
pub use parts::{Bond, NewPart, Part, PartGraph, PartId, Tie};
pub use piece_split::{PieceSplit, PieceSplits};
pub use systems::FractureSystem;
pub use torn_side::{TornSide, TornSides};
