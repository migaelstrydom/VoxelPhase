//! A giant apple: hard and crisp, it bounces off knocks that split softer
//! fruit, and a harder one snaps it into clean wedges. Nothing breaks a
//! golden one.
//!
//! ```text
//!   AppleKind ──▶ Style (a row a kind: skin colours, finish)
//!   form ──▶ the whole apple: skin, stalk, leaf
//!        └─▶ its wedges: skin, two cut faces, the core and pips in them
//!   AppleDef ──spawn──▶ WeightedBall, stalk up
//!                  └──▶ Burstable, unless golden: the wedges as its husk,
//!                       crumbs of flesh as flinders; it never leaks
//! ```
//!
//! `visual_bench apple` shows every kind, whole and snapped.

mod def;
mod form;
mod kind;

pub(crate) use def::sculptures;
pub use def::AppleDef;
pub use kind::AppleKind;
