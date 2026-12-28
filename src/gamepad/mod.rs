//! Playing with a gamepad: its state, read once a frame, added to what the
//! keyboard and mouse ask for.
//!
//! ```text
//! app loop ── read_into ──► Gamepad ── GamepadSystem ──► GameplayActions
//!             (source.rs)   (pad.rs)    (bindings.rs)    after the keyboard's
//! ```
//!
//! Nothing else knows of gamepads. To take them out, delete this directory,
//! the lines that then do not compile (`lib.rs`, `app/app.rs`,
//! `app/dispatcher_builder.rs`, where `player_input` goes back to waiting on
//! `input_actions`), the macOS dependencies in `Cargo.toml` and the README's
//! section.

mod bindings;
mod pad;
mod source;

pub use bindings::GamepadSystem;
pub use pad::{Gamepad, PadButton, PadReading};
pub use source::read_into;
