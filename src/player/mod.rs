//! The player: a marker on the one character the level is played by, and one
//! on the character the player's input drives. All of the locomotion
//! machinery lives in [`crate::character`], which the player shares with AI
//! creatures.

mod components;

pub use components::{InputDriven, Player};
