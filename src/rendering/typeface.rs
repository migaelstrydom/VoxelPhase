//! The typeface the game draws text with, embedded at compile time.
//!
//! One copy, shared by everything that sets type: the debug overlay and HUD
//! rasterise it into an atlas, and engravings cut it into a surface.

use std::sync::LazyLock;

use fontdue::{Font, FontSettings};

use crate::core::error::{EngineError, EngineResult};

/// JetBrains Mono Regular, as TrueType.
const JETBRAINS_MONO: &[u8] = include_bytes!("../../assets/fonts/JetBrainsMono-Regular.ttf");

/// It parsed, once a run: that takes milliseconds.
static PARSED: LazyLock<Result<Font, &'static str>> =
    LazyLock::new(|| Font::from_bytes(JETBRAINS_MONO, FontSettings::default()));

/// The typeface, ready to rasterise.
pub fn typeface() -> EngineResult<&'static Font> {
    PARSED
        .as_ref()
        .map_err(|e| EngineError::InvalidState(format!("Failed to load font: {e}")))
}
