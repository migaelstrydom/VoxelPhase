//! The kinds of jar: a row each, saying everything one kind has different
//! from another. Lengths are in shares of the jar's height.

use serde::Deserialize;

use super::paint::{Band, Paint, Pattern};
use crate::rendering::colour::Colour;

/// Which jar.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Deserialize)]
pub enum JarKind {
    /// A table amphora, dark figures on orange clay.
    #[default]
    PaintedAmphora,
    /// A squat, pot-bellied amphora, its bands left in clay on dark slip.
    DarkAmphora,
    /// A shipping amphora: plain buff clay, slim and long in the neck, on a
    /// toe too narrow to stand on.
    TransportAmphora,
    /// A storage jar as tall as a person: wide-mouthed, bound with raised
    /// ropes of clay, under a lid.
    Pithos,
}

/// What a kind of jar is like.
pub struct Style {
    /// Its name in the sculpture catalogue, its sherds' and its chips'.
    pub names: [&'static str; 3],
    /// How tall it is unless a level says, foot to lip, m.
    pub height: f32,
    /// Its wall as (radius, height), foot to lip: a smooth curve runs
    /// through these. The belly is wider than the ends, so that lying on
    /// its side it rolls in a curve.
    pub outline: &'static [(f32, f32)],
    /// Whether it stands on its foot.
    pub stands: bool,
    /// A handle's path, (out, up, its radius), from its upper root to its
    /// lower. It keeps inside the line from the belly to the lip, so that a
    /// jar rolling on its side clears it; a pithos's lugs do not, and it lurches over them.
    pub handle: &'static [(f32, f32, f32)],
    /// How many handles, evenly round it.
    pub handles: u32,
    pub handle_colour: Colour,
    /// The stopper's or lid's outline, (radius, height), closed at both ends.
    pub stopper: &'static [(f32, f32)],
    pub stopper_colour: Colour,
    /// Bare clay, inside and where it breaks.
    pub bare: Colour,
    /// The heights of the cracks round it.
    pub cracks: [f32; 3],
    pub thickness: f32,
    pub paint: Paint,
}

impl JarKind {
    pub const ALL: [JarKind; 4] = [
        JarKind::PaintedAmphora,
        JarKind::DarkAmphora,
        JarKind::TransportAmphora,
        JarKind::Pithos,
    ];

    /// How tall one is unless a level says, foot to lip, m.
    pub fn height(self) -> f32 {
        self.style().height
    }

    pub fn style(self) -> &'static Style {
        match self {
            JarKind::PaintedAmphora => &PAINTED,
            JarKind::DarkAmphora => &DARK,
            JarKind::TransportAmphora => &TRANSPORT,
            JarKind::Pithos => &PITHOS,
        }
    }
}

/// Dark slip, on handles.
const SLIP: Colour = Colour::new(0.022, 0.015, 0.013, 1.0);
/// Wax over a stopper.
const WAX: Colour = Colour::new(0.36, 0.05, 0.03, 1.0);

const ORANGE_CLAY: [f32; 3] = [0.76, 0.45, 0.27];
const DARK_SLIP: [f32; 3] = [0.15, 0.11, 0.1];

const fn band(low: f32, high: f32, pattern: Pattern) -> Band {
    Band { low, high, pattern }
}

/// A thin line round the jar at `height`.
const fn line(height: f32) -> Band {
    band(height - 0.0045, height + 0.0045, Pattern::Solid)
}

static PAINTED: Style = Style {
    names: [
        "amphora_painted",
        "amphora_painted_sherds",
        "amphora_painted_chip",
    ],
    height: 1.2,
    outline: &[
        (0.1, 0.0),
        (0.115, 0.012),
        (0.105, 0.03),
        (0.078, 0.052),
        (0.128, 0.14),
        (0.19, 0.29),
        (0.242, 0.45),
        (0.265, 0.6),
        (0.235, 0.7),
        (0.14, 0.78),
        (0.085, 0.83),
        (0.078, 0.9),
        (0.094, 0.942),
        (0.125, 0.965),
        (0.118, 1.0),
    ],
    stands: true,
    handle: &[
        (0.07, 0.905, 0.015),
        (0.112, 0.914, 0.015),
        (0.139, 0.885, 0.0145),
        (0.146, 0.835, 0.014),
        (0.15, 0.785, 0.015),
        (0.15, 0.74, 0.018),
    ],
    handles: 2,
    handle_colour: SLIP,
    stopper: &[
        (0.0, 0.99),
        (0.119, 0.996),
        (0.116, 1.008),
        (0.098, 1.02),
        (0.066, 1.029),
        (0.03, 1.033),
        (0.0, 1.034),
    ],
    stopper_colour: WAX,
    bare: Colour::new(0.56, 0.23, 0.095, 1.0),
    cracks: [0.13, 0.43, 0.7],
    thickness: 0.02,
    paint: Paint {
        clay: ORANGE_CLAY,
        slip: DARK_SLIP,
        reversed: false,
        bands: &[
            band(0.0, 0.065, Pattern::Solid),
            band(0.075, 0.24, Pattern::Rays(20.0)),
            line(0.262),
            line(0.285),
            line(0.425),
            band(0.45, 0.58, Pattern::Key(16.0)),
            line(0.605),
            line(0.625),
            line(0.685),
            band(0.7, 0.8, Pattern::Tongues(28.0)),
            band(0.81, 1.0, Pattern::Solid),
        ],
    },
};

static DARK: Style = Style {
    names: ["amphora_dark", "amphora_dark_sherds", "amphora_dark_chip"],
    height: 0.95,
    outline: &[
        (0.155, 0.0),
        (0.172, 0.014),
        (0.16, 0.04),
        (0.125, 0.065),
        (0.21, 0.16),
        (0.292, 0.31),
        (0.343, 0.47),
        (0.35, 0.6),
        (0.292, 0.72),
        (0.18, 0.8),
        (0.128, 0.85),
        (0.122, 0.91),
        (0.145, 0.95),
        (0.178, 0.97),
        (0.17, 1.0),
    ],
    stands: true,
    handle: &[
        (0.112, 0.905, 0.02),
        (0.165, 0.915, 0.02),
        (0.195, 0.885, 0.019),
        (0.205, 0.84, 0.019),
        (0.21, 0.795, 0.02),
        (0.21, 0.755, 0.024),
    ],
    handles: 2,
    handle_colour: SLIP,
    stopper: &[
        (0.0, 0.985),
        (0.171, 0.994),
        (0.166, 1.01),
        (0.13, 1.027),
        (0.07, 1.038),
        (0.0, 1.042),
    ],
    stopper_colour: Colour::new(0.42, 0.29, 0.13, 1.0),
    bare: Colour::new(0.56, 0.23, 0.095, 1.0),
    cracks: [0.15, 0.42, 0.71],
    thickness: 0.026,
    paint: Paint {
        clay: ORANGE_CLAY,
        slip: DARK_SLIP,
        reversed: true,
        bands: &[
            band(0.09, 0.2, Pattern::Rays(16.0)),
            line(0.24),
            band(0.42, 0.435, Pattern::Solid),
            band(0.455, 0.575, Pattern::Waves(12.0)),
            band(0.595, 0.61, Pattern::Solid),
            band(0.7, 0.79, Pattern::Tongues(24.0)),
        ],
    },
};

static TRANSPORT: Style = Style {
    names: [
        "amphora_transport",
        "amphora_transport_sherds",
        "amphora_transport_chip",
    ],
    height: 1.35,
    outline: &[
        (0.026, 0.0),
        (0.036, 0.012),
        (0.034, 0.035),
        (0.036, 0.07),
        (0.075, 0.13),
        (0.125, 0.25),
        (0.163, 0.4),
        (0.18, 0.55),
        (0.165, 0.645),
        (0.1, 0.705),
        (0.06, 0.75),
        (0.052, 0.83),
        (0.053, 0.92),
        (0.066, 0.955),
        (0.078, 0.975),
        (0.072, 1.0),
    ],
    stands: false,
    handle: &[
        (0.048, 0.93, 0.013),
        (0.07, 0.932, 0.0125),
        (0.079, 0.91, 0.012),
        (0.088, 0.85, 0.012),
        (0.097, 0.78, 0.0125),
        (0.108, 0.69, 0.016),
    ],
    handles: 2,
    handle_colour: Colour::new(0.55, 0.36, 0.2, 1.0),
    stopper: &[
        (0.0, 0.985),
        (0.071, 0.995),
        (0.066, 1.01),
        (0.03, 1.017),
        (0.0, 1.018),
    ],
    stopper_colour: Colour::new(0.42, 0.34, 0.25, 1.0),
    bare: Colour::new(0.56, 0.3, 0.15, 1.0),
    cracks: [0.17, 0.42, 0.64],
    thickness: 0.017,
    paint: Paint {
        clay: [0.79, 0.65, 0.49],
        slip: [0.55, 0.29, 0.2],
        reversed: false,
        // A shipper's daub on the shoulder and nothing else.
        bands: &[band(0.655, 0.668, Pattern::Solid)],
    },
};

static PITHOS: Style = Style {
    names: ["pithos", "pithos_sherds", "pithos_chip"],
    height: 1.7,
    // The pairs of narrow swellings are ropes of clay laid round it.
    outline: &[
        (0.14, 0.0),
        (0.15, 0.012),
        (0.158, 0.04),
        (0.198, 0.14),
        (0.236, 0.24),
        (0.241, 0.252),
        (0.258, 0.264),
        (0.25, 0.276),
        (0.282, 0.38),
        (0.302, 0.48),
        (0.306, 0.492),
        (0.322, 0.504),
        (0.31, 0.516),
        (0.316, 0.6),
        (0.307, 0.692),
        (0.303, 0.704),
        (0.314, 0.716),
        (0.293, 0.728),
        (0.252, 0.82),
        (0.2, 0.89),
        (0.182, 0.925),
        (0.19, 0.95),
        (0.224, 0.965),
        (0.226, 0.985),
        (0.21, 1.0),
    ],
    stands: true,
    handle: &[
        (0.21, 0.872, 0.017),
        (0.247, 0.872, 0.017),
        (0.264, 0.846, 0.017),
        (0.265, 0.815, 0.017),
        (0.255, 0.79, 0.02),
    ],
    handles: 4,
    handle_colour: Colour::new(0.42, 0.2, 0.1, 1.0),
    stopper: &[
        (0.0, 0.985),
        (0.232, 0.996),
        (0.236, 1.01),
        (0.226, 1.024),
        (0.11, 1.034),
        (0.045, 1.038),
        (0.036, 1.052),
        (0.042, 1.066),
        (0.024, 1.076),
        (0.0, 1.078),
    ],
    stopper_colour: Colour::new(0.46, 0.42, 0.34, 1.0),
    bare: Colour::new(0.44, 0.19, 0.09, 1.0),
    cracks: [0.2, 0.44, 0.76],
    thickness: 0.026,
    paint: Paint {
        clay: [0.68, 0.45, 0.32],
        slip: [0.42, 0.22, 0.16],
        reversed: false,
        bands: &[
            band(0.255, 0.273, Pattern::Dashes(56.0)),
            band(0.495, 0.513, Pattern::Dashes(64.0)),
            band(0.555, 0.655, Pattern::Waves(9.0)),
            band(0.707, 0.725, Pattern::Dashes(64.0)),
        ],
    },
};

#[cfg(test)]
mod tests {
    use super::*;

    /// An amphora rolling on its side clears its handles.
    #[test]
    fn handles_keep_inside_the_line_from_belly_to_lip() {
        for kind in [
            JarKind::PaintedAmphora,
            JarKind::DarkAmphora,
            JarKind::TransportAmphora,
        ] {
            let style = kind.style();
            for &(out, up, radius) in style.handle {
                let clears = style.outline.iter().any(|low| {
                    style.outline.iter().any(|high| {
                        low.1 <= up && up < high.1 && {
                            let share = (up - low.1) / (high.1 - low.1);
                            low.0 + (high.0 - low.0) * share >= out + radius
                        }
                    })
                });
                assert!(clears, "a {kind:?}'s handle sticks out at {up}");
            }
        }
    }
}
