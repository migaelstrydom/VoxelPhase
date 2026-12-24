//! The temple's columns: a fluted shaft, and the capital on it.
//!
//! ```text
//!    ┌──────────┐   abacus: the square slab the beams lie on  ┐ the capital, one
//!     ╲________╱    echinus: the cushion under it             ┘ part of two hulls
//!      ▔▔▔▔▔▔       collar, ochre
//!      │║│║│║│      shaft: narrows upward, swelling a little (entasis)
//!     │║│║│║│║│
//! ```

use std::f32::consts::TAU;

use nalgebra::{Isometry3, UnitQuaternion, Vector3};

use super::def::{FLUTED, MARBLE_SLOT};
use super::entablature::RELIEF;
use super::layout::TempleLayout;
use super::paint::OCHRE;
use super::piece::{bare, plain};
use crate::app::spawnables::masonry::{Solid, Stone, TEXTURE_SPAN};
use crate::rendering::colour::Colour;
use crate::shape::{FlutedShaft, Lathe};

/// How many flutes a shaft has, and how many sides its hull: an arris at
/// each of the hull's upright edges.
pub(super) const FLUTES: u32 = 20;
/// How deep a flute is, as a share of the shaft's radius, where the hull,
/// which lies flat across it, is not then further off than it may be.
const FLUTE_DEPTH: f32 = 0.063;
/// The blow that cracks a shaft, as a share of the one that cracks a squat
/// block of its mass: a long stone bends over what it lands on.
const BENDS: f32 = 0.5;
/// Rings of the shaft's look from foot to head, less one.
const SHAFT_RINGS: usize = 10;
/// Sides of the capital's round parts.
const ROUND: u32 = 40;
/// How much of the capital's height below the abacus the collar is.
const COLLAR: f32 = 0.2;
/// How quickly the echinus spreads at its foot: 1 is a plain cone.
const SPREAD: f32 = 1.8;

/// A column of the temple laid out as `lay`, its foot at y 0. `flute` turns
/// its shaft round by whole flutes, so no two neighbours show the same veins
/// and its arrises stay on the hull's edges.
pub(super) fn column(lay: &TempleLayout, flute: u32) -> Vec<Stone> {
    let [cushion, slab] = capital(lay);
    vec![shaft(lay, flute), cushion, slab.joined()]
}

/// The shaft's radius a share `up` of its height: a straight taper swelled
/// by a parabola, slightly enough that it never widens upward.
fn radius(lay: &TempleLayout, up: f32) -> f32 {
    let taper = lay.col_base_r + (lay.col_top_r - lay.col_base_r) * up;
    taper + lay.entasis * 4.0 * up * (1.0 - up)
}

fn shaft(lay: &TempleLayout, flute: u32) -> Stone {
    let level = |up: f32| (lay.shaft_h * up, radius(lay, up));
    let rings = (0..=SHAFT_RINGS).map(|ring| level(ring as f32 / SHAFT_RINGS as f32));
    // The hull's sides are already inside the arrises by this much.
    let flat = 1.0 - (TAU / (2 * FLUTES) as f32).cos();
    let depth = FLUTE_DEPTH.min(RELIEF / lay.col_base_r + flat);
    let look = FlutedShaft::new(rings.collect(), FLUTES, depth);
    let turn = flute as f32 * TAU / FLUTES as f32;
    let turned = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), turn);
    bare(&Solid::round(&[0.0, 0.5, 1.0].map(level), FLUTES))
        .dressed(
            look,
            Isometry3::from_parts(Vector3::zeros().into(), turned),
            FLUTED,
        )
        .cracking_at(BENDS)
}

/// The capital's stones: the echinus with the collar under it, and the
/// abacus.
fn capital(lay: &TempleLayout) -> [Stone; 2] {
    let foot = lay.shaft_h;
    let under = lay.col_height - lay.abacus_h;
    let collar = foot + COLLAR * (under - foot);
    let (neck, wide) = (lay.col_top_r, lay.echinus_r);
    let level = |up: f32| {
        let spread = 1.0 - (1.0 - up).powf(SPREAD);
        (
            collar + (under - collar) * up,
            neck + (wide - neck) * spread,
        )
    };
    let curve: Vec<_> = (0..=8).map(|ring| level(ring as f32 / 8.0)).collect();
    // A closed turned form through `levels`, creased where its flat ends meet
    // its side.
    let turned = |levels: &[(f32, f32)], paint: Colour| {
        let (low, high) = (levels[0], levels[levels.len() - 1]);
        let side = levels.iter().map(|&(y, radius)| (radius, y));
        let profile = [(0.0, low.0), (low.1, low.0)]
            .into_iter()
            .chain(side)
            .chain([(high.1, high.0), (0.0, high.0)])
            .collect();
        Lathe::new(profile, ROUND)
            .uv_per_metre(1.0 / TEXTURE_SPAN)
            .colour(paint)
    };
    let here = Isometry3::identity();
    let hull = [(foot, neck), level(0.0), level(0.4), level(1.0)];
    let cushion = bare(&Solid::round(&hull, FLUTES))
        .dressed(
            turned(&[(foot, neck), (collar, neck)], OCHRE),
            here,
            MARBLE_SLOT,
        )
        .dressed(turned(&curve, Colour::WHITE), here, MARBLE_SLOT);
    let half = lay.abacus_half;
    let slab = plain(&Solid::block(
        Vector3::new(-half, under, -half),
        Vector3::new(half, lay.col_height, half),
    ));
    [cushion, slab]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::spawnables::temple::TempleDef;

    #[test]
    fn a_shaft_swells_but_never_widens_upward() {
        let lay = TempleLayout::from_def(&TempleDef {
            pos: (0.0, 0.0, 0.0),
            column_height: 8.0,
            front_columns: 4,
            side_columns: 4,
        });
        let straight = 0.5 * (lay.col_base_r + lay.col_top_r);
        assert!(radius(&lay, 0.5) > straight);
        for step in 0..20 {
            let up = step as f32 / 20.0;
            assert!(radius(&lay, up + 0.05) < radius(&lay, up));
        }
    }
}
