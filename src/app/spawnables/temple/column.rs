//! The temple's columns: tapered, fluted shafts.

use std::f32::consts::TAU;

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};

use super::def::FLUTED;
use super::layout::TempleLayout;
use super::piece::Stone;
use super::solid::Solid;
use crate::shape::Lathe;

/// Number of sides on the Doric column polygon — matches the 20 canonical
/// flutes so each polygon face aligns with exactly one flute channel.
pub(super) const COLUMN_SIDES: u32 = 20;

/// A column of the temple laid out as `lay`, its foot at y 0: a tapered
/// prism of [`COLUMN_SIDES`] sides, drawn smooth round its sides and flat on
/// its caps.
///
/// Its texture runs once round it, one flute to a side, and once up the
/// side from foot to capital. `flute` turns it round by whole flutes, so no
/// two neighbouring columns show the same veins and its corners stay on the
/// hull's.
pub(super) fn column(lay: &TempleLayout, flute: u32) -> Stone {
    let (base, top, height) = (lay.col_base_r, lay.col_top_r, lay.col_height);
    let slant = (height * height + (base - top).powi(2)).sqrt();
    let profile = vec![
        (0.0, 0.0),
        (base, 0.0),
        (base, 0.0),
        (top, height),
        (top, height),
        (0.0, height),
    ];
    let shaft = Lathe::new(profile, COLUMN_SIDES).uv_per_metre(1.0 / slant);
    let turn = flute as f32 * TAU / COLUMN_SIDES as f32;
    let turned = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), turn);
    Stone::new(&Solid::frustum(base, top, height, COLUMN_SIDES))
        .dressed(
            shaft,
            Isometry3::from_parts(Translation3::identity(), turned),
            FLUTED,
        )
        .cracking()
}
