//! How an apple looks: whole, and snapped into wedges from stalk to foot.
//!
//! ```text
//!      ╲│╱   stalk in its hollow       a wedge from its side:
//!    ╭──╰╯──╮                            ╭─╮ skin
//!    │      │                            │(│ core line, pips
//!     ╲    ╱                             ╲ │ cut face
//!      ╰╮╭╯  the foot's hollow            ╰╯
//! ```

use std::f32::consts::{PI, TAU};

use nalgebra::{UnitQuaternion, Vector2, Vector3};

use super::kind::Style;
use crate::app::spawnables::shared::radial::{self, direction};
use crate::rendering::colour::Colour;
use crate::sculpture::{ContactShade, Part, Sculpture, Slot, Spot, Tint};
use crate::shape::{Ellipsoid, Ovoid, Sheet, Warp};
use crate::utils::math::smoothstep;
use crate::utils::noise::{fbm_perlin_3d, scatter};

/// Slots of its looks: its skin, its stalk and leaf, its flesh, and its pips.
pub const SKIN: Slot = Slot(0);
pub const STALK: Slot = Slot(1);
pub const FLESH: Slot = Slot(2);
pub const PIP: Slot = Slot(3);

/// Where the cuts between its wedges are, in turns: big ones and slivers.
const CUTS: [f32; 6] = [0.0, 0.21, 0.35, 0.53, 0.76, 0.88];

/// How finely it is meshed, round the whole, from top to bottom, and from
/// the middle of a cut face out to the skin.
const COLUMNS: u32 = 72;
const ROWS: u32 = 44;
const DEEP: u32 = 20;

/// Colours, linear: the flesh, the line round the core, the green just under
/// the skin, and the pips.
const WHITE: Vector3<f32> = Vector3::new(0.93, 0.87, 0.64);
const CORE_LINE: Vector3<f32> = Vector3::new(0.55, 0.52, 0.22);
const UNDER_SKIN: Vector3<f32> = Vector3::new(0.72, 0.76, 0.36);
const BROWN: Colour = Colour::new(0.1, 0.035, 0.012, 1.0);

/// The core: how far out it reaches and how tall it is either way, as shares
/// of the radius, and how wide the line round it is.
const CORE_OUT: f32 = 0.3;
const CORE_TALL: f32 = 0.42;
const CORE_LINE_WIDTH: f32 = 0.035;

/// A pip's half length and half width, and how far from the axis it sits, as
/// shares of the radius.
const PIP_LENGTH: f32 = 0.085;
const PIP_WIDTH: f32 = 0.042;
const PIP_OUT: f32 = 0.13;

/// How many shapes of crumb it throws.
pub const CRUMB_KINDS: u32 = 4;

/// The skin's point out along `out`, a unit vector: broad in the shoulder,
/// narrower to the foot, hollowed at both ends, faintly five-sided.
fn skin_point(radius: f32, out: Vector3<f32>) -> Vector3<f32> {
    let polar = out.y.clamp(-1.0, 1.0).acos();
    let bump = |at: f32, wide: f32| (-((polar - at) / wide).powi(2)).exp();
    let round = out.x.atan2(out.z);
    let fifths = (5.0 * round).cos() * 0.018 * bump(PI - 0.45, 0.45);
    let far = 1.0 + 0.03 * bump(0.75, 0.4) - 0.36 * bump(0.0, 0.3) - 0.03 * bump(2.1, 0.4)
        + 0.07 * bump(PI - 0.42, 0.28)
        - 0.24 * bump(PI, 0.2)
        + fifths;
    out * radius * far
}

/// The skin's colour: streaks from stalk to foot over its ground, which shows
/// in the hollows, and pale dots.
struct Skin {
    radius: f32,
    style: &'static Style,
}

impl Tint for Skin {
    fn over(&self, spot: &Spot, _paint: Vector3<f32>) -> Vector3<f32> {
        let at = spot.pos / self.radius;
        let round = Vector2::new(at.x, at.z)
            .try_normalize(1e-6)
            .unwrap_or_else(Vector2::zeros);
        let streaks = fbm_perlin_3d(round.x * 14.0, at.y * 0.6, round.y * 14.0, 3, 0.65, 701);
        let patches = fbm_perlin_3d(at.x * 1.3, at.y * 1.3, at.z * 1.3, 2, 0.5, 702);
        let across = Vector2::new(at.x, at.z).norm();
        // The hollows at the stalk and the foot never saw the sun.
        let open = smoothstep(0.12, 0.42, across);
        let blushed = self.style.blushed;
        let cover = smoothstep(
            0.7 - blushed,
            1.4 - blushed,
            0.5 + 0.6 * patches + 0.75 * streaks,
        );
        self.style.ground.lerp(&self.style.blush, cover * open)
    }
}

/// The cut faces' colour, by where a point lies about the axis.
struct Cut {
    radius: f32,
}

impl Tint for Cut {
    fn over(&self, spot: &Spot, _paint: Vector3<f32>) -> Vector3<f32> {
        let at = spot.pos / self.radius;
        let across = Vector2::new(at.x, at.z).norm();
        // 1 on the core's outline, a lens about the axis.
        let core = ((across / CORE_OUT).powi(2) + (at.y / CORE_TALL).powi(2)).sqrt();
        let off_line = (core - 1.0).abs() * CORE_OUT / CORE_LINE_WIDTH;
        let line = 0.55 * (1.0 - smoothstep(0.3, 1.2, off_line));
        let out = spot.pos.try_normalize(1e-6).map_or(0.0, |out| {
            spot.pos.norm() / skin_point(self.radius, out).norm()
        });
        let rind = 0.8 * smoothstep(0.93, 1.0, out);
        let cloud = fbm_perlin_3d(at.x * 5.0, at.y * 5.0, at.z * 5.0, 2, 0.5, 703);
        (WHITE * (1.0 + 0.06 * cloud))
            .lerp(&CORE_LINE, line)
            .lerp(&UNDER_SKIN, rind)
    }
}

/// The skin from `from` to `to` turns round, `columns` across.
fn skin(radius: f32, from: f32, to: f32, columns: u32) -> Sheet {
    let turn = move |x: f32| from + (to - from) * x;
    Sheet::new(columns, ROWS, move |at| {
        radial::surface(
            |out| skin_point(radius, out),
            direction(turn(at.x), at.y * PI),
        )
    })
    .uv_by(move |at| Vector2::new(turn(at.x), at.y))
}

/// The face of a cut at `turn`, facing the way turns grow for `side` 1 and
/// the other for -1.
fn cut_face(radius: f32, turn: f32, side: f32) -> Sheet {
    let (sin, cos) = (turn * TAU).sin_cos();
    let facing = Vector3::new(cos, 0.0, -sin) * side;
    Sheet::new(DEEP, ROWS, move |at| {
        let skin = skin_point(radius, direction(turn, at.y * PI));
        (skin * at.x, facing)
    })
}

/// The pips showing in the face of the cut at `turn`: one above the other,
/// lying half in it.
fn pips(radius: f32, turn: f32, key: u32) -> impl Iterator<Item = Ovoid> {
    [0.06, -0.12].into_iter().zip(0..).map(move |(up, i)| {
        let key = key * 4 + i;
        let out = direction(turn, 0.5 * PI);
        let away = PIP_OUT + 0.02 * scatter(key, 710);
        let middle = (out * away + Vector3::y() * (up + 0.02 * scatter(key, 711))) * radius;
        let mut pip = Ellipsoid::new(
            (PIP_WIDTH * radius, PIP_LENGTH * radius, PIP_WIDTH * radius),
            (middle.x, middle.y, middle.z),
        );
        let lean = (0.35 + 0.2 * scatter(key, 712)) * if i == 0 { 1.0 } else { -1.0 };
        pip.turn = UnitQuaternion::rotation_between(
            &Vector3::y(),
            &(Vector3::y() + out * lean).normalize(),
        )
        .unwrap_or_else(UnitQuaternion::identity);
        Ovoid::new(pip, BROWN).warped(Warp::Taper {
            along: Vector3::y(),
            tip: 0.35,
        })
    })
}

/// `colour`, linear, as a shape is painted.
pub fn paint(colour: Vector3<f32>) -> Colour {
    Colour::new(colour.x, colour.y, colour.z, 1.0)
}

/// `part` with the stalk in its hollow, and a leaf on it if it has kept one.
fn stalk(part: Part, r: f32, style: &Style, leaf: bool) -> Part {
    let wood = Ovoid::new(
        Ellipsoid::new((0.032 * r, 0.27 * r, 0.032 * r), (0.0, 0.88 * r, 0.0)),
        paint(style.stalk),
    )
    .warped(Warp::Bend {
        along: Vector3::y(),
        toward: Vector3::x(),
        amount: 0.09 * r,
    });
    let part = part.shape(wood, STALK);
    if !leaf {
        return part;
    }
    let blade = Ellipsoid::new(
        (0.21 * r, 0.03 * r, 0.42 * r),
        (0.16 * r, 1.2 * r, 0.38 * r),
    )
    .yawed(0.35)
    .pitched(-0.5);
    part.shape(
        Ovoid::new(blade, paint(style.leaf))
            .warped(Warp::Taper {
                along: Vector3::z(),
                tip: 0.12,
            })
            .warped(Warp::Bend {
                along: Vector3::z(),
                toward: -Vector3::y(),
                amount: 0.1 * r,
            }),
        STALK,
    )
}

fn finished(
    radius: f32,
    style: &'static Style,
    parts: impl IntoIterator<Item = Part>,
) -> Sculpture {
    parts
        .into_iter()
        .fold(Sculpture::new(), |sculpture, part| {
            sculpture.part(
                part.tint(SKIN, Skin { radius, style })
                    .tint(FLESH, Cut { radius }),
            )
        })
        .contact_shade(ContactShade {
            reach: 0.08 * radius,
            depth: 0.5,
            floor: 0.4,
        })
}

/// The whole apple, about its centre with its stalk up.
pub fn whole(radius: f32, style: &'static Style) -> Sculpture {
    let part = Part::new().shape(skin(radius, 0.0, 1.0, COLUMNS), SKIN);
    finished(radius, style, [stalk(part, radius, style, true)])
}

/// Its wedges, a part each, where they were in the whole. The stalk stays
/// with the first.
pub fn wedges(radius: f32, style: &'static Style) -> Sculpture {
    let parts = (0..CUTS.len()).map(|index| {
        let from = CUTS[index];
        let to = CUTS.get(index + 1).copied().unwrap_or(1.0 + CUTS[0]);
        let columns = ((COLUMNS as f32 * (to - from)).round() as u32).max(6);
        let mut part = Part::new()
            .shape(skin(radius, from, to, columns), SKIN)
            .shape(cut_face(radius, from, -1.0), FLESH)
            .shape(cut_face(radius, to, 1.0), FLESH);
        // Of the two faces of a cut, one keeps the pips.
        for pip in pips(radius, from, index as u32) {
            part = part.shape(pip, PIP);
        }
        if index == 0 {
            part = stalk(part, radius, style, false);
        }
        part
    });
    finished(radius, style, parts)
}

/// The `kind`th crumb of flesh, about its middle.
pub fn crumb(radius: f32, kind: u32) -> Sculpture {
    let size = |axis: u32| radius * (0.055 + 0.025 * scatter(kind, 720 + axis));
    let lump = Ellipsoid::new((size(0), 0.6 * size(1), size(2)), (0.0, 0.0, 0.0));
    let shape = Ovoid::new(lump, paint(WHITE)).warped(Warp::Lumps {
        frequency: 14.0 / radius,
        amplitude: 0.02 * radius,
        seed: 730 + kind,
    });
    Sculpture::new().part(Part::new().shape(shape, FLESH))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// It stands on the rim round its foot's hollow, as low as the ball it
    /// rolls on.
    #[test]
    fn it_is_drawn_down_to_where_its_ball_rests() {
        let lowest = (0..500)
            .flat_map(|i| (0..20).map(move |j| (j as f32 / 20.0, i as f32 / 500.0 * PI)))
            .map(|(turn, polar)| skin_point(1.0, direction(turn, polar)).y)
            .fold(f32::MAX, f32::min);
        assert!((lowest + 1.0).abs() < 0.02, "its lowest is at {lowest}");
    }
}
