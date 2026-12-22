//! How a pomegranate looks: whole, cracked open, in pieces, and its seeds.

use std::f32::consts::{PI, TAU};

use nalgebra::{Vector2, Vector3};

use super::rind::{beyond_gape, Patch, Rind, CROWN_CRACK, WAIST_CRACK};
use crate::app::spawnables::shared::radial::direction;
use crate::rendering::colour::Colour;
use crate::sculpture::{ContactShade, Part, Sculpture, Slot, Spot, Tint};
use crate::shape::{Ellipsoid, Ovoid, Sheet, Warp};
use crate::utils::math::smoothstep;
use crate::utils::noise::{fbm_perlin_3d, scatter};

/// Slots of its looks: its skin, what is under the skin, and its seeds.
pub const SKIN: Slot = Slot(0);
pub const PITH: Slot = Slot(1);
pub const SEED: Slot = Slot(2);

/// The skin, and what it turns towards where the sun missed it (linear).
const CRIMSON: Colour = Colour::new(0.44, 0.022, 0.03, 1.0);
const OCHRE: Vector3<f32> = Vector3::new(0.74, 0.3, 0.07);

/// The seeds, and the membrane they sit in (linear).
const RUBY: Colour = Colour::new(0.5, 0.008, 0.03, 1.0);
const MEMBRANE: Colour = Colour::new(0.5, 0.16, 0.1, 1.0);

/// The crown: how wide it is where it leaves the fruit and how much wider at
/// its tips, how tall, and how deep between them, as shares of the radius
/// and of its height; and how many points it has.
const CROWN_WIDTH: f32 = 0.19;
const CROWN_FLARE: f32 = 0.13;
const CROWN_WAIST: f32 = 0.035;
const CROWN_HEIGHT: f32 = 0.3;
const CROWN_NOTCH: f32 = 0.5;
const CROWN_THICKNESS: f32 = 0.03;
const CROWN_POINTS: u32 = 6;

/// A seed's half width and half length, as shares of the radius.
const SEED_WIDTH: f32 = 0.062;
const SEED_LENGTH: f32 = 0.088;

/// How far apart seeds are packed, against the radius.
const SEED_SPACING: f32 = 0.108;

/// How far under the skin the middles of the packed seeds lie, and the top
/// of the membrane, as shares of the radius.
const SEEDS_DOWN: f32 = 0.13;
const MEMBRANE_DOWN: f32 = 0.15;

/// How many shapes of loose seed there are.
pub const SEED_KINDS: u32 = 4;

/// Seeds left clinging inside a broken piece of the shoulders.
const CLINGING: u32 = 7;

/// Broad soft patches of ochre over the skin, more of them low down.
struct Ripening {
    radius: f32,
}

impl Tint for Ripening {
    fn over(&self, spot: &Spot, paint: Vector3<f32>) -> Vector3<f32> {
        let at = spot.pos / self.radius;
        let patches = fbm_perlin_3d(at.x * 1.4, at.y * 1.1, at.z * 1.4, 3, 0.5, 401);
        let low = 0.22 * smoothstep(0.2, -1.0, at.y);
        let cover = 0.72 * smoothstep(0.08, 0.5, patches + low);
        let streaks = fbm_perlin_3d(at.x * 7.0, at.y * 1.5, at.z * 7.0, 2, 0.5, 402);
        paint.lerp(&OCHRE, cover) * (1.0 + 0.3 * streaks)
    }
}

/// A point of the crown, `at.x` round it and `at.y` up it, `within` of its
/// thickness in from its outside, and the way out there.
fn crown_at(radius: f32, at: Vector2<f32>, within: f32) -> (Vector3<f32>, Vector3<f32>) {
    let around = at.x * CROWN_POINTS as f32;
    let point = around.floor() as u32 % CROWN_POINTS;
    // 1 at the middle of a point, 0 in the notch either side of it.
    let share = 1.0 - (2.0 * (around - around.floor()) - 1.0).abs();
    let tall = 1.0 + 0.18 * scatter(point, 410) * share;
    let height = CROWN_HEIGHT * (1.0 - CROWN_NOTCH * (1.0 - share.powf(0.8))) * tall;
    let up = at.y * height / CROWN_HEIGHT;
    let width = |up: f32| CROWN_WIDTH - CROWN_WAIST * (up * PI).sin() + CROWN_FLARE * up * up;
    let slope = (width(up + 0.01) - width(up - 0.01)) / (0.02 * CROWN_HEIGHT);
    let (sin, cos) = (at.x * TAU).sin_cos();
    let away = Vector3::new(sin, 0.0, cos);
    let facing = (away - Vector3::y() * slope).normalize();
    let from = 0.99;
    let position = away * width(up) + Vector3::y() * (from + up * CROWN_HEIGHT);
    let thick = CROWN_THICKNESS * (1.0 - 0.9 * at.y) * within;
    ((position - facing * thick) * radius, facing)
}

/// `part` with the crown in it: both sides of a flared, notched collar.
fn crown(part: Part, radius: f32) -> Part {
    let (columns, rows) = (12 * CROWN_POINTS, 8);
    let skin = |at: Vector2<f32>| Vector2::new(at.x, 0.02 + 0.05 * at.y);
    let outside = Sheet::new(columns, rows, move |at| crown_at(radius, at, 0.0));
    let inside = Sheet::new(columns, rows, move |at| {
        let (point, facing) = crown_at(radius, at, 1.0);
        (point, -facing)
    });
    [outside, inside].into_iter().fold(part, |part, side| {
        part.shape(side.uv_by(skin).colour(CRIMSON), SKIN)
    })
}

/// A seed with its middle at `at`, its point `inward`.
fn seed(radius: f32, at: Vector3<f32>, inward: Vector3<f32>, key: u32) -> Ovoid {
    let size = radius * (1.0 + 0.12 * scatter(key, 420));
    let mut grain = Ellipsoid::new(
        (
            SEED_WIDTH * size,
            SEED_LENGTH * size,
            SEED_WIDTH * size * 0.88,
        ),
        (at.x, at.y, at.z),
    );
    grain.turn = nalgebra::UnitQuaternion::rotation_between(&-Vector3::y(), &inward)
        .unwrap_or_else(|| nalgebra::UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI));
    let tint = 1.0 + 0.25 * scatter(key, 421);
    let colour = Colour::new(RUBY.r * tint, RUBY.g * tint, RUBY.b * tint, 1.0);
    Ovoid::new(grain, colour).warped(Warp::Taper {
        along: inward,
        tip: 0.6,
    })
}

/// The seeds that show through its cracks when it has split, packed in rows
/// over the membrane.
fn showing(radius: f32) -> impl Iterator<Item = Ovoid> {
    // A spiral from pole to pole, which packs a sphere evenly.
    let count = (4.0 * PI / (0.87 * SEED_SPACING * SEED_SPACING)) as u32;
    let golden = PI * (3.0 - 5.0f32.sqrt());
    (0..count).filter_map(move |i| {
        let polar = (1.0 - 2.0 * (i as f32 + 0.5) / count as f32).acos();
        if !(CROWN_CRACK..WAIST_CRACK).contains(&polar) {
            return None;
        }
        let turn = (i as f32 * golden / TAU).rem_euclid(1.0);
        // The ones half under the lip as well.
        let margin = SEED_SPACING / (TAU * polar.sin());
        if beyond_gape(turn, polar) > margin {
            return None;
        }
        let out = direction(turn, polar);
        let down = SEEDS_DOWN + 0.015 * scatter(i, 422);
        Some(seed(radius, out * radius * (1.0 - down), -out, i))
    })
}

fn finished(radius: f32, parts: impl IntoIterator<Item = Part>) -> Sculpture {
    parts
        .into_iter()
        .fold(Sculpture::new(), |sculpture, part| {
            sculpture.part(part.tint(SKIN, Ripening { radius }))
        })
        .contact_shade(ContactShade {
            reach: 0.07 * radius,
            depth: 0.55,
            floor: 0.35,
        })
}

/// The whole fruit, about its centre with its crown up.
pub fn whole(radius: f32) -> Sculpture {
    let skin = Rind { radius }.whole().outside(CRIMSON);
    finished(radius, [crown(Part::new().shape(skin, SKIN), radius)])
}

/// Its crown alone.
pub fn crown_alone(radius: f32) -> Sculpture {
    Sculpture::new().part(crown(Part::new(), radius))
}

/// The fruit split: its cracks gaping from the crown, seeds in them.
pub fn cracked(radius: f32) -> Sculpture {
    let rind = Rind { radius };
    let membrane = Ellipsoid::ball(radius * (1.0 - MEMBRANE_DOWN), Vector3::zeros());
    let mut part = crown(Part::new(), radius).shape(Ovoid::new(membrane, MEMBRANE), PITH);
    for patch in rind.split() {
        part = patch.add_to(part, CRIMSON);
    }
    let part = showing(radius).fold(part, |part, seed| part.shape(seed, SEED));
    finished(radius, [part])
}

/// The seeds still clinging to the inside of `patch`, the `index`th piece.
fn clinging(part: Part, radius: f32, patch: &Patch, index: u32) -> Part {
    (0..CLINGING).fold(part, |part, i| {
        let key = 500 + index * 16 + i;
        let around = i as f32 / (CLINGING - 1) as f32 * TAU;
        let ring = if i == CLINGING - 1 { 0.0 } else { 0.17 };
        let at = Vector2::new(
            0.5 + 0.1 * scatter(index, 430) + ring * 0.8 * around.cos(),
            0.45 + 0.1 * scatter(index, 431) + ring * around.sin(),
        );
        let (point, facing) = patch.surface(at, 1.0);
        let sunk = 0.6 * SEED_LENGTH * radius;
        part.shape(seed(radius, point - facing * sunk, facing, key), SEED)
    })
}

/// What it bursts into, a part each, where it was in the whole: the cap with
/// the crown on it, the shoulders with seeds clinging to them, and the bowl.
pub fn broken(radius: f32) -> Sculpture {
    let rind = Rind { radius };
    let cap = rind.cap().add_to(crown(Part::new(), radius), CRIMSON);
    let shoulders = rind.shoulders().zip(0..).map(|(patch, index)| {
        let part = patch.add_to(Part::new(), CRIMSON);
        clinging(part, radius, &patch, index)
    });
    let bowl = rind
        .bowl_pieces()
        .map(|patch| patch.add_to(Part::new(), CRIMSON));
    finished(radius, std::iter::once(cap).chain(shoulders).chain(bowl))
}

/// The `kind`th loose seed, about its middle.
pub fn loose_seed(radius: f32, kind: u32) -> Sculpture {
    let seed = seed(radius, Vector3::zeros(), -Vector3::y(), 600 + kind);
    Sculpture::new().part(Part::new().shape(seed, SEED))
}
