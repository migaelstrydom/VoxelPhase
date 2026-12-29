//! The thistle's look, a sculpture in its deck's frame.
//!
//! ```text
//!   part 0         the body: florets packed in a spiral, the petals that lie
//!                  on its rim, its hide, coral at the lip and blue below, and
//!                  the thorns under it
//!   parts 1..=19   a petal each, in its hinge's frame
//!   then           for each tendril its stem and its beads
//! ```
//!
//! What moves is a part of its own and never changes shape, so that a frame
//! costs a few dozen poses.

use std::f32::consts::{FRAC_PI_2, PI, TAU};

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector2, Vector3};

use super::blade::Blade;
use super::form::{out, Form, PetalPlace, Strand};
use super::paint;
use crate::core::error::EngineResult;
use crate::model::Transform;
use crate::rendering::colour::Colour;
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::{Material, SurfaceFinish};
use crate::resources::textures::TextureManager;
use crate::sculpture::{Mottle, Part, Sculpture, Slot, Spot, Tint};
use crate::shape::{Lathe, Sheet, Sweep};
use crate::utils::math::smoothstep;
use crate::utils::noise::{fbm_perlin_3d, scatter};

/// What it is made of.
pub const FLORETS: Slot = Slot(0);
pub const PETALS: Slot = Slot(1);
pub const HIDE: Slot = Slot(2);
pub const HORN: Slot = Slot(3);
/// How many slots there are.
pub const SLOTS: usize = 4;

/// The part everything that does not move is.
pub const BODY: usize = 0;

/// Its colours (linear): a floret, one just opening, one unopened at the very
/// middle, and the shade between them.
const CREAM: Vector3<f32> = Vector3::new(0.83, 0.7, 0.46);
const OPENING: Vector3<f32> = Vector3::new(0.76, 0.5, 0.2);
const BUD: Vector3<f32> = Vector3::new(0.55, 0.2, 0.11);
const BETWEEN_FLORETS: Vector3<f32> = Vector3::new(0.3, 0.09, 0.07);
/// What a bract's skin and a lying petal's low side, under the next, multiply
/// the paint by.
const CRIMSON: Vector3<f32> = Vector3::new(0.62, 0.3, 0.42);
const UNDER_THE_NEXT: Vector3<f32> = Vector3::new(0.42, 0.2, 0.26);
/// Its hide's: its lip, its belly, and the grooves between the belly's lobes.
const LIP: Vector3<f32> = Vector3::new(0.44, 0.09, 0.11);
const BELLY: Vector3<f32> = Vector3::new(0.045, 0.15, 0.46);
const GROOVE: Vector3<f32> = Vector3::new(0.014, 0.03, 0.15);
/// A thorn's, at its root and at its tip; a tendril's, along it.
const THORN: (Vector3<f32>, Vector3<f32>) =
    (Vector3::new(0.03, 0.1, 0.3), Vector3::new(0.8, 0.72, 0.55));
const STRAND: [Vector3<f32>; 3] = [
    Vector3::new(0.03, 0.11, 0.33),
    Vector3::new(0.66, 0.2, 0.15),
    Vector3::new(0.86, 0.72, 0.48),
];

/// Its hide's outline from the middle of its top over its lip to the middle
/// of its belly: how far out, as a share of the way to the rim, and how high,
/// of half its thickness.
const OUTLINE: [(f32, f32); 11] = [
    (0.0, 0.84),
    (0.45, 0.84),
    (0.78, 0.83),
    (0.94, 0.8),
    (0.99, 0.5),
    (0.99, 0.15),
    (0.93, -0.28),
    (0.77, -0.65),
    (0.5, -0.9),
    (0.22, -1.0),
    (0.0, -1.0),
];
/// Quads round its hide, and from the middle of its top to that of its belly.
const HIDE_ROUND: u32 = 120;
const HIDE_ROWS: u32 = 34;
/// Lobes round its belly, and how deep the grooves between them are, as a
/// share of half its thickness.
const LOBES: f32 = 13.0;
const LOBE_DEPTH: f32 = 0.13;

/// Its florets: how many, how far out they grow as a share of the way to the
/// rim, how much larger the outer ones are than the inner (½ is alike), and
/// how much of the room each has it fills.
const FLORET_COUNT: usize = 620;
const FLORETS_TO: f32 = 0.8;
const SPREADING: f32 = 0.56;
const PACKED: f32 = 1.27;
/// The turn from each to the next that packs them best, radians.
const GOLDEN: f32 = 2.399_963;
/// A floret's outline, in its radius out and in metres down from its top: a
/// blunt pad with a pit in the middle.
const FLORET: [(f32, f32); 5] = [
    (0.0, -0.02),
    (0.17, -0.002),
    (0.5, 0.0),
    (0.86, -0.004),
    (1.06, -0.026),
];
const FLORET_SIDES: u32 = 7;

/// The petals that lie on its rim: how many, where each is rooted, as a share
/// of the way out, and how far their tips stop short of the rim, as such.
const LYING: usize = 23;
const LYING_FROM: f32 = 0.7;
const LYING_SHORT: f32 = 0.005;
/// How far under the florets each is rooted, m.
const LYING_ROOT: f32 = 0.022;
/// How far each is rolled to lie on the next, radians.
const SHINGLED: f32 = 0.1;

/// Thorns under it, between which shares of the way out, and how long, m, and
/// how thick at the root and near the tip, of their length.
const THORNS: usize = 110;
const THORNY: (f32, f32) = (0.36, 0.95);
const THORN_LENGTH: f32 = 0.085;
const THORN_THICK: (f32, f32) = (0.42, 0.15);

/// A bead's outline, in its radius: how far out, and how far along.
const BEAD: [(f32, f32); 9] = [
    (0.0, -1.06),
    (0.36, -0.98),
    (0.74, -0.7),
    (0.97, -0.28),
    (1.0, 0.1),
    (0.86, 0.5),
    (0.6, 0.8),
    (0.36, 0.98),
    (0.0, 1.06),
];
const BEAD_SIDES: u32 = 10;

/// Its materials, one to a slot. Its petals' colour is painted, the rest's is
/// in the vertices.
pub fn materials(textures: &TextureManager) -> EngineResult<Vec<Material>> {
    let skin = textures.create_from_rgba(paint::SIZE, paint::SIZE, &paint::petal_skin(), true)?;
    let finished = |material: Material, roughness: f32, grain: GrainSpec| {
        material
            .with_finish(SurfaceFinish {
                roughness,
                metallic: 0.0,
            })
            .with_grain(grain)
    };
    let plain = |roughness, grain| finished(Material::coloured(Colour::WHITE), roughness, grain);
    Ok(vec![
        plain(0.55, GrainSpec::STONE.with_scale(2.0).with_strength(0.1)),
        finished(Material::textured(skin), 0.34, GrainSpec::NONE),
        plain(0.42, GrainSpec::STONE.with_scale(1.6).with_strength(0.14)),
        plain(0.26, GrainSpec::NONE),
    ])
}

/// The whole of it, of the measures `form` gives.
pub fn sculpture(form: Form) -> Sculpture {
    let mut sculpture = Sculpture::new().part(body(form));
    for place in form.petals() {
        sculpture = sculpture.part(petal(&place));
    }
    for strand in form.strands() {
        for part in tendril(&strand) {
            sculpture = sculpture.part(part);
        }
    }
    sculpture
}

/// The petal that grows at `place`, open, in its hinge's frame.
pub fn blade(place: &PetalPlace) -> Blade {
    let own = |salt: u32| scatter(place.seed, salt);
    let curl = match place.seed % 5 {
        // One in five is curled up tight.
        2 => 2.0,
        _ if place.bract => 1.0 + 0.5 * own(32),
        _ => 0.25 + 0.55 * own(32),
    };
    let torn = place.seed % 6 == 5;
    Blade {
        reach: place.reach,
        width: place.width,
        thickness: 0.042,
        sharpness: 0.85,
        rise: 0.62 + 0.12 * own(31),
        curl,
        dish: 0.1 + 0.04 * own(33),
        ruffle: 0.03 + 0.015 * own(34),
        bite: torn.then(|| (0.62 + 0.1 * own(35), 0.55 * own(36).signum())),
        seed: place.seed,
    }
}

/// A petal that moves, hinged where its part is.
fn petal(place: &PetalPlace) -> Part {
    let hinge = Isometry3::from_parts(
        Translation3::from(place.hinge),
        UnitQuaternion::from_axis_angle(&Vector3::y_axis(), place.bearing),
    );
    let skin = if place.bract {
        CRIMSON
    } else {
        tone(place.seed)
    };
    Part::new()
        .transform(Transform {
            translation: place.hinge,
            rotation: hinge.rotation,
            ..Transform::default()
        })
        .shape(blade(place).sheet(rgb(skin)), PETALS)
}

/// What a petal's own shade of flesh multiplies the paint by.
fn tone(seed: u32) -> Vector3<f32> {
    let own = |salt: u32| scatter(seed, salt);
    let bright = 0.92 + 0.08 * own(41);
    Vector3::new(1.0, 0.92 + 0.1 * own(42), 0.95 + 0.12 * own(43)) * bright
}

/// All of it that does not move.
fn body(form: Form) -> Part {
    let mut part = Part::new()
        .shape(hide(form), HIDE)
        .tint(HIDE, HidePaint(form))
        .tint(
            HIDE,
            Mottle {
                frequency: 3.5,
                value: 0.35,
                warmth: 0.12,
                seed: 51,
            },
        );
    for nth in 0..FLORET_COUNT {
        let (floret, at) = floret(form, nth);
        part = part.shape_at(floret, at, FLORETS);
    }
    for nth in 0..LYING {
        let (petal, at) = lying_petal(form, nth as u32);
        part = part.shape_at(petal, at, PETALS);
    }
    for nth in 0..THORNS {
        let (thorn, at) = thorn(form, nth);
        part = part.shape_at(thorn, at, HORN);
    }
    part.tint(
        FLORETS,
        Mottle {
            frequency: 2.2,
            value: 0.22,
            warmth: 0.16,
            seed: 52,
        },
    )
    .tint(FLORETS, BetweenFlorets(form))
    .tint(PETALS, UnderTheNext(form))
    .tint(HORN, ThornPaint(form))
}

/// Its hide, `v` from the middle of its top round to that of its belly.
fn hide(form: Form) -> Sheet {
    Sheet::through(HIDE_ROUND, HIDE_ROWS, move |at| {
        hide_point(form, -at.x * TAU, at.y)
    })
}

/// The point of its hide on `bearing`, `along` its outline.
fn hide_point(form: Form, bearing: f32, along: f32) -> Vector3<f32> {
    let (share, height) = outline(along);
    let under = smoothstep(0.35, -0.3, height) * smoothstep(0.0, 0.35, share);
    let groove = groove(bearing) * under;
    let sag = 1.0 - LOBE_DEPTH * groove;
    form.at(
        bearing,
        share * (1.0 - 0.1 * LOBE_DEPTH * groove),
        height * sag,
    )
}

/// How deep in a groove between two of its belly's lobes `bearing` is, 0 to 1.
fn groove(bearing: f32) -> f32 {
    (0.5 * LOBES * bearing).cos().abs().powi(6)
}

/// Its outline `along` it, 0 to 1, smooth between its points.
fn outline(along: f32) -> (f32, f32) {
    let spans = OUTLINE.len() - 1;
    let along = along.clamp(0.0, 1.0) * spans as f32;
    let span = (along as usize).min(spans - 1);
    let t = along - span as f32;
    let point = |nth: usize| Vector2::new(OUTLINE[nth].0, OUTLINE[nth].1);
    let slope = |nth: usize| (point((nth + 1).min(spans)) - point(nth.saturating_sub(1))) * 0.5;
    let (from, to) = (point(span), point(span + 1));
    let (t2, t3) = (t * t, t * t * t);
    let at = from * (2.0 * t3 - 3.0 * t2 + 1.0)
        + slope(span) * (t3 - 2.0 * t2 + t)
        + to * (3.0 * t2 - 2.0 * t3)
        + slope(span + 1) * (t3 - t2);
    (at.x, at.y)
}

/// The skin of its belly `share` of the way out on `bearing`, and the way it
/// faces.
fn belly(form: Form, bearing: f32, share: f32) -> (Vector3<f32>, Vector3<f32>) {
    // Its outline draws in all the way from the widest of its lip.
    let (mut lip, mut middle) = (0.5, 1.0);
    for _ in 0..16 {
        let half = 0.5 * (lip + middle);
        if outline(half).0 > share {
            lip = half;
        } else {
            middle = half;
        }
    }
    const STEP: f32 = 0.01;
    let at = |round: f32, down: f32| hide_point(form, bearing + round, lip + down);
    let across = at(STEP, 0.0) - at(-STEP, 0.0);
    let down = at(0.0, STEP) - at(0.0, -STEP);
    (at(0.0, 0.0), down.cross(&across).normalize())
}

/// The `nth` floret out from the middle, about the middle of its top, and
/// where it is.
fn floret(form: Form, nth: usize) -> (Lathe, Isometry3<f32>) {
    let own = |salt: u32| scatter(nth as u32, salt);
    let out_to = |n: f32| FLORETS_TO * (n / FLORET_COUNT as f32).powf(SPREADING);
    let share = out_to(nth as f32 + 0.5);
    let bearing = nth as f32 * GOLDEN;
    // The ring it stands in is as wide as the share of one floret in it.
    let widening = (out_to(nth as f32 + 1.0) - out_to(nth as f32)) * form.rim(bearing);
    let room = (TAU * share * form.rim(bearing) * widening).sqrt();
    let radius = 0.5 * room * PACKED;

    let age = share + 0.05 * own(3);
    let tone = 1.0 + 0.14 * own(4);
    let colour = BUD
        .lerp(&OPENING, smoothstep(0.04, 0.22, age))
        .lerp(&CREAM, smoothstep(0.2, 0.42, age))
        * tone;
    let profile = FLORET
        .iter()
        .rev()
        .map(|&(across, down)| (across * radius, down))
        .collect();
    let floret = Lathe::new(profile, FLORET_SIDES).colour(rgb(colour));
    let sunk = 0.0025 * (1.0 + own(5));
    let at = form.at(bearing, share, 1.0) - Vector3::y() * sunk;
    let turn = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), bearing + own(6));
    (floret, Isometry3::from_parts(at.into(), turn))
}

/// The `nth` of the petals that lie on its rim, in its root's frame, and where
/// that is.
fn lying_petal(form: Form, nth: u32) -> (Sheet, Isometry3<f32>) {
    let own = |salt: u32| scatter(nth, salt);
    let bearing = (nth as f32 + 0.18 * own(61)) / LYING as f32 * TAU;
    let rim = form.rim(bearing);
    let short = LYING_SHORT * (1.0 + own(62));
    let blade = Blade {
        reach: rim * (1.0 - short - LYING_FROM),
        width: rim * TAU / LYING as f32 * 1.2,
        thickness: 0.034,
        sharpness: 0.7,
        rise: 0.14,
        curl: -0.12,
        dish: 0.0,
        ruffle: 0.012,
        bite: (nth % 9 == 4).then(|| (0.6, 0.35 * own(63).signum())),
        seed: nth + 100,
    };
    // Rolled as it is, it comes up level with the florets from under them.
    let low = 0.3 * blade.width * SHINGLED + 0.5 * blade.thickness + LYING_ROOT;
    let at = form.at(bearing, LYING_FROM, 1.0) - Vector3::y() * low;
    let turn = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), bearing)
        * UnitQuaternion::from_axis_angle(&Vector3::z_axis(), SHINGLED);
    (
        blade.sheet(rgb(tone(blade.seed))),
        Isometry3::from_parts(at.into(), turn),
    )
}

/// The `nth` thorn, along +Z from its root, and where it stands.
fn thorn(form: Form, nth: usize) -> (Sweep, Isometry3<f32>) {
    let own = |salt: u32| scatter(nth as u32, salt);
    let (inner, outer) = (THORNY.0.powi(2), THORNY.1.powi(2));
    let share = (inner + (outer - inner) * (nth as f32 + 0.5) / THORNS as f32).sqrt();
    let bearing = nth as f32 * GOLDEN + 0.08 * own(71);
    let (root, facing) = belly(form, bearing, share);
    let length = THORN_LENGTH * (1.0 + 0.22 * own(72));
    let (thick, thin) = (THORN_THICK.0 * length, THORN_THICK.1 * length);
    let path = [(-0.15, 1.15), (0.1, 0.9), (0.45, 0.62), (0.8, 0.44)]
        .iter()
        .map(|&(along, share)| (along, share * thick))
        .chain([(0.93, thin), (1.0, 0.45 * thin), (1.01, 0.0)])
        .map(|(along, radius)| (Vector3::z() * (along * length), radius))
        .collect();
    // They lean outward a little more than the skin they stand on faces.
    let way = facing + out(bearing) * 0.25;
    let turn = UnitQuaternion::rotation_between(&Vector3::z(), &way)
        .unwrap_or_else(|| UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI));
    (
        Sweep::through(path).sides(7).rings(1),
        Isometry3::from_parts(root.into(), turn),
    )
}

/// The parts of a tendril: its stem, then its beads.
fn tendril(strand: &Strand) -> Vec<Part> {
    let astern = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), PI + strand.fanned);
    let first = strand.beads[0];
    let stem = Sweep::through(vec![
        (Vector3::new(0.0, 0.05, -0.02), 0.6 * first),
        (Vector3::new(0.0, 0.01, 0.1), 0.45 * first),
        (Vector3::new(0.0, 0.0, 0.3), 0.32 * first),
        (Vector3::new(0.0, 0.0, 0.7 * strand.stem), 0.32 * first),
        (Vector3::new(0.0, 0.0, strand.stem), 0.4 * first),
    ])
    .sides(8)
    .rings(3)
    .colour(rgb(STRAND[0]));
    let mut parts = vec![Part::new()
        .transform(Transform {
            translation: strand.root,
            ..Transform::default()
        })
        .shape(stem, HORN)];

    let mut out_to = strand.stem;
    let last = (strand.beads.len() - 1) as f32;
    for (nth, (&radius, step)) in strand.beads.iter().zip(strand.steps()).enumerate() {
        out_to += step;
        let along = nth as f32 / last;
        let colour = if along < 0.5 {
            STRAND[0].lerp(&STRAND[1], smoothstep(0.1, 0.5, along))
        } else {
            STRAND[1].lerp(&STRAND[2], smoothstep(0.55, 1.0, along))
        };
        let profile = BEAD
            .iter()
            .map(|&(across, along)| (across * radius, along * radius))
            .collect();
        let bead = Lathe::new(profile, BEAD_SIDES).colour(rgb(colour));
        let along_z = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), FRAC_PI_2);
        parts.push(
            Part::new()
                .transform(Transform {
                    translation: strand.root + astern * (Vector3::z() * out_to),
                    ..Transform::default()
                })
                .shape_at(
                    bead,
                    Isometry3::from_parts(Translation3::identity(), along_z),
                    HORN,
                ),
        );
    }
    parts
}

fn rgb(colour: Vector3<f32>) -> Colour {
    Colour::rgb(colour.x, colour.y, colour.z)
}

/// The shade on each lying petal's low side, where the next lies over it.
struct UnderTheNext(Form);

impl Tint for UnderTheNext {
    fn over(&self, spot: &Spot, paint: Vector3<f32>) -> Vector3<f32> {
        let down = self.0.half.y - spot.pos.y;
        let deep = smoothstep(0.014, 0.05, down);
        paint.component_mul(&Vector3::repeat(1.0).lerp(&UNDER_THE_NEXT, deep))
    }
}

/// Its hide's colours: dark under the florets, a lip as fleshy as the petals,
/// and a blue belly, darker in its grooves.
struct HidePaint(Form);

impl Tint for HidePaint {
    fn over(&self, spot: &Spot, _: Vector3<f32>) -> Vector3<f32> {
        let height = spot.pos.y / self.0.half.y;
        let (share, bearing) = self.0.share_of(&spot.pos);
        let wander = 0.1 * fbm_perlin_3d(bearing * 6.0, share, 0.0, 2, 0.5, 91);
        let blue = BELLY.lerp(
            &GROOVE,
            0.85 * groove(bearing) * smoothstep(0.1, 0.35, share),
        );
        let flesh = LIP.lerp(&BETWEEN_FLORETS, smoothstep(0.86, 0.8, share));
        blue.lerp(&flesh, smoothstep(0.1, 0.5, height + wander))
    }
}

/// The dark between its florets.
struct BetweenFlorets(Form);

impl Tint for BetweenFlorets {
    fn over(&self, spot: &Spot, paint: Vector3<f32>) -> Vector3<f32> {
        let down = self.0.half.y - spot.pos.y;
        let deep = smoothstep(0.009, 0.026, down);
        paint.lerp(&BETWEEN_FLORETS, deep)
    }
}

/// A thorn's colour, blue where it leaves the hide and pale as horn at its tip.
struct ThornPaint(Form);

impl Tint for ThornPaint {
    fn over(&self, spot: &Spot, _: Vector3<f32>) -> Vector3<f32> {
        let (share, bearing) = self.0.share_of(&spot.pos);
        let (skin, facing) = belly(self.0, bearing, share.min(0.98));
        let out = (spot.pos - skin).dot(&facing) / THORN_LENGTH;
        THORN.0.lerp(&THORN.1, smoothstep(0.35, 0.8, out))
    }
}
