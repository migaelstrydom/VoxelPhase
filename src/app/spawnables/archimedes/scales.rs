//! The balance's pieces, described in its frame: the beam lies along x, the
//! frame that holds it stands across it along z, and the middle of it all is
//! on the ground at the origin.
//!
//! ```text
//!              ▄▄█▄▄            the lintel, on two columns, and under it
//!   ───────────══●══─────────── the axle; the beam, level
//!      ╱╲        │        ╱╲
//!     ╱  ╲       │       ╱  ╲   rods
//!    ╱    ╲      ◆      ╱    ╲  the bob, on the beam's tongue
//!   ▔▔▔▔▔▔▔▔           ▔▔▔▔▔▔▔▔ the pans
//! ```
//!
//! The pans hang from points on a line through the axle, so the load they
//! carry does nothing to right the beam or to tip it: only a difference
//! between them tips it, and only the bob rights it. A heavier bob makes a
//! duller balance.

use std::f32::consts::{FRAC_PI_4, TAU};

use nalgebra::{Point3, Vector2, Vector3};

use super::quarry::{GILDED_BRONZE, GILDED_OAK, GILDED_STONE, OAK, STONE};
use crate::app::spawnables::masonry::{Rock, Solid, Stone};
use crate::app::spawnables::shared::gilt::GOLD;
use crate::rendering::colour::Colour;

/// The axle's height, m.
const AXLE: f32 = 3.75;
/// From the axle to the point each pan hangs from, m.
const ARM: f32 = 2.2;
/// How far under a pan the ground is when the beam is level, m: what stops a
/// pan going down.
pub(super) const CLEARANCE: f32 = 0.4;

/// The columns: how far each is from the beam, their height, m.
const COLUMN_OUT: f32 = 0.9;
const COLUMN_TOP: f32 = 4.0;
/// The lintel's half extents along x and z, and its thickness, m.
const LINTEL: (f32, f32, f32) = (0.36, 1.25, 0.42);
/// The cheeks under it that hold the axle: from the beam's middle to their
/// near and far sides, and half their width, m. Nearer the beam than about
/// 5 cm they would rub.
const CHEEK: (f32, f32, f32) = (0.15, 0.24, 0.13);

/// Half the beam's thickness along z, and half its depth at the axle and at
/// its ends, m.
const BEAM_HALF_THICKNESS: f32 = 0.09;
const BEAM_HALF_DEPTH: (f32, f32) = (0.15, 0.06);
/// How far the beam reaches past the pans' points, m.
const BEAM_END: f32 = 0.12;
/// How far under the axle the bob's middle is, and its radius, m.
const BOB_AT: f32 = 1.45;
const BOB: f32 = 0.15;

/// A pan: sides, the radius to its corners, how thick it is, and how far its
/// rim stands over its floor and how wide it is, m.
const PAN_SIDES: usize = 8;
const PAN_RADIUS: f32 = 1.05;
const PAN_THICKNESS: f32 = 0.05;
const RIM: (f32, f32) = (0.2, 0.05);
/// The gap from a pan's top to the beam, and half its rods' width, m.
const ROD_HEAD: f32 = 0.16;
const ROD: f32 = 0.018;

fn gilded(rock: Rock, solid: &Solid) -> Stone {
    Stone::new(rock, solid).drawn(solid, Colour::new(GOLD.x, GOLD.y, GOLD.z, 1.0))
}

/// The point the beam turns about.
pub(super) fn axle() -> Point3<f32> {
    Point3::new(0.0, AXLE, 0.0)
}

/// The point a pan hangs from, on the beam's `side` (-1 or 1), with the beam
/// level.
pub(super) fn hanger(side: f32) -> Point3<f32> {
    Point3::new(side * ARM, AXLE, 0.0)
}

/// The height of the pans' floors when the beam is level, m.
#[cfg(all(test, feature = "physics_scenarios"))]
pub(super) fn floor() -> f32 {
    CLEARANCE + PAN_THICKNESS
}

/// How far the beam tips before the lower pan is on the ground, radians.
pub(super) fn furthest_tilt() -> f32 {
    (CLEARANCE / ARM).asin()
}

/// Half the ground it covers, along x and z, m.
pub(super) fn half_footprint() -> (f32, f32) {
    (ARM + PAN_RADIUS, LINTEL.1)
}

/// The frame's pieces, from the ground up: two columns, then the lintel, its
/// last stone what the axle turns in.
pub(super) fn frame() -> Vec<Vec<Stone>> {
    let column = |z: f32| {
        let at = Vector3::z() * z;
        let foot = Solid::block(
            Vector3::new(-0.38, 0.0, -0.34),
            Vector3::new(0.38, 0.22, 0.34),
        );
        let shaft = Solid::round(&[(0.22, 0.27), (COLUMN_TOP - 0.2, 0.21)], 12);
        let capital = Solid::round(&[(COLUMN_TOP - 0.2, 0.21), (COLUMN_TOP, 0.33)], 12);
        vec![
            Stone::plain(STONE, &foot.moved(at)),
            Stone::plain(STONE, &shaft.moved(at)).joined(),
            Stone::plain(STONE, &capital.moved(at)).joined(),
        ]
    };
    let (half_x, half_z, thick) = LINTEL;
    let top = COLUMN_TOP + thick;
    let lintel = Solid::block(
        Vector3::new(-half_x, COLUMN_TOP, -half_z),
        Vector3::new(half_x, top, half_z),
    );
    let (near, far, half) = CHEEK;
    let cheek = |z: (f32, f32)| {
        let profile = [
            Vector2::new(-half * 1.5, COLUMN_TOP),
            Vector2::new(-half, AXLE - 0.1),
            Vector2::new(half, AXLE - 0.1),
            Vector2::new(half * 1.5, COLUMN_TOP),
        ];
        gilded(GILDED_STONE, &Solid::prism(&profile, z.0, z.1)).joined()
    };
    vec![
        column(-COLUMN_OUT),
        column(COLUMN_OUT),
        vec![
            Stone::plain(STONE, &lintel),
            cheek((-far, -near)),
            cheek((near, far)),
        ],
    ]
}

/// The beam, its tongue and the bob on it: one part.
pub(super) fn beam() -> Vec<Stone> {
    let (deep, shallow) = BEAM_HALF_DEPTH;
    let end = ARM + BEAM_END;
    let half = BEAM_HALF_THICKNESS;
    let taper = Solid::prism(
        &[
            Vector2::new(-end, -shallow),
            Vector2::new(0.0, -deep),
            Vector2::new(end, -shallow),
            Vector2::new(end, shallow),
            Vector2::new(0.0, deep),
            Vector2::new(-end, shallow),
        ],
        -half,
        half,
    );
    let tongue = Solid::block(
        Vector3::new(-0.025, AXLE - BOB_AT, -0.025) - Vector3::y() * AXLE,
        Vector3::new(0.025, -deep, 0.025),
    );
    let bob = Solid::round(
        &[
            (-1.7 * BOB, 0.1 * BOB),
            (0.0, BOB),
            (0.6 * BOB, 0.75 * BOB),
            (0.9 * BOB, 0.25 * BOB),
        ],
        12,
    )
    .moved(-Vector3::y() * BOB_AT);
    let at = Vector3::y() * AXLE;
    let cap = |side: f32| {
        let (low, high) = (side * end - 0.05, side * end + 0.05);
        Solid::block(
            Vector3::new(low, -shallow - 0.025, -half - 0.02),
            Vector3::new(high, shallow + 0.025, half + 0.02),
        )
    };
    vec![
        Stone::plain(OAK, &taper.moved(at)),
        gilded(GILDED_OAK, &tongue.moved(at)).joined(),
        gilded(GILDED_BRONZE, &bob.moved(at)).joined(),
        gilded(GILDED_OAK, &cap(-1.0).moved(at)).joined(),
        gilded(GILDED_OAK, &cap(1.0).moved(at)).joined(),
    ]
}

/// One pan as it hangs from the origin: its floor, its rim and the rods up
/// to the beam, one part.
pub(super) fn pan() -> Vec<Stone> {
    let floor = CLEARANCE + PAN_THICKNESS - AXLE;
    let (high, wide) = RIM;
    let corner = |i: usize, radius: f32, y: f32| {
        // Turned to show a flat side to the front.
        let (sin, cos) = ((i as f32 + 0.5) * TAU / PAN_SIDES as f32).sin_cos();
        Vector3::new(radius * cos, y, radius * sin)
    };
    let ring =
        |radius: f32, y: f32| -> Vec<_> { (0..PAN_SIDES).map(|i| corner(i, radius, y)).collect() };
    let base = Solid::between(
        &ring(PAN_RADIUS, floor),
        &ring(PAN_RADIUS, floor - PAN_THICKNESS),
    );
    let rim = (0..PAN_SIDES).map(|i| {
        let ends = |y: f32| {
            [
                corner(i, PAN_RADIUS, y),
                corner(i + 1, PAN_RADIUS, y),
                corner(i + 1, PAN_RADIUS - wide, y),
                corner(i, PAN_RADIUS - wide, y),
            ]
        };
        Solid::between(&ends(floor + high), &ends(floor))
    });
    // The rods stand at the quarters, so that the front, the back and both
    // ends of the balance are open to load.
    let rods = (0..4).map(|quarter| {
        let (sin, cos) = (FRAC_PI_4 + quarter as f32 * TAU / 4.0).sin_cos();
        let out = Vector3::new(cos, 0.0, sin);
        let apothem = PAN_RADIUS * (TAU / (2 * PAN_SIDES) as f32).cos() - 0.5 * wide;
        let square = |middle: Vector3<f32>| {
            [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
                .map(|(x, z)| middle + Vector3::new(x, 0.0, z) * ROD)
        };
        Solid::between(
            &square(out * 0.03 - Vector3::y() * ROD_HEAD),
            &square(out * apothem + Vector3::y() * (floor + high)),
        )
    });
    let head = Solid::round(&[(-ROD_HEAD - 0.03, 0.06), (-ROD_HEAD + 0.03, 0.06)], 8);
    [Stone::plain(OAK, &base)]
        .into_iter()
        .chain(rim.map(|solid| Stone::plain(OAK, &solid).joined()))
        .chain(rods.map(|solid| gilded(GILDED_OAK, &solid).joined()))
        .chain([gilded(GILDED_OAK, &head).joined()])
        .collect()
}
