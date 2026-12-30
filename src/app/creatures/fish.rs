//! Fish — small fish that dart away from the player.
//!
//! A swimmer ([`Swimmer`]) with a skittish brain: it noses about the water
//! until something comes close, then bolts. It cannot be hurt and is not a
//! threat; it is there to make the water look lived in, and to be lovely
//! where the bestiary is not. There are two kinds, one picked by each
//! fish's position, so a shoal authored in one spot is not a row of
//! copies. `visual_bench fish` shows them.
//!
//! ```text
//!   pearl flier   slim, the bigger by far (drawn twice the size it is
//!                 sculpted), warm pearl, cool silver along its back, a
//!                 rose sheen down its flank; wide white fins it could
//!                 fly on, and a forked tail
//!   veil fish     deep and round, pearl flushed coral above; a tall
//!                 sail of a dorsal fin and a long drooping veil of a tail
//! ```
//!
//! Each is a clay body (`BODY`, mother-of-pearl), its fins rayed webs
//! (`FIN`, horn: nacre on a web catches the sun too hot) and bead eyes
//! (`EYE`), in about three thousand triangles: decorative, and many.

use std::f32::consts::PI;
use std::sync::Arc;

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::anatomy::add_bead_eye;
use super::fish_anatomy::Countershade;
use super::in_water::spawn_point_in_water;
use super::look::{Likeness, Painted};
use super::palette::{self, Paint, BESTIARY};
use super::sculpted::Exhibit;
use crate::animation::swim::{Flap, Stroke, SwimRig, Wave};
use crate::app::spawnables::shared::textures::seed_from_ground;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::character::CharacterIntent;
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::creature::{Brain, Perception, Swimmer};
use crate::model::Transform;
use crate::physics::{ColliderDesc, ConstraintKind, RigidBodyDesc};
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;
use crate::sculpture::{Mottle, Part, Sculpture, Slot, Spot, Spots, Tint};
use crate::shape::{Ellipsoid, Fin, FinPaint, FinRay, Ovoid, Scaled, Sweep};
use crate::systems::PhysicsResource;
use crate::terrain::GroundSpot;

/// As dense as the water, so it neither sinks nor floats: buoyancy holds it
/// where it swims and its fins only have to move it.
const DENSITY: f32 = 1000.0;

/// Radius of the sphere it collides as, m, at a kind's sculpted size: its
/// body's depth, not its length, so it can slip close past a rock.
const COLLIDER_RADIUS: f32 = 0.1;

/// How far it keeps from the surface and the floor, m, at a kind's
/// sculpted size.
const CLEARANCE: f32 = 0.2;

/// Its slots, and the bestiary paint each is drawn in: a body of
/// eggshell, which reads as painted where anything glossier reads as
/// plastic or chrome; studs and dots of gilt, as the turtle
/// wears, in horn painted their colour (a metal shows only what it
/// reflects, and on a stud a few millimetres across that is a black dot).
const BODY: Slot = Slot(0);
const FIN: Slot = Slot(1);
const EYE: Slot = Slot(2);
const STUD: Slot = Slot(3);
const PAINTS: [Paint; 4] = [Paint::Shell, Paint::Horn, Paint::Wet, Paint::Horn];

/// Segments round a stud: it is a few millimetres across.
const STUD_SEGMENTS: u32 = 6;

/// Sides round a body, and rings from one station of its profile to the
/// next.
const BODY_SIDES: u32 = 16;
const BODY_RINGS: u32 = 3;

/// A fish's body: round sections swept from its snout to its tail, then
/// drawn in from side to side.
struct Profile {
    /// Its stations, snout first: how far forward each is, how high its
    /// middle, and its half-depth there, m.
    stations: &'static [(f32, f32, f32)],
    /// Its half-width over its half-depth.
    width: f32,
}

impl Profile {
    /// The body as a shape, in `colour`.
    fn body(&self, colour: Colour) -> Scaled<Sweep> {
        let path = self
            .stations
            .iter()
            .map(|&(z, y, r)| (v(0.0, y, z), r))
            .collect();
        let sweep = Sweep::through(path)
            .sides(BODY_SIDES)
            .rings(BODY_RINGS)
            .colour(colour);
        Scaled::new(sweep, Vector3::zeros(), v(self.width, 1.0, 1.0))
    }

    /// Its middle's height and its half-depth at `z`, between stations.
    fn at(&self, z: f32) -> (f32, f32) {
        let pair = self
            .stations
            .windows(2)
            .find(|pair| z <= pair[0].0 && z >= pair[1].0);
        match pair {
            Some([a, b]) => {
                let t = (a.0 - z) / (a.0 - b.0).max(1e-6);
                (a.1 + (b.1 - a.1) * t, a.2 + (b.2 - a.2) * t)
            }
            _ => (0.0, 0.0),
        }
    }

    /// The height of its back at `z`, m.
    fn back(&self, z: f32) -> f32 {
        let (y, r) = self.at(z);
        y + r
    }

    /// The height of its belly at `z`, m.
    fn belly(&self, z: f32) -> f32 {
        let (y, r) = self.at(z);
        y - r
    }
}

/// The pearl flier's body: a torpedo, a tapered snout, a slim tail stalk.
const PEARL_FLIER_BODY: Profile = Profile {
    stations: &[
        (0.216, -0.007, 0.0002),
        (0.208, -0.007, 0.008),
        (0.188, -0.005, 0.021),
        (0.15, -0.001, 0.039),
        (0.11, 0.002, 0.05),
        (0.06, 0.003, 0.055),
        (-0.02, 0.003, 0.052),
        (-0.1, 0.004, 0.036),
        (-0.17, 0.006, 0.017),
        (-0.198, 0.006, 0.0105),
        (-0.205, 0.006, 0.0002),
    ],
    width: 0.78,
};

/// The veil fish's body: deep and short, its tail stalk short too.
const VEIL_FISH_BODY: Profile = Profile {
    stations: &[
        (0.153, 0.0, 0.0002),
        (0.148, 0.0, 0.016),
        (0.13, 0.006, 0.045),
        (0.09, 0.01, 0.072),
        (0.03, 0.006, 0.086),
        (-0.04, 0.002, 0.08),
        (-0.1, 0.002, 0.045),
        (-0.138, 0.004, 0.014),
        (-0.15, 0.004, 0.0002),
    ],
    width: 0.42,
};

/// A kind of fish: what its look is catalogued as, its sculpture, and
/// its look.
struct Kind {
    name: &'static str,
    describe: fn() -> Sculpture,
    look: &'static Likeness,
    /// How it swims.
    stroke: fn() -> Stroke,
    /// How far below its origin its lowest fin reaches, m, as sculpted:
    /// how high a tool holds it off the ground.
    depth: f32,
    /// How many times larger it is drawn, and its body made, than it is
    /// sculpted.
    size: f32,
}

static PEARL_FLIER: Likeness = Likeness::new(pearl_flier, &PAINTS);
static VEIL_FISH: Likeness = Likeness::new(veil_fish, &PAINTS);

/// How many times larger the pearl flier is drawn than it is sculpted:
/// the bigger of the two, as the leaping fish in the garden is.
const PEARL_FLIER_SIZE: f32 = 2.0;

/// Its part drawn `size` times as large as it is sculpted.
fn sized(size: f32) -> Transform {
    Transform {
        scale: Vector3::repeat(size),
        ..Transform::default()
    }
}

/// The kinds, one picked by each fish's position.
static KINDS: [Kind; 2] = [
    Kind {
        name: "fish_pearl_flier",
        describe: pearl_flier,
        look: &PEARL_FLIER,
        stroke: pearl_flier_stroke,
        depth: 0.1,
        size: PEARL_FLIER_SIZE,
    },
    Kind {
        name: "fish_veil_fish",
        describe: veil_fish,
        look: &VEIL_FISH,
        stroke: veil_fish_stroke,
        depth: 0.17,
        size: 1.0,
    },
];

/// The pearl flier's stroke: a quick, tight beat of its tail, and its
/// wings lifted and lowered a little behind it.
fn pearl_flier_stroke() -> Stroke {
    Stroke {
        waves: vec![Wave {
            start: 0.08,
            ramp: 0.28,
            wavelength: 0.38,
            sway: (0.012, 0.03),
        }],
        flap: Some(Flap {
            beyond: 0.042,
            swing: (0.18, 0.4),
            lag: 1.2,
        }),
    }
}

/// The veil fish's stroke: a longer, looser wave, which its veil carries
/// on behind it, and its small pectorals sculling.
fn veil_fish_stroke() -> Stroke {
    Stroke {
        waves: vec![Wave {
            start: 0.05,
            ramp: 0.25,
            wavelength: 0.42,
            sway: (0.014, 0.03),
        }],
        flap: Some(Flap {
            beyond: 0.034,
            swing: (0.25, 0.4),
            lag: 1.2,
        }),
    }
}

/// The seed of the fin on `side` (+1 its right, −1 its left) of a pair
/// seeded from `base`.
fn sided_seed(base: u32, side: f32) -> u32 {
    if side > 0.0 {
        base
    } else {
        base + 1
    }
}

/// A point as three numbers.
fn v(x: f32, y: f32, z: f32) -> Vector3<f32> {
    Vector3::new(x, y, z)
}

/// The fins' faint unevenness, and the body's.
const FIN_MOTTLE: Mottle = Mottle {
    frequency: 30.0,
    value: 0.08,
    warmth: 0.04,
    seed: 41,
};
const BODY_MOTTLE: Mottle = Mottle {
    frequency: 22.0,
    value: 0.07,
    warmth: 0.05,
    seed: 42,
};

/// A fin as fine as a small fish's: thin rays, a thinner web, its edge
/// smooth and whole (these fish are young and well).
fn fin(rays: Vec<FinRay>, paint: FinPaint, seed: u32, rows: u32) -> Fin {
    Fin::on(rays, paint, seed)
        .thick(0.0014, 0.0005)
        .edged(0.0, 0.0)
        .divided(2, rows)
}

/// Spots scattered over a patch, each as how far along it and how far
/// across it, 0 to 1: even enough to cover it, uneven enough not to read
/// as rows.
const SCATTER: [(f32, f32); 6] = [
    (0.08, 0.3),
    (0.3, 0.75),
    (0.45, 0.15),
    (0.62, 0.55),
    (0.8, 0.9),
    (0.95, 0.35),
];

/// A stud of `radius` in `colour`, sunk by half into a surface at `at`.
fn stud(at: Vector3<f32>, radius: f32, colour: Colour) -> Ovoid {
    Ovoid::new(Ellipsoid::ball(radius, at), colour).segments(STUD_SEGMENTS)
}

/// How far out to its side `profile`'s surface is at `z`, `y` high, m.
fn flank_at(profile: &Profile, z: f32, y: f32) -> f32 {
    let (middle, r) = profile.at(z);
    profile.width * (r * r - (y - middle) * (y - middle)).max(0.0).sqrt()
}

/// Faint freckles along the back, fading out down the flank below `from`
/// (m high): the turtle's warm freckling, finer.
fn freckles(from: f32, salt: u32) -> impl Tint {
    let spots = Spots {
        frequency: 55.0,
        presence: 0.35,
        radius: (0.25, 0.45),
        tint: Vector3::new(0.62, 0.52, 0.44),
        salt,
    };
    Painted(move |spot: &Spot, paint: Vector3<f32>| {
        let shown = ((spot.pos.y - from) / 0.02).clamp(0.0, 1.0);
        let cover = spots.cover(spot.pos) * shown * 0.7;
        paint.component_mul(&v(1.0, 1.0, 1.0).lerp(&spots.tint, cover))
    })
}

/// The edge of a gill cover crossing the flank at `z` (m forward), bowed
/// back above and below: a fine dark crescent, the one line that says
/// where the head ends.
fn gill(z: f32) -> impl Tint {
    Painted(move |spot: &Spot, paint: Vector3<f32>| {
        let edge = z - 6.0 * spot.pos.y * spot.pos.y;
        let off = (spot.pos.z - edge) / 0.0045;
        let line = (-off * off).exp() * spot.normal.x.abs();
        paint * (1.0 - 0.35 * line)
    })
}

/// `part` with a bead eye of `radius` on each side at `centre` (its +X
/// side), turned a little forward of straight out.
fn eyes(part: Part, radius: f32, centre: Vector3<f32>, iris: (f32, f32, f32)) -> Part {
    [1.0_f32, -1.0].into_iter().fold(part, |part, side| {
        let look = v(side, 0.05, 0.25).normalize();
        let at = Isometry3::from_parts(
            Translation3::new(side * centre.x, centre.y, centre.z),
            UnitQuaternion::face_towards(&look, &Vector3::y()),
        );
        add_bead_eye(part, radius, iris, at, EYE)
    })
}

/// How high the line down the pearl flier's flank is at `z`, m: level
/// along its body, rising a little to its tail.
fn flier_line(z: f32) -> f32 {
    0.004 - 0.03 * z.min(0.0)
}

/// A slim silver fish after the one leaping past the unicorn in the
/// garden: a torpedo of a body, cool silver along its back, pearl beneath,
/// a rose sheen along its flank; two wide white fins held up like wings,
/// a big forked tail, a small dorsal fin and two pelvic fins; a row of
/// gilt dots down its flank, faint freckles on its back, and small eyes
/// ringed in gold. In its body's frame: +Z forward, +Y up, the collider's
/// centre at the origin.
fn pearl_flier() -> Sculpture {
    let pearl = Colour::new(0.88, 0.84, 0.76, 1.0);
    let gilt = Colour::new(1.0, 0.7, 0.3, 1.0);
    let body = PEARL_FLIER_BODY.body(pearl);

    let white = FinPaint {
        ray: (0.58, 0.57, 0.56),
        web: (0.84, 0.82, 0.78),
        edge: (0.96, 0.95, 0.93),
    };
    let mut part = Part::new()
        .transform(sized(PEARL_FLIER_SIZE))
        .shape(body, BODY);
    // The wings: seven rays from just behind the gill, the leading one
    // longest, held high and swept back.
    for side in [1.0_f32, -1.0] {
        let rays = (0..7)
            .map(|ray| {
                let a = ray as f32 / 6.0;
                let root = v(side * 0.03, -0.004 - 0.008 * a, 0.078 - 0.03 * a);
                let sweep = 0.35 + 1.0 * a;
                let lift = 0.75 - 0.5 * a;
                let way = v(
                    side * sweep.cos() * lift.cos(),
                    lift.sin(),
                    -sweep.sin() * lift.cos(),
                );
                let long = 0.22 - 0.1 * a.powf(1.2);
                FinRay::new(root, root + way * long).bowed(v(0.0, -0.05 * long, -0.04 * long))
            })
            .collect();
        let wing = fin(rays, white, sided_seed(61, side), 5).bellied(side * 0.014);
        part = part.shape(wing, FIN);
        // Pelvic fins, small, down and back.
        let rays = (0..3)
            .map(|ray| {
                let a = ray as f32 / 2.0;
                let root = v(side * 0.014, -0.044, 0.0 - 0.012 * a);
                let way = v(side * 0.35, -0.75, -0.6 - 0.4 * a).normalize();
                FinRay::new(root, root + way * (0.045 - 0.012 * a))
            })
            .collect();
        part = part.shape(fin(rays, white, sided_seed(63, side), 4), FIN);
    }
    // A forked tail: seven rays fanned up and down, the outer ones long.
    let tail = (0..7)
        .map(|ray| {
            let a = ray as f32 / 3.0 - 1.0;
            let root = v(0.0, 0.006 + 0.008 * a, -0.192);
            let angle = 0.8 * a;
            let way = v(0.0, angle.sin(), -angle.cos());
            let long = 1.6 * (0.055 + 0.08 * a.abs().powf(1.5));
            FinRay::new(root, root + way * long)
        })
        .collect();
    part = part.shape(fin(tail, white, 67, 5), FIN);
    // A small dorsal fin, leaning back.
    let dorsal = (0..4)
        .map(|ray| {
            let a = ray as f32 / 3.0;
            let z = 0.04 - 0.08 * a;
            let root = v(0.0, PEARL_FLIER_BODY.back(z) - 0.006, z);
            let lean = 0.55 + 0.35 * a;
            FinRay::new(
                root,
                root + v(0.0, lean.cos(), -lean.sin()) * (0.06 - 0.035 * a),
            )
        })
        .collect();
    part = part.shape(fin(dorsal, white, 68, 5), FIN);
    // A row of gilt dots along the line down each flank.
    for side in [1.0_f32, -1.0] {
        for dot in 0..4 {
            let z = 0.07 - 0.055 * dot as f32;
            let y = flier_line(z);
            let at = v(side * flank_at(&PEARL_FLIER_BODY, z, y), y, z);
            part = part.shape(stud(at, 0.0032, gilt), STUD);
        }
    }

    let part = eyes(part, 0.0095, v(0.026, 0.01, 0.142), (0.78, 0.56, 0.2))
        .tint(
            BODY,
            Countershade {
                span: (-0.055, 0.058),
                back: v(0.5, 0.56, 0.66),
                belly: v(1.08, 1.06, 1.02),
                flank: (0.22, 0.5),
            },
        )
        .tint(
            BODY,
            // A warm rose-gilt stripe down the flank, as on the leaping
            // fish where the low sun catches it; none on the head.
            Painted(|spot: &Spot, paint: Vector3<f32>| {
                let off = (spot.pos.y - flier_line(spot.pos.z)) / 0.007;
                let behind_head = ((0.115 - spot.pos.z) / 0.03).clamp(0.0, 1.0);
                let sheen = (-off * off).exp() * (1.0 - spot.normal.y.abs()) * behind_head;
                paint.component_mul(&v(1.0, 1.0, 1.0).lerp(&v(1.14, 0.98, 0.84), sheen))
            }),
        )
        .tint(BODY, freckles(0.02, 43))
        .tint(BODY, gill(0.112))
        .tint(BODY, BODY_MOTTLE)
        .tint(FIN, FIN_MOTTLE);
    Sculpture::new().part(part)
}

/// A deep, round fish: pearl, flushed coral along its back and on its
/// lips; a tall sail of a dorsal fin swept back to a point, gilt
/// flecks over its shoulder, a matching fin beneath, short webbed ventrals, small
/// round pectorals, and a veil of a tail that droops behind it as it
/// swims. Gold eyes. In its body's frame, as the pearl flier is.
fn veil_fish() -> Sculpture {
    let pearl = Colour::new(0.86, 0.78, 0.7, 1.0);
    let gilt = Colour::new(1.0, 0.62, 0.18, 1.0);
    let body = VEIL_FISH_BODY.body(pearl);

    let coral = FinPaint {
        ray: (0.68, 0.3, 0.24),
        web: (0.86, 0.56, 0.48),
        edge: (0.97, 0.92, 0.88),
    };
    let mut part = Part::new().shape(body, BODY);
    // The sail: rooted along the back, rising swept back, longest behind.
    let sail = (0..6)
        .map(|ray| {
            let a = ray as f32 / 5.0;
            let z = 0.06 - 0.13 * a;
            let root = v(0.0, VEIL_FISH_BODY.back(z) - 0.007, z);
            let lean = 0.3 + 0.75 * a;
            let long = 0.07 + 0.1 * a;
            FinRay::new(root, root + v(0.0, lean.cos(), -lean.sin()) * long).bowed(v(
                0.0,
                0.0,
                -0.08 * long,
            ))
        })
        .collect();
    part = part.shape(fin(sail, coral, 71, 6), FIN);
    // Its fellow beneath.
    let anal = (0..5)
        .map(|ray| {
            let a = ray as f32 / 4.0;
            let z = 0.0 - 0.09 * a;
            let root = v(0.0, VEIL_FISH_BODY.belly(z) + 0.007, z);
            let lean = 0.35 + 0.7 * a;
            let long = 0.05 + 0.07 * a;
            FinRay::new(root, root + v(0.0, -lean.cos(), -lean.sin()) * long)
        })
        .collect();
    part = part.shape(fin(anal, coral, 72, 6), FIN);
    // The veil: drooping, its lower lobe the longest, sagging as it trails.
    let veil = (0..7)
        .map(|ray| {
            let a = ray as f32 / 3.0 - 1.0;
            let root = v(0.0, 0.004 + 0.009 * a, -0.143);
            let angle = 0.7 * a - 0.55;
            let way = v(0.0, angle.sin(), -angle.cos());
            let long = 0.17 + 0.05 * (1.0 - a * a) + 0.04 * (-a).max(0.0);
            FinRay::new(root, root + way * long).bowed(v(0.012 * a, -0.08 * long, 0.0))
        })
        .collect();
    part = part.shape(fin(veil, coral, 73, 6).bellied(0.006), FIN);
    for side in [1.0_f32, -1.0] {
        // Small round pectoral fans, held out and back.
        let rays = (0..5)
            .map(|ray| {
                let a = ray as f32 / 4.0;
                let root = v(side * 0.026, -0.016 - 0.008 * a, 0.062 - 0.012 * a);
                let sweep = 0.6 + 0.9 * a;
                let way = v(side * sweep.cos(), -0.2, -sweep.sin()).normalize();
                let long = 0.05 + 0.012 * (a * PI).sin();
                FinRay::new(root, root + way * long)
            })
            .collect();
        part = part.shape(fin(rays, coral, sided_seed(74, side), 4), FIN);
        // A short webbed ventral fin each side.
        let rays = (0..3)
            .map(|ray| {
                let a = ray as f32 / 2.0;
                let root = v(side * 0.01, -0.072 + 0.004 * a, 0.03 - 0.014 * a);
                let way = v(side * 0.2, -0.75, -0.6 - 0.5 * a).normalize();
                FinRay::new(root, root + way * (0.055 - 0.01 * a))
            })
            .collect();
        part = part.shape(fin(rays, coral, sided_seed(76, side), 4), FIN);
        // Gilt flecks scattered over the shoulder, as if dusted on.
        for fleck in 0..6 {
            let (along, up) = SCATTER[fleck];
            let z = 0.09 - 0.08 * along;
            let y = VEIL_FISH_BODY.back(z) - 0.012 - 0.04 * up;
            let at = v(side * flank_at(&VEIL_FISH_BODY, z, y), y, z);
            part = part.shape(stud(at, 0.0022, gilt), STUD);
        }
    }

    let part = eyes(part, 0.012, v(0.026, 0.022, 0.105), (0.8, 0.52, 0.16))
        .tint(
            BODY,
            Countershade {
                span: (-0.085, 0.085),
                back: v(1.0, 0.5, 0.42),
                belly: v(1.08, 1.06, 1.04),
                flank: (0.35, 0.58),
            },
        )
        .tint(
            BODY,
            // Its lips, flushed.
            Painted(|spot: &Spot, paint: Vector3<f32>| {
                let lip = ((spot.pos.z - 0.135) / 0.012).clamp(0.0, 1.0);
                paint.component_mul(&v(1.0, 1.0, 1.0).lerp(&v(1.0, 0.6, 0.55), lip))
            }),
        )
        .tint(BODY, freckles(0.04, 44))
        .tint(BODY, gill(0.078))
        .tint(BODY, BODY_MOTTLE)
        .tint(FIN, FIN_MOTTLE);
    Sculpture::new().part(part)
}

/// A fish.
#[derive(Deserialize)]
pub struct FishDef {
    /// The bed of the water it starts in.
    pub pos: GroundSpot,
    /// How close the player may come before it bolts, m.
    #[serde(default = "FishDef::default_flee_range")]
    pub flee_range: f32,
}

impl FishDef {
    pub fn default_flee_range() -> f32 {
        4.0
    }

    /// Radius of the sphere it collides as, m.
    fn collider_radius(&self) -> f32 {
        COLLIDER_RADIUS * self.kind().size
    }

    fn mass(&self) -> f32 {
        (4.0 / 3.0) * PI * self.collider_radius().powi(3) * DENSITY
    }

    /// Which of [`KINDS`] it is.
    fn kind(&self) -> &'static Kind {
        &KINDS[seed_from_ground(self.pos, 7) as usize % KINDS.len()]
    }

    /// Its rig: its look at its finest, in the level's bestiary
    /// materials, and its stroke.
    fn rig(&self, bestiary: &[MaterialId]) -> SwimRig {
        let kind = self.kind();
        SwimRig::new(kind.look.model(bestiary), Arc::new((kind.stroke)()))
    }

    /// Each kind's rig in the palette's own slots, named: for tools that
    /// draw its stroke.
    pub fn swim_rigs() -> Vec<(&'static str, SwimRig)> {
        let palette: Vec<MaterialId> = Paint::ALL.iter().map(|paint| paint.id()).collect();
        KINDS
            .iter()
            .map(|kind| {
                let rig = SwimRig::new(kind.look.model(&palette), Arc::new((kind.stroke)()));
                (kind.name, rig)
            })
            .collect()
    }

    /// Each kind, set out level for a tool to draw.
    pub fn exhibits() -> Vec<Exhibit> {
        KINDS
            .iter()
            .map(|kind| Exhibit {
                name: kind.name,
                model: kind.look.exhibited(),
                poses: vec![Transform::default()],
                shaped: Vec::new(),
                lift: kind.depth * kind.size + 0.02,
                reach: 0.45 * kind.size,
            })
            .collect()
    }
}

impl Spawnable for FishDef {
    fn material_count(&self) -> usize {
        Paint::ALL.len()
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        Ok(ctx.palette(BESTIARY, palette::materials))
    }

    fn sculpt_looks(&self) {
        self.kind().look.sculpted();
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let swimmer = Swimmer {
            mass: self.mass(),
            yaw_inertia: 0.4 * self.mass() * self.collider_radius().powi(2),
            sprint_speed: 3.0,
            cruise_speed: 0.9,
            accel_time: 0.25,
            depth_share: 0.25,
            clearance: CLEARANCE * self.kind().size,
            beat_rate: 4.0,
            beat_swing: 0.12,
            beat_phase: self.pos.x * 3.1 + self.pos.z * 1.7,
            turn_rate: 4.0,
        };
        let Some(start) =
            spawn_point_in_water(world, self.pos, swimmer.depth_share, swimmer.clearance)
        else {
            return Vec::new();
        };
        let rig = self.rig(materials);

        let body_handle = {
            let mut physics = world.write_resource::<PhysicsResource>();
            let handle = physics
                .world
                .create_body(RigidBodyDesc::dynamic().position(start));
            physics.world.attach_collider(
                handle,
                ColliderDesc::sphere(self.collider_radius())
                    .density(DENSITY)
                    .friction(0.3),
            );
            // Level in the water; its fins turn it about the vertical only.
            physics
                .world
                .create_constraint(ConstraintKind::KeepAttitude {
                    body: handle,
                    pitch: 0.0,
                    compliance: 0.0,
                    max_impulse: f32::INFINITY,
                    righting_rate: f32::INFINITY,
                });
            handle
        };

        vec![world
            .create_entity()
            .with(Position(start.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation::default())
            .with(RigidBodyComponent(body_handle))
            .with(ModelInstance::new(rig.model().clone()))
            .with(rig)
            .with(Renderable)
            .with(CharacterIntent::default())
            .with(Perception::ground_creature(10.0))
            .with(Brain::skittish(self.flee_range))
            .with(swimmer)
            .build()]
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`). One a kind.
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    KINDS
        .iter()
        .map(|kind| (kind.name, (kind.describe)()))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Most triangles a kind may have at its finest: fish are decorative,
    /// and a level holds many.
    const MOST_TRIANGLES: usize = 3200;

    #[test]
    fn each_kind_is_whole_and_cheap_enough_to_shoal() {
        for kind in &KINDS {
            let sculpted = (kind.describe)().sculpt();
            let triangles: usize = sculpted
                .meshes_at(0)
                .map(|(_, _, mesh)| mesh.indices.len() / 3)
                .sum();
            assert!(triangles > 500, "{} is next to nothing", kind.name);
            assert!(
                triangles <= MOST_TRIANGLES,
                "{} is {triangles} triangles",
                kind.name
            );
            for (_, slot, mesh) in sculpted.meshes_at(0) {
                for vertex in &mesh.vertices {
                    assert!(
                        vertex.pos.norm() < 0.4,
                        "{}: {slot:?} reaches {} m from its middle",
                        kind.name,
                        vertex.pos.norm()
                    );
                }
            }
        }
    }
}
