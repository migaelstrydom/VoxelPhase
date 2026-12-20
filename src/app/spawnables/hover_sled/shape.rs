//! The sled's look and proportions: a low, rounded plastic hull with a
//! rubber deck, a chrome bumper round its waist and four chrome pods under
//! its corners.
//!
//! ```text
//!            deck pad (rubber)
//!        ╭──────────────────────╮  ← nose kicks up
//!   ═════╡     hull (plastic)    ╞═══  chrome bumper at the waist
//!        ╰─┬──┬────────────┬──┬─╯
//!          ╰◯─╯            ╰◯─╯    chrome pods; their dark lens is where
//!                                  the field leaves (anchor)
//! ```
//!
//! The hull is a superquadric: a rounded rectangle from above, a soft slab
//! from the side, drawn as two sheets meeting under the bumper, the red
//! shell over the pale belly. The frame is the body's: `+x` forward, `+y`
//! up, and the origin the hull's middle. Its centre of mass is a little over
//! that, for the nose.
//!
//! ```text
//!   sculpture: one part, a slot per piece (SUBSTANCES' order)
//!     hull ── shell Sheet + belly Sheet      deck ── pad Sheet
//!     bumper ── closed Sweep                 pods ── housing Lathes, lens Lathes
//! ```

use std::f32::consts::{FRAC_PI_2, TAU};
use std::sync::OnceLock;

use nalgebra::{Isometry3, Vector2, Vector3};

use crate::collision::Triangle;
use crate::fit::mesh_triangles;
use crate::rendering::colour::Colour;
use crate::rendering::substance::{Substance, CHROME, PLASTIC, RUBBER};
use crate::rendering::vertex::Vertex;
use crate::sculpture::{Part, Sculpted, Sculpture, Slot};
use crate::shape::{Lathe, Sheet, Sweep};

/// Half the hull's length (`x`), width (`z`) and depth (`y`).
pub const HULL_HALF_EXTENTS: Vector3<f32> = Vector3::new(0.78, 0.115, 0.5);
/// How square the hull is from above: 2 is an ellipse, higher is boxier.
const PLAN_EXPONENT: f32 = 3.6;
/// How square it is from the side.
const PROFILE_EXPONENT: f32 = 2.6;
/// How far the nose kicks up at its tip, m, and from how far back.
const NOSE_KICK: f32 = 0.07;
const NOSE_KICK_FROM: f32 = 0.35;
/// The deck pad: its share of the hull's plan, and how far it stands proud.
const PAD_SCALE: f32 = 0.7;
const PAD_LIFT: f32 = 0.012;
/// The bumper: its tube radius, how far its centre stands out from the hull,
/// and the latitude it runs round at. Below the waist, so the red shell shows
/// from the side; under it the hull is the pale belly the field lights.
const TRIM_RADIUS: f32 = 0.024;
const TRIM_STAND_OFF: f32 = 0.012;
const TRIM_LATITUDE: f32 = -0.3;
/// Where the pods hang, in the hull's frame: their axes' `x` and `z`.
pub const POD_SPOTS: [Vector2<f32>; 4] = [
    Vector2::new(0.6, 0.33),
    Vector2::new(0.6, -0.33),
    Vector2::new(-0.6, 0.33),
    Vector2::new(-0.6, -0.33),
];
/// Radius of a pod's housing, and of the dark lens in its face.
pub const POD_RADIUS: f32 = 0.11;
const LENS_RADIUS: f32 = 0.075;
/// Height of each pod's face (where its field leaves) and of the top of its
/// housing, which is buried in the hull.
pub const POD_FACE_HEIGHT: f32 = -0.13;
const POD_TOP_HEIGHT: f32 = -0.04;

/// Divisions around the hull, and from the bumper's latitude up over the
/// shell to the top and down over the belly to the bottom.
const AROUND: u32 = 72;
const SHELL_ROWS: u32 = 16;
const BELLY_ROWS: u32 = 10;
/// Rings across the deck pad.
const PAD_RINGS: u32 = 6;
/// Divisions around the bumper's tube, and around a pod.
const TUBE_AROUND: u32 = 10;
const POD_AROUND: u32 = 32;
/// How far the lens sits up into its pod's face, m.
const LENS_RECESS: f32 = 0.004;
/// The step a surface's normal is found over, in its parameters.
const NORMAL_STEP: f32 = 1e-3;

/// The hull's shell: a saturated toy red, the complement of the field. Its
/// belly is a pale warm white, which the field below lights cyan.
const HULL_RED: Colour = Colour::rgb(0.86, 0.1, 0.08);
const BELLY_WHITE: Colour = Colour::rgb(0.86, 0.85, 0.82);
const PAD_GREY: Colour = Colour::rgb(0.16, 0.16, 0.17);
const CHROME_WHITE: Colour = Colour::rgb(0.95, 0.95, 0.97);
const LENS_BLACK: Colour = Colour::rgb(0.03, 0.035, 0.045);

/// The sled's pieces, one to a slot of its sculpture: what each is made of.
pub const SUBSTANCES: [Substance; 5] = [PLASTIC, RUBBER, CHROME, CHROME, PLASTIC];
const HULL: Slot = Slot(0);
const DECK: Slot = Slot(1);
const BUMPER: Slot = Slot(2);
const HOUSINGS: Slot = Slot(3);
const LENSES: Slot = Slot(4);

static SCULPTED: OnceLock<Sculpted> = OnceLock::new();

/// One piece of the sled's look at its finest: its mesh and what it is
/// made of.
pub struct SledPart {
    pub substance: Substance,
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
}

/// Every piece of the sled at its finest, in the hull's frame, in
/// [`SUBSTANCES`]' order.
pub fn sled_parts() -> Vec<SledPart> {
    let sculpted = sculpted();
    SUBSTANCES
        .iter()
        .enumerate()
        .map(|(slot, &substance)| {
            let mesh = sculpted.rest_mesh(0, Slot(slot));
            SledPart {
                substance,
                vertices: mesh.vertices,
                indices: mesh.indices,
            }
        })
        .collect()
}

/// The sled sculpted, once a run.
pub fn sculpted() -> &'static Sculpted {
    SCULPTED.get_or_init(|| sculpture().sculpt())
}

/// The sled's look: hull, deck, bumper and pods, each in its slot.
pub fn sculpture() -> Sculpture {
    let part = Part::new()
        .shape(shell(), HULL)
        .shape(belly(), HULL)
        .shape(deck_pad(), DECK)
        .shape(bumper(), BUMPER);
    let part = POD_SPOTS.iter().fold(part, |part, spot| {
        let at = Isometry3::translation(spot.x, 0.0, spot.y);
        part.shape_at(pod_housing(), at, HOUSINGS)
            .shape_at(pod_lens(), at, LENSES)
    });
    Sculpture::new().part(part)
}

/// The sled but for its pods, at its finest, in the hull's frame: what
/// touches.
pub fn hull_triangles() -> Vec<Triangle> {
    let sculpted = sculpted();
    let mut triangles = Vec::new();
    for slot in [HULL, DECK, BUMPER] {
        mesh_triangles(&sculpted.rest_mesh(0, slot), &mut triangles);
    }
    triangles
}

/// The pods' anchors in the hull's frame: the middle of each pod's face.
pub fn pod_anchors() -> [Vector3<f32>; 4] {
    POD_SPOTS.map(|spot| Vector3::new(spot.x, POD_FACE_HEIGHT, spot.y))
}

/// `|x|^e`, keeping the sign of `x`.
fn signed_pow(x: f32, e: f32) -> f32 {
    x.signum() * x.abs().powf(e)
}

/// How far the nose kicks up at `x`.
fn kick(x: f32) -> f32 {
    let a = HULL_HALF_EXTENTS.x;
    let t = ((x / a - NOSE_KICK_FROM) / (1.0 - NOSE_KICK_FROM)).clamp(0.0, 1.0);
    NOSE_KICK * t * t
}

/// The point on the hull at plan angle `around` and latitude `up`
/// (−π/2 at the bottom to π/2 at the top).
fn hull_point(around: f32, up: f32) -> Vector3<f32> {
    let h = HULL_HALF_EXTENTS;
    let plan = 2.0 / PLAN_EXPONENT;
    let profile = 2.0 / PROFILE_EXPONENT;
    let width = up.cos().abs().powf(profile);
    let x = h.x * signed_pow(around.cos(), plan) * width;
    let z = h.z * signed_pow(around.sin(), plan) * width;
    let y = h.y * signed_pow(up.sin(), profile);
    Vector3::new(x, y + kick(x), z)
}

/// Height of the hull's top surface over `(x, z)`, inside its outline.
fn hull_top(x: f32, z: f32) -> f32 {
    let h = HULL_HALF_EXTENTS;
    let plan = ((x / h.x).abs().powf(PLAN_EXPONENT) + (z / h.z).abs().powf(PLAN_EXPONENT))
        .powf(1.0 / PLAN_EXPONENT);
    let r = plan.min(1.0).powf(PROFILE_EXPONENT);
    h.y * (1.0 - r).max(0.0).powf(1.0 / PROFILE_EXPONENT) + kick(x)
}

/// The outward normal of the hull at plan angle `around` and latitude
/// `up`: straight up or down at its poles.
fn hull_normal(around: f32, up: f32) -> Vector3<f32> {
    let along = hull_point(around + NORMAL_STEP, up) - hull_point(around - NORMAL_STEP, up);
    let over = hull_point(around, up + NORMAL_STEP) - hull_point(around, up - NORMAL_STEP);
    let Some(normal) = along.cross(&over).try_normalize(1e-9) else {
        return Vector3::y() * up.signum();
    };
    if normal.dot(&hull_point(around, up)) < 0.0 {
        -normal
    } else {
        normal
    }
}

/// The hull above the bumper's latitude, from the bumper (`v` 0) up to the
/// top.
fn shell_surface(at: Vector2<f32>) -> (Vector3<f32>, Vector3<f32>) {
    let (around, up) = (
        at.x * TAU,
        TRIM_LATITUDE + at.y * (FRAC_PI_2 - TRIM_LATITUDE),
    );
    (hull_point(around, up), hull_normal(around, up))
}

/// The hull below the bumper's latitude, from the bumper (`v` 0) down to
/// the bottom.
fn belly_surface(at: Vector2<f32>) -> (Vector3<f32>, Vector3<f32>) {
    let (around, up) = (
        at.x * TAU,
        TRIM_LATITUDE - at.y * (FRAC_PI_2 + TRIM_LATITUDE),
    );
    (hull_point(around, up), hull_normal(around, up))
}

/// The red shell.
fn shell() -> Sheet {
    Sheet::new(AROUND, SHELL_ROWS, shell_surface).colour(HULL_RED)
}

/// The pale belly the field lights.
fn belly() -> Sheet {
    Sheet::new(AROUND, BELLY_ROWS, belly_surface).colour(BELLY_WHITE)
}

/// The deck pad's outline at plan angle `around`, on the plan.
fn pad_outline(around: f32) -> Vector2<f32> {
    let h = HULL_HALF_EXTENTS;
    let plan = 2.0 / PLAN_EXPONENT;
    Vector2::new(
        h.x * PAD_SCALE * signed_pow(around.cos(), plan),
        h.z * PAD_SCALE * signed_pow(around.sin(), plan),
    )
}

/// The point over `p` on the plan, `lift` off the top of the hull.
fn on_top(p: Vector2<f32>, lift: f32) -> Vector3<f32> {
    Vector3::new(p.x, hull_top(p.x, p.y) + lift, p.y)
}

/// The deck pad: its skirt from its foot (`v` 0) up to the top's edge,
/// then in over the top to its middle (`v` 1).
fn pad_surface(at: Vector2<f32>) -> (Vector3<f32>, Vector3<f32>) {
    let around = at.x * TAU;
    let rings = PAD_RINGS as f32;
    // Rings in from the middle: the skirt is the last.
    let ring = (1.0 - at.y) * (rings + 1.0);
    if ring > rings {
        let edge = pad_outline(around);
        let run = pad_outline(around + NORMAL_STEP) - pad_outline(around - NORMAL_STEP);
        let out = Vector3::new(run.y, 0.0, -run.x).normalize();
        let out = if out.x * edge.x + out.z * edge.y < 0.0 {
            -out
        } else {
            out
        };
        let lift = PAD_LIFT * (1.0 - 2.0 * (ring - rings));
        return (on_top(edge, lift), out);
    }
    let p = pad_outline(around) * (ring / rings);
    let slope = |dx: f32, dz: f32| {
        (hull_top(p.x + dx, p.y + dz) - hull_top(p.x - dx, p.y - dz)) / (2.0 * NORMAL_STEP)
    };
    let normal = Vector3::new(-slope(NORMAL_STEP, 0.0), 1.0, -slope(0.0, NORMAL_STEP)).normalize();
    (on_top(p, PAD_LIFT), normal)
}

/// The rubber deck: a slab following the top of the hull inside the outline
/// at `PAD_SCALE`, with a short skirt down into the hull at its edge.
fn deck_pad() -> Sheet {
    Sheet::new(AROUND, PAD_RINGS + 1, pad_surface).colour(PAD_GREY)
}

/// The chrome bumper: a tube round the hull's waist, following the nose up.
fn bumper() -> Sweep {
    let path = (0..AROUND)
        .map(|i| {
            let around = TAU * i as f32 / AROUND as f32;
            let waist = hull_point(around, TRIM_LATITUDE);
            let ahead = hull_point(around + 1e-3, TRIM_LATITUDE);
            let tangent = (ahead - waist).normalize();
            let outward = tangent.cross(&Vector3::y()).normalize();
            let outward = if outward.dot(&Vector3::new(waist.x, 0.0, waist.z)) < 0.0 {
                -outward
            } else {
                outward
            };
            (waist + outward * TRIM_STAND_OFF, TRIM_RADIUS)
        })
        .collect();
    Sweep::closed(path)
        .sides(TUBE_AROUND)
        .rings(1)
        .colour(CHROME_WHITE)
}

/// A chrome housing, about its pod's axis: a short cylinder from inside
/// the hull down to the pod's face, and a flat rim round the lens.
fn pod_housing() -> Lathe {
    Lathe::new(
        vec![
            (LENS_RADIUS, POD_FACE_HEIGHT),
            (POD_RADIUS, POD_FACE_HEIGHT),
            (POD_RADIUS, POD_FACE_HEIGHT),
            (POD_RADIUS, POD_TOP_HEIGHT),
        ],
        POD_AROUND,
    )
    .colour(CHROME_WHITE)
}

/// The dark glossy lens in a pod's face, about its axis, a hair recessed.
fn pod_lens() -> Lathe {
    let height = POD_FACE_HEIGHT + LENS_RECESS;
    Lathe::new(vec![(0.0, height), (LENS_RADIUS, height)], POD_AROUND).colour(LENS_BLACK)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every triangle of every part faces the way its normals do: the
    /// pipeline culls back faces, so one wound inward is a hole. Those
    /// meeting at a pole have no area, and no facing.
    #[test]
    fn every_part_is_wound_outward() {
        for part in sled_parts() {
            for triangle in part.indices.chunks(3) {
                let [a, b, c] = [0, 1, 2].map(|k| part.vertices[triangle[k] as usize]);
                let face = (b.pos - a.pos).cross(&(c.pos - a.pos));
                if face.norm() < 1e-12 {
                    continue;
                }
                assert!(face.dot(&(a.normal + b.normal + c.normal)) > 0.0);
            }
        }
    }

    /// The hull fits the box of its proportions, but for the nose.
    #[test]
    fn the_hull_fits_its_proportions() {
        for v in sculpted().rest_mesh(0, HULL).vertices {
            assert!(v.pos.x.abs() <= HULL_HALF_EXTENTS.x + 1e-4);
            assert!(v.pos.z.abs() <= HULL_HALF_EXTENTS.z + 1e-4);
            assert!(v.pos.y <= HULL_HALF_EXTENTS.y + NOSE_KICK + 1e-4);
            assert!(v.pos.y >= -HULL_HALF_EXTENTS.y - 1e-4);
        }
    }

    /// The shell and the belly meet without a crack: their edges under the
    /// bumper are one line.
    #[test]
    fn the_shell_meets_the_belly() {
        for i in 0..=8 {
            let at = Vector2::new(i as f32 / 8.0, 0.0);
            assert!((shell_surface(at).0 - belly_surface(at).0).norm() < 1e-6);
        }
    }

    /// A pod's face hangs below the hull, so its field leaves from open air.
    #[test]
    fn the_pods_hang_below_the_hull() {
        for anchor in pod_anchors() {
            let bottom = 2.0 * kick(anchor.x) - hull_top(anchor.x, anchor.z);
            assert!(anchor.y < bottom - 0.03, "{} vs {}", anchor.y, bottom);
        }
    }
}
