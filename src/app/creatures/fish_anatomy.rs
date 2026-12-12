//! What the fish-walker, the flying fish and the ferry fish share: a
//! glassy eye, blunt teeth, and the paint of a hide that is dark above and
//! pale below (which the small fish wear too). Their fins are `shape::Fin`s.
//!
//! ```text
//!   add_glass_eye  anatomy::add_eyeball, wide of iris and filmed over (GlassFilm)
//!   crown          one blunt tooth, as a lump for clay
//!   Hide           a fish's skin: Countershade (back and belly, by height),
//!                  patches, pores, freckles, sores
//!   Flayed         raw flesh where a form is cut open
//!   Crevices       paint settled in a skin's creases, by how closed in they are
//!   Runoff         what has run down a limb from above
//!   surface_along  where a clay form's surface is, out from a point inside it
//!                  (`surface_within` for a form more than two metres across)
//! ```
//!
//! Every paint here is a tint: it reads where a vertex lies and never moves
//! it, so it paints every level of a sculpture alike.

use nalgebra::{Isometry3, UnitQuaternion, Vector3};

use super::anatomy::{self, EyeLook};
use super::look::InFrame;
use crate::sculpture::{Mottle, Part, Slot, Spot, Spots, Tint};
use crate::shape::{Clay, Ellipsoid, Lump};
use crate::utils::noise::fbm_perlin_3d;

/// How wide the bright ring round an eye's pupil is, radians on the eye.
const RING_WIDTH: f32 = 0.035;

/// Raw flesh (linear): gills, the inside of a mouth, the lip of a wound;
/// and what it darkens to further in.
pub const RAW: (f32, f32, f32) = (0.2, 0.02, 0.02);
pub const GULLET: (f32, f32, f32) = (0.025, 0.004, 0.005);

/// A place or a colour given as three numbers, as a vector.
pub fn point(p: (f32, f32, f32)) -> Vector3<f32> {
    Vector3::new(p.0, p.1, p.2)
}

/// `p` on a creature's right, mirrored to its left for `side` −1.
pub fn sided(side: f32, p: (f32, f32, f32)) -> (f32, f32, f32) {
    (side * p.0, p.1, p.2)
}

/// Raw flesh wherever its rule gives, for a spot's place and normal, how
/// far in it is: 0 at the lip of a wound, 1 in the dark of it.
pub struct Flayed<F>(pub F);

impl<F> Tint for Flayed<F>
where
    F: Fn(Vector3<f32>, Vector3<f32>) -> Option<f32> + Send + Sync,
{
    fn over(&self, spot: &Spot, paint: Vector3<f32>) -> Vector3<f32> {
        match (self.0)(spot.pos, spot.normal) {
            Some(depth) => point(RAW).lerp(&point(GULLET), depth.clamp(0.0, 1.0)),
            None => paint,
        }
    }
}

/// How a fish's eye is coloured.
#[derive(Clone, Copy, Debug)]
pub struct GlassLook {
    /// The iris (linear): a fish's is metal, gold or tin.
    pub iris: (f32, f32, f32),
    /// How wide the iris is, as the angle from the eye's axis to its edge,
    /// radians, and how much of that the pupil takes.
    pub iris_angle: f32,
    pub pupil_share: f32,
    /// How bloodshot what shows round the iris is, 0 to 1.
    pub bloodshot: f32,
    /// How filmed over it is, 0 to 1: the eye of a fish that has been out
    /// of the water too long, or one gone blind.
    pub film: f32,
}

/// The bright ring round a fish's pupil and the film over its eye, about
/// the eye's middle, looking along +Z.
#[derive(Clone, Copy, Debug)]
pub struct GlassFilm {
    /// The eye's radius, m.
    pub radius: f32,
    /// How it is coloured.
    pub look: GlassLook,
}

impl Tint for GlassFilm {
    fn over(&self, spot: &Spot, paint: Vector3<f32>) -> Vector3<f32> {
        let film = Vector3::new(0.5, 0.56, 0.58);
        let look = &self.look;
        let pupil = look.iris_angle * look.pupil_share;
        let off = (spot.pos.z / spot.pos.norm().max(1e-9))
            .clamp(-1.0, 1.0)
            .acos();
        // The bright ring round the pupil.
        let ring = (1.0 - ((off - pupil - RING_WIDTH) / RING_WIDTH).abs()).max(0.0);
        let colour = paint.lerp(&Vector3::new(0.7, 0.5, 0.18), 0.45 * ring * ring);
        // The film lies thickest over the pupil, and unevenly.
        let at = spot.pos / self.radius;
        let patchy = 0.75 + 0.5 * fbm_perlin_3d(at.x * 2.4, at.y * 2.4, at.z * 2.4, 2, 0.5, 97);
        let over = 1.0 - (off / (look.iris_angle * 1.3)).min(1.0).powi(2);
        colour.lerp(
            &film,
            (look.film * patchy * (0.35 + 0.65 * over)).clamp(0.0, 1.0),
        )
    }
}

/// `part` with a fish's eye of `radius` placed by `at` in `slot`: round,
/// flat and unlidded, most of it iris and most of that pupil, with a bright
/// ring where the two meet and a film over the whole.
pub fn add_glass_eye(
    part: Part,
    radius: f32,
    look: GlassLook,
    at: Isometry3<f32>,
    slot: Slot,
) -> Part {
    let eye = EyeLook {
        iris: look.iris,
        iris_angle: look.iris_angle,
        pupil_share: look.pupil_share,
        bloodshot: look.bloodshot,
    };
    anatomy::add_eyeball(part, radius, eye, at, slot).tint(
        slot,
        InFrame {
            tint: GlassFilm { radius, look },
            placed: at,
        },
    )
}

/// One blunt tooth, as a man's is: a crown `size` (across, tall, thick)
/// whose root is at `root`, standing along `up` with its face to `out`.
pub fn crown(
    root: Vector3<f32>,
    up: Vector3<f32>,
    out: Vector3<f32>,
    size: (f32, f32, f32),
) -> Lump {
    let up = up.normalize();
    let out = (out - up * out.dot(&up)).normalize();
    let across = up.cross(&out);
    Lump::Ball(Ellipsoid {
        radii: Vector3::new(0.5 * size.0, 0.5 * size.1, 0.5 * size.2),
        centre: root + up * (0.42 * size.1),
        turn: UnitQuaternion::from_basis_unchecked(&[across, up, out]),
    })
}

/// A fish's hide painted by height: dark along the back, pale under the
/// belly, whatever colour the flank between them is.
#[derive(Clone, Copy, Debug)]
pub struct Countershade {
    /// Heights of the belly's lowest and the back's highest, m.
    pub span: (f32, f32),
    /// What the paint is multiplied by along the back, and under the
    /// belly (linear).
    pub back: Vector3<f32>,
    pub belly: Vector3<f32>,
    /// How much of the way up the flank the belly's paint has faded out
    /// by, and the back's has begun at, 0 to 1.
    pub flank: (f32, f32),
}

impl Tint for Countershade {
    fn mark(&self, spot: &Spot) -> (Vector3<f32>, f32) {
        // A surface that faces up is back wherever it is, and one that
        // faces down is belly: a fin's root, the swell of a hip.
        let height = (spot.pos.y - self.span.0) / (self.span.1 - self.span.0);
        let up = (height + 0.12 * spot.normal.y).clamp(0.0, 1.0);
        // The line between flank and back wanders.
        let at = spot.pos * 9.0;
        let wander = 0.08 * fbm_perlin_3d(at.x, at.y, at.z, 2, 0.5, 71);
        let ease = |t: f32| {
            let t = t.clamp(0.0, 1.0);
            t * t * (3.0 - 2.0 * t)
        };
        let belly = 1.0 - ease((up + wander) / self.flank.0);
        let back = ease((up + wander - self.flank.1) / (1.0 - self.flank.1));
        let wash = Vector3::repeat(1.0)
            .lerp(&self.belly, belly)
            .lerp(&self.back, back);
        (wash, 1.0)
    }
}

/// A fish's hide, painted over its own colour: dark along the back and
/// pale under the belly, patched, pored and freckled, and as sick as it
/// is: the pale bloom of fungus, and sores where the blood has come to the
/// skin.
#[derive(Clone, Copy, Debug)]
pub struct Hide {
    /// Heights of the belly's lowest and the back's highest, m.
    pub span: (f32, f32),
    /// What the paint is multiplied by along the back, and under the
    /// belly (linear).
    pub back: (f32, f32, f32),
    pub belly: (f32, f32, f32),
    /// How much of its fungus and its sores it has, 0 to 1.
    pub sick: f32,
    /// Seed of its patches.
    pub seed: u32,
}

impl Hide {
    /// Its marks over its countershading: pores, freckles and blotches;
    /// then fungus, and sores.
    fn marks(&self) -> [Spots; 5] {
        let marks = [
            (130.0, 0.5, (0.2, 0.45), (0.62, 0.6, 0.55)),
            (38.0, 0.3, (0.14, 0.4), (0.45, 0.42, 0.38)),
            (13.0, 0.3, (0.25, 0.5), (0.6, 0.66, 0.56)),
            (8.0, 0.2 * self.sick, (0.2, 0.46), (1.5, 1.6, 1.7)),
            (5.0, 0.16 * self.sick, (0.16, 0.4), (1.15, 0.42, 0.38)),
        ];
        let mut layer = 0;
        marks.map(|(frequency, presence, radius, tint)| {
            layer += 1;
            Spots {
                frequency,
                presence,
                radius,
                tint: point(tint),
                salt: self.seed + layer,
            }
        })
    }
}

impl Tint for Hide {
    fn over(&self, spot: &Spot, paint: Vector3<f32>) -> Vector3<f32> {
        let shaded = Countershade {
            span: self.span,
            back: point(self.back),
            belly: point(self.belly),
            flank: (0.4, 0.52),
        }
        .over(spot, paint);
        let mottled = Mottle {
            frequency: 6.0,
            value: 0.3,
            warmth: 0.22,
            seed: self.seed,
        }
        .over(spot, shaded);
        self.marks()
            .iter()
            .fold(mottled, |paint, marks| marks.over(spot, paint))
    }
}

/// Paint that has settled in a skin's creases: what makes scales read as
/// scales and folds as folds, where the light alone would lose them. Read
/// from how closed in each spot is (its baked occlusion), so it marks every
/// level of a clay form alike.
#[derive(Clone, Copy, Debug)]
pub struct Crevices {
    /// Share of the paint's light the deepest crease loses.
    pub depth: f32,
}

impl Crevices {
    /// How open a spot is where a crease begins, and how much less open
    /// the deepest is.
    const OPEN: f32 = 0.95;
    const DEEPEST: f32 = 0.3;
}

impl Tint for Crevices {
    fn mark(&self, spot: &Spot) -> (Vector3<f32>, f32) {
        let t = ((Self::OPEN - spot.open) / Self::DEEPEST).clamp(0.0, 1.0);
        let creased = t * t * (3.0 - 2.0 * t);
        (Vector3::repeat(1.0 - self.depth), creased)
    }
}

/// What has run down a limb from above and dried on it in streaks: the
/// stain whole above a height, and trailing out below it.
#[derive(Clone, Copy, Debug)]
pub struct Runoff {
    /// Height above which the stain is whole, and how far below that its
    /// streaks reach, m.
    pub above: f32,
    pub trail: f32,
    /// The colour it multiplies the paint by (linear).
    pub tint: Vector3<f32>,
    /// Seed of the streaks.
    pub seed: u32,
}

impl Tint for Runoff {
    fn mark(&self, spot: &Spot) -> (Vector3<f32>, f32) {
        let point = spot.pos;
        // Streaks: noise drawn out along the fall, so each runs its own
        // length down.
        let streak = fbm_perlin_3d(
            point.x * 60.0,
            point.y * 4.0,
            point.z * 60.0,
            2,
            0.5,
            self.seed,
        );
        let reach = self.trail * (0.55 + 0.9 * streak).clamp(0.05, 1.0);
        let t = ((self.above - point.y) / reach).clamp(0.0, 1.0);
        (self.tint, 1.0 - t * t * (3.0 - 2.0 * t))
    }
}

/// Where `clay`'s surface is met, going out from `from` inside it along
/// `along`, within two metres.
pub fn surface_along(clay: &Clay, from: Vector3<f32>, along: Vector3<f32>) -> Vector3<f32> {
    surface_within(clay, from, along, 2.0)
}

/// Where `clay`'s surface is met, going out from `from` inside it along
/// `along`, within `reach` metres.
pub fn surface_within(
    clay: &Clay,
    from: Vector3<f32>,
    along: Vector3<f32>,
    reach: f32,
) -> Vector3<f32> {
    let along = along.normalize();
    let (mut inside, mut outside) = (0.0, reach);
    for _ in 0..28 {
        let middle = 0.5 * (inside + outside);
        if clay.distance(from + along * middle) < 0.0 {
            inside = middle;
        } else {
            outside = middle;
        }
    }
    from + along * inside
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_crown_stands_on_its_root_along_its_up() {
        let tooth = crown(
            Vector3::new(1.0, 2.0, 3.0),
            Vector3::y(),
            Vector3::z(),
            (0.008, 0.01, 0.005),
        );
        let Lump::Ball(shape) = tooth else {
            panic!("a crown is a ball");
        };
        assert!(shape.distance_outside(Vector3::new(1.0, 2.0092, 3.0)).abs() < 2e-4);
        assert!(
            shape
                .distance_outside(Vector3::new(1.004, 2.0042, 3.0))
                .abs()
                < 2e-4
        );
    }
}
