//! What a burst throws: its pieces as flinders, each leaving a gobbet where
//! it lands, and the splat where it burst.

use std::f32::consts::TAU;
use std::sync::Arc;

use nalgebra::{Point3, UnitQuaternion, Vector3};
use rand::Rng;

use super::burstable::{BurstShape, Burstable};
use crate::flinders::{surface_area, Flight, Flinder};
use crate::model::Model;
use crate::stains::{Splash, Stroke};

/// A burst's splat, against the fruit's radius: the juice of a whole fruit
/// spreads well past the patch it touched.
const SPLAT_RADIUS: f32 = 1.5;

/// How far a long body's splat reaches along it, against its half length,
/// and how its far end narrows against its near one.
const LONG_SPLAT_REACH: f32 = 0.8;
const LONG_SPLAT_TAPER: f32 = 0.85;

/// A gobbet's mark, against its piece's size.
const GOBBET_RADIUS: f32 = 1.3;

/// How much pulp a gobbet leaves.
const GOBBET_PULP: f32 = 0.8;

/// How fast a small piece flies out of a burst, m/s, as a range, and how
/// fast a big one: the heavy ones barely leave it.
const SMALL_PIECE_SPEED: (f32, f32) = (3.0, 8.0);
const BIG_PIECE_SPEED: (f32, f32) = (2.0, 4.0);

/// A piece's size, against the fruit's radius, that counts as small, and
/// one that counts as big; the speeds blend between.
const SMALL_PIECE: f32 = 0.15;
const BIG_PIECE: f32 = 0.4;

/// How much a blast throws the pieces its own way, against flinging them
/// all round.
const BLAST_BIAS: f32 = 1.2;

/// How much faster a blast throws them than a fall does.
const BLAST_SPEED: f32 = 1.5;

/// How much of the fruit's own motion its pieces keep.
const KEPT_MOTION: f32 = 0.35;

/// How fast the pieces tumble, rad/s at most.
const PIECE_SPIN: f32 = 12.0;

/// How dense the flesh is, kg/m³, for a piece's drag.
const FLESH_DENSITY: f32 = 600.0;

/// How many drops a burst sprays, for a fruit of half a metre's radius.
pub const SPRAY_DROPS: u32 = 120;

/// The splat a burst leaves on the ground at `point`, facing `normal`, the
/// body having come in at `velocity`, turned by `rotation`. A long body's
/// splat lies the length of it, as it lay along the ground.
pub fn splat(
    burstable: &Burstable,
    point: Point3<f32>,
    normal: Vector3<f32>,
    velocity: Vector3<f32>,
    rotation: UnitQuaternion<f32>,
    seed: f32,
) -> Option<Stroke> {
    let mut stroke = Splash {
        kind: burstable.juice.stain,
        radius: burstable.radius * SPLAT_RADIUS,
        pulp: 1.0,
    }
    .land(point, normal, velocity, seed)?;
    if let BurstShape::Long { axis, half_length } = burstable.shape {
        let axis = rotation * axis.into_inner();
        let along = axis - stroke.normal.into_inner() * axis.dot(&stroke.normal);
        if let Some(along) = along.try_normalize(1e-6) {
            let reach = half_length * along.dot(&axis).abs().max(0.3) * LONG_SPLAT_REACH;
            stroke.start = point - along * reach;
            stroke.end = point + along * reach;
            stroke.end_radius = stroke.start_radius * LONG_SPLAT_TAPER;
        }
    }
    Some(stroke)
}

/// Every piece of a fruit bursting at `centre` while moving at `velocity`,
/// flown out of it: each flinder with the model it is drawn by. A blast
/// that burst it, `blast` its way, throws them harder and its own way.
pub fn pieces(
    burstable: &Burstable,
    centre: Point3<f32>,
    velocity: Vector3<f32>,
    blast: Option<Vector3<f32>>,
    rng: &mut impl Rng,
) -> Vec<(Flinder, Arc<Model>)> {
    burstable
        .juice
        .pieces
        .iter()
        .map(|model| {
            let mut out = outward(rng);
            let mut boost = 1.0;
            if let Some(push) = blast.and_then(|push| push.try_normalize(1e-6)) {
                out = (out + push * BLAST_BIAS).normalize();
                boost = BLAST_SPEED;
            }
            let spin = Vector3::new(rng.gen(), rng.gen(), rng.gen())
                .map(|c: f32| (c - 0.5) * 2.0 * PIECE_SPIN);
            let vertices: Vec<Vector3<f32>> = model
                .parts()
                .iter()
                .flat_map(|part| &part.primitives)
                .flat_map(|mesh| mesh.vertices.iter().map(|v| v.pos))
                .collect();
            let size = vertices.iter().map(|v| v.norm()).fold(0.0, f32::max);
            let big = ((size / burstable.radius - SMALL_PIECE) / (BIG_PIECE - SMALL_PIECE))
                .clamp(0.0, 1.0);
            let slowest = SMALL_PIECE_SPEED.0 + (BIG_PIECE_SPEED.0 - SMALL_PIECE_SPEED.0) * big;
            let fastest = SMALL_PIECE_SPEED.1 + (BIG_PIECE_SPEED.1 - SMALL_PIECE_SPEED.1) * big;
            let speed = rng.gen_range(slowest..fastest) * boost;
            let surface: f32 = model
                .parts()
                .iter()
                .flat_map(|part| &part.primitives)
                .map(|mesh| {
                    let points: Vec<Vector3<f32>> = mesh.vertices.iter().map(|v| v.pos).collect();
                    surface_area(&points, &mesh.indices)
                })
                .sum();
            let mass = FLESH_DENSITY * 4.0 / 3.0 * std::f32::consts::PI * size.powi(3) * 0.4;
            let flight = Flight::new(
                centre + out * burstable.radius * 0.6,
                velocity * KEPT_MOTION + out * speed,
                spin,
                vertices,
            )
            .with_drag(surface, mass)
            .bouncing(burstable.juice.bounces);
            let splash = Splash {
                kind: burstable.juice.stain,
                radius: size * GOBBET_RADIUS,
                pulp: GOBBET_PULP,
            };
            (
                Flinder::new(flight, None).splashing(splash),
                Arc::clone(model),
            )
        })
        .collect()
}

/// A direction out of a burst: all round and low, out across the ground
/// more than up off it.
fn outward(rng: &mut impl Rng) -> Vector3<f32> {
    let turn = rng.gen::<f32>() * TAU;
    let rise: f32 = rng.gen_range(0.05..0.55);
    let flat = (1.0 - rise * rise).sqrt();
    Vector3::new(flat * turn.cos(), rise, flat * turn.sin())
}

#[cfg(test)]
mod tests {
    use rand::rngs::StdRng;
    use rand::SeedableRng;

    use super::*;

    #[test]
    fn pieces_fly_out_more_than_up() {
        let mut rng = StdRng::seed_from_u64(3);
        let low = (0..200)
            .map(|_| outward(&mut rng))
            .filter(|d| d.y > 0.0 && d.y < Vector3::new(d.x, 0.0, d.z).norm())
            .count();
        assert_eq!(
            low, 200,
            "every piece leaves below 45°, and none into the ground"
        );
    }
}
