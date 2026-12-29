//! What grows on a few of the mountains, and on no mountain that is real.
//!
//! ```text
//!     ●    ●                ╭●●●╮
//!      ╲  ╱  ●              ●  ●●    beads on a line that curls
//!       ╲│ ╱                 ●
//!       ▒▒▒▒  balls            ●▒▒▒  tendril
//! ```
//!
//! Each strand is a round section swept along a line, thick at its foot, where
//! it comes out of the stone.

use std::f32::consts::{PI, TAU};

use nalgebra::Vector3;
use rand::rngs::StdRng;
use rand::Rng;

use super::joined::{Joined, TIP_TONE};
use super::round::heading;
use super::spire::Spire;
use super::stone::stone;
use crate::model::Mesh;
use crate::shape::Sweep;

/// One mountain in this many has an oddity.
const RARITY: u32 = 3;
/// Places on it that are tried for one: it grows where it stands best.
const TRIES: usize = 16;
/// How far up a spire it grows, 0 to 1.
const GROWS_AT: std::ops::Range<f32> = 0.3..0.75;
/// How far in from the stone's surface its foot is, of the mountain's radius.
const SUNK: f32 = 0.1;
/// The share of a strand, from its foot, that may be in the stone.
const ROOTED: f32 = 0.3;

/// Sides round a strand.
const SIDES: u32 = 14;
/// Points along a stem, over a ball and over a bead.
const STEM_POINTS: usize = 12;
const BALL_POINTS: usize = 10;
const BEAD_POINTS: usize = 6;

/// Of the mountain's radius: the longest stem's length and its ball's radius,
/// and how thick a stem is.
const STEM: f32 = 0.75;
const BALL: f32 = 0.13;
const STEM_THICK: f32 = 0.028;
/// How much thicker a stem is at its foot.
const FLARE: f32 = 2.5;
/// How far over a strand leans where it leaves the stone, radians.
const STEM_LEAN: f32 = 1.1;
const TUFT: [Stem; 3] = [
    Stem {
        length: 1.0,
        ball: 1.0,
        fanned: 0.0,
    },
    Stem {
        length: 0.72,
        ball: 0.7,
        fanned: 0.13,
    },
    Stem {
        length: 0.5,
        ball: 0.85,
        fanned: -0.13,
    },
];

/// Beads of a tendril, the radius of its first, of the mountain's, and how much
/// smaller each is than the one before.
const BEADS: usize = 17;
const BEAD: f32 = 0.085;
const DWINDLING: f32 = 0.945;
/// How thin a tendril is between its beads, of their radius, and how far apart
/// they stand.
const WAIST: f32 = 0.45;
const BEAD_STEP: f32 = 1.55;
/// How far a tendril curls over from its foot to its tip, radians.
const CURL: f32 = 1.35 * TAU;

/// A strange growth on a mountain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Oddity {
    /// Balls on thin stems, a tuft of them.
    Balls,
    /// A beaded line that curls up on itself.
    Tendril,
}

/// A stem of a tuft.
struct Stem {
    /// How long it is and how large its ball, of the longest's.
    length: f32,
    ball: f32,
    /// How far round from the first it leans out, as a share of a full turn.
    fanned: f32,
}

/// The line a strand runs along, and its radius at each point, m.
type Path = Vec<(Vector3<f32>, f32)>;

/// Where an oddity comes out of the stone.
struct Place {
    root: Vector3<f32>,
    /// The way it leans out, as a share of a full turn.
    toward: f32,
}

impl Oddity {
    /// The one a mountain has, if it is one of the few.
    pub fn drawn(rng: &mut StdRng) -> Option<Self> {
        rng.gen_ratio(1, RARITY)
            .then(|| [Self::Balls, Self::Tendril][rng.gen_range(0..2)])
    }

    /// It, grown out of one of the peaks of the `joined` mountain, in the stone's
    /// colour at its foot and as pale as a peak at its tip. None, if no place
    /// that was tried has its feet in the stone and the rest of it clear.
    pub fn mesh(self, joined: &Joined, rng: &mut StdRng) -> Option<Mesh> {
        let peaks: Vec<&Spire> = joined.spires.iter().filter(|s| s.height > 0.0).collect();
        if peaks.is_empty() {
            return None;
        }
        let (_, place, paths) = (0..TRIES)
            .map(|_| {
                let place = Place::on(peaks[rng.gen_range(0..peaks.len())], joined, rng);
                let paths = self.paths(&place, joined.radius);
                (standing(&paths, joined), place, paths)
            })
            .filter(|&(standing, ..)| standing > 0.0)
            .max_by(|one, other| one.0.total_cmp(&other.0))?;
        let foot = joined.tone(place.root);
        let mut mesh = Mesh::default();
        for path in paths {
            let strand = Sweep::through(path).sides(SIDES).rings(1);
            strand.lay(&mut mesh, |along| {
                (stone(foot + (TIP_TONE - foot) * along).xyz(), 1.0)
            });
        }
        Some(mesh)
    }

    /// The lines of its strands, on a mountain `radius` wide.
    fn paths(self, place: &Place, radius: f32) -> Vec<Path> {
        match self {
            Self::Balls => TUFT
                .iter()
                .map(|stem| {
                    let toward = heading(place.toward + stem.fanned);
                    let length = stem.length * STEM * radius;
                    ball_on_stem(place.root, toward, length, stem.ball * BALL * radius)
                })
                .collect(),
            Self::Tendril => vec![tendril(place.root, heading(place.toward), BEAD * radius)],
        }
    }
}

impl Place {
    /// Somewhere on the back of `peak`, the side it bends away from, where an
    /// oddity shows against the sky.
    fn on(peak: &Spire, joined: &Joined, rng: &mut StdRng) -> Self {
        let aside = rng.gen_range(-0.15..0.15);
        let on_peak = peak.point(0.5 + aside, rng.gen_range(GROWS_AT));
        let back = (-peak.toward.z).atan2(-peak.toward.x) / TAU;
        let toward = back + aside;
        Self {
            root: joined.brink.bend(on_peak) - heading(toward) * (SUNK * joined.radius),
            toward,
        }
    }
}

/// How well strands on `paths` stand on the `joined` mountain, m: how deep their
/// feet are in the stone, or how far the rest of them stays out of it, whichever
/// is less. Below zero, a foot shows or a strand runs into the stone.
fn standing(paths: &[Path], joined: &Joined) -> f32 {
    paths
        .iter()
        .flat_map(|path| {
            let (foot, thick) = path[0];
            let open = &path[(path.len() as f32 * ROOTED) as usize..];
            open.iter()
                .map(|&(at, radius)| joined.distance(at) - radius)
                .chain([-joined.distance(foot) - thick])
        })
        .fold(f32::MAX, f32::min)
}

/// A stem from `root` that leans out `toward` and turns up, `length` long, and
/// the ball it bears.
fn ball_on_stem(root: Vector3<f32>, toward: Vector3<f32>, length: f32, ball: f32) -> Path {
    let thick = STEM_THICK * length / STEM;
    let mut path = Path::new();
    let mut at = root;
    let mut way = leaning(toward, STEM_LEAN);
    for nth in 0..STEM_POINTS {
        let along = nth as f32 / (STEM_POINTS - 1) as f32;
        way = leaning(toward, STEM_LEAN * (1.0 - along));
        let flare = 1.0 + (FLARE - 1.0) * (1.0 - along).powi(4);
        path.push((at, thick * flare));
        at += way * (length / STEM_POINTS as f32);
    }
    // The ball, from where the stem goes into it to its far side.
    let (last, _) = path[STEM_POINTS - 1];
    let sunk = (thick / ball).asin();
    let middle = last + way * (ball * sunk.cos());
    path.extend((1..=BALL_POINTS).map(|nth| {
        let round = sunk + (PI - sunk) * nth as f32 / BALL_POINTS as f32;
        (middle - way * (ball * round.cos()), ball * round.sin())
    }));
    path
}

/// Beads on a line that leaves `root` leaning out `toward`, goes up, and curls
/// over back to itself, the first of them `bead` in radius.
fn tendril(root: Vector3<f32>, toward: Vector3<f32>, bead: f32) -> Path {
    let mut path = Path::new();
    let mut at = root;
    let points = BEADS * BEAD_POINTS;
    for nth in 0..=points {
        let along = nth as f32 / points as f32;
        let size = bead * DWINDLING.powf(along * BEADS as f32);
        let round = (nth as f32 / BEAD_POINTS as f32 * PI).sin().abs();
        let radius = if nth == points {
            0.0
        } else {
            size * (WAIST + (1.0 - WAIST) * round.sqrt())
        };
        path.push((at, radius));
        // Turning ever faster: nearly straight at its foot, a coil at its tip.
        let lean = STEM_LEAN - CURL * along.powf(1.6);
        at += leaning(toward, lean) * (size * BEAD_STEP / BEAD_POINTS as f32);
    }
    path
}

/// The direction `lean` radians over from upright, `toward` a level one.
fn leaning(toward: Vector3<f32>, lean: f32) -> Vector3<f32> {
    Vector3::y() * lean.cos() + toward * lean.sin()
}

#[cfg(test)]
mod tests {
    use rand::SeedableRng;

    use super::*;
    use crate::distant_mountains::body::Footing;
    use crate::distant_mountains::config::DistantMountain;
    use crate::rendering::vertex::Vertex;

    #[test]
    fn it_is_as_rare_as_it_says() {
        let mut rng = StdRng::seed_from_u64(1);
        let mountains = 200 * RARITY;
        let drawn = (0..mountains)
            .filter_map(|_| Oddity::drawn(&mut rng))
            .count();
        assert!((150..250).contains(&drawn), "{drawn} of {mountains}");
    }

    /// The foot of every strand in the stone, and its outer half in the open, on
    /// the mountains that have a place for one: nearly all.
    #[test]
    fn it_grows_out_of_the_stone_and_clear_of_it() {
        // How far out the distance from the stone may be, m.
        const ABOUT: f32 = 0.3;
        for (oddity, strands) in [(Oddity::Balls, TUFT.len()), (Oddity::Tendril, 1)] {
            let mut grown = 0;
            for seed in 0..40 {
                let asked = DistantMountain {
                    at: (0.0, 0.0, 0.0),
                    radius: 30.0,
                    height: 80.0,
                    peaks: 4,
                    seed,
                };
                let mut rng = StdRng::seed_from_u64(u64::from(seed));
                let joined = Joined::of(&asked, Footing::Sea, &mut rng);
                let Some(mesh) = oddity.mesh(&joined, &mut rng) else {
                    continue;
                };
                grown += 1;
                let off = |v: &Vertex| joined.distance(v.pos);
                let ring = SIDES as usize;
                for strand in mesh.vertices.chunks(mesh.vertices.len() / strands) {
                    let (foot, outer) = (&strand[..ring], &strand[strand.len() / 2..]);
                    // Last comes the cap that closes its foot.
                    let outer = &outer[..outer.len() - (ring + 1)];
                    assert!(
                        foot.iter().all(|v| off(v) < ABOUT),
                        "{oddity:?} on {seed}: a foot shows"
                    );
                    assert!(
                        outer.iter().all(|v| off(v) > -ABOUT),
                        "{oddity:?} on {seed}: a strand runs into the stone"
                    );
                }
            }
            assert!(grown > 25, "{oddity:?} on only {grown} of 40");
        }
    }
}
