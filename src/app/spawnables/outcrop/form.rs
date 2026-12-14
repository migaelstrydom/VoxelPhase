//! The catalogue of outcrop forms: what a level can ask for, and the design
//! each makes at a scale and seed.
//!
//! ```text
//!   Dome    a broad mound sunk in the ground, hollow, pierced by holes in
//!           its crown and flanks and arched notches at its foot
//!   Egg     an egg lying on its side, hollow, a slit mouth across its nose
//!           (every opening of a hollow form is stopped with glass: what
//!           collides is the solid form, so nothing may look open)
//!   Spires  a lumpy plinth from which spikes rise, the middle one tallest:
//!           finials or thorns; each spike breaks off on its own
//!   Horns   a mound from which curved horns rise and curl, and a standing
//!           ring on its crown; each breaks off on its own
//! ```
//!
//! Every length below is for scale 1. The seed varies what the form leaves
//! open: where holes fall, how far spikes lean, how lumpy the mass is.

use std::f32::consts::{FRAC_PI_2, TAU};

use nalgebra::{UnitQuaternion, Vector3};
use serde::Deserialize;

use super::design::{cap_points, cone_points, Base, Collider, Design, Limb, Plug, Root, Skin};
use crate::app::spawnables::shared::textures::TextureRng;
use crate::shape::{Clay, Ellipsoid, Lump, Relief};

/// The paint a form's stone is pressed in: white, coloured by its stone
/// when it is sculpted (`OutcropStone`).
const PAINT: (f32, f32, f32) = (1.0, 1.0, 1.0);

/// How finely a form's skin is cut at scale 1, m.
const GRAIN: f32 = 0.03;
/// How far a form's foot is sunk under the ground at scale 1, m.
const SUNK: f32 = 0.35;
/// How far the masses of a form are blended into one another at scale 1, m.
const MASS_BLEND: f32 = 0.35;
/// The surface's unevenness at scale 1: swellings to the metre, and how
/// far they stand out, m.
const LUMPS: (f32, f32) = (1.3, 0.05);
/// The skin of every form.
const SKIN: Skin = Skin {
    grain: GRAIN,
    lumps: LUMPS,
};

/// The Dome: its radii, and its centre's height.
const DOME_RADII: (f32, f32, f32) = (1.5, 1.3, 1.5);
const DOME_CENTRE: f32 = -0.3;
/// The Egg: its body's radii and its fuller back's, and their centres.
const EGG_RADII: (f32, f32, f32) = (1.35, 0.92, 0.95);
const EGG_BACK_RADII: (f32, f32, f32) = (0.95, 0.88, 0.9);
const EGG_CENTRE: (f32, f32) = (0.0, 0.5);
const EGG_BACK: f32 = -0.4;
/// How thick a hollow form's shell is at scale 1, m.
const SHELL: f32 = 0.2;

/// The Spires' plinth and its centre's height.
const PLINTH_RADII: (f32, f32, f32) = (1.25, 0.85, 1.1);
const PLINTH_CENTRE: f32 = 0.05;
/// The middle spike: its height and its radius at the root.
const SPIRE: (f32, f32) = (2.6, 0.3);
/// How far a spike is sunk under the plinth's surface, and how broadly its
/// root flares into it, m.
const SPIKE_SINK: f32 = 0.35;
const SPIKE_FLARE: f32 = 0.18;
/// How much wider than a spike's root the region it breaks off with is.
const SPIKE_SOCKET: f32 = 1.7;
/// How far up a spike's height the swelling of its foot sits.
const SPIKE_SWELL_AT: f32 = 0.18;

/// How the spikes of a Spires are shaped and set round the middle one.
struct SpikeShape {
    /// How far out from the middle the outer spikes are rooted, m.
    roots: (f32, f32),
    /// How tall the outer spikes are, m.
    heights: (f32, f32),
    /// How thick the outer spikes are at the root, m.
    radii: (f32, f32),
    /// How far the outer spikes lean out (negative: in), radians.
    lean: (f32, f32),
    /// How far a spike's foot swells, and how thick its tip is, as shares
    /// of its root's radius.
    swell: f32,
    tip: f32,
    /// The bead crowning the middle spike, as a share of its root's
    /// radius; zero for none.
    bead: f32,
}

/// Finials: upright and gathered round the middle one, swelling at the
/// foot and blunt, the middle one beaded. The garden's own.
const FINIALS: SpikeShape = SpikeShape {
    roots: (0.55, 0.72),
    heights: (1.1, 1.8),
    radii: (0.14, 0.19),
    lean: (-0.12, 0.1),
    swell: 1.3,
    tip: 0.22,
    bead: 0.45,
};

/// Thorns: splayed outward and drawn to a point.
const THORNS: SpikeShape = SpikeShape {
    roots: (0.45, 0.65),
    heights: (1.0, 1.8),
    radii: (0.17, 0.24),
    lean: (0.25, 0.5),
    swell: 1.0,
    tip: 0.06,
    bead: 0.0,
};

/// The Horns' mound and its centre's height.
const MOUND_RADII: (f32, f32, f32) = (1.0, 1.0, 1.0);
const MOUND_CENTRE: f32 = 0.15;
/// How high on the mound a horn is rooted, radians above level, and how
/// thick a horn is at its root and its tip, m.
const HORN_ROOT: f32 = 0.6;
const HORN_RADII: (f32, f32) = (0.3, 0.04);
/// Limbs a horn's curve is modelled in.
const HORN_STEPS: usize = 10;
/// The ring on the mound's crown: its radius, and its tube's.
const RING: (f32, f32) = (0.6, 0.12);
/// Limbs the ring is modelled in, and capsules it collides as: as many, or
/// the chords of fewer would stand proud of its inner curve.
const RING_STEPS: usize = 16;
const RING_BLOCKS: usize = RING_STEPS;

/// A form an outcrop can take, with what can be chosen of it.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Hash)]
pub enum OutcropForm {
    /// A broad mound sunk in the ground, hollow.
    Dome {
        /// Holes through it: the first an oculus in its crown, the rest
        /// round its flanks.
        #[serde(default = "OutcropForm::one")]
        holes: u32,
        /// Arched notches cut into its foot.
        #[serde(default)]
        notches: u32,
    },
    /// An egg lying on its side, hollow.
    Egg {
        /// Openings in it: the first a slit mouth across its nose, the rest
        /// holes in its back.
        #[serde(default = "OutcropForm::one")]
        openings: u32,
    },
    /// A lumpy plinth from which spikes rise.
    Spires {
        /// How many spikes, the middle one the tallest.
        #[serde(default = "OutcropForm::five")]
        spikes: u32,
        /// How they are shaped.
        #[serde(default)]
        style: SpireStyle,
    },
    /// A mound from which curved horns rise.
    Horns {
        /// How many horns, spaced round it.
        #[serde(default = "OutcropForm::two")]
        horns: u32,
        /// Whether a ring stands on its crown.
        #[serde(default = "OutcropForm::yes")]
        ring: bool,
    },
}

/// How the spikes of a Spires are shaped.
#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq, Hash)]
pub enum SpireStyle {
    /// Upright, swelling at the foot, blunt, the middle one beaded.
    #[default]
    Finials,
    /// Splayed outward and drawn to a point.
    Thorns,
}

impl SpireStyle {
    fn shape(self) -> &'static SpikeShape {
        match self {
            SpireStyle::Finials => &FINIALS,
            SpireStyle::Thorns => &THORNS,
        }
    }
}

impl OutcropForm {
    fn one() -> u32 {
        1
    }
    fn two() -> u32 {
        2
    }
    fn five() -> u32 {
        5
    }
    fn yes() -> bool {
        true
    }

    /// Every form, each with what can be chosen of it as the catalogue
    /// shows it.
    pub(super) fn catalogue() -> Vec<(&'static str, OutcropForm)> {
        vec![
            (
                "outcrop_dome",
                OutcropForm::Dome {
                    holes: 3,
                    notches: 1,
                },
            ),
            ("outcrop_egg", OutcropForm::Egg { openings: 2 }),
            (
                "outcrop_spires",
                OutcropForm::Spires {
                    spikes: 5,
                    style: SpireStyle::Finials,
                },
            ),
            (
                "outcrop_thorns",
                OutcropForm::Spires {
                    spikes: 5,
                    style: SpireStyle::Thorns,
                },
            ),
            (
                "outcrop_horns",
                OutcropForm::Horns {
                    horns: 2,
                    ring: true,
                },
            ),
        ]
    }

    /// The radius of the ground it stands on at scale 1, m.
    pub fn footprint(&self) -> f32 {
        match self {
            OutcropForm::Dome { .. } => DOME_RADII.0,
            OutcropForm::Egg { .. } => EGG_RADII.0,
            OutcropForm::Spires { .. } => PLINTH_RADII.0,
            OutcropForm::Horns { .. } => MOUND_RADII.0,
        }
    }

    /// What can be chosen of it, checked.
    pub(super) fn validate(&self) -> Result<(), String> {
        let within = |what: &str, n: u32, most: u32| {
            if n > most {
                Err(format!("an outcrop has at most {most} {what}, not {n}"))
            } else {
                Ok(())
            }
        };
        match *self {
            OutcropForm::Dome { holes, notches } => {
                within("holes", holes, 6)?;
                within("notches", notches, 4)
            }
            OutcropForm::Egg { openings } => within("openings", openings, 4),
            OutcropForm::Spires { spikes, .. } => {
                within("spikes", spikes, 9)?;
                if spikes == 0 {
                    return Err("an outcrop's spires need at least one spike".into());
                }
                Ok(())
            }
            OutcropForm::Horns { horns, .. } => within("horns", horns, 5),
        }
    }

    /// Its design at scale 1, varied by `seed`.
    pub(super) fn design(&self, seed: u32) -> Design {
        let mut rng = TextureRng::new(seed);
        match *self {
            OutcropForm::Dome { holes, notches } => dome(holes, notches, &mut rng),
            OutcropForm::Egg { openings } => egg(openings, &mut rng),
            OutcropForm::Spires { spikes, style } => spires(spikes, style.shape(), &mut rng),
            OutcropForm::Horns { horns, ring } => horned(horns, ring, &mut rng),
        }
    }
}

/// A point on the form at scale 1.
fn at(x: f32, y: f32, z: f32) -> Vector3<f32> {
    Vector3::new(x, y, z)
}

fn tuple(v: Vector3<f32>) -> (f32, f32, f32) {
    (v.x, v.y, v.z)
}

/// Level, the way `azimuth` faces.
fn facing(azimuth: f32) -> Vector3<f32> {
    Vector3::new(azimuth.cos(), 0.0, azimuth.sin())
}

/// The masses of a form pressed together, made uneven, and cut off flat
/// where they are sunk.
fn massed(masses: &[Ellipsoid], seed: u32) -> Clay {
    masses
        .iter()
        .fold(Clay::new(MASS_BLEND), |clay, &mass| {
            clay.add(Lump::Ball(mass), PAINT)
        })
        .relief(Relief::Lumps {
            frequency: LUMPS.0,
            depth: LUMPS.1,
            seed,
        })
}

/// Cut off flat at the floor it is sunk to.
fn floored(clay: Clay) -> Clay {
    clay.cut(Lump::half_space(at(0.0, -SUNK, 0.0), Vector3::y()), 0.0)
}

/// The hull of `masses` above the floor, as the base's one block.
fn base_of(masses: &[Ellipsoid]) -> Base {
    let points = masses
        .iter()
        .flat_map(|mass| cap_points(mass, -SUNK))
        .collect();
    Base::Solid(vec![Collider::Hull {
        points,
        brittle: false,
    }])
}

/// A few lumps round a mass's flanks, `count` of them, each `size` (a
/// range of radii) and `reach` out from the middle, at heights in `heights`.
fn flank_lumps(
    rng: &mut TextureRng,
    count: usize,
    size: (f32, f32),
    reach: (f32, f32),
    heights: (f32, f32),
) -> Vec<Ellipsoid> {
    let offset = rng.range(0.0, TAU);
    (0..count)
        .map(|index| {
            let azimuth = offset + TAU * index as f32 / count as f32 + rng.range(-0.4, 0.4);
            let out = facing(azimuth) * rng.range(reach.0, reach.1);
            let radius = rng.range(size.0, size.1);
            Ellipsoid::new(
                (radius, 0.8 * radius, radius),
                (out.x, rng.range(heights.0, heights.1), out.z),
            )
        })
        .collect()
}

/// The glass the openings of a hollow form are stopped with: mostly a pale
/// sea-green, now and then a rose (linear red, green, blue).
const GLASS_TINTS: [(f32, f32, f32); 2] = [(0.58, 0.86, 0.82), (0.96, 0.66, 0.72)];
/// How often an opening's glass is the rose.
const ROSE_GLASS: f32 = 0.3;

/// A glass bubble welling out of the opening `radius` across at `point`,
/// facing out along `normal`: wider than the opening, its middle sunk in it,
/// so it stops it and swells proud of the stone.
fn bubble(point: Vector3<f32>, normal: Vector3<f32>, radius: f32, rng: &mut TextureRng) -> Plug {
    plug(
        Ellipsoid::ball(1.2 * radius, point - normal * 0.4 * radius),
        rng,
    )
}

/// `glass`, in a tint drawn from `rng`.
fn plug(glass: Ellipsoid, rng: &mut TextureRng) -> Plug {
    let rose = rng.unit() < ROSE_GLASS;
    Plug {
        glass,
        tint: GLASS_TINTS[usize::from(rose)],
    }
}

/// A hole bored through a shell at `point` on its surface, facing out
/// along `normal`, `radius` across and flaring a little to the outside.
fn bored(clay: Clay, point: Vector3<f32>, normal: Vector3<f32>, radius: f32) -> Clay {
    clay.cut(
        Lump::limb(
            tuple(point - normal * 2.0 * SHELL),
            tuple(point + normal * 2.0 * SHELL),
            (0.85 * radius, 1.25 * radius),
        ),
        0.05,
    )
}

fn dome(holes: u32, notches: u32, rng: &mut TextureRng) -> Design {
    let body = Ellipsoid::new(DOME_RADII, (0.0, DOME_CENTRE, 0.0));
    let mut form = massed(&[body], rng.u32()).hollow(SHELL);
    let crown = at(0.0, DOME_CENTRE + DOME_RADII.1, 0.0);
    let offset = rng.range(0.0, TAU);
    let mut plugs = Vec::new();
    for hole in 0..holes {
        let (point, normal, radius) = if hole == 0 {
            (crown, Vector3::y(), 0.4)
        } else {
            let flank = holes - 1;
            let azimuth = offset + TAU * (hole - 1) as f32 / flank as f32 + rng.range(-0.3, 0.3);
            let (point, normal) = body.surface_at(azimuth, rng.range(0.45, 0.8));
            (point, normal, rng.range(0.2, 0.3))
        };
        form = bored(form, point, normal, radius);
        plugs.push(bubble(point, normal, radius, rng));
    }
    // Notches: arched openings where the dome meets the ground, between
    // the flank holes.
    let ground = DOME_RADII.0 * (1.0 - (DOME_CENTRE / DOME_RADII.1).powi(2)).sqrt();
    for notch in 0..notches {
        let azimuth = offset + TAU * (notch as f32 + 0.5) / notches.max(1) as f32;
        let foot = facing(azimuth) * ground;
        let (arch, centre) = ((0.42, 0.65, 0.42), (foot.x, 0.0, foot.z));
        form = form.cut(Lump::mass(arch, centre), 0.08);
        plugs.push(plug(
            Ellipsoid::new((arch.0 + 0.06, arch.1 + 0.05, arch.2 + 0.06), centre),
            rng,
        ));
    }
    Design {
        form: floored(form),
        base: Base::Shell { floor: -SUNK },
        limbs: Vec::new(),
        plugs,
        skin: SKIN,
    }
}

fn egg(openings: u32, rng: &mut TextureRng) -> Design {
    let body = Ellipsoid::new(EGG_RADII, (EGG_CENTRE.0, EGG_CENTRE.1, 0.0));
    let back = Ellipsoid::new(EGG_BACK_RADII, (EGG_BACK, EGG_CENTRE.1, 0.0));
    let mut form = massed(&[body, back], rng.u32()).hollow(SHELL);
    let mut plugs = Vec::new();
    for opening in 0..openings {
        if opening == 0 {
            // A slit across its nose, wider than it is tall, and a lens of
            // glass set in it.
            let nose = EGG_CENTRE.0 + EGG_RADII.0;
            let (slit, centre) = ((0.55, 0.13, 0.6), (nose - 0.1, EGG_CENTRE.1 + 0.08, 0.0));
            form = form.cut(Lump::mass(slit, centre), 0.04);
            // Set back in the slit, so it fills it without standing out of
            // the nose.
            let lens = (centre.0 - 0.25, centre.1, centre.2);
            plugs.push(plug(
                Ellipsoid::new((slit.0 - 0.15, slit.1 + 0.04, slit.2 + 0.02), lens),
                rng,
            ));
            continue;
        }
        let azimuth = rng.range(-FRAC_PI_2 - 0.9, -FRAC_PI_2 + 0.9)
            + if opening % 2 == 0 {
                std::f32::consts::PI
            } else {
                0.0
            };
        let (point, normal) = back.surface_at(azimuth, rng.range(0.6, 1.0));
        let radius = rng.range(0.16, 0.24);
        form = bored(form, point, normal, radius);
        plugs.push(bubble(point, normal, radius, rng));
    }
    Design {
        form: floored(form),
        base: Base::Shell { floor: -SUNK },
        limbs: Vec::new(),
        plugs,
        skin: SKIN,
    }
}

/// The height of `mass`'s upper surface over `(x, z)`, if it reaches there.
fn top_of(mass: &Ellipsoid, x: f32, z: f32) -> f32 {
    let (dx, dz) = (
        (x - mass.centre.x) / mass.radii.x,
        (z - mass.centre.z) / mass.radii.z,
    );
    mass.centre.y + mass.radii.y * (1.0 - dx * dx - dz * dz).max(0.0).sqrt()
}

/// The way up, leant `lean` radians toward `out`.
fn leaning(out: Vector3<f32>, lean: f32) -> Vector3<f32> {
    Vector3::y() * lean.cos() + out * lean.sin()
}

fn spires(spikes: u32, shape: &SpikeShape, rng: &mut TextureRng) -> Design {
    let plinth = Ellipsoid::new(PLINTH_RADII, (0.0, PLINTH_CENTRE, 0.0));
    let mut masses = vec![plinth];
    masses.extend(flank_lumps(
        rng,
        3,
        (0.45, 0.65),
        (0.75, 0.95),
        (-0.1, 0.15),
    ));
    let mut form = massed(&masses, rng.u32()).smoothing(SPIKE_FLARE);
    let mut limbs = Vec::new();
    let ring = spikes.saturating_sub(1);
    let offset = rng.range(0.0, TAU);
    for spike in 0..spikes {
        let (out, foot, height, radius, lean) = if spike == 0 {
            let out = facing(rng.range(0.0, TAU));
            (
                out,
                out * 0.1,
                SPIRE.0 * rng.range(0.9, 1.1),
                SPIRE.1,
                rng.range(0.02, 0.08),
            )
        } else {
            let azimuth = offset + TAU * (spike - 1) as f32 / ring as f32 + rng.range(-0.25, 0.25);
            let out = facing(azimuth);
            (
                out,
                out * rng.range(shape.roots.0, shape.roots.1),
                rng.range(shape.heights.0, shape.heights.1),
                rng.range(shape.radii.0, shape.radii.1),
                rng.range(shape.lean.0, shape.lean.1),
            )
        };
        let axis = leaning(out, lean);
        let root = at(foot.x, top_of(&plinth, foot.x, foot.z), foot.z);
        let tip = root + axis * height;
        let swell = root + axis * height * SPIKE_SWELL_AT;
        form = form
            .add(
                Lump::limb(
                    tuple(root - axis * SPIKE_SINK),
                    tuple(swell),
                    (radius, shape.swell * radius),
                ),
                PAINT,
            )
            .add(
                Lump::limb(
                    tuple(swell),
                    tuple(tip),
                    (shape.swell * radius, shape.tip * radius),
                ),
                PAINT,
            );
        if spike == 0 && shape.bead > 0.0 {
            form = form.add(
                Lump::ball(shape.bead * radius, tuple(tip + axis * 0.1)),
                PAINT,
            );
        }
        limbs.push(Limb {
            colliders: vec![Collider::Hull {
                points: cone_points(
                    root - axis * 0.1,
                    tip,
                    (shape.swell * radius, shape.tip * radius),
                ),
                brittle: true,
            }],
            region: Lump::limb(
                tuple(root + axis * 0.05),
                tuple(tip + axis * 0.3),
                (SPIKE_SOCKET * radius, 0.3),
            ),
            root: Root {
                at: root,
                reach: height,
            },
        });
    }
    Design {
        form: floored(form),
        base: base_of(&masses),
        limbs,
        plugs: Vec::new(),
        skin: SKIN,
    }
}

/// Points along a quadratic curve from `a` through toward `b` to `c`.
fn curve(a: Vector3<f32>, b: Vector3<f32>, c: Vector3<f32>, steps: usize) -> Vec<Vector3<f32>> {
    (0..=steps)
        .map(|step| {
            let t = step as f32 / steps as f32;
            a * (1.0 - t).powi(2) + b * 2.0 * t * (1.0 - t) + c * t * t
        })
        .collect()
}

/// A limb of clay along `points`, `radius_at` thick at each share of the
/// way along, its first step flared into what it is pressed on by `flare`
/// and the rest joined hard, so it does not bead; and the capsules it
/// collides as, each over `span` of its steps.
fn tube(
    clay: Clay,
    points: &[Vector3<f32>],
    radius_at: impl Fn(f32) -> f32,
    span: usize,
    flare: f32,
) -> (Clay, Vec<Collider>) {
    let last = (points.len() - 1) as f32;
    let mut clay = clay.smoothing(flare);
    for (index, pair) in points.windows(2).enumerate() {
        if index == 1 {
            clay = clay.smoothing(0.0);
        }
        clay = clay.add(
            Lump::limb(
                tuple(pair[0]),
                tuple(pair[1]),
                (
                    radius_at(index as f32 / last),
                    radius_at((index + 1) as f32 / last),
                ),
            ),
            PAINT,
        );
    }
    let blocks = (0..points.len() - 1)
        .step_by(span)
        .map(|start| {
            let end = (start + span).min(points.len() - 1);
            let radius = radius_at((start + end) as f32 / (2.0 * last));
            Collider::Rod {
                radius,
                foot: points[start],
                top: points[end],
            }
        })
        .collect();
    (clay.smoothing(flare), blocks)
}

/// A ball holding every point of a limb `radius_at` thick along `points`,
/// and a margin.
fn ball_round(points: &[Vector3<f32>], radius_at: impl Fn(f32) -> f32) -> Lump {
    let middle = points.iter().sum::<Vector3<f32>>() / points.len() as f32;
    let last = (points.len() - 1) as f32;
    let radius = points
        .iter()
        .enumerate()
        .map(|(index, p)| (p - middle).norm() + radius_at(index as f32 / last))
        .fold(0.0, f32::max);
    Lump::ball(radius + 0.05, tuple(middle))
}

fn horned(horns: u32, ring: bool, rng: &mut TextureRng) -> Design {
    let mound = Ellipsoid::new(MOUND_RADII, (0.0, MOUND_CENTRE, 0.0));
    let mut masses = vec![mound];
    masses.extend(flank_lumps(rng, 3, (0.4, 0.55), (0.6, 0.8), (-0.15, 0.1)));
    let mut form = massed(&masses, rng.u32()).smoothing(SPIKE_FLARE);
    let mut limbs = Vec::new();
    let offset = rng.range(0.0, TAU);
    let horn_radius = |t: f32| HORN_RADII.0 + (HORN_RADII.1 - HORN_RADII.0) * t;
    for horn in 0..horns {
        let azimuth = offset + TAU * horn as f32 / horns as f32 + rng.range(-0.2, 0.2);
        let out = facing(azimuth);
        let side = Vector3::y().cross(&out);
        let centre = mound.centre;
        let root =
            centre + (out * HORN_ROOT.cos() + Vector3::y() * HORN_ROOT.sin()) * MOUND_RADII.0;
        let rise = rng.range(1.6, 2.1);
        let twist = rng.range(-0.4, 0.4);
        let points = curve(
            root - out * 0.3,
            root + out * 1.0 + Vector3::y() * 0.2,
            root + out * 0.6 + Vector3::y() * rise + side * twist,
            HORN_STEPS,
        );
        let (shaped, colliders) = tube(form, &points, horn_radius, 1, SPIKE_FLARE);
        form = shaped;
        limbs.push(Limb {
            colliders,
            region: ball_round(&points[1..], horn_radius),
            root: Root {
                at: root,
                reach: rise,
            },
        });
    }
    if ring {
        let top = MOUND_CENTRE + MOUND_RADII.1;
        let centre = at(0.0, top + RING.0 - 0.05, 0.0);
        let turn = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), rng.range(0.0, TAU));
        let round = |step: usize, steps: usize| {
            let angle = TAU * step as f32 / steps as f32;
            centre + turn * Vector3::new(angle.cos(), angle.sin(), 0.0) * RING.0
        };
        let points: Vec<Vector3<f32>> = (0..=RING_STEPS)
            .map(|step| round(step, RING_STEPS))
            .collect();
        // Stood on a little foot that flares it into the crown.
        let (shaped, _) = tube(form, &points, |_| RING.1, RING_STEPS, 0.0);
        form = shaped
            .smoothing(SPIKE_FLARE)
            .add(Lump::ball(1.3 * RING.1, tuple(at(0.0, top, 0.0))), PAINT);
        let colliders = (0..RING_BLOCKS)
            .map(|block| Collider::Rod {
                radius: RING.1,
                foot: round(block, RING_BLOCKS),
                top: round(block + 1, RING_BLOCKS),
            })
            .collect();
        limbs.push(Limb {
            colliders,
            region: Lump::ball(RING.0 + RING.1 + 0.08, tuple(centre)),
            root: Root {
                at: at(0.0, top, 0.0),
                reach: 2.0 * RING.0,
            },
        });
    }
    Design {
        form: floored(form),
        base: base_of(&masses),
        limbs,
        plugs: Vec::new(),
        skin: SKIN,
    }
}
