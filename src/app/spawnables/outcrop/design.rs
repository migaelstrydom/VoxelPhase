//! An outcrop as designed: its pieces, each a sculpted mass of clay and the
//! colliders it is held up by, and how the pieces partition one form.
//!
//! ```text
//!   whole form (Clay) ── region of piece 1 ──▶ piece 1 = whole ∩ region 1
//!          │         ── region of piece 2 ──▶ piece 2 = whole ∩ region 2 − region 1
//!          └──────── minus every region ────▶ the base, welded into the ground
//! ```
//!
//! Every piece is cut from the same field, so whole, the outcrop is one
//! smooth form with no seam to see; broken, each piece and the base keep
//! the faces they met along. A hollow base (a dome's, an egg's) is laid in
//! tiles when it is placed ([`Tiling`]), and each glass plug in its
//! openings is a piece of its own, which bursts.

use std::f32::consts::{PI, TAU};
use std::sync::Arc;

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};

use crate::app::spawnables::shared::models::{build_convex_hull, SolidFace};
use crate::collision::convex_hull::{ConvexHull, MAX_HULL_VERTICES};
use crate::fit::Wrapped;
use crate::geometry::convex_hull;
use crate::model::Transform;
use crate::physics::ColliderDesc;
use crate::rendering::colour::Colour;
use crate::sculpture::{Mottle, Part, Sculpture, Slot, Spot, Tint};
use crate::shape::{Clay, Ellipsoid, Lump, Ovoid, Relief, Scaled};

/// The slots of its sculpture: the stone, and the glass its openings are
/// stopped with.
pub(super) const STONE: Slot = Slot(0);
pub(super) const GLASS: Slot = Slot(1);

/// Glass stopping an opening of the form, at scale 1 in the outcrop's
/// frame: a piece of its own, set among the base's.
#[derive(Clone, Copy)]
pub(super) struct Plug {
    pub glass: Ellipsoid,
    /// Its tint (linear red, green, blue).
    pub tint: (f32, f32, f32),
}

/// One collider of an outcrop as designed, at scale 1 in the outcrop's
/// frame.
pub(super) enum Collider {
    /// The convex hull of `points`, cleaving as that hull if `brittle`.
    Hull {
        points: Vec<Vector3<f32>>,
        brittle: bool,
    },
    /// A rod of `radius` from `foot` to `top`, ends rounded, that never
    /// cleaves.
    Rod {
        radius: f32,
        foot: Vector3<f32>,
        top: Vector3<f32>,
    },
}

impl Collider {
    /// The block it is on an outcrop of `scale`.
    pub fn block(&self, scale: f32) -> Block {
        match self {
            Collider::Hull { points, brittle } => {
                let points: Vec<Vector3<f32>> = points.iter().map(|p| p * scale).collect();
                Block::hull(&points, *brittle)
            }
            Collider::Rod { radius, foot, top } => {
                Block::rod(radius * scale, foot * scale, top * scale)
            }
        }
    }
}

/// One collider of an outcrop and where it sits in the outcrop's frame.
pub(super) struct Block {
    pub collider: ColliderDesc,
    pub frame: Isometry3<f32>,
    /// The shape it cleaves as, in its own frame; `None` for a block that
    /// never does.
    pub stone: Option<Arc<ConvexHull>>,
}

impl Block {
    /// A block of stone that is the convex hull of `points` (in the
    /// outcrop's frame), framed at their middle, cleaving as that hull if
    /// `brittle`.
    fn hull(points: &[Vector3<f32>], brittle: bool) -> Self {
        let middle = points.iter().sum::<Vector3<f32>>() / points.len() as f32;
        let local: Vec<Vector3<f32>> = points.iter().map(|p| p - middle).collect();
        let hull = Arc::new(hull_of(&local));
        Self {
            collider: ColliderDesc::convex_hull(hull.clone()),
            frame: Isometry3::from_parts(Translation3::from(middle), UnitQuaternion::identity()),
            stone: brittle.then_some(hull),
        }
    }

    /// A block of stone that is the hull `wrapped` round its look, in the
    /// outcrop's frame, cleaving as that hull.
    pub fn wrapped(wrapped: Wrapped) -> Self {
        Self {
            collider: ColliderDesc::convex_hull(wrapped.hull.clone()),
            frame: wrapped.frame,
            stone: Some(wrapped.hull),
        }
    }

    /// A rod of `radius` from `foot` to `top`, ends rounded.
    fn rod(radius: f32, foot: Vector3<f32>, top: Vector3<f32>) -> Self {
        let turn = UnitQuaternion::rotation_between(&Vector3::y(), &(top - foot))
            .unwrap_or_else(UnitQuaternion::identity);
        Self {
            collider: ColliderDesc::capsule(0.5 * (top - foot).norm(), radius),
            frame: Isometry3::from_parts(Translation3::from(0.5 * (foot + top)), turn),
            stone: None,
        }
    }
}

/// Where a piece is bonded to the base, in the outcrop's frame.
#[derive(Clone, Copy)]
pub(super) struct Root {
    /// Where the bond is.
    pub at: Vector3<f32>,
    /// How far from it a contact spike still loads the bond, m.
    pub reach: f32,
}

/// A piece that can break off the base: the colliders it is held up by,
/// the region of the whole form it takes, and where it is bonded.
pub(super) struct Limb {
    pub colliders: Vec<Collider>,
    pub region: Lump,
    pub root: Root,
}

/// What an outcrop's base collides as.
pub(super) enum Base {
    /// These colliders: a solid base.
    Solid(Vec<Collider>),
    /// Tiles laid over its stone, standing on a floor at this height: a
    /// hollow base, whose hollow and openings stay open.
    Shell { floor: f32 },
}

/// An outcrop as designed at scale 1, in its own frame: the ground at
/// height 0, up +Y. Its base is welded where it stands; each limb is
/// bonded to it.
pub(super) struct Design {
    /// The whole form.
    pub form: Clay,
    pub base: Base,
    pub limbs: Vec<Limb>,
    /// Glass stopping its openings.
    pub plugs: Vec<Plug>,
    pub skin: Skin,
}

/// How an outcrop's skin is cut and roughened, at scale 1.
#[derive(Clone, Copy)]
pub(super) struct Skin {
    /// How finely it is cut, m.
    pub grain: f32,
    /// Its unevenness: swellings to the metre, and how far they stand out,
    /// m.
    pub lumps: (f32, f32),
}

/// The coarsest an outcrop's skin is cut on the ground, m: a big one is cut
/// no coarser, or its relief would go soft and its outline faceted.
const COARSEST_GRAIN: f32 = 0.05;
/// Seed of the lumps a scaled-up outcrop keeps of its scale-1 size.
const FINE_LUMPS_SEED: u32 = 91;

impl Skin {
    /// The grain its clay is cut at on an outcrop of `scale`, in the form's
    /// metres (at scale 1): what it is at scale 1, but never coarser than
    /// [`COARSEST_GRAIN`] on the ground.
    fn grain_at(&self, scale: f32) -> f32 {
        (self.grain * scale).min(COARSEST_GRAIN) / scale
    }

    /// For an outcrop scaled up by `scale`, lumps of the size a scale-1 one
    /// has, in the form's metres: so a big rock keeps a small rock's
    /// unevenness under its own broad swellings, rather than reading as a
    /// small rock blown up. They grow in from nothing at scale 1.
    fn fine_lumps(&self, scale: f32) -> Option<Relief> {
        (scale > 1.0).then(|| Relief::Lumps {
            frequency: self.lumps.0 * scale,
            depth: self.lumps.1 * (1.0 - 1.0 / scale) / scale,
            seed: FINE_LUMPS_SEED,
        })
    }

    /// `clay` as a skin of this at `scale`: cut at its grain there, with its
    /// fine lumps.
    fn on(&self, clay: Clay, scale: f32) -> Clay {
        let clay = clay.grain(self.grain_at(scale));
        match self.fine_lumps(scale) {
            Some(lumps) => clay.relief(lumps),
            None => clay,
        }
    }
}

/// What a piece is made of.
pub(super) enum Matter {
    /// Its share of the form's stone, at scale 1.
    Stone(Clay),
    /// A plug of glass.
    Glass(Plug),
}

/// What holds a piece up.
#[derive(Clone, Copy)]
pub(super) enum Hold {
    /// The base: welded where it stands.
    Base,
    /// A limb, bonded to the base here, at its scale.
    Limb(Root),
    /// A bubble of glass, bonded to the base round it, which bursts.
    Bubble,
}

/// One piece of an outcrop as it is drawn and held, at its scale: where
/// its look sits in the outcrop's frame, its blocks, what it is and what
/// holds it. A shell base has no blocks until it is laid in tiles.
pub(super) struct Piece {
    pub frame: Isometry3<f32>,
    pub blocks: Vec<Block>,
    pub matter: Matter,
    pub hold: Hold,
}

impl Design {
    /// Its pieces at `scale`, the base first: each its share of the form
    /// (at scale 1), none overlapping another.
    pub fn pieces(&self, scale: f32) -> Vec<Piece> {
        let blocks = |colliders: &[Collider]| -> Vec<Block> {
            colliders.iter().map(|c| c.block(scale)).collect()
        };
        let base = self
            .limbs
            .iter()
            .fold(self.form.clone(), |clay, limb| clay.cut(limb.region, 0.0));
        let base_blocks = match &self.base {
            Base::Solid(colliders) => blocks(colliders),
            Base::Shell { .. } => Vec::new(),
        };
        let mut pieces = vec![Piece {
            frame: base_blocks
                .first()
                .map_or_else(Isometry3::identity, |block| block.frame),
            blocks: base_blocks,
            matter: Matter::Stone(self.skin.on(base, scale)),
            hold: Hold::Base,
        }];
        let grain = self.skin.grain_at(scale);
        for (index, limb) in self.limbs.iter().enumerate() {
            let clay = self.limbs[..index]
                .iter()
                .fold(self.form.clone(), |clay, earlier| {
                    clay.cut(earlier.region, 0.0)
                })
                .within(grown(limb.region, OVERLAP * grain));
            let clay = self.skin.on(clay, scale);
            let blocks = blocks(&limb.colliders);
            pieces.push(Piece {
                frame: blocks[0].frame,
                blocks,
                matter: Matter::Stone(clay),
                hold: Hold::Limb(Root {
                    at: limb.root.at * scale,
                    reach: limb.root.reach * scale,
                }),
            });
        }
        let floor = match self.base {
            Base::Shell { floor } => floor,
            Base::Solid(_) => f32::NEG_INFINITY,
        };
        for plug in &self.plugs {
            let block = Collider::Hull {
                points: cap_points(&plug.glass, floor),
                brittle: false,
            }
            .block(scale);
            pieces.push(Piece {
                frame: block.frame,
                blocks: vec![block],
                matter: Matter::Glass(*plug),
                hold: Hold::Bubble,
            });
        }
        pieces
    }

    /// The height of the floor its base stands on, if the base is a shell
    /// to be laid in tiles.
    pub fn shell_floor(&self) -> Option<f32> {
        match self.base {
            Base::Solid(_) => None,
            Base::Shell { floor } => Some(floor),
        }
    }
}

/// The look of `pieces` of an outcrop of `scale`: a part per piece, in
/// the piece's frame, the stone `colour` mottled as one stone.
pub(super) fn sculpture(pieces: &[Piece], scale: f32, colour: Colour, mottle: Mottle) -> Sculpture {
    let scaled = Vector3::repeat(scale);
    pieces
        .iter()
        .map(|piece| {
            let frame = piece.frame;
            let part = Part::new().transform(Transform {
                translation: frame.translation.vector,
                rotation: frame.rotation,
                ..Transform::default()
            });
            match &piece.matter {
                Matter::Stone(clay) => part
                    .shape_at(
                        Scaled::new(clay.clone(), Vector3::zeros(), scaled),
                        frame.inverse(),
                        STONE,
                    )
                    .tint(
                        STONE,
                        InOutcrop {
                            colour,
                            mottle,
                            frame,
                        },
                    ),
                Matter::Glass(plug) => {
                    let (r, g, b) = plug.tint;
                    let glass = Ovoid::new(plug.glass, Colour::new(r, g, b, 1.0));
                    part.shape_at(
                        Scaled::new(glass, Vector3::zeros(), scaled),
                        frame.inverse(),
                        GLASS,
                    )
                }
            }
        })
        .fold(Sculpture::new(), Sculpture::part)
}

/// How far a limb's skin reaches past the face it meets the base along,
/// in grains: the two skins are cut from different grids, and a limb that
/// stopped where the base does would leave a crack between them.
const OVERLAP: f32 = 2.5;

/// `lump` grown all round by `by` metres.
fn grown(lump: Lump, by: f32) -> Lump {
    match lump {
        Lump::Ball(mut ball) => {
            ball.radii.add_scalar_mut(by);
            Lump::Ball(ball)
        }
        Lump::Limb { from, to, radii } => Lump::Limb {
            from,
            to,
            radii: (radii.0 + by, radii.1 + by),
        },
    }
}

/// The stone's colour on a piece, mottled as read where the piece sits in
/// the outcrop, so it runs on unbroken from one piece to the next.
#[derive(Clone, Copy)]
struct InOutcrop {
    colour: Colour,
    mottle: Mottle,
    /// Where the piece's look sits in the outcrop's frame.
    frame: Isometry3<f32>,
}

impl Tint for InOutcrop {
    fn mark(&self, spot: &Spot) -> (Vector3<f32>, f32) {
        let (mottle, weight) = self.mottle.mark(&Spot {
            pos: (self.frame * Point3::from(spot.pos)).coords,
            ..*spot
        });
        let colour = self.colour.to_vec4().xyz();
        (mottle.component_mul(&colour), weight)
    }
}

/// The convex hull of `points`, reduced to at most a hull's corners.
fn hull_of(points: &[Vector3<f32>]) -> ConvexHull {
    let (corners, triangles) = without_slivers(points);
    assert!(
        corners.len() <= MAX_HULL_VERTICES,
        "a block of {} corners",
        corners.len()
    );
    let faces: Vec<SolidFace> = triangles
        .iter()
        .map(|&[a, b, c]| {
            let normal = (corners[b] - corners[a]).cross(&(corners[c] - corners[a]));
            let deepest = (0..corners.len())
                .min_by(|&i, &j| {
                    let depth = |k: usize| normal.dot(&(corners[k] - corners[a]));
                    depth(i).total_cmp(&depth(j))
                })
                .expect("a hull has corners");
            SolidFace {
                vertex_indices: vec![a, b, c],
                opposite_vertex: deepest,
            }
        })
        .collect();
    build_convex_hull(&corners, &faces)
}

/// Smallest share of the square of its hull's size a face's doubled area
/// may be: well clear of what a collider's hull takes for a face with no
/// direction, so rounding never makes one.
const LEAST_FACE_SHARE: f32 = 1.0e-4;

/// The hull of `points` as corners and triangles, a corner taken out and
/// the hull found again while any face is a sliver: a point a hair outside
/// a nearly flat face leaves one, and a collider's hull refuses it.
fn without_slivers(points: &[Vector3<f32>]) -> (Vec<Vector3<f32>>, Vec<[usize; 3]>) {
    let mut points = points.to_vec();
    loop {
        let (corners, triangles) =
            convex_hull(&points).expect("an outcrop's block encloses a volume");
        let size = corners
            .iter()
            .flat_map(|a| corners.iter().map(move |b| (a - b).norm()))
            .fold(0.0, f32::max);
        let sliver = triangles.iter().find(|&&[a, b, c]| {
            (corners[b] - corners[a])
                .cross(&(corners[c] - corners[a]))
                .norm()
                <= LEAST_FACE_SHARE * size * size
        });
        let Some(&[a, b, c]) = sliver else {
            return (corners, triangles);
        };
        // The corner nearest the line through the other two is the one
        // that barely stands out.
        let off_line = |p: usize, q: usize, r: usize| {
            let line = corners[r] - corners[q];
            (corners[p] - corners[q]).cross(&line).norm() / line.norm().max(f32::EPSILON)
        };
        let barely = [(a, b, c), (b, c, a), (c, a, b)]
            .into_iter()
            .min_by(|x, y| off_line(x.0, x.1, x.2).total_cmp(&off_line(y.0, y.1, y.2)))
            .map(|(p, _, _)| corners[p])
            .expect("a triangle has corners");
        points.retain(|point| *point != barely);
    }
}

/// Points on `ellipsoid` at or above height `floor`, and round where the
/// floor cuts it: the corners of a hull of what stands above the floor.
pub(super) fn cap_points(ellipsoid: &Ellipsoid, floor: f32) -> Vec<Vector3<f32>> {
    const SIDES: usize = 12;
    const RINGS: usize = 5;
    let mut points = Vec::new();
    for ring in 0..=RINGS {
        let elevation = -0.5 * PI + PI * ring as f32 / RINGS as f32;
        let sides = if ring == 0 || ring == RINGS { 1 } else { SIDES };
        for side in 0..sides {
            let azimuth = TAU * side as f32 / SIDES as f32;
            let (point, _) = ellipsoid.surface_at(azimuth, elevation);
            if point.y >= floor {
                points.push(point);
            }
        }
    }
    // Where the floor cuts it: each side's meridian followed down to it.
    for side in 0..SIDES {
        let azimuth = TAU * side as f32 / SIDES as f32;
        let (mut low, mut high) = (-0.5 * PI, 0.5 * PI);
        if ellipsoid.surface_at(azimuth, low).0.y >= floor {
            continue;
        }
        for _ in 0..24 {
            let mid = 0.5 * (low + high);
            if ellipsoid.surface_at(azimuth, mid).0.y < floor {
                low = mid;
            } else {
                high = mid;
            }
        }
        let mut point = ellipsoid.surface_at(azimuth, high).0;
        point.y = floor;
        points.push(point);
    }
    points
}

/// The corners of a hull round a tapering limb from `from` to `to`, of
/// radii `radii` there.
pub(super) fn cone_points(
    from: Vector3<f32>,
    to: Vector3<f32>,
    radii: (f32, f32),
) -> Vec<Vector3<f32>> {
    const SIDES: usize = 8;
    let axis = (to - from).normalize();
    let across = if axis.x.abs() < 0.9 {
        Vector3::x()
    } else {
        Vector3::z()
    };
    let u = axis.cross(&across).normalize();
    let v = axis.cross(&u);
    let mut points = Vec::new();
    for (at, radius) in [(0.0, radii.0), (0.5, 0.5 * (radii.0 + radii.1))] {
        let centre = from + (to - from) * at;
        for side in 0..SIDES {
            let azimuth = TAU * side as f32 / SIDES as f32;
            points.push(centre + (u * azimuth.cos() + v * azimuth.sin()) * radius);
        }
    }
    points.push(to + axis * radii.1);
    points
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_cap_hull_stands_on_its_floor() {
        let ellipsoid = Ellipsoid::new((1.5, 1.2, 1.5), (0.0, -0.3, 0.0));
        let block = Collider::Hull {
            points: cap_points(&ellipsoid, -0.3),
            brittle: true,
        }
        .block(1.0);
        let hull = block.stone.as_ref().unwrap();
        let low = block.frame.translation.vector.y
            + hull.vertices.iter().map(|v| v.y).fold(f32::MAX, f32::min);
        assert!((low + 0.3).abs() < 1.0e-4, "its floor is at {low}");
    }

    const SKIN: Skin = Skin {
        grain: 0.03,
        lumps: (1.3, 0.05),
    };

    #[test]
    fn a_big_outcrop_is_cut_no_coarser_than_the_coarsest_grain() {
        assert_eq!(SKIN.grain_at(1.0), 0.03);
        assert!((SKIN.grain_at(4.0) * 4.0 - COARSEST_GRAIN).abs() < 1.0e-6);
        // A small one is cut as finely, for its size, as one of scale 1.
        assert!((SKIN.grain_at(0.5) - 0.03).abs() < 1.0e-6);
    }

    #[test]
    fn a_big_outcrop_keeps_lumps_of_the_size_a_small_one_has() {
        assert!(SKIN.fine_lumps(1.0).is_none());
        assert!(SKIN.fine_lumps(0.6).is_none());
        let Some(Relief::Lumps {
            frequency, depth, ..
        }) = SKIN.fine_lumps(4.0)
        else {
            panic!("a scale-4 outcrop has fine lumps");
        };
        // On the ground: as many to the metre as at scale 1, and nearly as
        // deep.
        assert!((frequency / 4.0 - 1.3).abs() < 1.0e-5);
        assert!((depth * 4.0 - 0.05 * 0.75).abs() < 1.0e-6);
    }

    /// Every rod a limb collides as lies in its stone: none stands proud of
    /// the form where the body would meet nothing it can see.
    #[test]
    fn no_rod_stands_proud_of_the_stone() {
        const LEAST_PROUD: f32 = 0.03;
        for (name, form) in super::super::form::OutcropForm::catalogue() {
            for seed in [3, 7, 11] {
                let design = form.design(seed);
                for limb in &design.limbs {
                    for collider in &limb.colliders {
                        let Collider::Rod { radius, foot, top } = collider else {
                            continue;
                        };
                        let axis = (top - foot).normalize();
                        let across = axis.cross(&Vector3::new(0.3, 0.9, 0.1)).normalize();
                        let other = axis.cross(&across);
                        for step in 0..=8 {
                            let along = foot + (top - foot) * (step as f32 / 8.0);
                            for turn in 0..12 {
                                let angle = TAU * turn as f32 / 12.0;
                                let point =
                                    along + (across * angle.cos() + other * angle.sin()) * *radius;
                                let proud = design.form.distance(point);
                                assert!(
                                    proud < LEAST_PROUD,
                                    "{name} seed {seed}: a rod stands {proud:.3} m proud at {point:?}"
                                );
                            }
                        }
                    }
                }
            }
        }
    }
}
