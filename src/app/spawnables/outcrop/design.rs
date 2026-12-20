//! An outcrop as designed: one form of clay, where each limb breaks off it,
//! and the glass in its openings.
//!
//! ```text
//!   whole form (Clay) ──skinned once──▶ the stone's look, with no seam
//!          │
//!          ├─ a limb: the plane across its neck, and its own clay, which
//!          │          tells its stone ahead of that plane from another's
//!          └─ a plug: glass in an opening, a piece of its own, which bursts
//! ```
//!
//! The stone is sculpted whole and cut where it breaks when it is placed
//! (`laid.rs`): limbs at their necks, and the base and each limb in tiles
//! small enough for a hull each ([`Tiling`](super::shell::Tiling)). So
//! whole, the outcrop is one smooth form; broken, its pieces keep the
//! faces they met along.

use std::f32::consts::{PI, TAU};
use std::sync::Arc;

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};

use crate::app::spawnables::shared::models::{build_convex_hull, SolidFace};
use crate::collision::convex_hull::{ConvexHull, MAX_HULL_VERTICES};
use crate::collision::discrete::gjk::hulls_overlap;
use crate::collision::hull_split::Plane;
use crate::collision::ConvexShape;
use crate::fit::Wrapped;
use crate::geometry::convex_hull;
use crate::glass::{GLASS_DENSITY, WALL_THICKNESS};
use crate::model::Transform;
use crate::physics::{BulkShape, ColliderDesc, Volume};
use crate::rendering::colour::Colour;
use crate::sculpture::{Mottle, Part, Sculpture, Slot, Spot, Tint};
use crate::shape::{Clay, Ellipsoid, Ovoid, Relief, Scaled};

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

impl Plug {
    /// What it collides as on an outcrop of `scale` that stands on a floor
    /// at `floor`: the hull of what of it is above the floor. It weighs what
    /// its wall does, blown round air.
    pub fn block(&self, floor: f32, scale: f32) -> Block {
        let scaled = |glass: &Ellipsoid, floor: f32| -> Vec<Vector3<f32>> {
            cap_points(glass, floor)
                .iter()
                .map(|point| point * scale)
                .collect()
        };
        let wall = WALL_THICKNESS / scale;
        let air = Ellipsoid {
            radii: self.glass.radii.map(|radius| radius - wall),
            ..self.glass
        };
        let mut block = Block::hull(&scaled(&self.glass, floor), false);
        let air = Block::hull(&scaled(&air, floor + wall), false);
        let bulk = BulkShape::hollow(
            Volume::centred(ConvexShape::Hull {
                hull: block.hull.clone(),
            }),
            Volume {
                shape: ConvexShape::Hull { hull: air.hull },
                offset: block.frame.inverse() * air.frame,
            },
            GLASS_DENSITY,
        );
        block.collider = block.collider.bulk(bulk);
        block
    }
}

/// One collider of an outcrop and where it sits in the outcrop's frame.
pub(super) struct Block {
    /// The hull, as a collider.
    pub collider: ColliderDesc,
    pub hull: Arc<ConvexHull>,
    pub frame: Isometry3<f32>,
    /// The shape it cleaves as, in its own frame; `None` for a block that
    /// never does.
    pub stone: Option<Arc<ConvexHull>>,
}

impl Block {
    /// A block that is the convex hull of `points` (in the outcrop's
    /// frame), framed at their middle, cleaving as that hull if `brittle`.
    pub fn hull(points: &[Vector3<f32>], brittle: bool) -> Self {
        let middle = points.iter().sum::<Vector3<f32>>() / points.len() as f32;
        let local: Vec<Vector3<f32>> = points.iter().map(|p| p - middle).collect();
        let hull = Arc::new(hull_of(&local));
        Self {
            collider: ColliderDesc::convex_hull(hull.clone()),
            hull: hull.clone(),
            frame: Isometry3::from_parts(Translation3::from(middle), UnitQuaternion::identity()),
            stone: brittle.then_some(hull),
        }
    }

    /// A block of stone that is the hull `wrapped` round its look, in the
    /// outcrop's frame, cleaving as that hull if `brittle`.
    pub fn wrapped(wrapped: Wrapped, brittle: bool) -> Self {
        Self {
            collider: ColliderDesc::convex_hull(wrapped.hull.clone()),
            hull: wrapped.hull.clone(),
            frame: wrapped.frame,
            stone: brittle.then_some(wrapped.hull),
        }
    }

    /// Whether `point`, in the outcrop's frame, is in its hull.
    pub fn holds(&self, point: &Vector3<f32>) -> bool {
        let point = self.frame.inverse_transform_point(&Point3::from(*point));
        self.hull.faces.iter().all(|face| {
            let corner = self.hull.vertices[face.vertex_indices[0] as usize];
            (point.coords - corner).dot(&face.normal) <= 0.0
        })
    }

    /// Whether its hull and `other`'s overlap.
    pub fn overlaps(&self, other: &Self) -> bool {
        hulls_overlap((&self.frame, &self.hull), (&other.frame, &other.hull))
    }
}

/// Where a limb is bonded to the base, in the outcrop's frame.
#[derive(Clone, Copy)]
pub(super) struct Root {
    /// Where the bond is.
    pub at: Vector3<f32>,
    /// How far from it a contact spike still loads the bond, m.
    pub reach: f32,
}

/// How far outside a limb's own clay stone still counts as the limb's, m:
/// the skin's lumps stand out of it, and its foot flares.
const NEAR_ITS_OWN: f32 = 0.1;

/// A limb: stone that breaks off the base, at scale 1 in the outcrop's
/// frame.
pub(super) struct Limb {
    /// The plane across its neck, facing along it: it breaks off there.
    pub neck: Plane,
    /// Its own clay, with nothing it is pressed on: what tells its stone,
    /// ahead of its neck, from whatever else the plane crosses.
    pub own: Clay,
    pub root: Root,
}

/// Spacing of the points limbs are tried at for running together, m.
const PARTING_GRID: f32 = 0.04;
/// How far past where a limb last runs together with another its neck is
/// set, m.
const PARTED_BY: f32 = 0.05;
/// The least of a limb that may stand past its neck, m: less, and it is a
/// knob on the base and no limb.
const LEAST_LIMB: f32 = 0.2;

/// `limbs` of `form`, each with its neck lifted, facing as it did, past
/// where it runs together with another: where there is stone near its own
/// clay and another's both. Limbs set close are webbed together at their
/// feet, and a cut there would free them as one; each breaks off above
/// where it parts from the rest. A limb with too little left past that is
/// left out: it stays stone of the base.
pub(super) fn parted(limbs: Vec<Limb>, form: &Clay) -> Vec<Limb> {
    let necks: Vec<Option<Plane>> = limbs
        .iter()
        .enumerate()
        .map(|(index, limb)| {
            let others = || {
                limbs
                    .iter()
                    .enumerate()
                    .filter(move |(other, _)| *other != index)
                    .map(|(_, other)| other)
            };
            let (low, high) = limb.own.bounds();
            let low = low.add_scalar(-NEAR_ITS_OWN);
            let cells = ((high.add_scalar(NEAR_ITS_OWN) - low) / PARTING_GRID)
                .map(|side| side.ceil() as usize + 1);
            // How far past the neck it still runs together with another,
            // and how far past it its own clay reaches.
            let (mut together, mut reach) = (0.0f32, 0.0f32);
            for i in 0..cells.x {
                for j in 0..cells.y {
                    for k in 0..cells.z {
                        let point = low + Vector3::new(i as f32, j as f32, k as f32) * PARTING_GRID;
                        let ahead = limb.neck.distance(point);
                        if ahead <= together.min(reach) {
                            continue;
                        }
                        let depth = limb.own.distance(point);
                        if depth < 0.0 {
                            reach = reach.max(ahead);
                        }
                        if ahead > together
                            && depth < NEAR_ITS_OWN
                            && others().any(|other| other.near(point))
                            && form.distance(point) < 0.0
                        {
                            together = ahead;
                        }
                    }
                }
            }
            let lift = if together > 0.0 {
                together + PARTED_BY
            } else {
                0.0
            };
            (reach - lift >= LEAST_LIMB).then(|| Plane {
                normal: limb.neck.normal,
                offset: limb.neck.offset + lift,
            })
        })
        .collect();
    limbs
        .into_iter()
        .zip(necks)
        .filter_map(|(limb, neck)| {
            Some(Limb {
                neck: neck?,
                ..limb
            })
        })
        .collect()
}

impl Limb {
    /// Whether stone at `point` is in or near its own clay.
    pub fn near(&self, point: Vector3<f32>) -> bool {
        self.own.distance(point) < NEAR_ITS_OWN
    }

    /// Whether stone at `point` is the limb's: ahead of its neck, and its
    /// own.
    pub fn holds(&self, point: Vector3<f32>) -> bool {
        self.neck.distance(point) > 0.0 && self.near(point)
    }
}

/// What an outcrop's base is, which says how it breaks.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Base {
    /// A mass of stone: it comes apart along its tiles and no further.
    Solid,
    /// A shell round a hollow: each tile of its wall also cleaves.
    Shell,
}

/// An outcrop as designed at scale 1, in its own frame: the ground at
/// height 0, up +Y. Its base is welded where it stands; each limb is
/// bonded to it.
pub(super) struct Design {
    /// The whole form.
    pub form: Clay,
    pub base: Base,
    /// The height of the floor its base stands on.
    pub floor: f32,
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
    /// The form's stone, at scale 1.
    Stone(Clay),
    /// A plug of glass.
    Glass(Plug),
}

/// What holds a part of an outcrop up.
#[derive(Clone, Copy)]
pub(super) enum Hold {
    /// Of the base: welded where it stands on the floor.
    Base,
    /// Of a limb: bonded to the base at the limb's root.
    Limb,
    /// A bubble of glass, bonded to the base round it, which bursts.
    Bubble,
}

/// One piece of an outcrop as it is sculpted, at its scale: where its look
/// sits in the outcrop's frame, and what it is. The stone is one piece,
/// cut where it breaks when it is laid out.
pub(super) struct Piece {
    pub frame: Isometry3<f32>,
    pub matter: Matter,
}

impl Design {
    /// Its pieces at `scale`: the stone, then each plug of glass.
    pub fn pieces(&self, scale: f32) -> Vec<Piece> {
        let stone = Piece {
            frame: Isometry3::identity(),
            matter: Matter::Stone(self.skin.on(self.form.clone(), scale)),
        };
        let plugs = self.plugs.iter().map(|plug| Piece {
            frame: plug.block(self.floor, scale).frame,
            matter: Matter::Glass(*plug),
        });
        std::iter::once(stone).chain(plugs).collect()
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_cap_hull_stands_on_its_floor() {
        let ellipsoid = Ellipsoid::new((1.5, 1.2, 1.5), (0.0, -0.3, 0.0));
        let block = Block::hull(&cap_points(&ellipsoid, -0.3), true);
        let hull = block.stone.as_ref().unwrap();
        let low = block.frame.translation.vector.y
            + hull.vertices.iter().map(|v| v.y).fold(f32::MAX, f32::min);
        assert!((low + 0.3).abs() < 1.0e-4, "its floor is at {low}");
    }

    /// Its wall is as thick on a big outcrop as on a small one.
    #[test]
    fn a_plug_weighs_what_its_wall_does() {
        let plug = Plug {
            glass: Ellipsoid::new((1.0, 1.0, 1.0), (0.0, 0.0, 0.0)),
            tint: (1.0, 1.0, 1.0),
        };
        for scale in [1.0, 3.0] {
            let block = plug.block(-2.0, scale);
            let mass = block.collider.bulk.as_ref().and_then(BulkShape::mass);
            let wall = 4.0 * PI * scale * scale * WALL_THICKNESS * GLASS_DENSITY;
            // Its hull is faceted, so a little smaller than the ball.
            let share = mass.expect("a plug declares its mass") / wall;
            assert!((0.75..1.0).contains(&share), "x{scale}: {share} of it");
        }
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
}
