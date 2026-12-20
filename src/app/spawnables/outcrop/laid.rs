//! An outcrop laid out as the parts of one body, at its scale: its stone
//! cut where it breaks, and what bonds each part to the rest and welds it
//! into the ground.
//!
//! ```text
//!   the stone's look, whole, and the surface it is reduced to
//!        │  each limb cut off at its neck, of both (`Cutter`)
//!        ├─ the base ──▶ a part per tile: its share of the look, a hull
//!        │               wrapped round that, which it collides as once
//!        │               loose, and its share of the surface, which it does
//!        │               while it stands; tiles bonded where they meet,
//!        │               those on the floor welded there
//!        └─ a limb ────▶ a part per tile, likewise; the one at its root
//!                        bonded to the base part nearest
//!   a glass plug ──────▶ a part, bonded to the base parts round it (it
//!                        bursts)
//! ```

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, Vector3};

use super::cutting::{draws_nothing, Cutter, LookCutter, SurfaceCutter, Takes};
use super::design::{Base, Block, Design, Hold, Limb, Matter, Piece};
use super::shell::{at_scale, Tile, Tiling, Tilings};
use crate::collision::hull_split::{HullDraft, Plane};
use crate::fit::{
    look_triangles, Division, Drawn, HullFitter, HullLimits, ReducedSurface, TileId, Tolerance,
    ON_CUT,
};
use crate::fracture::BreakFace;
use crate::glass::Bubble;
use crate::held::{HeldTiles, Skin};
use crate::model::Look;
use crate::physics::{ColliderDesc, ColliderHandle};
use crate::shape::Clay;

/// Blast loading that breaks a limb off, N·s/m², and the knock that does,
/// N·s: a grenade's loading falls from 2250 at its centre to nothing 5 m
/// out, so one within about 2.5 m of a spike's middle breaks it off (one
/// landing at the plinth's foot does), one across a clearing does not, and
/// nothing walking into it comes near.
const LIMB_STRENGTH: (f32, f32) = (1100.0, 3000.0);

/// How much of a piece cut off at a limb's neck must be near the limb's own
/// clay for the piece to be the limb: a limb freed alone is that all over,
/// and one that has run together with its neighbour at most nine parts in
/// ten.
const ITS_OWN: f32 = 0.95;
/// What breaks a tile of a shell from its neighbours, likewise: a grenade
/// against a dome takes a bite out of the side it lands on.
const TILE_STRENGTH: (f32, f32) = (1200.0, 3000.0);
/// The most stone two tiles can meet over and break apart that easily, m²
/// at scale 1: about what two tiles of a shell's wall meet over. Tiles
/// that meet over more hold that much harder, so a solid mass, whose
/// tiles meet over whole faces, loses a corner to a grenade and stands.
const TILE_JOINT: f32 = 0.15;
/// How far from where two tiles meet a contact spike still loads their
/// bond, m at scale 1.
const TILE_REACH: f32 = 0.3;
/// How near a tile must come to a glass plug to hold it, past the plug's
/// own reach, m at scale 1.
const HOLDING: f32 = 0.12;
/// What bounds a tile's collider: one hull, since a tile is laid small
/// enough for one, of corners enough to follow its curve and its cuts.
const TILE: HullLimits = HullLimits {
    hulls: 1,
    corners: 32,
};
/// Fewest corners the hull a tile was laid by can have.
const LEAST_CORNERS: usize = 4;
/// How far a tile's collider stands in from each cut that bounds it, m: a
/// tile freed flush against its neighbour is held where it starts by the
/// sweep that stops it tunnelling. It also clears the wall a neighbour that
/// stays gains on the cut, which nothing would push it out of.
const STOOD_IN: f32 = 0.0015;
const _: () = assert!(STOOD_IN > ON_CUT);

/// A tile of stone before it is a part: its share of the look, in the
/// outcrop's frame, and what it collides as once loose.
struct CutTile {
    look: Look,
    block: Block,
}

impl CutTile {
    /// The corners its look is drawn with, in the outcrop's frame.
    fn drawn(&self) -> impl Iterator<Item = Vector3<f32>> + '_ {
        let primitives = self.look.primitives().iter();
        primitives.flat_map(|mesh| mesh.vertices.iter().map(|vertex| vertex.pos))
    }

    /// The planes of its hull's faces, in the outcrop's frame, each moved out
    /// past all that is drawn of it and [`STOOD_IN`] further, facing in.
    fn clearances(&self) -> impl Iterator<Item = Plane> + '_ {
        self.block.hull.faces.iter().map(|face| {
            let out = self.block.frame.rotation * face.normal;
            let past = self.drawn().map(|corner| corner.dot(&out));
            let past = past.fold(f32::NEG_INFINITY, f32::max) + STOOD_IN;
            Plane::through(out * past, -out)
        })
    }
}

/// The limbs a base bears, as its tiles stand in from them.
struct Borne<'a> {
    /// The planes the limbs were cut off at.
    necks: &'a [Plane],
    /// The limbs' tiles.
    tiles: Vec<&'a CutTile>,
}

/// `block`, of a base, as much of it as stands clear of `limb`, a tile of a
/// limb the base bears: cut along the face of the limb's hull that leaves the
/// most of it, if it has any of the limb in it. A base may rise round a
/// limb's foot, past the neck it was cut at, and one hull of it then takes in
/// some of the foot.
fn clear_of(block: Block, limb: &CutTile, brittle: bool) -> Block {
    let takes_in = |corner| block.holds(&corner);
    if !block.overlaps(&limb.block) && !limb.drawn().any(takes_in) {
        return block;
    }
    let to_block = block.frame.inverse();
    let whole = HullDraft::of(&block.hull);
    let left = limb
        .clearances()
        .filter_map(|plane| {
            let at = to_block * Point3::from(plane.normal * plane.offset);
            let plane = Plane::through(at.coords, to_block.rotation * plane.normal);
            Some(whole.trim(plane)?.build())
        })
        .max_by(|a, b| a.compute_volume().total_cmp(&b.compute_volume()));
    let Some(left) = left else {
        return block;
    };
    let placed = left.vertices.iter();
    let placed = placed.map(|corner| (block.frame * Point3::from(*corner)).coords);
    Block::hull(&placed.collect::<Vec<_>>(), brittle)
}

/// What `tile` collides as once loose from an outcrop of `scale`: a hull
/// wrapped round `look`, its share of the stone's look in the outcrop's
/// frame, stood in from the cuts that bound it and from the limbs it bears,
/// `borne`; or, if its look gives no hull, the hull it was laid by, if it has
/// one. It cleaves if `brittle`.
fn tile_block(
    tile: &Tile,
    look: &Look,
    borne: Option<&Borne>,
    scale: f32,
    brittle: bool,
) -> Option<Block> {
    let mut triangles = Vec::new();
    look_triangles(look, &Isometry3::identity(), &mut triangles);
    let cuts: Vec<Plane> = tile.cuts.iter().map(|cut| at_scale(cut, scale)).collect();
    let necks = borne.map_or(&[][..], |borne| borne.necks);
    let drawn = Drawn::new(triangles)
        .stood_in(&cuts, STOOD_IN)
        .stood_in_where_cut(necks, STOOD_IN);
    let block = HullFitter::new(TILE)
        .wrap(&drawn, Tolerance::LOOSE)
        .map(|wrapped| Block::wrapped(wrapped, brittle))
        .or_else(|| {
            let corners: Vec<Vector3<f32>> = tile.corners.iter().map(|c| c * scale).collect();
            (corners.len() >= LEAST_CORNERS).then(|| Block::hull(&corners, brittle))
        })?;
    let limbs = borne.into_iter().flat_map(|borne| &borne.tiles);
    Some(limbs.fold(block, |block, limb| clear_of(block, limb, brittle)))
}

/// `tiling`'s tiles of an outcrop of `scale`, each with its share of the look
/// (`looks`, in the outcrop's frame) and what it collides as once loose
/// ([`tile_block`]); `None` for one with nothing to draw, or nothing to
/// collide as.
fn cut_tiles(
    tiling: &Tiling,
    looks: Vec<Option<Look>>,
    borne: Option<&Borne>,
    scale: f32,
    brittle: bool,
) -> Vec<Option<CutTile>> {
    let cut = |(tile, look): (&Tile, Option<Look>)| {
        let look = look.filter(|look| !draws_nothing(look))?;
        let block = tile_block(tile, &look, borne, scale, brittle)?;
        Some(CutTile { look, block })
    };
    tiling.tiles.iter().zip(looks).map(cut).collect()
}

/// `whole`, stone as `cutter` cuts it, with each of `limbs` of an outcrop of
/// `scale` cut off at its neck: what is left, and each limb's, `None` for one
/// its cut did not free. Of what a neck's plane cuts off, the limb is what is
/// its own clay all but all over: a piece it shares with a neighbour is
/// neither's, and stays stone of the base.
fn severed<C: Cutter>(
    cutter: &mut C,
    mut whole: C::Piece,
    limbs: &[&Limb],
    scale: f32,
) -> (C::Piece, Vec<Option<C::Piece>>) {
    let off = limbs
        .iter()
        .map(|limb| {
            let its_own = |corners: &[Vector3<f32>]| {
                let own = corners.iter().filter(|at| limb.near(*at / scale)).count();
                own as f32 > ITS_OWN * corners.len() as f32
            };
            cutter.cut(
                &mut whole,
                &at_scale(&limb.neck, scale),
                Takes::Those(&its_own),
            )
        })
        .collect();
    (whole, off)
}

/// One part of the body.
pub(super) struct Part {
    pub blocks: Vec<Block>,
    /// How it looks, in its first block's frame.
    pub look: Look,
    pub hold: Hold,
    /// What it collides as while it stands, if the outcrop's surface could
    /// be divided; `None` too for glass.
    pub skin: Option<Skin>,
    /// Where it is welded into the ground, in the outcrop's frame, if it
    /// is.
    foot: Option<Vector3<f32>>,
    /// The corners of the hull a tile was laid by, in the outcrop's
    /// frame: what a glass plug is held by, and a limb's root found by.
    /// Empty for glass.
    corners: Vec<Vector3<f32>>,
    /// How far a glass plug reaches from its middle, m.
    reach: f32,
}

impl Part {
    /// The middle of its first block, in the outcrop's frame.
    fn middle(&self) -> Point3<f32> {
        Point3::from(self.blocks[0].frame.translation.vector)
    }

    /// What `block` of it collides as while it stands: its skin, round the
    /// block's hull, or the hull itself if it has no skin.
    pub fn standing(&self, block: &Block) -> ColliderDesc {
        match &self.skin {
            Some(skin) => skin.collider(block.hull.clone(), block.collider.density),
            None => block.collider.clone(),
        }
    }
}

/// A bond between two parts, by index.
pub(super) struct PartBond {
    pub a: usize,
    pub b: usize,
    /// Where it is, in the outcrop's frame.
    pub at: Vector3<f32>,
    /// How far from it a contact spike still loads it, m.
    pub reach: f32,
    /// The blast loading and the knock that break it.
    pub strength: (f32, f32),
}

/// Two tiles that meet, by part index.
struct Meeting {
    /// One tile's part.
    a: usize,
    /// The other's.
    b: usize,
    /// Where, in the outcrop's frame.
    at: Vector3<f32>,
    /// How much harder than two tiles of a shell's wall they hold.
    holds: f32,
}

/// A tile of a limb held by a tile of the base it stands on, by part
/// index.
struct Rooted {
    limb: usize,
    base: usize,
    /// Where they meet, in the outcrop's frame.
    at: Vector3<f32>,
    /// How far from there a contact spike still loads the bond, m.
    reach: f32,
}

/// An outcrop laid out as the parts of one body.
pub(super) struct Laid {
    pub parts: Vec<Part>,
    /// How the stone's surface is divided into its tiles' skins; `None` if it
    /// could not be, and the outcrop collides as its hulls standing too.
    pub division: Option<Arc<Division>>,
    /// Tiles that meet.
    joints: Vec<Meeting>,
    /// What holds each limb to the base.
    roots: Vec<Rooted>,
    scale: f32,
}

impl Laid {
    /// `design`'s `pieces` at `scale`, drawn as `looks` (one per piece, in
    /// its frame), laid out; the stone's breaks drawn as `breaks`, and its
    /// surface `reduced` to collide as while it stands.
    pub fn out(
        design: &Design,
        pieces: Vec<Piece>,
        looks: Vec<Look>,
        reduced: &ReducedSurface,
        scale: f32,
        breaks: &BreakFace,
    ) -> Self {
        let mut laid = Self {
            parts: Vec::new(),
            division: None,
            joints: Vec::new(),
            roots: Vec::new(),
            scale,
        };
        for (piece, look) in pieces.into_iter().zip(looks) {
            match piece.matter {
                Matter::Stone(stone) => laid.lay_stone(design, &stone, look, reduced, breaks),
                Matter::Glass(plug) => laid.parts.push(Part {
                    blocks: vec![plug.block(design.floor, scale)],
                    look,
                    hold: Hold::Bubble,
                    skin: None,
                    foot: None,
                    corners: Vec::new(),
                    reach: plug.glass.radii.max() * scale,
                }),
            }
        }
        laid
    }

    /// `design`'s `stone`, drawn whole as `look` in the outcrop's frame:
    /// each limb cut off at its neck, then the base and each limb laid in
    /// tiles, the base's first; and its `reduced` surface divided likewise.
    fn lay_stone(
        &mut self,
        design: &Design,
        stone: &Clay,
        look: Look,
        reduced: &ReducedSurface,
        breaks: &BreakFace,
    ) {
        let scale = self.scale;
        let cutter = &mut LookCutter { breaks };
        let every: Vec<&Limb> = design.limbs.iter().collect();
        // A limb the cut did not free stays stone of the base.
        let (base, off) = severed(cutter, look, &every, scale);
        let (freed, limbs): (Vec<&Limb>, Vec<Look>) = every
            .into_iter()
            .zip(off)
            .filter_map(|(limb, off)| Some((limb, off?)))
            .unzip();
        let tilings = Tilings::of(stone, design.floor, scale, &freed);
        let necks: Vec<Plane> = freed
            .iter()
            .map(|limb| at_scale(&limb.neck, scale))
            .collect();
        let shell = design.base == Base::Shell;
        let cut_limbs: Vec<Vec<Option<CutTile>>> = tilings
            .limbs
            .iter()
            .zip(limbs)
            .map(|(laid, limb)| {
                let looks = laid.tiling.deal(cutter, limb, scale);
                cut_tiles(&laid.tiling, looks, None, scale, true)
            })
            .collect();
        let borne = Borne {
            necks: &necks,
            tiles: cut_limbs.iter().flatten().flatten().collect(),
        };
        let looks = tilings.base.deal(cutter, base, scale);
        let base = cut_tiles(&tilings.base, looks, Some(&borne), scale, shell);
        let of_base = self.lay(&tilings.base, base, Hold::Base);
        let mut part_of = of_base.clone();
        for ((limb, cut), laid) in freed.iter().zip(cut_limbs).zip(&tilings.limbs) {
            let of_limb = self.lay(&laid.tiling, cut, Hold::Limb);
            part_of.extend(&of_limb);
            let reach = limb.root.reach * scale;
            // Held by every tile of the base it stands on: were it held by
            // one alone, it would hang from that one when the rest went.
            let met: Vec<Rooted> = laid
                .roots
                .iter()
                .filter_map(|joint| {
                    Some(Rooted {
                        limb: of_limb[joint.a]?,
                        base: of_base[joint.b]?,
                        at: joint.at * scale,
                        reach,
                    })
                })
                .collect();
            if !met.is_empty() {
                self.roots.extend(met);
                continue;
            }
            // A neck too slight for the grid to find where it meets the
            // base: held at its root by the base part nearest.
            let at = limb.root.at * scale;
            let away = |part: usize| {
                self.parts[part]
                    .corners
                    .iter()
                    .map(|corner| (corner - at).norm())
                    .fold(f32::MAX, f32::min)
            };
            let rooted = of_limb
                .iter()
                .flatten()
                .copied()
                .min_by(|&a, &b| away(a).total_cmp(&away(b)));
            if let Some(limb) = rooted {
                let base = self.nearest_base(at);
                self.roots.push(Rooted {
                    limb,
                    base,
                    at,
                    reach,
                });
            }
        }
        if self.skinned(&tilings, reduced, &freed, &part_of).is_none() {
            log::warn!("an outcrop's surface could not be divided: it collides as hulls");
        }
    }

    /// Divides `reduced`, the stone's surface, by the cuts that laid the
    /// stone in `tilings`, its `freed` limbs cut off it first, and gives each
    /// part its tile's skin, `part_of` saying which part each tile of the
    /// base and then of each limb became. `None`, and no skins, if the
    /// surface does not come apart as the look did.
    fn skinned(
        &mut self,
        tilings: &Tilings,
        reduced: &ReducedSurface,
        freed: &[&Limb],
        part_of: &[Option<usize>],
    ) -> Option<()> {
        let cutter = &mut SurfaceCutter::new(Division::of(reduced)?);
        let (base, limbs) = severed(cutter, Division::WHOLE, freed, self.scale);
        let mut tiles = tilings.base.deal(cutter, base, self.scale);
        for (laid, limb) in tilings.limbs.iter().zip(limbs) {
            tiles.extend(laid.tiling.deal(cutter, limb?, self.scale));
        }
        let division = cutter.divided()?;
        let laid: Vec<(usize, TileId)> = part_of
            .iter()
            .zip(tiles)
            .filter_map(|(part, tile)| part.map(|part| Some((part, tile?))))
            .collect::<Option<_>>()?;
        let about: Vec<(TileId, Point3<f32>)> = laid
            .iter()
            .map(|&(part, tile)| (tile, self.parts[part].middle()))
            .collect();
        for (&(part, _), skin) in laid.iter().zip(Skin::all(&division, &about)) {
            self.parts[part].skin = Some(skin);
        }
        self.division = Some(Arc::new(division));
        Some(())
    }

    /// `tiling`'s tiles, as they were `cut`, as parts held as `hold`: the part
    /// each tile became, `None` for one cut as nothing.
    fn lay(
        &mut self,
        tiling: &Tiling,
        cut: Vec<Option<CutTile>>,
        hold: Hold,
    ) -> Vec<Option<usize>> {
        let scale = self.scale;
        let mut part_of: Vec<Option<usize>> = Vec::new();
        for (tile, cut) in tiling.tiles.iter().zip(cut) {
            let Some(CutTile { look, block }) = cut else {
                part_of.push(None);
                continue;
            };
            let look = look.moved(-block.frame.translation.vector);
            part_of.push(Some(self.parts.len()));
            self.parts.push(Part {
                blocks: vec![block],
                look,
                hold,
                skin: None,
                foot: tile.foot.map(|foot| foot * scale),
                corners: tile.corners.iter().map(|c| c * scale).collect(),
                reach: 0.0,
            });
        }
        self.joints.extend(tiling.joints.iter().filter_map(|joint| {
            Some(Meeting {
                a: part_of[joint.a]?,
                b: part_of[joint.b]?,
                at: joint.at * scale,
                holds: (joint.area / TILE_JOINT).max(1.0),
            })
        }));
        part_of
    }

    /// Where each part is welded into the ground, in the outcrop's frame.
    pub fn feet(&self) -> impl Iterator<Item = (usize, Vector3<f32>)> + '_ {
        self.parts
            .iter()
            .enumerate()
            .filter_map(|(index, part)| part.foot.map(|foot| (index, foot)))
    }

    /// The bonds holding its parts together.
    pub fn bonds(&self) -> Vec<PartBond> {
        let mut bonds: Vec<PartBond> = self
            .joints
            .iter()
            .map(|joint| PartBond {
                a: joint.a,
                b: joint.b,
                at: joint.at,
                reach: TILE_REACH * self.scale,
                strength: (TILE_STRENGTH.0 * joint.holds, TILE_STRENGTH.1 * joint.holds),
            })
            .collect();
        bonds.extend(self.roots.iter().map(|root| PartBond {
            a: root.base,
            b: root.limb,
            at: root.at,
            reach: root.reach,
            strength: LIMB_STRENGTH,
        }));
        for (index, part) in self.parts.iter().enumerate() {
            let middle = part.blocks[0].frame.translation.vector;
            match part.hold {
                Hold::Base | Hold::Limb => {}
                Hold::Bubble => {
                    let holding = (part.reach + HOLDING * self.scale).powi(2);
                    let mut held_by: Vec<usize> = self
                        .base_parts()
                        .filter(|&(_, base)| {
                            base.corners
                                .iter()
                                .any(|corner| (corner - middle).norm_squared() < holding)
                        })
                        .map(|(index, _)| index)
                        .collect();
                    if held_by.is_empty() {
                        held_by.push(self.nearest_base(middle));
                    }
                    bonds.extend(held_by.into_iter().map(|base| PartBond {
                        a: base,
                        b: index,
                        at: middle,
                        reach: part.reach,
                        strength: TILE_STRENGTH,
                    }));
                }
            }
        }
        bonds
    }

    /// Its tiles as they are held, on the colliders `handles` gives each part;
    /// `None` if its surface could not be divided.
    pub fn held(&self, handles: &[Vec<ColliderHandle>]) -> Option<HeldTiles> {
        let skins = self
            .parts
            .iter()
            .zip(handles)
            .filter_map(|(part, colliders)| Some((part.skin.as_ref()?, colliders[0])));
        Some(HeldTiles::new(self.division.clone()?, skins))
    }

    /// Its glass, as bubbles on the colliders `handles` gives each part.
    pub fn bubbles(&self, handles: &[Vec<ColliderHandle>]) -> Vec<Bubble> {
        self.parts
            .iter()
            .zip(handles)
            .filter(|(part, _)| matches!(part.hold, Hold::Bubble))
            .map(|(_, colliders)| Bubble {
                collider: colliders[0],
            })
            .collect()
    }

    fn base_parts(&self) -> impl Iterator<Item = (usize, &Part)> {
        self.parts
            .iter()
            .enumerate()
            .filter(|(_, part)| matches!(part.hold, Hold::Base))
    }

    /// The base part whose middle lies nearest `point`.
    fn nearest_base(&self, point: Vector3<f32>) -> usize {
        self.base_parts()
            .min_by(|(_, a), (_, b)| {
                let away = |part: &Part| (part.blocks[0].frame.translation.vector - point).norm();
                away(a).total_cmp(&away(b))
            })
            .map_or(0, |(index, _)| index)
    }
}
