//! An outcrop laid out as the parts of one body, at its scale: its stone
//! cut where it breaks, and what bonds each part to the rest and welds it
//! into the ground.
//!
//! ```text
//!   the stone's look, whole
//!        │  each limb cut off at its neck (`sever_look`)
//!        ├─ the base ──▶ a part per tile: its share of the look, and a hull
//!        │               wrapped round that; tiles bonded where they
//!        │               meet, those on the floor welded there
//!        └─ a limb ────▶ a part per tile, likewise; the one at its root
//!                        bonded to the base part nearest
//!   a glass plug ──────▶ a part, bonded to the base parts round it (it
//!                        bursts)
//! ```

use nalgebra::{Isometry3, Vector3};

use super::design::{Base, Block, Design, Hold, Limb, Matter, Piece};
use super::shell::{Tile, Tiling, Tilings};
use crate::collision::hull_split::Plane;
use crate::fit::{look_triangles, Drawn, HullFitter, HullLimits, Tolerance, ON_CUT};
use crate::fracture::{sever_look, BreakFace};
use crate::glass::Bubble;
use crate::model::Look;
use crate::physics::ColliderHandle;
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

/// What `tile` collides as on an outcrop of `scale`: a hull wrapped round
/// `look`, its share of the stone's look in the outcrop's frame, stood in
/// from the cuts that bound it; or, if its look gives no hull, the hull
/// it was laid by, if it has one. It cleaves if `brittle`.
fn tile_block(tile: &Tile, look: &Look, scale: f32, brittle: bool) -> Option<Block> {
    let mut triangles = Vec::new();
    look_triangles(look, &Isometry3::identity(), &mut triangles);
    let cuts: Vec<Plane> = tile
        .cuts
        .iter()
        .map(|cut| Plane {
            normal: cut.normal,
            offset: cut.offset * scale,
        })
        .collect();
    let drawn = Drawn::new(triangles).stood_in(&cuts, STOOD_IN);
    HullFitter::new(TILE)
        .wrap(&drawn, Tolerance::LOOSE)
        .map(|wrapped| Block::wrapped(wrapped, brittle))
        .or_else(|| {
            let corners: Vec<Vector3<f32>> = tile.corners.iter().map(|c| c * scale).collect();
            (corners.len() >= LEAST_CORNERS).then(|| Block::hull(&corners, brittle))
        })
}

/// Whether `look` draws nothing.
fn empty(look: &Look) -> bool {
    look.primitives().iter().all(|mesh| mesh.indices.is_empty())
}

/// One part of the body.
pub(super) struct Part {
    pub blocks: Vec<Block>,
    /// How it looks, in its first block's frame.
    pub look: Look,
    pub hold: Hold,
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
    /// Tiles that meet.
    joints: Vec<Meeting>,
    /// What holds each limb to the base.
    roots: Vec<Rooted>,
    scale: f32,
}

impl Laid {
    /// `design`'s `pieces` at `scale`, drawn as `looks` (one per piece, in
    /// its frame), laid out; the stone's breaks drawn as `breaks`.
    pub fn out(
        design: &Design,
        pieces: Vec<Piece>,
        looks: Vec<Look>,
        scale: f32,
        breaks: &BreakFace,
    ) -> Self {
        let mut laid = Self {
            parts: Vec::new(),
            joints: Vec::new(),
            roots: Vec::new(),
            scale,
        };
        for (piece, look) in pieces.into_iter().zip(looks) {
            match piece.matter {
                Matter::Stone(stone) => laid.lay_stone(design, &stone, look, breaks),
                Matter::Glass(plug) => laid.parts.push(Part {
                    blocks: vec![plug.block(design.floor, scale)],
                    look,
                    hold: Hold::Bubble,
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
    /// tiles, the base's first.
    fn lay_stone(&mut self, design: &Design, stone: &Clay, look: Look, breaks: &BreakFace) {
        let scale = self.scale;
        let mut base = look;
        let mut limbs: Vec<(&Limb, Look)> = Vec::new();
        for limb in &design.limbs {
            // Of what the neck's plane cuts off, the limb is what is its
            // own clay all but all over: a piece it shares with a
            // neighbour is neither's, and stays stone of the base.
            let its_own = |corners: &[Vector3<f32>]| {
                let own = corners.iter().filter(|at| limb.near(*at / scale)).count();
                own as f32 > ITS_OWN * corners.len() as f32
            };
            let (rest, off) = sever_look(
                &base,
                limb.neck.normal,
                limb.neck.offset * scale,
                its_own,
                breaks,
            );
            // A limb the cut did not free stays stone of the base.
            if !empty(&off) {
                base = rest;
                limbs.push((limb, off));
            }
        }
        let freed: Vec<&Limb> = limbs.iter().map(|(limb, _)| *limb).collect();
        let tilings = Tilings::of(stone, design.floor, scale, &freed);
        let shell = design.base == Base::Shell;
        let of_base = self.lay(&tilings.base, &base, Hold::Base, shell, breaks);
        for ((limb, look), laid) in limbs.iter().zip(&tilings.limbs) {
            let of_limb = self.lay(&laid.tiling, look, Hold::Limb, true, breaks);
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
    }

    /// `tiling`'s tiles as parts held as `hold`, each its share of `look`
    /// (in the outcrop's frame) and a hull round that, cleaving if
    /// `brittle`: the part each tile became. A tile with nothing to draw,
    /// or nothing to collide as, is no part.
    fn lay(
        &mut self,
        tiling: &Tiling,
        look: &Look,
        hold: Hold,
        brittle: bool,
        breaks: &BreakFace,
    ) -> Vec<Option<usize>> {
        let scale = self.scale;
        let mut part_of: Vec<Option<usize>> = Vec::new();
        for (tile, look) in tiling.tiles.iter().zip(tiling.looks(look, scale, breaks)) {
            let block = (!empty(&look))
                .then(|| tile_block(tile, &look, scale, brittle))
                .flatten();
            let Some(block) = block else {
                part_of.push(None);
                continue;
            };
            let look = look.moved(-block.frame.translation.vector);
            part_of.push(Some(self.parts.len()));
            self.parts.push(Part {
                blocks: vec![block],
                look,
                hold,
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
