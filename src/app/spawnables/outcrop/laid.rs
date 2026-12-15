//! An outcrop laid out as the parts of one body, at its scale: a hollow
//! base in its tiles, and what bonds each part to the rest and welds it
//! into the ground.
//!
//! ```text
//!   pieces + their looks ─┬─ a solid base ──▶ one part, welded at the foot
//!                         ├─ a shell base ──▶ a part per tile: its share of
//!                         │                   the base's look, and a hull
//!                         │                   wrapped round that; tiles
//!                         │                   bonded where they meet, those
//!                         │                   on the floor welded there
//!                         ├─ a limb ────────▶ a part, bonded to the base
//!                         │                   part nearest its root
//!                         └─ a glass plug ──▶ a part, bonded to the base
//!                                             parts round it (it bursts)
//! ```

use nalgebra::{Isometry3, Vector3};

use super::design::{Block, Collider, Design, Hold, Matter, Piece};
use super::shell::{Tile, Tiling};
use crate::collision::hull_split::Plane;
use crate::fit::{look_triangles, Drawn, HullFitter, HullLimits, Tolerance};
use crate::fracture::BreakFace;
use crate::glass::Bubble;
use crate::model::Look;
use crate::physics::ColliderHandle;

/// Blast loading that breaks a limb off, N·s/m², and the knock that does,
/// N·s: a grenade's loading falls from 2250 at its centre to nothing 5 m
/// out, so one within about 2.5 m of a spike's middle breaks it off (one
/// landing at the plinth's foot does), one across a clearing does not, and
/// nothing walking into it comes near.
const LIMB_STRENGTH: (f32, f32) = (1100.0, 3000.0);
/// What breaks a tile of a shell from its neighbours, likewise: a grenade
/// against a dome takes a bite out of the side it lands on.
const TILE_STRENGTH: (f32, f32) = (1200.0, 3000.0);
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
/// How far a tile's collider stands in from each cut that bounds it, m: a
/// tile freed flush against its neighbour is held where it starts by the
/// sweep that stops it tunnelling.
const STOOD_IN: f32 = 0.0015;

/// What `tile` collides as on an outcrop of `scale`: a hull wrapped round
/// `look`, its share of the base's look in the outcrop's frame, stood in
/// from the cuts that bound it; or, if its look gives no hull, the hull
/// it was laid by.
fn tile_block(tile: &Tile, look: &Look, scale: f32) -> Block {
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
        .map(Block::wrapped)
        .unwrap_or_else(|| {
            Collider::Hull {
                points: tile.corners.clone(),
                brittle: true,
            }
            .block(scale)
        })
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
    /// The corners of a tile's collider, in the outcrop's frame: what a
    /// glass plug is held by. Empty for any other part.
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

/// An outcrop laid out as the parts of one body.
pub(super) struct Laid {
    pub parts: Vec<Part>,
    /// Tiles that meet, by part index, and where, in the outcrop's frame.
    joints: Vec<(usize, usize, Vector3<f32>)>,
    scale: f32,
}

impl Laid {
    /// `design`'s `pieces` at `scale`, drawn as `looks` (one per piece, in
    /// its frame), laid out; a shell base's breaks drawn as `breaks`.
    pub fn out(
        design: &Design,
        pieces: Vec<Piece>,
        looks: Vec<Look>,
        scale: f32,
        breaks: &BreakFace,
    ) -> Self {
        let mut parts = Vec::new();
        let mut joints = Vec::new();
        for (piece, look) in pieces.into_iter().zip(looks) {
            // A shell base is laid in tiles by the stone it is drawn from.
            let tiling = match (&piece.hold, &piece.matter, design.shell_floor()) {
                (Hold::Base, Matter::Stone(stone), Some(floor)) => {
                    Some(Tiling::of(stone, floor, scale))
                }
                _ => None,
            };
            if let Some(tiling) = tiling {
                // The base's look is in the outcrop's frame.
                let first = parts.len();
                let tile_looks = tiling.looks(&look, scale, breaks);
                for (tile, look) in tiling.tiles.iter().zip(tile_looks) {
                    let block = tile_block(tile, &look, scale);
                    let look = look.moved(-block.frame.translation.vector);
                    parts.push(Part {
                        blocks: vec![block],
                        look,
                        hold: Hold::Base,
                        foot: tile.foot.map(|foot| foot * scale),
                        corners: tile.corners.iter().map(|c| c * scale).collect(),
                        reach: 0.0,
                    });
                }
                joints.extend(
                    tiling
                        .joints
                        .iter()
                        .map(|joint| (first + joint.a, first + joint.b, joint.at * scale)),
                );
                continue;
            }
            let reach = match &piece.matter {
                Matter::Glass(plug) => plug.glass.radii.max() * scale,
                Matter::Stone(_) => 0.0,
            };
            parts.push(Part {
                foot: matches!(piece.hold, Hold::Base).then(Vector3::zeros),
                blocks: piece.blocks,
                look,
                hold: piece.hold,
                corners: Vec::new(),
                reach,
            });
        }
        Self {
            parts,
            joints,
            scale,
        }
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
            .map(|&(a, b, at)| PartBond {
                a,
                b,
                at,
                reach: TILE_REACH * self.scale,
                strength: TILE_STRENGTH,
            })
            .collect();
        for (index, part) in self.parts.iter().enumerate() {
            let middle = part.blocks[0].frame.translation.vector;
            match part.hold {
                Hold::Base => {}
                Hold::Limb(root) => bonds.push(PartBond {
                    a: self.nearest_base(root.at),
                    b: index,
                    at: root.at,
                    reach: root.reach,
                    strength: LIMB_STRENGTH,
                }),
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
