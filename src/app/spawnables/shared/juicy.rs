//! What a juicy thing bursts into, built from how it looks: its pieces of
//! flesh and skin. A giant fruit and a banana describe themselves as a
//! [`JuicyLooks`]; the burst itself is `burst`'s.
//!
//! ```text
//!   JuicyLooks ──piece(radius, i)──▶ Sculpture (flesh and skin slots)
//!              ──juice(radius)─────▶ Juice { stain, spray, pieces }
//!                                    each piece sculpted once (SculptCache)
//! ```

use std::f32::consts::{PI, TAU};
use std::sync::{Arc, LazyLock};

use nalgebra::Vector3;

use crate::burst::Juice;
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;
use crate::sculpture::{
    millimetres, ContactShade, Mottle, Part, SculptCache, Sculpted, Sculpture, Slot,
};
use crate::shape::{Ellipsoid, Ovoid, Warp};
use crate::stains::StainKind;
use crate::utils::noise::scatter;

/// How many big pieces it bursts into, and how many small.
const BIG_PIECES: u32 = 4;
const SMALL_PIECES: u32 = 7;

/// A big piece's size against its radius, as a range, and a small one's.
const BIG_PIECE_SIZE: (f32, f32) = (0.25, 0.45);
const SMALL_PIECE_SIZE: (f32, f32) = (0.1, 0.2);

/// A piece's slots: its skin and its flesh.
const SKIN: Slot = Slot(0);
const FLESH: Slot = Slot(1);

/// Pieces sculpted, by what they look like and which piece they are.
static PIECES: LazyLock<SculptCache<PieceKey>> = LazyLock::new(SculptCache::new);

/// What a piece's look depends on: the looks' colours, beading and mottle
/// (each in thousandths), the radius it bursts at in millimetres, and
/// which piece it is.
#[derive(Clone, PartialEq, Eq, Hash)]
struct PieceKey {
    quantised: [i32; 12],
    piece: u32,
}

/// A vertex colour and the material it is drawn in.
pub type Paint = (Colour, MaterialId);

/// How a juicy thing looks inside and out, and what it stains.
#[derive(Debug, Clone)]
pub struct JuicyLooks {
    pub skin: Paint,
    pub flesh: Paint,
    /// Whether its skin is beads (a blackberry's drupelets) rather than a
    /// sheet.
    pub beaded: bool,
    pub mottle: Mottle,
    pub stain: StainKind,
    /// Its juice in the air, linear.
    pub spray: Vector3<f32>,
}

impl JuicyLooks {
    /// What it bursts into, at `radius`.
    pub fn juice(&self, radius: f32) -> Juice {
        let ids = [self.skin.1, self.flesh.1];
        let pieces = self
            .pieces_sculpted(radius)
            .map(|sculpted| Arc::new(sculpted.model(&ids, Vector3::zeros())))
            .collect();
        Juice {
            stain: self.stain,
            spray: self.spray,
            pieces,
            bounces: 0,
        }
    }

    /// The pieces [`Self::juice`] draws, at `radius`, each sculpted once a
    /// run. The materials its paints name do not enter them.
    pub fn pieces_sculpted(&self, radius: f32) -> impl Iterator<Item = Arc<Sculpted>> + '_ {
        (0..BIG_PIECES + SMALL_PIECES)
            .map(move |i| PIECES.get(self.key(radius, i), || self.piece(radius, i)))
    }

    /// The `i`th piece it bursts into, at `radius`, as a sculpture in a
    /// skin slot (0) and a flesh slot (1), mottled and shaded where its
    /// parts meet: a lump of flesh with a curl of skin on its back, or for a
    /// beaded skin a cluster of beads on a scrap of core, turned every which
    /// way. The first [`BIG_PIECES`] are big, the rest small.
    pub fn piece(&self, radius: f32, i: u32) -> Sculpture {
        let size = if i < BIG_PIECES {
            BIG_PIECE_SIZE
        } else {
            SMALL_PIECE_SIZE
        };
        let part = self
            .piece_shapes(radius, size, i)
            .into_iter()
            .fold(Part::new(), |part, (ovoid, slot)| part.shape(ovoid, slot))
            .tint(SKIN, self.mottle)
            .tint(FLESH, self.mottle);
        Sculpture::new().part(part).contact_shade(ContactShade {
            reach: 0.05 * radius,
            depth: 0.5,
            floor: 0.4,
        })
    }

    /// What the `i`th piece at `radius` looks like, as a cache key.
    fn key(&self, radius: f32, piece: u32) -> PieceKey {
        let thousandths = |value: f32| (value * 1000.0).round() as i32;
        let (skin, flesh) = (self.skin.0, self.flesh.0);
        PieceKey {
            quantised: [
                thousandths(skin.r),
                thousandths(skin.g),
                thousandths(skin.b),
                thousandths(flesh.r),
                thousandths(flesh.g),
                thousandths(flesh.b),
                self.beaded as i32,
                thousandths(self.mottle.frequency),
                thousandths(self.mottle.value),
                thousandths(self.mottle.warmth),
                self.mottle.seed as i32,
                millimetres(radius),
            ],
            piece,
        }
    }

    /// The shapes of the `i`th piece, of a size in `size` (shares of
    /// `radius`), each with its slot.
    fn piece_shapes(&self, radius: f32, size: (f32, f32), i: u32) -> Vec<(Ovoid, Slot)> {
        let key = 0x5eed + i * 17;
        let share = 0.5 + 0.5 * scatter(key, 0);
        let s = radius * (size.0 + (size.1 - size.0) * share);
        let turn = |part: Ellipsoid| {
            part.yawed(scatter(key, 1) * PI)
                .pitched(scatter(key, 2) * PI)
                .rolled(scatter(key, 3) * PI)
        };
        let lump = Ovoid::new(
            turn(Ellipsoid::new((s, 0.65 * s, 0.85 * s), (0.0, 0.0, 0.0))),
            self.flesh.0,
        )
        .warped(Warp::Lumps {
            frequency: 2.5 / s,
            amplitude: 0.2 * s,
            seed: key,
        });
        if self.beaded {
            let beads = 3 + (0.5 + 0.5 * scatter(key, 4)) as u32 * 3;
            let mut shapes = vec![(lump, FLESH)];
            for d in 0..beads {
                let around = d as f32 / beads as f32 * TAU + scatter(key + d, 5);
                let at = Vector3::new(around.cos() * 0.6 * s, 0.45 * s, around.sin() * 0.6 * s);
                shapes.push((
                    Ovoid::new(turn(Ellipsoid::ball(0.45 * s, at)), self.skin.0),
                    SKIN,
                ));
            }
            return shapes;
        }
        vec![
            (lump, FLESH),
            (
                Ovoid::new(
                    turn(Ellipsoid::new(
                        (1.05 * s, 0.22 * s, 0.95 * s),
                        (0.0, 0.5 * s, 0.0),
                    )),
                    self.skin.0,
                )
                .warped(Warp::Bend {
                    along: Vector3::x(),
                    toward: -Vector3::y(),
                    amount: 0.3 * s,
                }),
                SKIN,
            ),
        ]
    }
}
