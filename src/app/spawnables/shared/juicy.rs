//! What a juicy thing bursts into, built from how it looks: its pieces of
//! flesh and skin, and the husk it leaves lying in its splat. A giant
//! fruit and a banana describe themselves as a [`JuicyLooks`]; the burst
//! itself is `burst`'s.
//!
//! ```text
//!   JuicyLooks ──juice(radius)──▶ Juice { stain, spray, pieces, remains }
//! ```

use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use nalgebra::Vector3;

use crate::app::sculpt::{
    painted_model, scatter, ContactShade, Ellipsoid, Mottle, SculptedPart, Warp,
};
use crate::burst::Juice;
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;
use crate::stains::StainKind;

/// How many big pieces it bursts into, and how many small.
const BIG_PIECES: u32 = 4;
const SMALL_PIECES: u32 = 7;

/// A big piece's size against its radius, as a range, and a small one's.
const BIG_PIECE_SIZE: (f32, f32) = (0.25, 0.45);
const SMALL_PIECE_SIZE: (f32, f32) = (0.1, 0.2);

/// How many petals of torn skin its husk lies open in.
const PETALS: u32 = 4;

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
    /// The stalk its husk leaves lying beside it, if it has one.
    pub stalk: Option<Paint>,
    /// How long its husk's petals of skin are against a fruit's: a banana's
    /// peel lies in long strips.
    pub petal_length: f32,
    pub mottle: Mottle,
    pub stain: StainKind,
    /// Its juice in the air, linear.
    pub spray: Vector3<f32>,
}

impl JuicyLooks {
    /// What it bursts into, at `radius`.
    pub fn juice(&self, radius: f32) -> Juice {
        let shade = ContactShade {
            reach: 0.05 * radius,
            depth: 0.5,
            floor: 0.4,
        };
        let pieces = (0..BIG_PIECES + SMALL_PIECES)
            .map(|i| {
                let size = if i < BIG_PIECES {
                    BIG_PIECE_SIZE
                } else {
                    SMALL_PIECE_SIZE
                };
                Arc::new(painted_model(
                    &self.piece(radius, size, i),
                    &self.mottle,
                    &shade,
                ))
            })
            .collect();
        Juice {
            stain: self.stain,
            spray: self.spray,
            pieces,
            remains: Arc::new(painted_model(&self.remains(radius), &self.mottle, &shade)),
        }
    }

    /// The `i`th piece it bursts into, of a size in `size` (shares of
    /// `radius`): a lump of flesh with a curl of skin on its back, or for a
    /// beaded skin a cluster of beads on a scrap of core, turned every
    /// which way.
    fn piece(&self, radius: f32, size: (f32, f32), i: u32) -> Vec<SculptedPart> {
        let key = 0x5eed + i * 17;
        let share = 0.5 + 0.5 * scatter(key, 0);
        let s = radius * (size.0 + (size.1 - size.0) * share);
        let turn = |part: Ellipsoid| {
            part.yawed(scatter(key, 1) * PI)
                .pitched(scatter(key, 2) * PI)
                .rolled(scatter(key, 3) * PI)
        };
        let lump = SculptedPart::new(
            turn(Ellipsoid::new((s, 0.65 * s, 0.85 * s), (0.0, 0.0, 0.0))),
            self.flesh,
        )
        .warped(Warp::Lumps {
            frequency: 2.5 / s,
            amplitude: 0.2 * s,
            seed: key,
        });
        if self.beaded {
            let beads = 3 + (0.5 + 0.5 * scatter(key, 4)) as u32 * 3;
            let mut parts = vec![lump];
            for d in 0..beads {
                let around = d as f32 / beads as f32 * TAU + scatter(key + d, 5);
                let at = Vector3::new(around.cos() * 0.6 * s, 0.45 * s, around.sin() * 0.6 * s);
                parts.push(SculptedPart::new(
                    turn(Ellipsoid::ball(0.45 * s, at)),
                    self.skin,
                ));
            }
            return parts;
        }
        vec![
            lump,
            SculptedPart::new(
                turn(Ellipsoid::new(
                    (1.05 * s, 0.22 * s, 0.95 * s),
                    (0.0, 0.5 * s, 0.0),
                )),
                self.skin,
            )
            .warped(Warp::Bend {
                along: Vector3::x(),
                toward: -Vector3::y(),
                amount: 0.3 * s,
            }),
        ]
    }

    /// What it leaves where it burst at `r`, lying on the ground (its
    /// frame's y up): a glossy heap of flesh with a few torn, cupped petals
    /// of skin of no two sizes lying open round it, flesh side up, and its
    /// stalk beside them.
    fn remains(&self, r: f32) -> Vec<SculptedPart> {
        let at = |x: f32, y: f32, z: f32| (x * r, y * r, z * r);
        let mut parts = vec![SculptedPart::new(
            Ellipsoid::new(at(0.5, 0.3, 0.45), at(0.0, 0.12, 0.0)),
            self.flesh,
        )
        .warped(Warp::Lumps {
            frequency: 3.0 / r,
            amplitude: 0.06 * r,
            seed: 0xbe7a,
        })];
        for i in 0..PETALS {
            let key = 0xfe7a1 + i * 13;
            // Torn, not cut: no two the same size, spaced unevenly, each
            // lying a little askew.
            let turn = (i as f32 + 0.45 * scatter(key, 0)) / PETALS as f32 * TAU;
            let size = 1.15 + 0.45 * scatter(key, 2);
            let long = self.petal_length;
            let reach = 0.45 + 0.15 * scatter(key, 1) + 0.36 * (long - 1.0);
            let out = Vector3::new(turn.cos(), 0.0, turn.sin()) * reach * r;
            let skew = 0.5 * scatter(key, 3);
            let skin = Ellipsoid::new(
                at(0.36 * size * long, 0.06, 0.22 * size),
                (out.x, 0.04 * r, out.z),
            )
            .yawed(-turn + skew)
            .rolled(0.25 * scatter(key, 4));
            let lining = Ellipsoid::new(
                at(0.3 * size * long, 0.04, 0.18 * size),
                (out.x, 0.07 * r, out.z),
            )
            .yawed(-turn + skew)
            .rolled(0.25 * scatter(key, 4));
            // The petal's tip curls up off the ground, as torn skin does.
            let curl = Warp::Bend {
                along: Vector3::new(turn.cos(), 0.0, turn.sin()),
                toward: Vector3::y(),
                amount: 0.25 * r * long,
            };
            parts.push(
                SculptedPart::new(skin, self.skin)
                    .warped(curl)
                    .warped(Warp::Lumps {
                        frequency: 5.0 / r,
                        amplitude: 0.03 * r,
                        seed: key + 1,
                    }),
            );
            parts.push(
                SculptedPart::new(lining, self.flesh)
                    .warped(curl)
                    .warped(Warp::Lumps {
                        frequency: 4.0 / r,
                        amplitude: 0.015 * r,
                        seed: key,
                    }),
            );
        }
        if let Some(stalk) = self.stalk {
            parts.push(
                SculptedPart::new(
                    Ellipsoid::new(at(0.035, 0.46, 0.035), at(0.95, 0.04, 0.3)).pitched(FRAC_PI_2),
                    stalk,
                )
                .warped(Warp::Bend {
                    along: Vector3::z(),
                    toward: Vector3::x(),
                    amount: 0.2 * r,
                }),
            );
        }
        parts
    }
}
