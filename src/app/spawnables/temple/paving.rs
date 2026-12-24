//! The stones of the temple's floor as they are dressed: marble with every
//! edge cut back, on rough footings, and Meno's figure let into the floor.
//!
//! ```text
//!       ╲╱        ╲╱          joints: the cut-back edges of two blocks
//!   ┌────────┐╱                 meeting
//!   │ marble │                a line of shade under each step, where the
//!   └────────┘╲____           foot of one course is cut back over the
//!   ┌──────────────┐╱         tread of the next
//!   ├──────────────┤  ground
//!   │ rough stone  │
//!   └──────────────┘
//! ```

use std::f32::consts::FRAC_PI_2;

use nalgebra::{Isometry3, UnitQuaternion, Vector2, Vector3};

use super::def::{MARBLE_SLOT, STONE};
use super::entablature::PAINTED;
use super::layout::PHI;
use super::paint::{INLAY, PAVING};
use super::piece::{BY_THE_METRE, TEXTURE_SPAN};
use super::solid::Solid;
use crate::model::Detail;
use crate::rendering::colour::Colour;
use crate::sculpture::{Part, Spot, Tint};
use crate::shape::{BevelledBox, ByDetail, Shape, SurfaceUvs};

/// How far the edges of a block are cut back, m: a joint is twice as wide.
/// Its course collides as the box it was cut from, whose corners stand out
/// of it by a little more than this: cut back further, they would stand
/// further out than a collider may (`docs/COLLIDER_FIT.md`).
const CUT_BACK: f32 = 0.017;
/// How far across the rough stone one repeat of its texture reaches, m.
const ROUGH_SPAN: f32 = 3.0;
/// How much of its light the stone keeps in the depth of a joint, where dirt
/// has gathered; none has on the edge above, and the joint shades between.
const SOILED: f32 = 0.2;
/// How near where two blocks meet a corner is in the depth of the joint, m.
const DEEP: f32 = 0.002;
/// The least a normal's greatest component is on a face square to the axes:
/// it is 0.71 on a cut-back edge.
const SQUARE: f32 = 0.9;
/// How much lighter or darker than the rest a block may be.
const VARIES: f32 = 0.05;

/// A course of a paving block, dressed.
#[derive(Clone, Copy, Debug)]
pub(super) struct Paver {
    /// The box it is cut from. What of it is below height 0 is in the
    /// ground, and left rough.
    pub low: Vector3<f32>,
    pub high: Vector3<f32>,
    /// Whether it meets another block on its low side and its high, along x
    /// and along z.
    pub joined: [[bool; 2]; 2],
    /// Which of the floor's courses it is: each is of a stone of its own.
    pub index: usize,
    /// Whether Meno's figure is let into its top.
    pub inlaid: bool,
}

impl Paver {
    /// It as a part of the floor's sculpture.
    pub fn part(&self) -> Part {
        let mut part = Part::new();
        let foot = Vector3::new(self.low.x, self.low.y.max(0.0), self.low.z);
        if self.low.y < foot.y {
            let ground = Vector3::new(self.high.x, foot.y, self.high.z);
            let rough = SurfaceUvs::PerMetre(1.0 / ROUGH_SPAN);
            let footing = Solid::block(self.low, ground).shape(rough, Colour::WHITE);
            part = part.shape(footing, STONE);
        }

        let middle = (foot + self.high) * 0.5;
        let marble = self.marble((self.high - foot) * 0.5);
        part = part.shape_at(marble, Isometry3::from(middle), MARBLE_SLOT);
        if self.inlaid {
            part = part.shape(
                self.figure().shape(BY_THE_METRE, self.shade(INLAY)),
                MARBLE_SLOT,
            );
        }
        part.tint(MARBLE_SLOT, Soiled(*self))
    }

    /// Its marble, of `half` its size. From where its cut-back edges would be
    /// thinner than a pixel, and their shade break up into dots, it is a
    /// plain box.
    fn marble(&self, half: Vector3<f32>) -> ByDetail {
        let (from, colour) = (self.quarried(), self.shade(PAVING));
        ByDetail::new(Detail::FINEST.coarser(), move |detail| {
            let cut_back = if detail == Detail::FINEST {
                CUT_BACK
            } else {
                0.0
            };
            BevelledBox::new(half, cut_back)
                .uv_scale(1.0 / TEXTURE_SPAN)
                .textured_from(from)
                .colour(colour)
                .mesh()
        })
    }

    /// Whether `place` on it is where it meets the block beside it. Where it
    /// lies on the course below, its overhang is shade enough.
    fn meets_at(&self, place: Vector3<f32>) -> bool {
        [0, 2].iter().zip(self.joined).any(|(&axis, [low, high])| {
            (low && place[axis] < self.low[axis] + DEEP)
                || (high && place[axis] > self.high[axis] - DEEP)
        })
    }

    /// The square Socrates draws for Meno's slave: its corners at the middles
    /// of the block's sides, it is half the block's square, and the block
    /// twice it.
    fn figure(&self) -> Solid {
        let middle = (self.low + self.high) * 0.5;
        let reach = (self.high - self.low) * 0.5 - Vector3::repeat(CUT_BACK);
        let square = [
            Vector2::new(reach.x, 0.0),
            Vector2::new(0.0, reach.z),
            Vector2::new(-reach.x, 0.0),
            Vector2::new(0.0, -reach.z),
        ];
        let laid = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), -FRAC_PI_2);
        Solid::prism(&square, 0.0, PAINTED)
            .turned(laid)
            .moved(Vector3::new(middle.x, self.high.y, middle.z))
    }

    /// A number of its own from 0 to 1, far from its neighbours'.
    fn lot(&self) -> f32 {
        (self.index as f32 * PHI).fract()
    }

    /// Where in the marble it was cut from: no two show the same veins.
    fn quarried(&self) -> Vector3<f32> {
        let along = self.lot() * TEXTURE_SPAN;
        Vector3::new(along, 0.37 * along, 1.0 - along)
    }

    /// `colour` as light or dark as its stone is.
    fn shade(&self, colour: Colour) -> Colour {
        let light = 1.0 + VARIES * (2.0 * self.lot() - 1.0);
        Colour::new(colour.r * light, colour.g * light, colour.b * light, 1.0)
    }
}

/// The dirt in the joints round a stone: on its cut-back edges, and not on
/// the faces that meet, clean where a stone beside it is gone.
struct Soiled(Paver);

impl Tint for Soiled {
    fn mark(&self, spot: &Spot) -> (Vector3<f32>, f32) {
        let cut_back = spot.normal.amax() < SQUARE;
        let soiled = cut_back && self.0.meets_at(spot.pos);
        let cover = if soiled { 1.0 } else { 0.0 };
        (Vector3::repeat(SOILED), cover)
    }
}
