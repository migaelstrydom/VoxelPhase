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

use nalgebra::{Isometry3, Vector3};

use super::def::{MARBLE_SLOT, STONE};
use super::entablature::PAINTED;
use super::layout::PHI;
use super::paint::{INLAY, PAVING};
use crate::app::spawnables::masonry::{Solid, BY_THE_METRE, TEXTURE_SPAN};
use crate::model::Detail;
use crate::rendering::colour::Colour;
use crate::sculpture::Part;
use crate::shape::{BandedBox, ByDetail, Shape, SurfaceUvs};

/// How far the edges of a block are cut back, m: a joint is twice as wide.
/// Its course collides as the box it was cut from, whose corners stand out
/// of it by a little more than this: cut back further, they would stand
/// further out than a collider may (`docs/COLLIDER_FIT.md`).
const CUT_BACK: f32 = 0.017;
/// How far across the rough stone one repeat of its texture reaches, m.
const ROUGH_SPAN: f32 = 3.0;
/// How wide a band of shade a stone has along the edges where it meets
/// another, m: dirt in a joint, and the overhang of a step.
const BAND: f32 = 0.07;
/// How much of its edge's light is left in the depth of a joint.
const DEEP: f32 = 0.4;

/// How much of its light a stone loses at the edge.
struct Shade {
    /// Where it meets the stone beside it.
    joint: f32,
    /// Where it lies on the course below.
    step: f32,
}

/// Near to, and from afar, where the band makes up for the cut-back edge it
/// is drawn without.
const NEAR: Shade = Shade {
    joint: 0.14,
    step: 0.32,
};
const AFAR: Shade = Shade {
    joint: 0.24,
    step: 0.4,
};

/// How far in from its corners the inlaid figure is of its full height, m.
const THINS: f32 = 0.04;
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
        part
    }

    /// Its marble, of `half` its size: shaded toward the stones it meets,
    /// and its edges cut back, until that is too fine to see.
    fn marble(&self, half: Vector3<f32>) -> ByDetail {
        let (from, colour) = (self.quarried(), self.shade(PAVING));
        let joined = self.joined;
        ByDetail::new(Detail::FINEST.coarser(), move |detail| {
            let shade = if detail == Detail::FINEST { NEAR } else { AFAR };
            let [x, z] = joined.map(|sides| sides.map(|met| if met { shade.joint } else { 0.0 }));
            let stone = BandedBox::new(half, BAND, [x, [shade.step, 0.0], z])
                .uv_scale(1.0 / TEXTURE_SPAN)
                .textured_from(from)
                .colour(colour);
            if detail == Detail::FINEST {
                stone.cut_back(CUT_BACK, DEEP).mesh()
            } else {
                stone.mesh()
            }
        })
    }

    /// The square Socrates draws for Meno's slave: its corners at the middles
    /// of the block's sides, it is half the block's square, and the block
    /// twice it.
    ///
    /// It thins out to its edge: a square one, lit as a wall, would be a dark
    /// line thinner than a pixel round it.
    fn figure(&self) -> Solid {
        let middle = (self.low + self.high) * 0.5;
        let reach = (self.high - self.low) * 0.5;
        let reach = reach.x.min(reach.z) - CUT_BACK;
        Solid::round(&[(0.0, reach), (PAINTED, reach - THINS)], 4).moved(Vector3::new(
            middle.x,
            self.high.y,
            middle.z,
        ))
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
