//! What the cubic blocks share: a bevelled box whose flat faces are split
//! into slots by which way they face, each worn in its own carved texture.
//!
//! ```text
//!   FacedCube ──▶ BevelledBox, its texture once across each face, faces
//!                 picked by direction split into their slots ──▶ Sculpture
//! ```

use nalgebra::Vector3;

use crate::sculpture::{Part, Sculpture, Slot};
use crate::shape::BevelledBox;

/// A cube with its edges cut back, every face wearing its texture once from
/// edge to edge (what a face carving is cut to), the flat of each face named
/// in `faces` split off into its own slot.
pub struct FacedCube {
    /// Half its edge, m.
    pub half: f32,
    /// How far each edge is cut back, as a share of the half-edge.
    pub bevel: f32,
    /// The slot every face not named, and every bevel, is drawn in.
    pub rest: Slot,
    /// Faces drawn in their own slot: each an outward axis of the cube's
    /// frame, and the slot.
    pub faces: Vec<(Vector3<f32>, Slot)>,
}

impl FacedCube {
    /// As a sculpture of one part.
    pub fn sculpture(&self) -> Sculpture {
        Sculpture::new().part(self.part())
    }

    /// As a part, for a sculpture that tints it or adds to it.
    pub fn part(&self) -> Part {
        let half = Vector3::repeat(self.half);
        let block = BevelledBox::new(half, self.half * self.bevel).uv_scale(0.5 / self.half);
        let flat = self.half * (1.0 - 1e-4);
        self.faces.iter().fold(
            Part::new().shape(block, self.rest),
            |part, &(axis, slot)| {
                part.split(self.rest, move |middle| middle.dot(&axis) > flat, slot)
            },
        )
    }
}
