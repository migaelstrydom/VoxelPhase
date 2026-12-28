//! What a sculpture is: parts, each of shapes placed in slots, tinted, and
//! split; and the shade baked where its shapes meet.

use std::sync::Arc;

use nalgebra::{Isometry3, Vector3};
use serde::{Deserialize, Serialize};

use super::tint::{ContactShade, Tint};
use crate::model::Transform;
use crate::shape::Shape;

/// A place in a look's list of materials. A sculpture is made against
/// slots, once a run; the materials a level loaded are given for them only
/// when a model is asked for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct Slot(pub usize);

/// Whether a triangle of a slot's mesh is taken into another slot, by
/// where its middle is.
pub type Take = dyn Fn(Vector3<f32>) -> bool + Send + Sync;

/// A shape placed in a part, in a slot.
#[derive(Clone)]
pub(super) struct Placed {
    pub(super) shape: Arc<dyn Shape>,
    /// From the shape's frame into the part's.
    pub(super) at: Isometry3<f32>,
    pub(super) slot: Slot,
}

/// Triangles moved from one slot to another by where they are: embers out
/// of the coals.
#[derive(Clone)]
pub(super) struct Split {
    pub(super) from: Slot,
    pub(super) take: Arc<Take>,
    pub(super) into: Slot,
}

/// One part of a sculpture: drawn under its own transform, one mesh per
/// slot.
#[derive(Clone, Default)]
pub struct Part {
    pub(super) transform: Transform,
    pub(super) shapes: Vec<Placed>,
    pub(super) tints: Vec<(Slot, Arc<dyn Tint>)>,
    pub(super) splits: Vec<Split>,
}

impl Part {
    /// A part at the model's origin, with nothing in it yet.
    pub fn new() -> Self {
        Self::default()
    }

    /// Under `transform` from the model's origin: a part a model's pose
    /// moves.
    pub fn transform(mut self, transform: Transform) -> Self {
        self.transform = transform;
        self
    }

    /// With `shape`, as it stands in its own frame, in `slot`.
    pub fn shape(self, shape: impl Shape + 'static, slot: Slot) -> Self {
        self.shape_at(shape, Isometry3::identity(), slot)
    }

    /// With `shape`, moved from its own frame by `at`, in `slot`.
    pub fn shape_at(mut self, shape: impl Shape + 'static, at: Isometry3<f32>, slot: Slot) -> Self {
        self.shapes.push(Placed {
            shape: Arc::new(shape),
            at,
            slot,
        });
        self
    }

    /// With `tint` marked on everything in `slot`, after the tints already
    /// given.
    pub fn tint(mut self, slot: Slot, tint: impl Tint + 'static) -> Self {
        self.tints.push((slot, Arc::new(tint)));
        self
    }

    /// With the triangles of `from` whose middles `take` picks moved into
    /// `into`, after it is tinted.
    pub fn split(
        mut self,
        from: Slot,
        take: impl Fn(Vector3<f32>) -> bool + Send + Sync + 'static,
        into: Slot,
    ) -> Self {
        self.splits.push(Split {
            from,
            take: Arc::new(take),
            into,
        });
        self
    }

    /// Its slots, in the order its meshes are drawn: each as a shape or a
    /// split first names it.
    pub(super) fn slots(&self) -> Vec<Slot> {
        let mut slots: Vec<Slot> = Vec::new();
        let named = self
            .shapes
            .iter()
            .map(|placed| placed.slot)
            .chain(self.splits.iter().map(|split| split.into));
        for slot in named {
            if !slots.contains(&slot) {
                slots.push(slot);
            }
        }
        slots
    }
}

/// A look described: parts of shapes in slots, tinted, and shaded where
/// its shapes meet. [`Sculpture::sculpt`] makes it at every level of detail
/// its shapes can be made at.
#[derive(Clone, Default)]
pub struct Sculpture {
    pub(super) parts: Vec<Part>,
    pub(super) contact: Option<ContactShade>,
}

impl Sculpture {
    /// No parts yet.
    pub fn new() -> Self {
        Self::default()
    }

    /// With `part` after those it has.
    pub fn part(mut self, part: Part) -> Self {
        self.parts.push(part);
        self
    }

    /// With shade baked where each of its shapes comes near another, by
    /// the shapes that can say how far a point lies outside them.
    pub fn contact_shade(mut self, shade: ContactShade) -> Self {
        self.contact = Some(shade);
        self
    }

    /// Every shape in it, each with the part it is in: what the catalogue's
    /// tests check one by one.
    pub fn shapes(&self) -> impl Iterator<Item = (usize, &dyn Shape)> {
        self.parts.iter().enumerate().flat_map(|(index, part)| {
            part.shapes
                .iter()
                .map(move |placed| (index, &*placed.shape))
        })
    }
}
