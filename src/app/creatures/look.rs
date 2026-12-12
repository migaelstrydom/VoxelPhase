//! A creature's look made from its sculpture: sculpted once a run, drawn in
//! a level's bestiary materials, and shared by every creature of the kind.
//!
//! ```text
//!   fn sculpture() ──first asked for──▶ Sculpted (every level, against its slots)
//!   PAINTS: the bestiary paint each slot is drawn in
//!   (level's bestiary ids) ──▶ .model(ids for its slots) ──▶ Arc<Model>, kept
//!                                                     while the ids stay the same
//!   .exhibited()   in the palette's own slots, for tools (`Exhibit`)
//!   .sculpted().rest_mesh(part, slot)   finest, for a deformer (jaw, bulge,
//!                                       ripple, dress)
//! ```
//!
//! A creature's sculpture is made against slots of its own, each named for
//! what it is (`HUSK`, `SEEDS`), not for the paint it is drawn in: two
//! slots in one paint keep their tints apart and their meshes apart, as
//! two meshes in one material were. `PAINTS` maps each to the palette.
//!
//! Its parts are the parts its rig or body poses (a mussel's valves, its
//! mantle, its legs); its shell is whole parts, which `creature::Shell`
//! breaks at every level. A deformer reshapes `rest_mesh` and is drawn in
//! `ids[slot]`: it needs no recolouring, as the materials are given when
//! it is made. Body parts (`anatomy`) are added to a `Part` as shapes in
//! the slots given, with their tints marked where they lay ([`InFrame`]).
//!
//! Colour that moves toward a colour of its own (worn to chalk, run with
//! juice) is a tint's `over`; a creature's own is [`Painted`].

use std::sync::{Arc, Mutex, OnceLock};

use nalgebra::{Isometry3, Vector3};

use super::palette::Paint;
use crate::model::{MeshPrimitive, Model};
use crate::rendering::material::MaterialId;
use crate::sculpture::{Sculpted, Sculpture, Spot, Tint};

/// A kind of creature's look: its sculpture, sculpted the first time it is
/// asked for, and its model in the last level's materials.
pub struct Likeness {
    /// Describes the look.
    describe: fn() -> Sculpture,
    /// The bestiary paint each of its slots is drawn in, by slot.
    paints: &'static [Paint],
    /// How many times bigger than sculpted it is drawn.
    scale: f32,
    sculpted: OnceLock<Sculpted>,
    /// Its model in the materials last asked for, and those materials.
    drawn: Mutex<Option<(Vec<MaterialId>, Arc<Model>)>>,
}

impl Likeness {
    /// The look `describe` gives, its slots drawn in `paints`.
    pub const fn new(describe: fn() -> Sculpture, paints: &'static [Paint]) -> Self {
        Self {
            describe,
            paints,
            scale: 1.0,
            sculpted: OnceLock::new(),
            drawn: Mutex::new(None),
        }
    }

    /// Drawn `scale` times as big as it is sculpted, about its origin.
    pub const fn drawn_over(mut self, scale: f32) -> Self {
        self.scale = scale;
        self
    }

    /// Sculpted, at every level.
    pub fn sculpted(&self) -> &Sculpted {
        self.sculpted.get_or_init(|| (self.describe)().sculpt())
    }

    /// Its model, every level, about the sculpture's origin, in the level
    /// whose bestiary materials (`palette::materials`, in order) are
    /// `bestiary`: one model for every creature of the kind in a level.
    pub fn model(&self, bestiary: &[MaterialId]) -> Arc<Model> {
        let ids: Vec<MaterialId> = self
            .paints
            .iter()
            .map(|paint| bestiary[*paint as usize])
            .collect();
        let mut drawn = self
            .drawn
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        if let Some((held, model)) = &*drawn {
            if *held == ids {
                return model.clone();
            }
        }
        let model = self.sculpted().model(&ids, Vector3::zeros());
        let model = Arc::new(if self.scale == 1.0 {
            model
        } else {
            model.scaled(self.scale)
        });
        *drawn = Some((ids, model.clone()));
        model
    }

    /// Its finest meshes as sculpted, about the sculpture's origin, in the
    /// level whose bestiary materials are `bestiary`: the rest shape a rig
    /// reshapes every frame. Only for a look of one part.
    pub fn rest_meshes(&self, bestiary: &[MaterialId]) -> Vec<MeshPrimitive> {
        let model = self.model(bestiary);
        assert_eq!(model.parts().len(), 1, "a rest shape is one part's");
        model.parts()[0].primitives.clone()
    }

    /// Its model in the palette's own slots: for tools that draw it with
    /// the palette's materials.
    pub fn exhibited(&self) -> Arc<Model> {
        let palette: Vec<MaterialId> = Paint::ALL.iter().map(|paint| paint.id()).collect();
        self.model(&palette)
    }
}

/// A creature's own tint: the paint at a spot from where the spot is and
/// the paint there before it.
pub struct Painted<F>(pub F);

impl<F> Tint for Painted<F>
where
    F: Fn(&Spot, Vector3<f32>) -> Vector3<f32> + Send + Sync,
{
    fn over(&self, spot: &Spot, paint: Vector3<f32>) -> Vector3<f32> {
        (self.0)(spot, paint)
    }
}

/// A tint marked where a shape lay before it was placed in its part: a
/// limb's skin painted about the limb, whichever way it is laid.
pub struct InFrame<T> {
    /// The tint.
    pub tint: T,
    /// How the shape was placed in its part.
    pub placed: Isometry3<f32>,
}

impl<T: Tint> Tint for InFrame<T> {
    fn over(&self, spot: &Spot, paint: Vector3<f32>) -> Vector3<f32> {
        let back = self.placed.inverse();
        let local = Spot {
            pos: back.transform_point(&spot.pos.into()).coords,
            normal: back.rotation * spot.normal,
            open: spot.open,
        };
        self.tint.over(&local, paint)
    }
}
