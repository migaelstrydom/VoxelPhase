//! Sculpted parts: an ovoid in a material, for the creatures not yet made
//! as sculptures (`crate::sculpture`).

use nalgebra::Vector3;

use crate::model::{Detail, MeshPrimitive};
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;
use crate::shape::{Ellipsoid, Ovoid, Shape, Warp};

/// A part of a sculpted form: an ellipsoid, the warps that bend it off
/// that ellipsoid, and its paint.
#[derive(Clone, Debug)]
pub struct SculptedPart {
    /// The ellipsoid it starts as, which is also what other parts' shade
    /// is judged against.
    pub shape: Ellipsoid,
    /// Warps applied to it, in order.
    pub warps: Vec<Warp>,
    /// Its vertex colour.
    pub colour: Colour,
    /// What it is drawn in.
    pub material: MaterialId,
}

impl SculptedPart {
    /// `shape` unwarped, in `look`: its colour and material.
    pub fn new(shape: Ellipsoid, look: (Colour, MaterialId)) -> Self {
        Self {
            shape,
            warps: Vec::new(),
            colour: look.0,
            material: look.1,
        }
    }

    /// With `warp` applied after those it already has.
    pub fn warped(mut self, warp: Warp) -> Self {
        self.warps.push(warp);
        self
    }

    /// The point on its warped surface over [`Ellipsoid::surface_at`], with
    /// the ellipsoid's normal there: for setting something on it.
    pub fn surface_at(&self, azimuth: f32, elevation: f32) -> (Vector3<f32>, Vector3<f32>) {
        self.ovoid().surface_at(azimuth, elevation)
    }

    /// Its mesh, warped.
    pub fn mesh(&self) -> MeshPrimitive {
        MeshPrimitive::new(self.ovoid().mesh(Detail::FINEST), self.material)
    }

    /// It as a shape, in its colour.
    fn ovoid(&self) -> Ovoid {
        self.warps
            .iter()
            .fold(Ovoid::new(self.shape, self.colour), |ovoid, warp| {
                ovoid.warped(*warp)
            })
    }
}
