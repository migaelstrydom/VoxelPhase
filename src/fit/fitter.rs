//! What a fitter is asked and what it answers.

use std::sync::Arc;

use nalgebra::Isometry3;

use super::drawn::Drawn;
use super::gauge::Fit;
use crate::baked::{Reader, Words};
use crate::collision::ConvexHull;
use crate::physics::ColliderDesc;

/// How far colliders may stray from what is drawn, each way, m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tolerance {
    /// How far a collider may stand outside what is drawn.
    pub proud: f32,
    /// How far what is drawn may stand outside its colliders.
    pub sunk: f32,
}

impl Tolerance {
    /// For what stands where it was put: 2 cm either way.
    pub const STANDING: Self = Self {
        proud: 0.02,
        sunk: 0.02,
    };
    /// For a piece that lies loose: 3 cm proud, 2 cm sunk.
    pub const LOOSE: Self = Self {
        proud: 0.03,
        sunk: 0.02,
    };
    /// For a held solid colliding as its triangles: 3 cm either way.
    pub const HELD: Self = Self {
        proud: 0.03,
        sunk: 0.03,
    };

    /// How far apart the gauge samples a surface to judge it: half the
    /// smaller way.
    pub fn spacing(&self) -> f32 {
        0.5 * self.proud.min(self.sunk)
    }

    /// Whether `fit` strays no further than it either way.
    pub fn holds(&self, fit: &Fit) -> bool {
        fit.proud <= self.proud && fit.sunk <= self.sunk
    }
}

impl Words for Tolerance {
    fn write(&self, out: &mut Vec<u32>) {
        self.proud.write(out);
        self.sunk.write(out);
    }

    fn read(from: &mut Reader) -> Option<Self> {
        Some(Self {
            proud: f32::read(from)?,
            sunk: f32::read(from)?,
        })
    }
}

/// What a fitter made for a drawn surface, and how well it fits.
#[derive(Debug, Clone)]
pub struct Fitted {
    /// The hulls, each with its frame in the frame of what was drawn.
    pub hulls: Vec<(Isometry3<f32>, Arc<ConvexHull>)>,
    /// How far they stray from what was drawn, measured: past the
    /// tolerance asked for where the fitter's limits ran out first.
    pub fit: Fit,
}

impl Fitted {
    /// A collider for each hull, placed.
    pub fn colliders(&self) -> impl Iterator<Item = ColliderDesc> + '_ {
        self.hulls.iter().map(|(frame, hull)| {
            ColliderDesc::convex_hull(hull.clone())
                .offset_translation(frame.translation.vector)
                .offset_rotation(frame.rotation)
        })
    }
}

impl Words for Fitted {
    fn write(&self, out: &mut Vec<u32>) {
        self.hulls.write(out);
        self.fit.write(out);
    }

    fn read(from: &mut Reader) -> Option<Self> {
        Some(Self {
            hulls: Vec::read(from)?,
            fit: Fit::read(from)?,
        })
    }
}

/// Makes what collides for something drawn.
pub trait Fitter: Send + Sync {
    /// Colliders for what is `drawn`, held to `tolerance` as far as the
    /// fitter's limits allow. The answer carries the fit as measured;
    /// whether a fit past the tolerance fails is its caller's to say.
    fn fit(&self, drawn: &Drawn, tolerance: Tolerance) -> Fitted;
}
