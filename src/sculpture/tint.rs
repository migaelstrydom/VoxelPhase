//! Tints: colour marked on a sculpture's meshes by where each vertex sits,
//! and shade baked where its shapes meet. A tint never moves a vertex, so
//! one tint paints every level of detail alike.
//!
//! ```text
//!   Tint::mark(point) ──▶ (colour, cover)   Mottle · Blush · Grime · Spots · Veins
//!   at a coarser level, averaged over its grain round each vertex
//!   ContactShade ──▶ occlusion where one shape comes near another
//! ```

use nalgebra::Vector3;

use super::pattern::{Spots, Veins};
use crate::model::{Mesh, MeshPrimitive};
use crate::rendering::vertex::Vertex;
use crate::shape::Ellipsoid;
use crate::utils::noise::fbm_perlin_3d;

/// Where a blurred mark is sampled round a vertex, as shares of the blur:
/// the vertex, and a step each way along each axis.
const BLUR_SAMPLES: [Vector3<f32>; 7] = [
    Vector3::new(0.0, 0.0, 0.0),
    Vector3::new(0.5, 0.0, 0.0),
    Vector3::new(-0.5, 0.0, 0.0),
    Vector3::new(0.0, 0.5, 0.0),
    Vector3::new(0.0, -0.5, 0.0),
    Vector3::new(0.0, 0.0, 0.5),
    Vector3::new(0.0, 0.0, -0.5),
];

/// Salt that makes the warmth field independent of the value field.
const WARMTH_SALT: u32 = 0x9e37;

/// Patches of lighter and darker, warmer and cooler paint over a body:
/// the uneven colour of skin, shell or a painted glaze.
#[derive(Clone, Copy, Debug)]
pub struct Mottle {
    /// Patches per metre.
    pub frequency: f32,
    /// How far a patch lightens or darkens the paint, as a share of it.
    pub value: f32,
    /// How far a patch shifts the paint warmer (red up, blue down) or
    /// cooler, as a share of it.
    pub warmth: f32,
    /// Seed of the patches.
    pub seed: u32,
}

impl Tint for Mottle {
    fn mark(&self, spot: &Spot) -> (Vector3<f32>, f32) {
        let point = spot.pos;
        let at = point * self.frequency;
        let value = 1.0 + self.value * fbm_perlin_3d(at.x, at.y, at.z, 3, 0.5, self.seed);
        let warmth = self.warmth
            * fbm_perlin_3d(
                at.x,
                at.y,
                at.z,
                2,
                0.5,
                self.seed.wrapping_add(WARMTH_SALT),
            );
        (Vector3::new(1.0 + warmth, 1.0, 1.0 - warmth) * value, 1.0)
    }
}

/// Where a tint marks: a vertex as it lies, which a tint reads and never
/// moves.
#[derive(Clone, Copy, Debug)]
pub struct Spot {
    pub pos: Vector3<f32>,
    pub normal: Vector3<f32>,
    /// How open it is to the light, 0 to 1: its baked occlusion.
    pub open: f32,
}

impl Spot {
    /// Where `vertex` lies.
    pub fn of(vertex: &Vertex) -> Self {
        Self {
            pos: vertex.pos,
            normal: vertex.normal,
            open: vertex.ao,
        }
    }
}

/// Colour marked on a mesh's vertices where they sit, and never their
/// shape: for a form with no texture coordinates to carry a texture (clay,
/// a sweep). `frequency` and the like are then per metre, and a mark shows
/// only where the mesh is finer than it is.
pub trait Tint: Send + Sync {
    /// The colour the mark multiplies the paint by at its heart (linear),
    /// and how much of it covers `spot`, 0 to 1.
    fn mark(&self, spot: &Spot) -> (Vector3<f32>, f32);

    /// Paint `mesh`'s vertex colours with the marks where its vertices sit.
    fn paint(&self, mesh: &mut Mesh) {
        self.paint_blurred(mesh, 0.0);
    }

    /// Paint as [`Tint::paint`] does, each vertex with the marks averaged
    /// over `blur` metres round it: a coarser level's, so a mark finer than
    /// its vertices are apart is spread rather than caught or missed by
    /// whichever vertex lands on it.
    fn paint_blurred(&self, mesh: &mut Mesh, blur: f32) {
        for vertex in &mut mesh.vertices {
            let wash = BLUR_SAMPLES
                .iter()
                .map(|offset| {
                    let spot = Spot {
                        pos: vertex.pos + offset * blur,
                        ..Spot::of(vertex)
                    };
                    let (tint, cover) = self.mark(&spot);
                    Vector3::repeat(1.0).lerp(&tint, cover.clamp(0.0, 1.0))
                })
                .sum::<Vector3<f32>>()
                / BLUR_SAMPLES.len() as f32;
            vertex.color.x *= wash.x;
            vertex.color.y *= wash.y;
            vertex.color.z *= wash.z;
        }
    }
}

impl Tint for Spots {
    fn mark(&self, spot: &Spot) -> (Vector3<f32>, f32) {
        let point = spot.pos;
        (self.tint, self.cover(point))
    }
}

impl Tint for Veins {
    fn mark(&self, spot: &Spot) -> (Vector3<f32>, f32) {
        let point = spot.pos;
        (self.tint, self.cover(point))
    }
}

/// A stain round one spot, fading out from it: the flush of a knee or a
/// knuckle, a bruise, the rim of an eye.
#[derive(Clone, Copy, Debug)]
pub struct Blush {
    /// Where its heart is.
    pub at: Vector3<f32>,
    /// How far out it reaches, m.
    pub radius: f32,
    /// The colour it multiplies the paint by at its heart (linear).
    pub tint: Vector3<f32>,
}

impl Tint for Blush {
    fn mark(&self, spot: &Spot) -> (Vector3<f32>, f32) {
        let point = spot.pos;
        let t = ((point - self.at).norm() / self.radius).min(1.0);
        (self.tint, 1.0 - t * t * (3.0 - 2.0 * t))
    }
}

/// Dirt taken up from the ground: everything below a height stained, the
/// stain fading out above it.
#[derive(Clone, Copy, Debug)]
pub struct Grime {
    /// Height below which the stain is whole, and how far above that it
    /// fades out over, m.
    pub below: f32,
    pub fade: f32,
    /// The colour it multiplies the paint by (linear).
    pub tint: Vector3<f32>,
}

impl Tint for Grime {
    fn mark(&self, spot: &Spot) -> (Vector3<f32>, f32) {
        let point = spot.pos;
        let t = ((point.y - self.below) / self.fade).clamp(0.0, 1.0);
        (self.tint, 1.0 - t * t * (3.0 - 2.0 * t))
    }
}

/// Shade baked where one part of a body meets another: the soft shadow in
/// the crease where a neck goes into a hood or a stud sits in a shell,
/// which is what makes the parts read as one body.
#[derive(Clone, Copy, Debug)]
pub struct ContactShade {
    /// How far from another part the shade reaches, m.
    pub reach: f32,
    /// How dark it is right against another part, as a share of the light
    /// taken away.
    pub depth: f32,
    /// The darkest any vertex gets, however many parts crowd it.
    pub floor: f32,
}

impl ContactShade {
    /// Bake the shade into the occlusion of `meshes`, each the mesh of the
    /// part of `parts` at the same index.
    pub fn shade(&self, meshes: &mut [MeshPrimitive], parts: &[Ellipsoid]) {
        for (index, mesh) in meshes.iter_mut().enumerate() {
            for vertex in &mut mesh.vertices {
                let open: f32 = parts
                    .iter()
                    .enumerate()
                    .filter(|&(other, _)| other != index)
                    .map(|(_, part)| self.openness(part.distance_outside(vertex.pos)))
                    .product();
                vertex.ao *= open.max(self.floor);
            }
        }
    }

    /// How open a point `distance` outside another part is, 1 when out of
    /// its reach.
    pub(crate) fn openness(&self, distance: f32) -> f32 {
        let t = (distance / self.reach).clamp(0.0, 1.0);
        let near = 1.0 - t * t * (3.0 - 2.0 * t);
        1.0 - self.depth * near
    }
}
