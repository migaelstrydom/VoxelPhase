//! Ellipsoids: the geometry of a rounded piece (and of clay's lumps), and
//! the [`Ovoid`], an ellipsoid as a shape, coloured and bent by warps: a
//! fish's body, fins and eyes; a turtle's shell; a fruit, its stem and its
//! leaf.

use nalgebra::{UnitQuaternion, Vector3};

use super::meshing::Shape;
use super::warp::{warp_point, Warp};
use crate::geometry::{generate_sphere_indices, generate_sphere_vertices};
use crate::model::{Mesh, MeshPrimitive};
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;

/// Segments round a part per metre of its longest semi-axis, and the
/// fewest and most any part gets: enough for a smooth silhouette at the size
/// these things are seen at, and on a big part enough vertices to carry
/// the warps and the paint baked into them ([`super::paint`]).
const SEGMENTS_PER_METRE: f32 = 80.0;
const MIN_SEGMENTS: u32 = 16;
const MAX_SEGMENTS: u32 = 64;

/// One ellipsoid of a sculpted form, in the form's frame (for a creature's
/// body, +Z forward and +Y up).
#[derive(Clone, Copy, Debug)]
pub struct Ellipsoid {
    /// Semi-axes along the part's own x, y and z, m.
    pub radii: Vector3<f32>,
    /// Where its centre sits in the body's frame, m.
    pub centre: Vector3<f32>,
    /// How the part's own axes are turned from the body's.
    pub turn: UnitQuaternion<f32>,
}

impl Ellipsoid {
    /// An ellipsoid on the body's axes.
    pub fn new(radii: (f32, f32, f32), centre: (f32, f32, f32)) -> Self {
        Self {
            radii: Vector3::new(radii.0, radii.1, radii.2),
            centre: Vector3::new(centre.0, centre.1, centre.2),
            turn: UnitQuaternion::identity(),
        }
    }

    /// A sphere of `radius` at `centre`.
    pub fn ball(radius: f32, centre: Vector3<f32>) -> Self {
        Self {
            radii: Vector3::repeat(radius),
            centre,
            turn: UnitQuaternion::identity(),
        }
    }

    /// Turned `yaw` radians about the body's up axis: a flipper swept back.
    pub fn yawed(mut self, yaw: f32) -> Self {
        self.turn = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), yaw) * self.turn;
        self
    }

    /// Tilted `pitch` radians about its own sideways axis, nose down for a
    /// positive pitch: a beak hooked down.
    pub fn pitched(mut self, pitch: f32) -> Self {
        self.turn *= UnitQuaternion::from_axis_angle(&Vector3::x_axis(), pitch);
        self
    }

    /// Tilted `roll` radians about its own forward axis: a fin canted out.
    pub fn rolled(mut self, roll: f32) -> Self {
        self.turn *= UnitQuaternion::from_axis_angle(&Vector3::z_axis(), roll);
        self
    }

    /// The point on its surface `azimuth` radians round from its own +Z
    /// towards +X and `elevation` radians up from its equator, with the
    /// outward normal there, both in the body's frame.
    pub fn surface_at(&self, azimuth: f32, elevation: f32) -> (Vector3<f32>, Vector3<f32>) {
        let unit = Vector3::new(
            elevation.cos() * azimuth.sin(),
            elevation.sin(),
            elevation.cos() * azimuth.cos(),
        );
        let point = self.turn * unit.component_mul(&self.radii) + self.centre;
        let normal = (self.turn * unit.component_div(&self.radii)).normalize();
        (point, normal)
    }

    /// Roughly how far `point` (in the body's frame) lies outside its
    /// surface, m: negative inside. A first-order estimate, exact on a
    /// sphere and close enough near any ellipsoid's surface, which is the
    /// only place it is asked about.
    pub fn distance_outside(&self, point: Vector3<f32>) -> f32 {
        let local = self.turn.inverse() * (point - self.centre);
        let unit = local.component_div(&self.radii);
        let size = unit.norm();
        if size < 1e-6 {
            return -self.radii.min();
        }
        let gradient = unit.component_div(&self.radii) / size;
        (size - 1.0) / gradient.norm()
    }

    /// The least and the most [`distance_outside`](Self::distance_outside)
    /// is at any point within `radius` of `centre`, but for rounding.
    pub fn distances_outside(&self, centre: Vector3<f32>, radius: f32) -> (f32, f32) {
        let local = (self.turn.inverse() * (centre - self.centre)).abs();
        // How near its middle and how far from it the points come, along
        // each of its axes.
        let near = local.map(|along| (along - radius).max(0.0));
        let far = local.add_scalar(radius);
        let scaled = |at: Vector3<f32>| at.component_div(&self.radii);
        let (size_low, size_high) = (scaled(near).norm(), scaled(far).norm());
        // The distance is `(size - 1) * reach`, the reach being the size over
        // the length of the point scaled twice, and never off the radii.
        let reach_low = size_low / scaled(scaled(far)).norm();
        let reach_high = size_high / scaled(scaled(near)).norm();
        let (least, most) = (self.radii.min(), self.radii.max());
        let (reach_low, reach_high) = (reach_low.max(least), reach_high.min(most));
        let (low, high) = (size_low - 1.0, size_high - 1.0);
        (
            low * if low < 0.0 { reach_high } else { reach_low },
            high * if high < 0.0 { reach_low } else { reach_high },
        )
    }

    /// The part as a mesh in `colour` and `material`, at its finest. The
    /// colour is the vertices' — a material's own colour is not applied — so
    /// one material per finish serves every part. Its shape is baked into
    /// the vertices, normals included (by the inverse scale), so a part
    /// drawn without a transform of its own still shades as the ellipsoid
    /// it is.
    pub fn primitive(&self, colour: Colour, material: MaterialId) -> MeshPrimitive {
        MeshPrimitive::new(self.tessellated(self.sides(), colour), material)
    }

    /// Segments round it: by its size.
    fn sides(&self) -> u32 {
        ((self.radii.max() * SEGMENTS_PER_METRE).round() as u32).clamp(MIN_SEGMENTS, MAX_SEGMENTS)
    }

    /// Its mesh in `segments` round it, and three rings for every four of
    /// those from pole to pole.
    fn tessellated(&self, segments: u32, colour: Colour) -> Mesh {
        let rings = Self::rings(segments);
        let mut vertices = generate_sphere_vertices(1.0, segments, rings, colour);
        for vertex in &mut vertices {
            vertex.pos = self.turn * vertex.pos.component_mul(&self.radii) + self.centre;
            vertex.normal = (self.turn * vertex.normal.component_div(&self.radii)).normalize();
        }
        Mesh::new(vertices, generate_sphere_indices(segments, rings))
    }

    fn rings(segments: u32) -> u32 {
        (segments * 3).div_ceil(4)
    }
}

/// An ellipsoid as a shape: in a colour, and bent off the ellipsoid by
/// warps, in order.
#[derive(Clone, Debug)]
pub struct Ovoid {
    ellipsoid: Ellipsoid,
    warps: Vec<Warp>,
    colour: Colour,
    /// Segments round it: as many as its size asks for, unless set.
    segments: u32,
}

impl Ovoid {
    /// `ellipsoid` in `colour`, unwarped.
    pub fn new(ellipsoid: Ellipsoid, colour: Colour) -> Self {
        Self {
            ellipsoid,
            warps: Vec::new(),
            colour,
            segments: ellipsoid.sides(),
        }
    }

    /// With `segments` round it, rather than as many as its size asks for.
    pub fn segments(mut self, segments: u32) -> Self {
        self.segments = segments;
        self
    }

    /// With `warp` applied after those it already has.
    pub fn warped(mut self, warp: Warp) -> Self {
        self.warps.push(warp);
        self
    }

    /// The ellipsoid it starts as.
    pub fn ellipsoid(&self) -> &Ellipsoid {
        &self.ellipsoid
    }

    /// The point on its warped surface over [`Ellipsoid::surface_at`], with
    /// the ellipsoid's normal there: for setting something on it.
    pub fn surface_at(&self, azimuth: f32, elevation: f32) -> (Vector3<f32>, Vector3<f32>) {
        let (point, normal) = self.ellipsoid.surface_at(azimuth, elevation);
        (self.warp(point, normal), normal)
    }

    /// `point` on its ellipsoid, with `normal` there, moved by its warps.
    fn warp(&self, point: Vector3<f32>, normal: Vector3<f32>) -> Vector3<f32> {
        let shape = &self.ellipsoid;
        warp_point(
            &self.warps,
            shape.centre,
            shape.turn,
            shape.radii,
            point,
            normal,
        )
    }
}

impl Shape for Ovoid {
    fn mesh(&self) -> Mesh {
        let mut mesh = self.ellipsoid.tessellated(self.segments, self.colour);
        if self.warps.is_empty() {
            return mesh;
        }
        for vertex in &mut mesh.vertices {
            vertex.pos = self.warp(vertex.pos, vertex.normal);
        }
        mesh.rebuild_normals();
        mesh
    }

    /// The ellipsoid's, unwarped: close enough near its surface for shade.
    fn distance_outside(&self, point: Vector3<f32>) -> Option<f32> {
        Some(self.ellipsoid.distance_outside(point))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nowhere_in_a_ball_is_an_ellipsoid_nearer_or_further_than_it_says() {
        let shapes = [
            (0.4, 0.4, 0.4),
            (0.5, 0.01, 0.3),
            (0.02, 0.6, 0.03),
            (0.05, 0.2, 0.9),
        ];
        // Strewn evenly through a cube, by three irrational strides.
        let strewn = |k: usize| {
            Vector3::new(0.819_172_5, 0.671_043_6, 0.549_700_5)
                .map(|stride: f32| 2.0 * (k as f32 * stride).fract() - 1.0)
        };
        for radii in shapes {
            let ellipsoid = Ellipsoid::new(radii, (0.1, -0.2, 0.05))
                .yawed(0.7)
                .pitched(0.4);
            for at in 0..200 {
                let radius = [0.0, 0.01, 0.1, 0.5][at % 4];
                // Every fifth about the middle, where the distance turns over.
                let off = if at % 5 == 0 { 0.0 } else { 1.0 };
                let centre = ellipsoid.centre + off * strewn(at);
                let (low, high) = ellipsoid.distances_outside(centre, radius);
                for k in 1..100 {
                    // Half of them out on the ball itself.
                    let out = if k % 2 == 0 { 1.0 } else { 0.5 };
                    let point = centre + strewn(k).normalize() * (radius * out);
                    let d = ellipsoid.distance_outside(point);
                    let rounding = 1.0e-5 * (1.0 + d.abs());
                    assert!(
                        low - rounding <= d && d <= high + rounding,
                        "{d} at {point:?}, not from {low} to {high}: {radii:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_distances_to_a_sphere_are_little_further_apart_than_the_ball_is_wide() {
        let sphere = Ellipsoid::ball(0.4, Vector3::zeros());
        let (low, high) = sphere.distances_outside(Vector3::new(1.0, 0.0, 0.0), 0.1);
        assert!((low - 0.5).abs() < 1.0e-5, "{low}");
        assert!((0.7..0.72).contains(&high), "{high}");
    }
}
