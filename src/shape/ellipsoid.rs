//! Ellipsoids: the geometry of a rounded piece (and of clay's lumps), and
//! the [`Ovoid`], an ellipsoid as a shape, coloured and bent by warps: a
//! fish's body, fins and eyes; a turtle's shell; a fruit, its stem and its
//! leaf.

use std::f32::consts::PI;

use nalgebra::{UnitQuaternion, Vector3};

use super::measure::measured_deviation;
use super::meshing::{facet_sag, Divisions, Shape};
use super::warp::{warp_point, Warp};
use crate::geometry::{generate_sphere_indices, generate_sphere_vertices};
use crate::model::{Detail, Mesh, MeshPrimitive};
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;

/// Segments round a part per metre of its longest semi-axis, and the
/// fewest and most any part gets: enough for a smooth silhouette at the size
/// these things are seen at, and on a big part enough vertices to carry
/// the warps and the paint baked into them ([`super::paint`]).
const SEGMENTS_PER_METRE: f32 = 80.0;
const MIN_SEGMENTS: u32 = 16;
const MAX_SEGMENTS: u32 = 64;
/// The fewest segments round any part at its coarsest.
const LEAST_SEGMENTS: u32 = 8;
/// Where to start looking for how far a warped part strays, as a multiple
/// of its facets' sag on the ellipsoid: only a first guess, since a warp's
/// lobes against a coarser grid stray by however much they do, which is
/// measured.
const WARP_STRETCH: f32 = 2.0;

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

    /// The part as a mesh in `colour` and `material`, at its finest. The
    /// colour is the vertices' — a material's own colour is not applied — so
    /// one material per finish serves every part. Its shape is baked into
    /// the vertices, normals included (by the inverse scale), so a part
    /// drawn without a transform of its own still shades as the ellipsoid
    /// it is.
    pub fn primitive(&self, colour: Colour, material: MaterialId) -> MeshPrimitive {
        MeshPrimitive::new(
            self.tessellated(self.sides().at(Detail::FINEST), colour),
            material,
        )
    }

    /// Segments round it: by its size at the finest.
    fn sides(&self) -> Divisions {
        let finest = ((self.radii.max() * SEGMENTS_PER_METRE).round() as u32)
            .clamp(MIN_SEGMENTS, MAX_SEGMENTS);
        Divisions::new(finest, LEAST_SEGMENTS)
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

    /// How far a facet of its mesh at `detail` sags inside its surface.
    fn sag(&self, detail: Detail) -> f32 {
        let segments = self.sides().at(detail);
        let rings = Self::rings(segments);
        facet_sag(
            self.radii.max(),
            PI / segments as f32,
            PI / (2 * rings) as f32,
        )
    }
}

/// An ellipsoid as a shape: in a colour, and bent off the ellipsoid by
/// warps, in order.
#[derive(Clone, Debug)]
pub struct Ovoid {
    ellipsoid: Ellipsoid,
    warps: Vec<Warp>,
    colour: Colour,
}

impl Ovoid {
    /// `ellipsoid` in `colour`, unwarped.
    pub fn new(ellipsoid: Ellipsoid, colour: Colour) -> Self {
        Self {
            ellipsoid,
            warps: Vec::new(),
            colour,
        }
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
    fn mesh(&self, detail: Detail) -> Mesh {
        let segments = self.ellipsoid.sides().at(detail);
        let mut mesh = self.ellipsoid.tessellated(segments, self.colour);
        if self.warps.is_empty() {
            return mesh;
        }
        for vertex in &mut mesh.vertices {
            vertex.pos = self.warp(vertex.pos, vertex.normal);
        }
        mesh.rebuild_normals();
        mesh
    }

    fn deviation(&self, detail: Detail) -> f32 {
        if detail == Detail::FINEST {
            return 0.0;
        }
        let sag = self.ellipsoid.sag(detail);
        if self.warps.is_empty() {
            sag
        } else {
            measured_deviation(
                &self.mesh(detail),
                &self.mesh(Detail::FINEST),
                sag * WARP_STRETCH,
            )
        }
    }

    fn coarsest(&self) -> Detail {
        self.ellipsoid.sides().coarsest()
    }

    /// The ellipsoid's, unwarped: close enough near its surface for shade.
    fn distance_outside(&self, point: Vector3<f32>) -> Option<f32> {
        Some(self.ellipsoid.distance_outside(point))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shape::measure::assert_honest;

    #[test]
    fn a_ball_is_honest_about_its_levels() {
        assert_honest(&Ovoid::new(
            Ellipsoid::ball(0.4, Vector3::zeros()),
            Colour::WHITE,
        ));
    }

    #[test]
    fn a_turned_flattened_egg_is_honest_about_its_levels() {
        let egg = Ellipsoid::new((0.3, 0.12, 0.5), (0.1, 0.2, 0.0))
            .yawed(0.4)
            .pitched(0.3);
        assert_honest(&Ovoid::new(egg, Colour::WHITE));
    }

    #[test]
    fn a_bent_tapered_horn_is_honest_about_its_levels() {
        let horn = Ovoid::new(
            Ellipsoid::new((0.05, 0.05, 0.3), (0.0, 0.0, 0.0)),
            Colour::WHITE,
        )
        .warped(Warp::Taper {
            along: Vector3::z(),
            tip: 0.2,
        })
        .warped(Warp::Bend {
            along: Vector3::z(),
            toward: Vector3::y(),
            amount: 0.1,
        });
        assert_honest(&horn);
    }

    #[test]
    fn a_scalloped_bulb_is_honest_about_its_levels() {
        let bulb = Ovoid::new(
            Ellipsoid::new((0.45, 0.414, 0.45), (0.0, 0.0, 0.0)),
            Colour::WHITE,
        )
        .warped(Warp::Scallop {
            lobes: 8,
            bulge: 0.06,
            lift: 0.0,
        });
        assert_honest(&bulb);
    }
}
