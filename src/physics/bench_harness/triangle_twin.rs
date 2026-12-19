//! Triangles to be met two ways: as a body's triangle surface, and as the
//! static geometry that stands for reference.

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};

use crate::collision::{MeshPatch, SurfaceId, TriangleSurface, AABB};
use crate::physics::StaticGeometry;

/// Vertices and outward-wound index triples.
pub struct Mesh {
    pub vertices: Vec<Point3<f32>>,
    pub indices: Vec<[u32; 3]>,
}

impl Mesh {
    /// A globe of `rings` × `segments` quads about the origin, wound
    /// outward, its radius along each direction `radius_at` that direction.
    pub fn globe(rings: u32, segments: u32, radius_at: impl Fn(Vector3<f32>) -> f32) -> Self {
        Self::globe_band(rings, segments, 0.0, std::f32::consts::PI, true, radius_at)
    }

    /// The band of a globe between polar angles `from` and `to` (0 at the
    /// top), wound outward, or inward when `outward` is false.
    pub fn globe_band(
        rings: u32,
        segments: u32,
        from: f32,
        to: f32,
        outward: bool,
        radius_at: impl Fn(Vector3<f32>) -> f32,
    ) -> Self {
        let mut vertices = Vec::new();
        for i in 0..=rings {
            let theta = from + (to - from) * i as f32 / rings as f32;
            for j in 0..=segments {
                let phi = std::f32::consts::TAU * j as f32 / segments as f32;
                let direction = Vector3::new(
                    theta.sin() * phi.cos(),
                    theta.cos(),
                    theta.sin() * phi.sin(),
                );
                vertices.push(Point3::from(direction * radius_at(direction)));
            }
        }
        let at = |i: u32, j: u32| i * (segments + 1) + j;
        let mut indices = Vec::new();
        for i in 0..rings {
            for j in 0..segments {
                let (a, b) = (at(i, j), at(i + 1, j));
                let (c, d) = (at(i + 1, j + 1), at(i, j + 1));
                if outward {
                    indices.extend([[a, d, c], [a, c, b]]);
                } else {
                    indices.extend([[a, b, c], [a, c, d]]);
                }
            }
        }
        Self { vertices, indices }
    }

    /// A bowl: the lower half of a sphere of `radius`, wound inward, its
    /// bottom at the origin.
    pub fn bowl(radius: f32) -> Self {
        let mut bowl = Self::globe_band(
            24,
            48,
            std::f32::consts::FRAC_PI_2,
            std::f32::consts::PI,
            false,
            |_| radius,
        );
        for v in &mut bowl.vertices {
            v.y += radius;
        }
        bowl
    }

    /// A flat square sheet `half` either side of the origin at y = 0, of
    /// `cells` × `cells` squares cut in two along a diagonal, facing up.
    pub fn sheet(half: f32, cells: u32) -> Self {
        let step = 2.0 * half / cells as f32;
        let mut vertices = Vec::new();
        for k in 0..=cells {
            for i in 0..=cells {
                vertices.push(Point3::new(
                    -half + step * i as f32,
                    0.0,
                    -half + step * k as f32,
                ));
            }
        }
        let at = |i: u32, k: u32| k * (cells + 1) + i;
        let mut indices = Vec::new();
        for k in 0..cells {
            for i in 0..cells {
                let (a, b) = (at(i, k), at(i + 1, k));
                let (c, d) = (at(i + 1, k + 1), at(i, k + 1));
                indices.extend([[a, c, b], [a, d, c]]);
            }
        }
        Self { vertices, indices }
    }

    pub fn surface(&self) -> TriangleSurface {
        TriangleSurface::new(&self.vertices, &self.indices, SurfaceId::UNSPECIFIED)
    }
}

/// A flattened, bumpy, closed blob: 4 m across and 1 m high either side of
/// its middle, with 3 cm bumps and a hollow 30 cm deep on top, its middle
/// flat.
pub fn bumpy_blob() -> Mesh {
    Mesh::globe(48, 96, |d| {
        let flat = Vector3::new(d.x / 4.0, d.y, d.z / 4.0).norm().recip();
        let out = flat * (d.x * d.x + d.z * d.z).sqrt();
        let hollow = 0.3 * d.y.max(0.0) * (-out * out / 2.0).exp();
        flat * (1.0 + 0.03 * (5.0 * d.x).sin() * (5.0 * d.z).sin()) - hollow
    })
}

/// Where the surface's body stands: off the origin and turned, so the
/// pose's carrying of its triangles into the world is in every test.
pub fn placed() -> Isometry3<f32> {
    Isometry3::from_parts(
        Translation3::new(5.0, 0.5, -3.0),
        UnitQuaternion::from_euler_angles(0.0, 0.7, 0.0),
    )
}

/// The same triangles served as terrain: the reference. Terrain with no
/// material of its own leaves a collider its own, which the surface's matches
/// (friction 0.6, the default restitution) so the two meet bodies alike.
pub struct AsTerrain {
    pub surface: TriangleSurface,
    pub pose: Isometry3<f32>,
}

impl StaticGeometry for AsTerrain {
    fn query_region(&self, aabb: &AABB) -> MeshPatch {
        self.surface.patch(aabb, &self.pose)
    }
}
