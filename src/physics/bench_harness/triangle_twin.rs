//! Triangles to be met two ways: as a body's triangle surface, and as the
//! static geometry that stands for reference.

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};

use crate::collision::convex_hull::cube_hull;
use crate::collision::{MeshPatch, SurfaceId, TriangleSurface, AABB};
use crate::physics::{
    ColliderDesc, ColliderHandle, PhysicsWorld, RigidBodyDesc, RigidBodyHandle, StaticGeometry,
};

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
            // At a pole every corner is the same one.
            let round = if theta.sin() < 1e-6 { 0.0 } else { theta.sin() };
            for j in 0..=segments {
                let phi = std::f32::consts::TAU * j as f32 / segments as f32;
                let direction = Vector3::new(round * phi.cos(), theta.cos(), round * phi.sin());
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

/// The bumpy blob as the triangle surface of a body in `world`, `desc` placed
/// where [`placed`] says, and the same triangles as static geometry.
pub fn blob_and_twin(
    world: &mut PhysicsWorld,
    desc: RigidBodyDesc,
) -> (RigidBodyHandle, ColliderHandle, AsTerrain) {
    let (blob, pose) = (bumpy_blob(), placed());
    let body = world.create_body(
        desc.position(Point3::from(pose.translation.vector))
            .rotation(pose.rotation),
    );
    let hull = cube_hull(Vector3::new(4.0, 1.0, 4.0));
    let collider = world
        .attach_collider(
            body,
            ColliderDesc::surface(Arc::new(blob.surface()), Arc::new(hull), 2500.0),
        )
        .expect("the body exists");
    let twin = AsTerrain {
        surface: blob.surface(),
        pose,
    };
    (body, collider, twin)
}

/// `count` straight paths round the placed blob, as starts and travels: from
/// well outside it, from just off it, and from inside.
pub fn paths_round_the_blob(count: usize) -> Vec<(Point3<f32>, Vector3<f32>)> {
    let mut rng = StdRng::seed_from_u64(11);
    let mut within = |x: f32, y: f32| {
        Point3::new(
            rng.gen_range(-x..x),
            rng.gen_range(-y..y),
            rng.gen_range(-x..x),
        )
    };
    (0..count)
        .map(|_| {
            let (from, to) = (within(5.0, 2.0), within(5.0, 2.0));
            (placed() * from, placed() * (to - from))
        })
        .collect()
}
