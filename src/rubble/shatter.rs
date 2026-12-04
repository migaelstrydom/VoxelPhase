//! The shards a piece of rubble breaks into where it lands: a few low-poly
//! lumps of its own material, drawn as the terrain draws it, so that under
//! any light they look like the rock they came from, which unlit dust
//! cannot.

use std::f32::consts::PI;
use std::sync::Arc;

use nalgebra::{Unit, UnitQuaternion, Vector3, Vector4};
use rand::Rng;

use crate::flinders::{Shard, Shards};
use crate::model::{Mesh, MeshPrimitive, Model, ModelPart};
use crate::rendering::material::MaterialId;
use crate::rendering::vertex::{surface_character, Vertex};
use crate::terrain::VoxelMaterial;

/// The six corners of an octahedron by axis, and its eight faces as corner
/// triples, wound outward.
const FACES: [[usize; 3]; 8] = [
    [0, 2, 4],
    [2, 1, 4],
    [1, 3, 4],
    [3, 0, 4],
    [2, 0, 5],
    [1, 2, 5],
    [3, 1, 5],
    [0, 3, 5],
];

/// How a piece of rubble breaks where it lands.
#[derive(Debug, Clone, Copy)]
pub struct Shatter {
    /// The least a piece must reach from its centroid to break into shards,
    /// m. A smaller one crumbles to dust, as it always did.
    pub min_reach: f32,
    /// Shards from a piece reaching [`Shatter::min_reach`], and one more for
    /// every `reach_per_shard` metres it reaches further, up to `max_shards`.
    pub min_shards: usize,
    pub max_shards: usize,
    pub reach_per_shard: f32,
    /// Bounds on a shard's size, as a share of the piece's reach.
    pub min_share: f32,
    pub max_share: f32,
}

impl Default for Shatter {
    fn default() -> Self {
        Self {
            min_reach: 0.05,
            min_shards: 3,
            max_shards: 5,
            reach_per_shard: 0.08,
            min_share: 0.3,
            max_share: 0.5,
        }
    }
}

impl Shatter {
    /// What a piece of `material` reaching `reach` from its centroid breaks
    /// into, or `None` if it is too small to.
    pub fn shards(
        &self,
        material: VoxelMaterial,
        reach: f32,
        rng: &mut impl Rng,
    ) -> Option<Shards> {
        if reach < self.min_reach {
            return None;
        }
        let count = (self.min_shards + ((reach - self.min_reach) / self.reach_per_shard) as usize)
            .min(self.max_shards);
        let pieces = (0..count)
            .map(|_| {
                let size = reach * rng.gen_range(self.min_share..self.max_share);
                shard(material, size, rng)
            })
            .collect();
        Some(Shards { pieces })
    }
}

/// An irregular octahedron of `material` reaching about `size`: eight flat
/// faces, a corner on each axis at its own distance, each pushed off its axis
/// a little.
fn shard(material: VoxelMaterial, size: f32, rng: &mut impl Rng) -> Shard {
    let half = [
        size * rng.gen_range(0.6..1.0),
        size * rng.gen_range(0.6..1.0),
        size * rng.gen_range(0.3..0.6),
    ];
    let mut corners = [Vector3::zeros(); 6];
    for (k, corner) in corners.iter_mut().enumerate() {
        let axis = k / 2;
        let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
        let mut c = Vector3::zeros();
        c[axis] = sign * half[axis];
        for other in (0..3).filter(|&a| a != axis) {
            c[other] = rng.gen_range(-0.25..0.25) * size;
        }
        *corner = c;
    }
    let turn = UnitQuaternion::from_axis_angle(
        &Unit::new_normalize(Vector3::new(
            rng.gen_range(-1.0..1.0),
            rng.gen_range(-1.0..1.0),
            rng.gen_range(-1.0f32..1.0) + 1e-3,
        )),
        rng.gen_range(0.0..2.0 * PI),
    );
    let centroid = corners.iter().sum::<Vector3<f32>>() / 6.0;
    let corners = corners.map(|c| turn * (c - centroid));

    let [r, g, b, a] = material.color();
    let character = surface_character(material.hardness(), 0.0);
    let mut vertices = Vec::with_capacity(FACES.len() * 3);
    for face in FACES {
        let [p, q, s] = face.map(|k| corners[k]);
        let normal = (q - p)
            .cross(&(s - p))
            .try_normalize(1e-12)
            .unwrap_or(p.normalize());
        // Outward: away from the centroid, which is inside.
        let normal = if normal.dot(&(p + q + s)) < 0.0 {
            -normal
        } else {
            normal
        };
        for pos in [p, q, s] {
            vertices.push(Vertex {
                pos,
                color: Vector4::new(r, g, b, a),
                tex_coords: character,
                normal,
                ao: 1.0,
            });
        }
    }
    let indices: Vec<u32> = (0..vertices.len() as u32).collect();
    let points: Vec<Vector3<f32>> = vertices.iter().map(|v| v.pos).collect();
    let volume = 4.0 / 3.0 * half[0] * half[1] * half[2];
    // The material is not read: a terrain mesh is drawn with the terrain's
    // surface.
    let model = Arc::new(Model::flat(vec![ModelPart::new(vec![MeshPrimitive::new(
        Mesh::new(vertices, indices.clone()),
        MaterialId(0),
    )])]));
    Shard::new(model, points, &indices, volume * material.mass_density())
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::rngs::StdRng;
    use rand::SeedableRng;

    #[test]
    fn a_shard_is_eight_triangles() {
        let mut rng = StdRng::seed_from_u64(7);
        let shards = Shatter::default()
            .shards(VoxelMaterial::Limestone, 0.2, &mut rng)
            .expect("big enough to shatter");
        assert!((3..=5).contains(&shards.pieces.len()));
        for piece in &shards.pieces {
            assert_eq!(piece.points.len(), 24, "eight flat-shaded triangles");
            assert!(piece.reach < 0.2 * 0.5 * 1.2 && piece.reach > 0.0);
            assert!(piece.mass > 0.0 && piece.surface > 0.0);
        }
    }

    #[test]
    fn a_chip_crumbles_instead() {
        let mut rng = StdRng::seed_from_u64(7);
        assert!(Shatter::default()
            .shards(VoxelMaterial::Rock, 0.03, &mut rng)
            .is_none());
    }

    #[test]
    fn a_big_piece_breaks_into_more() {
        let mut rng = StdRng::seed_from_u64(7);
        let mut count = |reach| {
            Shatter::default()
                .shards(VoxelMaterial::Rock, reach, &mut rng)
                .map_or(0, |s| s.pieces.len())
        };
        assert_eq!(count(0.06), 3);
        assert_eq!(count(0.45), 5);
    }
}
