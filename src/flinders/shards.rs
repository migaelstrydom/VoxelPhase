//! What a flinder breaks into where it lands: a few small flinders of its own
//! material, kicked out along the ground, which end on their next touch.

use std::f32::consts::PI;
use std::sync::Arc;

use nalgebra::{Point3, Vector3};
use rand::Rng;

use super::flight::{surface_area, Flight};
use crate::model::Model;

/// One shard, ready to fly: what it is drawn with and what it weighs.
#[derive(Clone)]
pub struct Shard {
    /// Drawn with the terrain's surface, around its centroid.
    pub model: Arc<Model>,
    /// Its mesh's vertices about its centroid, for how far it reaches.
    pub points: Vec<Vector3<f32>>,
    /// Its mesh's surface area, m², for its drag.
    pub surface: f32,
    /// kg.
    pub mass: f32,
    /// How far it reaches from its centroid, m.
    pub reach: f32,
}

/// How shards leave where their flinder landed.
#[derive(Debug, Clone, Copy)]
pub struct Scatter {
    /// Share of the flinder's own speed along the ground a shard keeps.
    pub carried: f32,
    /// Bounds on how fast a shard is kicked out across the ground, m/s.
    pub min_across: f32,
    pub max_across: f32,
    /// Bounds on how fast a shard is kicked up, m/s.
    pub min_up: f32,
    pub max_up: f32,
    /// Bounds on how fast a shard tumbles, rad/s.
    pub min_spin: f32,
    pub max_spin: f32,
}

impl Default for Scatter {
    fn default() -> Self {
        Self {
            carried: 0.25,
            min_across: 1.5,
            max_across: 3.0,
            min_up: 1.0,
            max_up: 2.5,
            min_spin: 5.0,
            max_spin: 15.0,
        }
    }
}

/// The shards a flinder breaks into.
#[derive(Debug, Clone)]
pub struct Shards {
    pub pieces: Vec<Shard>,
}

impl Shards {
    /// Each shard's flight from a flinder that struck at `at` moving at
    /// `incoming`: kicked out round the point, each in its own direction,
    /// up off the ground it struck.
    pub fn scatter(
        self,
        at: Point3<f32>,
        incoming: Vector3<f32>,
        scatter: &Scatter,
        rng: &mut impl Rng,
    ) -> Vec<(Flight, Arc<Model>)> {
        let carried = Vector3::new(incoming.x, 0.0, incoming.z) * scatter.carried;
        let count = self.pieces.len().max(1) as f32;
        let turn = rng.gen_range(0.0..2.0 * PI);
        self.pieces
            .into_iter()
            .enumerate()
            .map(|(k, shard)| {
                // Spread evenly round, give or take, so no two leave together.
                let bearing = turn + 2.0 * PI * (k as f32 + rng.gen_range(-0.3..0.3)) / count;
                let across = Vector3::new(bearing.cos(), 0.0, bearing.sin())
                    * rng.gen_range(scatter.min_across..scatter.max_across);
                let up = Vector3::y() * rng.gen_range(scatter.min_up..scatter.max_up);
                let spin = Vector3::new(
                    rng.gen_range(-1.0..1.0),
                    rng.gen_range(-1.0..1.0),
                    rng.gen_range(-1.0..1.0),
                )
                .try_normalize(1e-3)
                .unwrap_or(Vector3::x())
                    * rng.gen_range(scatter.min_spin..scatter.max_spin);
                // Clear of the ground it struck, so its first ray is not
                // already in it.
                let start = at + Vector3::y() * shard.reach;
                let flight = Flight::new(start, carried + across + up, spin, shard.points)
                    .with_drag(shard.surface, shard.mass);
                (flight, shard.model)
            })
            .collect()
    }
}

impl std::fmt::Debug for Shard {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Shard")
            .field("vertices", &self.points.len())
            .field("mass", &self.mass)
            .field("reach", &self.reach)
            .finish_non_exhaustive()
    }
}

impl Shard {
    /// A shard whose mesh, about its centroid, is `vertices` and `indices`,
    /// weighing `mass`.
    pub fn new(model: Arc<Model>, points: Vec<Vector3<f32>>, indices: &[u32], mass: f32) -> Self {
        let reach = points.iter().map(|p| p.norm()).fold(0.0, f32::max);
        Self {
            surface: surface_area(&points, indices),
            model,
            points,
            mass,
            reach,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Mesh;
    use crate::model::{MeshPrimitive, ModelPart};
    use crate::rendering::material::MaterialId;
    use crate::rendering::vertex::Vertex;
    use rand::rngs::StdRng;
    use rand::SeedableRng;

    fn tetrahedron() -> Shard {
        let points = vec![
            Vector3::new(0.05, 0.05, 0.05),
            Vector3::new(-0.05, -0.05, 0.05),
            Vector3::new(-0.05, 0.05, -0.05),
            Vector3::new(0.05, -0.05, -0.05),
        ];
        let indices = vec![0, 1, 2, 0, 3, 1, 0, 2, 3, 1, 3, 2];
        let model = Arc::new(Model::single_level(vec![ModelPart::new(vec![
            MeshPrimitive::new(
                Mesh::new(
                    points
                        .iter()
                        .map(|&pos| Vertex {
                            pos,
                            color: nalgebra::Vector4::repeat(1.0),
                            tex_coords: nalgebra::Vector2::zeros(),
                            normal: pos.normalize(),
                            ao: 1.0,
                        })
                        .collect(),
                    indices.clone(),
                ),
                MaterialId(0),
            ),
        ])]));
        Shard::new(model, points, &indices, 0.5)
    }

    #[test]
    fn shards_leave_upwards_in_different_directions() {
        let shards = Shards {
            pieces: vec![tetrahedron(), tetrahedron(), tetrahedron(), tetrahedron()],
        };
        let mut rng = StdRng::seed_from_u64(3);
        let flights = shards.scatter(
            Point3::origin(),
            Vector3::new(6.0, -8.0, 0.0),
            &Scatter::default(),
            &mut rng,
        );
        assert_eq!(flights.len(), 4);
        let mut across = Vector3::zeros();
        for (flight, _) in &flights {
            assert!(flight.velocity.y > 0.0, "kicked down {:?}", flight.velocity);
            assert!(flight.position.y > 0.0, "starts in the ground");
            across += flight.velocity.xz().push(0.0).normalize();
        }
        // Spread round the point: their directions mostly cancel, but for
        // the quarter of the flinder's own speed they carry on with.
        assert!(across.magnitude() < 2.5, "all one way: {across:?}");
    }
}
