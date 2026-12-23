use generational_arena::Arena;
use nalgebra::Vector3;

use crate::physics::body::RigidBody;
use crate::physics::constraint::types::Constraint;
use crate::physics::pipeline::pair::SolverManifold;

use super::super::conditioning::{ManifoldConditioner, ManifoldConditions};
use super::contact_graph::ContactGraph;
use super::statics_gate::StaticsGate;
use super::warm_start_remap::WarmStartRemap;

/// Configuration for shock propagation.
#[derive(Debug, Clone, Copy)]
pub struct ShockPropagationConfig {
    /// Decay factor controlling how much lower bodies are stabilised.
    /// 0.0 = full propagation (lower body immovable during upper solve).
    /// 1.0 = disabled (no mass scaling).
    pub shock_alpha: f32,
    /// Contacts with `|dot(normal, gravity_dir)| < horizontal_threshold` are
    /// considered horizontal: they do not order the graph, and their warm
    /// starts are not remapped. Whether a pair is scaled is the statics
    /// gate's to decide, whatever its normal.
    pub horizontal_threshold: f32,
}

impl Default for ShockPropagationConfig {
    fn default() -> Self {
        Self {
            shock_alpha: 0.3,
            horizontal_threshold: 0.7,
        }
    }
}

/// Shock propagation conditioner: orders manifolds top-down, scales lower
/// bodies heavier where the scaling stays a contact solution, and carries
/// warm starts over to the frame's scales.
///
/// Owns its components, whose internal allocations persist across frames.
pub struct ShockPropagationConditioner {
    config: ShockPropagationConfig,
    graph: ContactGraph,
    gate: StaticsGate,
    remap: WarmStartRemap,
}

impl ShockPropagationConditioner {
    pub fn new(config: ShockPropagationConfig) -> Self {
        Self {
            config,
            graph: ContactGraph::new(),
            gate: StaticsGate::default(),
            remap: WarmStartRemap::default(),
        }
    }
}

impl Default for ShockPropagationConditioner {
    fn default() -> Self {
        Self::new(ShockPropagationConfig::default())
    }
}

impl ManifoldConditioner for ShockPropagationConditioner {
    fn condition(
        &mut self,
        bodies: &Arena<RigidBody>,
        constraints: &Arena<Constraint>,
        manifolds: &mut [SolverManifold],
        gravity: Vector3<f32>,
        dt: f32,
        conditions: &mut ManifoldConditions,
    ) {
        let gravity_dir = gravity
            .try_normalize(1e-6)
            .unwrap_or_else(|| Vector3::new(0.0, -1.0, 0.0));
        self.graph.rebuild(
            bodies,
            constraints,
            manifolds,
            gravity_dir,
            self.config.horizontal_threshold,
        );
        self.graph
            .sort_manifolds(manifolds, self.config.shock_alpha, conditions);
        self.gate
            .apply(bodies, manifolds, &self.graph, gravity, dt, conditions);
        self.remap.apply(
            bodies,
            manifolds,
            &self.graph,
            conditions,
            -gravity_dir,
            self.config.horizontal_threshold,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::contact::FeatureId;
    use crate::physics::body::RigidBodyDesc;
    use crate::physics::collider::HARD_GIVE;
    use crate::physics::drive::plan::TractionRow;
    use crate::physics::handle::RigidBodyHandle;
    use crate::physics::pipeline::pair::{PairHeader, SolverContact};
    use nalgebra::{Matrix3, Point3};

    const DT: f32 = 1.0 / 240.0;
    const GRAVITY: f32 = -9.81;
    const HIGH: usize = 4;

    /// A corner of a cube, holding `impulse` up.
    fn corner(x: f32, y: f32, z: f32, impulse: f32) -> SolverContact {
        SolverContact {
            point: Point3::new(x, y, z),
            normal: Vector3::y(),
            depth: 0.0,
            raw_normal: Vector3::y(),
            raw_depth: 0.0,
            gap: 0.0,
            closing_allowance: 0.0,
            approach_speed: 0.0,
            feature_id: FeatureId(0),
            warm_normal_impulse: impulse,
            warm_friction_impulse_ws: Vector3::zeros(),
            accumulated_normal_impulse: 0.0,
            accumulated_friction_impulse_ws: Vector3::zeros(),
            accumulated_torsional_impulse: 0.0,
            tangential_scale: 1.0,
            traction: TractionRow::default(),
        }
    }

    /// How many joints of a tower of metre cubes at rest are scaled, its top
    /// cube asleep or awake.
    fn scaled_joints(top_sleeps: bool) -> usize {
        let mut bodies = Arena::new();
        let tower: Vec<_> = (0..HIGH)
            .map(|k| {
                let at = Point3::new(0.0, k as f32 + 0.5, 0.0);
                let mut body = RigidBody::new(RigidBodyDesc::dynamic().position(at));
                body.set_mass_properties(1.0, Matrix3::identity());
                body.set_solved_as_ground(top_sleeps && k == HIGH - 1);
                RigidBodyHandle(bodies.insert(body))
            })
            .collect();
        let mut manifolds: Vec<_> = (0..HIGH)
            .map(|k| {
                let load = (HIGH - k) as f32 * -GRAVITY * DT;
                SolverManifold {
                    header: PairHeader {
                        body_a: (k > 0).then(|| tower[k - 1]),
                        body_b: tower[k],
                        collider_a: None,
                        collider_b: None,
                        restitution: 0.0,
                        friction: 0.5,
                        give: HARD_GIVE,
                    },
                    contacts: [(-0.5, -0.5), (-0.5, 0.5), (0.5, -0.5), (0.5, 0.5)]
                        .map(|(x, z)| corner(x, k as f32, z, load / 4.0))
                        .into_iter()
                        .collect(),
                }
            })
            .collect();
        let mut conditions = ManifoldConditions::new();
        ShockPropagationConditioner::default().condition(
            &bodies,
            &Arena::new(),
            &mut manifolds,
            Vector3::new(0.0, GRAVITY, 0.0),
            DT,
            &mut conditions,
        );
        (0..HIGH)
            .filter(|&k| conditions.shock_scales_for(k) != (1.0, 1.0))
            .count()
    }

    /// The top cube's weight is there to be carried, so every joint between
    /// cubes is scaled.
    #[test]
    fn a_tower_at_rest_is_scaled() {
        assert_eq!(scaled_joints(false), HIGH - 1);
    }

    /// Asleep, the top cube is no weight but a lid: the cubes between it and
    /// the ground are in a vice, which scaling would tighten.
    #[test]
    fn a_tower_under_a_sleeper_is_not_scaled() {
        assert_eq!(scaled_joints(true), 0);
    }
}
