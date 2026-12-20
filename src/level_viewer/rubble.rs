//! The boulders a still's blasts cut loose, stepped for a while and drawn
//! where they have got to. Scree and dust are not drawn: they are gone in a
//! second.

use std::sync::Arc;

use nalgebra::{Matrix4, Point3, Vector3};

use crate::debug::DebugLines;
use crate::explosion::Explosion;
use crate::model::Model;
use crate::physics::{PhysicsWorld, SequentialStepper, Stepper};
use crate::rubble::{model_of, Cut, Plan, RubblePlanner};
use crate::terrain::{BlastConfig, TerrainWorld};

/// The game's physics substep, its cap a frame, and its frame.
const PHYSICS_DT: f32 = 1.0 / 240.0;
const MAX_SUBSTEPS: u32 = 12;
const FRAME: f32 = 1.0 / 60.0;

/// A boulder to draw.
pub(super) struct Lying {
    pub model: Arc<Model>,
    pub transform: Matrix4<f32>,
    pub anchor: Vector3<f32>,
}

/// Sets off `blasts` in `terrain` and steps the boulders they cut loose for
/// `seconds`, leaving the terrain remeshed.
pub(super) fn blasted(
    terrain: &mut TerrainWorld,
    blasts: &[Point3<f32>],
    seconds: f32,
) -> Vec<Lying> {
    let mut planner = RubblePlanner::default();
    let mut world = PhysicsWorld::default();
    let mut placed = Vec::new();
    let mut shoves = Vec::new();
    for &at in blasts {
        let blasted = terrain.detonate(at, &BlastConfig::default());
        let shove = Explosion::new(at).physics_impulse();
        shoves.push(shove);
        let cut = Cut {
            shove,
            fragments: blasted.fragments,
            excavation: blasted.excavation,
        };
        for piece in planner.plan(cut) {
            if let Plan::Boulder(boulder) = piece.plan {
                placed.push(boulder.place(&mut world));
            }
        }
    }
    terrain.update();
    let mut stepper = SequentialStepper::new(PHYSICS_DT, MAX_SUBSTEPS);
    let mut lines = DebugLines::default();
    for frame in 0..(seconds / FRAME).round() as usize {
        let given = if frame == 0 { &shoves[..] } else { &[] };
        stepper.step(&mut world, FRAME, &*terrain, given, &[], &mut lines);
        lines.clear();
    }
    placed
        .into_iter()
        .filter_map(|boulder| {
            let body = world.body(boulder.body)?;
            Some(Lying {
                transform: Matrix4::new_translation(&body.position().coords)
                    * body.rotation().to_homogeneous(),
                anchor: boulder.centre.coords,
                model: model_of(boulder.mesh),
            })
        })
        .collect()
}
