//! The grenades a character carries, drawn on a belt round their waist.
//!
//! ```text
//!          front
//!       ╭───body───╮      the strap: slack round the waist, close in front
//!       0          4      the places: a row across the back, filled from the
//!         1   2   3       left, so it ends where the next grenade is taken
//!                         or comes back
//! ```
//!
//! The belt is a posed model on the character's own entity: a part for each
//! place, then the strap. An empty place is drawn at no size, and a grenade
//! that comes back grows into its place.

use std::f32::consts::TAU;
use std::sync::Arc;

use nalgebra::{Isometry3, UnitQuaternion, Vector3};
use specs::{Entities, Join, Read, ReadExpect, ReadStorage, System, WriteStorage};

use super::belt::GrenadeBelt;
use super::config::GrenadeConfig;
use super::model::{belt_grenade_part, GrenadeMaterials};
use super::systems::GrenadeModelResource;
use crate::animation::CharacterAnimator;
use crate::components::{PoseFrame, PosedModel, Position};
use crate::model::{MeshPrimitive, Model, ModelPart, Transform};
use crate::rendering::material::MaterialId;
use crate::rendering::Colour;
use crate::shape::{Shape, Sweep};
use crate::time::Time;

/// Radius of a grenade on the belt, m: far smaller than one in flight, so that
/// five fit across a back.
const GRENADE_RADIUS: f32 = 0.032;

/// How far apart across the back two neighbouring grenades are, m. Five in a
/// row stay clear of the elbows as the arms swing.
const PLACE_SPACING: f32 = 0.062;

/// How much further round each grenade faces than the last, radians.
const PLACE_TURN: f32 = 0.35;

/// How far up the spine from the pelvis the belt is, m: over the hips and what
/// the thighs do below them, and under the elbows.
const BELT_HEIGHT: f32 = 0.055;

/// The strap's half-width from side to side and from front to back, m, and how
/// far behind the spine its middle is.
const STRAP_HALF_WIDTH: f32 = 0.125;
const STRAP_HALF_DEPTH: f32 = 0.065;
const STRAP_SET_BACK: f32 = 0.01;

/// Radius of the strap itself, m.
const STRAP_RADIUS: f32 = 0.011;

/// The strap's colour: dark leather.
const LEATHER: Colour = Colour::rgb(0.10, 0.05, 0.03);

/// Points the strap is swept through.
const STRAP_POINTS: usize = 24;

/// Seconds a grenade that comes back takes to grow into its place.
const GROW_SECONDS: f32 = 0.4;

/// Materials of a belt.
pub struct BeltMaterials {
    /// The grenades', as they are in flight.
    pub grenade: GrenadeMaterials,
    /// The strap's.
    pub strap: MaterialId,
}

/// Build the model of a belt with `places` for grenades: a part for each, about
/// its own centre, then the strap, in the waist's frame.
pub fn build_belt_model(places: u32, materials: &BeltMaterials) -> Model {
    let grenade = || belt_grenade_part(GRENADE_RADIUS, &materials.grenade);
    let strap = ModelPart::new(vec![MeshPrimitive::new(strap().mesh(), materials.strap)]);
    Model::single_level((0..places).map(|_| grenade()).chain([strap]).collect())
}

/// The strap, in the waist's frame.
fn strap() -> Sweep {
    let point = |index: usize| {
        let across = STRAP_HALF_WIDTH * (index as f32 / STRAP_POINTS as f32 * TAU).sin();
        let ahead = STRAP_HALF_DEPTH * (index as f32 / STRAP_POINTS as f32 * TAU).cos();
        let at = Vector3::new(across, BELT_HEIGHT, ahead - STRAP_SET_BACK);
        (at, STRAP_RADIUS)
    };
    Sweep::closed((0..STRAP_POINTS).map(point).collect())
        .colour(LEATHER)
        .sides(8)
        .rings(2)
}

/// Where place `index` of `places` is in the waist's frame (+Y up the spine,
/// +Z to the front, +X to the left): against the outside of the strap's back.
/// Each is turned to show its crack to whoever is behind.
fn place(index: usize, places: usize) -> Isometry3<f32> {
    let from_middle = index as f32 - (places as f32 - 1.0) / 2.0;
    let (half_width, half_depth) = (
        STRAP_HALF_WIDTH + GRENADE_RADIUS,
        STRAP_HALF_DEPTH + GRENADE_RADIUS,
    );
    let across = (-from_middle * PLACE_SPACING / half_width).clamp(-1.0, 1.0);
    let behind = half_depth * (1.0 - across * across).sqrt();
    let at = Vector3::new(across * half_width, BELT_HEIGHT, -behind - STRAP_SET_BACK);
    let outward = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), from_middle * PLACE_TURN);
    Isometry3::from_parts(at.into(), outward)
}

/// The size a place is drawn at a frame after it was drawn at `size`, as a
/// fraction of a grenade's.
fn next_size(size: f32, filled: bool, dt: f32) -> f32 {
    if filled {
        (size + dt / GROW_SECONDS).min(1.0)
    } else {
        0.0
    }
}

/// Pose a belt's parts (`build_belt_model`'s: a grenade for each place, then the
/// strap) at `waist`, `dt` after they were last posed, with `count` grenades on
/// it.
fn pose_belt(poses: &mut [Transform], count: usize, waist: &Isometry3<f32>, dt: f32) {
    let pose_at = |at: Isometry3<f32>, size: f32| Transform {
        translation: at.translation.vector,
        rotation: at.rotation,
        scale: Vector3::repeat(size),
    };
    let Some((strap, grenades)) = poses.split_last_mut() else {
        return;
    };
    *strap = pose_at(*waist, 1.0);
    let places = grenades.len();
    for (index, pose) in grenades.iter_mut().enumerate() {
        let size = next_size(pose.scale.x, index < count, dt);
        *pose = pose_at(waist * place(index, places), size);
    }
}

/// Draws each character's belt as it is this frame, at the waist the animator
/// drew. Runs after character animation, and puts the model on a character the
/// first time it sees their belt.
pub struct GrenadeBeltDrawSystem;

impl<'a> System<'a> for GrenadeBeltDrawSystem {
    type SystemData = (
        Entities<'a>,
        ReadExpect<'a, GrenadeConfig>,
        ReadExpect<'a, Time>,
        Read<'a, GrenadeModelResource>,
        ReadStorage<'a, GrenadeBelt>,
        ReadStorage<'a, CharacterAnimator>,
        ReadStorage<'a, Position>,
        WriteStorage<'a, PosedModel>,
    );

    fn run(
        &mut self,
        (entities, config, time, models, belts, animators, positions, mut posed): Self::SystemData,
    ) {
        let Some(model) = &models.belt else {
            return;
        };
        for (entity, belt, animator, position) in (&entities, &belts, &animators, &positions).join()
        {
            let Ok(entry) = posed.entry(entity) else {
                continue;
            };
            let drawn = entry
                .or_insert_with(|| PosedModel::at_rest(Arc::clone(model), PoseFrame::Position));
            let mut waist = animator.waist();
            waist.translation.vector -= position.0;
            let count = belt.count(&config) as usize;
            pose_belt(&mut drawn.poses, count, &waist, time.delta_seconds());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The most places the row has room for, as `GrenadeConfig::belt_size` says.
    const MOST_PLACES: usize = 7;

    #[test]
    fn the_places_go_across_the_back_from_left_to_right_without_overlapping() {
        assert!(GrenadeConfig::default().belt_size as usize <= MOST_PLACES);
        for places in 1..=MOST_PLACES {
            let at: Vec<Vector3<f32>> = (0..places)
                .map(|index| place(index, places).translation.vector)
                .collect();
            for (a, b) in at.iter().zip(&at[1..]) {
                assert!(b.x < a.x, "left to right: {a} then {b}");
                let gap = (b - a).norm() - 2.0 * GRENADE_RADIUS;
                assert!(gap > -0.1 * GRENADE_RADIUS, "{a} and {b} of {places}");
            }
            assert!(at.iter().all(|p| p.z < 0.0), "behind the body: {at:?}");
            assert!((at[0].x + at[places - 1].x).abs() < 1e-5, "centred");
        }
    }

    /// Two grenades of five are drawn in the first two places, at the waist,
    /// and the strap whatever is on it.
    #[test]
    fn the_first_places_are_drawn_full_and_the_rest_empty() {
        let waist = Isometry3::translation(1.0, 2.0, 3.0);
        let mut poses = vec![Transform::default(); 6];
        pose_belt(&mut poses, 2, &waist, 0.01);
        let sizes: Vec<f32> = poses.iter().map(|pose| pose.scale.x).collect();
        assert_eq!(sizes, [1.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
        let first = (waist * place(0, 5)).translation.vector;
        assert!((poses[0].translation - first).norm() < 1e-6);
        assert!((poses[5].translation - waist.translation.vector).norm() < 1e-6);
    }

    #[test]
    fn a_grenade_goes_at_once_and_grows_back() {
        assert_eq!(next_size(1.0, false, 0.01), 0.0);
        let half = next_size(0.0, true, 0.5 * GROW_SECONDS);
        assert!((half - 0.5).abs() < 1e-5);
        assert_eq!(next_size(half, true, GROW_SECONDS), 1.0);
    }
}
