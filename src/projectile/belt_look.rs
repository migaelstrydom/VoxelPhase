//! The grenades a character carries, drawn on a belt round their waist.
//!
//! ```text
//!     0   2   ...        the places, seen from behind: by turns above and
//!   ════════════════     below the strap, and filled from the left, so they
//!       1   3            end where the next grenade is taken or comes back
//! ```
//!
//! The places share the room there is across the back: the more of them, the
//! smaller and closer their grenades, so a belt of any size fits. From the play
//! camera nine can still be counted; twelve run together into a band.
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

/// How far to either side the centres of the outermost grenades can be, as a
/// share of the half-width of the curve they lie on: any further, and the arms
/// strike them as they swing. It comes to 9 cm.
const ROOM: f32 = 0.877;

/// Radius of a grenade that has room to spare, m: far smaller than one in
/// flight.
const LARGEST_RADIUS: f32 = 0.032;

/// How far each place is across the back from the last, and how far those above
/// the strap are over those below it, in radii of a grenade: enough to see
/// each apart from its neighbours.
const PLACE_SPACING: f32 = 1.1;
const PLACE_RISE: f32 = 1.85;

/// How far round to its side a grenade at the edge of the room faces, radians.
const OUTERMOST_TURN: f32 = 0.6;

/// How far outside the strap the grenades' centres are, in radii of a grenade:
/// less than one, as they touch it from above and below.
const PLACE_STAND_OFF: f32 = 0.6;

/// How far up the spine from the pelvis the belt is, m: over the hips and what
/// the thighs do below them.
const BELT_HEIGHT: f32 = 0.056;

/// The strap's half-width from side to side and from front to back, m, and how
/// far behind the spine its middle is.
const STRAP_HALF_WIDTH: f32 = 0.078;
const STRAP_HALF_DEPTH: f32 = 0.065;
const STRAP_SET_BACK: f32 = 0.015;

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
    let radius = grenade_radius(places as usize);
    let grenade = || belt_grenade_part(radius, &materials.grenade);
    let strap = ModelPart::new(vec![MeshPrimitive::new(strap().mesh(), materials.strap)]);
    Model::single_level((0..places).map(|_| grenade()).chain([strap]).collect())
}

/// The strap, in the waist's frame.
fn strap() -> Sweep {
    let point = |index: usize| {
        let around = index as f32 / STRAP_POINTS as f32 * TAU;
        (strap_middle(around), STRAP_RADIUS)
    };
    Sweep::closed((0..STRAP_POINTS).map(point).collect())
        .colour(LEATHER)
        .sides(8)
        .rings(2)
}

/// The middle of the strap `around` radians round from its front, in the waist's
/// frame.
fn strap_middle(around: f32) -> Vector3<f32> {
    Vector3::new(
        STRAP_HALF_WIDTH * around.sin(),
        BELT_HEIGHT,
        STRAP_HALF_DEPTH * around.cos() - STRAP_SET_BACK,
    )
}

/// Radius of each grenade on a belt with `places` for them, m: as large as lets
/// them all into the room across the back.
fn grenade_radius(places: usize) -> f32 {
    let radii_to_outermost = places.saturating_sub(1) as f32 / 2.0 * PLACE_SPACING;
    // The curve they lie on widens with them. At the edge of the room,
    // radii_to_outermost * radius
    //     = ROOM * (STRAP_HALF_WIDTH + STRAP_RADIUS + PLACE_STAND_OFF * radius).
    let radii_past_the_strap = radii_to_outermost - ROOM * PLACE_STAND_OFF;
    if radii_past_the_strap <= 0.0 {
        return LARGEST_RADIUS;
    }
    LARGEST_RADIUS.min(ROOM * (STRAP_HALF_WIDTH + STRAP_RADIUS) / radii_past_the_strap)
}

/// Where place `index` of `places` is in the waist's frame (+Y up the spine,
/// +Z to the front, +X to the left): on a curve round the outside of the
/// strap's back, the even ones above the strap and the odd below. Each is turned
/// to show its crack to whoever is behind.
fn place(index: usize, places: usize) -> Isometry3<f32> {
    let radius = grenade_radius(places);
    let steps_from_middle = index as f32 - (places as f32 - 1.0) / 2.0;
    let to_the_right = steps_from_middle * PLACE_SPACING * radius;
    let off_the_strap = STRAP_RADIUS + PLACE_STAND_OFF * radius;
    let across = to_the_right / (STRAP_HALF_WIDTH + off_the_strap);
    let behind = (STRAP_HALF_DEPTH + off_the_strap) * (1.0 - across * across).sqrt();
    let above = if index % 2 == 0 { 0.5 } else { -0.5 } * PLACE_RISE * radius;
    let at = Vector3::new(-to_the_right, BELT_HEIGHT + above, -behind - STRAP_SET_BACK);
    let turn = across / ROOM * OUTERMOST_TURN;
    let outward = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), turn);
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

    /// As far out as a grenade's centre has been seen to clear the swinging arms,
    /// m, in the running, throwing, swimming and climbing scenarios.
    const ARMS_REACH_IN_TO: f32 = 0.0935;

    #[test]
    fn any_number_of_places_share_the_back_from_left_to_right_without_overlapping() {
        for places in 1..=30 {
            let radius = grenade_radius(places);
            let at: Vec<Vector3<f32>> = (0..places)
                .map(|index| place(index, places).translation.vector)
                .collect();
            for (index, a) in at.iter().enumerate() {
                for b in &at[index + 1..] {
                    assert!(b.x < a.x, "left to right: {a} then {b}");
                    let gap = (b - a).norm() - 2.0 * radius;
                    assert!(gap > 0.0, "{a} and {b} of {places}");
                }
            }
            assert!(at.iter().all(|p| p.z < 0.0), "behind the body: {at:?}");
            assert!(at[0].x < ARMS_REACH_IN_TO, "clear of the arms");
            assert!((at[0].x + at[places - 1].x).abs() < 1e-5, "centred");
        }
    }

    #[test]
    fn every_grenade_touches_the_strap_however_many_there_are() {
        let strap: Vec<Vector3<f32>> = (0..720)
            .map(|step| strap_middle(step as f32 / 720.0 * TAU))
            .collect();
        for places in 1..=30 {
            for index in 0..places {
                let at = place(index, places).translation.vector;
                let nearest = strap
                    .iter()
                    .map(|p| (p - at).norm())
                    .fold(f32::MAX, f32::min);
                let gap = nearest - STRAP_RADIUS - grenade_radius(places);
                assert!(gap < 0.0, "place {index} of {places} floats {gap} m off");
            }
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
