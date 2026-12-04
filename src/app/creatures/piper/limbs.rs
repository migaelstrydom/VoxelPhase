//! The piper's limbs: two small legs folded under the bag, and the hand
//! that fingers the chanter on an arm out of the bag's side.

use nalgebra::{Isometry3, UnitQuaternion, Vector3};

use super::frame::RADIUS;
use super::pipes::Pipe;
use super::shaping::{placing, triple, turned_to, washed};
use super::slots::{ARM, HAND, LEGS};
use crate::animation::FootSide;
use crate::app::creatures::anatomy::{self, ANKLE_RISE, DIGIT_GRAIN, FLESH, FLUSH};
use crate::app::creatures::look::InFrame;
use crate::model::Detail;
use crate::sculpture::{Grime, Mottle, Part};
use crate::shape::{Clay, Lump};

/// Side of the grid the legs and the arm are skinned from, m.
const LIMB_GRAIN: f32 = 0.011;
/// What the limbs' skin is washed with: darker and redder than a walker's
/// legs, as limbs are that are sat on and never stretched.
const LIVID: Vector3<f32> = Vector3::new(1.0, 0.76, 0.66);

/// `part` with a leg folded under the bag: the thigh out of the bag's
/// side, the shin doubled back under it, the foot flat and turned out.
pub(super) fn add_leg(part: Part, side: FootSide) -> Part {
    let (out, [thigh_slot, shin_slot, foot_slot]) = match side {
        FootSide::Left => (1.0, LEGS[0]),
        FootSide::Right => (-1.0, LEGS[1]),
    };
    let girth = 0.054;
    let splay: f32 = 0.55 * out;
    let toes = Vector3::new(splay.sin(), 0.0, splay.cos());
    let sole = Vector3::new(0.3 * out, -RADIUS, 0.36);
    let knee = sole + Vector3::new(0.05 * out, 0.17, 0.11);
    let hip = Vector3::new(0.23 * out, -0.28, 0.25);

    // The shin ends at the ankle over the sole, where the foot turns, not
    // at the sole: leaning, it would miss the foot's ankle.
    let ankle = sole + Vector3::y() * ANKLE_RISE;
    let shin_length = (knee - ankle).norm() + ANKLE_RISE;

    let thigh_at = placing(turned_to(hip - knee, Vector3::y() + toes * 0.4), hip);
    let shin_at = placing(turned_to(knee - ankle, toes), knee);
    let foot_at = placing(
        UnitQuaternion::from_axis_angle(&Vector3::y_axis(), splay),
        sole,
    );
    let thigh = anatomy::thigh((knee - hip).norm(), girth).grain(LIMB_GRAIN);
    let shin = anatomy::shin(shin_length, girth)
        .grain(LIMB_GRAIN)
        .measured();
    let mut part = anatomy::add_flesh(part, thigh, thigh_at, thigh_slot);
    part = anatomy::add_flesh(part, shin, shin_at, shin_slot);
    // Legs that have borne the bag a long time without moving.
    for (slot, placed) in [(thigh_slot, thigh_at), (shin_slot, shin_at)] {
        part = part
            .tint(
                slot,
                InFrame {
                    tint: Mottle {
                        frequency: 9.0,
                        value: 0.2,
                        warmth: -0.16,
                        seed: 93,
                    },
                    placed,
                },
            )
            .tint(slot, washed(LIVID));
    }
    part = part.tint(
        shin_slot,
        InFrame {
            tint: Grime {
                below: -shin_length + 0.05,
                fade: 0.12,
                tint: Vector3::new(0.5, 0.42, 0.34),
            },
            placed: shin_at,
        },
    );
    anatomy::add_foot(part, 0.165, side, foot_at, foot_slot).tint(foot_slot, washed(LIVID))
}

/// Where the arm that fingers the chanter bends, in the piper's frame.
pub(super) struct ArmJoints {
    /// The wrist, where the hand meets the forearm.
    pub(super) wrist: Vector3<f32>,
    /// The elbow, resting on the thigh.
    pub(super) elbow: Vector3<f32>,
    /// The shoulder, in the bag.
    pub(super) shoulder: Vector3<f32>,
}

/// Size of the hand, m, and how far each joint of its fingers curls round
/// the chanter, radians.
const HAND_SIZE: f32 = 0.16;
const HAND_CURL: f32 = 1.0;

/// How the hand holds `chanter`: the turn that sets it on the pipe, and
/// where the arm's joints are.
fn hold(chanter: &Pipe) -> (UnitQuaternion<f32>, ArmJoints) {
    let (top, end) = (chanter.foot, chanter.tip);
    let down = (end - top).normalize();
    let held = top + (end - top) * 0.47;
    // The elbow rests on the knee, outside the pipe, and the rest of the arm
    // is in the bag.
    let elbow = Vector3::new(0.4, -0.19, 0.49);
    let shoulder = Vector3::new(0.27, -0.02, 0.2);
    // The pipe lies in the crook of the fingers.
    let crook = anatomy::grip(HAND_SIZE, HAND_CURL).0;
    // The fingers lie across the pipe from outside it, the back of the
    // hand to whoever looks, and run on from the forearm: the wrist is
    // found from the hand's turn and the turn from the wrist, so it is
    // settled in a few rounds.
    let turn_for = |fingers: Vector3<f32>| {
        let fingers = (fingers - down * fingers.dot(&down)).normalize();
        UnitQuaternion::from_basis_unchecked(&[down, fingers.cross(&down), fingers])
    };
    let mut turn = turn_for(-Vector3::x());
    for _ in 0..4 {
        turn = turn_for(held - turn * crook - elbow);
    }
    let joints = ArmJoints {
        wrist: held - turn * crook,
        elbow,
        shoulder,
    };
    (turn, joints)
}

/// Where the arm that fingers `chanter` bends.
pub(super) fn arm_joints(chanter: &Pipe) -> ArmJoints {
    hold(chanter).1
}

/// `part` with the hand that fingers `chanter`.
pub(super) fn add_hand(part: Part, chanter: &Pipe) -> Part {
    let (turn, ArmJoints { wrist, .. }) = hold(chanter);
    let hand = anatomy::hand(HAND_SIZE, HAND_CURL, FootSide::Left)
        .grain(1.2 * DIGIT_GRAIN)
        .coarsest(Detail::FINEST);
    anatomy::add_flesh(part, hand, placing(turn, wrist), HAND).tint(HAND, washed(LIVID))
}

/// The forearm of the hand on `chanter`, out of the bag's side: thin at
/// the wrist and thick with muscle below the elbow. It starts over the end
/// of the hand's wrist and is a little wider there, so the hand runs into
/// it.
pub(super) fn forearm(chanter: &Pipe) -> Part {
    let (turn, ArmJoints { wrist, elbow, .. }) = hold(chanter);
    let fingers = turn * Vector3::z();
    let cuff = wrist - fingers * 0.29 * HAND_SIZE;
    let belly = elbow + (cuff - elbow) * 0.38;
    let forearm = Clay::new(0.025)
        .add(
            Lump::limb(triple(cuff), triple(belly), (0.021, 0.029)),
            FLESH,
        )
        .add(
            Lump::limb(triple(belly), triple(elbow), (0.029, 0.025)),
            FLESH,
        )
        .add(Lump::ball(0.026, triple(elbow)), FLUSH);
    skin(forearm)
}

/// The upper arm of the hand on `chanter`, from the elbow into the bag.
pub(super) fn upper_arm(chanter: &Pipe) -> Part {
    let ArmJoints {
        elbow, shoulder, ..
    } = hold(chanter).1;
    skin(Clay::new(0.025).add(
        Lump::limb(triple(elbow), triple(shoulder), (0.027, 0.036)),
        FLESH,
    ))
}

/// A part of the arm's `clay` in its skin.
fn skin(clay: Clay) -> Part {
    anatomy::add_flesh(
        Part::new(),
        clay.grain(LIMB_GRAIN).measured(),
        Isometry3::identity(),
        ARM,
    )
    .tint(ARM, washed(LIVID))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_hand_closes_round_the_chanter_without_a_finger_in_it() {
        let hand = anatomy::hand(HAND_SIZE, HAND_CURL, FootSide::Left);
        let (centre, _) = anatomy::grip(HAND_SIZE, HAND_CURL);
        // The chanter's shaft, a little wider than its girth, runs along
        // the hand's x through its grip.
        let shaft = 1.05 * 0.015;
        let mut nearest = f32::MAX;
        for across in -10..=10 {
            for round in 0..48 {
                let angle = std::f32::consts::TAU * round as f32 / 48.0;
                let point = centre
                    + Vector3::new(
                        0.006 * across as f32,
                        shaft * angle.cos(),
                        shaft * angle.sin(),
                    );
                nearest = nearest.min(hand.distance(point));
            }
        }
        println!("the hand is {nearest} m off the chanter at its nearest");
        assert!(nearest > 0.0, "a finger is {} m into the chanter", -nearest);
    }
}
