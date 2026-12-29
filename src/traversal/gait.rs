use traversal_planner::params::{BodyDims, FootDims, NaturalStep, NaturalSteps, StrideLimits};
use traversal_planner::GaitParams;

use crate::animation::humanoid::Gait;
use crate::animation::{CharacterRigConfig, GaitTiming};
use crate::character::LocomotionConfig;

/// Speeds the natural step is read off the animation at, in m/s.
const STEP_SPEEDS: std::ops::RangeInclusive<u32> = 1..=20;
/// Spacing of those speeds, in m/s.
const STEP_SPEED_SPACING: f32 = 0.5;

/// The player's gait limits: the capsule its locomotion builds, what the
/// drive was measured to do (`character_viewer contract`), and its legs as
/// the animation plans them: the steps they take, walking up to the walk
/// speed and sprinting above, the longest and shortest, where a foot lands
/// across the path and how far it reaches below the body.
pub fn player_gait(config: &LocomotionConfig, rig: &CharacterRigConfig) -> GaitParams {
    let natural = STEP_SPEEDS
        .map(|index| {
            let speed = index as f32 * STEP_SPEED_SPACING;
            let gait = if speed <= config.walk_speed {
                Gait::Walk
            } else {
                Gait::Sprint
            };
            NaturalStep {
                speed,
                length: rig.level_step(speed, gait),
                plant_ahead: rig.level_plant_ahead(speed, gait),
            }
        })
        .collect();
    GaitParams {
        body: BodyDims {
            radius: config.collider_radius,
            height: 2.0 * config.collider_half_height,
            rise_held: config.roll_off_rise_held,
            ..BodyDims::default()
        },
        foot: FootDims {
            stance_half_width: rig.hip_width,
            reach_out: 0.5 * rig.level_reach(),
            reach_in: 0.5 * rig.level_reach(),
            hip_height: rig.leg_dims().standing_height,
            leg_reach: rig.leg_reach(),
            reach_used: GaitTiming::STRIDE_REACH_SAFETY,
            ..FootDims::default()
        },
        stride: StrideLimits {
            min_length: rig.foot_placer.settle_trigger,
            max_length: rig.longest_step(),
            natural: NaturalSteps(natural),
            ..StrideLimits::default()
        },
        ..GaitParams::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The planner's own default legs, which its tools and fixtures plan
    /// with, are the player's: when the animation's change, so must they.
    #[test]
    fn the_planners_default_legs_are_the_players() {
        let player = player_gait(&LocomotionConfig::player(), &CharacterRigConfig::default());
        let default = NaturalSteps::default();
        for index in 1..=40 {
            let speed = index as f32 * 0.25;
            let (theirs, ours) = (player.stride.natural.at(speed), default.at(speed));
            assert!(
                (theirs.length - ours.length).abs() < 0.005,
                "at {speed} m/s the animation steps {} m, the planner's default {} m",
                theirs.length,
                ours.length
            );
            assert!(
                (theirs.plant_ahead - ours.plant_ahead).abs() < 0.005,
                "at {speed} m/s the animation plants {} m ahead, the planner's default {} m",
                theirs.plant_ahead,
                ours.plant_ahead
            );
        }
        let close = |theirs: f32, ours: f32, what: &str| {
            assert!(
                (theirs - ours).abs() < 0.005,
                "{what}: the animation's {theirs} m, the planner's default {ours} m"
            );
        };
        let (foot, ours) = (&player.foot, FootDims::default());
        close(
            foot.stance_half_width,
            ours.stance_half_width,
            "stance half width",
        );
        close(foot.reach_out, ours.reach_out, "reach out");
        close(foot.reach_in, ours.reach_in, "reach in");
        close(foot.hip_height, ours.hip_height, "hip height");
        close(foot.leg_reach, ours.leg_reach, "leg reach");
        close(foot.reach_used, ours.reach_used, "share of the reach used");
        let (stride, ours) = (&player.stride, StrideLimits::default());
        close(stride.min_length, ours.min_length, "shortest step");
        close(stride.max_length, ours.max_length, "longest step");
    }

    /// On a slope too the plan spaces its footfalls by the step the legs take
    /// there: closer together, and the hips have passed each footfall by the
    /// time the foot comes to it, and the legs trail behind the body.
    #[test]
    fn a_slope_shortens_the_plans_step_as_it_does_the_legs() {
        let rig = CharacterRigConfig::default();
        let player = player_gait(&LocomotionConfig::player(), &rig);
        for (speed, gait) in [(2.0, Gait::Walk), (3.0, Gait::Walk), (5.0, Gait::Sprint)] {
            for grade in [-0.6f32, 0.0, 0.3, 0.6, 0.8] {
                let legs = rig.step_on(grade, speed, gait);
                let plan = player
                    .reachable_step(grade, speed)
                    .min(player.stride.natural.at(speed).length);
                assert!(
                    (legs - plan).abs() < 0.01,
                    "at {speed} m/s on a grade of {grade} the legs step {legs} m, the plan {plan} m"
                );
            }
        }
    }
}
