//! A split fruit leaking as it rolls. Each turn the split comes round to
//! the ground and presses out a blot, drawn on for as long as it stays
//! down; then the wet patch it carries on round prints a smear behind it,
//! heaviest just after the blot and fading over the turn, until the split
//! comes round again. Everything thins as its juice runs out.
//!
//! ```text
//!   roll ──▶   ▬▬━━━━───── ··  ▬▬━━━━───── ··  ▬▬━━━──── ·
//!            blot  smear fading  blot           (thinner as it empties)
//! ```

use std::f32::consts::TAU;

use nalgebra::{Point3, Unit, UnitQuaternion, Vector3};
use rand::Rng;

use crate::stains::{StainKind, Stains, Stroke, StrokeId};

/// How far round from straight down the split may be and still press on
/// the ground, as the cosine of the angle.
const PRESSING: f32 = 0.82;

/// A blot's radius where the split first presses, and where it lifts,
/// against the fruit's.
const BLOT_HEAD: f32 = 0.4;
const BLOT_TAIL: f32 = 0.22;

/// A smear's radius, against the fruit's: about as wide as the wet skin
/// it is printed by.
const SMEAR_RADIUS: f32 = 0.28;

/// How much a smear's width wanders from one stretch to the next, as a
/// share either way, and how far from its middle it may wander in all.
const SMEAR_WANDER: f32 = 0.15;
const SMEAR_WANDER_LIMIT: f32 = 0.4;

/// How far the fruit rolls between one stretch of smear and the next,
/// against its radius.
const SMEAR_STEP: f32 = 0.5;

/// The longest a smear is drawn on before a new one starts, against the
/// fruit's radius.
const SMEAR_MAX: f32 = 2.5;

/// How far a smear may bend before a new one starts, as the cosine.
const SMEAR_STRAIGHT: f32 = 0.985;

/// How strong a smear is just after a blot.
const SMEAR_STRENGTH: f32 = 0.35;

/// How far the wet patch prints before it has faded to a third, as a share
/// of a turn.
const SMEAR_FADE: f32 = 0.3;

/// Below this share of its fresh strength the patch prints nothing: the
/// gap just before the next blot.
const SMEAR_DRY: f32 = 0.1;

/// How much of its juice each blot and each stretch of smear takes.
const BLOT_COST: f32 = 0.08;
const SMEAR_COST: f32 = 0.012;

/// Below this much juice left it no longer leaks.
const DRY: f32 = 0.05;

/// The state of a split as the fruit rolls.
#[derive(Debug, Clone, PartialEq)]
pub struct Leak {
    /// Where the split is, in the fruit's own frame.
    split: Unit<Vector3<f32>>,
    /// How much juice is left, 0..1.
    left: f32,
    /// The blot being pressed while the split is down.
    blot: Option<StrokeId>,
    /// How far it has rolled since the split last lifted off the ground,
    /// m: how much the wet patch has printed out.
    since_blot: f32,
    /// The last smear: where it ended, its stroke while it can still be
    /// drawn on, and its width there.
    smear: Option<Smear>,
    /// The width the smear last had, which the next wanders from, m.
    width: Option<f32>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Smear {
    end: Point3<f32>,
    stroke: Option<StrokeId>,
    radius: f32,
}

/// What the fruit is doing this frame, as the leak needs it.
#[derive(Debug, Clone, Copy)]
pub struct Rolling {
    pub kind: StainKind,
    pub radius: f32,
    pub rotation: UnitQuaternion<f32>,
    /// Where it touches the ground and the ground's normal there, `None`
    /// when it is in the air.
    pub contact: Option<(Point3<f32>, Vector3<f32>)>,
}

impl Leak {
    /// A split at `split`, a direction in the fruit's own frame.
    pub fn new(split: Unit<Vector3<f32>>) -> Self {
        Self {
            split,
            left: 1.0,
            blot: None,
            since_blot: f32::INFINITY,
            smear: None,
            width: None,
        }
    }

    /// How much juice is left, 0..1.
    pub fn left(&self) -> f32 {
        self.left
    }

    /// Leak for a frame of `rolling`.
    pub fn step(&mut self, rolling: &Rolling, stains: &mut Stains, rng: &mut impl Rng) {
        let Some((point, normal)) = rolling.contact else {
            // In the air: what it lays when it lands starts afresh.
            self.blot = None;
            self.smear = None;
            return;
        };
        if self.left <= DRY {
            return;
        }
        let Some(normal) = Unit::try_new(normal, 1e-6) else {
            return;
        };

        let split = rolling.rotation * self.split.into_inner();
        let down = split.dot(&-normal.into_inner()) > PRESSING;
        if down {
            self.press(point, normal, rolling, stains, rng);
        } else {
            if self.blot.take().is_some() {
                self.since_blot = 0.0;
            }
            self.smear(point, normal, rolling, stains, rng);
        }
    }

    /// Press the blot, drawing it on along the roll while the split stays
    /// down.
    fn press(
        &mut self,
        point: Point3<f32>,
        normal: Unit<Vector3<f32>>,
        rolling: &Rolling,
        stains: &mut Stains,
        rng: &mut impl Rng,
    ) {
        if let Some(blot) = self.blot.and_then(|id| stains.stroke_mut(id)) {
            blot.end = point;
            return;
        }
        let full = self.left.sqrt();
        let head = rolling.radius * BLOT_HEAD * full;
        let mut blot = Stroke::dab(point, normal, head, rolling.kind, rng.gen())
            .with_pulp(0.35 * self.left)
            .pressed();
        blot.end_radius = rolling.radius * BLOT_TAIL * full;
        blot.strength = full;
        self.blot = stains.add(blot);
        self.left -= BLOT_COST;
        // The smear after it starts from where the split lifts.
        self.smear = None;
    }

    /// Print the wet patch on to `point`: extend the last smear while it
    /// runs straight and short, else start another where it ended.
    fn smear(
        &mut self,
        point: Point3<f32>,
        normal: Unit<Vector3<f32>>,
        rolling: &Rolling,
        stains: &mut Stains,
        rng: &mut impl Rng,
    ) {
        let Some(last) = self.smear else {
            let radius = self.wander(rolling, rng);
            self.smear = Some(Smear {
                end: point,
                stroke: None,
                radius,
            });
            return;
        };
        let step = point - last.end;
        if step.norm() < rolling.radius * SMEAR_STEP {
            return;
        }
        self.since_blot += step.norm();
        let wet = (-self.since_blot / (SMEAR_FADE * TAU * rolling.radius)).exp();
        let radius = self.wander(rolling, rng) * (0.5 + 0.5 * wet);
        if wet < SMEAR_DRY {
            self.smear = Some(Smear {
                end: point,
                stroke: None,
                radius,
            });
            return;
        }
        self.left -= SMEAR_COST;

        // Drawn on, if the last smear runs the same way and is still short.
        if let Some(id) = last.stroke {
            if let Some(stroke) = stains.stroke_mut(id) {
                let run = stroke.end - stroke.start;
                let straight =
                    run.norm() < 1e-4 || run.normalize().dot(&step.normalize()) > SMEAR_STRAIGHT;
                if straight && (point - stroke.start).norm() < rolling.radius * SMEAR_MAX {
                    stroke.end = point;
                    stroke.end_radius = radius;
                    self.smear = Some(Smear {
                        end: point,
                        stroke: Some(id),
                        radius,
                    });
                    return;
                }
            }
        }

        // A new stretch carries on at the width the last one ended at.
        let mut smear =
            Stroke::dab(last.end, normal, last.radius, rolling.kind, rng.gen()).pressed();
        smear.end = point;
        smear.end_radius = radius;
        smear.strength = SMEAR_STRENGTH * wet * self.left.sqrt();
        self.smear = Some(Smear {
            end: point,
            stroke: stains.add(smear),
            radius,
        });
    }

    /// The smear's width for the next stretch: wandering a little from the
    /// last, about a middle set by how much juice is left.
    fn wander(&mut self, rolling: &Rolling, rng: &mut impl Rng) -> f32 {
        let middle = rolling.radius * SMEAR_RADIUS * self.left.sqrt();
        let drift = rng.gen_range(1.0 - SMEAR_WANDER..1.0 + SMEAR_WANDER);
        let width = (self.width.unwrap_or(middle) * drift).clamp(
            middle * (1.0 - SMEAR_WANDER_LIMIT),
            middle * (1.0 + SMEAR_WANDER_LIMIT),
        );
        self.width = Some(width);
        width
    }
}

#[cfg(test)]
mod tests {
    use rand::rngs::StdRng;
    use rand::SeedableRng;

    use super::*;

    const RADIUS: f32 = 0.5;

    /// A fruit rolled along x on flat ground for `distance`, its split
    /// starting straight down; what it left.
    fn rolled(distance: f32) -> (Stains, Leak) {
        let mut leak = Leak::new(-Vector3::y_axis());
        let mut stains = Stains::default();
        let mut rng = StdRng::seed_from_u64(1);
        let steps = (distance / 0.02) as usize;
        for i in 0..=steps {
            let x = i as f32 * 0.02;
            // Rolling along +x turns it about -z by distance over radius.
            let rotation = UnitQuaternion::from_axis_angle(&-Vector3::z_axis(), x / RADIUS);
            let rolling = Rolling {
                kind: StainKind::Cherry,
                radius: RADIUS,
                rotation,
                contact: Some((Point3::new(x, 0.0, 0.0), Vector3::y())),
            };
            leak.step(&rolling, &mut stains, &mut rng);
        }
        (stains, leak)
    }

    fn blots(stains: &Stains) -> Vec<&Stroke> {
        stains.iter().filter(|s| s.pulp > 0.0).collect()
    }

    fn smears(stains: &Stains) -> Vec<&Stroke> {
        stains.iter().filter(|s| s.pulp == 0.0).collect()
    }

    #[test]
    fn it_blots_once_a_turn() {
        let (stains, _) = rolled(3.5 * TAU * RADIUS);
        assert_eq!(blots(&stains).len(), 4, "at 0, 1, 2 and 3 turns");
    }

    #[test]
    fn a_blot_is_pressed_out_along_the_roll() {
        let (stains, _) = rolled(TAU * RADIUS);
        let first = blots(&stains)[0];
        assert!(
            first.length() > 0.4 * RADIUS,
            "pressed over {} m",
            first.length()
        );
        assert!(first.pressed);
    }

    #[test]
    fn the_smear_fades_over_each_turn() {
        let (stains, _) = rolled(TAU * RADIUS);
        let smears = smears(&stains);
        assert!(smears.len() >= 2, "{} smears", smears.len());
        let (first, last) = (smears[0], smears[smears.len() - 1]);
        assert!(first.start.x < last.start.x);
        assert!(
            first.strength > last.strength,
            "heaviest just after the blot"
        );
    }

    #[test]
    fn a_new_smear_carries_on_at_the_width_the_last_ended_at() {
        let (stains, _) = rolled(4.0 * TAU * RADIUS);
        for pair in smears(&stains).windows(2) {
            if (pair[1].start - pair[0].end).norm() < 1e-4 {
                assert_eq!(pair[1].start_radius, pair[0].end_radius);
            }
        }
    }

    #[test]
    fn it_runs_dry() {
        let (stains, leak) = rolled(200.0);
        assert!(leak.left() <= DRY + BLOT_COST);
        let (more, _) = rolled(400.0);
        assert_eq!(stains.len(), more.len(), "nothing more once dry");
    }

    #[test]
    fn in_the_air_it_lays_nothing() {
        let mut leak = Leak::new(-Vector3::y_axis());
        let mut stains = Stains::default();
        let mut rng = StdRng::seed_from_u64(1);
        let rolling = Rolling {
            kind: StainKind::Cherry,
            radius: RADIUS,
            rotation: UnitQuaternion::identity(),
            contact: None,
        };
        leak.step(&rolling, &mut stains, &mut rng);
        assert!(stains.is_empty());
    }
}
