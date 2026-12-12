//! How a swimmer's stroke moves a point of it: a wave run back down it and
//! a flap of what it holds out, as a displacement and a turn of its normal.

use std::f32::consts::TAU;

use nalgebra::{UnitQuaternion, Vector3};

/// A wave run back down the body from a point on it, side to side: a fish's
/// tail beat, a ribbon trailing in the water.
#[derive(Clone, Copy, Debug)]
pub struct Wave {
    /// How far forward it starts, m (+Z forward): nothing ahead of it moves.
    pub start: f32,
    /// How far behind its start it has grown to its fullest, m.
    pub ramp: f32,
    /// From one crest to the next, m.
    pub wavelength: f32,
    /// How far it sways either side at its fullest, m: idling, and at a
    /// sprint.
    pub sway: (f32, f32),
}

/// Whatever is held out past the body's sides (a pectoral fin, a wing)
/// raised and lowered, as if hinged along the body's sides.
#[derive(Clone, Copy, Debug)]
pub struct Flap {
    /// How far out to either side the hinges are, m: nothing nearer the
    /// middle moves.
    pub beyond: f32,
    /// The angle it swings either side of rest, radians: idling, and at a
    /// sprint.
    pub swing: (f32, f32),
    /// How far through a beat it lags the tail, radians.
    pub lag: f32,
}

/// A swimmer's stroke: its waves and its flap.
#[derive(Clone, Debug, Default)]
pub struct Stroke {
    pub waves: Vec<Wave>,
    pub flap: Option<Flap>,
}

/// The amount between `idle` and `sprint` at `effort` (0 to 1).
fn at_effort(range: (f32, f32), effort: f32) -> f32 {
    range.0 + (range.1 - range.0) * effort
}

impl Stroke {
    /// Where `pos` (in the body's frame, at rest) is moved to, and the turn
    /// its normal takes, `phase` radians through a beat at `effort`.
    pub fn moved(
        &self,
        pos: Vector3<f32>,
        phase: f32,
        effort: f32,
    ) -> (Vector3<f32>, UnitQuaternion<f32>) {
        let mut moved = pos;
        let mut turn = UnitQuaternion::identity();
        for wave in &self.waves {
            let behind = wave.start - pos.z;
            if behind <= 0.0 {
                continue;
            }
            let grown = (behind / wave.ramp.max(1e-6)).min(1.0);
            let grown = grown * grown * (3.0 - 2.0 * grown);
            let k = TAU / wave.wavelength;
            let along = phase - k * behind;
            let sway = at_effort(wave.sway, effort) * grown;
            moved.x += sway * along.sin();
            // The slope of the sway along the body turns the surface with
            // it: dx/dz = sway·k·cos, the growth's own slope left out.
            let slope = sway * k * along.cos();
            turn = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), slope.atan()) * turn;
        }
        if let Some(flap) = &self.flap {
            let out = pos.x.abs() - flap.beyond;
            if out > 0.0 {
                let side = pos.x.signum();
                let angle = at_effort(flap.swing, effort) * (phase - flap.lag).sin();
                moved.y += out * angle.tan();
                turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), side * angle) * turn;
            }
        }
        (moved, turn)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tail() -> Stroke {
        Stroke {
            waves: vec![Wave {
                start: 0.1,
                ramp: 0.3,
                wavelength: 0.4,
                sway: (0.01, 0.03),
            }],
            flap: Some(Flap {
                beyond: 0.05,
                swing: (0.2, 0.4),
                lag: 0.0,
            }),
        }
    }

    #[test]
    fn the_head_holds_still_while_the_tail_sways_harder_at_a_sprint() {
        let stroke = tail();
        let head = Vector3::new(0.0, 0.0, 0.15);
        let tip = Vector3::new(0.0, 0.0, -0.3);
        let widest = |pos, effort| {
            (0..64)
                .map(|step| {
                    let phase = step as f32 / 64.0 * TAU;
                    (stroke.moved(pos, phase, effort).0 - pos).norm()
                })
                .fold(0.0, f32::max)
        };
        assert_eq!(widest(head, 1.0), 0.0);
        assert!((widest(tip, 0.0) - 0.01).abs() < 1e-3);
        assert!((widest(tip, 1.0) - 0.03).abs() < 1e-3);
    }

    #[test]
    fn a_flap_lifts_both_sides_together_and_farther_out_further() {
        let stroke = Stroke {
            waves: Vec::new(),
            ..tail()
        };
        let phase = TAU / 4.0;
        let lift = |x: f32| stroke.moved(Vector3::new(x, 0.0, 0.0), phase, 0.0).0.y;
        assert_eq!(lift(0.04), 0.0);
        assert!(lift(0.1) > 0.0);
        assert!((lift(0.1) - lift(-0.1)).abs() < 1e-6);
        assert!(lift(0.2) > 2.0 * lift(0.1));
        // A normal pointing out from the side turns up as the side lifts.
        let (_, turn) = stroke.moved(Vector3::new(0.1, 0.0, 0.0), phase, 0.0);
        assert!((turn * Vector3::x()).y > 0.0);
        let (_, turn) = stroke.moved(Vector3::new(-0.1, 0.0, 0.0), phase, 0.0);
        assert!((turn * -Vector3::x()).y > 0.0);
    }
}
