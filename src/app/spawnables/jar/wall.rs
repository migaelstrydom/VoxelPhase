//! The jar's outline, foot to lip, read by the distance along it: what the
//! whole jar is turned from, its paint is laid along and its sherds are cut
//! out of.

use std::f32::consts::TAU;

use nalgebra::{Vector2, Vector3};

use super::kind::Style;

/// Points along each span of the outline.
const STEPS: usize = 5;

/// How far either side of a point the outline is read for its slope there,
/// as a share of its length.
const SLOPE_REACH: f32 = 0.004;

/// The most a lying jar is tried leaning either way, rad, and in how many
/// steps.
const MOST_LEAN: f32 = 0.6;
const LEANS: i32 = 140;

/// The outline of a jar of some height, by the share of its length walked
/// up it: 0 at the edge of its foot, 1 at the lip.
#[derive(Clone, Debug)]
pub struct Wall {
    /// Radius and height, m, foot to lip.
    points: Vec<Vector2<f32>>,
    /// The share of the length walked at each point.
    walked: Vec<f32>,
    /// Its length from foot to lip, m.
    length: f32,
}

impl Wall {
    /// The wall of a jar of `style`, `height` from foot to lip.
    pub fn new(style: &Style, height: f32) -> Self {
        let through: Vec<Vector2<f32>> = style
            .outline
            .iter()
            .map(|&(r, y)| Vector2::new(r, y) * height)
            .collect();
        let at = |i: isize| through[i.clamp(0, through.len() as isize - 1) as usize];
        let mut points = vec![through[0]];
        for span in 0..through.len() as isize - 1 {
            let ends = [at(span - 1), at(span), at(span + 1), at(span + 2)];
            points.extend((1..=STEPS).map(|step| curve(ends, step as f32 / STEPS as f32)));
        }
        let mut length = 0.0;
        let mut walked = vec![0.0];
        for pair in points.windows(2) {
            length += (pair[1] - pair[0]).norm();
            walked.push(length);
        }
        walked.iter_mut().for_each(|walk| *walk /= length);
        Self {
            points,
            walked,
            length,
        }
    }

    /// Its points, (radius, height), foot to lip.
    pub fn profile(&self) -> Vec<(f32, f32)> {
        self.points.iter().map(|p| (p.x, p.y)).collect()
    }

    pub fn length(&self) -> f32 {
        self.length
    }

    /// Its radius and height at `along`.
    pub fn at(&self, along: f32) -> Vector2<f32> {
        let along = along.clamp(0.0, 1.0);
        let after = self
            .walked
            .partition_point(|&walk| walk < along)
            .clamp(1, self.walked.len() - 1);
        let (from, to) = (self.walked[after - 1], self.walked[after]);
        self.points[after - 1].lerp(&self.points[after], (along - from) / (to - from))
    }

    /// How far along it first comes to the height `y`, m.
    pub fn along_at(&self, y: f32) -> f32 {
        let after = self
            .points
            .partition_point(|p| p.y < y)
            .clamp(1, self.points.len() - 1);
        let (from, to) = (self.points[after - 1], self.points[after]);
        let share = ((y - from.y) / (to.y - from.y)).clamp(0.0, 1.0);
        self.walked[after - 1] + (self.walked[after] - self.walked[after - 1]) * share
    }

    /// The point `turn` of the way round at `along`, and the way out of the
    /// wall there, turning as a lathe does.
    pub fn surface(&self, turn: f32, along: f32) -> (Vector3<f32>, Vector3<f32>) {
        let (sin, cos) = (turn * TAU).sin_cos();
        let round = |p: Vector2<f32>| Vector3::new(p.x * sin, p.y, p.x * cos);
        let run = self.at(along + SLOPE_REACH) - self.at(along - SLOPE_REACH);
        let out = Vector2::new(run.y, -run.x).normalize();
        (round(self.at(along)), round(out))
    }

    /// How far a jar lying on its side leans from level, its mouth up, rad:
    /// however its middle of mass lies lowest.
    pub fn lean(&self) -> f32 {
        let middle = self.middle_of_mass();
        // How high the middle of mass stands with the jar leaning by `lean`:
        // as far as the lowest of the wall reaches under it.
        let stands = |lean: f32| {
            let (sin, cos) = lean.sin_cos();
            self.points
                .iter()
                .map(|p| p.x * cos - (p.y - middle) * sin)
                .fold(f32::MIN, f32::max)
        };
        (-LEANS..=LEANS)
            .map(|step| step as f32 / LEANS as f32 * MOST_LEAN)
            .min_by(|a, b| stands(*a).total_cmp(&stands(*b)))
            .unwrap_or(0.0)
    }

    /// The height of the middle of mass of a full jar standing, m.
    fn middle_of_mass(&self) -> f32 {
        let (moment, volume) = self
            .points
            .windows(2)
            .fold((0.0, 0.0), |(moment, volume), pair| {
                let radius = 0.5 * (pair[0].x + pair[1].x);
                let slice = radius * radius * (pair[1].y - pair[0].y);
                let height = 0.5 * (pair[0].y + pair[1].y);
                (moment + slice * height, volume + slice)
            });
        moment / volume
    }
}

/// The smooth curve (Catmull-Rom) from the second of four points to the
/// third, `t` of the way.
fn curve([a, b, c, d]: [Vector2<f32>; 4], t: f32) -> Vector2<f32> {
    let (t2, t3) = (t * t, t * t * t);
    (b * 2.0
        + (c - a) * t
        + (a * 2.0 - b * 5.0 + c * 4.0 - d) * t2
        + (b * 3.0 - a - c * 3.0 + d) * t3)
        * 0.5
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::spawnables::jar::kind::JarKind;

    #[test]
    fn a_wall_runs_from_foot_to_lip_and_faces_out() {
        for kind in JarKind::ALL {
            let wall = Wall::new(kind.style(), 1.2);
            assert!(wall.at(0.0).y.abs() < 1e-5);
            assert!((wall.at(1.0).y - 1.2).abs() < 1e-5);
            let belly = wall.along_at(0.66);
            assert!((wall.at(belly).y - 0.66).abs() < 1e-3);
            let (point, out) = wall.surface(0.25, belly);
            assert!(point.x > 0.18 && out.x > 0.8, "{kind:?}: {point:?} {out:?}");
        }
    }

    /// A jar lies with its mouth up a little, and a pithos, near as wide at
    /// the mouth as at the foot, almost level.
    #[test]
    fn it_lies_on_its_belly_with_its_mouth_no_lower_than_its_foot() {
        for kind in JarKind::ALL {
            let lean = Wall::new(kind.style(), 1.2).lean().to_degrees();
            assert!((-3.0..25.0).contains(&lean), "{kind:?}: {lean}°");
        }
    }
}
