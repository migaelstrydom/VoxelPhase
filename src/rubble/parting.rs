//! Parts the hulls of pieces that broke from one another.
//!
//! ```text
//!   every two pieces' hulls that overlap ──▶ both cut back to the plane
//!                                            between them they overlap least
//!                                            along
//! ```
//!
//! A crack wanders, so hulls round either side of it reach into each other. What
//! is drawn is left alone: where a crack is notched, a tooth of one piece
//! sticks out of its hull.

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, UnitQuaternion, Vector3};

use super::hulls::{BoulderHull, BoulderHulls};
use crate::collision::discrete::gjk::hulls_overlap;
use crate::collision::hull_split::{HullDraft, Plane};
use crate::collision::ConvexHull;

/// Parts hulls.
#[derive(Debug, Clone, Copy)]
pub struct HullParter {
    /// How far each hull stands back from the plane between two, m.
    pub inset: f32,
    /// How many planes are tried between two hulls before the smaller is let
    /// go.
    pub ways_tried: usize,
}

impl Default for HullParter {
    fn default() -> Self {
        Self {
            inset: 0.01,
            ways_tried: 12,
        }
    }
}

/// How two hulls are kept apart.
enum Parted {
    /// They do not overlap.
    Clear,
    /// What a plane between them leaves of each.
    By([ConvexHull; 2]),
    /// No plane tried leaves both a hull.
    Not,
}

impl HullParter {
    /// Cuts every two hulls of different `pieces` that overlap back to a plane
    /// between them.
    pub fn part(&self, pieces: &mut [&mut BoulderHulls]) {
        let balls: Vec<(Vector3<f32>, f32)> = pieces.iter().map(|p| ball_round(p)).collect();
        for i in 0..pieces.len() {
            for j in i + 1..pieces.len() {
                if (balls[i].0 - balls[j].0).norm() >= balls[i].1 + balls[j].1 {
                    continue;
                }
                let (before, after) = pieces.split_at_mut(j);
                self.part_two(before[i], after[0]);
            }
        }
    }

    fn part_two(&self, a: &mut BoulderHulls, b: &mut BoulderHulls) {
        let turns = [a.rotation, b.rotation];
        let mut i = 0;
        while i < a.hulls.len() {
            let mut j = 0;
            while i < a.hulls.len() && j < b.hulls.len() {
                match self.parted([&a.hulls[i], &b.hulls[j]], turns) {
                    Parted::Clear => {}
                    Parted::By([one, other]) => {
                        a.hulls[i].hull = one;
                        b.hulls[j].hull = other;
                    }
                    Parted::Not => {
                        let volume = |h: &BoulderHull| h.hull.compute_volume();
                        let a_is_smaller = volume(&a.hulls[i]) < volume(&b.hulls[j]);
                        // Never the last of a piece, which must collide.
                        let (a_can, b_can) = (a.hulls.len() > 1, b.hulls.len() > 1);
                        if a_can && (a_is_smaller || !b_can) {
                            log::warn!("no plane parts two hulls of rubble: one is let go");
                            a.hulls.remove(i);
                            j = 0;
                            continue;
                        }
                        if b_can {
                            log::warn!("no plane parts two hulls of rubble: one is let go");
                            b.hulls.remove(j);
                            continue;
                        }
                        log::warn!("no plane parts two pieces of rubble: they start overlapping");
                    }
                }
                j += 1;
            }
            i += 1;
        }
    }

    /// The plane between two hulls, whose pieces are turned by `turns`, along
    /// which they overlap least, and what it leaves of each.
    fn parted(&self, hulls: [&BoulderHull; 2], turns: [UnitQuaternion<f32>; 2]) -> Parted {
        let [a, b] = hulls;
        let apart = b.centre - a.centre;
        if apart.norm() >= a.hull.bounding_radius + b.hull.bounding_radius {
            return Parted::Clear;
        }
        let frames = [0, 1].map(|k| Isometry3::from_parts(hulls[k].centre.coords.into(), turns[k]));
        let corners = [0, 1].map(|k| -> Vec<Vector3<f32>> {
            let at = |v: &Vector3<f32>| frames[k].transform_point(&Point3::from(*v)).coords;
            hulls[k].hull.vertices.iter().map(at).collect()
        });
        // Along a direction from the first to the second: where the first
        // ends and where the second starts.
        let ends = |way: &Vector3<f32>| {
            let along = |p: &Vector3<f32>| way.dot(p);
            (
                corners[0].iter().map(along).fold(f32::MIN, f32::max),
                corners[1].iter().map(along).fold(f32::MAX, f32::min),
            )
        };
        // Most are clear of each other along the line between their middles.
        let between = apart.try_normalize(1e-6);
        if between.is_some_and(|way| {
            let (end, start) = ends(&way);
            end <= start
        }) {
            return Parted::Clear;
        }
        let shapes = hulls.map(|h| Arc::new(h.hull.clone()));
        if !hulls_overlap((&frames[0], &shapes[0]), (&frames[1], &shapes[1])) {
            return Parted::Clear;
        }
        let facing = |k: usize, way: f32| {
            let turn = turns[k];
            hulls[k]
                .hull
                .faces
                .iter()
                .map(move |f| turn * f.normal * way)
        };
        let mut ways: Vec<(f32, Plane)> = facing(0, 1.0)
            .chain(facing(1, -1.0))
            .chain(between)
            .map(|normal| {
                let (end, start) = ends(&normal);
                let offset = 0.5 * (end + start);
                (end - start, Plane { normal, offset })
            })
            .collect();
        ways.sort_by(|x, y| x.0.total_cmp(&y.0));
        let trimmed = |k: usize, plane: &Plane, way: f32| {
            let normal = turns[k].inverse_transform_vector(&(plane.normal * way));
            let to_centre = plane.normal.dot(&hulls[k].centre.coords);
            let offset = way * (plane.offset - to_centre) - self.inset;
            let draft = HullDraft::of(&hulls[k].hull).trim(Plane { normal, offset })?;
            Some(draft.build())
        };
        ways.iter()
            .take(self.ways_tried)
            .find_map(|(_, plane)| Some([trimmed(0, plane, 1.0)?, trimmed(1, plane, -1.0)?]))
            .map_or(Parted::Not, Parted::By)
    }
}

/// A ball that holds a piece's hulls: its middle and its radius.
fn ball_round(piece: &BoulderHulls) -> (Vector3<f32>, f32) {
    let count = piece.hulls.len().max(1) as f32;
    let middle = piece
        .hulls
        .iter()
        .map(|h| h.centre.coords)
        .sum::<Vector3<f32>>()
        / count;
    let radius = piece
        .hulls
        .iter()
        .map(|h| (h.centre.coords - middle).norm() + h.hull.bounding_radius)
        .fold(0.0, f32::max);
    (middle, radius)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::convex_hull::cube_hull;

    fn piece(boxes: &[([f32; 3], [f32; 3])], turn: f32) -> BoulderHulls {
        BoulderHulls {
            hulls: boxes
                .iter()
                .map(|&(centre, half)| BoulderHull {
                    hull: cube_hull(half.into()),
                    centre: centre.into(),
                })
                .collect(),
            rotation: UnitQuaternion::from_euler_angles(0.0, turn, 0.0),
        }
    }

    fn overlap(a: &BoulderHulls, b: &BoulderHulls) -> bool {
        let placed = |piece: &BoulderHulls| -> Vec<(Isometry3<f32>, Arc<ConvexHull>)> {
            let turn = piece.rotation;
            let placed = |h: &BoulderHull| {
                let frame = Isometry3::from_parts(h.centre.coords.into(), turn);
                (frame, Arc::new(h.hull.clone()))
            };
            piece.hulls.iter().map(placed).collect()
        };
        let theirs = placed(b);
        placed(a).iter().any(|(fa, ha)| {
            theirs
                .iter()
                .any(|(fb, hb)| hulls_overlap((fa, ha), (fb, hb)))
        })
    }

    #[test]
    fn hulls_that_overlap_are_cut_back_to_a_plane_between_them() {
        let mut a = piece(&[([0.0; 3], [1.0; 3]), ([0.0, 3.0, 0.0], [1.0; 3])], 0.0);
        let mut b = piece(&[([1.8, 0.2, 0.1], [1.0; 3])], 0.3);
        assert!(overlap(&a, &b));
        let before = a.volume() + b.volume();
        HullParter::default().part(&mut [&mut a, &mut b]);
        assert!(!overlap(&a, &b));
        assert_eq!((a.hulls.len(), b.hulls.len()), (2, 1));
        assert!(a.volume() + b.volume() > 0.8 * before);
    }

    #[test]
    fn hulls_clear_of_each_other_are_left_as_they_are() {
        let mut a = piece(&[([0.0; 3], [1.0; 3])], 0.0);
        let mut b = piece(&[([2.1, 0.0, 0.0], [1.0; 3])], 0.0);
        HullParter::default().part(&mut [&mut a, &mut b]);
        for piece in [a, b] {
            assert!((piece.volume() - 8.0).abs() < 1e-4);
        }
    }
}
