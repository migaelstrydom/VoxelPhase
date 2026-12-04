//! Sweeps: a round section swept along a smooth path. Thorns, threads and
//! stems, too thin or too sharp to cut from clay's grid at any spacing a
//! creature can afford; a closed path makes a ring, a moulding, a rim.
//!
//! ```text
//!   path (points, each with a radius) ──smoothed──▶ stations along a curve
//!   station ──▶ a ring of vertices round it ──▶ a tube, capped at each end
//!                                               it does not come to a point,
//!                                               or joined end to start
//! ```
//!
//! Like clay, a sweep has no texture coordinates: its colour is given
//! along its length and rides on its vertices.

use std::f32::consts::TAU;

use nalgebra::{Vector2, Vector3, Vector4};

use super::measure::measured_deviation;
use super::meshing::{sagitta, Divisions, Shape};
use crate::model::{Detail, Mesh};
use crate::rendering::colour::Colour;
use crate::rendering::vertex::Vertex;

/// A radius below which an end of a sweep is a point and needs no cap, m.
const POINT: f32 = 1e-4;
/// The fewest sides round a sweep at its coarsest.
const LEAST_SIDES: u32 = 4;

/// Something long and round in section: a thorn, a thread, a stem, a ring.
#[derive(Clone, Debug)]
pub struct Sweep {
    /// The points it runs through, and its radius at each, m.
    path: Vec<(Vector3<f32>, f32)>,
    /// Whether it runs on from its last point back to its first.
    closed: bool,
    /// Divisions round it.
    sides: u32,
    /// Rings of vertices from one point of the path to the next.
    rings: u32,
    /// Its colour, as a shape.
    colour: Colour,
}

/// One ring of a sweep: where its middle is, the way the sweep runs
/// there, its radius, and how far along the sweep it is, 0 to 1.
struct Station {
    centre: Vector3<f32>,
    tangent: Vector3<f32>,
    radius: f32,
    along: f32,
}

impl Sweep {
    /// A sweep through `path`, curving smoothly from each point to the
    /// next: points, each with the sweep's radius there.
    pub fn through(path: Vec<(Vector3<f32>, f32)>) -> Self {
        Self {
            path,
            closed: false,
            sides: 8,
            rings: 4,
            colour: Colour::WHITE,
        }
    }

    /// A sweep round `path` and back to its start: a ring.
    pub fn closed(path: Vec<(Vector3<f32>, f32)>) -> Self {
        Self {
            closed: true,
            ..Self::through(path)
        }
    }

    /// In `colour`, as a shape.
    pub fn colour(mut self, colour: Colour) -> Self {
        self.colour = colour;
        self
    }

    /// With `sides` sides round it.
    pub fn sides(mut self, sides: u32) -> Self {
        self.sides = sides.max(3);
        self
    }

    /// With `rings` rings of vertices from one point of its path to the
    /// next.
    pub fn rings(mut self, rings: u32) -> Self {
        self.rings = rings.max(1);
        self
    }

    /// Lay the sweep onto `mesh`. `look` gives its colour (linear) and how
    /// open to the light it is (1 in the open) for a share of the way
    /// along it.
    pub fn lay(&self, mesh: &mut Mesh, look: impl Fn(f32) -> (Vector3<f32>, f32)) {
        let stations = self.stations();
        if stations.len() < 2 {
            return;
        }
        let sides = self.sides;
        let first = mesh.vertices.len() as u32;
        let vertex = |pos: Vector3<f32>, normal: Vector3<f32>, along: f32| {
            let (colour, open) = look(along);
            Vertex {
                pos,
                color: Vector4::new(colour.x, colour.y, colour.z, 1.0),
                tex_coords: Vector2::zeros(),
                normal,
                ao: open,
            }
        };

        // A side that keeps its place round the sweep as the sweep turns.
        let mut side = perpendicular(stations[0].tangent);
        let mut rims = Vec::with_capacity(stations.len());
        for (index, station) in stations.iter().enumerate() {
            side = (side - station.tangent * side.dot(&station.tangent))
                .try_normalize(1e-6)
                .unwrap_or_else(|| perpendicular(station.tangent));
            let other = station.tangent.cross(&side);
            // A sweep that narrows has its skin leaning toward its tip.
            let (before, after) = (
                &stations[index.saturating_sub(1)],
                &stations[(index + 1).min(stations.len() - 1)],
            );
            let run = (after.centre - before.centre).norm().max(1e-9);
            let taper = (after.radius - before.radius) / run;
            let rim: Vec<(Vector3<f32>, Vector3<f32>)> = (0..sides)
                .map(|step| {
                    let round = step as f32 / sides as f32 * TAU;
                    let out = side * round.cos() + other * round.sin();
                    (
                        station.centre + out * station.radius,
                        (out - station.tangent * taper).normalize(),
                    )
                })
                .collect();
            for (pos, normal) in &rim {
                mesh.vertices.push(vertex(*pos, *normal, station.along));
            }
            rims.push(rim);
        }
        let count = stations.len() as u32;
        let joins = if self.closed { count } else { count - 1 };
        for ring in 0..joins {
            let following = (ring + 1) % count;
            for step in 0..sides {
                let next = (step + 1) % sides;
                let (a, b) = (first + ring * sides + step, first + ring * sides + next);
                let (c, d) = (
                    first + following * sides + next,
                    first + following * sides + step,
                );
                mesh.indices.extend([a, b, d, b, c, d]);
            }
        }
        if self.closed {
            return;
        }

        // Each end that is not a point, closed flat.
        let ends = [(0, -1.0), (stations.len() - 1, 1.0)];
        for (index, facing) in ends {
            let station = &stations[index];
            if station.radius < POINT {
                continue;
            }
            let normal = station.tangent * facing;
            let middle = mesh.vertices.len() as u32;
            mesh.vertices
                .push(vertex(station.centre, normal, station.along));
            for (pos, _) in &rims[index] {
                mesh.vertices.push(vertex(*pos, normal, station.along));
            }
            for step in 0..sides {
                let (a, b) = (middle + 1 + step, middle + 1 + (step + 1) % sides);
                if facing > 0.0 {
                    mesh.indices.extend([middle, a, b]);
                } else {
                    mesh.indices.extend([middle, b, a]);
                }
            }
        }
    }

    /// The rings the sweep is skinned over, from its first point to its
    /// last.
    fn stations(&self) -> Vec<Station> {
        let points = &self.path;
        if points.len() < 2 {
            return Vec::new();
        }
        // The path carried on past each end, so the curve arrives straight.
        let at = |index: isize| -> (Vector3<f32>, f32) {
            let last = points.len() as isize - 1;
            if self.closed {
                points[index.rem_euclid(last + 1) as usize]
            } else if index < 0 {
                (points[0].0 * 2.0 - points[1].0, points[0].1)
            } else if index > last {
                let (end, before) = (points[last as usize], points[last as usize - 1]);
                (end.0 * 2.0 - before.0, end.1)
            } else {
                points[index as usize]
            }
        };
        let mut placed: Vec<(Vector3<f32>, f32)> = Vec::new();
        let spans = points.len() as isize - if self.closed { 0 } else { 1 };
        for span in 0..spans {
            let (p0, p1, p2, p3) = (at(span - 1), at(span), at(span + 1), at(span + 2));
            for step in 0..self.rings {
                let t = step as f32 / self.rings as f32;
                placed.push((
                    catmull_rom(p0.0, p1.0, p2.0, p3.0, t),
                    p1.1 + (p2.1 - p1.1) * t,
                ));
            }
        }
        if !self.closed {
            placed.push(points[points.len() - 1]);
        }

        let mut travelled = vec![0.0f32];
        for pair in placed.windows(2) {
            travelled.push(travelled[travelled.len() - 1] + (pair[1].0 - pair[0].0).norm());
        }
        let length = travelled[travelled.len() - 1].max(1e-9);
        let count = placed.len();
        (0..count)
            .map(|index| {
                let (before, after) = if self.closed {
                    (
                        placed[(index + count - 1) % count].0,
                        placed[(index + 1) % count].0,
                    )
                } else {
                    (
                        placed[index.saturating_sub(1)].0,
                        placed[(index + 1).min(count - 1)].0,
                    )
                };
                Station {
                    centre: placed[index].0,
                    tangent: (after - before)
                        .try_normalize(1e-9)
                        .unwrap_or_else(Vector3::y),
                    radius: placed[index].1.max(0.0),
                    along: travelled[index] / length,
                }
            })
            .collect()
    }
}

impl Sweep {
    /// Divisions round it at each detail.
    fn sides_by_detail(&self) -> Divisions {
        Divisions::new(self.sides, LEAST_SIDES)
    }

    /// Itself as made at `detail`: fewer sides, and fewer rings between
    /// the points of its path.
    fn at(&self, detail: Detail) -> Self {
        Self {
            sides: self.sides_by_detail().at(detail),
            rings: detail.count(self.rings, 1),
            ..self.clone()
        }
    }

    /// How far the middle of the sweep as made with `coarse` rings strays
    /// from its middle as made with its own: the most any of its own
    /// stations lies from the nearest span of the coarse ones.
    fn path_error(&self, coarse: &Self) -> f32 {
        let centres: Vec<Vector3<f32>> = coarse.stations().iter().map(|s| s.centre).collect();
        let spans = centres.len() - if self.closed { 0 } else { 1 };
        let span = |index: usize| (centres[index], centres[(index + 1) % centres.len()]);
        self.stations()
            .iter()
            .map(|station| {
                (0..spans)
                    .map(|index| distance_to_segment(station.centre, span(index)))
                    .fold(f32::MAX, f32::min)
            })
            .fold(0.0, f32::max)
    }
}

impl Shape for Sweep {
    fn mesh(&self, detail: Detail) -> Mesh {
        let colour = self.colour.to_vec4().xyz();
        let mut mesh = Mesh::default();
        self.at(detail).lay(&mut mesh, |_| (colour, 1.0));
        mesh
    }

    /// Measured on its own meshes: where it bends, the sag of its sides
    /// and the shortcut its middle takes compound on the outside of the
    /// bend by as much as the path is drawn to bend. Starts from the sag of
    /// its sides round its widest and how far its middle strays.
    fn deviation(&self, detail: Detail) -> f32 {
        if detail == Detail::FINEST {
            return 0.0;
        }
        let coarse = self.at(detail);
        let widest = self.path.iter().map(|point| point.1).fold(0.0, f32::max);
        let estimate = sagitta(widest, coarse.sides) + self.path_error(&coarse);
        measured_deviation(&self.mesh(detail), &self.mesh(Detail::FINEST), estimate)
    }

    fn coarsest(&self) -> Detail {
        let sides = self.sides_by_detail().coarsest();
        let mut rings = Detail::FINEST;
        while rings.count(self.rings, 1) > 1 {
            rings = rings.coarser();
        }
        sides.max(rings)
    }
}

/// How far `point` lies from the segment between the two ends of `span`.
fn distance_to_segment(point: Vector3<f32>, span: (Vector3<f32>, Vector3<f32>)) -> f32 {
    let (from, to) = span;
    let run = to - from;
    let along = (point - from).dot(&run) / run.norm_squared().max(1e-12);
    (point - (from + run * along.clamp(0.0, 1.0))).norm()
}

/// The point `t` of the way from `p1` to `p2` on the smooth curve through
/// all four.
fn catmull_rom(
    p0: Vector3<f32>,
    p1: Vector3<f32>,
    p2: Vector3<f32>,
    p3: Vector3<f32>,
    t: f32,
) -> Vector3<f32> {
    let (t2, t3) = (t * t, t * t * t);
    (p1 * 2.0
        + (p2 - p0) * t
        + (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3) * t2
        + (p1 * 3.0 - p0 - p2 * 3.0 + p3) * t3)
        * 0.5
}

/// Some unit vector square to `direction`.
fn perpendicular(direction: Vector3<f32>) -> Vector3<f32> {
    let aside = if direction.x.abs() < 0.8 {
        Vector3::x()
    } else {
        Vector3::y()
    };
    direction.cross(&aside).normalize()
}

#[cfg(test)]
mod tests {
    use std::f32::consts::PI;

    use rustc_hash::FxHashMap;

    use super::*;

    fn laid(sweep: &Sweep) -> Mesh {
        let mut mesh = Mesh::default();
        sweep.lay(&mut mesh, |along| (Vector3::repeat(along), 1.0));
        mesh
    }

    /// The volume a closed mesh encloses: positive if it faces outward.
    fn enclosed(mesh: &Mesh) -> f32 {
        let volumes = mesh.indices.chunks_exact(3).map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.vertices[i as usize].pos);
            a.dot(&b.cross(&c)) / 6.0
        });
        volumes.sum()
    }

    #[test]
    fn a_straight_sweep_is_a_capped_tube_facing_out() {
        let rod = Sweep::through(vec![
            (Vector3::new(1.0, 0.0, 0.0), 0.1),
            (Vector3::new(1.0, 2.0, 0.0), 0.1),
        ])
        .sides(24);
        let mesh = laid(&rod);
        let cylinder = PI * 0.1 * 0.1 * 2.0;
        let volume = enclosed(&mesh);
        assert!(
            (volume / cylinder - 1.0).abs() < 0.03,
            "{volume} m³ of {cylinder}"
        );
        // Its side looks straight out, and its far cap along it.
        let side = mesh.vertices[0];
        let out = (side.pos - Vector3::new(1.0, side.pos.y, 0.0)).normalize();
        assert!(side.normal.dot(&out) > 0.99);
        let cap = mesh.vertices.last().unwrap();
        assert!(cap.normal.y > 0.99 && (cap.pos.y - 2.0).abs() < 1e-5);
    }

    #[test]
    fn a_thorn_comes_to_a_point_and_is_coloured_along_its_length() {
        let thorn = Sweep::through(vec![
            (Vector3::zeros(), 0.05),
            (Vector3::new(0.0, 0.2, 0.05), 0.02),
            (Vector3::new(0.0, 0.3, 0.2), 0.0),
        ]);
        let mesh = laid(&thorn);
        let tip = mesh
            .vertices
            .iter()
            .max_by(|a, b| a.pos.z.total_cmp(&b.pos.z))
            .unwrap();
        assert!((tip.pos - Vector3::new(0.0, 0.3, 0.2)).norm() < 1e-4);
        assert!(tip.color.x > 0.99, "the tip is coloured {}", tip.color.x);
        assert!(mesh.vertices[0].color.x < 0.01);
        // Sealed: no edge is left with a triangle on one side only, but
        // for those round the point, where a ring has no size.
        let mut edges: FxHashMap<(u32, u32), u32> = FxHashMap::default();
        for t in mesh.indices.chunks_exact(3) {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *edges.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
        let open = edges
            .iter()
            .filter(|(_, shared)| **shared == 1)
            .filter(|((a, b), _)| {
                let length =
                    (mesh.vertices[*a as usize].pos - mesh.vertices[*b as usize].pos).norm();
                length > 1e-6
            })
            .count();
        // The root's cap is its own ring of vertices, so its rim is open
        // by the count though closed in space.
        assert_eq!(open, 2 * 8, "{open} open edges");
        assert!(enclosed(&mesh) > 0.0, "the thorn is inside out");
    }

    #[test]
    fn a_curling_tapered_sweep_is_honest_about_its_levels() {
        let curl = Sweep::through(vec![
            (Vector3::new(0.0, 0.0, 0.0), 0.03),
            (Vector3::new(0.1, 0.15, 0.0), 0.025),
            (Vector3::new(0.0, 0.3, 0.05), 0.015),
            (Vector3::new(-0.1, 0.35, 0.0), 0.0),
        ])
        .sides(16)
        .rings(8);
        crate::shape::measure::assert_honest(&curl);
    }

    #[test]
    fn a_ring_is_closed_and_honest_about_its_levels() {
        let round: Vec<(Vector3<f32>, f32)> = (0..12)
            .map(|step| {
                let angle = step as f32 / 12.0 * TAU;
                (Vector3::new(angle.cos(), 0.0, angle.sin()) * 0.3, 0.02)
            })
            .collect();
        let ring = Sweep::closed(round).sides(12).rings(4);
        let mesh = laid(&ring);
        assert_eq!(mesh.euler_characteristic(), 0, "a ring is a torus");
        assert!(enclosed(&mesh) > 0.0, "and faces out");
        crate::shape::measure::assert_honest(&ring);
    }
}
