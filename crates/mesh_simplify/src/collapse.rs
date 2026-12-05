//! Collapsing edges: each point's and wedge's quadrics, every edge's
//! collapse costed in a heap, and the checks a collapse must pass before it
//! is made.
//!
//! A collapse of `a` onto `b` moves point `a` to `b`'s position; each wedge
//! at `a` becomes the wedge at `b` across a triangle the two share, so a
//! seam stays a seam and its two sides move together.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::quadric::{cross, dot, length, linear_field, sub, AttributeQuadric, Quadric};
use crate::topology::{PointKind, Topology};

/// How much more a border's own plane weighs than the surface's, so that a
/// border keeps its line.
const BORDER_WEIGHT: f64 = 10.0;

/// The least cosine between a triangle's facing before a collapse and
/// after: past this it has turned too far, or over.
const LEAST_TURN_COSINE: f64 = 0.2;

/// A collapse waiting in the heap, with the versions of its points it was
/// costed at: if either has changed since, its cost is stale.
#[derive(Clone, Copy, Debug)]
struct Candidate {
    cost: f64,
    from: u32,
    onto: u32,
    from_version: u32,
    onto_version: u32,
}

impl PartialEq for Candidate {
    fn eq(&self, other: &Self) -> bool {
        self.cost.total_cmp(&other.cost) == Ordering::Equal
    }
}

impl Eq for Candidate {}

impl PartialOrd for Candidate {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Candidate {
    /// Reversed, so the heap gives the cheapest first.
    fn cmp(&self, other: &Self) -> Ordering {
        other.cost.total_cmp(&self.cost)
    }
}

pub(crate) struct Collapser {
    topology: Topology,
    /// Each wedge's attributes, weighted.
    values: Vec<f64>,
    attribute_count: usize,
    point_quadrics: Vec<Quadric>,
    wedge_quadrics: Vec<AttributeQuadric>,
    point_alive: Vec<bool>,
    /// Whether each point is on a border, which a collapse never changes.
    on_border: Vec<bool>,
    triangle_alive: Vec<bool>,
    versions: Vec<u32>,
    heap: BinaryHeap<Candidate>,
    /// How many triangles are left.
    pub triangles: usize,
    /// The largest cost accepted, as a mean squared distance in the
    /// topology's units.
    pub worst: f64,
}

impl Collapser {
    /// Ready to collapse `topology`, whose wedge `w` has attribute `j`
    /// `attributes[vertex(w) * count + j]`, weighed by `weights[j]`.
    pub fn new(topology: Topology, attributes: &[f32], weights: &[f32]) -> Self {
        let count = weights.len();
        let values: Vec<f64> = topology
            .wedge_vertex
            .iter()
            .flat_map(|&vertex| {
                let at = vertex as usize * count;
                (0..count).map(move |j| attributes[at + j] as f64 * weights[j] as f64)
            })
            .collect();
        let points = topology.points.len();
        let mut collapser = Self {
            values,
            attribute_count: count,
            point_quadrics: vec![Quadric::default(); points],
            wedge_quadrics: vec![AttributeQuadric::zero(count); topology.wedge_point.len()],
            point_alive: vec![true; points],
            on_border: vec![false; points],
            triangle_alive: vec![true; topology.triangles.len()],
            versions: vec![0; points],
            heap: BinaryHeap::new(),
            triangles: topology.triangles.len(),
            worst: 0.0,
            topology,
        };
        collapser.gather_quadrics();
        for &(a, b) in &collapser.topology.edges {
            if collapser.is_border_edge(a, b) {
                collapser.on_border[a as usize] = true;
                collapser.on_border[b as usize] = true;
            }
        }
        for (a, b) in std::mem::take(&mut collapser.topology.edges) {
            collapser.push(a, b);
            collapser.push(b, a);
        }
        collapser
    }

    /// Collapses the cheapest edges until `target` triangles are left, or
    /// the next would cost more than `limit`; returns the triangles left,
    /// as the original vertices at their corners.
    pub fn run(mut self, target: usize, limit: f64) -> (Vec<u32>, f64) {
        while self.triangles > target {
            let Some(candidate) = self.heap.pop() else {
                break;
            };
            let (a, b) = (candidate.from as usize, candidate.onto as usize);
            if !self.point_alive[a]
                || !self.point_alive[b]
                || self.versions[a] != candidate.from_version
                || self.versions[b] != candidate.onto_version
            {
                continue;
            }
            if candidate.cost > limit {
                break;
            }
            let Some(mapping) = self.wedge_mapping(a, b) else {
                continue;
            };
            if !self.keeps_shape(a, b) {
                continue;
            }
            self.worst = self.worst.max(candidate.cost);
            self.collapse(a, b, &mapping);
        }
        let indices = self
            .topology
            .triangles
            .iter()
            .zip(&self.triangle_alive)
            .filter(|(_, &alive)| alive)
            .flat_map(|(wedges, _)| wedges.map(|w| self.topology.wedge_vertex[w as usize]))
            .collect();
        (indices, self.worst)
    }

    pub fn extent(&self) -> f64 {
        self.topology.extent
    }

    /// Each point's quadric from the planes of the triangles about it (and
    /// its borders' planes), and each wedge's from the fields its
    /// attributes follow across them, each triangle weighted by its area.
    fn gather_quadrics(&mut self) {
        let count = self.attribute_count;
        let mut fields = vec![([0.0; 3], 0.0); count];
        for t in 0..self.topology.triangles.len() {
            let wedges = self.topology.triangles[t];
            let points = wedges.map(|w| self.topology.wedge_point[w as usize]);
            let corners = points.map(|p| self.topology.points[p as usize]);
            let normal = cross(sub(corners[1], corners[0]), sub(corners[2], corners[0]));
            let doubled = length(normal);
            if doubled <= f64::EPSILON {
                continue;
            }
            let unit = normal.map(|v| v / doubled);
            let area = doubled * 0.5;
            let plane = Quadric::plane(unit, -dot(unit, corners[0]), area);
            for p in points {
                self.point_quadrics[p as usize].add(&plane);
            }
            for i in 0..3 {
                let (p, q) = (points[i], points[(i + 1) % 3]);
                if self.is_border_edge(p, q) {
                    let along = sub(corners[(i + 1) % 3], corners[i]);
                    let square = cross(along, unit);
                    let size = length(square);
                    if size > f64::EPSILON {
                        let square = square.map(|v| v / size);
                        let border = Quadric::plane(
                            square,
                            -dot(square, corners[i]),
                            dot(along, along) * BORDER_WEIGHT,
                        );
                        self.point_quadrics[p as usize].add(&border);
                        self.point_quadrics[q as usize].add(&border);
                    }
                }
            }
            if count == 0 {
                continue;
            }
            for (j, field) in fields.iter_mut().enumerate() {
                let values = wedges.map(|w| self.values[w as usize * count + j]);
                *field = linear_field(corners, values).unwrap_or(([0.0; 3], values[0]));
            }
            for w in wedges {
                self.wedge_quadrics[w as usize].add_triangle(&fields, area);
            }
        }
    }

    fn is_border_edge(&self, p: u32, q: u32) -> bool {
        self.shared(p as usize, q as usize).len() == 1
    }

    fn corners(&self, t: usize) -> [u32; 3] {
        self.topology.triangles[t].map(|w| self.topology.wedge_point[w as usize])
    }

    /// The live triangles about `a` that have `b` as a corner too.
    fn shared(&self, a: usize, b: usize) -> Vec<usize> {
        self.topology.point_triangles[a]
            .iter()
            .map(|&t| t as usize)
            .filter(|&t| self.triangle_alive[t] && self.corners(t).contains(&(b as u32)))
            .collect()
    }

    /// The points that share a live triangle with `p`.
    fn neighbours(&self, p: usize) -> Vec<u32> {
        let mut found: Vec<u32> = self.topology.point_triangles[p]
            .iter()
            .filter(|&&t| self.triangle_alive[t as usize])
            .flat_map(|&t| self.corners(t as usize))
            .filter(|&q| q as usize != p)
            .collect();
        found.sort_unstable();
        found.dedup();
        found
    }

    /// The wedge at `b` each wedge at `a` becomes, found across the
    /// triangles the two share; `None` if any has none or more than one
    /// (`a` would leave its seam), or `a` may not move onto `b`.
    fn wedge_mapping(&self, a: usize, b: usize) -> Option<Vec<(u32, u32)>> {
        let kind = self.topology.kinds[a];
        if kind == PointKind::Locked {
            return None;
        }
        let shared = self.shared(a, b);
        let along_border = shared.len() == 1;
        if shared.is_empty() || (kind == PointKind::Border) != along_border {
            return None;
        }
        let mut mapping = Vec::with_capacity(2);
        for &wa in &self.topology.point_wedges[a] {
            let mut onto = None;
            for &t in &shared {
                let wedges = self.topology.triangles[t];
                if !wedges.contains(&wa) {
                    continue;
                }
                let wb = *wedges
                    .iter()
                    .find(|&&w| self.topology.wedge_point[w as usize] as usize == b)?;
                if onto.is_some_and(|o| o != wb) {
                    return None;
                }
                onto = Some(wb);
            }
            mapping.push((wa, onto?));
        }
        Some(mapping)
    }

    /// Whether collapsing `a` onto `b` keeps the mesh's topology and turns
    /// no triangle over. Topology is kept by the link condition: the points
    /// next to both are just those across the edge, and no triangle would
    /// land on another. A border counts as joined to one point beyond it,
    /// so that two border points are next to each other through it, and a
    /// border edge has a triangle beyond it too: that keeps a border from
    /// being pinched shut or a last triangle from collapsing.
    fn keeps_shape(&self, a: usize, b: usize) -> bool {
        let shared = self.shared(a, b);
        let next_to_a = self.neighbours(a);
        let next_to_b = self.neighbours(b);
        let beyond = (self.on_border[a] && self.on_border[b]) as usize;
        let common = next_to_a
            .iter()
            .filter(|p| next_to_b.binary_search(p).is_ok())
            .count()
            + beyond;
        if common != shared.len() + (shared.len() == 1) as usize {
            return false;
        }
        if self.on_border[a] {
            let border_of_b: Vec<u32> = next_to_b
                .iter()
                .copied()
                .filter(|&x| self.is_border_edge(b as u32, x))
                .collect();
            let lands_on = next_to_a.iter().any(|&x| {
                x as usize != b && self.is_border_edge(a as u32, x) && border_of_b.contains(&x)
            });
            if lands_on {
                return false;
            }
        }
        let onto = self.topology.points[b];
        for &t in &self.topology.point_triangles[a] {
            let t = t as usize;
            if !self.triangle_alive[t] {
                continue;
            }
            let corners = self.corners(t);
            if corners.contains(&(b as u32)) {
                continue;
            }
            let others: Vec<u32> = corners
                .iter()
                .copied()
                .filter(|&p| p as usize != a)
                .collect();
            if self.topology.point_triangles[b].iter().any(|&u| {
                self.triangle_alive[u as usize] && {
                    let c = self.corners(u as usize);
                    c.contains(&others[0]) && c.contains(&others[1])
                }
            }) {
                return false;
            }
            let before = corners.map(|p| self.topology.points[p as usize]);
            let after = corners.map(|p| {
                if p as usize == a {
                    onto
                } else {
                    self.topology.points[p as usize]
                }
            });
            let facing = cross(sub(before[1], before[0]), sub(before[2], before[0]));
            let turned = cross(sub(after[1], after[0]), sub(after[2], after[0]));
            let (was, is) = (length(facing), length(turned));
            if is <= f64::EPSILON * was.max(f64::EPSILON)
                || dot(facing, turned) < LEAST_TURN_COSINE * was * is
            {
                return false;
            }
        }
        true
    }

    /// The cost of collapsing `a` onto `b`, as a mean squared distance:
    /// how far `b`'s position lies from the planes about both, and how far
    /// the wedges' attributes there lie from their fields.
    fn cost(&self, a: usize, b: usize, mapping: &[(u32, u32)]) -> f64 {
        let at = self.topology.points[b];
        let surface = self.point_quadrics[a].plus(&self.point_quadrics[b]);
        let mut error = surface.eval(at);
        let count = self.attribute_count;
        if count > 0 {
            for &(wa, wb) in mapping {
                let values = &self.values[wb as usize * count..(wb as usize + 1) * count];
                error += self.wedge_quadrics[wa as usize].eval_with(
                    &self.wedge_quadrics[wb as usize],
                    at,
                    values,
                );
            }
        }
        (error / surface.weight().max(f64::MIN_POSITIVE)).max(0.0)
    }

    fn push(&mut self, a: u32, b: u32) {
        let (from, onto) = (a as usize, b as usize);
        if let Some(mapping) = self.wedge_mapping(from, onto) {
            self.heap.push(Candidate {
                cost: self.cost(from, onto, &mapping),
                from: a,
                onto: b,
                from_version: self.versions[from],
                onto_version: self.versions[onto],
            });
        }
    }

    fn collapse(&mut self, a: usize, b: usize, mapping: &[(u32, u32)]) {
        let moved = std::mem::take(&mut self.topology.point_triangles[a]);
        for &t in &moved {
            let t = t as usize;
            if !self.triangle_alive[t] {
                continue;
            }
            if self.corners(t).contains(&(b as u32)) {
                self.triangle_alive[t] = false;
                self.triangles -= 1;
                continue;
            }
            for corner in self.topology.triangles[t].iter_mut() {
                if let Some(&(_, wb)) = mapping.iter().find(|(wa, _)| wa == corner) {
                    *corner = wb;
                }
            }
            self.topology.point_triangles[b].push(t as u32);
        }
        let alive = &self.triangle_alive;
        self.topology.point_triangles[b].retain(|&t| alive[t as usize]);
        let quadric = self.point_quadrics[a];
        self.point_quadrics[b].add(&quadric);
        for &(wa, wb) in mapping {
            let merged = self.wedge_quadrics[wa as usize].clone();
            self.wedge_quadrics[wb as usize].add(&merged);
        }
        self.point_alive[a] = false;
        self.versions[b] += 1;
        for n in self.neighbours(b) {
            self.push(n, b as u32);
            self.push(b as u32, n);
        }
    }
}
