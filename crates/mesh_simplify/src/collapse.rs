//! Collapsing edges: each point's and wedge's quadrics, every edge's
//! collapse costed in a heap, and the checks a collapse must pass before it
//! is made.
//!
//! A collapse of `a` onto `b` moves point `a` to `b`'s position; each wedge
//! at `a` becomes the wedge at `b` across a triangle the two share, so a
//! seam stays a seam and its two sides move together.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::quadric::{cross, dot, length, linear_field, sub, AttributeQuadrics, Quadric};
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

/// Up to two of something, held without allocating: the triangles on an
/// edge, the wedges at a point. More than two is never collapsed.
#[derive(Clone, Copy, Debug, Default)]
struct Pair<T: Copy + Default> {
    items: [T; 2],
    len: usize,
}

impl<T: Copy + Default> Pair<T> {
    /// Adds `item`; false if there were already two.
    fn push(&mut self, item: T) -> bool {
        if self.len == 2 {
            return false;
        }
        self.items[self.len] = item;
        self.len += 1;
        true
    }

    fn as_slice(&self) -> &[T] {
        &self.items[..self.len]
    }
}

/// The wedge at `b` each wedge at `a` becomes.
type Mapping = Pair<(u32, u32)>;

pub(crate) struct Collapser {
    topology: Topology,
    /// Each wedge's weighted attributes, the weightless left out.
    values: Vec<f64>,
    /// How many attributes are weighed.
    weighed: usize,
    /// Each wedge's normal, if the caller named one.
    wedge_normals: Vec<[f64; 3]>,
    point_quadrics: Vec<Quadric>,
    wedge_quadrics: AttributeQuadrics,
    point_alive: Vec<bool>,
    /// Whether each point is on a border, which a collapse never changes.
    on_border: Vec<bool>,
    triangle_alive: Vec<bool>,
    /// Each triangle's corners as points, kept beside its wedges as it is
    /// read far more often than they.
    triangle_points: Vec<[u32; 3]>,
    versions: Vec<u32>,
    heap: BinaryHeap<Candidate>,
    /// Reused for the points about a point.
    around_a: Vec<u32>,
    around_b: Vec<u32>,
    /// How many triangles are left.
    pub triangles: usize,
    /// The largest cost accepted, as a mean squared distance in the
    /// topology's units.
    pub worst: f64,
}

impl Collapser {
    /// Ready to collapse `topology`, whose wedge `w` has attribute `j`
    /// `attributes[vertex(w) * count + j]`, weighed by `weights[j]`.
    /// If `normals` names one, attributes `normals..normals + 3` are each
    /// vertex's normal, which no triangle may be left facing away from.
    pub fn new(
        topology: Topology,
        attributes: &[f32],
        weights: &[f32],
        normals: Option<usize>,
    ) -> Self {
        let count = weights.len();
        let wedge_normals: Vec<[f64; 3]> = normals.map_or_else(Vec::new, |at| {
            topology
                .wedge_vertex
                .iter()
                .map(|&vertex| {
                    let first = vertex as usize * count + at;
                    [0, 1, 2].map(|i| attributes[first + i] as f64)
                })
                .collect()
        });
        let weighed: Vec<(usize, f64)> = weights
            .iter()
            .enumerate()
            .filter(|(_, &w)| w != 0.0)
            .map(|(j, &w)| (j, w as f64))
            .collect();
        let values: Vec<f64> = topology
            .wedge_vertex
            .iter()
            .flat_map(|&vertex| {
                let at = vertex as usize * count;
                weighed
                    .iter()
                    .map(move |&(j, weight)| attributes[at + j] as f64 * weight)
            })
            .collect();
        let points = topology.points.len();
        let wedges = topology.wedge_point.len();
        let mut collapser = Self {
            values,
            weighed: weighed.len(),
            wedge_normals,
            point_quadrics: vec![Quadric::default(); points],
            wedge_quadrics: AttributeQuadrics::new(wedges, weighed.len()),
            point_alive: vec![true; points],
            on_border: vec![false; points],
            triangle_alive: vec![true; topology.triangles.len()],
            triangle_points: topology
                .triangles
                .iter()
                .map(|wedges| wedges.map(|w| topology.wedge_point[w as usize]))
                .collect(),
            versions: vec![0; points],
            heap: BinaryHeap::new(),
            around_a: Vec::new(),
            around_b: Vec::new(),
            triangles: topology.triangles.len(),
            worst: 0.0,
            topology,
        };
        for &(a, b) in &collapser.topology.edges {
            if collapser.shared(a as usize, b as usize).len == 1 {
                collapser.on_border[a as usize] = true;
                collapser.on_border[b as usize] = true;
            }
        }
        collapser.gather_quadrics();
        let edges = std::mem::take(&mut collapser.topology.edges);
        collapser.heap.reserve(edges.len() * 2);
        for (a, b) in edges {
            collapser.push(a, b);
        }
        collapser
    }

    /// Collapses the cheapest edges until `target` triangles are left, or
    /// the next would cost more than `limit`. A later run with a higher limit
    /// carries on from there, and leaves what it would have left from the
    /// start.
    pub fn run(&mut self, target: usize, limit: f64) {
        while self.triangles > target {
            let Some(&candidate) = self.heap.peek() else {
                break;
            };
            let (a, b) = (candidate.from as usize, candidate.onto as usize);
            if !self.point_alive[a]
                || !self.point_alive[b]
                || self.versions[a] != candidate.from_version
                || self.versions[b] != candidate.onto_version
            {
                self.heap.pop();
                continue;
            }
            if candidate.cost > limit {
                break;
            }
            self.heap.pop();
            let Some(mapping) = self.wedge_mapping(a, b) else {
                continue;
            };
            if !self.keeps_shape(a, b, &mapping) {
                continue;
            }
            self.worst = self.worst.max(candidate.cost);
            self.collapse(a, b, &mapping);
        }
    }

    /// The triangles left, as the original vertices at their corners.
    pub fn indices(&self) -> Vec<u32> {
        self.topology
            .triangles
            .iter()
            .zip(&self.triangle_alive)
            .filter(|(_, &alive)| alive)
            .flat_map(|(wedges, _)| wedges.map(|w| self.topology.wedge_vertex[w as usize]))
            .collect()
    }

    pub fn extent(&self) -> f64 {
        self.topology.extent
    }

    /// Each point's quadric from the planes of the triangles about it (and
    /// its borders' planes), and each wedge's from the fields its
    /// attributes follow across them, each triangle weighted by its area.
    fn gather_quadrics(&mut self) {
        let count = self.weighed;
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
                let (p, q) = (points[i] as usize, points[(i + 1) % 3] as usize);
                if !(self.on_border[p] && self.on_border[q]) || self.shared(p, q).len != 1 {
                    continue;
                }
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
                    self.point_quadrics[p].add(&border);
                    self.point_quadrics[q].add(&border);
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
                self.wedge_quadrics.add_triangle(w as usize, &fields, area);
            }
        }
    }

    fn corners(&self, t: usize) -> [u32; 3] {
        self.triangle_points[t]
    }

    /// The live triangles about `a` that have `b` as a corner too; a length
    /// of three if there are more than two.
    fn shared(&self, a: usize, b: usize) -> Pair<u32> {
        let mut shared = Pair::default();
        for &t in &self.topology.point_triangles[a] {
            if self.triangle_alive[t as usize]
                && self.corners(t as usize).contains(&(b as u32))
                && !shared.push(t)
            {
                shared.len = 3;
                break;
            }
        }
        shared
    }

    /// The points that share a live triangle with `p`, sorted, into `out`.
    fn neighbours_into(&self, p: usize, out: &mut Vec<u32>) {
        out.clear();
        for &t in &self.topology.point_triangles[p] {
            if self.triangle_alive[t as usize] {
                out.extend(
                    self.corners(t as usize)
                        .into_iter()
                        .filter(|&q| q as usize != p),
                );
            }
        }
        out.sort_unstable();
        out.dedup();
    }

    /// The wedge at `b` each wedge at `a` becomes, found across the
    /// triangles the two share; `None` if any has none or more than one
    /// (`a` would leave its seam), or `a` may not move onto `b`.
    fn wedge_mapping(&self, a: usize, b: usize) -> Option<Mapping> {
        let kind = self.topology.kinds[a];
        if kind == PointKind::Locked {
            return None;
        }
        let shared = self.shared(a, b);
        if shared.len == 0 || shared.len > 2 || (kind == PointKind::Border) != (shared.len == 1) {
            return None;
        }
        let mut mapping = Mapping::default();
        for &wa in &self.topology.point_wedges[a] {
            let mut onto = None;
            for &t in shared.as_slice() {
                let wedges = self.topology.triangles[t as usize];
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
            if !mapping.push((wa, onto?)) {
                return None;
            }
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
    fn keeps_shape(&mut self, a: usize, b: usize, mapping: &Mapping) -> bool {
        let shared = self.shared(a, b).len;
        let (mut next_to_a, mut next_to_b) = (
            std::mem::take(&mut self.around_a),
            std::mem::take(&mut self.around_b),
        );
        self.neighbours_into(a, &mut next_to_a);
        self.neighbours_into(b, &mut next_to_b);
        let keeps = self.link_holds(a, b, shared, &next_to_a, &next_to_b)
            && self.turns_nothing_over(a, b, mapping);
        self.around_a = next_to_a;
        self.around_b = next_to_b;
        keeps
    }

    fn link_holds(
        &self,
        a: usize,
        b: usize,
        shared: usize,
        next_to_a: &[u32],
        next_to_b: &[u32],
    ) -> bool {
        let beyond = (self.on_border[a] && self.on_border[b]) as usize;
        let common = next_to_a
            .iter()
            .filter(|p| next_to_b.binary_search(p).is_ok())
            .count()
            + beyond;
        if common != shared + (shared == 1) as usize {
            return false;
        }
        if self.on_border[a] {
            let lands_on = next_to_a.iter().any(|&x| {
                x as usize != b
                    && self.on_border[x as usize]
                    && next_to_b.binary_search(&x).is_ok()
                    && self.shared(a, x as usize).len == 1
                    && self.shared(b, x as usize).len == 1
            });
            if lands_on {
                return false;
            }
        }
        for &t in &self.topology.point_triangles[a] {
            let t = t as usize;
            if !self.triangle_alive[t] {
                continue;
            }
            let corners = self.corners(t);
            if corners.contains(&(b as u32)) {
                continue;
            }
            let mut others = corners.into_iter().filter(|&p| p as usize != a);
            let (x, y) = (others.next().unwrap_or(0), others.next().unwrap_or(0));
            let duplicate = self.topology.point_triangles[b].iter().any(|&u| {
                self.triangle_alive[u as usize] && {
                    let c = self.corners(u as usize);
                    c.contains(&x) && c.contains(&y)
                }
            });
            if duplicate {
                return false;
            }
        }
        true
    }

    /// Whether every triangle about `a` but those it shares with `b` faces
    /// within [`LEAST_TURN_COSINE`] of the way it did, with `a` moved to `b`,
    /// and not away from any of its corners' normals, if they are known.
    fn turns_nothing_over(&self, a: usize, b: usize, mapping: &Mapping) -> bool {
        let onto = self.topology.points[b];
        self.topology.point_triangles[a].iter().all(|&t| {
            let t = t as usize;
            if !self.triangle_alive[t] {
                return true;
            }
            let corners = self.corners(t);
            if corners.contains(&(b as u32)) {
                return true;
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
            self.wedge_normals.is_empty()
                || self.topology.triangles[t].iter().all(|&w| {
                    let w = mapping
                        .as_slice()
                        .iter()
                        .find(|(wa, _)| *wa == w)
                        .map_or(w, |&(_, wb)| wb);
                    dot(turned, self.wedge_normals[w as usize]) > 0.0
                })
        })
    }

    /// The cost of collapsing `a` onto `b`, as a mean squared distance:
    /// how far `b`'s position lies from the planes about both, and how far
    /// the wedges' attributes there lie from their fields.
    fn cost(&self, a: usize, b: usize, mapping: &Mapping) -> f64 {
        let at = self.topology.points[b];
        let surface = self.point_quadrics[a].plus(&self.point_quadrics[b]);
        let mut error = surface.eval(at);
        let count = self.weighed;
        if count > 0 {
            for &(wa, wb) in mapping.as_slice() {
                let (wa, wb) = (wa as usize, wb as usize);
                let values = &self.values[wb * count..(wb + 1) * count];
                error += self.wedge_quadrics.eval_pair(wa, wb, at, values);
            }
        }
        (error / surface.weight().max(f64::MIN_POSITIVE)).max(0.0)
    }

    /// Costs collapsing the edge between `a` and `b` either way, and
    /// queues the cheaper way that may be made.
    fn push(&mut self, a: u32, b: u32) {
        let costed = |from: u32, onto: u32| {
            let (f, o) = (from as usize, onto as usize);
            self.wedge_mapping(f, o).map(|mapping| Candidate {
                cost: self.cost(f, o, &mapping),
                from,
                onto,
                from_version: self.versions[f],
                onto_version: self.versions[o],
            })
        };
        let cheaper = match (costed(a, b), costed(b, a)) {
            (Some(x), Some(y)) => Some(if y.cost < x.cost { y } else { x }),
            (x, y) => x.or(y),
        };
        if let Some(candidate) = cheaper {
            self.heap.push(candidate);
        }
    }

    fn collapse(&mut self, a: usize, b: usize, mapping: &Mapping) {
        let moved = std::mem::take(&mut self.topology.point_triangles[a]);
        let mut across = Pair::<u32>::default();
        for &t in &moved {
            let t = t as usize;
            if !self.triangle_alive[t] {
                continue;
            }
            let corners = self.corners(t);
            if corners.contains(&(b as u32)) {
                self.triangle_alive[t] = false;
                self.triangles -= 1;
                if let Some(&x) = corners
                    .iter()
                    .find(|&&p| p as usize != a && p as usize != b)
                {
                    across.push(x);
                }
                continue;
            }
            for corner in self.topology.triangles[t].iter_mut() {
                if let Some(&(_, wb)) = mapping.as_slice().iter().find(|(wa, _)| wa == corner) {
                    *corner = wb;
                }
            }
            for corner in self.triangle_points[t].iter_mut() {
                if *corner as usize == a {
                    *corner = b as u32;
                }
            }
            self.topology.point_triangles[b].push(t as u32);
        }
        let alive = &self.triangle_alive;
        self.topology.point_triangles[b].retain(|&t| alive[t as usize]);
        for &x in across.as_slice() {
            self.topology.point_triangles[x as usize].retain(|&t| alive[t as usize]);
        }
        let quadric = self.point_quadrics[a];
        self.point_quadrics[b].add(&quadric);
        for &(wa, wb) in mapping.as_slice() {
            self.wedge_quadrics.merge(wa as usize, wb as usize);
        }
        self.point_alive[a] = false;
        self.versions[b] += 1;
        let mut around = std::mem::take(&mut self.around_b);
        self.neighbours_into(b, &mut around);
        for &n in &around {
            self.push(n, b as u32);
        }
        self.around_b = around;
    }
}
