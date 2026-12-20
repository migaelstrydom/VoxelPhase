//! The convex hull of a cloud of points, as triangles.
//!
//! For shapes sampled off a smooth form, where neighbouring faces are so
//! nearly flush that no tolerance on "flat" tells one from the next: the
//! hull is grown a point at a time, and a point is judged only against the
//! faces it can see, so nothing is ever merged.
//!
//! ```text
//!   tetrahedron of four far-flung points
//!     └─► each further point: the faces it sees, spreading from the one
//!         it is furthest outside ──► their horizon
//!           └─► those faces gone, a fan from the point to the horizon in their place
//! ```
//!
//! It works in f64, and a point within a hair of the hull (a billionth of
//! its size) counts as inside it.
//!
//! Points off a flat side (the rim of a cut face) lie a rounding either
//! side of its plane, and the slivers they make of it have planes that
//! rounding tilts: such a point can see faces it is not outside of. So a
//! point takes only the faces that hang together with the one it is
//! furthest outside, and is left out if their horizon is not one loop or
//! its fan would face inwards. Either says rounding and not its place made
//! it see them, and the hull holds it already to within that rounding. The
//! surface is then closed, and every face of it faces out, whatever the
//! points.

use nalgebra::Vector3;
use smallvec::SmallVec;

/// How far outside a face a point must be to be seen from it, as a share
/// of the cloud's size.
const SEEN: f64 = 1e-9;

/// A face of the hull as it grows: its corners, anticlockwise seen from
/// outside, and its plane.
struct Face {
    corners: [usize; 3],
    normal: Vector3<f64>,
    offset: f64,
    alive: bool,
}

impl Face {
    fn new(points: &[Vector3<f64>], corners: [usize; 3]) -> Self {
        let [a, b, c] = corners.map(|i| points[i]);
        let normal = (b - a).cross(&(c - a)).normalize();
        Self {
            corners,
            normal,
            offset: normal.dot(&a),
            alive: true,
        }
    }

    /// How far outside its plane `p` is.
    fn height(&self, p: &Vector3<f64>) -> f64 {
        self.normal.dot(p) - self.offset
    }
}

/// The convex hull of `points`: the points that are its corners, and its
/// faces as triples of indices into them, anticlockwise seen from outside.
/// `None` if the points do not enclose a volume.
pub fn convex_hull(points: &[Vector3<f32>]) -> Option<(Vec<Vector3<f32>>, Vec<[usize; 3]>)> {
    let cloud: Vec<Vector3<f64>> = points.iter().map(|p| p.cast::<f64>()).collect();
    let size = cloud
        .iter()
        .enumerate()
        .flat_map(|(k, p)| cloud[k + 1..].iter().map(move |q| (p - q).norm_squared()))
        .fold(0.0, f64::max)
        .sqrt();
    let seen = SEEN * size;
    let start = tetrahedron(&cloud, seen)?;
    let inside = start.iter().map(|&i| cloud[i]).sum::<Vector3<f64>>() / 4.0;

    let mut faces: Vec<Face> = Vec::new();
    // Which face each directed edge belongs to, among the living.
    let mut edges = Edges::new(cloud.len());
    let [a, b, c, d] = start;
    for corners in [[a, b, c], [a, b, d], [a, c, d], [b, c, d]] {
        add_face(&cloud, &inside, &mut faces, &mut edges, corners);
    }

    for point in 0..cloud.len() {
        if start.contains(&point) {
            continue;
        }
        let p = cloud[point];
        let sees = |f: usize| faces[f].alive && faces[f].height(&p) > seen;
        let Some((furthest, _)) = faces
            .iter()
            .enumerate()
            .filter(|(_, face)| face.alive)
            .map(|(f, face)| (f, face.height(&p)))
            .filter(|&(_, height)| height > seen)
            .max_by(|(_, one), (_, other)| one.total_cmp(other))
        else {
            continue;
        };
        // The faces it sees that hang together with that one, in the order
        // they were made.
        let mut seeing = vec![furthest];
        let mut next = 0;
        while next < seeing.len() {
            let [a, b, c] = faces[seeing[next]].corners;
            next += 1;
            for (from, to) in [(a, b), (b, c), (c, a)] {
                match edges.face((to, from)) {
                    Some(beyond) if sees(beyond) && !seeing.contains(&beyond) => {
                        seeing.push(beyond);
                    }
                    _ => {}
                }
            }
        }
        seeing.sort_unstable();
        // The horizon: edges of the faces it sees whose other side it does
        // not.
        let mut horizon = Vec::new();
        for &f in &seeing {
            let [a, b, c] = faces[f].corners;
            for (from, to) in [(a, b), (b, c), (c, a)] {
                let beyond = edges.face((to, from));
                if beyond.is_some_and(|other| !seeing.contains(&other)) {
                    horizon.push((from, to));
                }
            }
        }
        let folds = horizon
            .iter()
            .any(|&(from, to)| Face::new(&cloud, [from, to, point]).height(&inside) >= 0.0);
        if folds || !one_loop(&horizon) {
            continue;
        }
        for &f in &seeing {
            faces[f].alive = false;
            let [a, b, c] = faces[f].corners;
            for edge in [(a, b), (b, c), (c, a)] {
                edges.remove(edge);
            }
        }
        for (from, to) in horizon {
            add_face(&cloud, &inside, &mut faces, &mut edges, [from, to, point]);
        }
    }

    // Only the points the faces use, in the order first used.
    let mut kept = vec![usize::MAX; cloud.len()];
    let mut corners = Vec::new();
    let triangles = faces
        .iter()
        .filter(|face| face.alive)
        .map(|face| {
            face.corners.map(|i| {
                if kept[i] == usize::MAX {
                    kept[i] = corners.len();
                    corners.push(points[i]);
                }
                kept[i]
            })
        })
        .collect();
    Some((corners, triangles))
}

/// Whether `horizon`, directed edges, is one loop that passes through no
/// point twice.
fn one_loop(horizon: &[(usize, usize)]) -> bool {
    let Some(&(start, _)) = horizon.first() else {
        return false;
    };
    let twice = |k: usize| horizon[..k].iter().any(|edge| edge.0 == horizon[k].0);
    if (1..horizon.len()).any(twice) {
        return false;
    }
    let mut at = start;
    for step in 1..=horizon.len() {
        match horizon.iter().find(|edge| edge.0 == at) {
            Some(&(_, to)) => at = to,
            None => return false,
        }
        if at == start {
            return step == horizon.len();
        }
    }
    false
}

/// Which living face each directed edge belongs to, by the corner the edge
/// leaves: a corner has few, and to look through them is quicker than to hash.
struct Edges {
    leaving: Vec<SmallVec<[(usize, usize); 8]>>,
}

impl Edges {
    /// None yet, between `corners` corners.
    fn new(corners: usize) -> Self {
        Self {
            leaving: vec![SmallVec::new(); corners],
        }
    }

    fn face(&self, (from, to): (usize, usize)) -> Option<usize> {
        let mut leaving = self.leaving[from].iter();
        leaving.find(|edge| edge.0 == to).map(|edge| edge.1)
    }

    fn insert(&mut self, (from, to): (usize, usize), face: usize) {
        match self.leaving[from].iter_mut().find(|edge| edge.0 == to) {
            Some(edge) => edge.1 = face,
            None => self.leaving[from].push((to, face)),
        }
    }

    fn remove(&mut self, (from, to): (usize, usize)) {
        self.leaving[from].retain(|edge| edge.0 != to);
    }
}

/// Add a face on `corners` to `faces`, wound to face away from `inside`,
/// and its edges to `edges`.
fn add_face(
    cloud: &[Vector3<f64>],
    inside: &Vector3<f64>,
    faces: &mut Vec<Face>,
    edges: &mut Edges,
    corners: [usize; 3],
) {
    let mut face = Face::new(cloud, corners);
    if face.height(inside) > 0.0 {
        face = Face::new(cloud, [corners[0], corners[2], corners[1]]);
    }
    let index = faces.len();
    let [a, b, c] = face.corners;
    for edge in [(a, b), (b, c), (c, a)] {
        edges.insert(edge, index);
    }
    faces.push(face);
}

/// Four points of `cloud` that enclose a volume, as far apart as a quick
/// search finds them.
fn tetrahedron(cloud: &[Vector3<f64>], seen: f64) -> Option<[usize; 4]> {
    let farthest = |score: &dyn Fn(&Vector3<f64>) -> f64| {
        (0..cloud.len()).max_by(|&i, &j| score(&cloud[i]).total_cmp(&score(&cloud[j])))
    };
    let a = farthest(&|p| -p.x)?;
    let b = farthest(&|p| (p - cloud[a]).norm())?;
    let line = (cloud[b] - cloud[a]).try_normalize(seen)?;
    let c = farthest(&|p| {
        let off = p - cloud[a];
        (off - line * off.dot(&line)).norm()
    })?;
    let normal = (cloud[b] - cloud[a])
        .cross(&(cloud[c] - cloud[a]))
        .try_normalize(seen * seen)?;
    let d = farthest(&|p| normal.dot(&(p - cloud[a])).abs())?;
    (normal.dot(&(cloud[d] - cloud[a])).abs() > seen).then_some([a, b, c, d])
}

#[cfg(test)]
mod tests {
    use std::f32::consts::TAU;

    use rustc_hash::FxHashMap;

    use super::*;

    /// Every edge is shared by two faces, one each way round; every point
    /// is on or inside every face.
    fn assert_closed_and_convex(
        points: &[Vector3<f32>],
        corners: &[Vector3<f32>],
        faces: &[[usize; 3]],
    ) {
        let mut edges = FxHashMap::default();
        for face in faces {
            for k in 0..3 {
                *edges.entry((face[k], face[(k + 1) % 3])).or_insert(0) += 1;
            }
        }
        for (&(from, to), &count) in &edges {
            assert_eq!(
                count, 1,
                "edge ({from}, {to}) is used {count} times one way"
            );
            assert_eq!(
                edges.get(&(to, from)),
                Some(&1),
                "edge ({from}, {to}) is open"
            );
        }
        for face in faces {
            let [a, b, c] = face.map(|i| corners[i]);
            let normal = (b - a).cross(&(c - a)).normalize();
            for p in points {
                assert!(normal.dot(&(p - a)) < 1e-5, "{p:?} is outside a face");
            }
        }
    }

    /// A drum, 1 m tall, whose rims are regular 32-gons of radius 1 m with
    /// two more points inside each side, every point a rounding above or
    /// below its rim's plane.
    fn drum_with_rims_a_rounding_out_of_flat() -> Vec<Vector3<f32>> {
        let mut points = Vec::new();
        for (index, turn) in (0..96).map(|k| (k, k as f32 * TAU / 96.0)) {
            let out = 3.0e-7 * ((index * 7 % 5) as f32 - 2.0);
            let radius = 1.0 - 0.02 * (index % 3) as f32;
            points.push(Vector3::new(
                radius * turn.cos(),
                0.5 + out,
                radius * turn.sin(),
            ));
            points.push(Vector3::new(
                radius * turn.sin(),
                -0.5 - out,
                radius * turn.cos(),
            ));
        }
        points
    }

    /// The volume `faces` enclose, m³, having checked that they are a
    /// closed surface and that each faces away from `middle`.
    fn volume_of_a_closed_surface_facing_out(
        corners: &[Vector3<f32>],
        faces: &[[usize; 3]],
        middle: Vector3<f64>,
    ) -> f64 {
        let mut edges = FxHashMap::default();
        for face in faces {
            for k in 0..3 {
                *edges.entry((face[k], face[(k + 1) % 3])).or_insert(0) += 1;
            }
        }
        for (&(from, to), &count) in &edges {
            assert_eq!(count, 1, "edge ({from}, {to}) is used twice one way");
            assert!(
                edges.contains_key(&(to, from)),
                "edge ({from}, {to}) is open"
            );
        }
        faces
            .iter()
            .map(|face| {
                let [a, b, c] = face.map(|i| corners[i].cast::<f64>() - middle);
                let share = a.dot(&b.cross(&c)) / 6.0;
                assert!(share > 0.0, "a face faces the middle");
                share
            })
            .sum()
    }

    /// Seven corners of a tile cut from a dome's shell, three of them all
    /// but in a line along a cut edge: the sliver they make has a plane
    /// that rounding tilts, and a later point sees it from where it sees
    /// nothing else nearby.
    #[test]
    fn a_sliver_along_a_cut_edge_leaves_the_hull_closed() {
        let points = [
            Vector3::new(-1.1895018, 0.15541476, -0.46153566),
            Vector3::new(-1.2054415, 0.1660818, -0.4508686),
            Vector3::new(-1.2045444, 0.16074249, -0.45620793),
            Vector3::new(-1.2040435, 0.16042244, -0.45652798),
            Vector3::new(-0.90866435, 0.17474733, -0.44220307),
            Vector3::new(-0.82315254, 0.22371921, -0.8907949),
            Vector3::new(-0.6263253, 0.22371921, -0.6939677),
        ];
        let (corners, faces) = convex_hull(&points).unwrap();
        let middle = points.iter().sum::<Vector3<f32>>().cast::<f64>() / points.len() as f64;
        assert!(volume_of_a_closed_surface_facing_out(&corners, &faces, middle) > 0.0);
    }

    #[test]
    fn leaving_out_what_rounding_shows_a_point_leaves_out_no_corner() {
        let points = drum_with_rims_a_rounding_out_of_flat();
        let (corners, faces) = convex_hull(&points).unwrap();
        let volume = volume_of_a_closed_surface_facing_out(&corners, &faces, Vector3::zeros());
        // A prism on the 32-gon: a fold would lose or double some of it,
        // and a rim corner left out would lose a thousandth.
        let prism = 16.0 * (TAU as f64 / 32.0).sin();
        assert!(
            (volume - prism).abs() < 1.0e-4 * prism,
            "{volume} of {prism}"
        );
    }

    #[test]
    fn a_cube_with_points_inside_and_on_its_faces_is_its_eight_corners() {
        let mut points = Vec::new();
        for x in [-1.0, 1.0] {
            for y in [-1.0, 1.0] {
                for z in [-1.0, 1.0] {
                    points.push(Vector3::new(x, y, z));
                }
            }
        }
        points.push(Vector3::new(0.2, -0.3, 0.1));
        points.push(Vector3::new(1.0, 0.0, 0.0));
        points.push(Vector3::new(0.5, 1.0, 0.5));
        let (corners, faces) = convex_hull(&points).unwrap();
        assert_eq!(corners.len(), 8);
        assert_eq!(faces.len(), 12);
        assert_closed_and_convex(&points, &corners, &faces);
    }

    #[test]
    fn a_flattened_sphere_sampled_in_rings_is_closed_and_convex() {
        // Rings of a lens, nearly flush with one another near its rim:
        // where merging by flatness goes wrong.
        let mut points = Vec::new();
        for ring in 0..7 {
            let lat = -1.4 + 2.8 * ring as f32 / 6.0;
            for round in 0..20 {
                let lon = round as f32 / 20.0 * std::f32::consts::TAU;
                points.push(Vector3::new(
                    1.5 * lat.cos() * lon.sin(),
                    0.2 * lat.sin(),
                    2.0 * lat.cos() * lon.cos(),
                ));
            }
        }
        points.push(Vector3::new(0.0, 0.2, 0.0));
        points.push(Vector3::new(0.0, -0.2, 0.0));
        let (corners, faces) = convex_hull(&points).unwrap();
        assert_eq!(corners.len(), points.len());
        assert_eq!(faces.len(), 2 * corners.len() - 4);
        assert_closed_and_convex(&points, &corners, &faces);
    }

    #[test]
    fn points_on_a_plane_have_no_hull() {
        let points: Vec<Vector3<f32>> = (0..10)
            .map(|i| Vector3::new(i as f32, (i * i) as f32 * 0.1, 0.0))
            .collect();
        assert!(convex_hull(&points).is_none());
    }
}
