//! A mesh welded for simplifying: corners at one position are one point;
//! the vertices at a point that differ in their attributes are its wedges,
//! as on either side of a seam. Each point is classed by what may collapse
//! it.

use std::collections::HashMap;

use crate::simplify::Mesh;

/// What a point is, for what may move it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PointKind {
    /// Inside a surface: a disc of triangles round it.
    Interior,
    /// On a surface's edge: a fan of triangles from one border edge to
    /// another. It may move only along the border.
    Border,
    /// Never moved: where seams meet, where surfaces touch, or on a border
    /// that is to be kept.
    Locked,
}

pub(crate) struct Topology {
    /// Each point's position, scaled so the mesh spans about one.
    pub points: Vec<[f64; 3]>,
    /// The point each wedge is at.
    pub wedge_point: Vec<u32>,
    /// The original vertex each wedge stands for.
    pub wedge_vertex: Vec<u32>,
    /// The wedges at each point.
    pub point_wedges: Vec<Vec<u32>>,
    /// Each triangle's corners, as wedges.
    pub triangles: Vec<[u32; 3]>,
    /// The triangles about each point.
    pub point_triangles: Vec<Vec<u32>>,
    pub kinds: Vec<PointKind>,
    /// Every edge between two points, once each.
    pub edges: Vec<(u32, u32)>,
    /// How far the mesh spans: points are in units of this.
    pub extent: f64,
}

impl Topology {
    pub fn new(mesh: &Mesh, attribute_count: usize, lock_border: bool) -> Self {
        let (least, extent) = span(mesh.positions);
        let mut point_of: HashMap<[u32; 3], u32> = HashMap::new();
        let mut wedge_of: HashMap<(u32, Vec<u32>), u32> = HashMap::new();
        let mut points = Vec::new();
        let mut wedge_point = Vec::new();
        let mut wedge_vertex = Vec::new();
        let mut vertex_wedge = Vec::with_capacity(mesh.positions.len());
        for (vertex, position) in mesh.positions.iter().enumerate() {
            let key = position.map(|v| if v == 0.0 { 0 } else { v.to_bits() });
            let point = *point_of.entry(key).or_insert_with(|| {
                points.push([0, 1, 2].map(|i| (position[i] as f64 - least[i]) / extent));
                points.len() as u32 - 1
            });
            let attributes =
                &mesh.attributes[vertex * attribute_count..(vertex + 1) * attribute_count];
            let bits = attributes.iter().map(|v| v.to_bits()).collect();
            let wedge = *wedge_of.entry((point, bits)).or_insert_with(|| {
                wedge_point.push(point);
                wedge_vertex.push(vertex as u32);
                wedge_point.len() as u32 - 1
            });
            vertex_wedge.push(wedge);
        }
        let mut point_wedges = vec![Vec::new(); points.len()];
        for (wedge, &point) in wedge_point.iter().enumerate() {
            point_wedges[point as usize].push(wedge as u32);
        }

        let mut triangles = Vec::with_capacity(mesh.indices.len() / 3);
        for corners in mesh.indices.chunks_exact(3) {
            let wedges = [0, 1, 2].map(|i| vertex_wedge[corners[i] as usize]);
            let [a, b, c] = wedges.map(|w| wedge_point[w as usize]);
            if a != b && b != c && c != a {
                triangles.push(wedges);
            }
        }
        let mut point_triangles = vec![Vec::new(); points.len()];
        let mut edge_count: HashMap<(u32, u32), u32> = HashMap::new();
        for (index, wedges) in triangles.iter().enumerate() {
            let corners = wedges.map(|w| wedge_point[w as usize]);
            for i in 0..3 {
                point_triangles[corners[i] as usize].push(index as u32);
                let (a, b) = (corners[i], corners[(i + 1) % 3]);
                *edge_count.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }

        let kinds = classify(&point_wedges, &point_triangles, &edge_count, lock_border);
        // Sorted, so that collapses that cost the same are made in the same
        // order every run, and a mesh always simplifies the same way.
        let mut edges: Vec<(u32, u32)> = edge_count.into_keys().collect();
        edges.sort_unstable();
        Self {
            points,
            wedge_point,
            wedge_vertex,
            point_wedges,
            triangles,
            point_triangles,
            kinds,
            edges,
            extent,
        }
    }
}

/// The least corner of `positions`' bounds, and their largest side (one if
/// they have none).
fn span(positions: &[[f32; 3]]) -> ([f64; 3], f64) {
    let mut least = [f64::MAX; 3];
    let mut most = [f64::MIN; 3];
    for position in positions {
        for i in 0..3 {
            least[i] = least[i].min(position[i] as f64);
            most[i] = most[i].max(position[i] as f64);
        }
    }
    if positions.is_empty() {
        return ([0.0; 3], 1.0);
    }
    let extent = (0..3).map(|i| most[i] - least[i]).fold(0.0, f64::max);
    (least, if extent > 0.0 { extent } else { 1.0 })
}

/// Each point's kind, from the wedges at it and the triangles and edges
/// about it.
fn classify(
    point_wedges: &[Vec<u32>],
    point_triangles: &[Vec<u32>],
    edge_count: &HashMap<(u32, u32), u32>,
    lock_border: bool,
) -> Vec<PointKind> {
    let points = point_wedges.len();
    let mut neighbours = vec![0u32; points];
    let mut borders = vec![0u32; points];
    let mut tangled = vec![false; points];
    for (&(a, b), &count) in edge_count {
        for p in [a, b] {
            neighbours[p as usize] += 1;
            borders[p as usize] += (count == 1) as u32;
            tangled[p as usize] |= count > 2;
        }
    }
    (0..points)
        .map(|p| {
            let triangles = point_triangles[p].len() as u32;
            let wedges = point_wedges[p].len();
            if tangled[p] || wedges > 2 {
                PointKind::Locked
            } else if borders[p] == 0 && neighbours[p] == triangles {
                PointKind::Interior
            } else if borders[p] == 2 && neighbours[p] == triangles + 1 && !lock_border {
                PointKind::Border
            } else {
                PointKind::Locked
            }
        })
        .collect()
}
