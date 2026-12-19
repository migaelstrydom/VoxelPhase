//! A surface of triangles in a collider's own frame: each triangle knows the
//! three across its edges, and a grid of cells finds those near a region.
//!
//! It is what a collider whose contact shape is not convex is made of. A
//! query for a region hands back a [`MeshPatch`], the same thing terrain's
//! queries give, so the routines that meet terrain's triangles meet these.
//!
//! ```text
//!   vertices + index triples ── welded by position ──▶ triangles, neighbours
//!   (its own, and any bordering it)                      │
//!                                      boxes ──▶ grid of cells
//!                                                        │
//!   region (world) + pose ──▶ region in the frame ──▶ overlapping ──▶ MeshPatch
//! ```
//!
//! A surface may be one tile of a larger one. It then carries the triangles
//! of its neighbours that border it, for reference only: its edges along the
//! seam have them for neighbours, and nothing else ever meets them.

use nalgebra::{Isometry3, Point3, Vector3};
use rustc_hash::FxHashMap;

use super::mesh_patch::{MeshPatch, PatchTriangle};
use super::{SurfaceId, Triangle, AABB};

/// The least area a triangle keeps, m²: a smaller one is nothing to touch.
const LEAST_AREA: f32 = 1e-10;

/// A cell's side as a multiple of the mean triangle box's longest side.
const CELL_PER_TRIANGLE: f32 = 2.0;

/// The most cells the grid holds per triangle: a surface spread thin over a
/// large box takes larger cells rather than a sea of empty ones.
const CELLS_PER_TRIANGLE: usize = 4;

/// A triangle of a surface to be made: its corners among the surface's
/// vertices, and the way the solid it is the skin of faces there.
#[derive(Debug, Clone, Copy)]
pub struct Facet {
    /// Its corners, wound outward.
    pub corners: [u32; 3],
    /// Its unit outward normal. A sliver cut from a larger face keeps that
    /// face's: its own corners are too near a line to say.
    pub normal: Vector3<f32>,
}

impl Facet {
    /// The triangle `corners` names among `vertices`, facing as they say: to
    /// be trusted only of one wider than they are placed to, as any is of a
    /// mesh whose near corners are welded.
    pub fn by_corners(vertices: &[Point3<f32>], corners: [u32; 3]) -> Self {
        let [a, b, c] = corners.map(|corner| vertices[corner as usize]);
        let normal = Triangle::new(a, b, c).normal_unnormalized();
        Self {
            corners,
            normal: normal.try_normalize(0.0).unwrap_or_else(Vector3::y),
        }
    }
}

/// Triangles in a collider's frame, with their edge neighbours and a grid
/// that finds those overlapping a region.
#[derive(Debug)]
pub struct TriangleSurface {
    /// The triangles, wound outward, in the collider's frame: its own, then
    /// those bordering it.
    triangles: Vec<Triangle>,
    /// How many of them are its own.
    own: usize,
    /// For each triangle's edges (v0→v1, v1→v2, v2→v0), the triangle that
    /// runs along the same two corners the other way; `None` for an open
    /// edge, or one not shared by exactly two triangles running it opposite
    /// ways.
    neighbours: Vec<[Option<u32>; 3]>,
    /// Each triangle's box, in the collider's frame.
    boxes: Vec<AABB>,
    /// The box round every triangle of its own, in the collider's frame.
    bounds: AABB,
    /// The farthest any corner lies from the collider's origin, m.
    reach: f32,
    /// Which triangles each cell's box reaches into.
    grid: CellGrid,
    /// What every triangle is made of.
    surface: SurfaceId,
}

impl TriangleSurface {
    /// The triangles `indices` names among `vertices`, in a collider's frame,
    /// wound outward, made of `surface`.
    ///
    /// Corners at the same position are one corner, so a mesh split at its
    /// seams for drawing still knows its neighbours across them. Triangles
    /// with no area are left out.
    pub fn new(vertices: &[Point3<f32>], indices: &[[u32; 3]], surface: SurfaceId) -> Self {
        let facets: Vec<Facet> = indices
            .iter()
            .map(|&corners| Facet::by_corners(vertices, corners))
            .collect();
        Self::bordered(vertices, &facets, &[], surface)
    }

    /// [`Self::new`] of `facets`, each facing the way it says, as a tile of a
    /// larger surface: `bordering` are its neighbours' triangles that meet
    /// it, which it runs on into.
    pub fn bordered(
        vertices: &[Point3<f32>],
        facets: &[Facet],
        bordering: &[Facet],
        surface: SurfaceId,
    ) -> Self {
        let welded = weld(vertices);
        let with_area = |facets: &[Facet]| -> Vec<([u32; 3], Triangle)> {
            facets
                .iter()
                .map(|facet| {
                    let corners = facet.corners.map(|corner| welded[corner as usize]);
                    let [a, b, c] = corners.map(|corner| vertices[corner as usize]);
                    (corners, Triangle::new(a, b, c).facing(facet.normal))
                })
                .filter(|(_, triangle)| 0.5 * triangle.normal_unnormalized().norm() > LEAST_AREA)
                .collect()
        };
        let mut kept = with_area(facets);
        let own = kept.len();
        kept.extend(with_area(bordering));
        let (kept, triangles): (Vec<[u32; 3]>, Vec<Triangle>) = kept.into_iter().unzip();
        let boxes: Vec<AABB> = triangles.iter().map(Triangle::aabb).collect();
        let bounds = boxes[..own]
            .iter()
            .copied()
            .reduce(|all, b| all.merged(&b))
            .unwrap_or_else(|| AABB::new(Point3::origin(), Point3::origin()));
        let reach = triangles[..own]
            .iter()
            .flat_map(|t| [t.v0, t.v1, t.v2])
            .map(|v| v.coords.norm())
            .fold(0.0, f32::max);
        Self {
            neighbours: neighbours(&kept, own),
            grid: CellGrid::new(&boxes, &bounds),
            triangles,
            own,
            boxes,
            bounds,
            reach,
            surface,
        }
    }

    /// How many triangles it has.
    pub fn len(&self) -> usize {
        self.own
    }

    /// Whether it has no triangles.
    pub fn is_empty(&self) -> bool {
        self.own == 0
    }

    /// The triangles, in the collider's frame.
    pub fn triangles(&self) -> &[Triangle] {
        &self.triangles[..self.own]
    }

    /// Its neighbours' triangles that meet it, for reference only.
    pub fn bordering(&self) -> &[Triangle] {
        &self.triangles[self.own..]
    }

    /// Each triangle's neighbours across its edges (v0→v1, v1→v2, v2→v0):
    /// one of its own, or, numbered on from those, of the bordering.
    pub fn neighbours(&self) -> &[[Option<u32>; 3]] {
        &self.neighbours[..self.own]
    }

    /// The box round every triangle, in the collider's frame.
    pub fn bounds(&self) -> &AABB {
        &self.bounds
    }

    /// The farthest any corner lies from the collider's origin, m.
    pub fn reach(&self) -> f32 {
        self.reach
    }

    /// What its triangles are made of.
    pub fn surface(&self) -> SurfaceId {
        self.surface
    }

    /// The triangles whose boxes overlap `region`, a box in the collider's
    /// frame, lowest index first.
    pub fn overlapping(&self, region: &AABB) -> Vec<u32> {
        let mut found = self.overlapping_or_bordering(region);
        found.truncate(self.own_among(&found));
        found
    }

    /// How many of `found`, lowest index first, are its own triangles.
    fn own_among(&self, found: &[u32]) -> usize {
        found.partition_point(|&index| (index as usize) < self.own)
    }

    /// [`Self::overlapping`], and the bordering triangles likewise.
    fn overlapping_or_bordering(&self, region: &AABB) -> Vec<u32> {
        if !self.bounds.intersects(region) {
            return Vec::new();
        }
        let mut found = self.grid.candidates(region);
        found.retain(|&index| self.boxes[index as usize].intersects(region));
        found
    }

    /// The triangles near `region`, a box in the world, for a collider placed
    /// at `pose`: those whose boxes overlap the region as the collider's frame
    /// sees it, carried into the world, lowest index first. What a cast or a
    /// ray reads, which meets triangles one at a time.
    ///
    /// The region turned into the collider's frame is the box round the
    /// turned box, so a turned collider may give a few triangles the world
    /// region misses.
    pub fn triangles_near(
        &self,
        region: &AABB,
        pose: &Isometry3<f32>,
    ) -> impl Iterator<Item = Triangle> + '_ {
        let pose = *pose;
        self.overlapping(&box_in_frame(region, &pose.inverse()))
            .into_iter()
            .map(move |index| placed(&self.triangles[index as usize], &pose))
    }

    /// [`Self::triangles_near`], each edge naming the triangle across it
    /// where that one is in the patch too, and the bordering triangles near it
    /// likewise: what contacts read.
    pub fn patch(&self, region: &AABB, pose: &Isometry3<f32>) -> MeshPatch {
        let found = self.overlapping_or_bordering(&box_in_frame(region, &pose.inverse()));
        let place: FxHashMap<u32, u32> = found
            .iter()
            .enumerate()
            .map(|(at, &index)| (index, at as u32))
            .collect();
        let in_patch = |&index: &u32| PatchTriangle {
            triangle: placed(&self.triangles[index as usize], pose),
            neighbors: self.neighbours[index as usize]
                .map(|across| across.and_then(|across| place.get(&across).copied())),
            surface: self.surface,
        };
        let (own, bordering) = found.split_at(self.own_among(&found));
        MeshPatch {
            triangles: own.iter().map(in_patch).collect(),
            bordering: bordering.iter().map(in_patch).collect(),
        }
    }
}

/// `triangle`, in a collider's frame, where the collider placed at `pose` has
/// it in the world.
fn placed(triangle: &Triangle, pose: &Isometry3<f32>) -> Triangle {
    Triangle::new(pose * triangle.v0, pose * triangle.v1, pose * triangle.v2)
        .facing(pose * triangle.normal())
}

/// The box round `region` carried by `frame`.
fn box_in_frame(region: &AABB, frame: &Isometry3<f32>) -> AABB {
    let centre = frame * region.center();
    let rotation = frame.rotation.to_rotation_matrix();
    let half = region.half_extents();
    let turned = Vector3::from_fn(|row, _| {
        (0..3)
            .map(|col| rotation[(row, col)].abs() * half[col])
            .sum()
    });
    AABB::from_center_half_extents(centre, turned)
}

/// For each vertex, the first vertex at the same position.
fn weld(vertices: &[Point3<f32>]) -> Vec<u32> {
    let mut first: FxHashMap<[u32; 3], u32> = FxHashMap::default();
    vertices
        .iter()
        .enumerate()
        .map(|(index, v)| {
            *first
                // Zero has two signs and is one place.
                .entry([v.x, v.y, v.z].map(|c| (c + 0.0).to_bits()))
                .or_insert(index as u32)
        })
        .collect()
}

/// For each triangle's edges, the triangle across it. The first `own` are one
/// surface and the rest border it: an edge of its own is linked within it if
/// it can be, whatever of the rest runs along the same corners.
fn neighbours(triangles: &[[u32; 3]], own: usize) -> Vec<[Option<u32>; 3]> {
    let mut linked = links(triangles);
    if own < triangles.len() {
        for (across, within) in linked.iter_mut().zip(links(&triangles[..own])) {
            *across = std::array::from_fn(|k| within[k].or(across[k]));
        }
    }
    linked
}

/// For each triangle's edges, the one triangle running along the same two
/// corners the other way. An edge that more than one triangle runs along in
/// either direction is not a manifold edge, and has no neighbour on any of
/// them.
fn links(triangles: &[[u32; 3]]) -> Vec<[Option<u32>; 3]> {
    let edge = |corners: &[u32; 3], k: usize| (corners[k], corners[(k + 1) % 3]);
    let mut along: FxHashMap<(u32, u32), Option<u32>> = FxHashMap::default();
    for (index, corners) in triangles.iter().enumerate() {
        for k in 0..3 {
            along
                .entry(edge(corners, k))
                .and_modify(|owner| *owner = None)
                .or_insert(Some(index as u32));
        }
    }
    triangles
        .iter()
        .map(|corners| {
            std::array::from_fn(|k| {
                let (a, b) = edge(corners, k);
                let manifold = along.get(&(a, b)).copied().flatten().is_some();
                along.get(&(b, a)).copied().flatten().filter(|_| manifold)
            })
        })
        .collect()
}

/// A uniform grid of cells over a surface's bounds, each listing the
/// triangles whose boxes reach into it.
#[derive(Debug)]
struct CellGrid {
    /// The corner of cell (0, 0, 0).
    origin: Point3<f32>,
    /// A cell's side, m.
    cell: f32,
    /// Cells along each axis.
    counts: [usize; 3],
    /// Where each cell's triangles start in `members`; one more entry than
    /// there are cells.
    starts: Vec<u32>,
    /// Every cell's triangles, cell by cell.
    members: Vec<u32>,
}

impl CellGrid {
    fn new(boxes: &[AABB], bounds: &AABB) -> Self {
        let size = bounds.size();
        let mean_side =
            boxes.iter().map(|b| b.size().amax()).sum::<f32>() / boxes.len().max(1) as f32;
        let most_cells = (CELLS_PER_TRIANGLE * boxes.len()).max(1) as f32;
        let mut cell = (CELL_PER_TRIANGLE * mean_side)
            .max(size.amax() / 1024.0)
            .max(1e-4);
        let cells = |cell: f32| size.map(|s| (s / cell).ceil().max(1.0)).product();
        if cells(cell) > most_cells {
            cell *= (cells(cell) / most_cells).cbrt();
        }
        let counts: [usize; 3] = std::array::from_fn(|k| (size[k] / cell).ceil().max(1.0) as usize);

        let mut grid = Self {
            origin: bounds.min,
            cell,
            counts,
            starts: Vec::new(),
            members: Vec::new(),
        };
        // Each cell's count goes in the slot after it; summed, each slot is
        // where its cell starts.
        let mut starts = vec![0u32; counts.iter().product::<usize>() + 1];
        for b in boxes {
            for slot in grid.slots(grid.span(b)) {
                starts[slot + 1] += 1;
            }
        }
        for slot in 1..starts.len() {
            starts[slot] += starts[slot - 1];
        }
        let mut next = starts.clone();
        let mut members = vec![0; *starts.last().unwrap_or(&0) as usize];
        for (index, b) in boxes.iter().enumerate() {
            for slot in grid.slots(grid.span(b)) {
                members[next[slot] as usize] = index as u32;
                next[slot] += 1;
            }
        }
        grid.starts = starts;
        grid.members = members;
        grid
    }

    /// The lowest and highest cells `region` reaches into, clamped to the
    /// grid.
    fn span(&self, region: &AABB) -> ([usize; 3], [usize; 3]) {
        let at = |p: f32, k: usize| {
            let cell = ((p - self.origin[k]) / self.cell).floor();
            cell.clamp(0.0, (self.counts[k] - 1) as f32) as usize
        };
        (
            std::array::from_fn(|k| at(region.min[k], k)),
            std::array::from_fn(|k| at(region.max[k], k)),
        )
    }

    /// The slots of the cells from `low` to `high`, inclusive.
    fn slots(&self, (low, high): ([usize; 3], [usize; 3])) -> impl Iterator<Item = usize> + '_ {
        let [nx, ny, _] = self.counts;
        (low[2]..=high[2]).flat_map(move |z| {
            (low[1]..=high[1])
                .flat_map(move |y| (low[0]..=high[0]).map(move |x| x + nx * (y + ny * z)))
        })
    }

    /// Every triangle listed in a cell `region` reaches into, each once,
    /// lowest index first.
    fn candidates(&self, region: &AABB) -> Vec<u32> {
        let mut found: Vec<u32> = self
            .slots(self.span(region))
            .flat_map(|slot| {
                &self.members[self.starts[slot] as usize..self.starts[slot + 1] as usize]
            })
            .copied()
            .collect();
        found.sort_unstable();
        found.dedup();
        found
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Translation3, UnitQuaternion};

    use super::*;

    /// A cube of half-side 1 about the origin, each face cut into `n` × `n`
    /// squares of two triangles, wound outward; each face has its own
    /// vertices, as a mesh split at its edges for drawing has.
    fn subdivided_cube(n: usize) -> (Vec<Point3<f32>>, Vec<[u32; 3]>) {
        let at = |i: usize| -1.0 + 2.0 * i as f32 / n as f32;
        let (mut vertices, mut indices) = (Vec::new(), Vec::new());
        for axis in 0..3 {
            for sign in [1.0f32, -1.0] {
                // u × v points along the face's outward normal.
                let (u, v) = if sign > 0.0 {
                    ((axis + 1) % 3, (axis + 2) % 3)
                } else {
                    ((axis + 2) % 3, (axis + 1) % 3)
                };
                let base = vertices.len() as u32;
                for j in 0..=n {
                    for i in 0..=n {
                        let mut p = Point3::origin();
                        p[axis] = sign;
                        p[u] = at(i);
                        p[v] = at(j);
                        vertices.push(p);
                    }
                }
                let corner = |i: usize, j: usize| base + (i + j * (n + 1)) as u32;
                for j in 0..n {
                    for i in 0..n {
                        let (a, b) = (corner(i, j), corner(i + 1, j));
                        let (c, d) = (corner(i + 1, j + 1), corner(i, j + 1));
                        indices.push([a, b, c]);
                        indices.push([a, c, d]);
                    }
                }
            }
        }
        (vertices, indices)
    }

    /// Every triangle whose box overlaps `region`, by looking at each.
    fn by_brute_force(surface: &TriangleSurface, region: &AABB) -> Vec<u32> {
        (0..surface.len() as u32)
            .filter(|&i| surface.triangles()[i as usize].aabb().intersects(region))
            .collect()
    }

    fn cube_surface(n: usize) -> TriangleSurface {
        let (vertices, indices) = subdivided_cube(n);
        TriangleSurface::new(&vertices, &indices, SurfaceId::UNSPECIFIED)
    }

    #[test]
    fn a_closed_surface_has_a_neighbour_across_every_edge_and_they_agree() {
        let surface = cube_surface(4);
        assert_eq!(surface.len(), 6 * 4 * 4 * 2);
        for (index, across) in surface.neighbours().iter().enumerate() {
            let triangle = &surface.triangles()[index];
            for (edge, other) in across.iter().enumerate() {
                let other = other.unwrap_or_else(|| panic!("triangle {index} edge {edge} open"));
                let (a, b) = triangle.edge(edge);
                let back = surface.neighbours()[other as usize]
                    .iter()
                    .position(|&n| n == Some(index as u32))
                    .expect("neighbours name each other");
                let (c, d) = surface.triangles()[other as usize].edge(back);
                assert_eq!((a, b), (d, c), "they share the edge, the other way round");
            }
        }
    }

    #[test]
    fn an_open_surface_has_no_neighbour_across_its_rim() {
        let (vertices, mut indices) = subdivided_cube(3);
        // The +X face is the first 18 triangles; without it, the 12 edges
        // round its hole are open.
        indices.drain(0..18);
        let surface = TriangleSurface::new(&vertices, &indices, SurfaceId::UNSPECIFIED);
        let open: Vec<(usize, usize)> = surface
            .neighbours()
            .iter()
            .enumerate()
            .flat_map(|(t, across)| {
                (0..3)
                    .filter(move |&e| across[e].is_none())
                    .map(move |e| (t, e))
            })
            .collect();
        assert_eq!(open.len(), 12);
        for (t, e) in open {
            let (a, b) = surface.triangles()[t].edge(e);
            assert!(
                a.x == 1.0 && b.x == 1.0,
                "an open edge on the rim: {a:?} {b:?}"
            );
        }
    }

    #[test]
    fn an_edge_shared_by_more_than_two_triangles_has_no_neighbour() {
        let vertices = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.5, 1.0, 0.0),
            Point3::new(0.5, -1.0, 0.0),
            Point3::new(0.5, 0.0, 1.0),
        ];
        // Three fins on the edge 0–1; two run it the same way.
        let indices = [[0, 1, 2], [1, 0, 3], [0, 1, 4]];
        let surface = TriangleSurface::new(&vertices, &indices, SurfaceId::UNSPECIFIED);
        assert!(surface.neighbours().iter().all(|n| n[0].is_none()));
    }

    #[test]
    fn triangles_with_no_area_are_left_out() {
        let vertices = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
        ];
        let surface =
            TriangleSurface::new(&vertices, &[[0, 1, 2], [0, 1, 3]], SurfaceId::UNSPECIFIED);
        assert_eq!(surface.len(), 1);
    }

    #[test]
    fn the_index_gives_exactly_the_triangles_overlapping_a_region() {
        let surface = cube_surface(6);
        let regions = [
            AABB::new(Point3::new(0.9, -0.2, -0.2), Point3::new(1.1, 0.2, 0.2)),
            AABB::new(Point3::new(-2.0, -2.0, -2.0), Point3::new(2.0, 2.0, 2.0)),
            AABB::new(Point3::new(-0.5, -0.5, -0.5), Point3::new(0.5, 0.5, 0.5)),
            AABB::new(Point3::new(0.95, 0.95, 0.95), Point3::new(1.5, 1.5, 1.5)),
            AABB::new(Point3::new(-1.0, 0.31, -3.0), Point3::new(-0.98, 0.4, 3.0)),
            AABB::new(Point3::new(3.0, 3.0, 3.0), Point3::new(4.0, 4.0, 4.0)),
        ];
        for region in &regions {
            assert_eq!(
                surface.overlapping(region),
                by_brute_force(&surface, region),
                "{region:?}"
            );
        }
        assert!(surface.overlapping(&regions[2]).is_empty(), "hollow inside");
        assert_eq!(surface.overlapping(&regions[1]).len(), surface.len());
    }

    #[test]
    fn its_bounds_and_reach_are_its_corners() {
        let surface = cube_surface(2);
        assert_eq!(surface.bounds().min, Point3::new(-1.0, -1.0, -1.0));
        assert_eq!(surface.bounds().max, Point3::new(1.0, 1.0, 1.0));
        assert!((surface.reach() - 3f32.sqrt()).abs() < 1e-6);
    }

    /// A patch carries its triangles into the world, and links within it
    /// only the neighbours it holds.
    #[test]
    fn a_patch_is_in_the_world_and_links_only_what_it_holds() {
        let surface = cube_surface(4);
        let pose = Isometry3::from_parts(
            Translation3::new(10.0, 2.0, -3.0),
            UnitQuaternion::from_euler_angles(0.0, 0.5, 0.0),
        );
        // Round the top face's middle, in the world.
        let middle = pose * Point3::new(0.0, 1.0, 0.0);
        let region = AABB::from_center_half_extents(middle, Vector3::new(0.3, 0.1, 0.3));
        let patch = surface.patch(&region, &pose);

        assert!(!patch.triangles.is_empty());
        for (index, pt) in patch.triangles.iter().enumerate() {
            let t = &pt.triangle;
            for v in [t.v0, t.v1, t.v2] {
                assert!((v.y - middle.y).abs() < 1e-5, "on the top face: {v:?}");
            }
            assert!(pt.triangle.normal().y > 0.999, "wound outward");
            for (edge, across) in pt.neighbors.iter().enumerate() {
                let Some(other) = across else { continue };
                let (a, b) = t.edge(edge);
                let o = &patch.triangles[*other as usize].triangle;
                let shares = (0..3).any(|k| {
                    let (c, d) = o.edge(k);
                    (a - d).norm() < 1e-5 && (b - c).norm() < 1e-5
                });
                assert!(shares, "triangle {index} edge {edge}");
            }
        }
        let linked = patch
            .triangles
            .iter()
            .flat_map(|pt| pt.neighbors)
            .filter(Option::is_some)
            .count();
        assert!(linked > 0, "neighbours inside the patch are linked");
        let rim = patch.triangles.len() * 3 - linked;
        assert!(rim > 0, "a patch cut from a closed surface has a rim");
    }

    /// The tops of two squares side by side, the second only bordering the
    /// first, and higher and farther out than anything of its own.
    #[test]
    fn what_borders_a_surface_is_known_across_its_seam_and_found_by_nothing() {
        let at = |x: f32, y: f32, z: f32| Point3::new(x, y, z);
        let vertices = [
            at(0.0, 0.0, 0.0),
            at(0.0, 0.0, 1.0),
            at(1.0, 0.0, 1.0),
            at(1.0, 0.0, 0.0),
            at(2.0, 1.0, 1.0),
            at(2.0, 1.0, 0.0),
        ];
        let surface = TriangleSurface::bordered(
            &vertices,
            &[[0, 1, 2], [0, 2, 3]].map(|corners| Facet::by_corners(&vertices, corners)),
            &[[3, 2, 4], [3, 4, 5]].map(|corners| Facet::by_corners(&vertices, corners)),
            SurfaceId::UNSPECIFIED,
        );
        assert_eq!((surface.len(), surface.bordering().len()), (2, 2));
        assert_eq!(surface.neighbours()[1], [Some(0), Some(2), None]);
        assert_eq!(surface.bounds().max, at(1.0, 0.0, 1.0));
        assert!((surface.reach() - 2f32.sqrt()).abs() < 1e-6);

        let everywhere = AABB::from_center_half_extents(Point3::origin(), Vector3::repeat(5.0));
        let stays = Isometry3::identity();
        assert_eq!(surface.overlapping(&everywhere), [0, 1]);
        assert_eq!(surface.triangles_near(&everywhere, &stays).count(), 2);
        let patch = surface.patch(&everywhere, &stays);
        assert_eq!((patch.triangles.len(), patch.bordering.len()), (2, 2));
        assert_eq!(
            patch.neighbour(2).triangle.v0,
            at(1.0, 0.0, 0.0),
            "numbered on from its own"
        );
    }
}
