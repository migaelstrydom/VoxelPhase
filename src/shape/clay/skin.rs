//! A form's skin: a mesh cut from a grid of its distances, shaded and
//! coloured vertex by vertex.

use nalgebra::{Vector2, Vector3, Vector4};
use rayon::prelude::*;
use rustc_hash::FxHashMap;

use super::{Clay, Relief};
use crate::model::{Detail, Mesh, MeshPrimitive};
use crate::rendering::material::MaterialId;
use crate::rendering::vertex::Vertex;
use crate::shape::Shape;

/// Cells of the coarse grid that finds where the surface is, to a side, in
/// cells of the grid the skin is cut from.
const COARSE: usize = 4;

/// Most samples a skin's grid may hold: past this the spacing is opened up.
const MOST_SAMPLES: usize = 60_000_000;

/// Distances along the normal at which a vertex's occlusion is judged, in
/// cells of the finest grid the form is skinned at (whatever detail it is
/// made at), and how much of the light a wholly closed-in vertex keeps.
const OCCLUSION_REACH: [f32; 4] = [1.5, 3.0, 6.0, 12.0];
const OCCLUSION_FLOOR: f32 = 0.25;

/// Pieces of a skin fewer than this many cells of its grain across are
/// specks, dropped.
const SPECK_CELLS: f32 = 3.0;

impl Clay {
    /// The form's skin, cut from a grid of about `spacing` metres, in
    /// `material`. Finer is smoother and carries more painted detail, at
    /// four times the triangles for half the spacing.
    pub fn skin(&self, spacing: f32, material: MaterialId) -> MeshPrimitive {
        MeshPrimitive::new(self.skinned(spacing, Detail::FINEST), material)
    }

    /// Its skin, cut from a grid of `spacing` metres coarsened by `detail`,
    /// but shaded as at `spacing`, so that its occlusion reaches as far and
    /// it darkens in the same places.
    fn skinned(&self, spacing: f32, detail: Detail) -> Mesh {
        let (low, high) = self.bounds();
        let extent = high - low;
        let cells = |h: f32| extent.map(|side| (side / h).ceil() as usize + 2 * COARSE);
        // Opened up if the grid would be too big to hold.
        let opened = |mut h: f32| {
            while cells(h).iter().map(|n| n + 1).product::<usize>() > MOST_SAMPLES {
                h *= 1.15;
            }
            h
        };
        let h = opened(detail.grain(spacing));
        let shading_cell = opened(spacing);
        // Whole coarse cells, with one to spare all round.
        let dims = cells(h).map(|n| n.div_ceil(COARSE) * COARSE);
        let origin = low - Vector3::repeat(COARSE as f32 * h);
        let grid = Grid { origin, h, dims };
        let samples = grid.sample(self);
        let (positions, indices) = grid.net(&samples);

        let vertices: Vec<Vertex> = positions
            .par_iter()
            .map(|&pos| {
                let step = 0.5 * h;
                let slope = |axis: Vector3<f32>| {
                    self.distance(pos + axis * step) - self.distance(pos - axis * step)
                };
                let normal = Vector3::new(
                    slope(Vector3::x()),
                    slope(Vector3::y()),
                    slope(Vector3::z()),
                )
                .try_normalize(1e-12)
                .unwrap_or_else(Vector3::y);
                // Open where the field grows as fast as the distance walked
                // out along the normal; closed in where something else is
                // met on the way.
                let mut closed = 0.0;
                let mut weight = 0.0;
                for (step, cells) in OCCLUSION_REACH.iter().enumerate() {
                    let reach = cells * shading_cell;
                    let w = 0.5f32.powi(step as i32);
                    closed +=
                        w * (1.0 - self.distance(pos + normal * reach) / reach).clamp(0.0, 1.0);
                    weight += w;
                }
                let colour = self.colour(pos);
                Vertex {
                    pos,
                    color: Vector4::new(colour.x, colour.y, colour.z, 1.0),
                    tex_coords: Vector2::zeros(),
                    normal,
                    ao: 1.0 - (1.0 - OCCLUSION_FLOOR) * closed / weight,
                }
            })
            .collect();
        Mesh::new(vertices, indices)
    }
}

impl Shape for Clay {
    /// Its skin, without specks smaller than [`SPECK_CELLS`] of its grain.
    fn mesh(&self) -> Mesh {
        self.skinned(self.spacing(), self.coarser)
            .without_specks(SPECK_CELLS * self.spacing())
    }
}

/// A cell of the grid a skin is cut from, by the indices of its low corner.
type Cell = (usize, usize, usize);

/// The grid a skin is cut from.
struct Grid {
    /// Its low corner.
    origin: Vector3<f32>,
    /// The side of a cell, m.
    h: f32,
    /// Cells along each axis: a whole number of coarse cells.
    dims: Vector3<usize>,
}

impl Grid {
    fn point(&self, x: usize, y: usize, z: usize) -> Vector3<f32> {
        self.origin + Vector3::new(x as f32, y as f32, z as f32) * self.h
    }

    /// Samples along x and y, and in a slab of constant z.
    fn row(&self) -> usize {
        self.dims.x + 1
    }

    fn slab(&self) -> usize {
        self.row() * (self.dims.y + 1)
    }

    /// The form's distance at every point of the grid, exact wherever the
    /// surface is near and merely of the right sign elsewhere.
    fn sample(&self, clay: &Clay) -> Vec<f32> {
        // The coarse grid first: a coarse cell can hold surface only if a
        // corner of it is within its own diagonal of the surface.
        let coarse = self.dims.map(|n| n / COARSE);
        let coarse_row = coarse.x + 1;
        let coarse_slab = coarse_row * (coarse.y + 1);
        let stride = COARSE as f32 * self.h;
        let coarse_samples: Vec<f32> = (0..coarse_slab * (coarse.z + 1))
            .into_par_iter()
            .map(|index| {
                let (x, y, z) = (
                    index % coarse_row,
                    (index % coarse_slab) / coarse_row,
                    index / coarse_slab,
                );
                clay.distance(self.origin + Vector3::new(x as f32, y as f32, z as f32) * stride)
            })
            .collect();
        // The field changes by at most `steep` to the metre, so a corner
        // further than this from zero has no surface in its cell.
        let steep = 1.0 + clay.relief.iter().map(Relief::steepness).sum::<f32>();
        let swell: f32 = clay.relief.iter().map(Relief::reach).sum();
        let near = stride * 3.0f32.sqrt() * 1.5 * steep + swell;

        let (row, slab) = (self.row(), self.slab());
        (0..slab * (self.dims.z + 1))
            .into_par_iter()
            .map(|index| {
                let (x, y, z) = (index % row, (index % slab) / row, index / slab);
                let corner = (x / COARSE).min(coarse.x)
                    + (y / COARSE).min(coarse.y) * coarse_row
                    + (z / COARSE).min(coarse.z) * coarse_slab;
                let rough = coarse_samples[corner];
                if rough.abs() > near {
                    rough
                } else {
                    clay.distance(self.point(x, y, z))
                }
            })
            .collect()
    }

    /// The surface as a net: a vertex in every cell the surface crosses,
    /// where its crossings of the cell's edges average, and a quad round
    /// every edge of the grid it crosses.
    fn net(&self, samples: &[f32]) -> (Vec<Vector3<f32>>, Vec<u32>) {
        let (row, slab) = (self.row(), self.slab());
        let at = |x: usize, y: usize, z: usize| samples[x + y * row + z * slab];
        const CORNERS: [(usize, usize, usize); 8] = [
            (0, 0, 0),
            (1, 0, 0),
            (0, 1, 0),
            (1, 1, 0),
            (0, 0, 1),
            (1, 0, 1),
            (0, 1, 1),
            (1, 1, 1),
        ];
        const EDGES: [(usize, usize); 12] = [
            (0, 1),
            (2, 3),
            (4, 5),
            (6, 7),
            (0, 2),
            (1, 3),
            (4, 6),
            (5, 7),
            (0, 4),
            (1, 5),
            (2, 6),
            (3, 7),
        ];

        // Vertices, a slab of cells to a core.
        let found: Vec<Vec<(Cell, Vector3<f32>)>> = (0..self.dims.z)
            .into_par_iter()
            .map(|z| {
                let mut slab_vertices = Vec::new();
                for y in 0..self.dims.y {
                    for x in 0..self.dims.x {
                        let corner = CORNERS.map(|(dx, dy, dz)| at(x + dx, y + dy, z + dz));
                        let inside = corner.iter().filter(|d| **d < 0.0).count();
                        if inside == 0 || inside == 8 {
                            continue;
                        }
                        let (mut sum, mut crossings) = (Vector3::zeros(), 0.0);
                        for (a, b) in EDGES {
                            let (da, db) = (corner[a], corner[b]);
                            if (da < 0.0) == (db < 0.0) {
                                continue;
                            }
                            let t = da / (da - db);
                            let (pa, pb) = (CORNERS[a], CORNERS[b]);
                            let from = Vector3::new(pa.0 as f32, pa.1 as f32, pa.2 as f32);
                            let to = Vector3::new(pb.0 as f32, pb.1 as f32, pb.2 as f32);
                            sum += from + (to - from) * t;
                            crossings += 1.0;
                        }
                        let within = sum / crossings;
                        slab_vertices.push(((x, y, z), self.point(x, y, z) + within * self.h));
                    }
                }
                slab_vertices
            })
            .collect();

        let mut positions = Vec::new();
        let mut vertex_of: FxHashMap<Cell, u32> = FxHashMap::default();
        for (cell, position) in found.into_iter().flatten() {
            vertex_of.insert(cell, positions.len() as u32);
            positions.push(position);
        }

        // A quad round each crossed edge, joining the four cells that share
        // it, wound to face out of the solid.
        let mut indices = Vec::new();
        let mut quad = |cells: [Cell; 4], flipped: bool| {
            let Some(corners) = cells
                .iter()
                .map(|cell| vertex_of.get(cell).copied())
                .collect::<Option<Vec<u32>>>()
            else {
                return;
            };
            let [a, b, c, d] = [corners[0], corners[1], corners[2], corners[3]];
            if flipped {
                indices.extend([a, c, b, a, d, c]);
            } else {
                indices.extend([a, b, c, a, c, d]);
            }
        };
        for z in 1..self.dims.z {
            for y in 1..self.dims.y {
                for x in 1..self.dims.x {
                    let here = at(x, y, z) < 0.0;
                    if here != (at(x + 1, y, z) < 0.0) {
                        quad(
                            [(x, y - 1, z - 1), (x, y, z - 1), (x, y, z), (x, y - 1, z)],
                            !here,
                        );
                    }
                    if here != (at(x, y + 1, z) < 0.0) {
                        quad(
                            [(x - 1, y, z - 1), (x - 1, y, z), (x, y, z), (x, y, z - 1)],
                            !here,
                        );
                    }
                    if here != (at(x, y, z + 1) < 0.0) {
                        quad(
                            [(x - 1, y - 1, z), (x, y - 1, z), (x, y, z), (x - 1, y, z)],
                            !here,
                        );
                    }
                }
            }
        }
        (positions, indices)
    }
}

#[cfg(test)]
mod tests {
    use std::f32::consts::PI;

    use super::super::Lump;
    use super::*;

    const WHITE: (f32, f32, f32) = (1.0, 1.0, 1.0);

    /// The volume a closed mesh encloses.
    fn enclosed(mesh: &MeshPrimitive) -> f32 {
        let volumes = mesh.indices.chunks_exact(3).map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.vertices[i as usize].pos);
            a.dot(&b.cross(&c)) / 6.0
        });
        volumes.sum()
    }

    /// How many triangles share each edge of the mesh.
    fn sharing(mesh: &MeshPrimitive) -> Vec<u32> {
        let mut edges: FxHashMap<(u32, u32), u32> = FxHashMap::default();
        for t in mesh.indices.chunks_exact(3) {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *edges.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
        edges.into_values().collect()
    }

    /// Whether every edge of the mesh is shared by exactly two triangles.
    fn closed(mesh: &MeshPrimitive) -> bool {
        let sharing = sharing(mesh);
        !sharing.is_empty() && sharing.iter().all(|shared| *shared == 2)
    }

    /// Whether the mesh has no open edge. Where two sheets of surface pass
    /// through one cell they share its vertex, and an edge there is shared
    /// by four triangles: sealed, though not a simple surface.
    fn watertight(mesh: &MeshPrimitive) -> bool {
        let sharing = sharing(mesh);
        !sharing.is_empty() && sharing.iter().all(|shared| shared % 2 == 0)
    }

    #[test]
    fn a_ball_skins_as_a_closed_sphere_facing_out() {
        let ball = Clay::new(0.0).add(Lump::ball(0.5, (1.0, 2.0, 3.0)), WHITE);
        let mesh = ball.skin(0.02, MaterialId(0));
        assert!(closed(&mesh));
        let volume = enclosed(&mesh);
        let sphere = 4.0 / 3.0 * PI * 0.5f32.powi(3);
        assert!(
            (volume / sphere - 1.0).abs() < 0.01,
            "{volume} m³ of {sphere}"
        );
        let centre = Vector3::new(1.0, 2.0, 3.0);
        for vertex in &mesh.vertices {
            let out = (vertex.pos - centre).normalize();
            assert!(
                vertex.normal.dot(&out) > 0.99,
                "a normal looks {:?}",
                vertex.normal
            );
            assert!(
                (vertex.ao - 1.0).abs() < 0.05,
                "open ground shaded {}",
                vertex.ao
            );
        }
    }

    #[test]
    fn two_lumps_blend_into_one_closed_skin_with_a_shaded_waist() {
        let form = Clay::new(0.08)
            .add(Lump::ball(0.3, (0.0, 0.0, 0.0)), (1.0, 0.0, 0.0))
            .add(Lump::ball(0.3, (0.5, 0.0, 0.0)), (0.0, 0.0, 1.0));
        let mesh = form.skin(0.015, MaterialId(0));
        assert!(closed(&mesh));
        // Merely overlapping, the two would meet in a crease 0.166 m from
        // their axis. Blended, the waist is fuller than that.
        let waist_girth = mesh
            .vertices
            .iter()
            .filter(|v| (v.pos.x - 0.25).abs() < 0.01)
            .map(|v| v.pos.yz().norm())
            .fold(f32::MAX, f32::min);
        assert!(waist_girth > 0.175, "a waist {waist_girth} m thick");
        // Red at one end, blue at the other, and the waist between them in
        // shade.
        let end = |x: f32| {
            let nearest = mesh
                .vertices
                .iter()
                .min_by(|a, b| (a.pos.x - x).abs().total_cmp(&(b.pos.x - x).abs()));
            *nearest.unwrap()
        };
        assert!(end(-0.3).color.x > 0.95 && end(0.8).color.z > 0.95);
        let waist = mesh
            .vertices
            .iter()
            .filter(|v| (v.pos.x - 0.25).abs() < 0.02)
            .map(|v| v.ao)
            .fold(1.0, f32::min);
        assert!(waist < 0.9, "the waist is lit {waist}");
    }

    #[test]
    fn a_hollow_form_cut_open_shows_its_inside() {
        let whole = Clay::new(0.0).add(Lump::ball(0.4, (0.0, 0.0, 0.0)), WHITE);
        let shell = whole
            .clone()
            .hollow(0.03)
            .cut(Lump::ball(0.2, (0.0, 0.4, 0.0)), 0.01);
        let mesh = shell.skin(0.01, MaterialId(0));
        assert!(closed(&mesh));
        // A shell holds far less than the ball it was.
        assert!(enclosed(&mesh) < 0.3 * enclosed(&whole.skin(0.01, MaterialId(0))));
        // Nothing is left where the cut went, and the inside wall is there.
        assert!(mesh
            .vertices
            .iter()
            .all(|v| (v.pos - Vector3::y() * 0.4).norm() > 0.18));
        let inner = mesh
            .vertices
            .iter()
            .filter(|v| v.pos.norm() < 0.385)
            .count();
        assert!(inner > mesh.vertices.len() / 4, "no inside wall");
    }

    #[test]
    fn a_piece_kept_within_a_lump_meets_the_rest_cut_from_it_face_to_face() {
        let whole = Clay::new(0.0).add(Lump::ball(0.4, (0.0, 0.0, 0.0)), WHITE);
        let keeper = Lump::ball(0.25, (0.4, 0.0, 0.0));
        let piece = whole.clone().within(keeper).skin(0.01, MaterialId(0));
        let rest = whole.clone().cut(keeper, 0.0).skin(0.01, MaterialId(0));
        assert!(closed(&piece));
        assert!(closed(&rest));
        // Only what is in both, and skinned from no bigger a grid than it.
        assert!(piece
            .vertices
            .iter()
            .all(|v| v.pos.norm() < 0.41 && (v.pos - Vector3::x() * 0.4).norm() < 0.26));
        assert!(piece.vertices.len() < rest.vertices.len());
        // Together they hold what the whole did.
        let full = enclosed(&whole.skin(0.01, MaterialId(0)));
        let parts = enclosed(&piece) + enclosed(&rest);
        assert!((parts - full).abs() < 0.01 * full, "{parts} against {full}");
    }

    #[test]
    fn folds_stand_out_of_the_surface_they_are_raised_on() {
        let smooth = Clay::new(0.0).add(Lump::ball(0.4, (0.0, 0.0, 0.0)), WHITE);
        let folded = smooth.clone().relief(Relief::Folds {
            along: Vector3::y(),
            frequency: 12.0,
            depth: 0.02,
            seed: 3,
        });
        let mesh = folded.skin(0.01, MaterialId(0));
        assert!(watertight(&mesh));
        let radii: Vec<f32> = mesh.vertices.iter().map(|v| v.pos.norm()).collect();
        let (low, high) = radii
            .iter()
            .fold((f32::MAX, f32::MIN), |(lo, hi), r| (lo.min(*r), hi.max(*r)));
        assert!(high - low > 0.02, "folds only {} m deep", high - low);
        assert!(high < 0.43 && low > 0.37);
    }

    #[test]
    fn rings_only_raise_the_surface_and_no_further_than_their_depth() {
        let ringed = Clay::new(0.0)
            .add(Lump::ball(0.4, (0.0, 0.0, 0.0)), WHITE)
            .relief(Relief::Rings {
                about: Vector3::new(0.0, 0.4, 0.0),
                spacing: 0.06,
                depth: 0.012,
                seed: 5,
            });
        let mesh = ringed.skin(0.008, MaterialId(0));
        assert!(watertight(&mesh));
        let radii: Vec<f32> = mesh.vertices.iter().map(|v| v.pos.norm()).collect();
        let (low, high) = radii
            .iter()
            .fold((f32::MAX, f32::MIN), |(lo, hi), r| (lo.min(*r), hi.max(*r)));
        assert!(low > 0.395, "a ring sinks to {low}");
        assert!((0.406..0.416).contains(&high), "the proudest stands {high}");
    }
}
