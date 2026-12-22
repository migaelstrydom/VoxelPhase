//! Marching Cubes algorithm for generating smooth meshes from voxel data.
//!
//! This implementation converts a 3D grid of density values into triangles,
//! creating smooth surfaces at the boundary between solid and empty voxels.

use nalgebra::{Point3, Vector3};

use super::voxel::VoxelMaterial;
use super::voxel_block::VoxelBlock;

/// Result of marching cubes mesh generation.
pub struct MarchingCubesMesh {
    /// Vertex positions.
    pub positions: Vec<Point3<f32>>,
    /// Vertex normals.
    pub normals: Vec<Vector3<f32>>,
    /// Vertex colors (from material).
    pub colors: Vec<[f32; 4]>,
    /// Per-vertex `VoxelMaterial::hardness`, taken from the same corner the
    /// colour is, so a vertex's finish and its colour always describe the same
    /// material.
    pub hardness: Vec<f32>,
    /// Per-vertex `VoxelMaterial::pile`, from the same corner as the colour.
    pub pile: Vec<f32>,
    /// Per-vertex, whether the air it faces was opened by a blast
    /// (`Voxel::opened`).
    pub opened: Vec<bool>,
    /// Per-triangle material: the one at least two of its vertices took their
    /// colour from, or the first vertex's when all three differ. What the
    /// physics reads as the triangle's surface.
    pub triangle_materials: Vec<VoxelMaterial>,
    /// Triangle indices.
    pub indices: Vec<u32>,
}

impl MarchingCubesMesh {
    /// Create an empty mesh.
    pub fn new() -> Self {
        Self {
            positions: Vec::new(),
            normals: Vec::new(),
            colors: Vec::new(),
            hardness: Vec::new(),
            pile: Vec::new(),
            opened: Vec::new(),
            triangle_materials: Vec::new(),
            indices: Vec::new(),
        }
    }
}

impl Default for MarchingCubesMesh {
    fn default() -> Self {
        Self::new()
    }
}

/// Marching Cubes mesh generator.
pub struct MarchingCubes {
    /// Threshold for surface (typically 0.0 for signed distance).
    pub iso_level: f32,
}

impl MarchingCubes {
    pub fn new() -> Self {
        Self { iso_level: 0.0 }
    }

    /// Generate mesh for a sub-range of cells within a sample block.
    ///
    /// The block's lattice supplies both the samples and their positions, and
    /// those positions come from a *global* sample index rather than an offset
    /// from a per-block origin. That makes vertex positions bit-identical
    /// between blocks sharing a sample plane, so meshes from neighbouring
    /// chunks join without a seam.
    ///
    /// Only cells with index in `cell_lo[a] .. cell_hi[a]` (per axis) are
    /// emitted; the remaining samples still participate as gradient neighbours,
    /// which keeps normals continuous across a block boundary.
    pub fn generate_range(
        &self,
        grid: &VoxelBlock,
        cell_lo: [usize; 3],
        cell_hi: [usize; 3],
    ) -> MarchingCubesMesh {
        let mut mesh = MarchingCubesMesh::new();

        let size = grid.dims();
        if size.iter().any(|&n| n < 2) {
            return mesh;
        }

        let hi = [
            cell_hi[0].min(size[0] - 1),
            cell_hi[1].min(size[1] - 1),
            cell_hi[2].min(size[2] - 1),
        ];

        for x in cell_lo[0]..hi[0] {
            for y in cell_lo[1]..hi[1] {
                for z in cell_lo[2]..hi[2] {
                    self.process_cell(grid, x, y, z, &mut mesh);
                }
            }
        }

        mesh
    }

    fn process_cell(
        &self,
        grid: &VoxelBlock,
        x: usize,
        y: usize,
        z: usize,
        mesh: &mut MarchingCubesMesh,
    ) {
        // Sample positions come from the lattice, which derives them from the
        // global sample index so shared planes agree between blocks.
        let sample_pos = |ix, iy, iz| grid.lattice().position(ix, iy, iz);
        // Get the 8 corner voxels of this cell
        let corners = [
            grid.get(x, y, z),
            grid.get(x + 1, y, z),
            grid.get(x + 1, y, z + 1),
            grid.get(x, y, z + 1),
            grid.get(x, y + 1, z),
            grid.get(x + 1, y + 1, z),
            grid.get(x + 1, y + 1, z + 1),
            grid.get(x, y + 1, z + 1),
        ];

        // Compute corner positions
        let positions = [
            sample_pos(x, y, z),
            sample_pos(x + 1, y, z),
            sample_pos(x + 1, y, z + 1),
            sample_pos(x, y, z + 1),
            sample_pos(x, y + 1, z),
            sample_pos(x + 1, y + 1, z),
            sample_pos(x + 1, y + 1, z + 1),
            sample_pos(x, y + 1, z + 1),
        ];

        // Compute cube index based on which corners are inside the surface
        let mut cube_index = 0u8;
        for (i, corner) in corners.iter().enumerate() {
            if corner.density > self.iso_level {
                cube_index |= 1 << i;
            }
        }

        // Skip if entirely inside or outside
        if cube_index == 0 || cube_index == 255 {
            return;
        }

        // Get edge flags from table
        let edge_flags = EDGE_TABLE[cube_index as usize];
        if edge_flags == 0 {
            return;
        }

        // Gradient of the density field at each corner, via central differences
        // on the grid (clamped at boundaries). The surface normal is the
        // negated, normalised gradient since density > 0 marks the interior.
        let corner_indices = [
            (x, y, z),
            (x + 1, y, z),
            (x + 1, y, z + 1),
            (x, y, z + 1),
            (x, y + 1, z),
            (x + 1, y + 1, z),
            (x + 1, y + 1, z + 1),
            (x, y + 1, z + 1),
        ];
        let mut corner_gradients = [Vector3::zeros(); 8];
        for (i, (cx, cy, cz)) in corner_indices.iter().enumerate() {
            corner_gradients[i] = sample_gradient(grid, *cx, *cy, *cz);
        }

        // Interpolate vertices, colors, and normals on edges
        let mut edge_vertices = [Point3::origin(); 12];
        let mut edge_colors = [[0.0f32; 4]; 12];
        let mut edge_hardness = [0.0f32; 12];
        let mut edge_pile = [0.0f32; 12];
        let mut edge_opened = [false; 12];
        let mut edge_materials = [VoxelMaterial::Air; 12];
        let mut edge_normals = [Vector3::zeros(); 12];

        for i in 0..12 {
            if edge_flags & (1 << i) != 0 {
                let (v0, v1) = EDGE_CONNECTIONS[i];
                let d0 = corners[v0].density;
                let d1 = corners[v1].density;
                let t = lerp_t(d0, d1, self.iso_level);
                edge_vertices[i] = edge_point(positions[v0], positions[v1], t);
                // Colour comes from the solid side only. Blending toward the
                // air corner pulls the vertex colour toward transparent black,
                // which darkens exposed surfaces where t is close to 0 or 1
                // (e.g. destroyed voxels or grid-aligned heightfields).
                let solid_corner = if d0 > self.iso_level { v0 } else { v1 };
                edge_colors[i] = corners[solid_corner].material.color();
                edge_hardness[i] = corners[solid_corner].material.hardness();
                edge_pile[i] = corners[solid_corner].material.pile();
                edge_materials[i] = corners[solid_corner].material;
                let air_corner = if solid_corner == v0 { v1 } else { v0 };
                edge_opened[i] = corners[air_corner].opened;
                let grad = corner_gradients[v0].lerp(&corner_gradients[v1], t);
                let n = -grad;
                edge_normals[i] = if n.magnitude_squared() > 1e-10 {
                    n.normalize()
                } else {
                    Vector3::new(0.0, 1.0, 0.0)
                };
            }
        }

        // Get triangles from table
        let triangles = &TRI_TABLE[cube_index as usize];
        let base_index = mesh.positions.len() as u32;

        let mut i = 0;
        while i < triangles.len() && triangles[i] != -1 {
            // Add three vertices for this triangle
            for j in 0..3 {
                let edge = triangles[i + j] as usize;
                mesh.positions.push(edge_vertices[edge]);
                mesh.colors.push(edge_colors[edge]);
                mesh.hardness.push(edge_hardness[edge]);
                mesh.pile.push(edge_pile[edge]);
                mesh.opened.push(edge_opened[edge]);
                mesh.normals.push(edge_normals[edge]);
                mesh.indices.push(base_index + (i + j) as u32);
            }
            mesh.triangle_materials.push(majority_material([
                edge_materials[triangles[i] as usize],
                edge_materials[triangles[i + 1] as usize],
                edge_materials[triangles[i + 2] as usize],
            ]));
            i += 3;
        }
    }
}

/// The material at least two of a triangle's three vertices share, or the
/// first vertex's when all three differ.
fn majority_material([a, b, c]: [VoxelMaterial; 3]) -> VoxelMaterial {
    if b == c && a != b {
        b
    } else {
        a
    }
}

/// Gradient of the density field at grid index (x,y,z), one axis at a time
/// ([`axis_slope`]).
fn sample_gradient(grid: &VoxelBlock, x: usize, y: usize, z: usize) -> Vector3<f32> {
    let [size_x, size_y, size_z] = grid.dims();
    let cell_size = grid.lattice().spacing();
    let d = |cx: usize, cy: usize, cz: usize| grid.get(cx, cy, cz).density;
    let here = d(x, y, z);
    let below = |i: usize| i.checked_sub(1);
    let above = |i: usize, size: usize| (i + 1 < size).then_some(i + 1);

    Vector3::new(
        axis_slope(
            below(x).map(|i| d(i, y, z)),
            here,
            above(x, size_x).map(|i| d(i, y, z)),
            cell_size,
        ),
        axis_slope(
            below(y).map(|i| d(x, i, z)),
            here,
            above(y, size_y).map(|i| d(x, i, z)),
            cell_size,
        ),
        axis_slope(
            below(z).map(|i| d(x, y, i)),
            here,
            above(z, size_z).map(|i| d(x, y, i)),
            cell_size,
        ),
    )
}

/// The density's slope along one axis at a sample of density `here`, from
/// its neighbours a `cell_size` either side (`None` past the grid's edge).
///
/// Density is a distance clamped to one voxel, so a saturated neighbour is
/// only a bound: a difference taken across it reads the slope short. On a
/// slope the samples flanking a vertex lie up to a voxel and a half from the
/// surface, and the shortfall swings with where the surface crosses the cell:
/// shading tilted by up to 7° and back, every voxel of height, read as
/// terraces. So a central difference is taken only when neither neighbour is
/// saturated, or both are; otherwise the one-sided difference toward the
/// unsaturated one.
fn axis_slope(before: Option<f32>, here: f32, after: Option<f32>, cell_size: f32) -> f32 {
    let saturated = |density: f32| density.abs() >= 1.0;
    match (before, after) {
        (Some(b), Some(a)) if saturated(b) == saturated(a) => (a - b) / (2.0 * cell_size),
        (Some(b), Some(a)) if saturated(a) => (here - b) / cell_size,
        (_, Some(a)) => (a - here) / cell_size,
        (Some(b), None) => (here - b) / cell_size,
        (None, None) => 0.0,
    }
}

/// Position of the iso-crossing a fraction `t` along the lattice edge `a`–`b`.
///
/// Written as `a + (b - a) * t` rather than the textbook `a·(1 - t) + b·t`
/// because a lattice edge runs along one axis: the other two components are
/// equal at both ends, and only this form returns them unchanged. The textbook
/// form rounds them off the lattice by an ULP, which is enough to stop two
/// cells sharing the edge from agreeing on the vertex.
fn edge_point(a: Point3<f32>, b: Point3<f32>, t: f32) -> Point3<f32> {
    a + (b - a) * t
}

/// Interpolation parameter for an MC edge crossing the iso-surface.
fn lerp_t(d0: f32, d1: f32, iso_level: f32) -> f32 {
    let t = if (d1 - d0).abs() > 1e-6 {
        (iso_level - d0) / (d1 - d0)
    } else {
        0.5
    };
    t.clamp(0.0, 1.0)
}

impl Default for MarchingCubes {
    fn default() -> Self {
        Self::new()
    }
}

/// Edge connections: which two corners each edge connects, always ordered so
/// the edge runs along the positive axis.
///
/// The order is load-bearing, not cosmetic. Two cells sharing a lattice edge
/// name it by different local corner indices, and the conventional table
/// (which walks each cube face as a loop) hands them the pair in opposite
/// directions. `lerp(a, b, t)` and `lerp(b, a, 1 - t)` are equal in exact
/// arithmetic and differ by an ULP in `f32`, so the two cells would place the
/// same surface vertex a few microns apart — enough to break vertex matching
/// and open a hole in an otherwise watertight mesh. Orienting every edge the
/// same way makes both cells evaluate the identical expression and agree bit
/// for bit.
const EDGE_CONNECTIONS: [(usize, usize); 12] = [
    (0, 1),
    (1, 2),
    (3, 2),
    (0, 3),
    (4, 5),
    (5, 6),
    (7, 6),
    (4, 7),
    (0, 4),
    (1, 5),
    (2, 6),
    (3, 7),
];

/// Edge table: for each cube configuration, which edges have vertices.
const EDGE_TABLE: [u16; 256] = [
    0x0, 0x109, 0x203, 0x30a, 0x406, 0x50f, 0x605, 0x70c, 0x80c, 0x905, 0xa0f, 0xb06, 0xc0a, 0xd03,
    0xe09, 0xf00, 0x190, 0x99, 0x393, 0x29a, 0x596, 0x49f, 0x795, 0x69c, 0x99c, 0x895, 0xb9f,
    0xa96, 0xd9a, 0xc93, 0xf99, 0xe90, 0x230, 0x339, 0x33, 0x13a, 0x636, 0x73f, 0x435, 0x53c,
    0xa3c, 0xb35, 0x83f, 0x936, 0xe3a, 0xf33, 0xc39, 0xd30, 0x3a0, 0x2a9, 0x1a3, 0xaa, 0x7a6,
    0x6af, 0x5a5, 0x4ac, 0xbac, 0xaa5, 0x9af, 0x8a6, 0xfaa, 0xea3, 0xda9, 0xca0, 0x460, 0x569,
    0x663, 0x76a, 0x66, 0x16f, 0x265, 0x36c, 0xc6c, 0xd65, 0xe6f, 0xf66, 0x86a, 0x963, 0xa69,
    0xb60, 0x5f0, 0x4f9, 0x7f3, 0x6fa, 0x1f6, 0xff, 0x3f5, 0x2fc, 0xdfc, 0xcf5, 0xfff, 0xef6,
    0x9fa, 0x8f3, 0xbf9, 0xaf0, 0x650, 0x759, 0x453, 0x55a, 0x256, 0x35f, 0x55, 0x15c, 0xe5c,
    0xf55, 0xc5f, 0xd56, 0xa5a, 0xb53, 0x859, 0x950, 0x7c0, 0x6c9, 0x5c3, 0x4ca, 0x3c6, 0x2cf,
    0x1c5, 0xcc, 0xfcc, 0xec5, 0xdcf, 0xcc6, 0xbca, 0xac3, 0x9c9, 0x8c0, 0x8c0, 0x9c9, 0xac3,
    0xbca, 0xcc6, 0xdcf, 0xec5, 0xfcc, 0xcc, 0x1c5, 0x2cf, 0x3c6, 0x4ca, 0x5c3, 0x6c9, 0x7c0,
    0x950, 0x859, 0xb53, 0xa5a, 0xd56, 0xc5f, 0xf55, 0xe5c, 0x15c, 0x55, 0x35f, 0x256, 0x55a,
    0x453, 0x759, 0x650, 0xaf0, 0xbf9, 0x8f3, 0x9fa, 0xef6, 0xfff, 0xcf5, 0xdfc, 0x2fc, 0x3f5,
    0xff, 0x1f6, 0x6fa, 0x7f3, 0x4f9, 0x5f0, 0xb60, 0xa69, 0x963, 0x86a, 0xf66, 0xe6f, 0xd65,
    0xc6c, 0x36c, 0x265, 0x16f, 0x66, 0x76a, 0x663, 0x569, 0x460, 0xca0, 0xda9, 0xea3, 0xfaa,
    0x8a6, 0x9af, 0xaa5, 0xbac, 0x4ac, 0x5a5, 0x6af, 0x7a6, 0xaa, 0x1a3, 0x2a9, 0x3a0, 0xd30,
    0xc39, 0xf33, 0xe3a, 0x936, 0x83f, 0xb35, 0xa3c, 0x53c, 0x435, 0x73f, 0x636, 0x13a, 0x33,
    0x339, 0x230, 0xe90, 0xf99, 0xc93, 0xd9a, 0xa96, 0xb9f, 0x895, 0x99c, 0x69c, 0x795, 0x49f,
    0x596, 0x29a, 0x393, 0x99, 0x190, 0xf00, 0xe09, 0xd03, 0xc0a, 0xb06, 0xa0f, 0x905, 0x80c,
    0x70c, 0x605, 0x50f, 0x406, 0x30a, 0x203, 0x109, 0x0,
];

/// Triangle table: for each cube configuration, which edges form triangles.
/// -1 indicates end of list.
const TRI_TABLE: [[i8; 16]; 256] = [
    [
        -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    ],
    [0, 8, 3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [0, 1, 9, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [1, 8, 3, 9, 8, 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [1, 2, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [0, 8, 3, 1, 2, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [9, 2, 10, 0, 2, 9, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [2, 8, 3, 2, 10, 8, 10, 9, 8, -1, -1, -1, -1, -1, -1, -1],
    [3, 11, 2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [0, 11, 2, 8, 11, 0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [1, 9, 0, 2, 3, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [1, 11, 2, 1, 9, 11, 9, 8, 11, -1, -1, -1, -1, -1, -1, -1],
    [3, 10, 1, 11, 10, 3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [0, 10, 1, 0, 8, 10, 8, 11, 10, -1, -1, -1, -1, -1, -1, -1],
    [3, 9, 0, 3, 11, 9, 11, 10, 9, -1, -1, -1, -1, -1, -1, -1],
    [9, 8, 10, 10, 8, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [4, 7, 8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [4, 3, 0, 7, 3, 4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [0, 1, 9, 8, 4, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [4, 1, 9, 4, 7, 1, 7, 3, 1, -1, -1, -1, -1, -1, -1, -1],
    [1, 2, 10, 8, 4, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [3, 4, 7, 3, 0, 4, 1, 2, 10, -1, -1, -1, -1, -1, -1, -1],
    [9, 2, 10, 9, 0, 2, 8, 4, 7, -1, -1, -1, -1, -1, -1, -1],
    [2, 10, 9, 2, 9, 7, 2, 7, 3, 7, 9, 4, -1, -1, -1, -1],
    [8, 4, 7, 3, 11, 2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [11, 4, 7, 11, 2, 4, 2, 0, 4, -1, -1, -1, -1, -1, -1, -1],
    [9, 0, 1, 8, 4, 7, 2, 3, 11, -1, -1, -1, -1, -1, -1, -1],
    [4, 7, 11, 9, 4, 11, 9, 11, 2, 9, 2, 1, -1, -1, -1, -1],
    [3, 10, 1, 3, 11, 10, 7, 8, 4, -1, -1, -1, -1, -1, -1, -1],
    [1, 11, 10, 1, 4, 11, 1, 0, 4, 7, 11, 4, -1, -1, -1, -1],
    [4, 7, 8, 9, 0, 11, 9, 11, 10, 11, 0, 3, -1, -1, -1, -1],
    [4, 7, 11, 4, 11, 9, 9, 11, 10, -1, -1, -1, -1, -1, -1, -1],
    [9, 5, 4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [9, 5, 4, 0, 8, 3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [0, 5, 4, 1, 5, 0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [8, 5, 4, 8, 3, 5, 3, 1, 5, -1, -1, -1, -1, -1, -1, -1],
    [1, 2, 10, 9, 5, 4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [3, 0, 8, 1, 2, 10, 4, 9, 5, -1, -1, -1, -1, -1, -1, -1],
    [5, 2, 10, 5, 4, 2, 4, 0, 2, -1, -1, -1, -1, -1, -1, -1],
    [2, 10, 5, 3, 2, 5, 3, 5, 4, 3, 4, 8, -1, -1, -1, -1],
    [9, 5, 4, 2, 3, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [0, 11, 2, 0, 8, 11, 4, 9, 5, -1, -1, -1, -1, -1, -1, -1],
    [0, 5, 4, 0, 1, 5, 2, 3, 11, -1, -1, -1, -1, -1, -1, -1],
    [2, 1, 5, 2, 5, 8, 2, 8, 11, 4, 8, 5, -1, -1, -1, -1],
    [10, 3, 11, 10, 1, 3, 9, 5, 4, -1, -1, -1, -1, -1, -1, -1],
    [4, 9, 5, 0, 8, 1, 8, 10, 1, 8, 11, 10, -1, -1, -1, -1],
    [5, 4, 0, 5, 0, 11, 5, 11, 10, 11, 0, 3, -1, -1, -1, -1],
    [5, 4, 8, 5, 8, 10, 10, 8, 11, -1, -1, -1, -1, -1, -1, -1],
    [9, 7, 8, 5, 7, 9, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [9, 3, 0, 9, 5, 3, 5, 7, 3, -1, -1, -1, -1, -1, -1, -1],
    [0, 7, 8, 0, 1, 7, 1, 5, 7, -1, -1, -1, -1, -1, -1, -1],
    [1, 5, 3, 3, 5, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [9, 7, 8, 9, 5, 7, 10, 1, 2, -1, -1, -1, -1, -1, -1, -1],
    [10, 1, 2, 9, 5, 0, 5, 3, 0, 5, 7, 3, -1, -1, -1, -1],
    [8, 0, 2, 8, 2, 5, 8, 5, 7, 10, 5, 2, -1, -1, -1, -1],
    [2, 10, 5, 2, 5, 3, 3, 5, 7, -1, -1, -1, -1, -1, -1, -1],
    [7, 9, 5, 7, 8, 9, 3, 11, 2, -1, -1, -1, -1, -1, -1, -1],
    [9, 5, 7, 9, 7, 2, 9, 2, 0, 2, 7, 11, -1, -1, -1, -1],
    [2, 3, 11, 0, 1, 8, 1, 7, 8, 1, 5, 7, -1, -1, -1, -1],
    [11, 2, 1, 11, 1, 7, 7, 1, 5, -1, -1, -1, -1, -1, -1, -1],
    [9, 5, 8, 8, 5, 7, 10, 1, 3, 10, 3, 11, -1, -1, -1, -1],
    [5, 7, 0, 5, 0, 9, 7, 11, 0, 1, 0, 10, 11, 10, 0, -1],
    [11, 10, 0, 11, 0, 3, 10, 5, 0, 8, 0, 7, 5, 7, 0, -1],
    [11, 10, 5, 7, 11, 5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [10, 6, 5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [0, 8, 3, 5, 10, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [9, 0, 1, 5, 10, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [1, 8, 3, 1, 9, 8, 5, 10, 6, -1, -1, -1, -1, -1, -1, -1],
    [1, 6, 5, 2, 6, 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [1, 6, 5, 1, 2, 6, 3, 0, 8, -1, -1, -1, -1, -1, -1, -1],
    [9, 6, 5, 9, 0, 6, 0, 2, 6, -1, -1, -1, -1, -1, -1, -1],
    [5, 9, 8, 5, 8, 2, 5, 2, 6, 3, 2, 8, -1, -1, -1, -1],
    [2, 3, 11, 10, 6, 5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [11, 0, 8, 11, 2, 0, 10, 6, 5, -1, -1, -1, -1, -1, -1, -1],
    [0, 1, 9, 2, 3, 11, 5, 10, 6, -1, -1, -1, -1, -1, -1, -1],
    [5, 10, 6, 1, 9, 2, 9, 11, 2, 9, 8, 11, -1, -1, -1, -1],
    [6, 3, 11, 6, 5, 3, 5, 1, 3, -1, -1, -1, -1, -1, -1, -1],
    [0, 8, 11, 0, 11, 5, 0, 5, 1, 5, 11, 6, -1, -1, -1, -1],
    [3, 11, 6, 0, 3, 6, 0, 6, 5, 0, 5, 9, -1, -1, -1, -1],
    [6, 5, 9, 6, 9, 11, 11, 9, 8, -1, -1, -1, -1, -1, -1, -1],
    [5, 10, 6, 4, 7, 8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [4, 3, 0, 4, 7, 3, 6, 5, 10, -1, -1, -1, -1, -1, -1, -1],
    [1, 9, 0, 5, 10, 6, 8, 4, 7, -1, -1, -1, -1, -1, -1, -1],
    [10, 6, 5, 1, 9, 7, 1, 7, 3, 7, 9, 4, -1, -1, -1, -1],
    [6, 1, 2, 6, 5, 1, 4, 7, 8, -1, -1, -1, -1, -1, -1, -1],
    [1, 2, 5, 5, 2, 6, 3, 0, 4, 3, 4, 7, -1, -1, -1, -1],
    [8, 4, 7, 9, 0, 5, 0, 6, 5, 0, 2, 6, -1, -1, -1, -1],
    [7, 3, 9, 7, 9, 4, 3, 2, 9, 5, 9, 6, 2, 6, 9, -1],
    [3, 11, 2, 7, 8, 4, 10, 6, 5, -1, -1, -1, -1, -1, -1, -1],
    [5, 10, 6, 4, 7, 2, 4, 2, 0, 2, 7, 11, -1, -1, -1, -1],
    [0, 1, 9, 4, 7, 8, 2, 3, 11, 5, 10, 6, -1, -1, -1, -1],
    [9, 2, 1, 9, 11, 2, 9, 4, 11, 7, 11, 4, 5, 10, 6, -1],
    [8, 4, 7, 3, 11, 5, 3, 5, 1, 5, 11, 6, -1, -1, -1, -1],
    [5, 1, 11, 5, 11, 6, 1, 0, 11, 7, 11, 4, 0, 4, 11, -1],
    [0, 5, 9, 0, 6, 5, 0, 3, 6, 11, 6, 3, 8, 4, 7, -1],
    [6, 5, 9, 6, 9, 11, 4, 7, 9, 7, 11, 9, -1, -1, -1, -1],
    [10, 4, 9, 6, 4, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [4, 10, 6, 4, 9, 10, 0, 8, 3, -1, -1, -1, -1, -1, -1, -1],
    [10, 0, 1, 10, 6, 0, 6, 4, 0, -1, -1, -1, -1, -1, -1, -1],
    [8, 3, 1, 8, 1, 6, 8, 6, 4, 6, 1, 10, -1, -1, -1, -1],
    [1, 4, 9, 1, 2, 4, 2, 6, 4, -1, -1, -1, -1, -1, -1, -1],
    [3, 0, 8, 1, 2, 9, 2, 4, 9, 2, 6, 4, -1, -1, -1, -1],
    [0, 2, 4, 4, 2, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [8, 3, 2, 8, 2, 4, 4, 2, 6, -1, -1, -1, -1, -1, -1, -1],
    [10, 4, 9, 10, 6, 4, 11, 2, 3, -1, -1, -1, -1, -1, -1, -1],
    [0, 8, 2, 2, 8, 11, 4, 9, 10, 4, 10, 6, -1, -1, -1, -1],
    [3, 11, 2, 0, 1, 6, 0, 6, 4, 6, 1, 10, -1, -1, -1, -1],
    [6, 4, 1, 6, 1, 10, 4, 8, 1, 2, 1, 11, 8, 11, 1, -1],
    [9, 6, 4, 9, 3, 6, 9, 1, 3, 11, 6, 3, -1, -1, -1, -1],
    [8, 11, 1, 8, 1, 0, 11, 6, 1, 9, 1, 4, 6, 4, 1, -1],
    [3, 11, 6, 3, 6, 0, 0, 6, 4, -1, -1, -1, -1, -1, -1, -1],
    [6, 4, 8, 11, 6, 8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [7, 10, 6, 7, 8, 10, 8, 9, 10, -1, -1, -1, -1, -1, -1, -1],
    [0, 7, 3, 0, 10, 7, 0, 9, 10, 6, 7, 10, -1, -1, -1, -1],
    [10, 6, 7, 1, 10, 7, 1, 7, 8, 1, 8, 0, -1, -1, -1, -1],
    [10, 6, 7, 10, 7, 1, 1, 7, 3, -1, -1, -1, -1, -1, -1, -1],
    [1, 2, 6, 1, 6, 8, 1, 8, 9, 8, 6, 7, -1, -1, -1, -1],
    [2, 6, 9, 2, 9, 1, 6, 7, 9, 0, 9, 3, 7, 3, 9, -1],
    [7, 8, 0, 7, 0, 6, 6, 0, 2, -1, -1, -1, -1, -1, -1, -1],
    [7, 3, 2, 6, 7, 2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [2, 3, 11, 10, 6, 8, 10, 8, 9, 8, 6, 7, -1, -1, -1, -1],
    [2, 0, 7, 2, 7, 11, 0, 9, 7, 6, 7, 10, 9, 10, 7, -1],
    [1, 8, 0, 1, 7, 8, 1, 10, 7, 6, 7, 10, 2, 3, 11, -1],
    [11, 2, 1, 11, 1, 7, 10, 6, 1, 6, 7, 1, -1, -1, -1, -1],
    [8, 9, 6, 8, 6, 7, 9, 1, 6, 11, 6, 3, 1, 3, 6, -1],
    [0, 9, 1, 11, 6, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [7, 8, 0, 7, 0, 6, 3, 11, 0, 11, 6, 0, -1, -1, -1, -1],
    [7, 11, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [7, 6, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [3, 0, 8, 11, 7, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [0, 1, 9, 11, 7, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [8, 1, 9, 8, 3, 1, 11, 7, 6, -1, -1, -1, -1, -1, -1, -1],
    [10, 1, 2, 6, 11, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [1, 2, 10, 3, 0, 8, 6, 11, 7, -1, -1, -1, -1, -1, -1, -1],
    [2, 9, 0, 2, 10, 9, 6, 11, 7, -1, -1, -1, -1, -1, -1, -1],
    [6, 11, 7, 2, 10, 3, 10, 8, 3, 10, 9, 8, -1, -1, -1, -1],
    [7, 2, 3, 6, 2, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [7, 0, 8, 7, 6, 0, 6, 2, 0, -1, -1, -1, -1, -1, -1, -1],
    [2, 7, 6, 2, 3, 7, 0, 1, 9, -1, -1, -1, -1, -1, -1, -1],
    [1, 6, 2, 1, 8, 6, 1, 9, 8, 8, 7, 6, -1, -1, -1, -1],
    [10, 7, 6, 10, 1, 7, 1, 3, 7, -1, -1, -1, -1, -1, -1, -1],
    [10, 7, 6, 1, 7, 10, 1, 8, 7, 1, 0, 8, -1, -1, -1, -1],
    [0, 3, 7, 0, 7, 10, 0, 10, 9, 6, 10, 7, -1, -1, -1, -1],
    [7, 6, 10, 7, 10, 8, 8, 10, 9, -1, -1, -1, -1, -1, -1, -1],
    [6, 8, 4, 11, 8, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [3, 6, 11, 3, 0, 6, 0, 4, 6, -1, -1, -1, -1, -1, -1, -1],
    [8, 6, 11, 8, 4, 6, 9, 0, 1, -1, -1, -1, -1, -1, -1, -1],
    [9, 4, 6, 9, 6, 3, 9, 3, 1, 11, 3, 6, -1, -1, -1, -1],
    [6, 8, 4, 6, 11, 8, 2, 10, 1, -1, -1, -1, -1, -1, -1, -1],
    [1, 2, 10, 3, 0, 11, 0, 6, 11, 0, 4, 6, -1, -1, -1, -1],
    [4, 11, 8, 4, 6, 11, 0, 2, 9, 2, 10, 9, -1, -1, -1, -1],
    [10, 9, 3, 10, 3, 2, 9, 4, 3, 11, 3, 6, 4, 6, 3, -1],
    [8, 2, 3, 8, 4, 2, 4, 6, 2, -1, -1, -1, -1, -1, -1, -1],
    [0, 4, 2, 4, 6, 2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [1, 9, 0, 2, 3, 4, 2, 4, 6, 4, 3, 8, -1, -1, -1, -1],
    [1, 9, 4, 1, 4, 2, 2, 4, 6, -1, -1, -1, -1, -1, -1, -1],
    [8, 1, 3, 8, 6, 1, 8, 4, 6, 6, 10, 1, -1, -1, -1, -1],
    [10, 1, 0, 10, 0, 6, 6, 0, 4, -1, -1, -1, -1, -1, -1, -1],
    [4, 6, 3, 4, 3, 8, 6, 10, 3, 0, 3, 9, 10, 9, 3, -1],
    [10, 9, 4, 6, 10, 4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [4, 9, 5, 7, 6, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [0, 8, 3, 4, 9, 5, 11, 7, 6, -1, -1, -1, -1, -1, -1, -1],
    [5, 0, 1, 5, 4, 0, 7, 6, 11, -1, -1, -1, -1, -1, -1, -1],
    [11, 7, 6, 8, 3, 4, 3, 5, 4, 3, 1, 5, -1, -1, -1, -1],
    [9, 5, 4, 10, 1, 2, 7, 6, 11, -1, -1, -1, -1, -1, -1, -1],
    [6, 11, 7, 1, 2, 10, 0, 8, 3, 4, 9, 5, -1, -1, -1, -1],
    [7, 6, 11, 5, 4, 10, 4, 2, 10, 4, 0, 2, -1, -1, -1, -1],
    [3, 4, 8, 3, 5, 4, 3, 2, 5, 10, 5, 2, 11, 7, 6, -1],
    [7, 2, 3, 7, 6, 2, 5, 4, 9, -1, -1, -1, -1, -1, -1, -1],
    [9, 5, 4, 0, 8, 6, 0, 6, 2, 6, 8, 7, -1, -1, -1, -1],
    [3, 6, 2, 3, 7, 6, 1, 5, 0, 5, 4, 0, -1, -1, -1, -1],
    [6, 2, 8, 6, 8, 7, 2, 1, 8, 4, 8, 5, 1, 5, 8, -1],
    [9, 5, 4, 10, 1, 6, 1, 7, 6, 1, 3, 7, -1, -1, -1, -1],
    [1, 6, 10, 1, 7, 6, 1, 0, 7, 8, 7, 0, 9, 5, 4, -1],
    [4, 0, 10, 4, 10, 5, 0, 3, 10, 6, 10, 7, 3, 7, 10, -1],
    [7, 6, 10, 7, 10, 8, 5, 4, 10, 4, 8, 10, -1, -1, -1, -1],
    [6, 9, 5, 6, 11, 9, 11, 8, 9, -1, -1, -1, -1, -1, -1, -1],
    [3, 6, 11, 0, 6, 3, 0, 5, 6, 0, 9, 5, -1, -1, -1, -1],
    [0, 11, 8, 0, 5, 11, 0, 1, 5, 5, 6, 11, -1, -1, -1, -1],
    [6, 11, 3, 6, 3, 5, 5, 3, 1, -1, -1, -1, -1, -1, -1, -1],
    [1, 2, 10, 9, 5, 11, 9, 11, 8, 11, 5, 6, -1, -1, -1, -1],
    [0, 11, 3, 0, 6, 11, 0, 9, 6, 5, 6, 9, 1, 2, 10, -1],
    [11, 8, 5, 11, 5, 6, 8, 0, 5, 10, 5, 2, 0, 2, 5, -1],
    [6, 11, 3, 6, 3, 5, 2, 10, 3, 10, 5, 3, -1, -1, -1, -1],
    [5, 8, 9, 5, 2, 8, 5, 6, 2, 3, 8, 2, -1, -1, -1, -1],
    [9, 5, 6, 9, 6, 0, 0, 6, 2, -1, -1, -1, -1, -1, -1, -1],
    [1, 5, 8, 1, 8, 0, 5, 6, 8, 3, 8, 2, 6, 2, 8, -1],
    [1, 5, 6, 2, 1, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [1, 3, 6, 1, 6, 10, 3, 8, 6, 5, 6, 9, 8, 9, 6, -1],
    [10, 1, 0, 10, 0, 6, 9, 5, 0, 5, 6, 0, -1, -1, -1, -1],
    [0, 3, 8, 5, 6, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [10, 5, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [11, 5, 10, 7, 5, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [11, 5, 10, 11, 7, 5, 8, 3, 0, -1, -1, -1, -1, -1, -1, -1],
    [5, 11, 7, 5, 10, 11, 1, 9, 0, -1, -1, -1, -1, -1, -1, -1],
    [10, 7, 5, 10, 11, 7, 9, 8, 1, 8, 3, 1, -1, -1, -1, -1],
    [11, 1, 2, 11, 7, 1, 7, 5, 1, -1, -1, -1, -1, -1, -1, -1],
    [0, 8, 3, 1, 2, 7, 1, 7, 5, 7, 2, 11, -1, -1, -1, -1],
    [9, 7, 5, 9, 2, 7, 9, 0, 2, 2, 11, 7, -1, -1, -1, -1],
    [7, 5, 2, 7, 2, 11, 5, 9, 2, 3, 2, 8, 9, 8, 2, -1],
    [2, 5, 10, 2, 3, 5, 3, 7, 5, -1, -1, -1, -1, -1, -1, -1],
    [8, 2, 0, 8, 5, 2, 8, 7, 5, 10, 2, 5, -1, -1, -1, -1],
    [9, 0, 1, 5, 10, 3, 5, 3, 7, 3, 10, 2, -1, -1, -1, -1],
    [9, 8, 2, 9, 2, 1, 8, 7, 2, 10, 2, 5, 7, 5, 2, -1],
    [1, 3, 5, 3, 7, 5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [0, 8, 7, 0, 7, 1, 1, 7, 5, -1, -1, -1, -1, -1, -1, -1],
    [9, 0, 3, 9, 3, 5, 5, 3, 7, -1, -1, -1, -1, -1, -1, -1],
    [9, 8, 7, 5, 9, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [5, 8, 4, 5, 10, 8, 10, 11, 8, -1, -1, -1, -1, -1, -1, -1],
    [5, 0, 4, 5, 11, 0, 5, 10, 11, 11, 3, 0, -1, -1, -1, -1],
    [0, 1, 9, 8, 4, 10, 8, 10, 11, 10, 4, 5, -1, -1, -1, -1],
    [10, 11, 4, 10, 4, 5, 11, 3, 4, 9, 4, 1, 3, 1, 4, -1],
    [2, 5, 1, 2, 8, 5, 2, 11, 8, 4, 5, 8, -1, -1, -1, -1],
    [0, 4, 11, 0, 11, 3, 4, 5, 11, 2, 11, 1, 5, 1, 11, -1],
    [0, 2, 5, 0, 5, 9, 2, 11, 5, 4, 5, 8, 11, 8, 5, -1],
    [9, 4, 5, 2, 11, 3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [2, 5, 10, 3, 5, 2, 3, 4, 5, 3, 8, 4, -1, -1, -1, -1],
    [5, 10, 2, 5, 2, 4, 4, 2, 0, -1, -1, -1, -1, -1, -1, -1],
    [3, 10, 2, 3, 5, 10, 3, 8, 5, 4, 5, 8, 0, 1, 9, -1],
    [5, 10, 2, 5, 2, 4, 1, 9, 2, 9, 4, 2, -1, -1, -1, -1],
    [8, 4, 5, 8, 5, 3, 3, 5, 1, -1, -1, -1, -1, -1, -1, -1],
    [0, 4, 5, 1, 0, 5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [8, 4, 5, 8, 5, 3, 9, 0, 5, 0, 3, 5, -1, -1, -1, -1],
    [9, 4, 5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [4, 11, 7, 4, 9, 11, 9, 10, 11, -1, -1, -1, -1, -1, -1, -1],
    [0, 8, 3, 4, 9, 7, 9, 11, 7, 9, 10, 11, -1, -1, -1, -1],
    [1, 10, 11, 1, 11, 4, 1, 4, 0, 7, 4, 11, -1, -1, -1, -1],
    [3, 1, 4, 3, 4, 8, 1, 10, 4, 7, 4, 11, 10, 11, 4, -1],
    [4, 11, 7, 9, 11, 4, 9, 2, 11, 9, 1, 2, -1, -1, -1, -1],
    [9, 7, 4, 9, 11, 7, 9, 1, 11, 2, 11, 1, 0, 8, 3, -1],
    [11, 7, 4, 11, 4, 2, 2, 4, 0, -1, -1, -1, -1, -1, -1, -1],
    [11, 7, 4, 11, 4, 2, 8, 3, 4, 3, 2, 4, -1, -1, -1, -1],
    [2, 9, 10, 2, 7, 9, 2, 3, 7, 7, 4, 9, -1, -1, -1, -1],
    [9, 10, 7, 9, 7, 4, 10, 2, 7, 8, 7, 0, 2, 0, 7, -1],
    [3, 7, 10, 3, 10, 2, 7, 4, 10, 1, 10, 0, 4, 0, 10, -1],
    [1, 10, 2, 8, 7, 4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [4, 9, 1, 4, 1, 7, 7, 1, 3, -1, -1, -1, -1, -1, -1, -1],
    [4, 9, 1, 4, 1, 7, 0, 8, 1, 8, 7, 1, -1, -1, -1, -1],
    [4, 0, 3, 7, 4, 3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [4, 8, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [9, 10, 8, 10, 11, 8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [3, 0, 9, 3, 9, 11, 11, 9, 10, -1, -1, -1, -1, -1, -1, -1],
    [0, 1, 10, 0, 10, 8, 8, 10, 11, -1, -1, -1, -1, -1, -1, -1],
    [3, 1, 10, 11, 3, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [1, 2, 11, 1, 11, 9, 9, 11, 8, -1, -1, -1, -1, -1, -1, -1],
    [3, 0, 9, 3, 9, 11, 1, 2, 9, 2, 11, 9, -1, -1, -1, -1],
    [0, 2, 11, 8, 0, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [3, 2, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [2, 3, 8, 2, 8, 10, 10, 8, 9, -1, -1, -1, -1, -1, -1, -1],
    [9, 10, 2, 0, 9, 2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [2, 3, 8, 2, 8, 10, 0, 1, 8, 1, 10, 8, -1, -1, -1, -1],
    [1, 10, 2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [1, 3, 8, 9, 1, 8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [0, 9, 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [0, 3, 8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1],
    [
        -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    ],
];

#[cfg(test)]
mod tests {
    use super::*;
    use crate::terrain::voxel::{Voxel, VoxelMaterial};
    use crate::terrain::voxel_block::{BlockRange, SampleLattice};

    /// Densities along an axis a surface crosses at `surface`, in voxels,
    /// solid below: the distance clamped at one voxel, as terrain writes it.
    fn clamped_distance(at: f32, surface: f32) -> f32 {
        (surface - at).clamp(-1.0, 1.0)
    }

    /// Wherever the surface crosses the cell, the slope at a sample beside it
    /// is the field's true one, though a neighbour is clamped.
    #[test]
    fn a_slope_beside_the_surface_reads_true_past_a_clamped_neighbour() {
        for surface in [0.1_f32, 0.3, 0.5, 0.7, 0.9] {
            let at = |i: f32| clamped_distance(i, surface);
            let slope = axis_slope(Some(at(-1.0)), at(0.0), Some(at(1.0)), 1.0);
            assert!((slope + 1.0).abs() < 1e-6, "surface at {surface}: {slope}");
        }
    }

    /// Unclamped either side, or clamped both sides, it is the central
    /// difference; at the grid's edge, the one-sided one it has.
    #[test]
    fn a_slope_is_central_unless_one_neighbour_alone_is_clamped() {
        assert_eq!(axis_slope(Some(0.6), 0.1, Some(-0.4), 1.0), -0.5);
        assert_eq!(axis_slope(Some(1.0), 1.0, Some(1.0), 1.0), 0.0);
        assert_eq!(axis_slope(None, 0.1, Some(-0.4), 1.0), -0.5);
        assert_eq!(axis_slope(Some(0.6), 0.1, None, 1.0), -0.5);
    }

    /// An all-air block of `n³` unit-spaced samples with its origin at zero.
    fn block(n: usize) -> VoxelBlock {
        VoxelBlock::air(SampleLattice::new(Point3::origin(), [0, 0, 0], 1.0, [n; 3]))
    }

    fn voxel(density: f32) -> Voxel {
        Voxel {
            density,
            material: if density > 0.0 {
                VoxelMaterial::Rock
            } else {
                VoxelMaterial::Air
            },
            opened: false,
        }
    }

    #[test]
    fn flat_terrain_normals_point_up() {
        // 4x4x4 grid with the bottom half solid and the top half air.
        let mut grid = block(4);
        grid.fill(&BlockRange::new([0..4, 0..4, 0..4]), voxel(-1.0));
        for x in 0..4 {
            for z in 0..4 {
                grid.set(x, 0, z, voxel(1.0));
                grid.set(x, 1, z, voxel(1.0));
                grid.set(x, 2, z, voxel(0.0)); // partial-air voxel on the surface
                grid.set(x, 3, z, voxel(-1.0));
            }
        }
        let mc = MarchingCubes::new();
        let mesh = mc.generate_range(&grid, [0, 0, 0], [usize::MAX; 3]);
        assert!(!mesh.normals.is_empty(), "mesh should have normals");
        for (i, n) in mesh.normals.iter().enumerate() {
            assert!(n.y > 0.9, "normal {i} should point up, got {:?}", n);
        }
    }

    #[test]
    fn crater_floor_normals_point_up() {
        // Simulates a destroyed pit carved into flat terrain.
        // Column layout (bottom to top):
        //   y=0..3: deep solid (survived)        density=1
        //   y=4..6: destroyed solid              density=-1
        //   y=7: original partial-air voxel      density=0 (surface material)
        //   y=8: air above original surface      density=-1
        let mut grid = block(9);
        grid.fill(&BlockRange::new([0..9, 0..9, 0..9]), voxel(-1.0));
        for x in 0..9 {
            for z in 0..9 {
                for y in 0..=3 {
                    grid.set(x, y, z, voxel(1.0));
                }
                grid.set(x, 7, z, voxel(0.0));
            }
        }
        let mc = MarchingCubes::new();
        let mesh = mc.generate_range(&grid, [0, 0, 0], [usize::MAX; 3]);
        assert!(!mesh.normals.is_empty());
        // Expect triangles on the crater floor (y transition 3->4) to have upward normals.
        for (i, (p, n)) in mesh.positions.iter().zip(mesh.normals.iter()).enumerate() {
            if p.y > 3.0 && p.y < 5.0 {
                assert!(
                    n.y > 0.9,
                    "crater floor normal {i} at {:?} should point up, got {:?}",
                    p,
                    n
                );
            }
        }
    }

    #[test]
    fn flat_terrain_binary_density_normals_point_up() {
        // Pre-fix style: no partial-air voxel, just binary +1/-1.
        let mut grid = block(4);
        grid.fill(&BlockRange::new([0..4, 0..4, 0..4]), voxel(-1.0));
        for x in 0..4 {
            for z in 0..4 {
                grid.set(x, 0, z, voxel(1.0));
                grid.set(x, 1, z, voxel(1.0));
                // y=2, y=3 remain air
            }
        }
        let mc = MarchingCubes::new();
        let mesh = mc.generate_range(&grid, [0, 0, 0], [usize::MAX; 3]);
        assert!(!mesh.normals.is_empty(), "mesh should have normals");
        for (i, n) in mesh.normals.iter().enumerate() {
            assert!(n.y > 0.9, "normal {i} should point up, got {:?}", n);
        }
    }

    /// Corner offsets within a cell, in the order `process_cell` samples them.
    const CORNER_OFFSETS: [(i32, i32, i32); 8] = [
        (0, 0, 0),
        (1, 0, 0),
        (1, 0, 1),
        (0, 0, 1),
        (0, 1, 0),
        (1, 1, 0),
        (1, 1, 1),
        (0, 1, 1),
    ];

    /// Two cells sharing a lattice edge only agree on the vertex if they
    /// interpolate it in the same direction, which holds exactly when every
    /// edge in the table runs along a positive axis.
    #[test]
    fn every_edge_runs_along_a_positive_axis() {
        for (i, (v0, v1)) in EDGE_CONNECTIONS.iter().enumerate() {
            let a = CORNER_OFFSETS[*v0];
            let b = CORNER_OFFSETS[*v1];
            let delta = (b.0 - a.0, b.1 - a.1, b.2 - a.2);
            assert!(
                matches!(delta, (1, 0, 0) | (0, 1, 0) | (0, 0, 1)),
                "edge {i} runs {delta:?}, which is not a positive unit axis"
            );
        }
    }

    /// The components that do not vary along a lattice edge must come back
    /// bit-identical, or the vertex drifts off the shared plane.
    #[test]
    fn interpolation_leaves_the_constant_components_exact() {
        let a = Point3::new(149.0, 11.5, 51.0);
        let b = Point3::new(149.5, 11.5, 51.0);
        for step in 0..=100 {
            let p = edge_point(a, b, step as f32 / 100.0);
            assert_eq!(p.y, 11.5, "y drifted at t = {step}/100");
            assert_eq!(p.z, 51.0, "z drifted at t = {step}/100");
        }
    }

    /// A closed surface must mesh watertight: every edge shared by exactly two
    /// triangles, matched on exact positions rather than a tolerance.
    ///
    /// The tolerance is the point. Vertex matching downstream snaps positions
    /// to a grid, so a sub-micron disagreement between two cells is invisible
    /// until it happens to straddle a snapping boundary — and then it opens a
    /// hole somewhere unrelated to the change that caused it.
    #[test]
    fn a_closed_surface_meshes_watertight_on_exact_positions() {
        let n = 16;
        let mut grid = block(n);
        let centre = Point3::new(7.5, 7.5, 7.5);
        for x in 0..n {
            for y in 0..n {
                for z in 0..n {
                    // An off-lattice radius and an irrational-ish warp keep the
                    // crossings away from the round values a symmetric field
                    // would produce.
                    let p = Point3::new(x as f32, y as f32, z as f32);
                    let d = (p - centre).magnitude();
                    let warp = 0.37 * (p.x * 0.7).sin() * (p.z * 1.3).cos();
                    grid.set(x, y, z, voxel(5.3 + warp - d));
                }
            }
        }

        let mc = MarchingCubes::new();
        let mesh = mc.generate_range(&grid, [0, 0, 0], [usize::MAX; 3]);
        assert!(!mesh.positions.is_empty(), "the sphere should mesh");

        let key = |p: Point3<f32>| (p.x.to_bits(), p.y.to_bits(), p.z.to_bits());
        let mut edges: std::collections::HashMap<_, usize> = std::collections::HashMap::new();
        for tri in mesh.indices.chunks(3) {
            let p: Vec<_> = tri
                .iter()
                .map(|i| key(mesh.positions[*i as usize]))
                .collect();
            for i in 0..3 {
                let (a, b) = (p[i], p[(i + 1) % 3]);
                let edge = if a <= b { (a, b) } else { (b, a) };
                *edges.entry(edge).or_default() += 1;
            }
        }

        let open = edges.values().filter(|count| **count != 2).count();
        assert_eq!(open, 0, "{open} of {} edges are not shared", edges.len());
    }
}
