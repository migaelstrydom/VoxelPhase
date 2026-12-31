//! Where each vertex of a chunk's surface reads its water, so that a surface
//! whose water has moved but kept its shape is read again in place, and not
//! laid out again.
//!
//! Laying a surface out and reading it again go through the same sources, so
//! the two are the same to the bit.

use nalgebra::Vector2;
use smallvec::SmallVec;

use crate::water::drawn::DrawnWater;
use crate::water::field::WaterField;
use crate::water::geometry::SpanIndex;
use crate::water::ids::SurfaceId;

use super::curtain::{Curtain, Lip};
use super::jet::Jet;
use super::river_mesh::RiverMesh;
use super::vertex::RiverVertex;

/// The water at one point of the surface: what a vertex shows but for its
/// place.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Water {
    pub surface: f32,
    pub depth: f32,
    pub flow: Vector2<f32>,
    pub foam: f32,
}

impl Water {
    fn at(vertex: &RiverVertex) -> Self {
        Self {
            surface: vertex.surface,
            depth: vertex.depth,
            flow: vertex.flow,
            foam: vertex.foam,
        }
    }

    /// The mean of the water at some of the surface's `vertices`.
    fn mean(vertices: &[RiverVertex], of: &[u32]) -> Self {
        let share = 1.0 / of.len() as f32;
        let mut mean = Self {
            surface: 0.0,
            depth: 0.0,
            flow: Vector2::zeros(),
            foam: 0.0,
        };
        for &v in of {
            let water = Self::at(&vertices[v as usize]);
            mean.surface += share * water.surface;
            mean.depth += share * water.depth;
            mean.flow += share * water.flow;
            mean.foam += share * water.foam;
        }
        mean
    }

    /// This water at `xz`.
    pub fn vertex(self, xz: Vector2<f32>) -> RiverVertex {
        RiverVertex {
            xz,
            surface: self.surface,
            depth: self.depth,
            flow: self.flow,
            foam: self.foam,
        }
    }
}

/// Where a vertex of the surface reads its water. One that reads other
/// vertices reads only those before it.
#[derive(Debug, Clone, PartialEq)]
pub(super) enum VertexSource {
    /// A corner of the lattice, where some cells of one water meet.
    Corner {
        /// Its cells there, in the field's order, so that every chunk sums
        /// them alike.
        cells: SmallVec<[SpanIndex; 4]>,
        /// The floors of the dry columns there.
        dry: SmallVec<[f32; 2]>,
    },
    /// Midway between two vertices.
    Between([u32; 2]),
    /// The water at a vertex, carried out level from it.
    Carried(u32),
    /// The far side of a shore laid out from the vertices `near`: their water,
    /// run out to nothing, wherever the ground does not end it first.
    Shore { near: SmallVec<[u32; 2]> },
}

impl VertexSource {
    /// Its water, `vertices` being the surface's so far.
    pub fn read(&self, vertices: &[RiverVertex], drawn: &DrawnWater) -> Water {
        match self {
            Self::Corner { cells, dry } => corner_water(cells, dry, drawn),
            Self::Between(ends) => Water::mean(vertices, ends),
            Self::Carried(from) => Water::at(&vertices[*from as usize]),
            Self::Shore { near } => Water {
                depth: 0.0,
                ..Water::mean(vertices, near)
            },
        }
    }
}

/// The water at a corner where `cells` of one water meet beside `dry` columns
/// with their floors at those heights.
///
/// Its height is the mean of its cells' surfaces, each weighed by its depth,
/// so a film draining down a bank above deep water barely lifts the deep
/// water's corner, where a plain mean would stand it in the air over the
/// slope between them, and a cell only just wet barely moves it.
///
/// Its depth is the mean of the cells' depths and nothing for each dry
/// column, but one whose floor stands above the water, where the ground
/// hides it.
pub(super) fn corner_water(cells: &[SpanIndex], dry: &[f32], drawn: &DrawnWater) -> Water {
    let (mut level, mut depth) = (0.0f64, 0.0f64);
    let (mut flow, mut foam) = (Vector2::zeros(), 0.0);
    for &at in cells {
        let cell = drawn.cell(at);
        level += cell.surface.unwrap_or_default() as f64 * cell.depth as f64;
        depth += cell.depth as f64;
        flow += cell.flow;
        foam += cell.foam;
    }
    let count = cells.len() as f32;
    let surface = (level / depth) as f32;
    let banks = dry.iter().filter(|&&floor| floor < surface).count() as f32;
    Water {
        surface,
        depth: depth as f32 / (count + banks),
        flow: flow / count,
        foam: foam / count,
    }
}

/// Where some water stood when a surface was laid out by it: the layout is
/// the right one while the water stands no higher or lower than this.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Stand {
    pub cell: SpanIndex,
    /// The water it is measured from; none for heights in the world.
    pub over: Option<SpanIndex>,
    /// The heights it holds between, m, the first among them.
    pub within: [f32; 2],
}

impl Stand {
    pub fn holds(&self, drawn: &DrawnWater) -> bool {
        let surface = |at: SpanIndex| drawn.cell(at).surface.unwrap_or_default();
        let height = surface(self.cell) - self.over.map_or(0.0, surface);
        self.within[0] <= height && height < self.within[1]
    }
}

/// The curtain of one of the falls leaving a chunk.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct CurtainSource {
    /// The fall it is drawn for, by its cell and direction.
    pub fall: (SpanIndex, u8),
    /// The surface's vertices along the lip it hangs from; none where the
    /// water it leaves has no surface there.
    pub lip: Option<Lip<u32>>,
}

/// Where a chunk's surface and its falling water read their water.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SurfaceSources {
    /// The version of the chunk's layout it was laid out at
    /// (`DrawnWater::shape`).
    pub(super) shape: u32,
    /// Where the water stood that its shores were laid out by.
    pub(super) stands: Vec<Stand>,
    /// By vertex of the surface.
    pub(super) vertices: Vec<VertexSource>,
    pub(super) curtains: Vec<CurtainSource>,
}

/// Read chunk `slot`'s surface again from the water as it is `drawn` now, and
/// lay what falls from it again. False, with nothing read, if the surface must
/// be laid out again too.
pub(super) fn refresh(
    mesh: &mut RiverMesh,
    field: &WaterField,
    drawn: &DrawnWater,
    slot: usize,
) -> bool {
    let sources = &mesh.sources;
    if sources.shape != drawn.shape(slot)
        || sources.vertices.len() != mesh.vertices.len()
        || !sources.stands.iter().all(|stand| stand.holds(drawn))
    {
        return false;
    }
    for (v, source) in sources.vertices.iter().enumerate() {
        let water = source.read(&mesh.vertices, drawn);
        mesh.vertices[v] = water.vertex(mesh.vertices[v].xz);
    }
    lay_falling(mesh, field, drawn, slot);
    true
}

/// Lay the water falling from chunk `slot`'s surface, as `mesh`'s sources have
/// it, and the jets landing on it, in place of any `mesh` had.
pub(super) fn lay_falling(
    mesh: &mut RiverMesh,
    field: &WaterField,
    drawn: &DrawnWater,
    slot: usize,
) {
    mesh.falls.clear();
    mesh.fall_indices.clear();
    mesh.sheets.clear();
    let surface = SurfaceId(slot as u32);
    let curtains = std::mem::take(&mut mesh.sources.curtains);
    for CurtainSource { fall, lip } in &curtains {
        if let Some(fall) = drawn.fall(fall.0, fall.1 as usize) {
            let lip = lip.map(|lip| lip.among(&mesh.vertices));
            Curtain::of(fall, lip, field, drawn).lay(mesh, surface);
        }
    }
    mesh.sources.curtains = curtains;
    for jet in drawn.jets(slot) {
        let landing = field.cells().bed(jet.landing) + drawn.cell(jet.landing).depth;
        if let Some(jet) = Jet::landing(jet, landing) {
            jet.lay(mesh, surface);
        }
    }
}
