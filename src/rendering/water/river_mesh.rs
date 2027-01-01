//! River surfaces as the renderer holds them: the surface itself, vertices that
//! carry their own height, depth and flow, one draw each; and the water
//! falling from it, a body a fall or a jet, each drawn on its own because they
//! are blended over every surface, the farthest first.

use nalgebra::Point3;

use crate::collision::AABB;
use crate::water::ids::SurfaceId;

use super::sources::SurfaceSources;
use super::vertex::{FallVertex, RiverVertex};

/// One surface's draw.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RiverDraw {
    pub id: SurfaceId,
    /// Its triangles, in `RiverMesh::indices`.
    pub first_index: u32,
    pub index_count: u32,
}

/// One body of falling water, with the foam where it lands: a fall's
/// curtain, or a jet.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sheet {
    /// The surface it is drawn with.
    pub surface: SurfaceId,
    /// Its triangles, in `RiverMesh::fall_indices`.
    pub first_index: u32,
    pub index_count: u32,
    /// The vertex halfway along it, in `RiverMesh::falls`, which says how far
    /// away it is.
    pub middle: u32,
    /// The box around its vertices.
    pub bounds: AABB,
}

/// River surfaces and their falling water.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct RiverMesh {
    pub vertices: Vec<RiverVertex>,
    pub indices: Vec<u32>,
    /// One for each surface with anything to draw, water falling included.
    pub draws: Vec<RiverDraw>,
    pub falls: Vec<FallVertex>,
    pub fall_indices: Vec<u32>,
    pub sheets: Vec<Sheet>,
    /// Where each vertex reads its water, for a surface that can be read
    /// again without being laid out; empty in a mesh joined from several.
    pub sources: SurfaceSources,
}

impl RiverMesh {
    /// The box around its vertices, each where it stands before the draw
    /// raises it by swell and ripples; `None` without any.
    pub fn bounds(&self) -> Option<AABB> {
        let surface = (self.vertices.iter()).map(|v| Point3::new(v.xz.x, v.surface, v.xz.y));
        let falls = self.falls.iter().map(|v| v.position);
        let mut points = surface.chain(falls);
        let first = points.next()?;
        let (min, max) = points.fold((first, first), |(min, max), p| (min.inf(&p), max.sup(&p)));
        Some(AABB::new(min, max))
    }

    /// Note the falling water's triangles from `first_index` on as one body of
    /// it, drawn with `surface`, `middle` the vertex halfway along it.
    pub fn add_sheet(&mut self, surface: SurfaceId, first_index: u32, middle: u32) {
        let indices = &self.fall_indices[first_index as usize..];
        let start = self.falls[middle as usize].position;
        let (min, max) = (indices.iter())
            .map(|&i| self.falls[i as usize].position)
            .fold((start, start), |(min, max), p| (min.inf(&p), max.sup(&p)));
        self.sheets.push(Sheet {
            surface,
            first_index,
            index_count: indices.len() as u32,
            middle,
            bounds: AABB::new(min, max),
        });
    }

    /// Make its triangles the draw of surface `id`.
    pub fn close(&mut self, id: SurfaceId) {
        if !self.indices.is_empty() || !self.sheets.is_empty() {
            self.draws.push(RiverDraw {
                id,
                first_index: 0,
                index_count: self.indices.len() as u32,
            });
        }
    }

    /// How much of everything it holds.
    pub fn size(&self) -> MeshSize {
        MeshSize {
            vertices: self.vertices.len(),
            indices: self.indices.len(),
            draws: self.draws.len(),
            falls: self.falls.len(),
            fall_indices: self.fall_indices.len(),
            sheets: self.sheets.len(),
        }
    }

    /// Empty it, keeping its room.
    pub fn clear(&mut self) {
        self.vertices.clear();
        self.indices.clear();
        self.draws.clear();
        self.falls.clear();
        self.fall_indices.clear();
        self.sheets.clear();
    }

    /// Add another mesh's surfaces after this one's.
    pub fn append(&mut self, other: &RiverMesh) {
        let at = self.size();
        self.vertices.extend_from_slice(&other.vertices);
        self.falls.extend_from_slice(&other.falls);
        self.indices.extend(other.indices_from(at));
        self.fall_indices.extend(other.fall_indices_from(at));
        self.draws.extend(other.draws_from(at));
        self.sheets.extend(other.sheets_from(at));
    }

    /// Put `other`'s surfaces, no more and no less than before, where they were
    /// added when this one was `at` that size.
    pub fn overwrite(&mut self, at: MeshSize, other: &RiverMesh) {
        fn put<T>(room: &mut [T], from: impl Iterator<Item = T>) {
            room.iter_mut().zip(from).for_each(|(old, new)| *old = new);
        }
        self.vertices[at.vertices..][..other.vertices.len()].copy_from_slice(&other.vertices);
        self.falls[at.falls..][..other.falls.len()].copy_from_slice(&other.falls);
        put(&mut self.indices[at.indices..], other.indices_from(at));
        put(
            &mut self.fall_indices[at.fall_indices..],
            other.fall_indices_from(at),
        );
        put(&mut self.draws[at.draws..], other.draws_from(at));
        put(&mut self.sheets[at.sheets..], other.sheets_from(at));
    }

    /// What names its vertices and triangles, as they are named in a mesh it
    /// is added to `at` that size.
    fn indices_from(&self, at: MeshSize) -> impl Iterator<Item = u32> + '_ {
        self.indices.iter().map(move |i| i + at.vertices as u32)
    }

    fn fall_indices_from(&self, at: MeshSize) -> impl Iterator<Item = u32> + '_ {
        self.fall_indices.iter().map(move |i| i + at.falls as u32)
    }

    fn draws_from(&self, at: MeshSize) -> impl Iterator<Item = RiverDraw> + '_ {
        self.draws.iter().map(move |draw| RiverDraw {
            first_index: draw.first_index + at.indices as u32,
            ..*draw
        })
    }

    fn sheets_from(&self, at: MeshSize) -> impl Iterator<Item = Sheet> + '_ {
        self.sheets.iter().map(move |sheet| Sheet {
            first_index: sheet.first_index + at.fall_indices as u32,
            middle: sheet.middle + at.falls as u32,
            ..*sheet
        })
    }
}

/// How much a mesh holds, by its lists.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct MeshSize {
    pub vertices: usize,
    pub indices: usize,
    pub draws: usize,
    pub falls: usize,
    pub fall_indices: usize,
    pub sheets: usize,
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector2;

    use super::*;

    #[test]
    fn the_box_holds_every_vertex_at_its_surface() {
        let vertex = |x: f32, surface: f32, z: f32| RiverVertex {
            xz: Vector2::new(x, z),
            surface,
            depth: 1.0,
            flow: Vector2::zeros(),
            foam: 0.0,
        };
        let mesh = RiverMesh {
            vertices: vec![
                vertex(1.0, 2.0, 3.0),
                vertex(-1.0, 5.0, 4.0),
                vertex(0.0, 1.0, -2.0),
            ],
            ..RiverMesh::default()
        };
        let bounds = mesh.bounds().unwrap();
        assert_eq!(bounds.min, Point3::new(-1.0, 1.0, -2.0));
        assert_eq!(bounds.max, Point3::new(1.0, 5.0, 4.0));
        assert!(RiverMesh::default().bounds().is_none());
    }
}
