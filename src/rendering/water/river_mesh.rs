//! River surfaces as the renderer holds them: vertices that carry their own
//! surface height, depth and flow, and one draw per surface. A surface's
//! falling sheets are indexed apart from it, and each apart from the others,
//! because they are blended over every surface, the farthest first.

use nalgebra::Point3;

use crate::collision::AABB;
use crate::water::ids::SurfaceId;

use super::field_sources::SurfaceSources;
use super::vertex::RiverVertex;

/// One surface's draw.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RiverDraw {
    pub id: SurfaceId,
    /// Its surface's triangles, in `RiverMesh::indices`.
    pub first_index: u32,
    pub index_count: u32,
}

/// One body of falling water, with the foam where it lands: a fall's
/// curtain, or a jet.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sheet {
    /// The surface it was built with.
    pub surface: SurfaceId,
    /// Its triangles, in `RiverMesh::sheet_indices`.
    pub first_index: u32,
    pub index_count: u32,
    /// The vertex halfway along it, which says how far away it is.
    pub middle: u32,
}

/// River surfaces, in one vertex and index buffer.
#[derive(Debug, Clone, Default)]
pub struct RiverMesh {
    pub vertices: Vec<RiverVertex>,
    pub indices: Vec<u32>,
    /// The falling sheets' triangles, into the same vertices.
    pub sheet_indices: Vec<u32>,
    pub sheets: Vec<Sheet>,
    pub draws: Vec<RiverDraw>,
    /// Where each vertex reads its water, for a surface that can be read
    /// again without being built; empty for one that cannot, and in a mesh
    /// joined from several.
    pub sources: SurfaceSources,
}

impl RiverMesh {
    /// The box around its vertices, each where it stands before the draw
    /// raises it by swell and ripples; `None` without any.
    pub fn bounds(&self) -> Option<AABB> {
        let first = self.vertices.first()?;
        let at = |v: &RiverVertex| Point3::new(v.xz.x, v.surface, v.xz.y);
        let (mut min, mut max) = (at(first), at(first));
        for v in &self.vertices[1..] {
            let p = at(v);
            min = min.inf(&p);
            max = max.sup(&p);
        }
        Some(AABB::new(min, max))
    }

    /// Note the falling sheets' triangles from `first_index` on as one body
    /// of falling water of `surface`, `middle` the vertex halfway along it.
    pub fn add_sheet(&mut self, surface: SurfaceId, first_index: u32, middle: u32) {
        self.sheets.push(Sheet {
            surface,
            first_index,
            index_count: self.sheet_indices.len() as u32 - first_index,
            middle,
        });
    }

    /// Add another mesh's surfaces after this one's.
    pub fn append(&mut self, other: &RiverMesh) {
        let base = self.vertices.len() as u32;
        let first = self.indices.len() as u32;
        let first_sheet = self.sheet_indices.len() as u32;
        self.vertices.extend_from_slice(&other.vertices);
        self.indices.extend(other.indices.iter().map(|i| i + base));
        self.sheet_indices
            .extend(other.sheet_indices.iter().map(|i| i + base));
        self.sheets.extend(other.sheets.iter().map(|s| Sheet {
            first_index: s.first_index + first_sheet,
            middle: s.middle + base,
            ..*s
        }));
        self.draws.extend(other.draws.iter().map(|d| RiverDraw {
            first_index: d.first_index + first,
            ..*d
        }));
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Vector2, Vector3, Vector4};

    use super::*;

    #[test]
    fn the_box_holds_every_vertex_at_its_surface() {
        let vertex = |x: f32, surface: f32, z: f32| RiverVertex {
            xz: Vector2::new(x, z),
            surface,
            depth: 1.0,
            flow: Vector2::zeros(),
            face: Vector2::zeros(),
            sheet: Vector4::zeros(),
            normal: Vector3::y(),
            fray: 0.0,
            air: 0.0,
            life: Vector2::zeros(),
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
