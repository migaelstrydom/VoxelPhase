//! Which faces of a division each tile and each corner has, and which
//! tiles meet, so that asking about one tile reads its own faces and its
//! neighbours', not every face of the solid.

use super::cells::{Cells, TileId};

/// A division's faces, by index, under each tile they bound and each corner
/// they have, each list in the order the faces stand; and each tile's
/// neighbours.
#[derive(Debug, Clone)]
pub(super) struct FaceIndex {
    /// The faces bounding each tile: those behind which it lies, and those
    /// it lies ahead of.
    by_tile: Vec<Vec<u32>>,
    /// The faces at each corner.
    by_corner: Vec<Vec<u32>>,
    /// The tiles each tile meets at a corner, lowest first.
    neighbours: Vec<Vec<TileId>>,
}

impl FaceIndex {
    /// The index of `cells`, which are in `tiles` tiles.
    pub fn of(cells: &Cells, tiles: usize) -> Self {
        let mut by_tile = vec![Vec::new(); tiles];
        let mut by_corner = vec![Vec::new(); cells.corners.len()];
        for (index, face) in cells.faces.iter().enumerate() {
            let index = index as u32;
            by_tile[face.behind.0].push(index);
            if let Some(ahead) = face.ahead {
                by_tile[ahead.0].push(index);
            }
            for corner in face.corners {
                by_corner[corner as usize].push(index);
            }
        }
        let mut neighbours = vec![Vec::new(); tiles];
        for faces in &by_corner {
            let mut met: Vec<TileId> = faces
                .iter()
                .map(|&face| &cells.faces[face as usize])
                .flat_map(|face| [Some(face.behind), face.ahead])
                .flatten()
                .collect();
            met.sort_unstable();
            met.dedup();
            for &tile in &met {
                neighbours[tile.0].extend(met.iter().filter(|&&other| other != tile));
            }
        }
        for met in &mut neighbours {
            met.sort_unstable();
            met.dedup();
        }
        Self {
            by_tile,
            by_corner,
            neighbours,
        }
    }

    /// The tiles `tile` meets at a corner, lowest first.
    pub fn neighbours(&self, tile: TileId) -> &[TileId] {
        &self.neighbours[tile.0]
    }

    /// The faces bounding `tile`, in order.
    pub fn of_tile(&self, tile: TileId) -> &[u32] {
        &self.by_tile[tile.0]
    }

    /// The faces with any of `corners` among theirs, each once, in order.
    pub fn at_corners(&self, corners: impl IntoIterator<Item = u32>) -> Vec<u32> {
        let mut faces: Vec<u32> = corners
            .into_iter()
            .flat_map(|corner| self.by_corner[corner as usize].iter().copied())
            .collect();
        faces.sort_unstable();
        faces.dedup();
        faces
    }
}
