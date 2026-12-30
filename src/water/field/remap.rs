//! Carrying the field across a terrain edit.
//!
//! An edit re-pairs a few columns' spans. The water standing in each old
//! span moves into the new span that holds its old floor, so a crater under
//! water leaves the water where it was, over a floor that has dropped away,
//! and the flow law does the rest. What a new span has no room for under
//! its roof goes to the span above it. Faces are laid again only in the chunks
//! the edit rebuilt and the chunks owning faces into them, and the water
//! goes on over every face its two cells still share as it ran before.
//!
//! A rebuilt chunk's cells are counted afresh, so whatever names one across
//! an edit looks up what it is called now (`Renames`).

use rustc_hash::{FxHashMap, FxHashSet};
use smallvec::SmallVec;

use crate::water::geometry::{
    Column, SpanChunkCoord, SpanGraph, SpanIndex, SpanRemap, COLUMNS_PER_CHUNK,
};

use super::cells::{FieldCells, FieldChunk, CELL_AREA};
use super::faces::{face_owners, lay_faces, link_faces, owned_face, SeaBoundary};

/// What the cells of the chunks an edit laid out again are called now.
#[derive(Debug, Default)]
pub struct Renames {
    /// By slot, for each chunk laid out again: by an old cell's flat index,
    /// that of the cell its water is in now. None where the ground under it
    /// is gone and it opens onto the void.
    chunks: FxHashMap<u32, Vec<Option<u32>>>,
}

impl Renames {
    /// The cell that holds what the cell called `old` before the edit held.
    pub fn now(&self, old: SpanIndex) -> Option<SpanIndex> {
        let Some(chunk) = self.chunks.get(&old.slot) else {
            return Some(old);
        };
        let flat = chunk.get(old.flat as usize).copied().flatten()?;
        Some(SpanIndex {
            slot: old.slot,
            flat,
        })
    }
}

/// What came of carrying the field across an edit.
#[derive(Debug, Default)]
pub struct Carried {
    pub renames: Renames,
    /// Volume that fell into the void, m³.
    pub lost: f64,
}

/// Carry the cells over a rebuild the graph has already taken.
pub fn carry(
    cells: &mut FieldCells,
    graph: &SpanGraph,
    remap: &SpanRemap,
    sea: Option<SeaBoundary>,
) -> Carried {
    let repaired: FxHashSet<Column> = remap.columns.iter().copied().collect();
    let rebuilt: FxHashSet<SpanChunkCoord> = remap.chunks.iter().copied().collect();
    let owners: Vec<usize> = rebuilt
        .iter()
        .flat_map(|&c| face_owners(c))
        .collect::<FxHashSet<_>>()
        .into_iter()
        .filter_map(|c| graph.slot(c))
        .collect();
    let running = running(cells, &owners);
    let ordinals: FxHashMap<(Column, u8), Option<u8>> = (remap.entries.iter())
        .map(|entry| ((entry.column, entry.old_ordinal), entry.new_ordinal))
        .collect();

    let mut carried = Carried::default();
    for &coord in &rebuilt {
        let Some(slot) = graph.slot(coord) else {
            continue;
        };
        let fresh = FieldChunk::from_spans(coord, graph.chunk_at_slot(slot));
        let old = cells.relay(slot, fresh);
        let new = &mut cells.chunks[slot];
        let names: Vec<Option<u32>> = (old.cell_columns())
            .map(|(local, ordinal)| {
                let column = coord.column(local);
                let now = if repaired.contains(&column) {
                    ordinals.get(&(column, ordinal)).copied().flatten()?
                } else {
                    ordinal
                };
                new.flat(local, now).map(|flat| flat as u32)
            })
            .collect();
        for (from, to) in names.iter().enumerate() {
            match to {
                Some(to) => take_water(new, *to as usize, &old, from),
                None => carried.lost += old.depth[from] * CELL_AREA,
            }
        }
        for local in (0..COLUMNS_PER_CHUNK).filter(|&l| repaired.contains(&coord.column(l))) {
            let column = new.offsets[local] as usize..new.offsets[local + 1] as usize;
            let rooms: SmallVec<[f64; 4]> = (column.clone())
                .map(|flat| (new.ceiling[flat] - new.bed[flat]) as f64)
                .collect();
            pass_up(&mut new.depth[column], &rooms);
        }
        carried.renames.chunks.insert(slot as u32, names);
    }

    for &slot in &owners {
        lay_faces(&mut cells.chunks[slot], graph, sea);
    }
    for Running { from, to, q } in running {
        let ends = carried.renames.now(from).zip(carried.renames.now(to));
        if let Some(at) = ends.and_then(|(from, to)| owned_face(cells, from, to)) {
            cells.chunks[at.slot as usize].faces[at.index as usize].q += q;
        }
    }
    let relinked: Vec<usize> = owners
        .iter()
        .flat_map(|&slot| {
            let c = cells.chunks[slot].coord;
            [(0, 0), (-1, 0), (1, 0), (0, -1), (0, 1)].map(|(dx, dz)| SpanChunkCoord {
                x: c.x + dx,
                z: c.z + dz,
            })
        })
        .collect::<FxHashSet<_>>()
        .into_iter()
        .filter_map(|c| cells.slot_of(c))
        .collect();
    link_faces(cells, &relinked);
    for &coord in &rebuilt {
        for dx in -1..=1 {
            for dz in -1..=1 {
                let near = SpanChunkCoord {
                    x: coord.x + dx,
                    z: coord.z + dz,
                };
                if let Some(slot) = graph.slot(near) {
                    cells.wake(slot);
                }
            }
        }
    }
    carried
}

/// Give cell `to` of `new` the water of cell `from` of `old`: its foam and
/// its velocity with it, but where deeper water is there already.
fn take_water(new: &mut FieldChunk, to: usize, old: &FieldChunk, from: usize) {
    if old.depth[from] > new.depth[to] {
        new.foam[to] = old.foam[from];
        new.velocity[to] = old.velocity[from];
    }
    new.depth[to] += old.depth[from];
}

/// Pass what each of a column's cells holds over the `room` under its roof
/// up to the cell above it, bottom to top. An edit can leave a span with
/// less room than the water it is given: a sheet of ground the re-mesh has
/// drawn across what was one span. The water that stood over the sheet is
/// the upper span's. The top cell has no roof to stand over.
fn pass_up(depth: &mut [f64], room: &[f64]) {
    for cell in 0..depth.len().saturating_sub(1) {
        let over = depth[cell] - room[cell];
        if over > 0.0 {
            depth[cell] -= over;
            depth[cell + 1] += over;
        }
    }
}

/// Water running over a face, by the cells it joins.
struct Running {
    /// The cell that owns the face, and the one across it.
    from: SpanIndex,
    to: SpanIndex,
    q: f32,
}

/// The water running over the faces of the chunks `owners`.
fn running(cells: &FieldCells, owners: &[usize]) -> Vec<Running> {
    (owners.iter())
        .flat_map(|&slot| {
            let faces = cells.chunks[slot].faces.iter().filter(|face| face.q != 0.0);
            faces.map(move |face| Running {
                from: SpanIndex {
                    slot: slot as u32,
                    flat: face.a,
                },
                to: face.b,
                q: face.q,
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector2;

    use super::*;
    use crate::water::field::testing::{cell, chunk_of, open, undermine};

    #[test]
    fn what_the_water_carries_goes_with_it_to_the_name_its_cell_has_now() {
        let (mut graph, mut cells) = chunk_of(|_, _| open(0.0));
        let wet = cell(5, 5);
        *cells.depth_mut(wet) = 1.5;
        cells.chunks[0].foam[wet.flat as usize] = 0.7;
        cells.chunks[0].velocity[wet.flat as usize] = Vector2::new(2.0, -1.0);
        let pouring = (cells.chunks[0].faces.iter())
            .position(|face| face.a == wet.flat)
            .unwrap();
        cells.chunks[0].faces[pouring].q = 3.0;
        let ahead = cells.chunks[0].faces[pouring].b;

        let carried = undermine(&mut graph, &mut cells);
        let now = carried.renames.now(wet).expect("its ground is still there");
        assert_eq!(now.flat, wet.flat + 1);
        let chunk = &cells.chunks[0];
        let flat = now.flat as usize;
        assert_eq!((chunk.depth[flat], chunk.foam[flat]), (1.5, 0.7));
        assert_eq!(chunk.velocity[flat], Vector2::new(2.0, -1.0));
        let running: Vec<_> = chunk.faces.iter().filter(|face| face.q != 0.0).collect();
        assert_eq!(running.len(), 1);
        assert_eq!((running[0].a, running[0].q), (now.flat, 3.0));
        assert_eq!(Some(running[0].b), carried.renames.now(ahead));
        assert_eq!((carried.lost, cells.volume()), (0.0, 1.5 * CELL_AREA));
    }

    #[test]
    fn water_over_a_new_span_s_roof_goes_to_the_span_above() {
        // A pocket 0.27 m high given 0.4 m of water, under open water.
        let mut depth = [0.4, 2.0];
        pass_up(&mut depth, &[0.27, f64::INFINITY]);
        assert!((depth[0] - 0.27).abs() < 1.0e-12 && (depth[1] - 2.13).abs() < 1.0e-12);
        // Through a full span between them.
        let mut depth = [1.5, 0.5, 0.0];
        pass_up(&mut depth, &[1.0, 0.5, f64::INFINITY]);
        assert_eq!(depth, [1.0, 0.5, 0.5]);
        // Water that fits is left where it is.
        let mut depth = [0.2, 0.0];
        pass_up(&mut depth, &[0.27, f64::INFINITY]);
        assert_eq!(depth, [0.2, 0.0]);
    }
}
