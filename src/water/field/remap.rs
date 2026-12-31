//! Carrying the field across a terrain edit.
//!
//! An edit re-pairs a few columns' spans. The water standing in each old
//! span moves into the new span that holds its old floor, so a crater under
//! water leaves the water where it was, over a floor that has dropped away,
//! and the flow law does the rest. Where the edit has broken through the floor
//! into the span below, there is nothing under that water but the floor down
//! there, and it is left to fall (`dropped`). What a new span has no room for under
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

use super::cells::{ChunkWater, FieldCells, CELL_AREA};
use super::dropped::Loosed;
use super::faces::{face_owners, lay_faces, link_faces, owned_face, SeaBoundary};
use super::ground::ChunkGround;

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
    /// Water that has lost the floor between it and the span below, for the
    /// caller to let fall: it is in no cell.
    pub loosed: Vec<Loosed>,
    /// The slots of the chunks whose faces were laid again.
    pub laid: Vec<usize>,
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
        let fresh = ChunkGround::from_spans(coord, graph.chunk_at_slot(slot));
        let (old_ground, old) = cells.relay(slot, fresh);
        let (ground, new) = (&cells.ground[slot], &mut cells.water[slot]);
        let names: Vec<Option<u32>> = (old_ground.cell_columns())
            .map(|(local, ordinal)| {
                let column = coord.column(local);
                let now = if repaired.contains(&column) {
                    ordinals.get(&(column, ordinal)).copied().flatten()?
                } else {
                    ordinal
                };
                ground.flat(local, now).map(|flat| flat as u32)
            })
            .collect();
        for (from, to) in names.iter().enumerate() {
            // The span below in the same column is in the same new span, and
            // that reaches up past the water: the floor between them is gone.
            // One roofed over lower down is a pocket under the water, which
            // `pass_up` finds its place.
            let top = old_ground.bed[from] as f64 + old.depth[from];
            let broken_through = |to: u32| {
                let merged = from > 0 && names[from - 1] == Some(to);
                merged && ground.ceiling[to as usize] as f64 >= top
            };
            match to {
                Some(to) if old.depth[from] > 0.0 && broken_through(*to) => {
                    carried.loosed.push(Loosed {
                        into: SpanIndex {
                            slot: slot as u32,
                            flat: *to,
                        },
                        bed: old_ground.bed[from],
                        depth: old.depth[from],
                    });
                }
                Some(to) => take_water(new, *to as usize, &old, from),
                None => carried.lost += old.depth[from] * CELL_AREA,
            }
        }
        for local in (0..COLUMNS_PER_CHUNK).filter(|&l| repaired.contains(&coord.column(l))) {
            let column = ground.column(local);
            let rooms: SmallVec<[f64; 4]> =
                (column.clone()).map(|flat| ground.headroom(flat)).collect();
            pass_up(&mut new.depth[column], &rooms);
        }
        carried.renames.chunks.insert(slot as u32, names);
    }

    for &slot in &owners {
        lay_faces(cells, slot, graph, sea);
    }
    for Running { from, to, q } in running {
        let ends = carried.renames.now(from).zip(carried.renames.now(to));
        if let Some(at) = ends.and_then(|(from, to)| owned_face(cells, from, to)) {
            *cells.q_mut(at) += q;
        }
    }
    let relinked: Vec<usize> = owners
        .iter()
        .flat_map(|&slot| {
            let c = cells.ground[slot].coord;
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
    carried.laid = owners;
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
fn take_water(new: &mut ChunkWater, to: usize, old: &ChunkWater, from: usize) {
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
            let faces = cells.ground[slot].faces.iter().zip(&cells.flow[slot].q);
            let carrying = faces.filter(|(_, &q)| q != 0.0);
            carrying.map(move |(face, &q)| Running {
                from: SpanIndex {
                    slot: slot as u32,
                    flat: face.a,
                },
                to: face.b,
                q,
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector2;

    use super::*;
    use crate::water::field::testing::{cell, chunk_of, every_face, open, undermine};

    #[test]
    fn what_the_water_carries_goes_with_it_to_the_name_its_cell_has_now() {
        let (mut graph, mut cells) = chunk_of(|_, _| open(0.0));
        let wet = cell(5, 5);
        *cells.depth_mut(wet) = 1.5;
        cells.water[0].foam[wet.flat as usize] = 0.7;
        cells.water[0].velocity[wet.flat as usize] = Vector2::new(2.0, -1.0);
        let pouring = (every_face(&cells).into_iter())
            .find(|&at| cells.owner(at) == wet)
            .unwrap();
        *cells.q_mut(pouring) = 3.0;
        let ahead = cells.face(pouring).b;

        let carried = undermine(&mut graph, &mut cells);
        let now = carried.renames.now(wet).expect("its ground is still there");
        assert_eq!(now.flat, wet.flat + 1);
        assert_eq!((cells.depth(now), cells.foam(now)), (1.5, 0.7));
        assert_eq!(cells.velocity(now), Vector2::new(2.0, -1.0));
        let mut running = every_face(&cells);
        running.retain(|&at| cells.q(at) != 0.0);
        assert_eq!(running.len(), 1);
        assert_eq!((cells.owner(running[0]), cells.q(running[0])), (now, 3.0));
        assert_eq!(Some(cells.face(running[0]).b), carried.renames.now(ahead));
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
