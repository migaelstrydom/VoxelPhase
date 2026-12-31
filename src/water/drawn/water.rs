//! Every chunk's water as it is drawn.

use rayon::prelude::*;

use crate::water::field::{Jet, WaterField};
use crate::water::geometry::SpanIndex;

use super::cell::DrawnCell;
use super::chunk::{DrawnChunk, Told};
use super::falls::DrawnFall;
use super::sides::{around, beside};

/// Every chunk's water, as it is drawn.
#[derive(Debug, Clone, Default)]
pub struct DrawnWater {
    /// By slot.
    chunks: Vec<DrawnChunk>,
}

impl DrawnWater {
    /// The water of `field` as it opens.
    pub fn new(field: &WaterField) -> Self {
        let mut drawn = Self::default();
        drawn.update_all(field, 0.0);
        drawn
    }

    /// Take again whatever `field` now shows differently, `clock` seconds in.
    pub fn update_all(&mut self, field: &WaterField, clock: f32) {
        self.update(field, clock, 0..field.cells().len());
    }

    /// Take again whatever `field` now shows differently, `clock` seconds in,
    /// only its chunks in `stepped` having been stepped or laid out again.
    pub fn update(
        &mut self,
        field: &WaterField,
        clock: f32,
        stepped: impl IntoIterator<Item = usize>,
    ) {
        let cells = field.cells();
        self.chunks.resize_with(cells.len(), DrawnChunk::default);
        let mut look = vec![false; cells.len()];
        // Whether a cell is drawn, and whether its surface runs on, turn on
        // the water across its sides, which may be a neighbour's.
        for slot in (stepped.into_iter()).chain(self.restless(field)) {
            look[slot] = true;
            for near in beside(cells.ground(slot).coord) {
                if let Some(near) = cells.slot_of(near) {
                    look[near] = true;
                }
            }
        }
        let told: Vec<(usize, Told)> = (self.chunks.par_iter_mut().enumerate())
            .filter(|(slot, _)| look[*slot])
            .filter_map(|(slot, chunk)| Some((slot, chunk.take(field, slot, clock)?)))
            .collect();
        for (slot, told) in told {
            for (side, near) in around(cells.ground(slot).coord) {
                let Some(near) = cells.slot_of(near) else {
                    continue;
                };
                let laid_anew = told.shape.is_some_and(|sides| sides.reaches(side));
                let near = &mut self.chunks[near];
                near.shape = near.shape.wrapping_add(laid_anew as u32);
                if laid_anew || told.version.reaches(side) {
                    near.version = near.version.wrapping_add(1);
                }
            }
        }
    }

    /// The chunks that may show something else though nothing stepped them.
    fn restless<'a>(&'a self, field: &'a WaterField) -> impl Iterator<Item = usize> + 'a {
        let count = self.chunks.len();
        let was = (0..count).filter(|&slot| self.chunks[slot].restless);
        let falls = (0..count).filter(|&slot| !field.falls().of_slot(slot).is_empty());
        let jets = field.jets().map(|jet| jet.landing.slot as usize);
        was.chain(falls).chain(jets)
    }

    /// How many chunks there are.
    pub fn len(&self) -> usize {
        self.chunks.len()
    }

    pub fn is_empty(&self) -> bool {
        self.chunks.is_empty()
    }

    /// Chunk `slot`'s version: moves whenever its surface would be drawn
    /// differently.
    pub fn version(&self, slot: usize) -> u32 {
        self.chunks[slot].version
    }

    /// The version of chunk `slot`'s layout: moves whenever its surface
    /// would be laid out differently, and no surface laid at one may be read
    /// again at another.
    pub fn shape(&self, slot: usize) -> u32 {
        self.chunks[slot].shape
    }

    pub fn cell(&self, at: SpanIndex) -> &DrawnCell {
        &self.chunks[at.slot as usize].cells[at.flat as usize]
    }

    /// The cells of chunk `slot`, in the field's order.
    pub fn cells(&self, slot: usize) -> &[DrawnCell] {
        &self.chunks[slot].cells
    }

    /// Per face chunk `slot` owns, whether the surface runs on across it.
    pub fn runs_on(&self, slot: usize) -> &[bool] {
        &self.chunks[slot].runs_on
    }

    /// The falls leaving the cells of chunk `slot`, by cell and direction.
    pub fn falls(&self, slot: usize) -> &[DrawnFall] {
        &self.chunks[slot].falls
    }

    /// The fall from cell `from` over its edge in `direction` (an index into
    /// `ORTHOGONAL`), if its water falls there.
    pub fn fall(&self, from: SpanIndex, direction: usize) -> Option<&DrawnFall> {
        let falls = self.falls(from.slot as usize);
        let key = (from.flat, direction as u8);
        falls
            .binary_search_by_key(&key, |f| (f.fall.from.flat, f.fall.direction))
            .ok()
            .map(|at| &falls[at])
    }

    /// The jets landing in chunk `slot`, in the field's order.
    pub fn jets(&self, slot: usize) -> &[Jet] {
        &self.chunks[slot].jets
    }
}
