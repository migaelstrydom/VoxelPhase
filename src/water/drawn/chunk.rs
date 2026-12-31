//! One chunk's water as it is drawn, and who draws a change in it.

use crate::water::field::{Fall, Jet, WaterField};
use crate::water::geometry::SpanIndex;

use super::cell::{DrawnCell, DEPTH_SEEN};
use super::falls::DrawnFall;
use super::joins::runs_on;
use super::sides::Sides;

/// One chunk's water, as it is drawn.
#[derive(Debug, Clone, Default)]
pub(super) struct DrawnChunk {
    /// Moves whenever its surface would be drawn differently.
    pub(super) version: u32,
    /// Moves whenever its surface would be laid out differently: a cell
    /// come or gone, or water parted or joined.
    pub(super) shape: u32,
    /// The layout its cells were taken in (`FieldCells::generation`).
    generation: Option<u32>,
    /// By cell.
    pub(super) cells: Vec<DrawnCell>,
    /// By face the chunk owns: whether the surface runs on across it.
    pub(super) runs_on: Vec<bool>,
    /// The falls leaving its cells that are drawn, by cell and direction.
    pub(super) falls: Vec<DrawnFall>,
    /// The jets landing in it, in the field's order.
    pub(super) jets: Vec<Jet>,
    /// Whether it may change while its chunk and those round it sleep: foam
    /// fades, and water in the air comes down.
    pub(super) restless: bool,
}

/// Whose surfaces a change is drawn in.
pub(super) struct Told {
    /// Those that would be drawn differently.
    pub(super) version: Sides,
    /// Those that would be laid out differently, if any.
    pub(super) shape: Option<Sides>,
}

impl DrawnChunk {
    /// Take chunk `slot` of `field`, `clock` seconds in, again if anything it
    /// shows has changed by more than can be seen, and say who draws what
    /// changed.
    pub(super) fn take(&mut self, field: &WaterField, slot: usize, clock: f32) -> Option<Told> {
        let cells = field.cells();
        let chunk = &cells.chunks[slot];
        let relaid = self.generation != Some(cells.generation(slot));
        let now: Vec<DrawnCell> = (0..chunk.depth.len())
            .map(|flat| {
                let was = !relaid && self.cells[flat].surface.is_some();
                let at = SpanIndex {
                    slot: slot as u32,
                    flat: flat as u32,
                };
                DrawnCell::of(field, at, was)
            })
            .collect();
        let runs_on: Vec<bool> = (chunk.faces.iter())
            .map(|face| runs_on(field, slot, face))
            .collect();
        // Water that is not drawn is not drawn falling either, unless it bursts
        // out of a hole it fills or has long left its cell.
        let leaves = |fall: &&Fall| {
            let cell = &now[fall.from.flat as usize];
            fall.spent.is_some() || cell.full || cell.surface.is_some()
        };
        let mut falls: Vec<DrawnFall> = (field.falls().of_slot(slot).iter())
            .filter(leaves)
            .map(|fall| DrawnFall::of(field, fall, clock))
            .collect();
        let jets: Vec<Jet> = field
            .jets()
            .filter(|jet| jet.landing.slot as usize == slot)
            .collect();
        self.restless =
            !falls.is_empty() || !jets.is_empty() || now.iter().any(|cell| cell.foam > 0.0);
        if relaid {
            *self = Self {
                version: self.version,
                shape: self.shape,
                generation: Some(cells.generation(slot)),
                cells: now,
                runs_on,
                falls,
                jets,
                restless: self.restless,
            };
            return Some(Told {
                version: Sides::ALL,
                shape: Some(Sides::ALL),
            });
        }

        let column = |flat: u32| chunk.column_of(flat as usize).0;
        let (mut version, mut shape) = (Sides::OWN, None::<Sides>);
        let mut moved = false;
        for (face, (was, now)) in chunk.faces.iter().zip(self.runs_on.iter().zip(&runs_on)) {
            if was != now {
                shape.get_or_insert(Sides::OWN).add(column(face.a));
                if face.b.slot as usize == slot {
                    shape.get_or_insert(Sides::OWN).add(column(face.b.flat));
                }
            }
        }
        // The two lists of falls stand in one order, so where they part they
        // are not the same falls from there on.
        for pair in 0..self.falls.len().max(falls.len()) {
            let was = self.falls.get(pair);
            let same = was
                .zip(falls.get(pair))
                .is_some_and(|(was, now)| was.shapes_alike(now));
            if let Some((was, now)) = was.zip(falls.get_mut(pair)).filter(|_| same) {
                if now.fall.drawn_alike(&was.fall) {
                    // The neighbours draw their falls on into it as they were
                    // last told it is.
                    *now = *was;
                    continue;
                }
            }
            let now = falls.get(pair);
            moved = true;
            for fall in was.into_iter().chain(now) {
                version.add(column(fall.fall.from.flat));
                if !same {
                    let shape = shape.get_or_insert(Sides::OWN);
                    shape.add(column(fall.fall.from.flat));
                }
            }
        }
        if self.jets.len() != jets.len() || !jets.iter().zip(&self.jets).all(|(a, b)| a.same_arc(b))
        {
            shape.get_or_insert(Sides::OWN);
        }
        moved |= shape.is_some()
            || !jets.iter().zip(&self.jets).all(|(a, b)| a.drawn_alike(b))
            || (self.cells.iter().zip(&now)).any(|(was, now)| !was.alike(now, was.depth_seen()));
        if !moved {
            return None;
        }

        for (local, cells) in chunk.offsets.windows(2).enumerate() {
            let border = Sides::on_border(local);
            for flat in cells[0] as usize..cells[1] as usize {
                let (was, now) = (&mut self.cells[flat], now[flat]);
                if border && was.alike(&now, DEPTH_SEEN) {
                    continue;
                }
                version.add(local);
                if !was.shapes_alike(&now) {
                    shape.get_or_insert(Sides::OWN).add(local);
                }
                *was = now;
            }
        }
        self.runs_on = runs_on;
        self.falls = falls;
        self.jets = jets;
        Some(Told { version, shape })
    }
}
