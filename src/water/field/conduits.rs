//! Conduits: where the field's water runs full under a roof, driven by the
//! head between the open water at its two ends.
//!
//! ```text
//!   lake ▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓            a straight run of faces, every cell
//!   ~~~~ ▓▓▓▓ rock ▓▓▓▓▓▓            between them full to its ceiling,
//!        ├──┬──┬──┬──┤  ~~~~ tail    from one cell with a free surface
//!   ─────┴──┴──┴──┴──┴──────         to another
//! ```
//!
//! The solver's momentum law reads the slope of a free surface, and water
//! pressed against a roof has none: two full cells stand level whatever
//! pushes on them. So the water in a conduit moves as one column, by the
//! difference in head between its ends against what its mouth takes of it
//! (Torricelli, with a discharge coefficient), and every face of the run
//! carries the same discharge, but for making up what the cells between them
//! lose over their other sides, which keeps them full (`keep_full`).
//!
//! Only a straight run between two free surfaces is a conduit, and only while
//! the water at one end or the other covers its mouth: else air gets in. A
//! tunnel that bends, ends blind or has both mouths clear is left to the
//! solver's own law, by which it drains.

use rustc_hash::{FxHashMap, FxHashSet};
use smallvec::SmallVec;

use crate::water::geometry::{SpanIndex, COLUMN_SIZE};
use crate::water::GRAVITY;

use super::cells::{FieldCells, CELL_AREA, FULL_SLACK};
use super::faces::{Face, FaceRef};
use super::flows::{Flows, Taker};
use super::solver::{friction, FlowParams};

/// Most faces a conduit runs through.
const LONGEST: usize = 16;

/// Least opening a conduit's narrowest face must leave, m.
const LEAST_THROAT: f32 = 0.02;

/// Share of the discharge its head would drive through a hole's whole
/// opening that passes: a short tube's, between a sharp-edged orifice's
/// 0.6 and a rounded mouth's 1.
const DISCHARGE: f32 = 0.8;

/// The fastest a conduit's water runs, m/s.
const MAX_SPEED: f32 = 14.0;

/// The least a cell must be about to lose for the conduit through it to make
/// it up, as the discharge that would, m²/s.
const LEAST_LOSS: f32 = 1.0e-6;

/// How near a face's roof the higher of its cells' surfaces must stand for
/// its water to be pressed against it, m: as near as a full cell's.
const PRESSED_SLACK: f32 = FULL_SLACK as f32;

/// A run of faces along one axis whose water moves as one column.
#[derive(Debug, Clone, PartialEq)]
pub struct Conduit {
    /// Its faces, from its − end to its + end.
    pub faces: SmallVec<[FaceRef; 6]>,
    /// The cells with a free surface at its − and + ends.
    pub ends: [SpanIndex; 2],
    /// The middle of the opening at each end: the head its water leaves
    /// against where the water outside stands lower than that.
    pub mouths: [f32; 2],
    /// Its narrowest opening, m.
    pub throat: f32,
}

/// How the water stands at one end of a conduit, m: both its surface, but
/// where the conduit opens by a dip in the end cell's bed.
#[derive(Debug, Clone, Copy)]
pub struct End {
    /// How high it stands against the opening (`FieldCells::level_at`).
    pushes: f32,
    /// How high water from the conduit must rise to come out there.
    surface: f32,
}

impl Conduit {
    /// The cells between its faces, from its − end to its + end.
    fn between<'a>(&'a self, cells: &'a FieldCells) -> impl Iterator<Item = SpanIndex> + 'a {
        let inner = &self.faces[..self.faces.len() - 1];
        inner.iter().map(|&at| cells.face(at).b)
    }

    /// The faces it opens by at its − and + ends.
    fn openings<'a>(&self, cells: &'a FieldCells) -> [&'a Face; 2] {
        let last = self.faces.len() - 1;
        [0, last].map(|index| cells.face(self.faces[index]))
    }

    /// How the water stands at its − and + ends.
    fn standing(&self, cells: &FieldCells) -> [End; 2] {
        let openings = self.openings(cells);
        [0, 1].map(|side| End {
            pushes: cells.level_at(self.ends[side], openings[side]) as f32,
            surface: cells.surface(self.ends[side]) as f32,
        })
    }

    /// Whether its faces would lift water by carrying `flow`: to fill a cell
    /// between them that takes more than it passes on, from an end where the
    /// water stands lower than that cell's roof.
    fn lifts(&self, cells: &FieldCells, flow: &[f32]) -> bool {
        let [low, high] = self.standing(cells).map(|end| end.pushes);
        let mut filled = (self.between(cells).zip(flow.windows(2)))
            .filter(|(_, flow)| flow[0] > flow[1])
            .map(|(cell, flow)| (cells.ceiling(cell), flow));
        filled.any(|(roof, flow)| (flow[0] > 0.0 && low < roof) || (flow[1] < 0.0 && high < roof))
    }

    /// Whether the water at one end or the other stands to the roof of the
    /// opening there.
    fn is_covered(&self, cells: &FieldCells) -> bool {
        (self.standing(cells).iter().zip(self.openings(cells)))
            .any(|(end, opening)| end.pushes >= opening.roof - PRESSED_SLACK)
    }

    /// The head driving its water towards its + end, m: how high the water at
    /// one end pushes over the surface at the other, or over the middle of
    /// the mouth it leaves by where that stands clear of the water outside.
    pub fn head(&self, ends: [End; 2]) -> f32 {
        let over = |from: usize, to: usize| {
            (ends[from].pushes - ends[to].surface.max(self.mouths[to])).max(0.0)
        };
        over(0, 1) - over(1, 0)
    }

    /// Its discharge per metre of face after `dt` seconds, from `q`: the
    /// column's momentum, pushed by its head and held back by the loss at
    /// its mouth and by `friction` (the solver's own, for water this deep
    /// and fast), both taken implicitly so neither reverses it. At rest
    /// against a steady head it carries `DISCHARGE · throat · √(2·g·head)`.
    pub fn driven(&self, q: f32, ends: [End; 2], friction: f32, dt: f32) -> f32 {
        let length = self.faces.len() as f32 * COLUMN_SIZE;
        let speed = q / self.throat;
        let loss = dt * speed.abs() / (2.0 * length * DISCHARGE * DISCHARGE);
        let pushed = speed + dt * GRAVITY * self.head(ends) / length;
        (pushed / (1.0 + friction + loss)).clamp(-MAX_SPEED, MAX_SPEED) * self.throat
    }
}

/// Move each conduit's water as one column over `dt` seconds: every face of
/// it takes the discharge its head drives (`Conduit::driven`), from the mean
/// of what they carried, and keeps the cells between them full.
pub(super) fn drive(cells: &mut FieldCells, p: &FlowParams, dt: f32) {
    let conduits = std::mem::take(&mut cells.conduits);
    for conduit in &conduits {
        let carried = conduit.faces.iter().map(|&at| cells.q(at));
        let q = carried.sum::<f32>() / conduit.faces.len() as f32;
        let ends = conduit.standing(cells);
        let q = conduit.driven(q, ends, friction(q, conduit.throat, dt, p), dt);
        for &at in &conduit.faces {
            *cells.q_mut(at) = q;
        }
    }
    keep_full(cells, &conduits, dt);
    cells.conduits = conduits;
}

/// Have the faces of each conduit make up what the cells between them lose over
/// their other sides in `dt` seconds, and what they lack of being full: those
/// before such a cell carry the more, and those after it the less, by as
/// much between them. Let go, the cell would drain from its roof and break
/// the conduit, and the flow law fill it again, on every other step.
///
/// What would run into such a cell is not passed on: it finds no room there,
/// and the limits hold it back. Nor is what a cell loses made up where water
/// would have to climb to it from an end (`Conduit::lifts`): air gets in as it
/// runs out. Held full, it would run round for ever.
fn keep_full(cells: &mut FieldCells, conduits: &[Conduit], dt: f32) {
    let flows = Flows { cells, dt };
    let mut lost: FxHashMap<u32, Vec<f64>> = FxHashMap::default();
    for cell in conduits.iter().flat_map(|conduit| conduit.between(cells)) {
        (lost.entry(cell.slot)).or_insert_with(|| lost_by_cell(&flows, cell.slot as usize));
    }
    let carried = flows.volume(1.0);
    let mut flow: SmallVec<[f32; 6]> = SmallVec::new();
    for conduit in conduits {
        flow.clear();
        flow.push(0.0);
        for cell in conduit.between(cells) {
            let lost = lost
                .get_mut(&cell.slot)
                .map(|lost| &mut lost[cell.flat as usize]);
            let lost = lost.map_or(0.0, std::mem::take) + cells.room(cell) * CELL_AREA;
            flow.push(flow[flow.len() - 1] - (lost / carried).max(0.0) as f32);
        }
        let mean = flow.iter().sum::<f32>() / flow.len() as f32;
        if flow.iter().all(|more| (more - mean).abs() < LEAST_LOSS) {
            continue;
        }
        for (flow, &at) in flow.iter_mut().zip(&conduit.faces) {
            *flow += cells.q(at) - mean;
        }
        if conduit.lifts(cells, &flow) {
            continue;
        }
        for (&flow, &at) in flow.iter().zip(&conduit.faces) {
            *cells.q_mut(at) = flow;
        }
    }
}

/// What each cell of chunk `slot` loses over all its faces, net, m³.
fn lost_by_cell(flows: &Flows, slot: usize) -> Vec<f64> {
    let mut lost = vec![0.0; flows.cells.ground[slot].len()];
    flows.round(slot, |flow| {
        if flow.giver.slot as usize == slot {
            lost[flow.giver.flat as usize] += flow.volume;
        }
        if let Taker::Across(taker) = flow.taker {
            if taker.slot as usize == slot {
                lost[taker.flat as usize] -= flow.volume;
            }
        }
    });
    lost
}

/// The conduit through `start`: the faces back and on along its axis
/// through every full cell, to a cell with a free surface at each end.
/// None where the run ends blind, runs on too far to follow, is all but shut
/// or has both mouths clear: as it would from any face of it, so those
/// followed are put in `blind`, and a run that comes to one of them is not
/// followed again.
fn through(cells: &FieldCells, start: FaceRef, blind: &mut FxHashSet<FaceRef>) -> Option<Conduit> {
    let mut faces: SmallVec<[FaceRef; 6]> = smallvec::smallvec![start];
    let Some(ends) = follow(cells, start, &mut faces, blind) else {
        blind.extend(faces);
        return None;
    };
    let middle = |at: FaceRef| {
        let face = cells.face(at);
        0.5 * (face.floor + face.roof)
    };
    let opening = |at: &FaceRef| {
        let face = cells.face(*at);
        face.roof - face.floor
    };
    let run = Conduit {
        mouths: [middle(faces[0]), middle(faces[faces.len() - 1])],
        throat: faces.iter().map(opening).fold(f32::INFINITY, f32::min),
        faces,
        ends,
    };
    if run.throat < LEAST_THROAT || !run.is_covered(cells) {
        blind.extend(run.faces);
        return None;
    }
    Some(run)
}

/// Follow the run through `start` to the cell with a free surface at each end
/// of it, and put its faces in `faces`, in order. None where it has not got
/// both, or comes to a face known to be `blind`.
fn follow(
    cells: &FieldCells,
    start: FaceRef,
    faces: &mut SmallVec<[FaceRef; 6]>,
    blind: &FxHashSet<FaceRef>,
) -> Option<[SpanIndex; 2]> {
    let goes_on = |at: FaceRef, faces: &SmallVec<[FaceRef; 6]>| {
        faces.len() <= LONGEST && !blind.contains(&at)
    };
    let mut at = start;
    let low = loop {
        let cell = cells.owner(at);
        if !cells.full(cell) {
            break cell;
        }
        at = cells.face(at).behind?;
        faces.insert(0, at);
        if !goes_on(at, faces) {
            return None;
        }
    };
    let mut at = start;
    let high = loop {
        let cell = cells.face(at).b;
        if !cells.full(cell) {
            break cell;
        }
        at = cells.face(at).ahead?;
        faces.push(at);
        if !goes_on(at, faces) {
            return None;
        }
    };
    Some([low, high])
}

/// Take every face out of the conduit it was in, and return them. A face
/// laid again since is in none.
fn dissolve(cells: &mut FieldCells) -> Vec<FaceRef> {
    let faces: Vec<FaceRef> = (cells.conduits.drain(..))
        .flat_map(|conduit| conduit.faces)
        .collect();
    for at in &faces {
        let marks = &mut cells.flow[at.slot as usize].conduit;
        if let Some(mark) = marks.get_mut(at.index as usize) {
            *mark = None;
        }
    }
    faces
}

/// Whether the water over a face stands against its roof.
#[inline]
pub(super) fn is_pressed(cells: &FieldCells, at: FaceRef) -> bool {
    let face = cells.face(at);
    face.roof.is_finite()
        && cells.surface(cells.owner(at)).max(cells.surface(face.b)) as f32
            >= face.roof - PRESSED_SLACK
}

/// Find the field's conduits again as its water stands. `pressed` are the
/// faces to look from: those whose water stood against their roofs when the
/// solver last stepped. Every conduit has at least one.
///
/// A conduit found from a chunk awake may run on through others asleep, and
/// moves their water with its own. Where one has gone, nothing does any more,
/// and it stops.
pub(super) fn find(cells: &mut FieldCells, pressed: &[FaceRef]) {
    let before = dissolve(cells);
    let mut blind = FxHashSet::default();
    for &start in pressed {
        let found = cells.flow[start.slot as usize].conduit[start.index as usize].is_some();
        if found || blind.contains(&start) {
            continue;
        }
        let Some(conduit) = through(cells, start, &mut blind) else {
            continue;
        };
        let index = cells.conduits.len() as u32;
        for at in &conduit.faces {
            cells.flow[at.slot as usize].conduit[at.index as usize] = Some(index);
        }
        cells.conduits.push(conduit);
    }
    for at in before {
        // A chunk laid again since is awake.
        if !cells.awake(at.slot as usize) && !cells.runs(at) {
            *cells.q_mut(at) = 0.0;
        }
    }
}

/// Find the field's conduits again after an edit, when the solver has not
/// seen the ground as it is. Left to the flow law for even a step, the water
/// of a hole run full would lose most of its speed.
pub(super) fn find_after_edit(cells: &mut FieldCells) {
    let pressed: Vec<FaceRef> = (cells.awake_slots())
        .flat_map(|slot| cells.faces(slot))
        .filter(|&at| is_pressed(cells, at))
        .collect();
    find(cells, &pressed);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::water::field::faces::face_between;
    use crate::water::field::solver::FieldSolver;
    use crate::water::field::testing::{basin, cell, face_east, open, roofed, undermine};
    use crate::water::geometry::{Span, CHUNK_COLUMNS};

    /// Stand water at `level` in the columns `columns` of every row inside
    /// the rim, as far as their ceilings let it.
    fn fill(cells: &mut FieldCells, columns: std::ops::Range<i32>, level: f64) {
        for k in 1..CHUNK_COLUMNS - 1 {
            for i in columns.clone() {
                let at = cell(i, k);
                let depth = (level - cells.bed(at) as f64).max(0.0);
                let room = (cells.ceiling(at) - cells.bed(at)) as f64;
                *cells.depth_mut(at) = depth.min(room);
            }
        }
    }

    fn run(cells: &mut FieldCells, solver: &mut FieldSolver, seconds: f32) {
        let dt = 1.0 / 60.0;
        for _ in 0..(seconds / dt) as usize {
            let stepped = solver.step(cells, dt);
            find(cells, &stepped.pressed);
        }
    }

    #[test]
    fn two_ponds_joined_under_water_come_level() {
        // A wall over columns 6 to 8 with a tunnel through it, 1 m to 1.5 m up.
        let (_, mut cells) = basin(false, |i, _| match i {
            6..=8 => roofed(1.0, 1.5),
            _ => open(0.0),
        });
        fill(&mut cells, 1..9, 4.0);
        fill(&mut cells, 9..15, 2.0);
        let before = cells.volume();
        let mut solver = FieldSolver::default();
        run(&mut cells, &mut solver, 30.0);
        let (left, right) = (cells.surface(cell(3, 5)), cells.surface(cell(12, 5)));
        assert!((left - right).abs() < 0.05, "{left} against {right}");
        assert!((cells.volume() - before).abs() < 1.0e-6 * before);
    }

    #[test]
    fn a_tunnel_that_leaks_from_its_side_runs_full_all_the_same() {
        // A wall over columns 6 to 8 with a tunnel through it on row 5, and
        // beside its last two cells a pocket that opens onto the low pond.
        let (_, mut cells) = basin(false, |i, k| match (i, k) {
            (6..=8, 5) | (7..=8, 6) => roofed(1.0, 2.0),
            (6..=8, _) => open(50.0),
            _ => open(0.0),
        });
        fill(&mut cells, 1..6, 8.0);
        let mut solver = FieldSolver::default();
        run(&mut cells, &mut solver, 1.0);
        let leak = |cells: &FieldCells| {
            let at = face_between(cells, cell(7, 5), cell(7, 6)).unwrap();
            cells.q(at)
        };
        for step in 0..120 {
            run(&mut cells, &mut solver, 1.0 / 60.0);
            assert!(leak(&cells) > 0.1, "{} m²/s leaks", leak(&cells));
            assert!(cells.full(cell(7, 5)), "drained from its roof, step {step}");
        }
    }

    /// How high the water comes to stand in the middle of a tunnel through
    /// columns 6 to 8, left full between two ponds at `level`: 1.5 m high, but
    /// `middle` where that is. In row 5 its middle opens on a shelf 2.2 m up,
    /// from which water runs back to the first pond.
    fn stands_inside(level: f64, middle: f32) -> f64 {
        let (_, mut cells) = basin(false, |i, k| match (i, k) {
            (6..=7, 6) => open(2.2),
            (7, _) => roofed(0.0, middle),
            (6 | 8, _) => roofed(0.0, 1.5),
            _ => open(0.0),
        });
        fill(&mut cells, 1..15, level);
        fill(&mut cells, 6..9, middle as f64);
        *cells.depth_mut(cell(6, 6)) = 0.0;
        *cells.depth_mut(cell(7, 6)) = 0.0;
        run(&mut cells, &mut FieldSolver::default(), 30.0);
        cells.surface(cell(7, 5))
    }

    #[test]
    fn a_tunnel_drains_once_both_its_mouths_stand_clear() {
        let inside = stands_inside(1.2, 1.5);
        assert!((1.2..1.3).contains(&inside), "{inside}");
    }

    #[test]
    fn a_dome_in_a_tunnel_that_leaks_drains_to_its_leak() {
        let inside = stands_inside(2.0, 3.0);
        assert!((2.0..2.22).contains(&inside), "{inside}");
    }

    /// A tunnel 0 m to 1 m up through columns 6 to 8, and the ground before
    /// it standing at `before`, but that of the last column at 2 m but for a
    /// dip down to the tunnel's mouth.
    fn tunnel_from_a_dip(before: f32) -> FieldCells {
        let (_, cells) = basin(false, |i, _| match i {
            0..=4 => open(before),
            5 => Span {
                floor_min: 0.0,
                ..open(2.0)
            },
            6..=8 => roofed(0.0, 1.0),
            _ => open(0.0),
        });
        cells
    }

    #[test]
    fn a_hole_under_most_of_a_columns_floor_lets_its_water_out() {
        let mut cells = tunnel_from_a_dip(0.0);
        fill(&mut cells, 1..9, 4.0);
        fill(&mut cells, 9..15, 2.0);
        let mut solver = FieldSolver::default();
        run(&mut cells, &mut solver, 30.0);
        let (left, right) = (cells.surface(cell(3, 5)), cells.surface(cell(12, 5)));
        assert!((left - right).abs() < 0.05, "{left} against {right}");
    }

    #[test]
    fn a_film_runs_through_a_dip_as_a_film() {
        let mut cells = tunnel_from_a_dip(2.0);
        fill(&mut cells, 1..6, 2.05);
        let into = face_east(&cells, 5, 5);
        let mut solver = FieldSolver::default();
        for _ in 0..60 {
            solver.step(&mut cells, 1.0 / 60.0);
            let q = cells.q(into);
            assert!(q <= 0.05 * (GRAVITY * 0.05).sqrt(), "{q} m²/s");
        }
        assert!(cells.depth(cell(6, 5)) > 0.0, "it runs");
    }

    #[test]
    fn a_dry_ledge_over_a_dip_neither_drives_water_nor_draws_it_up() {
        let mut cells = tunnel_from_a_dip(2.0);
        fill(&mut cells, 6..15, 1.5);
        let mut solver = FieldSolver::default();
        run(&mut cells, &mut solver, 10.0);
        assert_eq!(cells.depth(cell(5, 5)), 0.0, "the ledge stays dry");
        assert!((6..=8).all(|i| cells.full(cell(i, 5))), "the tunnel full");
        let level = cells.surface(cell(12, 5));
        assert!((level - 1.5).abs() < 1.0e-3, "and the pool at {level}");
    }

    #[test]
    fn a_hole_run_full_passes_what_its_head_drives() {
        // A pond over columns 1 to 10 behind a wall three columns thick,
        // holed 1 m to 1.5 m up, with a drop to the map's edge beyond it.
        let (_, mut cells) = basin(true, |i, _| match i {
            11..=13 => roofed(1.0, 1.5),
            14.. => open(-4.0),
            _ => open(0.0),
        });
        fill(&mut cells, 1..11, 4.0);
        let mut solver = FieldSolver::default();
        run(&mut cells, &mut solver, 1.5);
        let conduit = &cells.conduits[cells.conduits.len() / 2];
        assert_eq!(conduit.faces.len(), 4, "from the pond to the open air");
        let level = cells.surface(conduit.ends[0]) as f32;
        let q = cells.q(conduit.faces[3]);
        let rated = DISCHARGE * 0.5 * (2.0 * GRAVITY * (level - 1.25)).sqrt();
        assert!((q - rated).abs() < 0.1 * rated, "{q} against {rated}");
        let critical = 0.5 * (GRAVITY * 0.5).sqrt();
        assert!(q > 2.0 * critical, "more than a free surface would pass");
    }

    #[test]
    fn a_hole_s_water_runs_on_through_an_edit() {
        let (mut graph, mut cells) = basin(true, |i, _| match i {
            11..=13 => roofed(1.0, 1.5),
            14.. => open(-4.0),
            _ => open(0.0),
        });
        fill(&mut cells, 1..11, 4.0);
        let mut solver = FieldSolver::default();
        run(&mut cells, &mut solver, 1.5);
        let through = |cells: &FieldCells| {
            let conduit = &cells.conduits[cells.conduits.len() / 2];
            (cells.conduits.len(), cells.q(conduit.faces[2]))
        };
        let before = through(&cells);
        undermine(&mut graph, &mut cells);
        find_after_edit(&mut cells);
        assert_eq!(through(&cells), before);
        run(&mut cells, &mut solver, 1.0 / 60.0 + 1.0e-4);
        let after = through(&cells).1;
        assert!(
            (after - before.1).abs() < 0.02 * before.1,
            "{after} from {before:?}"
        );
    }

    #[test]
    fn a_tunnel_that_ends_blind_is_no_conduit() {
        let (_, mut cells) = basin(false, |i, _| match i {
            6..=8 => roofed(1.0, 1.5),
            9.. => open(50.0),
            _ => open(0.0),
        });
        fill(&mut cells, 1..9, 4.0);
        let mut solver = FieldSolver::default();
        run(&mut cells, &mut solver, 2.0);
        assert!(cells.conduits.is_empty());
        assert!(cells.flow[0].conduit.iter().all(Option::is_none));
    }
}
