//! A pile cut into slabs for several threads to sweep at once, without
//! changing what the solve produces.
//!
//! Gauss-Seidel order matters: a manifold must see what every earlier one did
//! to its bodies. It does not matter between manifolds with no body in
//! common. So the order is kept body by body: each body deals its manifolds
//! numbered tickets, in the order they are solved, and serves them in turn.
//!
//! ```text
//!        slab 0   │   slab 1   │   slab 2        a thread each, top to bottom
//!      ┌───┬───┐  │ ┌───┬───┐  │ ┌───┐
//!      │   │   │  │ │   │   │  │ │   │
//!      ├───┼───┼──┼─┼───┼───┼──┼─┼───┤
//!      │   │   │  ▲ │   │   │  ▲ │   │
//!      └───┴───┘  │ └───┴───┘  │ └───┘
//!                 └─ only pairs across a cut ever wait for another thread
//! ```
//!
//! Every body gets the same impulses in the same order as when the manifolds
//! are solved one by one, so the result is the same, bit for bit, however the
//! pile is cut. Nothing waits for a whole sweep to end: the next one starts at
//! the top while this one is still at the bottom.
//!
//! Only bodies some manifold can move deal tickets. Ground, however many stand
//! on it, is only read.

use nalgebra::Point3;
use std::sync::atomic::{AtomicU32, Ordering};

use super::contact_row::ManifoldPair;

/// How finely positions are told apart when choosing where to cut.
const BINS: usize = 256;

/// What the joints are called among a sweep's items; every other item is a
/// manifold, by its index.
const JOINTS: u32 = u32::MAX;

/// A body with items in more than one slab.
const SEVERAL: u32 = u32::MAX;

/// A body with no items yet.
const NONE: u32 = u32::MAX - 1;

/// One thing to solve, once a sweep.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Item {
    /// Every joint of the island, before any manifold.
    Joints,
    Manifold(usize),
}

/// A manifold's place in the order one of its bodies is worked on in.
#[derive(Debug, Clone, Copy, Default)]
struct Ticket {
    body: u32,
    /// Its place among the body's items in a sweep.
    turn: u32,
    /// How many items a sweep has for the body.
    a_sweep: u32,
}

/// An item with the tickets it holds.
#[derive(Debug, Clone, Copy)]
struct Ticketed {
    /// The manifold, or [`JOINTS`].
    item: u32,
    /// Tickets held, the first `held` of them. The joints hold turn 0 of each
    /// of their bodies instead.
    tickets: [Ticket; 2],
    held: u8,
    /// When it is solved among the items of its slab.
    rank: u32,
}

/// An island's items cut into slabs. Rebuilt every substep; the buffers are
/// kept to avoid reallocating.
#[derive(Debug, Default)]
pub(crate) struct Slabs {
    /// The items of each slab, in the order they are solved.
    slabs: Vec<Vec<Ticketed>>,
    /// The bodies the joints act on.
    joint_bodies: Vec<u32>,
    /// How many items a sweep has for each body.
    items_of: Vec<u32>,
    /// How many items each body has served, over every sweep.
    served: Vec<AtomicU32>,
    /// Whether any item can move each body.
    movable: Vec<bool>,
    /// How long a chain of items leads up to each body's next one.
    chain: Vec<u32>,
    /// The slab each body's items are in, or [`SEVERAL`], or [`NONE`].
    slab_of_body: Vec<u32>,
}

impl Slabs {
    /// Cut an island into `count` slabs of about as many manifolds each,
    /// across the direction it is longest in.
    ///
    /// `pairs` are the bodies of each manifold and `points` where each is, in
    /// the order they are solved; `joint_bodies` the slots the joints act on,
    /// each once; `body_count` the number of solver slots.
    pub fn cut(
        &mut self,
        count: usize,
        pairs: &[Option<ManifoldPair>],
        points: impl Iterator<Item = Point3<f32>> + Clone,
        joint_bodies: &[usize],
        body_count: usize,
    ) {
        self.movable.clear();
        self.movable.resize(body_count, false);
        let moved = pairs.iter().flatten().flat_map(ManifoldPair::moved);
        for slot in moved.chain(joint_bodies.iter().copied()) {
            self.movable[slot] = true;
        }
        self.items_of.clear();
        self.items_of.resize(body_count, 0);
        self.served.clear();
        self.served.resize_with(body_count, AtomicU32::default);
        self.chain.clear();
        self.chain.resize(body_count, 0);
        self.slab_of_body.clear();
        self.slab_of_body.resize(body_count, NONE);
        self.slabs.resize_with(count, Vec::new);
        self.slabs.iter_mut().for_each(Vec::clear);

        self.joint_bodies.clear();
        self.joint_bodies
            .extend(joint_bodies.iter().map(|slot| *slot as u32));
        if !joint_bodies.is_empty() {
            for slot in joint_bodies {
                self.items_of[*slot] = 1;
                self.chain[*slot] = 1;
                self.slab_of_body[*slot] = 0;
            }
            self.slabs[0].push(Ticketed {
                item: JOINTS,
                tickets: Default::default(),
                held: 0,
                rank: 0,
            });
        }

        let cuts = Cuts::choose(count, points.clone());
        for (manifold, (pair, point)) in pairs.iter().zip(points).enumerate() {
            let mut ticketed = Ticketed {
                item: manifold as u32,
                tickets: Default::default(),
                held: 0,
                rank: 0,
            };
            for slot in pair.iter().flat_map(ManifoldPair::both) {
                if self.movable[slot] {
                    ticketed.tickets[ticketed.held as usize] = Ticket {
                        body: slot as u32,
                        turn: self.items_of[slot],
                        a_sweep: 0,
                    };
                    ticketed.held += 1;
                    self.items_of[slot] += 1;
                }
            }
            let slab = cuts.slab_of(&point);
            let bodies = ticketed.tickets[..ticketed.held as usize].iter();
            let bodies = bodies.map(|ticket| ticket.body as usize);
            ticketed.rank = bodies.clone().map(|b| self.chain[b]).max().unwrap_or(0);
            for body in bodies {
                self.chain[body] = ticketed.rank + 1;
                let known = &mut self.slab_of_body[body];
                *known = if [NONE, slab as u32].contains(known) {
                    slab as u32
                } else {
                    SEVERAL
                };
            }
            self.slabs[slab].push(ticketed);
        }
        self.put_in_order();
    }

    /// Order each slab so that it is seldom left waiting for another: by how
    /// long a chain of items leads up to each, so none comes long before
    /// what it waits for, and among equals those another slab waits for first.
    /// A body's items stay in the order of its tickets, each ending a longer
    /// chain than the one before.
    fn put_in_order(&mut self) {
        for slab in &mut self.slabs {
            for item in slab.iter_mut() {
                let bodies = &mut item.tickets[..item.held as usize];
                for ticket in bodies.iter_mut() {
                    ticket.a_sweep = self.items_of[ticket.body as usize];
                }
                let waited_for = bodies
                    .iter()
                    .any(|ticket| self.slab_of_body[ticket.body as usize] == SEVERAL);
                item.rank = item.rank * 2 + u32::from(!waited_for);
            }
            slab.sort_by_key(|item| item.rank);
        }
    }

    /// How many items slab `slab` has in a sweep.
    pub fn len(&self, slab: usize) -> usize {
        self.slabs[slab].len()
    }

    /// The slab's `index`th item.
    pub fn item(&self, slab: usize, index: usize) -> Item {
        match self.slabs[slab][index].item {
            JOINTS => Item::Joints,
            manifold => Item::Manifold(manifold as usize),
        }
    }

    /// Whether it is the item's turn, in sweep `sweep`, at each of its bodies.
    /// If so, everything done to them before is seen by this thread.
    pub fn is_ready(&self, slab: usize, index: usize, sweep: u32) -> bool {
        self.tickets(slab, index).all(|ticket| {
            let turn = sweep * ticket.a_sweep + ticket.turn;
            self.served[ticket.body as usize].load(Ordering::Acquire) == turn
        })
    }

    /// Let the next item at each of this one's bodies go ahead, once this one
    /// has been solved in sweep `sweep`.
    pub fn serve_next(&self, slab: usize, index: usize, sweep: u32) {
        for ticket in self.tickets(slab, index) {
            // Nobody else writes the counter while it is this item's turn.
            let turn = sweep * ticket.a_sweep + ticket.turn;
            self.served[ticket.body as usize].store(turn + 1, Ordering::Release);
        }
    }

    fn tickets(&self, slab: usize, index: usize) -> impl Iterator<Item = Ticket> + '_ {
        let ticketed = &self.slabs[slab][index];
        let joint_bodies = if ticketed.item == JOINTS {
            self.joint_bodies.as_slice()
        } else {
            &[]
        };
        ticketed.tickets[..ticketed.held as usize]
            .iter()
            .copied()
            .chain(joint_bodies.iter().map(|body| Ticket {
                body: *body,
                turn: 0,
                a_sweep: self.items_of[*body as usize],
            }))
    }
}

/// Where a pile is cut.
struct Cuts {
    /// The axis it is cut across: 0 for x, 2 for z.
    axis: usize,
    /// Where the first bin starts.
    from: f32,
    /// Bins per metre.
    per_metre: f32,
    /// Which slab each bin is in.
    slab_of_bin: [u8; BINS],
}

impl Cuts {
    /// Cut across the longer horizontal axis: a pile leans on what is under
    /// it, so its items depend on each other most from top to bottom.
    fn choose(count: usize, points: impl Iterator<Item = Point3<f32>> + Clone) -> Self {
        let mut low = Point3::from([f32::INFINITY; 3]);
        let mut high = Point3::from([f32::NEG_INFINITY; 3]);
        for point in points.clone() {
            low = low.inf(&point);
            high = high.sup(&point);
        }
        let extent = high - low;
        let axis = if extent.x >= extent.z { 0 } else { 2 };
        let mut cuts = Self {
            axis,
            from: low[axis],
            per_metre: (BINS - 1) as f32 / extent[axis].max(1.0e-3),
            slab_of_bin: [0; BINS],
        };

        let mut in_bin = [0usize; BINS];
        let mut total = 0;
        for point in points {
            in_bin[cuts.bin(&point)] += 1;
            total += 1;
        }
        let mut before = 0;
        for (slab, here) in cuts.slab_of_bin.iter_mut().zip(in_bin) {
            let middle = before + here / 2;
            *slab = (middle * count / total.max(1)).min(count - 1) as u8;
            before += here;
        }
        cuts
    }

    fn bin(&self, point: &Point3<f32>) -> usize {
        (((point[self.axis] - self.from) * self.per_metre) as usize).min(BINS - 1)
    }

    fn slab_of(&self, point: &Point3<f32>) -> usize {
        self.slab_of_bin[self.bin(point)] as usize
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A manifold between two bodies that can both move.
    fn between(a: usize, b: usize) -> Option<ManifoldPair> {
        Some(ManifoldPair {
            slots: (Some(a), b),
            moves: (true, true),
        })
    }

    /// A manifold of `b` on a body `a` that it cannot move.
    fn on_ground(a: usize, b: usize) -> Option<ManifoldPair> {
        Some(ManifoldPair {
            slots: (Some(a), b),
            moves: (false, true),
        })
    }

    /// Manifolds a metre apart along x, in `count` slabs.
    fn cut(count: usize, pairs: &[Option<ManifoldPair>], joints: &[usize]) -> Slabs {
        let points = (0..pairs.len()).map(|k| Point3::new(k as f32, 0.0, 0.0));
        let mut slabs = Slabs::default();
        slabs.cut(count, pairs, points, joints, 8);
        slabs
    }

    /// The items that may be solved now, in sweep `sweep`.
    fn ready(slabs: &Slabs, sweep: u32) -> Vec<Item> {
        let places = (0..slabs.slabs.len()).flat_map(|s| (0..slabs.len(s)).map(move |i| (s, i)));
        places
            .filter(|(slab, index)| slabs.is_ready(*slab, *index, sweep))
            .map(|(slab, index)| slabs.item(slab, index))
            .collect()
    }

    fn solve(slabs: &Slabs, item: Item, sweep: u32) {
        let places = (0..slabs.slabs.len()).flat_map(|s| (0..slabs.len(s)).map(move |i| (s, i)));
        let (slab, index) = places
            .into_iter()
            .find(|(slab, index)| slabs.item(*slab, *index) == item)
            .expect("it is in a slab");
        assert!(slabs.is_ready(slab, index, sweep));
        slabs.serve_next(slab, index, sweep);
    }

    #[test]
    fn a_manifold_waits_for_every_earlier_one_it_shares_a_body_with() {
        let slabs = cut(2, &[between(0, 1), between(2, 3), between(1, 2)], &[]);
        assert_eq!(ready(&slabs, 0), [Item::Manifold(0), Item::Manifold(1)]);
        solve(&slabs, Item::Manifold(0), 0);
        assert_eq!(ready(&slabs, 0), [Item::Manifold(1)]);
        solve(&slabs, Item::Manifold(1), 0);
        assert_eq!(ready(&slabs, 0), [Item::Manifold(2)]);
    }

    /// The next sweep starts where this one is over, wherever else it is not.
    #[test]
    fn a_manifold_is_solved_again_once_its_own_bodies_are_done_with() {
        let slabs = cut(2, &[between(0, 1), between(2, 3)], &[]);
        assert_eq!(ready(&slabs, 1), []);
        solve(&slabs, Item::Manifold(0), 0);
        assert_eq!(ready(&slabs, 1), [Item::Manifold(0)]);
    }

    #[test]
    fn ground_keeps_nothing_waiting() {
        let pairs: Vec<_> = (1..5).map(|body| on_ground(0, body)).collect();
        assert_eq!(ready(&cut(2, &pairs, &[]), 0).len(), 4);
    }

    /// A body one manifold only reads and another moves is not ground.
    #[test]
    fn a_body_any_manifold_moves_is_waited_for_by_those_that_only_read_it() {
        let slabs = cut(1, &[on_ground(0, 1), between(0, 2), on_ground(0, 3)], &[]);
        assert_eq!(ready(&slabs, 0), [Item::Manifold(0)]);
    }

    #[test]
    fn joints_come_before_the_manifolds_of_their_bodies() {
        let slabs = cut(2, &[between(0, 1), between(2, 3)], &[1]);
        assert_eq!(ready(&slabs, 0), [Item::Joints, Item::Manifold(1)]);
        solve(&slabs, Item::Joints, 0);
        assert!(ready(&slabs, 0).contains(&Item::Manifold(0)));
    }

    #[test]
    fn slabs_share_the_manifolds_out_evenly() {
        let pairs: Vec<_> = (0..90).map(|k| on_ground(0, 1 + k % 7)).collect();
        let slabs = cut(3, &pairs, &[]);
        assert!((0..3).all(|slab| slabs.len(slab).abs_diff(30) <= 1));
    }
}
