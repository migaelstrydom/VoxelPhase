//! Fracture-related ECS components.

use nalgebra::Vector3;
use rustc_hash::FxHashMap;
use specs::{Component, VecStorage};

use super::parts::{Bond, Part, PartGraph, PartId};
use crate::physics::{
    BodyTraits, BodyType, ColliderHandle, CollisionFilter, ConstraintHandle, RigidBody,
};

/// What body a piece split off a compound is, beyond where it is and how it
/// moves: the compound's policy for its pieces.
#[derive(Debug, Clone, Copy)]
pub struct PieceTraits {
    /// Linear velocity damping of a piece's body.
    pub linear_damping: f32,
    /// Angular velocity damping of a piece's body.
    pub angular_damping: f32,
    /// How much of gravity a piece feels.
    pub gravity_scale: f32,
    /// What a piece meets and which queries see it; `None` keeps the filter
    /// of the body it came off.
    pub filter: Option<CollisionFilter>,
    /// How many times harder a blow a piece that nothing holds takes before
    /// it breaks further, against what the whole would. Blasts break it as
    /// they would the whole.
    pub toughened: f32,
}

impl Default for PieceTraits {
    /// A loose piece of an ordinary object: barely damped, falling as
    /// everything else does.
    fn default() -> Self {
        Self {
            linear_damping: 0.01,
            angular_damping: 0.005,
            gravity_scale: 1.0,
            filter: None,
            toughened: 1.0,
        }
    }
}

impl PieceTraits {
    /// The body a piece is, coming off `source`. One still `held` by the
    /// world stays as the source was: static if that was, and bedded in
    /// static geometry if that was. A loose one moves, and meets the ground.
    pub fn body(&self, source: &RigidBody, held: bool) -> BodyTraits {
        BodyTraits {
            body_type: if held && source.is_static() {
                BodyType::Static
            } else {
                BodyType::Dynamic
            },
            linear_damping: self.linear_damping,
            angular_damping: self.angular_damping,
            gravity_scale: self.gravity_scale,
            filter: self.filter.unwrap_or(*source.filter()),
            ignores_static: held && source.ignores_static(),
        }
    }
}

/// Marks a compound body as destructible: its parts, the bonds between them
/// and the ties holding it up, and the loads they are judged by.
///
/// A bond breaks when the load on what it would tear off (the side not
/// held by the world through a tie, else the lighter; for a bond in a
/// cycle, which tears nothing off on its own, its two parts where it
/// holds) exceeds what it can take,
/// where the load comes from two sources:
///
/// - a blast, read as its loading per area at the torn-off side's centre of
///   mass (a bond in a cycle: at its anchor) and judged against the bond's
///   `threshold`; and
/// - contact, read as the hardest blow a collider of the torn-off side took
///   ([`contact_blows`](super::contact_blows): the impulse of a hit, a
///   contact that closed fast) felt at the anchor over the bond's reach,
///   and judged against the bond's `toughness`, or this compound's
///   default.
///
/// Resting weight, a structure settling and a player leaning on the object
/// close no contact fast, so they deal no blow; a landing does.
///
/// After breaking, the fracture system finds the groups of parts still
/// bonded, keeps one on this body and splits each other off whole.
///
/// Every record is keyed by part or collider handle, so a piece's share of
/// it is a filter.
#[derive(Component, Debug)]
#[storage(VecStorage)]
pub struct CompoundFracture {
    /// The parts, bonds and ties.
    pub graph: PartGraph,
    /// Contact blow at a bond, in N·s, above which a bond that states no
    /// [`toughness`](super::Bond::toughness) of its own lets go. `None`: such
    /// a bond never breaks on contact.
    ///
    /// Never compared with a bond's blast `threshold`: the two loads are not
    /// the same quantity, and a bond authored to fail under an 8 N·s/m² blast
    /// may have to hold thousands of N·s of its own structure settling.
    pub default_toughness: Option<f32>,
    /// Impulse, in N·s, to hand each part as it comes away this frame. No
    /// entry for a part nobody has pushed.
    ///
    /// Set by whoever severs a part for a reason the solver did not see —
    /// a shard knocked out of a window carries the momentum of what hit it,
    /// and the hit itself was absorbed by the compound before the shard
    /// existed as a part. Consumed at the next split.
    pub kicks: FxHashMap<PartId, Vector3<f32>>,
    /// Constraints of ties given up by severed parts, removed at the next
    /// split: a part that comes away comes away from what held it too.
    pub untied: Vec<ConstraintHandle>,
    /// Whether bonds were removed by something other than this frame's load
    /// judgement, so the split step must run even though no bond broke under
    /// load. Cleared when the split runs.
    pub split_pending: bool,
    /// Whether split-off pieces are handed to the debris budget, which takes
    /// the small ones away once the break has been seen.
    ///
    /// Opt-in per compound: a window's shards are scenery the moment they
    /// land, while the planks of a bridge are still the bridge.
    pub sheds_debris: bool,
    /// Whether the compound is giving itself up: at the next split its ties'
    /// constraints are removed and every bond dropped, so every part becomes
    /// a piece and the heaviest keeps the body.
    pub released: bool,
    /// What body each piece split off this compound is.
    pub pieces: PieceTraits,
    /// How many times harder a blow it takes before it breaks than it was
    /// built to: 1 as built, [`PieceTraits::toughened`] for a piece that broke
    /// off loose, however many breaks ago.
    pub toughened: f32,
}

impl CompoundFracture {
    /// A destructible compound of `graph`'s parts.
    pub fn new(graph: PartGraph) -> Self {
        Self {
            graph,
            default_toughness: None,
            kicks: FxHashMap::default(),
            untied: Vec::new(),
            split_pending: false,
            sheds_debris: false,
            released: false,
            pieces: PieceTraits::default(),
            toughened: 1.0,
        }
    }

    /// Split-off pieces count against the [`DebrisBudget`](super::DebrisBudget).
    pub fn shedding_debris(mut self) -> Self {
        self.sheds_debris = true;
        self
    }

    /// The contact blow, in N·s, that breaks one of this compound's bonds
    /// that states no toughness of its own.
    ///
    /// Measure it: run the object through the impacts it should and should not
    /// survive and read the blows off, as the tests beside its spawnable do.
    /// Guessing gives either a structure that shatters when leaned on or one
    /// that cannot be broken by hand.
    pub fn breaking_on_impact_at(mut self, toughness: f32) -> Self {
        self.default_toughness = Some(toughness);
        self
    }

    /// Split pieces off as `pieces` bodies.
    pub fn with_pieces(mut self, pieces: PieceTraits) -> Self {
        self.pieces = pieces;
        self
    }

    /// Cut every bond and tie that holds `part`, so it comes away at the
    /// next split, and give it `kick` on its way out.
    ///
    /// For a part that fails for a reason the bond judgement cannot see —
    /// it fatigued, or it sat under a hit that a finer structure absorbed —
    /// rather than for a load the solver put through it.
    pub fn sever(&mut self, part: PartId, kick: Vector3<f32>) {
        self.graph.cut_loose(part);
        self.untied.extend(self.graph.untie_part(part));
        *self.kicks.entry(part).or_insert_with(Vector3::zeros) += kick;
        self.split_pending = true;
    }

    /// Break every bond `gone` says no longer holds, for a reason the load
    /// judgement cannot see: what it held by has burnt through. `push` is the
    /// impulse each part such a bond held leaves with, N·s.
    pub fn give_way(
        &mut self,
        gone: impl Fn(&Bond) -> bool,
        push: impl Fn(&Bond, &Part) -> Vector3<f32>,
    ) {
        let bonds = self.graph.bonds().iter();
        let given: Vec<Bond> = bonds.filter(|bond| gone(bond)).copied().collect();
        for bond in &given {
            for part in [bond.a, bond.b] {
                if let Some(held) = self.graph.part(part) {
                    *self.kicks.entry(part).or_insert_with(Vector3::zeros) += push(bond, held);
                }
            }
        }
        if self.graph.break_bonds(|bond| given.contains(bond)) > 0 {
            self.split_pending = true;
        }
    }

    /// Forget the tie of `constraint`, which something other than fracture
    /// has removed: the ground it held the compound to is gone.
    pub fn untie(&mut self, constraint: ConstraintHandle) {
        self.graph.untie(constraint);
    }

    /// Give up every tie and bond at the next split.
    pub fn release(&mut self) {
        self.released = true;
        self.split_pending = true;
    }

    /// The impulse a part leaves with.
    pub fn kick_of(&self, part: PartId) -> Vector3<f32> {
        self.kicks
            .get(&part)
            .copied()
            .unwrap_or_else(Vector3::zeros)
    }

    /// Keep only the parts whose colliders are all among `colliders`, and
    /// their records: what is left once pieces have gone.
    pub fn retain(&mut self, colliders: &[ColliderHandle]) {
        let parts: Vec<PartId> = self
            .graph
            .parts()
            .iter()
            .filter(|part| part.colliders.iter().all(|c| colliders.contains(c)))
            .map(|part| part.id)
            .collect();
        self.graph = self.graph.share(&parts);
        self.kicks.retain(|part, _| parts.contains(part));
    }

    /// The compound of a piece split off with `parts`: their graph, the same
    /// rules, and [toughened](PieceTraits::toughened) if no tie holds it.
    pub fn share(&self, parts: &[PartId]) -> Self {
        let graph = self.graph.share(parts);
        let toughened = if graph.ties().is_empty() {
            self.pieces.toughened
        } else {
            self.toughened
        };
        Self {
            graph,
            toughened,
            default_toughness: self.default_toughness,
            kicks: FxHashMap::default(),
            untied: Vec::new(),
            split_pending: false,
            sheds_debris: self.sheds_debris,
            released: false,
            pieces: self.pieces,
        }
    }
}

#[cfg(test)]
mod tests {
    use generational_arena::Arena;

    use super::*;

    /// Two lone parts of a compound whose pieces are ten times as tough, the
    /// first tied to the world.
    fn compound() -> (CompoundFracture, [PartId; 2]) {
        let mut graph = PartGraph::default();
        let parts = [0, 1].map(|k| graph.add_part([ColliderHandle::for_test(k)]));
        graph.tie(ConstraintHandle(Arena::new().insert(())), parts[0]);
        let fracture = CompoundFracture::new(graph).with_pieces(PieceTraits {
            toughened: 10.0,
            ..PieceTraits::default()
        });
        (fracture, parts)
    }

    #[test]
    fn a_piece_is_toughened_once_and_only_if_nothing_holds_it() {
        let (whole, [held, loose]) = compound();
        assert_eq!(whole.toughened, 1.0);
        assert_eq!(whole.share(&[held]).toughened, 1.0);
        let piece = whole.share(&[loose]);
        assert_eq!(piece.toughened, 10.0);
        assert_eq!(piece.share(&[loose]).toughened, 10.0, "it compounds");
    }
}
