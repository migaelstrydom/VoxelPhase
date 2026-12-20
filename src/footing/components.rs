//! The footings a body stands on, and what is known of those it has lost.

use std::fmt;
use std::sync::Arc;

use nalgebra::{Point3, Vector3};
use specs::{Component, DenseVecStorage};

use super::bed::{Bed, BEDDED};
use super::support::{Held, Outline, ToppleRule, Verdict};
use crate::fracture::{PartGraph, PartId};
use crate::model::Model;
use crate::physics::{
    ColliderHandle, ConstraintHandle, ConstraintKind, PhysicsWorld, RigidBodyHandle,
};

/// How far under a solid's foot the ground must still be there to hold it, m.
const PROBE: f32 = 0.1;

/// One place the ground holds a body.
#[derive(Debug, Clone)]
pub struct Footing {
    /// The constraints holding the body there (a weld, or a pin and a
    /// KeepUpright), removed when the footing goes.
    pub constraints: Vec<ConstraintHandle>,
    /// World-space points whose ground it needs: it goes as soon as the
    /// ground at any one of them does. A post needs one, under its foot.
    pub points: Vec<Point3<f32>>,
    /// The ground it bears on, seen from above. Empty for a footing that
    /// holds whatever stands on it, and is never asked whether it carries it.
    pub outline: Outline,
}

impl Footing {
    /// Welds `body`, where it is, into the ground one solid of it stands in
    /// as `bed` says.
    pub fn weld(world: &mut PhysicsWorld, body: RigidBodyHandle, bed: Bed) -> Option<Self> {
        let rigid = world.body(body)?;
        let turn = rigid.rotation();
        let local = turn.inverse_transform_vector(&(bed.foot - rigid.position()));
        let weld = world.create_constraint(ConstraintKind::world_fixed(
            body,
            bed.foot,
            local,
            &turn,
            0.0,
            f32::MAX,
        ));
        Some(Self {
            constraints: vec![weld],
            points: vec![bed.foot - Vector3::y() * PROBE],
            outline: bed.outline,
        })
    }
}

/// A footing whose ground has gone.
#[derive(Debug, Clone, Copy)]
struct Lost {
    /// The part of a compound that stood on it.
    part: Option<PartId>,
    /// What it bore on, m².
    area: f32,
}

/// Holds an entity's body to the ground by its footings.
///
/// Each goes with its own ground, taking its constraints and nothing else's.
/// When one has gone, or pieces have split off the body, what is left is
/// judged by a [`ToppleRule`]; a body it does not carry is let go of, and
/// loses this component.
#[derive(Component, Clone)]
#[storage(DenseVecStorage)]
pub struct TerrainAnchored {
    footings: Vec<Footing>,
    lost: Vec<Lost>,
    /// Model to swap in when released (e.g. to remove a rope visual that
    /// only makes sense while the constraint is active).
    pub(super) released_model: Option<Arc<Model>>,
    /// Whether its footings, or what stands on them, have changed since it
    /// was last judged.
    pub(super) unjudged: bool,
    /// Seconds until it falls, while its footings do not carry it.
    pub(super) creaking: Option<f32>,
}

impl TerrainAnchored {
    /// Held at one place, whatever stands there, by `constraints`, for as
    /// long as there is ground at every one of `points`.
    pub fn at(constraints: Vec<ConstraintHandle>, points: Vec<Point3<f32>>) -> Self {
        Self::on(vec![Footing {
            constraints,
            points,
            outline: Outline::default(),
        }])
    }

    /// Standing on `footings`.
    pub fn on(footings: Vec<Footing>) -> Self {
        Self {
            footings,
            lost: Vec::new(),
            released_model: None,
            unjudged: false,
            creaking: None,
        }
    }

    /// Drawn as `model` once released.
    pub fn released_as(mut self, model: Arc<Model>) -> Self {
        self.released_model = Some(model);
        self
    }

    pub fn footings(&self) -> &[Footing] {
        &self.footings
    }

    /// Every constraint holding it.
    pub fn constraints(&self) -> impl Iterator<Item = ConstraintHandle> + '_ {
        let footings = self.footings.iter();
        footings.flat_map(|footing| footing.constraints.iter().copied())
    }

    /// Gives up the footings that have a point `gone` is true of, forgetting
    /// the ties they were to `graph`. Returns their constraints, for the
    /// caller to remove.
    pub(super) fn lose_ground(
        &mut self,
        gone: impl Fn(&Point3<f32>) -> bool,
        mut graph: Option<&mut PartGraph>,
    ) -> Vec<ConstraintHandle> {
        let (lost, kept): (Vec<Footing>, Vec<Footing>) = std::mem::take(&mut self.footings)
            .into_iter()
            .partition(|footing| footing.points.iter().any(&gone));
        self.footings = kept;
        self.unjudged |= !lost.is_empty();
        for footing in &lost {
            let untied = footing.constraints.iter().filter_map(|constraint| {
                let graph = graph.as_mut()?;
                graph.untie(*constraint)
            });
            self.lost.push(Lost {
                part: untied.last(),
                area: footing.outline.area(),
            });
        }
        lost.into_iter()
            .flat_map(|footing| footing.constraints)
            .collect()
    }

    /// What becomes of `held` on the footings it has left.
    pub fn verdict(&self, held: &Held, rule: &ToppleRule) -> Verdict {
        let left: Vec<&Outline> = self.footings.iter().map(|f| &f.outline).collect();
        if left.iter().any(|outline| outline.is_empty()) {
            return Verdict::Stands;
        }
        rule.judge(held, &left, self.built())
    }

    /// The ground its footings bore on as built, those it has lost among
    /// them, m².
    pub(super) fn built(&self) -> f32 {
        let left = self.footings.iter().map(|footing| footing.outline.area());
        left.chain(self.lost.iter().map(|lost| lost.area)).sum()
    }

    /// Its share for a piece that split off onto `body` with `graph`'s parts:
    /// the footings whose constraints went with it, and those its parts have
    /// lost. `None` if nothing holds the piece.
    pub(super) fn share(
        &mut self,
        world: &PhysicsWorld,
        body: RigidBodyHandle,
        graph: &PartGraph,
    ) -> Option<Self> {
        let went = |footing: &Footing| {
            let mut held = footing.constraints.iter();
            held.any(|constraint| {
                world
                    .constraint(*constraint)
                    .is_some_and(|c| c.kind.references_body(body))
            })
        };
        let of_piece = |lost: &Lost| lost.part.is_some_and(|part| graph.part(part).is_some());
        let (footings, kept) = std::mem::take(&mut self.footings)
            .into_iter()
            .partition(went);
        self.footings = kept;
        let (lost, kept) = std::mem::take(&mut self.lost)
            .into_iter()
            .partition(of_piece);
        self.lost = kept;
        let share = Self {
            footings,
            lost,
            released_model: None,
            unjudged: true,
            creaking: self.creaking,
        };
        (!share.footings.is_empty()).then_some(share)
    }

    /// Forgets the footings whose constraints something else has removed,
    /// with the part they held: what is left once pieces have split off.
    pub(super) fn keep_what_holds(&mut self, world: &PhysicsWorld) {
        self.footings.retain(|footing| {
            let mut held = footing.constraints.iter();
            held.any(|constraint| world.constraint(*constraint).is_some())
        });
        self.unjudged = true;
    }

    /// Stands each of `pieces`, the parts one part of `graph` on `body` was
    /// cut into, on a footing of its own if it is in the ground, whose
    /// height at `(x, z)` is `ground`; the old part's footing, the one of
    /// the constraints `was`, goes. Nothing changes for a part that stood on
    /// none with an outline.
    pub fn divide(
        &mut self,
        world: &mut PhysicsWorld,
        body: RigidBodyHandle,
        graph: &mut PartGraph,
        was: &[ConstraintHandle],
        pieces: impl IntoIterator<Item = (PartId, ColliderHandle)>,
        ground: impl Fn(f32, f32) -> Option<f32>,
    ) {
        let stood = |footing: &Footing| {
            !footing.outline.is_empty() && footing.constraints.iter().any(|c| was.contains(c))
        };
        let (old, kept): (Vec<Footing>, Vec<Footing>) = std::mem::take(&mut self.footings)
            .into_iter()
            .partition(stood);
        self.footings = kept;
        if old.is_empty() {
            return;
        }
        for constraint in old.into_iter().flat_map(|footing| footing.constraints) {
            world.remove_constraint(constraint);
            graph.untie(constraint);
        }
        for (part, collider) in pieces {
            let Some(footing) = Bed::of_collider(world, body, collider, &ground, BEDDED)
                .and_then(|bed| Footing::weld(world, body, bed))
            else {
                continue;
            };
            for constraint in &footing.constraints {
                graph.tie(*constraint, part);
            }
            self.footings.push(footing);
        }
    }
}

impl fmt::Debug for TerrainAnchored {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("TerrainAnchored")
            .field("footings", &self.footings)
            .field("lost", &self.lost)
            .field("released_model", &self.released_model.is_some())
            .field("creaking", &self.creaking)
            .finish_non_exhaustive()
    }
}
