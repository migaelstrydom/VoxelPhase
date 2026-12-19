//! Every object of a level gauged, and every piece a blast broke off one:
//! its colliders against what it draws.

use std::path::Path;
use std::time::Instant;

use nalgebra::{Isometry3, Point3};
use rustc_hash::FxHashMap;
use specs::{Entity, Join, WorldExt};

use super::blast::{set_off_each, Aftermath};
use super::lying::{lying, Lying};
use super::stand::Stand;
use crate::collision::{ConvexShape, Triangle};
use crate::components::{ModelInstance, RigidBodyComponent};
use crate::fit::{
    gauge_where, look_triangles, model_triangles, Collided, Drawn, Fit, Fitter, HullFitter,
    HullLimits, Shapes, Tolerance,
};
use crate::fracture::CompoundFracture;
use crate::glass::GlassBubbles;
use crate::level::load_level;
use crate::level_check::{build_terrain, RestTrial};
use crate::model::PartLooks;
use crate::physics::{ColliderHandle, PhysicsWorld, RigidBodyHandle};
use crate::terrain::TerrainWorld;

/// What to gauge of a level.
pub struct Survey<'a> {
    /// How far apart both surfaces are sampled, m.
    pub spacing: f32,
    /// Only the objects whose label holds this, if given: a kind's name.
    pub only: Option<&'a str>,
    /// Gauge each compound as it is once its glass bubbles have burst:
    /// without their colliders or their looks.
    pub burst: bool,
    /// Where a character's capsule stood, to say how far it was from each
    /// object it was near.
    pub stands: &'a [Stand],
    /// Grenades set off in order before anything is gauged, each played
    /// out until what it broke lies still.
    pub blasts: &'a [Point3<f32>],
    /// Fit each body's look, and each part's, afresh within these limits:
    /// what the fitter would make of it, beside what it collides as.
    pub refit: Option<HullLimits>,
}

/// How near a capsule must be to an object for its standing there to be
/// reported against it, m.
const NEAR: f32 = 1.0;

/// A capsule stood at a point, against one object.
#[derive(Debug, Clone, Copy)]
pub struct Standing {
    /// Where the capsule's middle is, in the world.
    pub at: Point3<f32>,
    /// How far it is from the object's colliders, m: about nothing if it
    /// rests on them.
    pub from_colliders: f32,
    /// How far it is from what is drawn of the object, m: how far it
    /// floats off it, or under nothing, how deep it is sunk in.
    pub from_drawn: f32,
}

/// Colliders gauged against what is drawn of them.
#[derive(Debug, Clone)]
pub struct Measured {
    /// The fit, its worst points in the world.
    pub fit: Fit,
    pub colliders: usize,
    /// How many triangles are drawn.
    pub triangles: usize,
    /// How many edges of what is drawn are open: `proud` means little
    /// where there are any.
    pub open_edges: usize,
    /// Each capsule of the survey that stood near them.
    pub stands: Vec<Standing>,
    /// What the fitter would make of what is drawn, if the survey asked.
    pub refit: Option<Refit>,
}

/// What the fitter made of a look.
#[derive(Debug, Clone)]
pub struct Refit {
    /// How many hulls it made.
    pub hulls: usize,
    /// How many corners they have in all.
    pub corners: usize,
    /// How they fit all that is drawn, under the ground too; its worst
    /// points in the world.
    pub fit: Fit,
    /// How long the fitting took, s.
    pub seconds: f32,
}

/// One body of a level, gauged.
#[derive(Debug, Clone)]
pub struct ObjectFit {
    /// The object it is a body of, as the rest trial names it; for a piece
    /// a blast broke off, the object it came off and where it lies.
    pub label: String,
    /// How it lies on the ground, if it is a piece a blast broke off.
    pub lying: Option<Lying>,
    /// All its colliders against all that is drawn of it, where neither is
    /// under the ground: how it fits as it stands.
    pub whole: Measured,
    /// Each part of a compound against its own look: how it would fit as
    /// a piece come loose. Empty for a body that is not a compound.
    pub parts: Vec<Measured>,
}

/// A level's objects gauged, and what each blast made of them first.
#[derive(Debug, Clone)]
pub struct Surveyed {
    pub aftermaths: Vec<Aftermath>,
    pub objects: Vec<ObjectFit>,
}

/// Spawns `level` headless, sets off `spec`'s blasts and gauges every body
/// that draws something: each object, and each piece broken off one.
pub fn survey(level: &Path, spec: &Survey) -> Result<Surveyed, String> {
    let level = load_level(level).map_err(|error| error.to_string())?;
    let mut trial = RestTrial::spawn(&level, build_terrain(&level));
    let labels = labels(&trial);
    let (aftermaths, lineage) = set_off_each(trial.world_mut(), spec.blasts);

    let world = trial.world();
    let terrain = trial.terrain();
    let physics = &trial.physics().world;
    let entities = world.entities();
    let bodies = world.read_storage::<RigidBodyComponent>();
    let looks = world.read_storage::<PartLooks>();
    let models = world.read_storage::<ModelInstance>();
    let compounds = world.read_storage::<CompoundFracture>();
    let glass = world.read_storage::<GlassBubbles>();

    let mut objects = Vec::new();
    for (entity, handle) in (&entities, &bodies).join() {
        let root = lineage.root(entity);
        let Some(origin) = labels.get(&root) else {
            continue;
        };
        if spec.only.is_some_and(|only| !origin.contains(only)) {
            continue;
        }
        let Some(body) = physics.body(handle.0) else {
            continue;
        };
        let piece = root != entity;
        let to_world = Isometry3::from_parts(body.position().coords.into(), body.rotation());
        let mut placed = placed_colliders(physics, body.colliders());
        if let Some(glass) = glass.get(entity).filter(|_| spec.burst) {
            placed.retain(|(handle, _, _)| glass.bubbles.iter().all(|b| b.collider != *handle));
        }

        let (drawn, parts) = match (looks.get(entity), models.get(entity)) {
            (Some(looks), _) => {
                let mut whole = Vec::new();
                for (collider, at, _) in &placed {
                    if let Some(look) = looks.get(*collider) {
                        look_triangles(look, at, &mut whole);
                    }
                }
                let parts = compounds
                    .get(entity)
                    .map(|compound| part_fits(compound, looks, &placed, &to_world, spec))
                    .unwrap_or_default();
                (whole, parts)
            }
            (None, Some(instance)) => {
                let mut whole = Vec::new();
                model_triangles(&instance.model, &mut whole);
                (whole, Vec::new())
            }
            (None, None) => continue,
        };
        let all: Vec<&Placed> = placed.iter().collect();
        let Some(solids) = Solids::new(drawn, &all) else {
            continue;
        };
        let label = if piece {
            let at = body.position();
            format!(
                "piece of {origin}, now at ({:.1}, {:.1}, {:.1})",
                at.x, at.y, at.z
            )
        } else {
            origin.clone()
        };
        objects.push(ObjectFit {
            label,
            lying: piece
                .then(|| solids.lying(&to_world, spec, &terrain))
                .flatten(),
            whole: solids.measured(&to_world, spec, Some(&terrain)),
            parts,
        });
    }
    Ok(Surveyed {
        aftermaths,
        objects,
    })
}

/// The trial's name for each of its objects, by the entity of each of the
/// object's bodies.
fn labels(trial: &RestTrial) -> FxHashMap<Entity, String> {
    let world = trial.world();
    let named: FxHashMap<RigidBodyHandle, &str> = trial
        .labelled_bodies()
        .map(|(label, handle)| (handle, label))
        .collect();
    (
        &world.entities(),
        &world.read_storage::<RigidBodyComponent>(),
    )
        .join()
        .filter_map(|(entity, body)| Some((entity, (*named.get(&body.0)?).to_owned())))
        .collect()
}

/// A collider, its frame on its body and its solid: the gauge measures convex
/// shapes, and a triangle surface by the solid beside it. That stands proud
/// of the triangles' hollows, so `proud` never flatters the surface; `sunk`
/// may, the solid covering what the triangles leave outside.
type Placed = (ColliderHandle, Isometry3<f32>, ConvexShape);

fn placed_colliders(physics: &PhysicsWorld, colliders: &[ColliderHandle]) -> Vec<Placed> {
    colliders
        .iter()
        .filter_map(|&handle| {
            let collider = physics.collider(handle)?;
            Some((handle, *collider.offset(), collider.shape().solid().clone()))
        })
        .collect()
}

/// Each part of `compound` that is on this body and has a look, gauged
/// alone.
fn part_fits(
    compound: &CompoundFracture,
    looks: &PartLooks,
    placed: &[Placed],
    to_world: &Isometry3<f32>,
    spec: &Survey,
) -> Vec<Measured> {
    compound
        .graph
        .parts()
        .iter()
        .filter_map(|part| {
            let own: Vec<&Placed> = placed
                .iter()
                .filter(|(handle, _, _)| part.colliders.contains(handle))
                .collect();
            let mut drawn = Vec::new();
            for (collider, at, _) in &own {
                if let Some(look) = looks.get(*collider) {
                    look_triangles(look, at, &mut drawn);
                }
            }
            Some(Solids::new(drawn, &own)?.measured(to_world, spec, None))
        })
        .collect()
}

/// What is drawn of something and what it collides as, both in its body's
/// frame.
struct Solids {
    drawn: Drawn,
    shapes: Shapes,
    triangles: usize,
    colliders: usize,
}

impl Solids {
    /// `None` if nothing is drawn or nothing collides.
    fn new(drawn: Vec<Triangle>, colliders: &[&Placed]) -> Option<Self> {
        if drawn.is_empty() || colliders.is_empty() {
            return None;
        }
        Some(Self {
            triangles: drawn.len(),
            drawn: Drawn::new(drawn),
            shapes: Shapes::new(colliders.iter().map(|(_, at, shape)| (*at, shape.clone()))),
            colliders: colliders.len(),
        })
    }

    /// How it lies on `ground`, as a loose piece.
    fn lying(
        &self,
        to_world: &Isometry3<f32>,
        spec: &Survey,
        ground: &TerrainWorld,
    ) -> Option<Lying> {
        lying(
            &self.drawn,
            &self.shapes,
            to_world,
            ground,
            |p| ground.is_mesh_solid_at(p.x, p.y, p.z),
            spec.spacing,
        )
    }

    /// The fit, its worst points in the world, judged only where `ground`,
    /// if given, is not solid; and each of `spec`'s capsules that stood
    /// near.
    fn measured(
        &self,
        to_world: &Isometry3<f32>,
        spec: &Survey,
        ground: Option<&TerrainWorld>,
    ) -> Measured {
        let fit = gauge_where(&self.drawn, &self.shapes, spec.spacing, |p| {
            let p = to_world * p;
            ground.is_none_or(|ground| !ground.is_mesh_solid_at(p.x, p.y, p.z))
        });
        let stands = spec
            .stands
            .iter()
            .map(|stand| Standing {
                at: stand.at,
                from_colliders: stand.clearance(to_world, |p| self.shapes.outside(p)),
                from_drawn: stand.clearance(to_world, |p| self.drawn.outside(p)),
            })
            .filter(|standing| standing.from_colliders.min(standing.from_drawn) < NEAR)
            .collect();
        Measured {
            fit: Fit {
                worst_proud: to_world * fit.worst_proud,
                worst_sunk: to_world * fit.worst_sunk,
                ..fit
            },
            colliders: self.colliders,
            triangles: self.triangles,
            open_edges: self.drawn.open_edges(),
            stands,
            refit: spec.refit.map(|limits| self.refit(limits, to_world)),
        }
    }

    /// What the fitter makes of all that is drawn, within `limits`.
    fn refit(&self, limits: HullLimits, to_world: &Isometry3<f32>) -> Refit {
        let start = Instant::now();
        let fitted = HullFitter::new(limits).fit(&self.drawn, Tolerance::STANDING);
        Refit {
            hulls: fitted.hulls.len(),
            corners: fitted
                .hulls
                .iter()
                .map(|(_, hull)| hull.vertices.len())
                .sum(),
            fit: Fit {
                worst_proud: to_world * fitted.fit.worst_proud,
                worst_sunk: to_world * fitted.fit.worst_sunk,
                ..fitted.fit
            },
            seconds: start.elapsed().as_secs_f32(),
        }
    }
}
