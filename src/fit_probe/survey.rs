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
use crate::collision::Triangle;
use crate::components::{ModelInstance, RigidBodyComponent};
use crate::fit::{
    gauge_where, look_triangles, model_triangles, Collided, Drawn, Fit, Fitter, HullFitter,
    HullLimits, Shapes, Standing, Tolerance,
};
use crate::fracture::CompoundFracture;
use crate::glass::GlassBubbles;
use crate::held::HeldTiles;
use crate::level::load_level;
use crate::level_check::{build_terrain, RestTrial};
use crate::model::PartLooks;
use crate::physics::{ColliderHandle, ColliderShape, PhysicsWorld, RigidBodyHandle};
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
pub struct Stood {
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
    pub stands: Vec<Stood>,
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
    /// How many edges of the triangles it collides as are open: a few where
    /// slivers too small to collide are left out, and many round a hole,
    /// near which `whole` means little.
    pub open_skin: usize,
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
/// that draws something, colliding as it does where it is: each object, and
/// each loose piece broken off one. What still stands of a held solid is one
/// object, however many bodies it is in.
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
    let tilings = world.read_storage::<HeldTiles>();

    let mut gathered: Vec<Gathered> = Vec::new();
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
        let to_world = Isometry3::from_parts(body.position().coords.into(), body.rotation());
        let mut placed = placed_colliders(physics, body.colliders());
        if let Some(glass) = glass.get(entity).filter(|_| spec.burst) {
            placed.retain(|placed| glass.bubbles.iter().all(|b| b.collider != placed.collider));
        }

        let mut drawn = Vec::new();
        let mut parts = Vec::new();
        match (looks.get(entity), models.get(entity)) {
            (Some(looks), _) => {
                for part in &placed {
                    if let Some(look) = looks.get(part.collider) {
                        look_triangles(look, &part.at, &mut drawn);
                    }
                }
                if let Some(compound) = compounds.get(entity) {
                    parts = part_fits(compound, looks, &placed, &to_world, spec);
                }
            }
            (None, Some(instance)) => model_triangles(&instance.model, &mut drawn),
            (None, None) => continue,
        }
        let body = Gathered {
            root,
            is_root: root == entity,
            tiling: tilings.get(entity).cloned(),
            to_world,
            placed,
            drawn,
            parts,
        };
        let same_solid = gathered
            .iter_mut()
            .find(|other| other.is_of_one_solid_with(&body));
        match same_solid {
            Some(solid) => solid.join(body),
            None => gathered.push(body),
        }
    }
    let objects = gathered
        .into_iter()
        .filter_map(|object| {
            let origin = &labels[&object.root];
            object.measured(origin, spec, &terrain)
        })
        .collect();
    Ok(Surveyed {
        aftermaths,
        objects,
    })
}

/// What one row of the survey gauges: a body, or every held body of one
/// solid. Held bodies that came apart from one another, or were spawned
/// apart, stand face to face with no wall between them, for nothing can
/// touch them there (`held::HeldTiles`), so only together do their triangles
/// close.
struct Gathered {
    /// The object it is, or came off.
    root: Entity,
    /// Whether it is the object's own body, or that is among them.
    is_root: bool,
    /// The tiling it is held in, if it is held.
    tiling: Option<HeldTiles>,
    /// The frame of the first body, which the rest is in.
    to_world: Isometry3<f32>,
    placed: Vec<Placed>,
    drawn: Vec<Triangle>,
    /// Its parts, gauged already.
    parts: Vec<Measured>,
}

impl Gathered {
    /// Whether it and `other` are held pieces of one solid.
    fn is_of_one_solid_with(&self, other: &Self) -> bool {
        match (&self.tiling, &other.tiling) {
            (Some(own), Some(other)) => own.is_of_one_solid_with(other),
            _ => false,
        }
    }

    /// Takes in another held body of the same solid.
    fn join(&mut self, other: Self) {
        let here = self.to_world.inv_mul(&other.to_world);
        self.is_root |= other.is_root;
        self.drawn
            .extend(other.drawn.iter().map(|t| moved(t, &here)));
        self.placed
            .extend(other.placed.into_iter().map(|placed| Placed {
                at: here * placed.at,
                ..placed
            }));
        self.parts.extend(other.parts);
    }

    /// Gauged as it stands on `terrain`; `origin` names the object it is or
    /// came off. `None` if nothing is drawn or nothing collides.
    fn measured(self, origin: &str, spec: &Survey, terrain: &TerrainWorld) -> Option<ObjectFit> {
        let solids = Solids::new(self.drawn, self.placed.len(), || as_it_stands(&self.placed))?;
        let at = self.to_world.translation.vector;
        let label = if self.is_root {
            origin.to_owned()
        } else {
            format!(
                "piece of {origin}, now at ({:.1}, {:.1}, {:.1})",
                at.x, at.y, at.z
            )
        };
        Some(ObjectFit {
            label,
            lying: (!self.is_root)
                .then(|| solids.lying(&self.to_world, spec, terrain))
                .flatten(),
            whole: solids.measured(&self.to_world, spec, Some(terrain)),
            open_skin: solids.collided.open_edges(),
            parts: self.parts,
        })
    }
}

/// `triangle` with its frame placed at `at`.
fn moved(triangle: &Triangle, at: &Isometry3<f32>) -> Triangle {
    Triangle::new(at * triangle.v0, at * triangle.v1, at * triangle.v2)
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

/// A collider and its frame on its body.
struct Placed {
    collider: ColliderHandle,
    at: Isometry3<f32>,
    shape: ColliderShape,
}

fn placed_colliders(physics: &PhysicsWorld, colliders: &[ColliderHandle]) -> Vec<Placed> {
    colliders
        .iter()
        .filter_map(|&handle| {
            let collider = physics.collider(handle)?;
            Some(Placed {
                collider: handle,
                at: *collider.offset(),
                shape: collider.shape().clone(),
            })
        })
        .collect()
}

/// What `placed`, a body's colliders, are touched as where they stand: the
/// triangles of a held tile, and the solid of anything else.
fn as_it_stands(placed: &[Placed]) -> Standing {
    let mut skin = Vec::new();
    let mut solids = Vec::new();
    for Placed { at, shape, .. } in placed {
        match shape {
            ColliderShape::Convex(solid) => solids.push((*at, solid.clone())),
            ColliderShape::Surface(surface) => {
                skin.extend(surface.triangles().triangles().iter().map(|t| moved(t, at)))
            }
        }
    }
    Standing::new(skin, Shapes::new(solids))
}

/// What `placed` collide as once loose: each its solid.
fn come_loose<'a>(placed: impl IntoIterator<Item = &'a Placed>) -> Shapes {
    Shapes::new(
        placed
            .into_iter()
            .map(|placed| (placed.at, placed.shape.solid().clone())),
    )
}

/// Each part of `compound` that is on this body and has a look, gauged
/// alone as the loose piece it would be.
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
                .filter(|placed| part.colliders.contains(&placed.collider))
                .collect();
            let mut drawn = Vec::new();
            for placed in &own {
                if let Some(look) = looks.get(placed.collider) {
                    look_triangles(look, &placed.at, &mut drawn);
                }
            }
            let count = own.len();
            let solids = Solids::new(drawn, count, || come_loose(own))?;
            Some(solids.measured(to_world, spec, None))
        })
        .collect()
}

/// What is drawn of something and what it collides as, both in its body's
/// frame.
struct Solids<C> {
    drawn: Drawn,
    collided: C,
    triangles: usize,
    colliders: usize,
}

impl<C: Collided> Solids<C> {
    /// `None` if nothing is drawn or nothing collides: `colliders` counts
    /// what `collided` is made of.
    fn new(drawn: Vec<Triangle>, colliders: usize, collided: impl FnOnce() -> C) -> Option<Self> {
        if drawn.is_empty() || colliders == 0 {
            return None;
        }
        Some(Self {
            triangles: drawn.len(),
            drawn: Drawn::new(drawn),
            collided: collided(),
            colliders,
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
            &self.collided,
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
        let fit = gauge_where(&self.drawn, &self.collided, spec.spacing, |p| {
            let p = to_world * p;
            ground.is_none_or(|ground| !ground.is_mesh_solid_at(p.x, p.y, p.z))
        });
        let stands = spec
            .stands
            .iter()
            .map(|stand| Stood {
                at: stand.at,
                from_colliders: stand.clearance(to_world, |p| self.collided.outside(p)),
                from_drawn: stand.clearance(to_world, |p| self.drawn.outside(p)),
            })
            .filter(|stood| stood.from_colliders.min(stood.from_drawn) < NEAR)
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

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use nalgebra::Vector3;

    use super::*;
    use crate::collision::convex_hull::cube_hull;
    use crate::collision::{SurfaceId, TriangleSurface};
    use crate::fit::{box_triangles, gauge};
    use crate::physics::{ColliderDesc, PhysicsConfig, RigidBodyDesc};

    const SPACING: f32 = 0.02;

    /// Two posts a metre square, a metre apart, as they are drawn.
    fn posts() -> Vec<Triangle> {
        [-1.5, 0.5]
            .into_iter()
            .flat_map(|west| {
                box_triangles(
                    Point3::new(west, -0.5, -0.5),
                    Point3::new(west + 1.0, 0.5, 0.5),
                )
            })
            .collect()
    }

    /// One tile held by a static body as the triangles `skin`, its solid the
    /// box that reaches `half` each way.
    fn held(skin: &[Triangle], half: Vector3<f32>) -> Vec<Placed> {
        let corners: Vec<Point3<f32>> = skin.iter().flat_map(|t| [t.v0, t.v1, t.v2]).collect();
        let indices: Vec<[u32; 3]> = (0..corners.len() as u32 / 3)
            .map(|t| [3 * t, 3 * t + 1, 3 * t + 2])
            .collect();
        let skin = TriangleSurface::new(&corners, &indices, SurfaceId::UNSPECIFIED);
        let mut physics = PhysicsWorld::new(PhysicsConfig::default());
        let body = physics.create_body(RigidBodyDesc::static_body());
        let tile = ColliderDesc::surface(Arc::new(skin), Arc::new(cube_hull(half)), 1000.0);
        let tile = physics.attach_collider(body, tile).expect("a body");
        placed_colliders(&physics, &[tile])
    }

    #[test]
    fn a_held_tile_is_gauged_by_its_triangles_and_as_a_loose_piece_by_its_solid() {
        let drawn = Drawn::new(posts());
        // Its solid bridges the gap between the posts.
        let placed = held(&posts(), Vector3::new(1.5, 0.5, 0.5));

        let standing = as_it_stands(&placed);
        assert_eq!(standing.open_edges(), 0);
        let stands = gauge(&drawn, &standing, SPACING);
        assert!(stands.proud < 1e-5 && stands.sunk < 1e-5, "{stands:?}");

        let loose = gauge(&drawn, &come_loose(&placed), SPACING);
        assert!((loose.proud - 0.5).abs() < SPACING, "{loose:?}");
    }

    #[test]
    fn held_bodies_of_one_solid_close_only_together() {
        // A metre block in two halves, each held by a body of its own in the
        // middle of its half, with no triangles on the seam between them.
        let entity = specs::World::new().entities().create();
        let half = |x: f32, seam: std::ops::Range<usize>| {
            let reach = Vector3::new(0.25, 0.5, 0.5);
            let drawn = box_triangles((-reach).into(), reach.into());
            let mut skin = drawn.clone();
            skin.drain(seam);
            Gathered {
                root: entity,
                is_root: x < 0.0,
                tiling: None,
                to_world: Isometry3::translation(x, 0.0, 0.0),
                placed: held(&skin, reach),
                drawn,
                parts: Vec::new(),
            }
        };
        let (mut west, east) = (half(-0.25, 10..12), half(0.25, 8..10));
        let sunk = |body: &Gathered| {
            let drawn = Drawn::new(body.drawn.clone());
            gauge(&drawn, &as_it_stands(&body.placed), SPACING).sunk
        };
        assert!(sunk(&west) > 0.2, "{}", sunk(&west));
        west.join(east);
        assert_eq!(as_it_stands(&west.placed).open_edges(), 0);
        assert!(sunk(&west) < 1e-5, "{}", sunk(&west));
    }
}
