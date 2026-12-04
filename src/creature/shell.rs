//! A brittle shell a creature wears, broken by the blow that kills it.
//!
//! ```text
//!   Harm::dying (a deadly blow) ──▶ ShellSystem, the frame it lands:
//!     each brittle part of its look, where it is drawn (PosedModel or
//!     ModelInstance)
//!        ──▶ triangles dealt to pieces (Cracks): to the nearest of a few
//!            seeds spread over it, each boxed; or to either side of a seam
//!            through its axis, each half a dome
//!        ──▶ each piece a body moving as the shell moved where it was,
//!            drawn as its own triangles (PartLooks), Debris
//!     what remains (Remains): drawn without its shell, colliding as the
//!     thinner capsule of what was inside, or as the lower box of what lay
//!     in it; or nothing, its body gone into the pieces
//! ```
//!
//! A piece carries the motion the shell had where it was, and nothing more:
//! it flies on with a body the blow threw, and drops where a body that was
//! stopped dead stands.

use std::f32::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

use nalgebra::{Isometry3, Matrix3, Point3, Rotation3, Translation3, UnitQuaternion, Vector3};
use smallvec::SmallVec;
use specs::{
    Component, DenseVecStorage, Entities, Entity, Join, ReadStorage, System, Write, WriteStorage,
};

use crate::collision::convex_hull::{ConvexHull, HullFace};
use crate::components::{
    ModelInstance, Orientation, PoseFrame, PosedModel, Position, Renderable, RigidBodyComponent,
    Velocity,
};
use crate::fracture::Debris;
use crate::harm::Harm;
use crate::model::{Look, Mesh, MeshPrimitive, Model, PartLooks, Transform};
use crate::physics::{ColliderDesc, ColliderShape, PhysicsWorld, RigidBodyDesc, RigidBodyHandle};
use crate::rendering::material::MaterialId;
use crate::systems::PhysicsResource;

/// How far a shard's box reaches across its face, as a share of the shard:
/// a box fitted to a curved shard stands proud of it at the corners, and
/// would overlap its neighbours'.
const BOX_INSET: f32 = 0.75;

/// How far each face of a piece's collider is drawn in, m: a hairline
/// between neighbours, which would otherwise start out flush or
/// overlapping.
const GAP: f32 = 0.005;

/// The thinnest a shard's box is, m.
const THINNEST_BOX: f32 = 0.008;

/// The corners round a dome, and its rings from the rim up to its top.
const DOME_SIDES: usize = 12;
const DOME_RINGS: usize = 4;

/// A brittle shell a creature wears: the parts of its look that are shell,
/// which a deadly blow breaks, and what is left of it once they are gone.
/// Taken off the creature as it breaks.
#[derive(Component, Debug, Clone)]
#[storage(DenseVecStorage)]
pub struct Shell {
    /// The parts of its look that are shell.
    pub parts: Vec<usize>,
    /// How the shell comes apart.
    pub cracks: Cracks,
    /// Density of a piece, kg/m³, where something remains of the creature
    /// without its shell: light, as a shard's box holds more air than shell.
    /// Where nothing remains, the pieces share its whole weight instead.
    pub density: f32,
    /// What is left of it once its shell is gone.
    pub remains: Remains,
}

/// What is left of a creature once its shell is gone, as heavy as it was.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Remains {
    /// Nothing: the shell was all of it.
    Nothing,
    /// What was inside: the capsule it collides as, thinned to `radius`,
    /// m, which the pieces lie outside.
    Thinner { radius: f32 },
    /// What lay in it: the box it collides as, brought down to
    /// `half_height`, m, onto the ground under it.
    Lower { half_height: f32 },
}

/// How a shell comes apart.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Cracks {
    /// Into `shards` pieces about the same size, anywhere.
    Anywhere { shards: usize },
    /// In two along a seam through its part's y axis, `seam` radians round
    /// it from +z toward +x, and straight across from it: each half a dome
    /// of the ball of `radius` it was, which falls open as a dome does.
    Halves { seam: f32, radius: f32 },
}

/// One piece of a shell, in the frame of the part it came from.
struct Shard {
    /// Where its collider sits and how it is turned: out of the shell along
    /// y.
    frame: Isometry3<f32>,
    /// What it collides as, in that frame.
    shape: ColliderShape,
    /// Its triangles, in that frame.
    look: Look,
}

impl Shard {
    fn volume(&self) -> f32 {
        self.shape.compute_mass(1.0)
    }
}

/// Breaks the shell of each creature struck a deadly blow this frame.
///
/// Runs after harm, which marks the blow, and after the creatures are
/// posed, so the pieces leave from where the shell is drawn.
pub struct ShellSystem;

impl<'a> System<'a> for ShellSystem {
    type SystemData = (
        Entities<'a>,
        Write<'a, PhysicsResource>,
        WriteStorage<'a, Shell>,
        ReadStorage<'a, Harm>,
        WriteStorage<'a, PosedModel>,
        WriteStorage<'a, ModelInstance>,
        WriteStorage<'a, RigidBodyComponent>,
        WriteStorage<'a, Position>,
        WriteStorage<'a, Orientation>,
        WriteStorage<'a, Velocity>,
        WriteStorage<'a, Renderable>,
        WriteStorage<'a, PartLooks>,
        WriteStorage<'a, Debris>,
    );

    fn run(
        &mut self,
        (
            entities,
            mut physics,
            mut shells,
            harms,
            mut posed,
            mut instances,
            mut bodies,
            mut positions,
            mut orientations,
            mut velocities,
            mut renderables,
            mut looks,
            mut debris,
        ): Self::SystemData,
    ) {
        let struck: Vec<Entity> = (&entities, &shells, &harms)
            .join()
            .filter(|(_, _, harm)| harm.dying.is_some())
            .map(|(entity, _, _)| entity)
            .collect();
        for creature in struck {
            let Some(shell) = shells.remove(creature) else {
                continue;
            };
            let Some(body) = bodies.get(creature).map(|b| b.0) else {
                continue;
            };
            let Some(rigid) = physics.world.body(body) else {
                continue;
            };
            let (centre, linear, angular, mass) = (
                rigid.position(),
                rigid.linear_velocity(),
                rigid.angular_velocity(),
                rigid.mass(),
            );
            let itself = Isometry3::from_parts(Translation3::from(centre.coords), rigid.rotation());
            let Some((model, placed)) = drawn(posed.get(creature), instances.get(creature), itself)
            else {
                continue;
            };

            let mut pieces = Vec::new();
            for &part in &shell.parts {
                let Some(&(at, scale)) = placed.get(part) else {
                    continue;
                };
                pieces.extend(
                    shatter(&levels(&model, part, scale), &shell.cracks)
                        .into_iter()
                        .map(|s| (at, s)),
                );
            }
            let bare = model.without(&shell.parts);
            let density = match shell.remains {
                Remains::Thinner { .. } | Remains::Lower { .. } => shell.density,
                Remains::Nothing => {
                    mass / pieces
                        .iter()
                        .map(|(_, s)| s.volume())
                        .sum::<f32>()
                        .max(1e-6)
                }
            };

            for (at, shard) in pieces {
                let at = at * shard.frame;
                let moving = linear + angular.cross(&(at.translation.vector - centre.coords));
                let piece = physics.world.create_body(
                    RigidBodyDesc::dynamic()
                        .position(Point3::from(at.translation.vector))
                        .rotation(at.rotation)
                        .linear_velocity(moving)
                        .angular_velocity(angular),
                );
                let size = shard.volume();
                let desc = ColliderDesc {
                    shape: shard.shape,
                    ..ColliderDesc::sphere(1.0)
                };
                let Some(collider) = physics.world.attach_collider(piece, desc.density(density))
                else {
                    continue;
                };
                physics.world.wake_body(piece);
                let entity = entities.create();
                let _ = positions.insert(entity, Position(at.translation.vector));
                let _ = orientations.insert(entity, Orientation(at.rotation));
                let _ = velocities.insert(entity, Velocity(moving));
                let _ = bodies.insert(entity, RigidBodyComponent(piece));
                let _ = renderables.insert(entity, Renderable);
                let _ = looks.insert(entity, PartLooks::new([(collider, Arc::new(shard.look))]));
                let _ = debris.insert(entity, Debris::new(creature, size));
            }

            if shell.remains == Remains::Nothing {
                physics.world.remove_body(body);
                let _ = entities.delete(creature);
                continue;
            }
            let bare = Arc::new(bare);
            if let Some(posed) = posed.get_mut(creature) {
                posed.model = bare;
            } else if let Some(instance) = instances.get_mut(creature) {
                instance.model = bare;
            }
            match shell.remains {
                Remains::Thinner { radius } => thin(&mut physics.world, body, radius),
                Remains::Lower { half_height } => lower(&mut physics.world, body, half_height),
                Remains::Nothing => {}
            }
        }
    }
}

/// The model a creature is drawn as, and where each of its parts is drawn
/// and how it is scaled, for a creature whose body stands at `itself`:
/// posed part by part, or one model in its own frame.
fn drawn(
    posed: Option<&PosedModel>,
    instance: Option<&ModelInstance>,
    itself: Isometry3<f32>,
) -> Option<(Arc<Model>, Vec<(Isometry3<f32>, Vector3<f32>)>)> {
    let place = |frame: Isometry3<f32>, pose: &Transform| {
        let at = frame * Isometry3::from_parts(Translation3::from(pose.translation), pose.rotation);
        (at, pose.scale)
    };
    if let Some(posed) = posed {
        let frame = match posed.frame {
            PoseFrame::Position => {
                Isometry3::from_parts(itself.translation, UnitQuaternion::identity())
            }
            PoseFrame::Entity => itself,
        };
        let placed = (0..posed.model.parts().len())
            .map(|part| place(frame, &posed.poses.get(part).cloned().unwrap_or_default()))
            .collect();
        return Some((posed.model.clone(), placed));
    }
    let model = instance?.model.clone();
    let placed = model
        .parts()
        .iter()
        .map(|part| place(itself, &part.local_transform))
        .collect();
    Some((model, placed))
}

/// One level of a shell part: its primitives, and how far they stray from
/// the finest, m.
type Level = (Vec<MeshPrimitive>, f32);

/// Which piece a triangle with its middle at a point goes to.
type Deal = Box<dyn Fn(Vector3<f32>) -> usize>;

/// Every level of `part` of `model`, finest first, scaled by `scale`.
fn levels(model: &Model, part: usize, scale: Vector3<f32>) -> Vec<Level> {
    let stretch = scale.abs().max();
    let finest = model.parts().get(part).map(|worn| (&worn.primitives, 0.0));
    let coarser = model.coarser().iter().filter_map(|level| {
        let worn = level.model.parts().get(part)?;
        Some((&worn.primitives, level.deviation))
    });
    finest
        .into_iter()
        .chain(coarser)
        .map(|(primitives, deviation)| (scaled(primitives, scale), deviation * stretch))
        .collect()
}

/// `primitives` scaled by `scale`.
fn scaled(primitives: &[MeshPrimitive], scale: Vector3<f32>) -> Vec<MeshPrimitive> {
    let mut scaled = primitives.to_vec();
    for vertex in scaled
        .iter_mut()
        .flat_map(|primitive| &mut primitive.vertices)
    {
        vertex.pos = vertex.pos.component_mul(&scale);
    }
    scaled
}

/// The middle of each triangle of `primitives`, with the primitive and the
/// triangle it is.
fn centres(primitives: &[MeshPrimitive]) -> Vec<(usize, usize, Vector3<f32>)> {
    primitives
        .iter()
        .enumerate()
        .flat_map(|(p, primitive)| {
            primitive
                .indices
                .chunks_exact(3)
                .enumerate()
                .map(move |(t, corners)| {
                    let centre = corners
                        .iter()
                        .map(|&i| primitive.vertices[i as usize].pos)
                        .sum::<Vector3<f32>>()
                        / 3.0;
                    (p, t, centre)
                })
        })
        .collect()
}

/// The shell `levels` (finest first), modelled about its middle, broken as
/// `cracks` says: each piece placed and shaped by its finest triangles, and
/// drawn at every level by the triangles of that level that lie where it
/// is.
fn shatter(levels: &[Level], cracks: &Cracks) -> Vec<Shard> {
    let Some((finest, _)) = levels.first() else {
        return Vec::new();
    };
    let triangles = centres(finest);
    if triangles.is_empty() {
        return Vec::new();
    }
    let (count, deal): (usize, Deal) = match *cracks {
        Cracks::Anywhere { shards } => {
            let seeds = spread(&triangles, shards);
            let nearest = move |centre: Vector3<f32>| {
                let mut nearest = (0, f32::MAX);
                for (index, seed) in seeds.iter().enumerate() {
                    let d = (centre - seed).norm_squared();
                    if d < nearest.1 {
                        nearest = (index, d);
                    }
                }
                nearest.0
            };
            (shards, Box::new(nearest))
        }
        Cracks::Halves { seam, .. } => {
            let across = Vector3::new(seam.cos(), 0.0, -seam.sin());
            (
                2,
                Box::new(move |centre| usize::from(centre.dot(&across) < 0.0)),
            )
        }
    };
    let dealt: Vec<Vec<(usize, usize, usize)>> = levels
        .iter()
        .map(|(primitives, _)| {
            centres(primitives)
                .into_iter()
                .map(|(p, t, centre)| (p, t, deal(centre)))
                .collect()
        })
        .collect();
    (0..count)
        .filter_map(|piece| {
            let at_level = |level: usize| {
                let mine = dealt[level]
                    .iter()
                    .filter(|(_, _, dealt)| *dealt == piece)
                    .map(|&(p, t, _)| (p, t));
                gathered(&levels[level].0, mine)
            };
            let finest = at_level(0)?;
            let (frame, shape, into) = match *cracks {
                Cracks::Anywhere { .. } => boxed(&finest),
                Cracks::Halves { seam, radius } => {
                    let across = Vector3::new(seam.cos(), 0.0, -seam.sin());
                    half([across, -across][piece], radius)
                }
            };
            // Each coarser level in the finest's materials, down to the
            // first that has lost one of them here.
            let materials = |primitives: &[MeshPrimitive]| -> Vec<MaterialId> {
                primitives.iter().map(|p| p.material).collect()
            };
            let coarser: Vec<Level> = (1..levels.len())
                .map_while(|level| {
                    let primitives = at_level(level)?;
                    (materials(&primitives) == materials(&finest))
                        .then(|| (moved(primitives, &into), levels[level].1))
                })
                .collect();
            Some(Shard {
                frame,
                shape,
                look: Look::from_levels(moved(finest, &into), coarser),
            })
        })
        .collect()
}

/// `count` seeds to deal `triangles` among: the first triangle's middle,
/// and then each the middle farthest from those already chosen.
fn spread(triangles: &[(usize, usize, Vector3<f32>)], count: usize) -> Vec<Vector3<f32>> {
    let mut distance = vec![f32::MAX; triangles.len()];
    let mut seeds = Vec::new();
    let mut seed = triangles[0].2;
    for _ in 0..count.min(triangles.len()) {
        seeds.push(seed);
        for ((_, _, centre), far) in triangles.iter().zip(&mut distance) {
            *far = far.min((centre - seed).norm_squared());
        }
        let farthest = distance
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1));
        seed = triangles[farthest.map_or(0, |(at, _)| at)].2;
    }
    seeds
}

/// The triangles `mine` of `primitives` (each a primitive and a triangle in
/// it), as primitives of their own; `None` for none.
fn gathered(
    primitives: &[MeshPrimitive],
    mine: impl Iterator<Item = (usize, usize)>,
) -> Option<Vec<MeshPrimitive>> {
    let mut pieces: Vec<MeshPrimitive> = primitives
        .iter()
        .map(|primitive| MeshPrimitive::new(Mesh::default(), primitive.material))
        .collect();
    let mut renumbered: Vec<Vec<u32>> = primitives
        .iter()
        .map(|p| vec![u32::MAX; p.vertices.len()])
        .collect();
    for (p, t) in mine {
        for &corner in &primitives[p].indices[3 * t..3 * t + 3] {
            let slot = &mut renumbered[p][corner as usize];
            if *slot == u32::MAX {
                *slot = pieces[p].vertices.len() as u32;
                pieces[p]
                    .vertices
                    .push(primitives[p].vertices[corner as usize]);
            }
            pieces[p].indices.push(*slot);
        }
    }
    pieces.retain(|piece| !piece.indices.is_empty());
    (!pieces.is_empty()).then_some(pieces)
}

/// `primitives` moved by `into`.
fn moved(mut primitives: Vec<MeshPrimitive>, into: &Isometry3<f32>) -> Vec<MeshPrimitive> {
    for vertex in primitives.iter_mut().flat_map(|piece| &mut piece.vertices) {
        vertex.pos = into.transform_point(&Point3::from(vertex.pos)).coords;
        vertex.normal = into.rotation * vertex.normal;
    }
    primitives
}

/// A shard's frame at `origin` with its y along `out` and its x along
/// `across`, and what takes the part's frame into it.
fn framed(
    origin: Vector3<f32>,
    out: Vector3<f32>,
    across: Vector3<f32>,
) -> (Isometry3<f32>, Isometry3<f32>) {
    let axes = Matrix3::from_columns(&[across, out, across.cross(&out)]);
    let turn = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(axes));
    let frame = Isometry3::from_parts(Translation3::from(origin), turn);
    (frame, frame.inverse())
}

/// The half of a ball of `radius` on the side of its middle `out` points
/// to: a dome on the seam, standing out along y, about its own centre of
/// mass. Its frame, its collider, and what takes the part's frame into it.
fn half(out: Vector3<f32>, radius: f32) -> (Isometry3<f32>, ColliderShape, Isometry3<f32>) {
    let dome = dome(radius - GAP, GAP);
    let centre = dome.centroid();
    let hull = Arc::new(dome.translated(-centre));
    let (frame, into) = framed(out * centre.y, out, Vector3::y());
    (frame, ColliderShape::ConvexHull { hull }, into)
}

/// A shard of `pieces`, boxed across its face and out of the shell from
/// its middle, the box about the middle of what it boxes. Its frame, its
/// collider, and what takes the part's frame into it.
fn boxed(pieces: &[MeshPrimitive]) -> (Isometry3<f32>, ColliderShape, Isometry3<f32>) {
    let points: Vec<Vector3<f32>> = pieces
        .iter()
        .flat_map(|p| p.vertices.iter().map(|v| v.pos))
        .collect();
    let middle = points.iter().sum::<Vector3<f32>>() / points.len() as f32;
    let out = middle.try_normalize(1e-6).unwrap_or_else(Vector3::y);
    let across = points
        .iter()
        .map(|p| (p - middle) - out * out.dot(&(p - middle)))
        .max_by(|a, b| a.norm_squared().total_cmp(&b.norm_squared()))
        .and_then(|reach| reach.try_normalize(1e-6))
        .unwrap_or_else(|| {
            let side = out.cross(&Vector3::x()).try_normalize(1e-6);
            side.unwrap_or_else(Vector3::z)
        });
    let (frame, into) = framed(middle, out, across);
    let (mut low, mut high) = (Vector3::repeat(f32::MAX), Vector3::repeat(f32::MIN));
    for point in &points {
        let local = into.transform_point(&Point3::from(*point)).coords;
        low = low.inf(&local);
        high = high.sup(&local);
    }
    let reach = 0.5 * (high - low);
    let half_extents = Vector3::new(reach.x * BOX_INSET, reach.y, reach.z * BOX_INSET)
        .map(|half| (half - GAP).max(THINNEST_BOX));
    let centre = 0.5 * (low + high);
    let shift = Translation3::from(centre);
    (
        frame * shift,
        ColliderShape::Box { half_extents },
        shift.inverse() * into,
    )
}

/// The hull of a dome of `radius` standing up y from a flat rim `base` m
/// above the origin.
fn dome(radius: f32, base: f32) -> ConvexHull {
    let corner = |ring: usize, side: usize| ring * DOME_SIDES + side % DOME_SIDES;
    let mut vertices: Vec<Vector3<f32>> = (0..DOME_RINGS)
        .flat_map(|ring| {
            let up = FRAC_PI_2 * ring as f32 / DOME_RINGS as f32;
            (0..DOME_SIDES).map(move |side| {
                let round = TAU * side as f32 / DOME_SIDES as f32;
                let (rise, reach) = (radius * up.sin(), radius * up.cos());
                Vector3::new(reach * round.cos(), base + rise, reach * round.sin())
            })
        })
        .collect();
    let top = vertices.len();
    vertices.push(Vector3::new(0.0, base + radius, 0.0));
    let inside = Vector3::new(0.0, base + 0.3 * radius, 0.0);

    let mut faces = vec![face(&vertices, (0..DOME_SIDES).collect(), inside)];
    for side in 0..DOME_SIDES {
        for ring in 0..DOME_RINGS - 1 {
            let quad = vec![
                corner(ring, side),
                corner(ring, side + 1),
                corner(ring + 1, side + 1),
                corner(ring + 1, side),
            ];
            faces.push(face(&vertices, quad, inside));
        }
        let last = DOME_RINGS - 1;
        let cap = vec![corner(last, side), corner(last, side + 1), top];
        faces.push(face(&vertices, cap, inside));
    }
    ConvexHull::new(vertices, faces)
}

/// The face through the corners `corners` of `vertices`, wound and facing
/// away from `inside`.
fn face(vertices: &[Vector3<f32>], mut corners: Vec<usize>, inside: Vector3<f32>) -> HullFace {
    let [a, b, c] = [0, 1, 2].map(|i| vertices[corners[i]]);
    let mut normal = (b - a).cross(&(c - a)).normalize();
    if normal.dot(&(a - inside)) < 0.0 {
        normal = -normal;
        corners[1..].reverse();
    }
    HullFace {
        vertex_indices: corners
            .iter()
            .map(|&i| i as u16)
            .collect::<SmallVec<[u16; 6]>>(),
        normal,
    }
}

/// `body`'s capsule thinned to `radius` about the same axis: the same
/// length between its caps' centres, and the same weight.
fn thin(physics: &mut PhysicsWorld, body: RigidBodyHandle, radius: f32) {
    let Some(rigid) = physics.body(body) else {
        return;
    };
    let capsule = rigid.colliders().iter().copied().find_map(|handle| {
        let collider = physics.collider(handle)?;
        match *collider.shape() {
            ColliderShape::Capsule {
                half_height,
                radius: was,
            } if was > radius => Some((handle, half_height, was)),
            _ => None,
        }
    });
    let Some((handle, half_height, was)) = capsule else {
        return;
    };
    let Some(old) = physics.detach_collider(body, handle) else {
        return;
    };
    let shape = ColliderShape::Capsule {
        half_height: half_height - (was - radius),
        radius,
    };
    let volume = shape.compute_mass(1.0);
    let thinned = ColliderDesc {
        shape,
        offset: *old.offset(),
        density: old.mass() / volume.max(1e-6),
        material: *old.material(),
        bulk: old.bulk().cloned(),
        bluntness: None,
    };
    physics.attach_collider(body, thinned);
    physics.wake_body(body);
}

/// Brings the box `body` collides as down to `half_height` onto the ground
/// under it, as heavy as it was: the collider made lower about its middle,
/// and the body let down by as much along its own up.
fn lower(physics: &mut PhysicsWorld, body: RigidBodyHandle, half_height: f32) {
    let Some(rigid) = physics.body(body) else {
        return;
    };
    let slab = rigid.colliders().iter().copied().find_map(|handle| {
        let collider = physics.collider(handle)?;
        match *collider.shape() {
            ColliderShape::Box { half_extents } if half_extents.y > half_height => {
                Some((handle, half_extents))
            }
            _ => None,
        }
    });
    let Some((handle, was)) = slab else {
        return;
    };
    let Some(old) = physics.detach_collider(body, handle) else {
        return;
    };
    let shape = ColliderShape::Box {
        half_extents: Vector3::new(was.x, half_height, was.z),
    };
    let volume = shape.compute_mass(1.0);
    let lowered = ColliderDesc {
        shape,
        offset: *old.offset(),
        density: old.mass() / volume.max(1e-6),
        material: *old.material(),
        bulk: old.bulk().cloned(),
        bluntness: None,
    };
    physics.attach_collider(body, lowered);
    if let Some(rigid) = physics.body_mut(body) {
        let down = rigid.rotation() * Vector3::y() * (was.y - half_height);
        rigid.set_position(rigid.position() - down);
    }
    physics.wake_body(body);
}

#[cfg(test)]
mod tests {
    use nalgebra::Point3;
    use specs::{Builder, RunNow, World, WorldExt};

    use super::*;
    use crate::sculpture::{Part, Sculpture, Slot};
    use crate::shape::{Clay, Lump};

    /// A hollow ball of shell, 0.25 m to its outside, about its middle, at
    /// every level.
    fn model() -> Model {
        let ball = Clay::new(0.0).add(Lump::ball(0.25, (0.0, 0.0, 0.0)), (1.0, 1.0, 1.0));
        let ball = ball.hollow(0.02).grain(0.02);
        Sculpture::new()
            .part(Part::new().shape(ball, Slot(0)))
            .sculpt()
            .model(&[MaterialId(0)], Vector3::zeros())
    }

    /// Its levels, as a shell breaks them.
    fn shell() -> Vec<Level> {
        levels(&model(), 0, Vector3::repeat(1.0))
    }

    fn triangles(primitives: &[MeshPrimitive]) -> usize {
        primitives.iter().map(|p| p.indices.len() / 3).sum()
    }

    /// A world holding `shell` on a body of `collider`, struck a deadly
    /// blow, drawn as `drawn` gives it: after the shell system has run on
    /// it, with the creature and its body.
    fn broken(
        shell: Shell,
        collider: ColliderDesc,
        drawn: impl FnOnce(specs::EntityBuilder) -> specs::EntityBuilder,
    ) -> (World, Entity, RigidBodyHandle, f32) {
        let mut world = World::new();
        System::setup(&mut ShellSystem, &mut world);
        let mut physics = PhysicsResource::default();
        let body = physics
            .world
            .create_body(RigidBodyDesc::dynamic().position(Point3::new(0.0, 1.0, 0.0)));
        physics.world.attach_collider(body, collider);
        let mass = physics.world.body(body).unwrap().mass();
        world.insert(physics);
        let struck = Harm {
            dying: Some(1.0),
            ..Harm::default()
        };
        let creature = world
            .create_entity()
            .with(shell)
            .with(struck)
            .with(RigidBodyComponent(body));
        let creature = drawn(creature).build();
        ShellSystem.run_now(&world);
        world.maintain();
        (world, creature, body, mass)
    }

    /// Every triangle goes to one shard, and each shard is boxed across its
    /// face and out of the shell: thinner out than across.
    #[test]
    fn a_shell_breaks_into_the_shards_asked_for_and_loses_nothing() {
        let shell = shell();
        let shards = shatter(&shell, &Cracks::Anywhere { shards: 8 });
        assert_eq!(shards.len(), 8);
        let dealt: usize = shards.iter().map(|s| triangles(s.look.primitives())).sum();
        assert_eq!(dealt, triangles(&shell[0].0));
        // Every coarser level they all have is dealt out among them; a
        // shard whose patch a coarser level leaves bare is drawn no
        // coarser than the level before it.
        let common = shards
            .iter()
            .map(|s| s.look.coarser_levels())
            .min()
            .unwrap();
        assert!(common >= 1);
        for (level, (primitives, _)) in shell.iter().enumerate().skip(1).take(common) {
            let dealt: usize = shards
                .iter()
                .map(|s| triangles(s.look.at_level(level).0))
                .sum();
            assert_eq!(dealt, triangles(primitives), "level {level}");
        }
        for shard in &shards {
            let out = shard.frame.rotation * Vector3::y();
            let middle = shard.frame.translation.vector.normalize();
            assert!(out.dot(&middle) > 0.95, "{out:?} against {middle:?}");
            let ColliderShape::Box { half_extents } = shard.shape else {
                panic!("a shard is boxed");
            };
            assert!(
                half_extents.y < half_extents.x.min(half_extents.z),
                "{half_extents:?}"
            );
        }
    }

    /// Split along a seam, a shell comes apart in two halves, one each side
    /// of it, each a dome standing clear of the seam on its own side, and
    /// drawn there.
    #[test]
    fn a_shell_split_along_a_seam_comes_apart_in_two_domes() {
        let shell = shell();
        let halves = shatter(
            &shell,
            &Cracks::Halves {
                seam: 0.0,
                radius: 0.25,
            },
        );
        assert_eq!(halves.len(), 2);
        let dealt: usize = halves.iter().map(|h| triangles(h.look.primitives())).sum();
        assert_eq!(dealt, triangles(&shell[0].0));
        assert!(halves
            .iter()
            .all(|h| h.look.coarser_levels() + 1 == shell.len()));
        for (half, side) in halves.iter().zip([1.0, -1.0]) {
            let out = half.frame.rotation * Vector3::y();
            assert!((out - Vector3::x() * side).norm() < 1e-5, "{out:?}");
            let ColliderShape::ConvexHull { hull } = &half.shape else {
                panic!("a half is a dome");
            };
            assert!(hull.centroid().norm() < 1e-4, "about its centre of mass");
            let across_seam = |v: &Vector3<f32>| (half.frame * Point3::from(*v)).coords.dot(&out);
            let rim = hull
                .vertices
                .iter()
                .map(across_seam)
                .fold(f32::MAX, f32::min);
            assert!(rim > 0.0, "the dome stands clear of the seam: {rim}");
            for vertex in half.look.primitives().iter().flat_map(|p| &p.vertices) {
                let drawn = across_seam(&vertex.pos);
                assert!(drawn > -0.05, "drawn on its own side: {drawn}");
            }
        }
    }

    /// Struck a deadly blow, a creature's shell comes off in shards, each a
    /// body of its own; it is drawn without it, and collides as the thinner
    /// capsule of what is left, about the same axis and as heavy.
    #[test]
    fn a_deadly_blow_breaks_the_shell_off_in_shards() {
        let shell = Shell {
            parts: vec![0],
            cracks: Cracks::Anywhere { shards: 6 },
            density: 300.0,
            remains: Remains::Thinner { radius: 0.1 },
        };
        let posed = PosedModel {
            model: Arc::new(model()),
            poses: vec![Transform {
                translation: Vector3::new(0.0, 0.6, 0.0),
                ..Transform::default()
            }],
            frame: PoseFrame::Position,
        };
        let capsule = ColliderDesc::capsule(1.0, 0.3);
        let (world, creature, body, mass) = broken(shell, capsule, |c| c.with(posed));

        assert!(world.read_storage::<Shell>().get(creature).is_none());
        assert_eq!((&world.read_storage::<Debris>()).join().count(), 6);
        let posed = world.read_storage::<PosedModel>();
        let worn = &posed.get(creature).unwrap().model.parts()[0];
        assert!(worn.primitives.is_empty());
        let physics = world.read_resource::<PhysicsResource>();
        let rigid = physics.world.body(body).unwrap();
        let shape: Vec<ColliderShape> = rigid
            .colliders()
            .iter()
            .map(|&c| physics.world.collider(c).unwrap().shape().clone())
            .collect();
        assert!(
            matches!(shape[..], [ColliderShape::Capsule { half_height, radius }]
                if (half_height - 0.8).abs() < 1e-5 && radius == 0.1),
            "{shape:?}"
        );
        assert!((rigid.mass() - mass).abs() < 1e-3 * mass);
    }

    /// What lay in a shell is left lying where it was once the shell breaks:
    /// drawn without it, colliding as the box it did brought down onto the
    /// ground under it, and as heavy.
    #[test]
    fn what_lay_in_a_shell_is_left_lying_lower() {
        let shell = Shell {
            parts: vec![0],
            cracks: Cracks::Anywhere { shards: 4 },
            density: 1000.0,
            remains: Remains::Lower { half_height: 0.02 },
        };
        let model = Arc::new(model());
        let slab = ColliderDesc::box_shape(Vector3::new(0.75, 0.05, 0.6));
        let (world, creature, body, mass) =
            broken(shell, slab, |c| c.with(ModelInstance::new(model)));

        assert_eq!((&world.read_storage::<Debris>()).join().count(), 4);
        let instances = world.read_storage::<ModelInstance>();
        assert!(instances.get(creature).unwrap().model.parts()[0]
            .primitives
            .is_empty());
        let physics = world.read_resource::<PhysicsResource>();
        let rigid = physics.world.body(body).unwrap();
        let shape: Vec<ColliderShape> = rigid
            .colliders()
            .iter()
            .map(|&c| physics.world.collider(c).unwrap().shape().clone())
            .collect();
        assert!(
            matches!(shape[..], [ColliderShape::Box { half_extents }]
                if (half_extents - Vector3::new(0.75, 0.02, 0.6)).norm() < 1e-6),
            "{shape:?}"
        );
        let underside = rigid.position().y - 0.02;
        assert!(
            (underside - 0.95).abs() < 1e-5,
            "its underside at {underside}"
        );
        assert!((rigid.mass() - mass).abs() < 1e-3 * mass);
    }

    /// A creature that is all shell is gone once it breaks, body and all,
    /// its whole weight in its two halves.
    #[test]
    fn a_creature_that_is_all_shell_goes_into_its_halves() {
        let shell = Shell {
            parts: vec![0],
            cracks: Cracks::Halves {
                seam: 0.0,
                radius: 0.25,
            },
            density: 2400.0,
            remains: Remains::Nothing,
        };
        let model = Arc::new(model());
        let ball = ColliderDesc::sphere(0.25).density(2400.0);
        let (world, creature, body, mass) =
            broken(shell, ball, |c| c.with(ModelInstance::new(model)));

        assert!(!world.is_alive(creature));
        let physics = world.read_resource::<PhysicsResource>();
        assert!(physics.world.body(body).is_none());
        let bodies = world.read_storage::<RigidBodyComponent>();
        let debris = world.read_storage::<Debris>();
        let halves: Vec<f32> = (&debris, &bodies)
            .join()
            .map(|(_, b)| physics.world.body(b.0).unwrap().mass())
            .collect();
        assert_eq!(halves.len(), 2);
        let whole: f32 = halves.iter().sum();
        assert!((whole - mass).abs() < 1e-3 * mass, "{halves:?} of {mass}");
    }
}
