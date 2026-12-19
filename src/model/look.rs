//! How the parts of a body look: a mesh per collider, in the collider's own
//! frame, drawn wherever the collider is.
//!
//! ```text
//!   PartLooks { collider ──▶ Arc<Look> }      on the piece's entity
//!        │
//!        ▼  drawn(world, body): each look at its collider's offset,
//!   Model    merged by material
//! ```
//!
//! A look is made once, when its collider is (at spawn, or by whatever cut
//! the collider out of a larger one), with its texture coordinates baked in.
//! It never changes after that, whichever body the collider ends up on, so
//! a piece that comes off an object looks exactly as it did on it.

use std::sync::Arc;

use nalgebra::{Isometry3, Vector3};
use rustc_hash::FxHashMap;
use specs::{Component, VecStorage};

use super::assemble::{merged_by_material, PlacedMesh};
use super::parts::{MeshPrimitive, Model, ModelPart};
use crate::physics::{ColliderHandle, PhysicsWorld, RigidBodyHandle};
use crate::rendering::material::MaterialId;

/// What one collider looks like: mesh primitives in the collider's frame,
/// each with its own material and its texture coordinates baked, and
/// coarser stand-ins for them.
///
/// Made with its levels by a sculpture ([`Look::from_levels`]), or with
/// none by something that makes it at runtime ([`Look::single_level`]): a
/// piece cut off something, which has only its finest.
#[derive(Clone, Default)]
pub struct Look {
    primitives: Vec<MeshPrimitive>,
    /// Coarser stand-ins, finest first: each its primitives, in the same
    /// materials, and how far they stray from the finest, m.
    coarser: Vec<(Vec<MeshPrimitive>, f32)>,
}

impl Look {
    /// A look with no coarser levels: for one made at runtime, never for a
    /// sculpted one.
    pub fn single_level(primitives: Vec<MeshPrimitive>) -> Self {
        Self {
            primitives,
            coarser: Vec::new(),
        }
    }

    /// `finest`, with coarser stand-ins for it, finest first, each with how
    /// far it strays from the finest, m.
    ///
    /// # Panics
    ///
    /// If a coarser level's primitives are not in the finest's materials, in
    /// the same order.
    pub fn from_levels(
        finest: Vec<MeshPrimitive>,
        coarser: Vec<(Vec<MeshPrimitive>, f32)>,
    ) -> Self {
        let materials = |primitives: &[MeshPrimitive]| {
            primitives.iter().map(|p| p.material).collect::<Vec<_>>()
        };
        for (index, (level, _)) in coarser.iter().enumerate() {
            assert_eq!(
                materials(level),
                materials(&finest),
                "coarser level {index} of a look is in other materials"
            );
        }
        Self {
            primitives: finest,
            coarser,
        }
    }

    /// The same look with every level moved by `by`, for a piece of
    /// something carved in the thing's frame and drawn in its own.
    pub fn moved(&self, by: Vector3<f32>) -> Self {
        let shifted = |primitives: &[MeshPrimitive]| -> Vec<MeshPrimitive> {
            primitives
                .iter()
                .map(|mesh| {
                    let mut mesh = mesh.clone();
                    for vertex in &mut mesh.vertices {
                        vertex.pos += by;
                    }
                    mesh
                })
                .collect()
        };
        Self {
            primitives: shifted(&self.primitives),
            coarser: self
                .coarser
                .iter()
                .map(|(level, deviation)| (shifted(level), *deviation))
                .collect(),
        }
    }

    /// The same look with every level drawn in `material` of what it is drawn
    /// in: for one cut once and drawn in whatever materials a level gives it.
    pub fn in_materials(&self, material: impl Fn(MaterialId) -> MaterialId) -> Self {
        let redrawn = |primitives: &[MeshPrimitive]| -> Vec<MeshPrimitive> {
            primitives
                .iter()
                .map(|p| MeshPrimitive::new(p.mesh.clone(), material(p.material)))
                .collect()
        };
        Self {
            primitives: redrawn(&self.primitives),
            coarser: self
                .coarser
                .iter()
                .map(|(level, deviation)| (redrawn(level), *deviation))
                .collect(),
        }
    }

    /// Its primitives, at its finest.
    pub fn primitives(&self) -> &[MeshPrimitive] {
        &self.primitives
    }

    /// How many coarser stand-ins it has.
    pub fn coarser_levels(&self) -> usize {
        self.coarser.len()
    }

    /// Its primitives at coarser level `level` (0 the finest), and how far
    /// they stray: its coarsest, for a level coarser than it has.
    pub fn at_level(&self, level: usize) -> (&[MeshPrimitive], f32) {
        match level.min(self.coarser.len()) {
            0 => (&self.primitives, 0.0),
            coarser => {
                let (primitives, deviation) = &self.coarser[coarser - 1];
                (primitives, *deviation)
            }
        }
    }
}

/// How each drawn collider of a piece looks, keyed by collider handle.
///
/// A component on the piece's entity: a piece's share of it is a filter,
/// and it goes when the entity goes. A collider with no entry is not drawn.
#[derive(Component, Clone, Default)]
#[storage(VecStorage)]
pub struct PartLooks {
    /// The look of each drawn collider.
    looks: FxHashMap<ColliderHandle, Arc<Look>>,
    /// Whether the looks changed since the entity's model was last drawn
    /// from them.
    changed: bool,
}

impl PartLooks {
    /// Looks for these colliders, not yet drawn.
    pub fn new(looks: impl IntoIterator<Item = (ColliderHandle, Arc<Look>)>) -> Self {
        Self {
            looks: looks.into_iter().collect(),
            changed: true,
        }
    }

    /// Give `collider` this look.
    pub fn insert(&mut self, collider: ColliderHandle, look: Arc<Look>) {
        self.looks.insert(collider, look);
        self.changed = true;
    }

    /// Forget `collider`'s look.
    pub fn remove(&mut self, collider: ColliderHandle) {
        if self.looks.remove(&collider).is_some() {
            self.changed = true;
        }
    }

    /// The look of `collider`, if it is drawn.
    pub fn get(&self, collider: ColliderHandle) -> Option<&Arc<Look>> {
        self.looks.get(&collider)
    }

    /// How many colliders are drawn.
    pub fn len(&self) -> usize {
        self.looks.len()
    }

    pub fn is_empty(&self) -> bool {
        self.looks.is_empty()
    }

    /// The looks of `colliders` alone: a piece's share.
    pub fn share(&self, colliders: &[ColliderHandle]) -> Self {
        Self::new(
            colliders
                .iter()
                .filter_map(|c| Some((*c, self.looks.get(c)?.clone()))),
        )
    }

    /// Keep the looks of `colliders` alone.
    pub fn retain(&mut self, colliders: &[ColliderHandle]) {
        let before = self.looks.len();
        self.looks
            .retain(|collider, _| colliders.contains(collider));
        self.changed |= self.looks.len() != before;
    }

    /// Mark the looks for drawing again, as a body that re-centred needs.
    pub fn mark_changed(&mut self) {
        self.changed = true;
    }

    /// Whether the looks changed since they were last drawn, clearing it.
    pub fn take_changed(&mut self) -> bool {
        std::mem::take(&mut self.changed)
    }

    /// The model of `body` as its colliders stand now: each look placed at
    /// its collider's offset, in the body's collider order, merged by
    /// material. `None` if nothing of the body is drawn.
    ///
    /// It has as many coarser levels as the look with most: each level is
    /// every look at that level, or at its coarsest if it has fewer, and
    /// strays as far as the farthest of them.
    pub fn drawn(&self, world: &PhysicsWorld, body: RigidBodyHandle) -> Option<Arc<Model>> {
        let body = world.body(body)?;
        let placed: Vec<(&Look, Isometry3<f32>)> = body
            .colliders()
            .iter()
            .filter_map(|handle| {
                Some((
                    &**self.looks.get(handle)?,
                    *world.collider(*handle)?.offset(),
                ))
            })
            .collect();
        if placed.is_empty() {
            return None;
        }
        let at_level = |level: usize| {
            let mut deviation = 0.0f32;
            let pieces = placed
                .iter()
                .flat_map(|(look, offset)| {
                    let (primitives, strays) = look.at_level(level);
                    deviation = deviation.max(strays);
                    primitives.iter().map(move |primitive| PlacedMesh {
                        vertices: primitive.vertices.clone(),
                        indices: primitive.indices.clone(),
                        offset: offset.translation.vector,
                        rotation: offset.rotation,
                        material: primitive.material,
                    })
                })
                .collect();
            (vec![ModelPart::new(merged_by_material(pieces))], deviation)
        };
        let levels = placed
            .iter()
            .map(|(look, _)| look.coarser_levels())
            .max()
            .unwrap_or(0);
        let (finest, _) = at_level(0);
        Some(Arc::new(Model::from_levels(
            finest,
            (1..=levels).map(at_level),
        )))
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Point3, UnitQuaternion, Vector3, Vector4};

    use super::*;
    use crate::model::Mesh;
    use crate::physics::{ColliderDesc, PhysicsConfig, RigidBodyDesc};
    use crate::rendering::material::MaterialId;
    use crate::rendering::vertex::Vertex;

    fn vertex(x: f32) -> Vertex {
        Vertex {
            pos: Vector3::new(x, 0.0, 0.0),
            color: Vector4::repeat(1.0),
            tex_coords: nalgebra::Vector2::zeros(),
            normal: Vector3::y(),
            ao: 1.0,
        }
    }

    fn look(material: u32) -> Arc<Look> {
        Arc::new(Look::single_level(vec![MeshPrimitive::new(
            Mesh::new(vec![vertex(0.0), vertex(0.1), vertex(0.2)], vec![0, 1, 2]),
            MaterialId(material),
        )]))
    }

    /// A share is the looks of the piece's colliders, the same looks, and
    /// nothing of the colliders that stayed.
    #[test]
    fn a_share_is_a_filter_of_the_same_looks() {
        let [a, b, c] = [0, 1, 2].map(ColliderHandle::for_test);
        let mut looks = PartLooks::new([(a, look(1)), (b, look(2)), (c, look(1))]);
        let share = looks.share(&[b, c]);
        looks.retain(&[a]);

        assert_eq!(share.len(), 2);
        assert!(Arc::ptr_eq(share.get(b).unwrap(), looks_of(&share, b)));
        assert!(share.get(a).is_none());
        assert_eq!(looks.len(), 1);
        assert!(looks.get(b).is_none());
        assert!(looks.take_changed(), "losing looks is a change to draw");
    }

    fn looks_of(looks: &PartLooks, collider: ColliderHandle) -> &Arc<Look> {
        looks.get(collider).unwrap()
    }

    /// A capsule is drawn like any other collider: its look is placed where
    /// the capsule is, turned as it is.
    #[test]
    fn a_capsule_child_is_drawn_where_it_is() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let body = world.create_body(RigidBodyDesc::dynamic().position(Point3::origin()));
        let quarter =
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), std::f32::consts::FRAC_PI_2);
        let capsule = world
            .attach_collider(
                body,
                ColliderDesc::capsule(0.5, 0.2)
                    .offset_translation(Vector3::new(1.0, 0.0, 0.0))
                    .offset_rotation(quarter),
            )
            .unwrap();
        let bare = world
            .attach_collider(body, ColliderDesc::sphere(0.3))
            .unwrap();
        let looks = PartLooks::new([(capsule, look(4))]);

        let model = looks.drawn(&world, body).expect("the capsule is drawn");
        let primitive = &model.parts[0].primitives[0];
        assert_eq!(model.parts[0].primitives.len(), 1);
        assert_eq!(primitive.material, MaterialId(4));
        let ends: Vec<_> = primitive.vertices.iter().map(|v| v.pos).collect();
        assert!((ends[0] - Vector3::new(1.0, 0.0, 0.0)).norm() < 1e-5);
        assert!(
            (ends[2] - Vector3::new(1.0, 0.2, 0.0)).norm() < 1e-5,
            "the look was not turned with its collider: {:?}",
            ends[2]
        );
        let _ = bare;
    }

    /// Looks of one material are drawn as one primitive, whatever their
    /// colliders.
    #[test]
    fn looks_are_merged_by_material() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let body = world.create_body(RigidBodyDesc::dynamic());
        let colliders: Vec<_> = (0..3)
            .map(|i| {
                world
                    .attach_collider(
                        body,
                        ColliderDesc::sphere(0.2)
                            .offset_translation(Vector3::new(i as f32, 0.0, 0.0)),
                    )
                    .unwrap()
            })
            .collect();
        let looks = PartLooks::new([
            (colliders[0], look(1)),
            (colliders[1], look(2)),
            (colliders[2], look(1)),
        ]);
        let model = looks.drawn(&world, body).unwrap();
        assert_eq!(model.parts[0].primitives.len(), 2);
        assert_eq!(model.parts[0].primitives[0].vertices.len(), 6);
    }

    /// A body draws as many levels as its most detailed look has: a look
    /// made at runtime, with none, is drawn at its finest in each, and each
    /// level strays as far as the farthest look in it.
    #[test]
    fn a_body_draws_the_levels_of_its_looks() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let body = world.create_body(RigidBodyDesc::dynamic().position(Point3::origin()));
        let [sculpted, cut] = [0.0, 1.0].map(|x| {
            world
                .attach_collider(
                    body,
                    ColliderDesc::sphere(0.3).offset_translation(Vector3::new(x, 0.0, 0.0)),
                )
                .unwrap()
        });
        let triangle = |count: usize| {
            let mesh = Mesh::new(
                vec![vertex(0.0); 3 * count],
                (0..3 * count as u32).collect(),
            );
            vec![MeshPrimitive::new(mesh, MaterialId(1))]
        };
        let levelled =
            Look::from_levels(triangle(4), vec![(triangle(2), 0.01), (triangle(1), 0.03)]);
        let looks = PartLooks::new([(sculpted, Arc::new(levelled)), (cut, look(1))]);

        let model = looks.drawn(&world, body).unwrap();
        let triangles = |model: &Model| model.parts()[0].primitives[0].indices.len() / 3;
        assert_eq!(triangles(&model), 5);
        let coarser: Vec<(usize, f32)> = model
            .coarser()
            .iter()
            .map(|level| (triangles(&level.model), level.deviation))
            .collect();
        assert_eq!(coarser, vec![(3, 0.01), (2, 0.03)]);
    }
}
