//! A sculpture made: its meshes at every level of detail from the finest to
//! the coarsest any of its shapes reaches, each against its slots, and the
//! models, looks and rest meshes drawn from them.
//!
//! ```text
//!   each level:  every shape meshed at the level (or at its own coarsest,
//!                shared, if that is finer), shaded where it meets the
//!                others, placed ──▶ appended by slot ──▶ tinted ──▶ split
//! ```

use std::sync::Arc;

use nalgebra::{Matrix4, Point3, Vector3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;

use super::describe::{Part, Placed, Sculpture, Slot};
use super::tint::ContactShade;
use crate::model::{Detail, Look, Mesh, MeshPrimitive, Model, ModelPart, Transform};
use crate::rendering::material::MaterialId;
use crate::shape::Shape;

/// A sculpture made at every level of detail it has.
pub struct Sculpted {
    /// Finest first.
    levels: Vec<Level>,
}

/// The sculpture made at one level of detail.
struct Level {
    parts: Vec<Carved>,
    /// How far it strays from the finest, m.
    deviation: f32,
}

/// One part as made at a level: its transform, and a mesh per slot.
struct Carved {
    transform: Transform,
    meshes: Vec<(Slot, Mesh)>,
}

/// A shape placed in the model's frame, for shading where shapes meet.
struct Shader<'a> {
    shape: &'a dyn Shape,
    /// From the model's frame into the shape's.
    into: Matrix4<f32>,
    /// Which part and which of its shapes it is.
    index: (usize, usize),
}

impl Sculpture {
    /// Made at every level of detail from the finest to the coarsest any of
    /// its shapes can be made at. Expensive: once a run, for a look that
    /// does not depend on a level's parameters.
    pub fn sculpt(&self) -> Sculpted {
        let coarsest = self
            .shapes()
            .map(|(_, shape)| shape.coarsest())
            .max()
            .unwrap_or(Detail::FINEST);
        let mut made: FxHashMap<(usize, usize, Detail), Arc<Mesh>> = FxHashMap::default();
        let mut finest_spacing: Vec<Vec<f32>> = Vec::new();
        let levels = coarsest
            .up_to()
            .map(|detail| {
                let level = self.level(detail, &mut made, &finest_spacing);
                if detail == Detail::FINEST {
                    finest_spacing = level
                        .parts
                        .iter()
                        .map(|part| part.meshes.iter().map(|(_, mesh)| spacing(mesh)).collect())
                        .collect();
                }
                level
            })
            .collect();
        Sculpted { levels }
    }

    /// The sculpture at `detail`: each shape meshed at `detail` or at its
    /// own coarsest, reusing what an earlier level made of it there.
    fn level(
        &self,
        detail: Detail,
        made: &mut FxHashMap<(usize, usize, Detail), Arc<Mesh>>,
        finest_spacing: &[Vec<f32>],
    ) -> Level {
        let wanted: Vec<(usize, usize, Detail)> =
            self.parts
                .iter()
                .enumerate()
                .flat_map(|(part, Part { shapes, .. })| {
                    shapes.iter().enumerate().map(move |(index, placed)| {
                        (part, index, detail.min(placed.shape.coarsest()))
                    })
                })
                .collect();
        let missing: Vec<(usize, usize, Detail)> = wanted
            .iter()
            .copied()
            .filter(|key| !made.contains_key(key))
            .collect();
        let meshed: Vec<((usize, usize, Detail), Arc<Mesh>)> = missing
            .par_iter()
            .map(|&(part, index, at)| {
                let shape = &self.parts[part].shapes[index].shape;
                ((part, index, at), Arc::new(shape.mesh(at)))
            })
            .collect();
        made.extend(meshed);

        let shaders = self.shaders();
        let parts = self
            .parts
            .iter()
            .enumerate()
            .map(|(index, part)| {
                let spacing = finest_spacing.get(index).map(Vec::as_slice);
                self.carve(index, part, detail, made, &shaders, spacing)
            })
            .collect();
        let deviation = wanted
            .par_iter()
            .map(|&(part, index, at)| {
                let stretch = self.parts[part].transform.scale.abs().max();
                let shape = &self.parts[part].shapes[index].shape;
                let finest = &made[&(part, index, Detail::FINEST)];
                stretch * shape.strays(at, &made[&(part, index, at)], finest)
            })
            .reduce(|| 0.0, f32::max);
        Level { parts, deviation }
    }

    /// The shapes that can say how far a point lies outside them, placed in
    /// the model's frame: none unless it is shaded where they meet.
    fn shaders(&self) -> Vec<Shader<'_>> {
        if self.contact.is_none() {
            return Vec::new();
        }
        let mut shaders = Vec::new();
        for (part_index, part) in self.parts.iter().enumerate() {
            for (index, placed) in part.shapes.iter().enumerate() {
                if placed.shape.distance_outside(Vector3::zeros()).is_none() {
                    continue;
                }
                let placing = part.transform.to_matrix() * placed.at.to_homogeneous();
                shaders.push(Shader {
                    shape: &*placed.shape,
                    into: placing.try_inverse().unwrap_or_else(Matrix4::identity),
                    index: (part_index, index),
                });
            }
        }
        shaders
    }

    /// `part` at `detail`: its shapes placed and shaded, appended by slot,
    /// tinted (blurred by how much coarser it is than its finest), split.
    fn carve(
        &self,
        part_index: usize,
        part: &Part,
        detail: Detail,
        made: &FxHashMap<(usize, usize, Detail), Arc<Mesh>>,
        shaders: &[Shader<'_>],
        finest_spacing: Option<&[f32]>,
    ) -> Carved {
        let slots = part.slots();
        let mut meshes: Vec<(Slot, Mesh)> =
            slots.iter().map(|&slot| (slot, Mesh::default())).collect();
        for (index, placed) in part.shapes.iter().enumerate() {
            let key = (part_index, index, detail.min(placed.shape.coarsest()));
            let mut mesh = placed_mesh(placed, &made[&key]);
            if let Some(shade) = &self.contact {
                let to_model = part.transform.to_matrix();
                shade_by(&mut mesh, shade, &to_model, shaders, (part_index, index));
            }
            slot_mesh(&mut meshes, placed.slot).append(mesh);
        }
        for (position, (slot, mesh)) in meshes.iter_mut().enumerate() {
            let blur = finest_spacing
                .and_then(|finest| finest.get(position))
                .map_or(0.0, |finest| (spacing(mesh) - finest).max(0.0));
            for (tinted, tint) in &part.tints {
                if tinted == slot {
                    tint.paint_blurred(mesh, blur);
                }
            }
        }
        for split in &part.splits {
            let taken = slot_mesh(&mut meshes, split.from).split_off(&*split.take);
            slot_mesh(&mut meshes, split.into).append(taken);
        }
        Carved {
            transform: part.transform.clone(),
            meshes,
        }
    }
}

/// The mesh of `slot` among `meshes`.
fn slot_mesh(meshes: &mut [(Slot, Mesh)], slot: Slot) -> &mut Mesh {
    &mut meshes
        .iter_mut()
        .find(|(named, _)| *named == slot)
        .expect("every slot of a part is named by a shape or a split")
        .1
}

/// `mesh` moved from its shape's frame into its part's.
fn placed_mesh(placed: &Placed, mesh: &Mesh) -> Mesh {
    let mut mesh = mesh.clone();
    for vertex in &mut mesh.vertices {
        vertex.pos = (placed.at * Point3::from(vertex.pos)).coords;
        vertex.normal = placed.at.rotation * vertex.normal;
    }
    mesh
}

/// Shade baked into `mesh` (in its part's frame, which `to_model` takes
/// into the model's) by every shape but its own that it comes near.
fn shade_by(
    mesh: &mut Mesh,
    shade: &ContactShade,
    to_model: &Matrix4<f32>,
    shaders: &[Shader<'_>],
    own: (usize, usize),
) {
    for vertex in &mut mesh.vertices {
        let at = to_model.transform_point(&Point3::from(vertex.pos));
        let open: f32 = shaders
            .iter()
            .filter(|shader| shader.index != own)
            .filter_map(|shader| {
                let local = shader.into.transform_point(&at).coords;
                shader.shape.distance_outside(local)
            })
            .map(|distance| shade.openness(distance))
            .product();
        vertex.ao *= open.max(shade.floor);
    }
}

/// How far apart a mesh's vertices are, on the whole: the mean length of
/// its edges, m.
fn spacing(mesh: &Mesh) -> f32 {
    let (total, count) = mesh
        .indices
        .chunks_exact(3)
        .flat_map(|t| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])])
        .map(|(a, b)| (mesh.vertices[a as usize].pos - mesh.vertices[b as usize].pos).norm())
        .fold((0.0, 0usize), |(total, count), length| {
            (total + length, count + 1)
        });
    if count == 0 {
        0.0
    } else {
        total / count as f32
    }
}

impl Sculpted {
    /// How many levels it has, the finest included.
    pub fn levels(&self) -> usize {
        self.levels.len()
    }

    /// How far level `level` strays from the finest, m.
    pub fn deviation(&self, level: usize) -> f32 {
        self.levels[level].deviation
    }

    /// Every mesh of level `level`: its part, its slot, and the mesh, in the
    /// part's frame.
    pub fn meshes_at(&self, level: usize) -> impl Iterator<Item = (usize, Slot, &Mesh)> {
        self.levels[level]
            .parts
            .iter()
            .enumerate()
            .flat_map(|(part, carved)| {
                carved
                    .meshes
                    .iter()
                    .map(move |(slot, mesh)| (part, *slot, mesh))
            })
    }

    /// The model, with every level, each slot drawn in `ids[slot]`, about
    /// `origin` in the sculpture's frame (a body's centre of mass, from
    /// where it was described).
    ///
    /// # Panics
    ///
    /// If `ids` has no material for a slot.
    pub fn model(&self, ids: &[MaterialId], origin: Vector3<f32>) -> Model {
        let parts_at = |level: &Level| -> Vec<ModelPart> {
            level
                .parts
                .iter()
                .map(|carved| {
                    let mut transform = carved.transform.clone();
                    transform.translation -= origin;
                    ModelPart {
                        local_transform: transform,
                        primitives: primitives(&carved.meshes, ids),
                    }
                })
                .collect()
        };
        Model::from_levels(
            parts_at(&self.levels[0]),
            self.levels[1..]
                .iter()
                .map(|level| (parts_at(level), level.deviation)),
        )
    }

    /// A look per part, with every level, each slot drawn in `ids[slot]`,
    /// in the part's own frame (its transform is not applied: a compound's
    /// parts are placed by their colliders).
    pub fn looks(&self, ids: &[MaterialId]) -> Vec<Look> {
        (0..self.levels[0].parts.len())
            .map(|part| {
                let at = |level: &Level| primitives(&level.parts[part].meshes, ids);
                Look::from_levels(
                    at(&self.levels[0]),
                    self.levels[1..]
                        .iter()
                        .map(|level| (at(level), level.deviation))
                        .collect(),
                )
            })
            .collect()
    }

    /// The finest mesh of `part`'s `slot`, in the part's frame: the rest
    /// shape a jaw, a bulge, a ripple or a drape deforms.
    ///
    /// # Panics
    ///
    /// If the part has no such slot.
    pub fn rest_mesh(&self, part: usize, slot: Slot) -> Mesh {
        self.levels[0].parts[part]
            .meshes
            .iter()
            .find(|(named, _)| *named == slot)
            .map(|(_, mesh)| mesh.clone())
            .unwrap_or_else(|| panic!("part {part} has no slot {slot:?}"))
    }
}

/// `meshes` as primitives in the materials `ids` gives their slots.
fn primitives(meshes: &[(Slot, Mesh)], ids: &[MaterialId]) -> Vec<MeshPrimitive> {
    meshes
        .iter()
        .map(|(slot, mesh)| {
            let material = *ids
                .get(slot.0)
                .unwrap_or_else(|| panic!("no material given for {slot:?}"));
            MeshPrimitive::new(mesh.clone(), material)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rendering::colour::Colour;
    use crate::sculpture::{ContactShade, Part};
    use crate::shape::{Ellipsoid, Ovoid, Sweep};

    const BODY: Slot = Slot(0);
    const HORN: Slot = Slot(1);
    const TIP: Slot = Slot(2);

    fn ball(radius: f32, at: Vector3<f32>) -> Ovoid {
        Ovoid::new(Ellipsoid::ball(radius, at), Colour::WHITE)
    }

    /// A ball with a horn on top, its tip split off into a slot of its own.
    fn horned() -> Sculpture {
        let horn = Sweep::through(vec![
            (Vector3::new(0.0, 0.25, 0.0), 0.05),
            (Vector3::new(0.0, 0.45, 0.05), 0.0),
        ])
        .sides(16)
        .rings(8);
        Sculpture::new().part(
            Part::new()
                .shape(ball(0.3, Vector3::zeros()), BODY)
                .shape(horn, HORN)
                .split(HORN, |at| at.y > 0.4, TIP),
        )
    }

    #[test]
    fn every_level_has_the_same_slots_and_each_is_cheaper() {
        let sculpted = horned().sculpt();
        assert!(sculpted.levels() > 2);
        let triangles = |level: usize| -> usize {
            sculpted
                .meshes_at(level)
                .map(|(_, _, mesh)| mesh.indices.len() / 3)
                .sum()
        };
        let slots = |level: usize| -> Vec<Slot> {
            sculpted.meshes_at(level).map(|(_, slot, _)| slot).collect()
        };
        for level in 1..sculpted.levels() {
            assert_eq!(slots(level), vec![BODY, HORN, TIP]);
            assert!(triangles(level) < triangles(level - 1), "level {level}");
            assert!(sculpted.deviation(level) >= sculpted.deviation(level - 1));
        }
    }

    #[test]
    fn a_model_is_drawn_in_the_ids_given_about_the_origin_given() {
        let ids = [MaterialId(7), MaterialId(8), MaterialId(9)];
        let origin = Vector3::new(0.0, 0.1, 0.0);
        let model = horned().sculpt().model(&ids, origin);
        assert_eq!(model.coarser().len() + 1, horned().sculpt().levels());
        let part = &model.parts()[0];
        let materials: Vec<MaterialId> = part.primitives.iter().map(|p| p.material).collect();
        assert_eq!(materials, ids.to_vec());
        assert_eq!(part.local_transform.translation, -origin);
    }

    #[test]
    fn a_split_takes_its_triangles_from_one_slot_into_another() {
        let tip = horned().sculpt().rest_mesh(0, TIP);
        assert!(!tip.indices.is_empty());
        assert!(tip.vertices.iter().all(|vertex| vertex.pos.y > 0.35));
    }

    #[test]
    fn contact_shade_darkens_only_where_one_shape_meets_another() {
        let shade = ContactShade {
            reach: 0.05,
            depth: 0.6,
            floor: 0.3,
        };
        let pair = Sculpture::new()
            .part(
                Part::new()
                    .shape(ball(0.2, Vector3::zeros()), BODY)
                    .shape(ball(0.1, Vector3::new(0.25, 0.0, 0.0)), HORN),
            )
            .contact_shade(shade)
            .sculpt();
        let body = pair.rest_mesh(0, BODY);
        let ao_at = |x: f32| {
            body.vertices
                .iter()
                .min_by(|a, b| (a.pos.x - x).abs().total_cmp(&(b.pos.x - x).abs()))
                .unwrap()
                .ao
        };
        assert!(ao_at(0.2) < 0.9, "the side the small ball sits against");
        assert_eq!(ao_at(-0.2), 1.0, "the far side");
    }

    #[test]
    fn a_shape_past_its_coarsest_is_made_at_its_coarsest() {
        let ball = ball(0.3, Vector3::zeros());
        let sculpted = Sculpture::new()
            .part(Part::new().shape(ball.clone(), BODY))
            .sculpt();
        let last = sculpted.levels() - 1;
        let (_, _, coarsest) = sculpted.meshes_at(last).next().unwrap();
        assert_eq!(coarsest.indices, ball.mesh(ball.coarsest()).indices);
    }
}
