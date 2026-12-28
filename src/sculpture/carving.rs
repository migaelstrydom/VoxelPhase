//! Carving: a sculpture's shapes meshed, and made one by slot: all its levels
//! are made from.
//!
//! ```text
//!   every shape meshed, placed, shaded where it meets the others
//!     ──▶ appended by slot ──▶ tinted ──▶ split ──▶ Carving
//! ```

use nalgebra::{Matrix4, Point3, Vector3};
use rayon::prelude::*;
use serde::Serialize;

use super::describe::{Part, Placed, Sculpture, Slot};
use super::tint::ContactShade;
use crate::model::{Detail, Mesh, Transform};
use crate::shape::Shape;

/// A part's meshes by slot, in the part's frame.
pub(super) type Slots = Vec<(Slot, Mesh)>;

/// What a sculpture's levels are made from, and found on disk by.
#[derive(Serialize)]
pub(super) struct Carving {
    /// Each part's.
    pub(super) transforms: Vec<Transform>,
    /// Each part's shapes whose coarser levels are simplified, at their
    /// finest.
    pub(super) simplified: Vec<Slots>,
    /// Each part's shapes that make their own levels, at each they make, as
    /// far as a sculpture has any, finest first. Empty if there are none.
    pub(super) own: Vec<Vec<Slots>>,
}

/// Which of a part's shapes a carving takes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Share {
    /// Those whose coarser levels are simplified from their finest.
    Simplified,
    /// Those that make their own levels ([`Shape::own_levels`]).
    OwnLevels,
}

impl Share {
    fn takes(self, shape: &dyn Shape) -> bool {
        shape.own_levels().is_some() == (self == Share::OwnLevels)
    }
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
    /// Every shape meshed at its finest, and those that make their own levels
    /// at each of them too, down to `coarsest`: all that the levels are made
    /// from.
    pub(super) fn carving(&self, coarsest: Detail) -> Carving {
        let shaders = self.shaders();
        let carve_all =
            |share: Share, detail: Detail, finest_spacing: Option<&Vec<Vec<f32>>>| -> Vec<Slots> {
                self.parts
                    .par_iter()
                    .enumerate()
                    .map(|(index, part)| {
                        let spacing = finest_spacing
                            .and_then(|all| all.get(index))
                            .map(Vec::as_slice);
                        self.carve(index, part, detail, share, &shaders, spacing)
                    })
                    .collect()
            };

        let own_coarsest = self
            .shapes()
            .filter_map(|(_, shape)| shape.own_levels().map(|own| own.coarsest()))
            .max();
        let own = own_coarsest.map_or_else(Vec::new, |own_coarsest| {
            let finest = carve_all(Share::OwnLevels, Detail::FINEST, None);
            let finest_spacing: Vec<Vec<f32>> = finest
                .iter()
                .map(|meshes| meshes.iter().map(|(_, mesh)| spacing(mesh)).collect())
                .collect();
            let coarser = own_coarsest
                .min(coarsest)
                .up_to()
                .skip(1)
                .map(|detail| carve_all(Share::OwnLevels, detail, Some(&finest_spacing)));
            std::iter::once(finest).chain(coarser).collect()
        });
        Carving {
            transforms: self
                .parts
                .iter()
                .map(|part| part.transform.clone())
                .collect(),
            simplified: carve_all(Share::Simplified, Detail::FINEST, None),
            own,
        }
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

    /// `part`'s shapes of `share` at `detail` (or each at its own coarsest,
    /// if that is finer): placed and shaded, appended by slot, tinted
    /// (blurred by how much coarser each slot is than `finest_spacing`
    /// says it was at its finest), split.
    fn carve(
        &self,
        part_index: usize,
        part: &Part,
        detail: Detail,
        share: Share,
        shaders: &[Shader<'_>],
        finest_spacing: Option<&[f32]>,
    ) -> Slots {
        let slots = part.slots();
        let mut meshes: Slots = slots.iter().map(|&slot| (slot, Mesh::default())).collect();
        for (index, placed) in part.shapes.iter().enumerate() {
            if !share.takes(&*placed.shape) {
                continue;
            }
            let made = match placed.shape.own_levels() {
                Some(own) => own.mesh_at(detail.min(own.coarsest())),
                None => placed.shape.mesh(),
            };
            let mut mesh = placed_mesh(placed, &made);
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
        meshes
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
