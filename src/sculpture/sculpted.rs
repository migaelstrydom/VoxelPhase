//! A sculpture made: its meshes at every level of detail, each against its
//! slots, and the models, looks and rest meshes drawn from them.
//!
//! ```text
//!   every shape meshed, placed, shaded where it meets the others
//!     ──▶ appended by slot ──▶ tinted ──▶ split ──▶ Carving ──▶ every level
//!                                                  (`levels`)
//! ```

use std::sync::Arc;
use std::time::Instant;

use nalgebra::{Matrix4, Point3, Vector3};
use rayon::prelude::*;

use super::describe::{Part, Placed, Sculpture, Slot};
use super::levels::{Carving, Level, Slots};
use super::seen::Drawn;
use super::surfaces::CollisionSurfaces;
use super::tally;
use super::tint::ContactShade;
use crate::collision::Triangle;
use crate::fit::{ReducedSurface, Tolerance};
use crate::model::{Detail, Look, Mesh, MeshPrimitive, Model, ModelPart};
use crate::rendering::material::MaterialId;
use crate::shape::Shape;

/// A sculpture made at every level of detail it has.
pub struct Sculpted {
    /// Finest first.
    levels: Vec<Level>,
    /// Its parts' surfaces for colliding as triangles, as they are asked
    /// for.
    surfaces: CollisionSurfaces,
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
    /// Made at its finest, and at each coarser level for as long as a level
    /// comes out worth having: each part's slots simplified from the level
    /// before, and the shapes that make their own levels made at it.
    /// Expensive: once a run, for a look that does not depend on a level's
    /// parameters.
    pub fn sculpt(&self) -> Sculpted {
        let start = Instant::now();
        let sculpted = Sculpted {
            levels: self.carving().levels(),
            surfaces: CollisionSurfaces::default(),
        };
        let took = start.elapsed();
        tally::count(took);
        log::debug!(
            "sculpted {} parts, {} levels, {} triangles at finest, in {:.0} ms",
            self.parts.len(),
            sculpted.levels.len(),
            sculpted.levels[0]
                .parts
                .iter()
                .flat_map(|part| &part.meshes)
                .map(|(_, mesh)| mesh.indices.len() / 3)
                .sum::<usize>(),
            took.as_secs_f64() * 1000.0
        );
        sculpted
    }

    /// Every shape meshed at its finest, and those that make their own levels
    /// at each of them too: all that the levels are made from.
    fn carving(&self) -> Carving {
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
        let own = own_coarsest.map_or_else(Vec::new, |coarsest| {
            let finest = carve_all(Share::OwnLevels, Detail::FINEST, None);
            let finest_spacing: Vec<Vec<f32>> = finest
                .iter()
                .map(|meshes| meshes.iter().map(|(_, mesh)| spacing(mesh)).collect())
                .collect();
            let coarser = coarsest
                .min(Carving::COARSEST)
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

impl Sculpted {
    /// How many levels it has, the finest included.
    pub fn levels(&self) -> usize {
        self.levels.len()
    }

    /// How many parts it is in.
    pub fn parts(&self) -> usize {
        self.levels[0].parts.len()
    }

    /// Level `level` as it is drawn to be looked at (`seen`).
    pub fn drawn_at(&self, level: usize) -> Vec<Drawn<'_>> {
        self.levels[level].drawn()
    }

    /// How far level `level` strays from the finest at most, m: drawn where
    /// that is a pixel, the change to it hardly shows.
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

    /// `part`'s finest surface, every slot of it, reduced to collide as its
    /// triangles within `tolerance` (`fit::SurfaceReducer`), in the part's
    /// frame, as [`looks`](Self::looks) are. Reduced the first time it is
    /// asked for, and kept.
    pub fn collision_surface(&self, part: usize, tolerance: Tolerance) -> Arc<ReducedSurface> {
        self.surfaces.get(part, tolerance, || {
            self.levels[0].parts[part]
                .meshes
                .iter()
                .flat_map(|(_, mesh)| {
                    mesh.indices.chunks_exact(3).map(|corners| {
                        let [a, b, c] =
                            [0, 1, 2].map(|i| Point3::from(mesh.vertices[corners[i] as usize].pos));
                        Triangle::new(a, b, c)
                    })
                })
                .collect()
        })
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
    use rustc_hash::FxHashMap;

    use super::*;
    use crate::collision::SurfaceId;
    use crate::fit::{gauge, Drawn, Triangles};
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
    fn a_collision_surface_is_closed_within_its_tolerance_far_coarser_and_kept() {
        let sculpted = horned().sculpt();
        let tolerance = Tolerance::HELD;
        let reduced = sculpted.collision_surface(0, tolerance);

        let surface = reduced.surface(SurfaceId::UNSPECIFIED);
        let open = surface
            .neighbours()
            .iter()
            .flatten()
            .filter(|n| n.is_none())
            .count();
        assert_eq!(open, 0, "every edge has a neighbour");

        let finest: Vec<Triangle> = sculpted
            .meshes_at(0)
            .flat_map(|(_, _, mesh)| {
                mesh.indices.chunks_exact(3).map(|c| {
                    let [a, b, d] =
                        [0, 1, 2].map(|i| Point3::from(mesh.vertices[c[i] as usize].pos));
                    Triangle::new(a, b, d)
                })
            })
            .collect();
        let fit = gauge(
            &Drawn::new(finest.clone()),
            &Triangles::new(reduced.triangles().collect()),
            0.5 * tolerance.spacing(),
        );
        assert!(
            tolerance.holds(&fit),
            "it strays within the tolerance: {fit:?}"
        );
        assert!(
            reduced.len() * 4 < finest.len(),
            "{} triangles of {}",
            reduced.len(),
            finest.len()
        );

        let again = sculpted.collision_surface(0, tolerance);
        assert!(Arc::ptr_eq(&reduced, &again), "it is made once");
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
    fn a_split_stays_closed_at_every_level() {
        let sculpted = horned().sculpt();
        let horn_and_tip = |level: usize| {
            let mut joined = Mesh::default();
            for (_, slot, mesh) in sculpted.meshes_at(level) {
                if slot != BODY {
                    joined.append(mesh.clone());
                }
            }
            joined
        };
        let open_edges = |mesh: &Mesh| {
            let at = |i: u32| {
                let p = mesh.vertices[i as usize].pos;
                [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]
            };
            let mut edges: FxHashMap<([u32; 3], [u32; 3]), u32> = FxHashMap::default();
            for t in mesh.indices.chunks_exact(3) {
                for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                    let (a, b) = (at(a), at(b));
                    *edges.entry((a.min(b), a.max(b))).or_default() += 1;
                }
            }
            edges.values().filter(|&&n| n == 1).count()
        };
        let finest = open_edges(&horn_and_tip(0));
        for level in 1..sculpted.levels() {
            assert!(
                open_edges(&horn_and_tip(level)) <= finest,
                "level {level}: the cut opened"
            );
        }
    }

    #[test]
    fn a_shape_that_makes_its_own_levels_is_drawn_as_it_makes_them() {
        let coarsest = Detail::coarsened(2);
        let horn = |detail: Detail| {
            Sweep::through(vec![
                (Vector3::zeros(), 0.1),
                (Vector3::new(0.0, 0.4, 0.1), 0.0),
            ])
            .sides(detail.count(32, 8))
            .rings(detail.count(16, 4))
            .mesh()
        };
        let own = crate::shape::ByDetail::new(coarsest, horn);
        let sculpted = Sculpture::new().part(Part::new().shape(own, BODY)).sculpt();
        assert!(sculpted.levels() > 1);
        for level in 0..sculpted.levels() {
            let (_, _, mesh) = sculpted.meshes_at(level).next().unwrap();
            let detail = Detail::coarsened(level as u8).min(coarsest);
            assert_eq!(mesh.indices, horn(detail).indices, "level {level}");
        }
    }
}
