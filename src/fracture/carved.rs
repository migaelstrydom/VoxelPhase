//! Pieces cut from carved blocks, each drawn as its share of the block's own
//! mesh: the carving it kept, and a fresh face where it broke.
//!
//! ```text
//!   piece hull ──▶ the whole block it lies inside
//!        │
//!        ▼  face by face: on the block's surface, or a cut?
//!   the block's mesh ──slice at each cut──▶ what the piece kept of it
//!                    ──cap each cut──────▶ its breaks, in fresh material
//! ```
//!
//! A block is carved however its spawnable likes: its mesh may stand proud
//! of its hull, carry ornaments, and wear any paint. The mesh is only ever
//! cut where the hull was, so a piece keeps all of it that lay on its side.
//! A piece cut again is drawn from the whole block again, by every cut it
//! now has.

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, Vector2, Vector3, Vector4};

use super::cutting::{Cuttable, FaceMesher};
use crate::collision::convex_hull::ConvexHull;
use crate::model::{cap, sever, slice, Look, Mesh, MeshPrimitive};
use crate::physics::{ColliderDesc, ColliderHandle};
use crate::rendering::material::MaterialId;
use crate::rendering::vertex::Vertex;

/// How far a coarser level's lump may reach past the finest's, or fall
/// short of it, and be the same lump: in what that level strays from the
/// finest, and a slack on top of that, m.
const SAME_LUMP: f32 = 2.0;
const SAME_LUMP_SLACK: f32 = 0.005;

/// How nearly a piece's face must lie along a face of its whole block to be
/// the block's surface: the cosine between their normals, and the gap
/// between their planes as a share of the block's reach. Loose enough for a
/// piece drawn in by a hair when it was cut and for a corner the cutter
/// closed up, and far tighter than any cut that leaves two pieces worth
/// keeping.
const SAME_FACING: f32 = 0.995;
const SAME_PLANE: f32 = 0.02;

/// A whole block that pieces may be cut from.
pub struct CarvedBlock {
    /// Its shape, in its own frame: what it is cut as.
    pub hull: Arc<ConvexHull>,
    /// Where its frame sits in the frame its object's texture was laid in.
    pub frame: Isometry3<f32>,
    /// How it looks whole, in its own frame.
    pub look: Arc<Look>,
}

impl CarvedBlock {
    /// How far outside the block `point`, in the block's frame, lies:
    /// negative inside.
    fn outside(&self, point: Point3<f32>) -> f32 {
        let faces = self.hull.faces.iter().map(|face| {
            let on = self.hull.vertices[face.vertex_indices[0] as usize];
            face.normal.dot(&(point.coords - on))
        });
        faces.fold(f32::MIN, f32::max)
    }

    /// Whether the plane through `on` facing `normal`, both in the block's
    /// frame, is one of the block's faces.
    fn has_face(&self, on: Point3<f32>, normal: Vector3<f32>) -> bool {
        let gap = SAME_PLANE * self.hull.bounding_radius;
        self.hull.faces.iter().any(|face| {
            let corner = self.hull.vertices[face.vertex_indices[0] as usize];
            face.normal.dot(&normal) > SAME_FACING
                && face.normal.dot(&(on.coords - corner)).abs() < gap
        })
    }
}

/// How a fresh break is drawn.
#[derive(Clone, Copy)]
pub struct BreakFace {
    /// The material of the inside of the thing.
    pub material: MaterialId,
    /// Its colour there.
    pub colour: Vector4<f32>,
    /// How far across the break one repeat of the material's texture
    /// reaches, m.
    pub texture_span: f32,
}

/// Makes and draws the pieces of an object's carved blocks.
pub struct CarvedPieces {
    blocks: Vec<CarvedBlock>,
    breaks: BreakFace,
    /// The collider of a piece of a given shape, unplaced.
    collider: Box<dyn Fn(Arc<ConvexHull>) -> ColliderDesc + Send + Sync>,
}

impl CarvedPieces {
    /// For an object of these `blocks`, whose breaks are drawn as `breaks`
    /// and whose pieces collide as `collider` makes them.
    pub fn new(
        blocks: Vec<CarvedBlock>,
        breaks: BreakFace,
        collider: impl Fn(Arc<ConvexHull>) -> ColliderDesc + Send + Sync + 'static,
    ) -> Self {
        Self {
            blocks,
            breaks,
            collider: Box::new(collider),
        }
    }

    /// The block a piece whose frame sits at `at` was cut from: the one it
    /// lies deepest inside.
    fn block_of(&self, at: Vector3<f32>) -> Option<&CarvedBlock> {
        let outside = |block: &CarvedBlock| block.outside(block.frame.inverse() * Point3::from(at));
        self.blocks
            .iter()
            .min_by(|a, b| outside(a).total_cmp(&outside(b)))
    }
}

impl Cuttable {
    /// What cuts `blocks`, each the whole of its collider, into
    /// [`CarvedPieces`]. Their frames are their colliders' places in the body.
    pub fn carved(
        blocks: impl IntoIterator<Item = (ColliderHandle, CarvedBlock)>,
        breaks: BreakFace,
        collider: impl Fn(Arc<ConvexHull>) -> ColliderDesc + Send + Sync + 'static,
    ) -> Self {
        let (handles, blocks): (Vec<_>, Vec<_>) = blocks.into_iter().unzip();
        let places: Vec<_> = blocks.iter().map(|b| b.frame.translation.vector).collect();
        let pieces = Arc::new(CarvedPieces::new(blocks, breaks, collider));
        handles
            .into_iter()
            .zip(places)
            .fold(Self::new(pieces), |cuttable, (handle, place)| {
                cuttable.with(handle, place)
            })
    }
}

impl BreakFace {
    /// The face that closes the holes whose edges are `rim`, in a plane
    /// facing `normal`, in a piece's frame; `at` is where that frame sits in
    /// the texture's.
    fn closing(&self, rim: &[[Vector3<f32>; 2]], normal: Vector3<f32>, at: Vector3<f32>) -> Mesh {
        let (positions, indices) = cap(rim, normal);
        // The texture is laid flat on the break, in the texture's frame, so
        // the two sides of one break wear the same markings.
        let across = if normal.x.abs() < 0.9 {
            normal.cross(&Vector3::x()).normalize()
        } else {
            normal.cross(&Vector3::y()).normalize()
        };
        let along = normal.cross(&across);
        let vertices = positions
            .into_iter()
            .map(|pos| Vertex {
                pos,
                color: self.colour,
                tex_coords: Vector2::new((at + pos).dot(&across), (at + pos).dot(&along))
                    / self.texture_span,
                normal,
                ao: 1.0,
            })
            .collect();
        Mesh::new(vertices, indices)
    }

    /// `kept`, one level of a look a plane facing `normal` has cut, with
    /// the holes whose edges are `rim` closed: drawn into the primitive
    /// already in the break's material, or a new one after the rest.
    fn closed(
        &self,
        mut kept: Vec<MeshPrimitive>,
        rim: &[[Vector3<f32>; 2]],
        normal: Vector3<f32>,
    ) -> Vec<MeshPrimitive> {
        let closing = self.closing(rim, normal, Vector3::zeros());
        match kept.iter_mut().find(|mesh| mesh.material == self.material) {
            Some(mesh) => mesh.append(closing),
            None => kept.push(MeshPrimitive::new(closing, self.material)),
        }
        kept
    }
}

/// `look` cut in two by the plane `normal · x = offset`, at every level it
/// has, each side's break closed as `breaks` draws it: what lies behind the
/// plane, and what lies ahead of it.
///
/// For a thing cut into pieces before it is ever whole on screen (a shell
/// laid in tiles), so that neighbours meet exactly where they were cut. Each
/// break is drawn into the primitive already in the break's material, or a
/// new one after the rest, so every level keeps its materials in one order.
pub fn split_look(
    look: &Look,
    normal: Vector3<f32>,
    offset: f32,
    breaks: &BreakFace,
) -> (Look, Look) {
    let side = |primitives: &[MeshPrimitive], normal: Vector3<f32>, offset: f32| {
        let mut rim = Vec::new();
        let kept = primitives
            .iter()
            .map(|mesh| {
                let sliced = slice(mesh, normal, offset);
                rim.extend(sliced.rim);
                sliced.kept
            })
            .collect();
        breaks.closed(kept, &rim, normal)
    };
    by_level(look, |primitives| {
        (
            side(primitives, normal, offset),
            side(primitives, -normal, -offset),
        )
    })
}

/// `look` with a lump cut off it at the plane `normal · x = offset`, at
/// every level it has, the break closed on both as `breaks` draws it: what
/// is left, and the lump. What lies ahead of the plane falls into pieces
/// that each hang together there, and `takes` says of each, by its corners,
/// whether it is of the lump ([`sever`]).
///
/// For a limb that breaks off at its neck, cut from a look sculpted whole:
/// the two meet exactly where they were cut, and whatever else the plane
/// crosses stays as it was.
///
/// The finest level says what the lump is. A coarser mesh hangs together
/// differently, so the same cut may free the lump's neighbour with it
/// there, or nothing; a level whose lump is not the finest's, within what
/// the level strays, is drawn as the level finer was cut, on both sides.
pub fn sever_look(
    look: &Look,
    normal: Vector3<f32>,
    offset: f32,
    takes: impl Fn(&[Vector3<f32>]) -> bool,
    breaks: &BreakFace,
) -> (Look, Look) {
    let cut = |primitives: &[MeshPrimitive]| {
        let (mut rest, mut lump, mut rim) = (Vec::new(), Vec::new(), Vec::new());
        for mesh in primitives {
            let severed = sever(mesh, normal, offset, &takes);
            rest.push(severed.rest);
            lump.push(severed.lump);
            rim.extend(severed.rim);
        }
        let turned: Vec<_> = rim.iter().map(|[start, end]| [*end, *start]).collect();
        (
            breaks.closed(rest, &rim, normal),
            breaks.closed(lump, &turned, -normal),
        )
    };
    let (rest, lump) = cut(look.primitives());
    let finest = Reach::of(&lump);
    let mut coarser: Vec<(Vec<MeshPrimitive>, Vec<MeshPrimitive>, f32)> = Vec::new();
    for level in 1..=look.coarser_levels() {
        let (primitives, strays) = look.at_level(level);
        let (rest_here, lump_here) = cut(primitives);
        let same = finest.is(&Reach::of(&lump_here), SAME_LUMP * strays + SAME_LUMP_SLACK);
        coarser.push(match (same, coarser.last()) {
            (true, _) => (rest_here, lump_here, strays),
            (false, Some((rest, lump, _))) => (rest.clone(), lump.clone(), strays),
            (false, None) => (rest.clone(), lump.clone(), strays),
        });
    }
    let (rest_coarser, lump_coarser) = coarser
        .into_iter()
        .map(|(rest, lump, strays)| ((rest, strays), (lump, strays)))
        .unzip();
    (
        Look::from_levels(rest, rest_coarser),
        Look::from_levels(lump, lump_coarser),
    )
}

/// The box a level of a look reaches to, or nothing if it draws nothing.
struct Reach(Option<(Vector3<f32>, Vector3<f32>)>);

impl Reach {
    fn of(primitives: &[MeshPrimitive]) -> Self {
        let corners = primitives
            .iter()
            .flat_map(|mesh| mesh.vertices.iter().map(|vertex| vertex.pos));
        Self(corners.fold(None, |reach, at| {
            let (low, high) = reach.unwrap_or((at, at));
            Some((low.inf(&at), high.sup(&at)))
        }))
    }

    /// Whether `other` reaches where this does, each side of its box
    /// within `within` of this one's: nothing is the same as something no
    /// bigger than `within`.
    fn is(&self, other: &Reach, within: f32) -> bool {
        match (self.0, other.0) {
            (Some((low, high)), Some((other_low, other_high))) => {
                (low - other_low).amax() <= within && (high - other_high).amax() <= within
            }
            (Some((low, high)), None) | (None, Some((low, high))) => (high - low).amax() <= within,
            (None, None) => true,
        }
    }
}

/// `look` parted in two at every level it has, as `parted` parts one
/// level's primitives.
fn by_level(
    look: &Look,
    parted: impl Fn(&[MeshPrimitive]) -> (Vec<MeshPrimitive>, Vec<MeshPrimitive>),
) -> (Look, Look) {
    let (one, other) = parted(look.primitives());
    let (mut one_coarser, mut other_coarser) = (Vec::new(), Vec::new());
    for coarser in 1..=look.coarser_levels() {
        let (primitives, deviation) = look.at_level(coarser);
        let (a, b) = parted(primitives);
        one_coarser.push((a, deviation));
        other_coarser.push((b, deviation));
    }
    (
        Look::from_levels(one, one_coarser),
        Look::from_levels(other, other_coarser),
    )
}

impl FaceMesher for CarvedPieces {
    fn collider(&self, hull: Arc<ConvexHull>) -> ColliderDesc {
        (self.collider)(hull)
    }

    fn look(&self, hull: &ConvexHull, at: Vector3<f32>) -> Look {
        let Some(block) = self.block_of(at) else {
            return Look::default();
        };
        // The block's mesh in the piece's frame, which lies along the
        // texture's.
        let into_texture = block.frame;
        let mut meshes: Vec<MeshPrimitive> = block.look.primitives().to_vec();
        for vertex in meshes.iter_mut().flat_map(|mesh| &mut mesh.vertices) {
            vertex.pos = (into_texture * Point3::from(vertex.pos)).coords - at;
            vertex.normal = into_texture.rotation * vertex.normal;
        }

        let into_block = block.frame.inverse();
        for face in &hull.faces {
            let on = hull.vertices[face.vertex_indices[0] as usize];
            if block.has_face(
                into_block * Point3::from(at + on),
                into_block.rotation * face.normal,
            ) {
                continue;
            }
            let offset = face.normal.dot(&on);
            let mut rim = Vec::new();
            for mesh in &mut meshes {
                let sliced = slice(mesh, face.normal, offset);
                rim.extend(sliced.rim);
                *mesh = sliced.kept;
            }
            meshes.push(MeshPrimitive::new(
                self.breaks.closing(&rim, face.normal, at),
                self.breaks.material,
            ));
        }
        meshes.retain(|mesh| !mesh.indices.is_empty());
        Look::single_level(meshes)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::convex_hull::cube_hull;
    use crate::collision::hull_split::{split_hull, Plane};

    const STONE: MaterialId = MaterialId(3);
    const FRESH: MaterialId = MaterialId(7);

    /// A mesh of the eight corners of a box of half-size `half`, standing
    /// `proud` of it all round.
    fn box_look(half: Vector3<f32>, proud: f32) -> Look {
        let hull = cube_hull(half + Vector3::repeat(proud));
        let (mut vertices, mut indices) = (Vec::new(), Vec::new());
        for face in &hull.faces {
            let first = vertices.len() as u32;
            for &corner in &face.vertex_indices {
                vertices.push(Vertex {
                    pos: hull.vertices[corner as usize],
                    color: Vector4::repeat(1.0),
                    tex_coords: Vector2::zeros(),
                    normal: face.normal,
                    ao: 1.0,
                });
            }
            for corner in 1..face.vertex_indices.len() as u32 - 1 {
                indices.extend([first, first + corner, first + corner + 1]);
            }
        }
        Look::single_level(vec![MeshPrimitive::new(
            Mesh::new(vertices, indices),
            STONE,
        )])
    }

    /// A metre cube carved 5 cm proud of its hull, standing at `centre`.
    fn carved_cube(centre: Vector3<f32>) -> CarvedPieces {
        let half = Vector3::repeat(0.5);
        CarvedPieces::new(
            vec![CarvedBlock {
                hull: Arc::new(cube_hull(half)),
                frame: Isometry3::translation(centre.x, centre.y, centre.z),
                look: Arc::new(box_look(half, 0.05)),
            }],
            BreakFace {
                material: FRESH,
                colour: Vector4::repeat(1.0),
                texture_span: 1.0,
            },
            |hull| ColliderDesc::convex_hull(hull),
        )
    }

    /// The area of `look`'s faces in `material`.
    fn area(look: &Look, material: MaterialId) -> f32 {
        look.primitives()
            .iter()
            .filter(|mesh| mesh.material == material)
            .flat_map(|mesh| {
                mesh.indices.chunks_exact(3).map(|t| {
                    let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.vertices[i as usize].pos);
                    0.5 * (b - a).cross(&(c - a)).norm()
                })
            })
            .sum()
    }

    #[test]
    fn a_whole_block_keeps_all_its_carving_and_shows_no_break() {
        let centre = Vector3::new(3.0, 1.0, -2.0);
        let look = carved_cube(centre).look(&cube_hull(Vector3::repeat(0.5)), centre);
        assert!((area(&look, STONE) - 6.0 * 1.1 * 1.1).abs() < 1.0e-3);
        assert_eq!(area(&look, FRESH), 0.0);
    }

    #[test]
    fn half_a_block_keeps_half_its_carving_and_shows_its_break() {
        let centre = Vector3::new(3.0, 1.0, -2.0);
        let whole = cube_hull(Vector3::repeat(0.5));
        let halves = split_hull(&whole, Plane::through(Vector3::zeros(), Vector3::x())).unwrap();
        let back = halves.back;
        let middle = back.centroid();
        let look = carved_cube(centre).look(&back.translated(-middle), centre + middle);

        // The carving stands proud of the hull, and the break runs right
        // across it: the piece is cut where the hull was and nowhere else.
        assert!((area(&look, FRESH) - 1.1 * 1.1).abs() < 1.0e-3);
        assert!((area(&look, STONE) - (1.1 * 1.1 + 4.0 * 1.1 * 0.55)).abs() < 1.0e-3);
        for vertex in look.primitives().iter().flat_map(|mesh| &mesh.vertices) {
            assert!(vertex.pos.x + middle.x <= 1.0e-4, "carving past the break");
        }
    }

    #[test]
    fn a_piece_cut_twice_shows_both_breaks() {
        let whole = cube_hull(Vector3::repeat(0.5));
        let halves = split_hull(&whole, Plane::through(Vector3::zeros(), Vector3::x())).unwrap();
        let quarters =
            split_hull(&halves.back, Plane::through(Vector3::zeros(), Vector3::y())).unwrap();
        let quarter = quarters.front;
        let middle = quarter.centroid();
        let look = carved_cube(Vector3::zeros()).look(&quarter.translated(-middle), middle);
        assert!((area(&look, FRESH) - 2.0 * 1.1 * 0.55).abs() < 1.0e-3);
    }

    /// A box of half-size `half` standing at `centre`, as one mesh.
    fn box_at(centre: Vector3<f32>, half: Vector3<f32>) -> MeshPrimitive {
        let look = box_look(half, 0.0).moved(centre);
        look.primitives()[0].clone()
    }

    /// A slab with posts through its top, each (where along x, how thick).
    fn posts(each: &[(f32, f32)]) -> Vec<MeshPrimitive> {
        let mut mesh = box_at(Vector3::zeros(), Vector3::new(2.0, 0.5, 2.0));
        for &(x, half) in each {
            let post = box_at(Vector3::new(x, 1.5, 0.0), Vector3::new(half, 1.5, 0.3));
            mesh.append(post.mesh);
        }
        vec![mesh]
    }

    #[test]
    fn a_level_that_hangs_together_otherwise_draws_the_lump_the_finest_cut() {
        let breaks = BreakFace {
            material: FRESH,
            colour: Vector4::repeat(1.0),
            texture_span: 1.0,
        };
        // Two posts at the finest. The first coarser level keeps them
        // apart, a little thinner; in the second they have run together
        // into one block.
        let whole = Look::from_levels(
            posts(&[(-1.0, 0.3), (1.0, 0.3)]),
            vec![
                (posts(&[(-1.0, 0.28), (1.0, 0.28)]), 0.02),
                (posts(&[(0.0, 1.3)]), 0.05),
            ],
        );
        let across = |primitives: &[MeshPrimitive]| {
            let xs = primitives
                .iter()
                .flat_map(|mesh| mesh.vertices.iter().map(|vertex| vertex.pos.x));
            xs.fold((f32::MAX, f32::MIN), |(low, high), x| {
                (low.min(x), high.max(x))
            })
        };
        let corners = |primitives: &[MeshPrimitive]| -> usize {
            primitives.iter().map(|mesh| mesh.vertices.len()).sum()
        };
        // The post at -1 is the lump, whether a level's vote takes the
        // block the posts ran into or leaves it.
        let votes: [fn(&[Vector3<f32>]) -> bool; 2] = [
            |piece| piece.iter().all(|corner| corner.x < 0.0),
            |piece| piece.iter().any(|corner| corner.x < 0.0),
        ];
        for takes in votes {
            let (rest, lump) = sever_look(&whole, Vector3::y(), 1.0, takes, &breaks);
            assert_eq!(across(lump.primitives()), (-1.3, -0.7));
            // A level that cut the same lump keeps its own mesh.
            assert_eq!(across(lump.at_level(1).0), (-1.28, -0.72));
            // The level that did not is drawn as the one before it was.
            assert_eq!(across(lump.at_level(2).0), (-1.28, -0.72));
            assert_eq!(corners(rest.at_level(2).0), corners(rest.at_level(1).0));
            assert_eq!(rest.at_level(2).1, 0.05);
        }
    }

    #[test]
    fn a_look_split_in_two_keeps_each_side_and_closes_each_break() {
        let breaks = BreakFace {
            material: FRESH,
            colour: Vector4::repeat(1.0),
            texture_span: 1.0,
        };
        let whole = box_look(Vector3::repeat(0.5), 0.0);
        let (behind, ahead) = split_look(&whole, Vector3::x(), 0.2, &breaks);
        let xs = |look: &Look| {
            look.primitives()
                .iter()
                .flat_map(|mesh| mesh.vertices.iter().map(|v| v.pos.x))
                .collect::<Vec<f32>>()
        };
        assert!(xs(&behind).iter().all(|x| *x <= 0.2 + 1.0e-5));
        assert!(xs(&ahead).iter().all(|x| *x >= 0.2 - 1.0e-5));
        // Each break is the cube's cross-section, a metre square.
        assert!((area(&behind, FRESH) - 1.0).abs() < 1.0e-3);
        assert!((area(&ahead, FRESH) - 1.0).abs() < 1.0e-3);
    }
}
