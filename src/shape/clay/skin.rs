//! A form's skin: a mesh cut from a grid of its distances, shaded and
//! coloured vertex by vertex.

use nalgebra::{Vector2, Vector3, Vector4};
use rayon::prelude::*;

use super::form::Nearby;
use super::grid::{low_corner, Cell, Grid, BLOCK, TRACT_CELLS};
use super::net::Net;
use super::samples::Samples;
use super::Clay;
use crate::model::{Detail, Mesh, MeshPrimitive};
use crate::rendering::material::MaterialId;
use crate::rendering::vertex::Vertex;
use crate::shape::Shape;

/// Distances along the normal at which a vertex's occlusion is judged, in
/// cells of the finest grid the form is skinned at (whatever detail it is
/// made at), and how much of the light a wholly closed-in vertex keeps.
const OCCLUSION_REACH: [f32; 4] = [1.5, 3.0, 6.0, 12.0];
const OCCLUSION_FLOOR: f32 = 0.25;

/// Pieces of a skin fewer than this many cells of its grain across are
/// specks, dropped.
const SPECK_CELLS: f32 = 3.0;

impl Clay {
    /// The form's skin, cut from a grid of about `spacing` metres, in
    /// `material`. Finer is smoother and carries more painted detail, at
    /// four times the triangles for half the spacing.
    pub fn skin(&self, spacing: f32, material: MaterialId) -> MeshPrimitive {
        MeshPrimitive::new(self.skinned(spacing, Detail::FINEST), material)
    }

    /// Its skin, cut from a grid of `spacing` metres coarsened by `detail`,
    /// but shaded as at `spacing`, so that its occlusion reaches as far and
    /// it darkens in the same places.
    fn skinned(&self, spacing: f32, detail: Detail) -> Mesh {
        let (low, high) = self.bounds();
        let h = Grid::opened(high - low, detail.grain(spacing));
        let reaches = OCCLUSION_REACH.map(|cells| cells * Grid::opened(high - low, spacing));
        let grid = Grid::over((low, high), h);
        let Net { vertices, indices } = Net::through(&Samples::of(self, &grid));
        Mesh::new(self.shaded(&vertices, &grid, reaches), indices)
    }

    /// The skin's vertices, at `places` in the cells of `grid`, their
    /// occlusion judged at `reaches` metres.
    fn shaded(
        &self,
        places: &[(Cell, Vector3<f32>)],
        grid: &Grid,
        reaches: [f32; OCCLUSION_REACH.len()],
    ) -> Vec<Vertex> {
        let sight = reaches.into_iter().fold(0.0, f32::max);
        let tract = |place: usize| low_corner(places[place].0, TRACT_CELLS);
        let block = |place: usize| low_corner(places[place].0, BLOCK);
        let shaded_block = |form: &Nearby, in_block: &[usize]| -> Vec<(usize, Vertex)> {
            let region = grid.region_round(block(in_block[0]), BLOCK);
            let near = |reach| form.near(&region.widened(reach)).0;
            let shading = Shading {
                at: near(0.0),
                around: reaches.map(|reach| (reach, near(reach))),
                whole: self,
                step: 0.5 * grid.h,
            };
            let vertex = |&place: &usize| (place, shading.vertex(places[place].1));
            in_block.iter().map(vertex).collect()
        };

        // A tract of the grid at a time, and a block of that, as all in one
        // ask the same lumps.
        let mut by_block: Vec<usize> = (0..places.len()).collect();
        by_block.par_sort_by_key(|&place| (tract(place), block(place)));
        let mut shaded: Vec<(usize, Vertex)> = by_block
            .par_chunk_by(|&a, &b| tract(a) == tract(b))
            .flat_map(|in_tract| {
                let region = grid.region_round(tract(in_tract[0]), TRACT_CELLS);
                let (form, _) = self.near(&region.widened(sight));
                let blocks = in_tract.par_chunk_by(|&a, &b| block(a) == block(b));
                blocks
                    .flat_map_iter(|in_block| shaded_block(&form, in_block))
                    .collect::<Vec<_>>()
            })
            .collect();
        shaded.par_sort_unstable_by_key(|(place, _)| *place);
        shaded.into_iter().map(|(_, vertex)| vertex).collect()
    }
}

/// What the vertices in one place are shaded by.
struct Shading<'a> {
    /// The form as it is where they are.
    at: Nearby,
    /// How far along the normal their occlusion is judged, m, and the form
    /// as far round as that.
    around: [(f32, Nearby); OCCLUSION_REACH.len()],
    /// All of it: every lump has a share in their colours.
    whole: &'a Clay,
    /// How far to either side of a vertex the field's slope is taken, m.
    step: f32,
}

impl Shading<'_> {
    /// The skin's vertex at `pos`.
    fn vertex(&self, pos: Vector3<f32>) -> Vertex {
        let slope = |axis: Vector3<f32>| {
            self.at.distance(pos + axis * self.step) - self.at.distance(pos - axis * self.step)
        };
        let normal = Vector3::new(
            slope(Vector3::x()),
            slope(Vector3::y()),
            slope(Vector3::z()),
        )
        .try_normalize(1e-12)
        .unwrap_or_else(Vector3::y);
        // Open where the field grows as fast as the distance walked out
        // along the normal; closed in where something else is met on the
        // way.
        let mut closed = 0.0;
        let mut weight = 0.0;
        for (step, (reach, form)) in self.around.iter().enumerate() {
            let w = 0.5f32.powi(step as i32);
            let open = form.distance(pos + normal * *reach) / reach;
            closed += w * (1.0 - open).clamp(0.0, 1.0);
            weight += w;
        }
        let colour = self.whole.colour(pos);
        Vertex {
            pos,
            color: Vector4::new(colour.x, colour.y, colour.z, 1.0),
            tex_coords: Vector2::zeros(),
            normal,
            ao: 1.0 - (1.0 - OCCLUSION_FLOOR) * closed / weight,
        }
    }
}

impl Shape for Clay {
    /// Its skin, without specks smaller than [`SPECK_CELLS`] of its grain.
    fn mesh(&self) -> Mesh {
        self.skinned(self.spacing(), self.coarser)
            .without_specks(SPECK_CELLS * self.spacing())
    }
}

#[cfg(test)]
mod tests {
    use std::f32::consts::PI;

    use rustc_hash::FxHashMap;

    use super::super::form::tests::{everywhere, knotted};
    use super::super::{Lump, Relief};
    use super::*;

    const WHITE: (f32, f32, f32) = (1.0, 1.0, 1.0);

    /// The volume a closed mesh encloses.
    fn enclosed(mesh: &MeshPrimitive) -> f32 {
        let volumes = mesh.indices.chunks_exact(3).map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.vertices[i as usize].pos);
            a.dot(&b.cross(&c)) / 6.0
        });
        volumes.sum()
    }

    /// How many triangles share each edge of the mesh.
    fn sharing(mesh: &MeshPrimitive) -> Vec<u32> {
        let mut edges: FxHashMap<(u32, u32), u32> = FxHashMap::default();
        for t in mesh.indices.chunks_exact(3) {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *edges.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
        edges.into_values().collect()
    }

    /// Whether every edge of the mesh is shared by exactly two triangles.
    fn closed(mesh: &MeshPrimitive) -> bool {
        let sharing = sharing(mesh);
        !sharing.is_empty() && sharing.iter().all(|shared| *shared == 2)
    }

    /// Whether the mesh has no open edge. Where two sheets of surface pass
    /// through one cell they share its vertex, and an edge there is shared
    /// by four triangles: sealed, though not a simple surface.
    fn watertight(mesh: &MeshPrimitive) -> bool {
        let sharing = sharing(mesh);
        !sharing.is_empty() && sharing.iter().all(|shared| shared % 2 == 0)
    }

    #[test]
    fn a_ball_skins_as_a_closed_sphere_facing_out() {
        let ball = Clay::new(0.0).add(Lump::ball(0.5, (1.0, 2.0, 3.0)), WHITE);
        let mesh = ball.skin(0.02, MaterialId(0));
        assert!(closed(&mesh));
        let volume = enclosed(&mesh);
        let sphere = 4.0 / 3.0 * PI * 0.5f32.powi(3);
        assert!(
            (volume / sphere - 1.0).abs() < 0.01,
            "{volume} m³ of {sphere}"
        );
        let centre = Vector3::new(1.0, 2.0, 3.0);
        for vertex in &mesh.vertices {
            let out = (vertex.pos - centre).normalize();
            assert!(
                vertex.normal.dot(&out) > 0.99,
                "a normal looks {:?}",
                vertex.normal
            );
            assert!(
                (vertex.ao - 1.0).abs() < 0.05,
                "open ground shaded {}",
                vertex.ao
            );
        }
    }

    #[test]
    fn a_skin_is_shaded_as_the_whole_form_would_shade_it() {
        let clay = knotted();
        let grain = 0.02;
        let whole = Shading {
            at: everywhere(clay.clone()),
            around: OCCLUSION_REACH.map(|cells| (cells * grain, everywhere(clay.clone()))),
            whole: &clay,
            step: 0.5 * grain,
        };
        let mesh = clay.skinned(grain, Detail::FINEST);
        assert!(mesh.vertices.len() > 1000);
        let mut shaded = 0;
        for vertex in &mesh.vertices {
            let expected = whole.vertex(vertex.pos);
            let bits = |v: &Vertex| {
                let [x, y, z] = [v.normal.x, v.normal.y, v.normal.z].map(f32::to_bits);
                (x, y, z, v.ao.to_bits())
            };
            assert_eq!(bits(vertex), bits(&expected), "at {:?}", vertex.pos);
            shaded += usize::from(vertex.ao < 0.9);
        }
        assert!(shaded > 100, "only {shaded} vertices in any shade");
    }

    #[test]
    fn two_lumps_blend_into_one_closed_skin_with_a_shaded_waist() {
        let form = Clay::new(0.08)
            .add(Lump::ball(0.3, (0.0, 0.0, 0.0)), (1.0, 0.0, 0.0))
            .add(Lump::ball(0.3, (0.5, 0.0, 0.0)), (0.0, 0.0, 1.0));
        let mesh = form.skin(0.015, MaterialId(0));
        assert!(closed(&mesh));
        // Merely overlapping, the two would meet in a crease 0.166 m from
        // their axis. Blended, the waist is fuller than that.
        let waist_girth = mesh
            .vertices
            .iter()
            .filter(|v| (v.pos.x - 0.25).abs() < 0.01)
            .map(|v| v.pos.yz().norm())
            .fold(f32::MAX, f32::min);
        assert!(waist_girth > 0.175, "a waist {waist_girth} m thick");
        // Red at one end, blue at the other, and the waist between them in
        // shade.
        let end = |x: f32| {
            let nearest = mesh
                .vertices
                .iter()
                .min_by(|a, b| (a.pos.x - x).abs().total_cmp(&(b.pos.x - x).abs()));
            *nearest.unwrap()
        };
        assert!(end(-0.3).color.x > 0.95 && end(0.8).color.z > 0.95);
        let waist = mesh
            .vertices
            .iter()
            .filter(|v| (v.pos.x - 0.25).abs() < 0.02)
            .map(|v| v.ao)
            .fold(1.0, f32::min);
        assert!(waist < 0.9, "the waist is lit {waist}");
    }

    #[test]
    fn a_hollow_form_cut_open_shows_its_inside() {
        let whole = Clay::new(0.0).add(Lump::ball(0.4, (0.0, 0.0, 0.0)), WHITE);
        let shell = whole
            .clone()
            .hollow(0.03)
            .cut(Lump::ball(0.2, (0.0, 0.4, 0.0)), 0.01);
        let mesh = shell.skin(0.01, MaterialId(0));
        assert!(closed(&mesh));
        // A shell holds far less than the ball it was.
        assert!(enclosed(&mesh) < 0.3 * enclosed(&whole.skin(0.01, MaterialId(0))));
        // Nothing is left where the cut went, and the inside wall is there.
        assert!(mesh
            .vertices
            .iter()
            .all(|v| (v.pos - Vector3::y() * 0.4).norm() > 0.18));
        let inner = mesh
            .vertices
            .iter()
            .filter(|v| v.pos.norm() < 0.385)
            .count();
        assert!(inner > mesh.vertices.len() / 4, "no inside wall");
    }

    #[test]
    fn a_piece_kept_within_a_lump_meets_the_rest_cut_from_it_face_to_face() {
        let whole = Clay::new(0.0).add(Lump::ball(0.4, (0.0, 0.0, 0.0)), WHITE);
        let keeper = Lump::ball(0.25, (0.4, 0.0, 0.0));
        let piece = whole.clone().within(keeper).skin(0.01, MaterialId(0));
        let rest = whole.clone().cut(keeper, 0.0).skin(0.01, MaterialId(0));
        assert!(closed(&piece));
        assert!(closed(&rest));
        // Only what is in both, and skinned from no bigger a grid than it.
        assert!(piece
            .vertices
            .iter()
            .all(|v| v.pos.norm() < 0.41 && (v.pos - Vector3::x() * 0.4).norm() < 0.26));
        assert!(piece.vertices.len() < rest.vertices.len());
        // Together they hold what the whole did.
        let full = enclosed(&whole.skin(0.01, MaterialId(0)));
        let parts = enclosed(&piece) + enclosed(&rest);
        assert!((parts - full).abs() < 0.01 * full, "{parts} against {full}");
    }

    #[test]
    fn folds_stand_out_of_the_surface_they_are_raised_on() {
        let smooth = Clay::new(0.0).add(Lump::ball(0.4, (0.0, 0.0, 0.0)), WHITE);
        let folded = smooth.clone().relief(Relief::Folds {
            along: Vector3::y(),
            frequency: 12.0,
            depth: 0.02,
            seed: 3,
        });
        let mesh = folded.skin(0.01, MaterialId(0));
        assert!(watertight(&mesh));
        let radii: Vec<f32> = mesh.vertices.iter().map(|v| v.pos.norm()).collect();
        let (low, high) = radii
            .iter()
            .fold((f32::MAX, f32::MIN), |(lo, hi), r| (lo.min(*r), hi.max(*r)));
        assert!(high - low > 0.02, "folds only {} m deep", high - low);
        assert!(high < 0.43 && low > 0.37);
    }

    #[test]
    fn rings_only_raise_the_surface_and_no_further_than_their_depth() {
        let ringed = Clay::new(0.0)
            .add(Lump::ball(0.4, (0.0, 0.0, 0.0)), WHITE)
            .relief(Relief::Rings {
                about: Vector3::new(0.0, 0.4, 0.0),
                spacing: 0.06,
                depth: 0.012,
                seed: 5,
            });
        let mesh = ringed.skin(0.008, MaterialId(0));
        assert!(watertight(&mesh));
        let radii: Vec<f32> = mesh.vertices.iter().map(|v| v.pos.norm()).collect();
        let (low, high) = radii
            .iter()
            .fold((f32::MAX, f32::MIN), |(lo, hi), r| (lo.min(*r), hi.max(*r)));
        assert!(low > 0.395, "a ring sinks to {low}");
        assert!((0.406..0.416).contains(&high), "the proudest stands {high}");
    }
}
