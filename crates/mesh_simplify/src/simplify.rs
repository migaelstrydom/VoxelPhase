//! What a caller gives and gets: a mesh, how far to reduce it, and the
//! triangles left.

use crate::collapse::Collapser;
use crate::topology::Topology;

/// A triangle mesh: positions, attributes laid out vertex by vertex, and
/// triangles as three indices each.
#[derive(Clone, Copy, Debug)]
pub struct Mesh<'a> {
    pub positions: &'a [[f32; 3]],
    /// Each vertex's attributes (colour, texture coordinates, normal, ...),
    /// as many per vertex as [`Options::attribute_weights`] has weights.
    /// Vertices at one position whose attributes differ are a seam, which
    /// is kept.
    pub attributes: &'a [f32],
    pub indices: &'a [u32],
}

/// How far to reduce a mesh, and what to weigh.
#[derive(Clone, Debug)]
pub struct Options {
    /// Stop once this many triangles are left.
    pub target_triangles: usize,
    /// Stop before a collapse whose error would be larger, in the mesh's
    /// own units.
    pub max_error: f32,
    /// How much each attribute counts against moving the surface: an
    /// attribute that is off by one counts as much as the surface moved
    /// `weight` times the mesh's extent. Zero to keep an attribute's seams
    /// without minding how it blurs.
    pub attribute_weights: Vec<f32>,
    /// Keep every border point where it is.
    pub lock_border: bool,
    /// Where among a vertex's attributes its normal is, if it has one: the
    /// three from here. No collapse leaves a triangle facing away from a
    /// corner's normal, which would shade it as if from inside.
    pub normals: Option<usize>,
}

impl Options {
    /// Down to `target_triangles`, however much error that takes, minding no
    /// attributes.
    pub fn to_triangles(target_triangles: usize) -> Self {
        Self {
            target_triangles,
            max_error: f32::INFINITY,
            attribute_weights: Vec::new(),
            lock_border: false,
            normals: None,
        }
    }

    /// No further than `max_error`.
    pub fn max_error(mut self, max_error: f32) -> Self {
        self.max_error = max_error;
        self
    }

    /// Weighing its attributes by `weights`, one per attribute.
    pub fn attribute_weights(mut self, weights: Vec<f32>) -> Self {
        self.attribute_weights = weights;
        self
    }

    /// Keeping its borders where they are.
    pub fn lock_border(mut self) -> Self {
        self.lock_border = true;
        self
    }

    /// With each vertex's normal its attributes `at..at + 3`.
    pub fn normals_at(mut self, at: usize) -> Self {
        self.normals = Some(at);
        self
    }
}

/// A mesh reduced.
#[derive(Clone, Debug, PartialEq)]
pub struct Simplified {
    /// The triangles left, as indices into the vertices given.
    pub indices: Vec<u32>,
    /// The largest error of any collapse made, in the mesh's units: a
    /// quadric estimate (a root mean square distance to the planes about
    /// each point), not a bound.
    pub error: f32,
}

/// `mesh` reduced by collapsing edges, cheapest first, until `options` say
/// to stop or no collapse is left that keeps its topology, seams and
/// borders and turns no triangle over.
pub fn simplify(mesh: &Mesh, options: &Options) -> Simplified {
    let [simplified] = simplify_to_errors(mesh, options, [options.max_error]);
    simplified
}

/// `mesh` reduced as [`simplify`] would reduce it to each of `max_errors`,
/// which rise, in place of `options`' own: in one pass, the collapses made
/// for one error being the first of those made for the next.
pub fn simplify_to_errors<const N: usize>(
    mesh: &Mesh,
    options: &Options,
    max_errors: [f32; N],
) -> [Simplified; N] {
    assert!(
        max_errors.is_sorted(),
        "errors that rise, not {max_errors:?}"
    );
    let count = options.attribute_weights.len();
    assert!(
        options.normals.is_none_or(|at| at + 3 <= count),
        "a normal is three attributes"
    );
    assert_eq!(
        mesh.attributes.len(),
        mesh.positions.len() * count,
        "one attribute per weight per vertex"
    );
    let topology = Topology::new(mesh, count, options.lock_border);
    let mut collapser = Collapser::new(
        topology,
        mesh.attributes,
        &options.attribute_weights,
        options.normals,
    );
    let extent = collapser.extent();
    max_errors.map(|max_error| {
        let limit = (max_error as f64 / extent).powi(2);
        collapser.run(options.target_triangles, limit);
        Simplified {
            indices: collapser.indices(),
            error: (collapser.worst.sqrt() * extent) as f32,
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_meshes::{
        border_edges, euler, grid, pieces, sphere, sphere_with_seam, torus, TestMesh,
    };

    fn reduce(mesh: &TestMesh, options: &Options) -> (TestMesh, Simplified) {
        let simplified = simplify(&mesh.view(), options);
        (mesh.with_indices(simplified.indices.clone()), simplified)
    }

    #[test]
    fn a_flat_grid_comes_down_to_two_triangles_for_nothing() {
        let flat = grid(12, |_, _| 0.0, |_, _| 0.0);
        let (left, simplified) = reduce(
            &flat,
            &Options::to_triangles(0)
                .max_error(1e-4)
                .attribute_weights(vec![0.0]),
        );
        assert_eq!(left.indices.len() / 3, 2);
        assert!(simplified.error < 1e-5, "error {}", simplified.error);
    }

    #[test]
    fn reduced_to_several_errors_at_once_it_is_as_reduced_to_each_alone() {
        let bumpy = grid(
            40,
            |x, y| 0.05 * (9.0 * x).sin() * (7.0 * y).cos(),
            |_, _| 0.0,
        );
        let options = Options::to_triangles(0).attribute_weights(vec![0.0]);
        let errors = [0.0005, 0.002, 0.008];
        let at_once = simplify_to_errors(&bumpy.view(), &options, errors);
        for (error, reduced) in errors.into_iter().zip(&at_once) {
            let alone = simplify(&bumpy.view(), &options.clone().max_error(error));
            assert_eq!(*reduced, alone, "to {error}");
        }
        assert!(at_once[2].indices.len() < at_once[0].indices.len());
    }

    #[test]
    fn a_sphere_keeps_its_topology_and_closes_however_far_it_is_reduced() {
        let ball = sphere(32, 16);
        let (left, _) = reduce(&ball, &Options::to_triangles(0));
        assert_eq!(euler(&left), 2);
        assert_eq!(border_edges(&left), 0);
        assert!(
            left.indices.len() / 3 <= 8,
            "{} triangles",
            left.indices.len() / 3
        );
    }

    #[test]
    fn a_sphere_cut_by_a_seam_stays_whole_along_it() {
        let ball = sphere_with_seam(32, 16);
        assert!(ball.seam_vertices() > 0);
        let (left, _) = reduce(
            &ball,
            &Options::to_triangles(100).attribute_weights(vec![0.0, 0.0]),
        );
        assert_eq!(border_edges(&left), 0, "the seam opened");
        assert_eq!(euler(&left), 2);
        assert!(left.indices.len() / 3 <= 100);
    }

    #[test]
    fn a_torus_keeps_its_hole() {
        let ring = torus(48, 24);
        let (left, _) = reduce(&ring, &Options::to_triangles(0));
        assert_eq!(euler(&left), 0);
        assert_eq!(border_edges(&left), 0);
        assert!(left.indices.len() / 3 < 100);
    }

    #[test]
    fn separate_pieces_stay_separate() {
        let two = sphere(16, 8).beside(&sphere(16, 8), [3.0, 0.0, 0.0]);
        let (left, _) = reduce(&two, &Options::to_triangles(0));
        assert_eq!(pieces(&left), 2);
        assert_eq!(euler(&left), 4);
    }

    #[test]
    fn a_tetrahedron_has_nothing_to_give() {
        let tetrahedron = TestMesh::new(
            vec![
                [1.0, 1.0, 1.0],
                [1.0, -1.0, -1.0],
                [-1.0, 1.0, -1.0],
                [-1.0, -1.0, 1.0],
            ],
            vec![0, 1, 2, 0, 3, 1, 0, 2, 3, 1, 3, 2],
        );
        let (left, _) = reduce(&tetrahedron, &Options::to_triangles(0));
        assert_eq!(left.indices.len(), 12);
    }

    #[test]
    fn a_grid_keeps_its_border_where_it_was() {
        let bumpy = grid(
            16,
            |x, z| 0.05 * (x * 9.0).sin() * (z * 7.0).cos(),
            |_, _| 0.0,
        );
        let (left, _) = reduce(
            &bumpy,
            &Options::to_triangles(0).attribute_weights(vec![0.0]),
        );
        assert_eq!(euler(&left), 1);
        let (all, _) = reduce(
            &bumpy,
            &Options::to_triangles(0)
                .attribute_weights(vec![0.0])
                .lock_border(),
        );
        assert!(
            all.indices.len() > left.indices.len(),
            "a locked border keeps more"
        );
    }

    #[test]
    fn no_triangle_is_left_facing_away_from_its_normals() {
        let mut ball = sphere(32, 16);
        let normals: Vec<f32> = ball.positions.iter().flat_map(|p| *p).collect();
        ball.attributes = normals;
        let options = Options::to_triangles(0)
            .attribute_weights(vec![0.0; 3])
            .normals_at(0);
        let (left, _) = reduce(&ball, &options);
        for t in left.indices.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|i| ball.positions[t[i] as usize]);
            let facing = cross3(sub3(b, a), sub3(c, a));
            for &corner in t {
                let normal = &ball.attributes[corner as usize * 3..corner as usize * 3 + 3];
                assert!(facing.iter().zip(normal).map(|(f, n)| f * n).sum::<f32>() > 0.0);
            }
        }
    }

    fn sub3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
        [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
    }

    fn cross3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    }

    #[test]
    fn error_is_held_to_what_was_asked() {
        let ball = sphere(64, 32);
        let rough = simplify(&ball.view(), &Options::to_triangles(0).max_error(0.01));
        let fine = simplify(&ball.view(), &Options::to_triangles(0).max_error(0.001));
        assert!(rough.error <= 0.01 && fine.error <= 0.001);
        assert!(fine.indices.len() > rough.indices.len());
        assert!(rough.indices.len() < ball.indices.len() / 4);
    }

    #[test]
    fn a_weighted_colour_edge_is_kept_where_an_unweighted_one_is_not() {
        let step = |x: f32, _: f32| if x < 0.5 { 0.0 } else { 1.0 };
        let flat = grid(12, |_, _| 0.0, step);
        let blind = simplify(
            &flat.view(),
            &Options::to_triangles(0)
                .max_error(1e-4)
                .attribute_weights(vec![0.0]),
        );
        let minding = simplify(
            &flat.view(),
            &Options::to_triangles(0)
                .max_error(1e-4)
                .attribute_weights(vec![1.0]),
        );
        assert_eq!(blind.indices.len() / 3, 2);
        assert!(
            minding.indices.len() / 3 > 4,
            "{}",
            minding.indices.len() / 3
        );
    }
}
