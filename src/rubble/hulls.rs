//! What a boulder collides as: a hull round what is drawn of each of its cells.
//!
//! ```text
//!   a piece's cells ──▶ each one's share of the piece's mesh, cut out of it
//!                         └─▶ `HullFitter::wrap_triangles`: a hull round that
//!                               └─▶ `Ground::clear`: cut back off the ground
//!                       while there is room for more hulls, the cell whose
//!                       hull swells most past its samples, or that is too
//!                       long and thin for one, is halved
//! ```
//!
//! Hulls stand in from what is drawn by `inset`, so a boulder starts clear of
//! the ground it broke from, whose new surface lies where its break face does.

use nalgebra::{Point3, UnitQuaternion, Vector3};
use rayon::prelude::*;

use super::cells::{Cell, CellCut, MAX_HULLS};
use super::clearance::{BrokenFrom, Ground};
use crate::collision::hull_split::Plane;
use crate::collision::{ConvexHull, Triangle};
use crate::fit::{cut_triangles, HullFitter, HullLimits, Tolerance};
use crate::terrain::{FragmentMesh, Occupancy};

/// How near a hull of rubble keeps to what is drawn, where it can. Rubble is
/// shaped in the blast's own frame, and is seen among other rubble.
const ROUGH: Tolerance = Tolerance {
    proud: 0.04,
    sunk: 0.04,
};
/// The fewest samples a swollen cell is halved across.
const HALVED_OVER: usize = 3;

/// One convex piece of a boulder's collision shape.
#[derive(Debug, Clone)]
pub struct BoulderHull {
    /// The hull round its own centre, on the lattice's axes, in metres.
    pub hull: ConvexHull,
    /// Where its centre was in the world at the blast.
    pub centre: Point3<f32>,
}

/// A boulder's collision shape: one hull at least.
#[derive(Debug, Clone)]
pub struct BoulderHulls {
    pub hulls: Vec<BoulderHull>,
    /// Turns the lattice's axes, which every hull is on, into the world's.
    pub rotation: UnitQuaternion<f32>,
}

impl BoulderHulls {
    /// Total volume of the hulls, in m³.
    pub fn volume(&self) -> f32 {
        self.hulls.iter().map(|h| h.hull.compute_volume()).sum()
    }

    /// Puts each hull's centre, where a body takes its weight to be, at its
    /// centre of volume, the hull staying where it is.
    pub fn centre(&mut self) {
        for piece in &mut self.hulls {
            let centroid = piece.hull.centroid();
            piece.hull = piece.hull.translated(-centroid);
            piece.centre += self.rotation * centroid;
        }
    }
}

/// How hulls are wrapped round cells.
#[derive(Debug, Clone, Copy)]
pub struct HullWrapper {
    /// How far hulls stand in from what is drawn, m.
    pub inset: f32,
    /// Most hulls one body is given.
    pub max_hulls: usize,
    /// A cell is halved while its hull's volume is more than this many times
    /// its samples' and there is room for another.
    pub max_overcover: f32,
    /// Halves are kept if their hulls have less than this share of the whole's
    /// volume: what is drawn of a thin cell is more than its samples fill, and
    /// halving it gains nothing.
    pub worth_keeping: f32,
    /// How many corners a hull may have.
    pub limits: HullLimits,
}

impl Default for HullWrapper {
    fn default() -> Self {
        Self {
            inset: 0.01,
            max_hulls: MAX_HULLS,
            max_overcover: 1.3,
            worth_keeping: 0.9,
            limits: HullLimits::MOVING,
        }
    }
}

impl HullWrapper {
    /// The hulls of a piece drawn as `mesh`, whose samples are `occupancy`,
    /// divided into `cells`, all clear of what it was `broken_from`. `None` if
    /// it is too thin for any hull.
    pub fn wrap(
        &self,
        cells: Vec<Cell>,
        mesh: &FragmentMesh,
        occupancy: &Occupancy,
        broken_from: &BrokenFrom,
    ) -> Option<BoulderHulls> {
        let look = Look::new(mesh, occupancy, broken_from, self.inset);
        let fitter = HullFitter::new(self.limits);
        let hull_of = |triangles| self.hull_round(&fitter, triangles, &look);
        let mut wrapped: Vec<Wrapped> = cells
            .into_par_iter()
            .map(|cell| Wrapped::new(hull_of(look.share_of(&cell)), cell))
            .collect();
        while wrapped.len() < self.max_hulls {
            let worst = wrapped
                .iter()
                .enumerate()
                .filter_map(|(index, w)| Some((index, self.worth_halving(w, occupancy.spacing())?)))
                .max_by(|a, b| a.1.total_cmp(&b.1));
            let Some((index, _)) = worst else {
                break;
            };
            let halves = wrapped[index]
                .cell
                .clone()
                .halves()
                .map(|half| Wrapped::new(hull_of(look.share_of(&half)), half));
            let halved: f32 = halves.iter().map(|half| half.volume).sum();
            let whole = &mut wrapped[index];
            if whole.hull.is_some() && halved > self.worth_keeping * whole.volume {
                whole.settled = true;
            } else {
                wrapped.swap_remove(index);
                wrapped.extend(halves);
            }
        }
        let mut hulls: Vec<BoulderHull> = wrapped.into_iter().filter_map(|w| w.hull).collect();
        if hulls.is_empty() {
            hulls.extend(hull_of(look.triangles.clone()));
        }
        (!hulls.is_empty()).then(|| BoulderHulls {
            hulls,
            rotation: occupancy.rotation(),
        })
    }

    /// How much halving a cell is worth, if it is at all: the volume of its
    /// hull past what its samples fill, or everything, for a sheet so long for
    /// its thickness that it has no hull.
    fn worth_halving(&self, wrapped: &Wrapped, spacing: f32) -> Option<f32> {
        let long = wrapped.cell.longest_span();
        if wrapped.hull.is_none() {
            return (long >= 2).then_some(f32::INFINITY);
        }
        let solid = wrapped.cell.samples.len() as f32 * spacing.powi(3);
        let swollen = wrapped.volume > self.max_overcover * solid;
        (swollen && long >= HALVED_OVER && !wrapped.settled).then_some(wrapped.volume - solid)
    }

    /// The hull round `triangles`, part of `look`, clear of the ground.
    /// `None` if they are too thin to be one.
    fn hull_round(
        &self,
        fitter: &HullFitter,
        triangles: Vec<Triangle>,
        look: &Look,
    ) -> Option<BoulderHull> {
        let wrapped = fitter.wrap_triangles(triangles, ROUGH)?;
        let centre = wrapped.frame.translation.vector;
        let hull = look
            .ground
            .clear((*wrapped.hull).clone(), centre, self.inset);
        Some(BoulderHull {
            hull,
            centre: look.origin + look.rotation * centre,
        })
    }
}

/// A cell and the hull round what is drawn of it.
struct Wrapped {
    cell: Cell,
    /// `None` if the cell is too thin for one.
    hull: Option<BoulderHull>,
    /// The hull's, m³.
    volume: f32,
    /// Whether halving it was tried and took nothing off.
    settled: bool,
}

impl Wrapped {
    fn new(hull: Option<BoulderHull>, cell: Cell) -> Self {
        Self {
            volume: hull.as_ref().map_or(0.0, |h| h.hull.compute_volume()),
            cell,
            hull,
            settled: false,
        }
    }
}

/// What is drawn of a piece, stood in from its surface, and the ground round
/// it: about its mesh's origin, on its lattice's axes.
struct Look {
    triangles: Vec<Triangle>,
    ground: Ground,
    /// Where its lattice's first sample is.
    first: Vector3<f32>,
    spacing: f32,
    origin: Point3<f32>,
    rotation: UnitQuaternion<f32>,
}

impl Look {
    fn new(
        mesh: &FragmentMesh,
        occupancy: &Occupancy,
        broken_from: &BrokenFrom,
        inset: f32,
    ) -> Self {
        let rotation = occupancy.rotation();
        let place = |p: Point3<f32>| rotation.inverse_transform_vector(&(p - mesh.origin));
        let at: Vec<Point3<f32>> = mesh
            .vertices
            .iter()
            .map(|v| rotation.inverse_transform_vector(&(v.pos - v.normal * inset)))
            .map(Point3::from)
            .collect();
        Self {
            triangles: mesh
                .indices
                .chunks_exact(3)
                .map(|t| Triangle::new(at[t[0] as usize], at[t[1] as usize], at[t[2] as usize]))
                .collect(),
            ground: broken_from.round(mesh, place),
            first: place(occupancy.world_position(Vector3::zeros())),
            spacing: occupancy.spacing(),
            origin: mesh.origin,
            rotation,
        }
    }

    /// What is drawn of `cell`: the triangles within its cuts, cut along them.
    fn share_of(&self, cell: &Cell) -> Vec<Triangle> {
        // Its samples' surface is within a voxel of them. Further along a cut
        // lies a strip of other cells', bulging through it.
        let [lo, hi] = cell.span();
        let (lo, hi) = (lo.map(|i| i as f32 - 1.0), hi.map(|i| i as f32 + 1.0));
        let along = |axis: usize, index: f32| self.first[axis] + index * self.spacing;
        let near = |t: &&Triangle| {
            let (a, b, c) = (t.v0.coords, t.v1.coords, t.v2.coords);
            let (low, high) = (a.inf(&b).inf(&c), a.sup(&b).sup(&c));
            (0..3).all(|axis| {
                high[axis] >= along(axis, lo[axis]) && low[axis] <= along(axis, hi[axis])
            })
        };
        let ends = (0..3).flat_map(|axis| {
            [(lo[axis], false), (hi[axis], true)].map(|(at, below)| CellCut { axis, at, below })
        });
        let mut own: Vec<Triangle> = self.triangles.iter().filter(near).copied().collect();
        for cut in cell.cuts.iter().copied().chain(ends) {
            let plane = Plane {
                normal: Vector3::ith(cut.axis, 1.0),
                offset: along(cut.axis, cut.at),
            };
            let (above, below) = cut_triangles(&own, &plane);
            own = if cut.below { below } else { above };
        }
        own
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Isometry3, Translation3};

    use super::*;
    use crate::collision::convex_hull::cube_hull;
    use crate::rubble::cells::{CellShaper, Forbidden, Shape};
    use crate::terrain::{Fragment, VoxelMaterial};

    const SPACING: f32 = 0.5;

    fn fragment(reach: f32, shape: impl Fn(Vector3<f32>) -> f32) -> Fragment {
        let pose = Isometry3::from_parts(
            Translation3::new(13.0, -2.0, 47.0),
            UnitQuaternion::from_euler_angles(0.0, 0.7, 0.0),
        );
        Fragment::shaped(VoxelMaterial::Rock, SPACING, reach, pose, shape).expect("it has samples")
    }

    /// `fragment`'s hulls and what is drawn of it.
    fn wrapped(fragment: &Fragment) -> (BoulderHulls, FragmentMesh) {
        let occupancy = fragment.occupancy();
        let forbidden = Forbidden::of(&occupancy);
        let shape = CellShaper::default().shape(&occupancy, &forbidden, fragment.surface());
        let Shape::Whole(cells) = shape else {
            panic!("too intricate for one body");
        };
        let mesh = fragment.mesh();
        let broken_from = BrokenFrom::new(fragment.occupancy());
        let hulls = HullWrapper::default()
            .wrap(cells, &mesh, &occupancy, &broken_from)
            .expect("it has hulls");
        (hulls, mesh)
    }

    /// How far `point` is outside the hull it is least outside of, m.
    fn outside(hulls: &BoulderHulls, point: Point3<f32>) -> f32 {
        hulls
            .hulls
            .iter()
            .map(|h| {
                let at = hulls.rotation.inverse_transform_vector(&(point - h.centre));
                h.hull
                    .faces
                    .iter()
                    .map(|face| {
                        let on = h.hull.vertices[face.vertex_indices[0] as usize];
                        face.normal.dot(&(at - on))
                    })
                    .fold(f32::MIN, f32::max)
            })
            .fold(f32::MAX, f32::min)
    }

    #[test]
    fn a_hull_cut_back_is_centred_where_it_lies() {
        let mut hull = cube_hull(Vector3::repeat(1.0));
        hull = hull.translated(Vector3::new(0.3, 0.0, 0.0));
        let mut hulls = BoulderHulls {
            hulls: vec![BoulderHull {
                hull,
                centre: Point3::new(5.0, 0.0, 0.0),
            }],
            rotation: UnitQuaternion::from_euler_angles(0.0, std::f32::consts::FRAC_PI_2, 0.0),
        };
        hulls.centre();
        let piece = &hulls.hulls[0];
        assert!(piece.hull.centroid().norm() < 1e-5);
        assert!((piece.centre - Point3::new(5.0, 0.0, -0.3)).norm() < 1e-5);
    }

    #[test]
    fn a_ball_is_one_hull_close_to_what_is_drawn() {
        let ball = fragment(3.0, |p| p.norm() - 2.0);
        let (hulls, mesh) = wrapped(&ball);
        assert_eq!(hulls.hulls.len(), 1);
        for vertex in &mesh.vertices {
            let out = outside(&hulls, mesh.origin + vertex.pos);
            assert!(out < 0.2 * 2.0, "drawn {out} m outside its hull");
        }
        let solid = 4.0 / 3.0 * std::f32::consts::PI * 2.0f32.powi(3);
        // An icosahedron's twelve corners hold 60% of the ball round them.
        let held = hulls.volume() / solid;
        assert!((0.6..1.0).contains(&held), "holds {held} of the ball");
    }

    /// An L's arms, one hull each side of where it turns, leave the corner
    /// between them open.
    #[test]
    fn an_l_is_not_filled_in() {
        let arm = |p: Vector3<f32>, half: Vector3<f32>| (p.abs() - half).max();
        let l = fragment(5.0, |p| {
            arm(p + Vector3::new(3.0, 0.0, 0.0), Vector3::new(0.8, 4.0, 0.8)).min(arm(
                p + Vector3::new(0.0, 3.2, 0.0),
                Vector3::new(3.8, 0.8, 0.8),
            ))
        });
        let (hulls, mesh) = wrapped(&l);
        assert!(hulls.hulls.len() >= 2);
        let turn = UnitQuaternion::from_euler_angles(0.0, 0.7, 0.0);
        let corner = Point3::new(13.0, -2.0, 47.0) + turn * Vector3::new(0.0, 0.0, 0.0);
        assert!(outside(&hulls, corner) > 1.0, "{}", outside(&hulls, corner));
        for vertex in &mesh.vertices {
            assert!(outside(&hulls, mesh.origin + vertex.pos) < 0.2);
        }
    }

    /// What is drawn of a thin column is more than its samples fill, and halving
    /// it would not change that.
    #[test]
    fn a_thin_column_is_left_one_hull() {
        let column = fragment(6.0, |p| (p.abs() - Vector3::new(0.3, 5.0, 0.3)).max());
        let (hulls, _) = wrapped(&column);
        assert_eq!(hulls.hulls.len(), 1);
    }

    /// A plank too long for its thickness to be one hull is several, and none
    /// of it goes without.
    #[test]
    fn a_long_thin_plank_is_halved_until_it_has_hulls() {
        let plank = fragment(10.0, |p| (p.abs() - Vector3::new(0.8, 0.13, 9.0)).max());
        let (hulls, mesh) = wrapped(&plank);
        assert!(hulls.hulls.len() >= 2);
        for vertex in &mesh.vertices {
            let out = outside(&hulls, mesh.origin + vertex.pos);
            assert!(out < 0.1, "drawn {out} m outside its hulls");
        }
    }

    /// A leaf of rock thinner than a hull may be has none.
    #[test]
    fn a_sliver_has_no_hull_or_one_that_holds() {
        let sliver = fragment(4.0, |p| {
            (p.y.abs() - 0.03).max(Vector3::new(p.x, 0.0, p.z).norm() - 3.5)
        });
        let occupancy = sliver.occupancy();
        let shape =
            CellShaper::default().shape(&occupancy, &Forbidden::of(&occupancy), sliver.surface());
        let Shape::Whole(cells) = shape else {
            panic!("too intricate for one body");
        };
        let broken_from = BrokenFrom::new(sliver.occupancy());
        let hulls = HullWrapper::default().wrap(cells, &sliver.mesh(), &occupancy, &broken_from);
        assert!(hulls.is_none_or(|h| h.volume() > 0.0));
    }
}
