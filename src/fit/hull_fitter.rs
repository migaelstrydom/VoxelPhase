//! The default fitter: convex hulls of what is drawn, cut apart where one
//! hull would bridge a hollow.
//!
//! ```text
//!   Drawn ──▶ lumps that hang together ──▶ a hull each, of few corners
//!                 ▲                              │ gauge: proud?
//!                 └── the worst cut in two ◀─────┘
//!             then: hulls that fit as one, joined
//! ```

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, Vector3};

use super::drawn::Drawn;
use super::fitter::{Fitted, Fitter, Tolerance};
use super::gauge::{gauge, proud};
use super::hull::{extremes, Corners};
use super::lump::Lump;
use super::shapes::Shapes;
use crate::collision::hull_split::Plane;
use crate::collision::ConvexHull;
use crate::physics::ColliderShape;

/// How many directions a hull's first corners are the extremes along.
const SEED_DIRECTIONS: usize = 14;
/// How many directions the corners a cut is judged by are the extremes
/// along: enough that a hull of them has nearly its lump's volume.
const OUTLINE_DIRECTIONS: usize = 64;
/// The share of the sunk tolerance a hull's corners are chosen to leave:
/// the rest is for what a corner's height over a face understates of its
/// distance from the hull.
const SUNK_AIM: f32 = 0.5;
/// How many planes a cut is tried along that hold the line from the drawn
/// surface out to the hull's worst point.
const PLANES_THROUGH_WORST: usize = 6;
/// How nearly as far out as another a corner is, m, to be as far out.
const OUT_AS_FAR: f32 = 1e-5;
/// The least a cut must take off its lump's hull, as a share of its
/// volume, to be worth a hull: over what a hull of an outline's few
/// corners understates of its lump.
const LEAST_GAIN: f32 = 0.002;
/// How near the least hull a cut leaves another cut's must be, as a share
/// of it, for the one that leaves fewer pieces to be taken instead.
const AS_GOOD: f32 = 0.005;

/// What bounds the hulls of one fit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HullLimits {
    /// Most hulls a fit may be: every one is tested against whatever
    /// comes near the body.
    pub hulls: usize,
    /// Most corners a hull may have: what two hulls cost to test grows
    /// with the corners of both.
    pub corners: usize,
}

impl HullLimits {
    /// For a body that moves: 16 hulls of 24 corners.
    pub const MOVING: Self = Self {
        hulls: 16,
        corners: 24,
    };
}

impl Default for HullLimits {
    fn default() -> Self {
        Self::MOVING
    }
}

/// Fits convex hulls: one to each lump of what is drawn, the hull that
/// stands furthest outside the drawn surface cut in two until none stands
/// out past the tolerance or the limits run out, and hulls that fit as
/// one joined.
#[derive(Debug, Clone, Copy, Default)]
pub struct HullFitter {
    pub limits: HullLimits,
}

impl HullFitter {
    pub fn new(limits: HullLimits) -> Self {
        Self { limits }
    }
}

impl Fitter for HullFitter {
    fn fit(&self, drawn: &Drawn, tolerance: Tolerance) -> Fitted {
        let fitting = Fitting {
            drawn,
            tolerance,
            limits: self.limits,
        };
        let mut pieces: Vec<Piece> = Lump::pieces(drawn.triangles().to_vec())
            .into_iter()
            .filter_map(|lump| fitting.piece(lump))
            .collect();
        fitting.join(&mut pieces);
        fitting.cut(&mut pieces);
        fitting.join(&mut pieces);

        let hulls: Vec<(Isometry3<f32>, Arc<ConvexHull>)> = pieces
            .into_iter()
            .map(|piece| (piece.frame, piece.collider))
            .collect();
        let shapes = Shapes::new(
            hulls
                .iter()
                .map(|(frame, hull)| (*frame, ColliderShape::ConvexHull { hull: hull.clone() })),
        );
        Fitted {
            fit: gauge(drawn, &shapes, tolerance.spacing()),
            hulls,
        }
    }
}

/// A lump of what is drawn and the hull fitted to it.
struct Piece {
    lump: Lump,
    /// The few of the lump's corners a cut or a joining is judged by.
    outline: Vec<Vector3<f32>>,
    /// The volume of the outline's hull, m³.
    volume: f32,
    /// The hull as a collider, and its frame in the drawn frame.
    collider: Arc<ConvexHull>,
    frame: Isometry3<f32>,
    /// How far the hull stands outside everything drawn, m, where, and
    /// the way the hull faces there.
    proud: f32,
    worst: Point3<f32>,
    facing: Vector3<f32>,
    /// How far a corner of the lump stands over a face of the hull, m:
    /// what the limit on corners left out.
    left_out: f32,
    /// Whether no cut of it is worth a hull.
    settled: bool,
}

/// One fit under way: what is fitted, how closely, and within what.
struct Fitting<'a> {
    drawn: &'a Drawn,
    tolerance: Tolerance,
    limits: HullLimits,
}

impl Fitting<'_> {
    /// How far apart surfaces are sampled while fitting: coarser than the
    /// last gauge, which says how it came out.
    fn spacing(&self) -> f32 {
        2.0 * self.tolerance.spacing()
    }

    /// `lump` with a hull fitted to it; `None` if it encloses no volume or
    /// its hull is too thin to collide.
    fn piece(&self, lump: Lump) -> Option<Piece> {
        let corners = lump.corners();
        let outline = extremes(&corners, OUTLINE_DIRECTIONS);
        let volume = Corners::of(&outline)?.volume();
        let (hull, left_out) = self.hull(&corners)?;
        let (frame, collider) = hull.collider()?;
        let collider = Arc::new(collider);
        let shape = Shapes::new([(
            frame,
            ColliderShape::ConvexHull {
                hull: collider.clone(),
            },
        )]);
        let (proud, worst) = proud(self.drawn, &shape, self.spacing());
        let facing = hull.facing(worst.coords);
        Some(Piece {
            lump,
            outline,
            volume,
            collider,
            frame,
            proud,
            worst,
            facing,
            left_out,
            settled: false,
        })
    }

    /// A hull of no more of `corners` than the limit, and how far the rest
    /// stand over its faces: the extremes along a few directions, then
    /// whichever corner stands furthest out, until none stands out by more
    /// than the aim or the limit is met.
    fn hull(&self, corners: &[Vector3<f32>]) -> Option<(Corners, f32)> {
        let limit = self.limits.corners.max(4);
        let aim = SUNK_AIM * self.tolerance.sunk;
        // Of corners as far out as each other, as all on a flat side over
        // a face are, the one furthest from the hull's middle: that one is
        // a corner of the side, and the rest lie on it.
        let furthest = |hull: &Corners| {
            let middle = hull.middle();
            corners
                .iter()
                .map(|&corner| (hull.outside(corner), corner))
                .max_by(|a, b| {
                    let level = (a.0 - b.0).abs() <= OUT_AS_FAR;
                    if level {
                        (a.1 - middle).norm().total_cmp(&(b.1 - middle).norm())
                    } else {
                        a.0.total_cmp(&b.0)
                    }
                })
                .expect("a hull has corners")
        };
        let mut hull = Corners::of(&extremes(corners, SEED_DIRECTIONS.min(limit)))?;
        loop {
            let (out, corner) = furthest(&hull);
            if out <= aim || hull.at.len() >= limit {
                return Some((hull, out.max(0.0)));
            }
            let mut wider = hull.at.clone();
            wider.push(corner);
            match Corners::of(&wider) {
                // A corner the hull would not keep is no way forward.
                Some(next) if next.at.len() <= limit && next.outside(corner) < 0.5 * out => {
                    hull = next;
                }
                _ => return Some((hull, out)),
            }
        }
    }

    /// Whether a piece is as good as the tolerance asks.
    fn fits(&self, piece: &Piece) -> bool {
        piece.proud <= self.tolerance.proud
    }

    /// Cuts the piece that stands furthest out in two, again and again,
    /// until every piece fits, none is worth cutting or the hulls run out.
    fn cut(&self, pieces: &mut Vec<Piece>) {
        while pieces.len() < self.limits.hulls {
            let worst = pieces
                .iter()
                .enumerate()
                .filter(|(_, piece)| !piece.settled && !self.fits(piece))
                .max_by(|a, b| a.1.proud.total_cmp(&b.1.proud))
                .map(|(index, _)| index);
            let Some(worst) = worst else {
                return;
            };
            let room = self.limits.hulls - pieces.len() + 1;
            match self.halves(&pieces[worst], room) {
                Some(halves) => {
                    pieces.swap_remove(worst);
                    pieces.extend(halves);
                }
                None => pieces[worst].settled = true,
            }
        }
    }

    /// `piece` cut along the plane that leaves the least hull, into no more
    /// than `room` pieces; `None` if no cut is worth it.
    ///
    /// Every plane tried passes through the bottom of the hollow the hull
    /// bridges: the drawn point straight in under the hull's worst point.
    fn halves(&self, piece: &Piece, room: usize) -> Option<Vec<Piece>> {
        let under = piece
            .lump
            .first_met(piece.worst, -piece.facing)
            .or_else(|| piece.lump.nearest(piece.worst))?;
        let out = (piece.worst - under).try_normalize(f32::EPSILON);
        let mut cuts: Vec<(f32, Vec<Lump>)> = cut_normals(out)
            .filter_map(|normal| {
                let (front, back) = piece.lump.cut(&Plane::through(under.coords, normal));
                if front.is_empty() || back.is_empty() || front.len() + back.len() > room {
                    return None;
                }
                let lumps: Vec<Lump> = front.into_iter().chain(back).collect();
                let volume = lumps
                    .iter()
                    .map(|lump| {
                        let hull = Corners::of(&extremes(&lump.corners(), OUTLINE_DIRECTIONS))?;
                        hull.collider().map(|_| hull.volume())
                    })
                    .sum::<Option<f32>>()?;
                Some((volume, lumps))
            })
            .collect();
        let least = cuts.iter().map(|cut| cut.0).min_by(f32::total_cmp)?;
        if least > (1.0 - LEAST_GAIN) * piece.volume {
            return None;
        }
        // Of the cuts as good as the best, the one into the fewest pieces.
        cuts.retain(|cut| cut.0 <= (1.0 + AS_GOOD) * least);
        let (_, lumps) = cuts
            .into_iter()
            .min_by(|a, b| a.1.len().cmp(&b.1.len()).then(a.0.total_cmp(&b.0)))?;
        lumps.into_iter().map(|lump| self.piece(lump)).collect()
    }

    /// Joins pieces whose hull as one fits no worse than they do apart, and
    /// then, while there are more than the limit, the two whose joining
    /// adds the least hull.
    fn join(&self, pieces: &mut Vec<Piece>) {
        // Pairs already found not to fit as one, by their hulls.
        let mut refused: Vec<(Arc<ConvexHull>, Arc<ConvexHull>)> = Vec::new();
        loop {
            let over = pieces.len() > self.limits.hulls;
            let mut pairs: Vec<(f32, usize, usize)> = Vec::new();
            for a in 0..pieces.len() {
                for b in a + 1..pieces.len() {
                    let known = refused.iter().any(|(x, y)| {
                        Arc::ptr_eq(x, &pieces[a].collider) && Arc::ptr_eq(y, &pieces[b].collider)
                    });
                    if known && !over {
                        continue;
                    }
                    if let Some(added) = added_by_joining(&pieces[a], &pieces[b]) {
                        pairs.push((added, a, b));
                    }
                }
            }
            pairs.sort_by(|x, y| x.0.total_cmp(&y.0));
            let mut joined = None;
            for &(added, a, b) in &pairs {
                let (first, second) = (&pieces[a], &pieces[b]);
                // A skin as thick as the tolerance over both: more than
                // that added cannot fit.
                let skin = self.tolerance.proud
                    * (first.collider.surface_area() + second.collider.surface_area());
                if added > skin {
                    break;
                }
                let Some(one) = self.piece(first.lump.with(&second.lump)) else {
                    continue;
                };
                let allowed_proud = self.tolerance.proud.max(first.proud).max(second.proud);
                let allowed_out = (SUNK_AIM * self.tolerance.sunk)
                    .max(first.left_out)
                    .max(second.left_out);
                if one.proud <= allowed_proud && one.left_out <= allowed_out {
                    joined = Some((a, b, one));
                    break;
                }
                refused.push((first.collider.clone(), second.collider.clone()));
            }
            if joined.is_none() && over {
                joined = pairs.iter().find_map(|&(_, a, b)| {
                    let one = self.piece(pieces[a].lump.with(&pieces[b].lump))?;
                    Some((a, b, one))
                });
            }
            let Some((a, b, one)) = joined else {
                return;
            };
            // `b` is the later of the two, so taking it out first leaves
            // `a` where it was.
            pieces.swap_remove(b);
            pieces.swap_remove(a);
            pieces.push(one);
        }
    }
}

/// How much more hull two pieces are as one than apart, m³; `None` if
/// their corners together enclose no volume.
fn added_by_joining(a: &Piece, b: &Piece) -> Option<f32> {
    let both: Vec<Vector3<f32>> = a.outline.iter().chain(&b.outline).copied().collect();
    let one = Corners::of(&extremes(&both, OUTLINE_DIRECTIONS))?;
    Some(one.volume() - a.volume - b.volume)
}

/// The normals of the planes a cut is tried along: across each axis, each
/// diagonal of a cube's faces and of the cube, and, where the way `out` from
/// the drawn surface to the hull's worst point is known, planes holding it.
fn cut_normals(out: Option<Vector3<f32>>) -> impl Iterator<Item = Vector3<f32>> {
    const FIXED: [[f32; 3]; 13] = [
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 1.0, 0.0],
        [1.0, -1.0, 0.0],
        [1.0, 0.0, 1.0],
        [1.0, 0.0, -1.0],
        [0.0, 1.0, 1.0],
        [0.0, 1.0, -1.0],
        [1.0, 1.0, 1.0],
        [1.0, 1.0, -1.0],
        [1.0, -1.0, 1.0],
        [1.0, -1.0, -1.0],
    ];
    let holding = out.into_iter().flat_map(|out| {
        // Two directions square to `out` and to each other.
        let aside = if out.x.abs() < 0.9 {
            Vector3::x()
        } else {
            Vector3::y()
        };
        let first = out.cross(&aside).normalize();
        let second = out.cross(&first);
        (0..PLANES_THROUGH_WORST).map(move |k| {
            let turn = std::f32::consts::PI * k as f32 / PLANES_THROUGH_WORST as f32;
            first * turn.cos() + second * turn.sin()
        })
    });
    FIXED
        .into_iter()
        .map(|normal| Vector3::from(normal).normalize())
        .chain(holding)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::Triangle;
    use crate::fit::box_triangles;

    fn boxes(spans: &[([f32; 3], [f32; 3])]) -> Drawn {
        let triangles: Vec<Triangle> = spans
            .iter()
            .flat_map(|&(low, high)| box_triangles(low.into(), high.into()))
            .collect();
        Drawn::new(triangles)
    }

    /// An L of two posts, each 1 by 1 in section and 3 long, sharing the
    /// cube at the origin's corner, drawn as one closed surface.
    fn an_l() -> Drawn {
        let corner = |x: f32, y: f32| Point3::new(x, y, 0.0);
        let outline = [
            corner(0.0, 0.0),
            corner(3.0, 0.0),
            corner(3.0, 1.0),
            corner(1.0, 1.0),
            corner(1.0, 3.0),
            corner(0.0, 3.0),
        ];
        let up = Vector3::new(0.0, 0.0, 1.0);
        let mut triangles = Vec::new();
        for i in 0..6 {
            let (a, b) = (outline[i], outline[(i + 1) % 6]);
            triangles.push(Triangle::new(a, b, b + up));
            triangles.push(Triangle::new(a, b + up, a + up));
        }
        // The L's two faces, as fans that stay inside it.
        for fan in [[0usize, 1, 2, 3], [0, 3, 4, 5]] {
            for k in 1..3 {
                let (a, b, c) = (outline[fan[0]], outline[fan[k]], outline[fan[k + 1]]);
                triangles.push(Triangle::new(a, c, b));
                triangles.push(Triangle::new(a + up, b + up, c + up));
            }
        }
        let drawn = Drawn::new(triangles);
        assert_eq!(drawn.open_edges(), 0);
        drawn
    }

    #[test]
    fn a_box_is_fitted_by_one_hull_of_its_corners() {
        let drawn = boxes(&[([0.0, 0.0, 0.0], [1.0, 2.0, 3.0])]);
        let fitted = HullFitter::default().fit(&drawn, Tolerance::STANDING);
        assert_eq!(fitted.hulls.len(), 1);
        assert_eq!(fitted.hulls[0].1.vertices.len(), 8);
        assert!(
            fitted.fit.proud < 1e-4 && fitted.fit.sunk < 1e-4,
            "{:?}",
            fitted.fit
        );
    }

    #[test]
    fn one_hull_round_an_l_bridges_its_hollow_and_two_do_not() {
        let drawn = an_l();
        let one = HullFitter::new(HullLimits {
            hulls: 1,
            ..HullLimits::MOVING
        })
        .fit(&drawn, Tolerance::STANDING);
        assert_eq!(one.hulls.len(), 1);
        // The hull's face from one arm's end to the other's passes 1 m
        // from each arm's inner face.
        assert!((one.fit.proud - 1.0).abs() < 0.02, "{:?}", one.fit);

        let fitted = HullFitter::default().fit(&drawn, Tolerance::STANDING);
        assert_eq!(fitted.hulls.len(), 2);
        assert!(Tolerance::STANDING.holds(&fitted.fit), "{:?}", fitted.fit);
    }

    #[test]
    fn lumps_apart_get_a_hull_each_and_lumps_that_fit_as_one_are_joined() {
        let apart = boxes(&[
            ([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]),
            ([3.0, 0.0, 0.0], [4.0, 1.0, 1.0]),
        ]);
        let fitted = HullFitter::default().fit(&apart, Tolerance::STANDING);
        assert_eq!(fitted.hulls.len(), 2);
        assert!(Tolerance::STANDING.holds(&fitted.fit), "{:?}", fitted.fit);

        // Two boxes run into each other end to end are one box.
        let through = boxes(&[
            ([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]),
            ([0.5, 0.0, 0.0], [2.0, 1.0, 1.0]),
        ]);
        let fitted = HullFitter::default().fit(&through, Tolerance::STANDING);
        assert_eq!(fitted.hulls.len(), 1);
        assert!(Tolerance::STANDING.holds(&fitted.fit), "{:?}", fitted.fit);
    }

    #[test]
    fn more_lumps_than_hulls_are_joined_and_the_fit_says_what_that_cost() {
        let apart = boxes(&[
            ([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]),
            ([3.0, 0.0, 0.0], [4.0, 1.0, 1.0]),
        ]);
        let fitted = HullFitter::new(HullLimits {
            hulls: 1,
            ..HullLimits::MOVING
        })
        .fit(&apart, Tolerance::STANDING);
        assert_eq!(fitted.hulls.len(), 1);
        assert!((fitted.fit.proud - 1.0).abs() < 0.02, "{:?}", fitted.fit);
    }

    #[test]
    fn a_round_thing_is_sunk_by_what_its_corners_leave_out() {
        // A ball of 1 m, drawn in 32 by 16 facets.
        let (around, down) = (32, 16);
        let at = |i: usize, j: usize| {
            let turn = std::f32::consts::TAU * i as f32 / around as f32;
            let tilt = std::f32::consts::PI * j as f32 / down as f32;
            Point3::new(tilt.sin() * turn.cos(), tilt.cos(), tilt.sin() * turn.sin())
        };
        let mut triangles = Vec::new();
        for i in 0..around {
            for j in 0..down {
                let [a, b, c, d] = [at(i, j), at(i, j + 1), at(i + 1, j + 1), at(i + 1, j)];
                triangles.extend([Triangle::new(a, c, b), Triangle::new(a, d, c)]);
            }
        }
        let drawn = Drawn::new(triangles);
        assert_eq!(drawn.open_edges(), 0);

        let few = HullFitter::default().fit(&drawn, Tolerance::STANDING);
        assert_eq!(few.hulls.len(), 1);
        assert_eq!(few.hulls[0].1.vertices.len(), 24);
        assert!(few.fit.proud < 1e-3, "{:?}", few.fit);
        assert!(few.fit.sunk > Tolerance::STANDING.sunk, "{:?}", few.fit);

        let many = HullFitter::new(HullLimits {
            hulls: 1,
            corners: 128,
        })
        .fit(&drawn, Tolerance::STANDING);
        assert!(many.hulls[0].1.vertices.len() > 24);
        assert!(many.fit.proud < 1e-3, "{:?}", many.fit);
        assert!(many.fit.sunk < 0.5 * few.fit.sunk, "{:?}", many.fit);
    }
}
