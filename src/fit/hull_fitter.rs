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

use nalgebra::{Isometry3, Point3, Translation3, Vector3};

use super::drawn::Drawn;
use super::fitter::{Fitted, Fitter, Tolerance};
use super::gauge::{gauge, proud};
use super::hull::{extremes, Corners};
use super::lump::Lump;
use super::shapes::Shapes;
use crate::baked::{self, write_triangles, Words};
use crate::collision::hull_split::Plane;
use crate::collision::ConvexHull;
use crate::collision::ConvexShape;
use crate::collision::Triangle;
use crate::physics::ColliderDesc;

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

    /// One hull round everything `drawn`, of no more corners than the
    /// limit, with nothing cut and nothing gauged: what a cell already cut
    /// small enough for one hull collides as, made in the milliseconds a
    /// spawn has for each of a hundred. `None` if what is drawn encloses
    /// nothing a collider takes.
    ///
    /// Whether one hull does fit is the cutter's to see to, and the
    /// catalogue gauge's to check: [`Fitter::fit`] measures, and costs a
    /// hundred times this.
    pub fn wrap(&self, drawn: &Drawn, tolerance: Tolerance) -> Option<Wrapped> {
        self.wrap_triangles(drawn.triangles().to_vec(), tolerance)
    }

    /// [`Self::wrap`] round bare triangles, which need not be closed: a share
    /// of a surface has the same hull whether its cuts are walled or not.
    pub fn wrap_triangles(
        &self,
        triangles: Vec<Triangle>,
        tolerance: Tolerance,
    ) -> Option<Wrapped> {
        let corners = Lump { triangles }.corners();
        let (hull, left_out) = Corners::round(&corners, self.limits.corners, sunk_aim(tolerance))?;
        let (frame, hull) = hull.collider()?;
        let (frame, hull) = about_its_weight(frame, &hull);
        Some(Wrapped {
            frame,
            hull,
            left_out,
        })
    }
}

/// `hull` at `frame` as it is handed out: the same hull where it was, its
/// frame's origin at its centre of volume, where a body takes a collider's
/// weight to be. The fitter works about its corners' middle, and its choices
/// are not to move with this.
fn about_its_weight(frame: Isometry3<f32>, hull: &ConvexHull) -> (Isometry3<f32>, Arc<ConvexHull>) {
    let centroid = hull.centroid();
    (
        frame * Translation3::from(centroid),
        Arc::new(hull.translated(-centroid)),
    )
}

/// One hull round a look, not gauged against it.
#[derive(Debug, Clone)]
pub struct Wrapped {
    /// Where the hull is, in the frame of what was drawn.
    pub frame: Isometry3<f32>,
    pub hull: Arc<ConvexHull>,
    /// How far a drawn corner stands over a face of it, m: what the limit
    /// on corners left out.
    pub left_out: f32,
}

impl Wrapped {
    /// A collider of it, placed.
    pub fn collider(&self) -> ColliderDesc {
        ColliderDesc::convex_hull(self.hull.clone())
            .offset_translation(self.frame.translation.vector)
            .offset_rotation(self.frame.rotation)
    }

    /// The hull in the frame of what was drawn.
    pub fn in_place(&self) -> ConvexHull {
        self.hull.translated(self.frame.translation.vector)
    }
}

/// How far a hull's corners are chosen to leave the rest standing over
/// its faces, m.
fn sunk_aim(tolerance: Tolerance) -> f32 {
    SUNK_AIM * tolerance.sunk
}

impl Fitter for HullFitter {
    /// As kept on disk, if it is.
    fn fit(&self, drawn: &Drawn, tolerance: Tolerance) -> Fitted {
        baked::kept(
            "hulls",
            |words| {
                self.limits.hulls.write(words);
                self.limits.corners.write(words);
                tolerance.write(words);
                write_triangles(drawn.triangles(), words);
            },
            || self.fitted(drawn, tolerance),
        )
    }
}

impl HullFitter {
    fn fitted(&self, drawn: &Drawn, tolerance: Tolerance) -> Fitted {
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
            .map(|piece| about_its_weight(piece.frame, &piece.collider))
            .collect();
        let shapes = Shapes::new(
            hulls
                .iter()
                .map(|(frame, hull)| (*frame, ConvexShape::Hull { hull: hull.clone() })),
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
            ConvexShape::Hull {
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
    /// stand over its faces.
    fn hull(&self, corners: &[Vector3<f32>]) -> Option<(Corners, f32)> {
        Corners::round(corners, self.limits.corners, sunk_aim(self.tolerance))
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
    /// adds the least hull; or, if no two make a hull as one, drops the
    /// least of them.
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
                    continue;
                }
                let Some(one) = self.piece(first.lump.with(&second.lump)) else {
                    continue;
                };
                let allowed_proud = self.tolerance.proud.max(first.proud).max(second.proud);
                let allowed_out = sunk_aim(self.tolerance)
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
            match joined {
                Some((a, b, one)) => {
                    // `b` is the later of the two, so taking it out first
                    // leaves `a` where it was.
                    pieces.swap_remove(b);
                    pieces.swap_remove(a);
                    pieces.push(one);
                }
                // No two of them make a hull as one (far apart and small,
                // their hull would be a needle): the limit holds, and the
                // least of them goes without, which the fit then says.
                None if over => {
                    let least = (0..pieces.len())
                        .min_by(|&a, &b| pieces[a].volume.total_cmp(&pieces[b].volume))
                        .expect("more pieces than the limit");
                    pieces.swap_remove(least);
                }
                None => return,
            }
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
    use nalgebra::UnitQuaternion;

    use super::*;
    use crate::baked::Reader;
    use crate::collision::convex_hull::MAX_HULL_VERTICES;
    use crate::fit::box_triangles;

    /// Corners crowded at one end draw their mean that way, and not the
    /// weight of what they hold.
    #[test]
    fn a_hull_is_handed_out_about_its_weight_and_not_its_corners_middle() {
        let mut triangles =
            box_triangles(Point3::new(-1.0, -0.5, -0.5), Point3::new(1.0, 0.5, 0.5));
        let tip = Point3::new(1.2, 0.0, 0.0);
        let ring: Vec<Point3<f32>> = (0..12)
            .map(|k| {
                let turn = k as f32 * std::f32::consts::TAU / 12.0;
                Point3::new(1.0, 0.3 * turn.cos(), 0.3 * turn.sin())
            })
            .collect();
        for k in 0..12 {
            triangles.push(Triangle::new(ring[k], ring[(k + 1) % 12], tip));
        }
        let wrapped = HullFitter::new(HullLimits::MOVING)
            .wrap_triangles(triangles, Tolerance::STANDING)
            .expect("it is a hull");
        let centroid = wrapped.hull.centroid();
        assert!(centroid.norm() < 1e-4, "{centroid:?}");
        assert!(
            wrapped.frame.translation.vector.x < 0.1,
            "{:?}",
            wrapped.frame
        );
    }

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

    /// A ball drawn in `around` by `down` facets, each corner
    /// `radius(turn, tilt)` from its middle.
    fn ball(around: usize, down: usize, radius: impl Fn(f32, f32) -> f32) -> Drawn {
        let at = |i: usize, j: usize| {
            let turn = std::f32::consts::TAU * (i % around) as f32 / around as f32;
            let tilt = std::f32::consts::PI * j as f32 / down as f32;
            Point3::new(tilt.sin() * turn.cos(), tilt.cos(), tilt.sin() * turn.sin())
                * radius(turn, tilt)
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
        drawn
    }

    #[test]
    fn a_round_thing_is_sunk_by_what_its_corners_leave_out() {
        let drawn = ball(32, 16, |_, _| 1.0);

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

    #[test]
    fn a_wrap_is_the_one_hull_a_fit_of_one_hull_makes_and_says_what_it_left_out() {
        let limits = HullLimits {
            hulls: 1,
            corners: 24,
        };
        let drawn = ball(24, 12, |_, _| 1.0);
        let fitter = HullFitter::new(limits);
        let wrapped = fitter
            .wrap(&drawn, Tolerance::STANDING)
            .expect("a ball has a hull");
        let fitted = fitter.fit(&drawn, Tolerance::STANDING);
        assert_eq!(wrapped.hull.vertices, fitted.hulls[0].1.vertices);
        assert_eq!(wrapped.frame, fitted.hulls[0].0);
        // What it says it left out is under what the gauge finds sunk, and
        // most of it: a corner's height over a face understates how far it
        // is from the hull.
        assert!(
            wrapped.left_out <= fitted.fit.sunk + 1e-4 && wrapped.left_out > 0.5 * fitted.fit.sunk,
            "left out {} of {:?}",
            wrapped.left_out,
            fitted.fit
        );

        // An L is wrapped all the same: one hull, bridging its hollow.
        let wrapped = fitter
            .wrap(&an_l(), Tolerance::STANDING)
            .expect("an L has a hull");
        assert!(wrapped.left_out < 1e-4, "{}", wrapped.left_out);
        // And a card is not.
        let card = boxes(&[([0.0, 0.0, 0.0], [1.0, 1.0, 0.001])]);
        assert!(fitter.wrap(&card, Tolerance::STANDING).is_none());
    }

    #[test]
    fn a_low_pyramid_gets_its_hull_though_no_seed_direction_finds_its_peak() {
        let peak = Point3::new(0.0, 0.3, 0.0);
        let base = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
            .map(|(x, z)| Point3::new(x, 0.0, z));
        let mut triangles = vec![
            Triangle::new(base[0], base[1], base[2]),
            Triangle::new(base[0], base[2], base[3]),
        ];
        for k in 0..4 {
            triangles.push(Triangle::new(base[(k + 1) % 4], base[k], peak));
        }
        let drawn = Drawn::new(triangles);
        assert_eq!(drawn.open_edges(), 0);
        let fitted = HullFitter::default().fit(&drawn, Tolerance::STANDING);
        assert_eq!(fitted.hulls.len(), 1);
        assert_eq!(fitted.hulls[0].1.vertices.len(), 5);
        assert!(Tolerance::STANDING.holds(&fitted.fit), "{:?}", fitted.fit);
    }

    #[test]
    fn a_card_at_a_slant_gets_no_hull_and_the_fit_says_so() {
        let turn = UnitQuaternion::from_euler_angles(0.4, 0.2, 0.9);
        let corner = |x: f32, z: f32| turn * Point3::new(x, 0.0, z);
        let [a, b, c, d] = [
            corner(0.0, 0.0),
            corner(1.0, 0.0),
            corner(1.0, 2.0),
            corner(0.0, 2.0),
        ];
        // Both its sides, which share its four corners.
        let drawn = Drawn::new(vec![
            Triangle::new(a, b, c),
            Triangle::new(a, c, d),
            Triangle::new(a, c, b),
            Triangle::new(a, d, c),
        ]);
        let fitted = HullFitter::default().fit(&drawn, Tolerance::STANDING);
        assert!(fitted.hulls.is_empty());
        assert!(!Tolerance::STANDING.holds(&fitted.fit), "{:?}", fitted.fit);
    }

    #[test]
    fn blocks_that_fit_as_one_are_joined_though_a_pair_that_does_not_adds_less() {
        // Two pebbles far apart add less hull, joined, than the two blocks
        // do, and far more than a skin over the pebbles: they are tried
        // first and are no reason to leave the blocks apart.
        let drawn = boxes(&[
            ([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]),
            ([10.05, 0.0, 0.0], [20.05, 10.0, 10.0]),
            ([100.0, 0.0, 0.0], [100.1, 0.1, 0.1]),
            ([103.0, 0.0, 0.0], [103.1, 0.1, 0.1]),
        ]);
        let loose = Tolerance {
            proud: 0.1,
            sunk: 0.1,
        };
        let fitted = HullFitter::default().fit(&drawn, loose);
        assert_eq!(fitted.hulls.len(), 3);
    }

    #[test]
    fn lumps_that_make_no_hull_as_one_keep_the_limit_and_the_fit_says_what_went_without() {
        // Two small cubes 10 m apart: a hull round both would be a needle.
        let drawn = boxes(&[
            ([0.0, 0.0, 0.0], [0.1, 0.1, 0.1]),
            ([10.0, 0.0, 0.0], [10.1, 0.1, 0.1]),
        ]);
        let fitted = HullFitter::new(HullLimits {
            hulls: 1,
            ..HullLimits::MOVING
        })
        .fit(&drawn, Tolerance::STANDING);
        assert_eq!(fitted.hulls.len(), 1);
        assert!(fitted.fit.sunk > 9.0, "{:?}", fitted.fit);
    }

    #[test]
    fn a_hull_asked_for_more_corners_than_a_collider_takes_has_as_many_as_it_takes() {
        let drawn = ball(48, 24, |_, _| 1.0);
        let fitted = HullFitter::new(HullLimits {
            hulls: 1,
            corners: 500,
        })
        .fit(&drawn, Tolerance::STANDING);
        assert_eq!(fitted.hulls.len(), 1);
        assert_eq!(fitted.hulls[0].1.vertices.len(), MAX_HULL_VERTICES);
    }

    #[test]
    fn a_waisted_thing_at_a_slant_is_cut_at_its_waist_and_no_lump_goes_without() {
        // Two lobes about an axis square to none of the cuts' fixed planes,
        // 1 m out at their ends and 0.4 m at the waist between them: round,
        // so its cuts leave lumps with slivers along their rims.
        let axis = Vector3::new(1.0, 2.0, 3.0).normalize();
        let drawn = ball(32, 16, |turn, tilt| {
            let way = Vector3::new(tilt.sin() * turn.cos(), tilt.cos(), tilt.sin() * turn.sin());
            0.4 + 0.6 * way.dot(&axis).powi(2)
        });
        let one = HullFitter::new(HullLimits {
            hulls: 1,
            ..HullLimits::MOVING
        })
        .fit(&drawn, Tolerance::STANDING);
        assert!(one.fit.proud > 0.05, "{:?}", one.fit);

        let fitted = HullFitter::default().fit(&drawn, Tolerance::STANDING);
        assert!(fitted.hulls.len() > 1 && fitted.hulls.len() <= HullLimits::MOVING.hulls);
        assert!(fitted.fit.proud < 0.25 * one.fit.proud, "{:?}", fitted.fit);
        assert!(fitted.fit.sunk <= one.fit.sunk, "{:?}", fitted.fit);
    }

    /// All a hull works out for itself included, or what stands on a kept
    /// fit would not stand as on the one made.
    #[test]
    fn a_fit_is_read_as_it_was_written() {
        for drawn in [an_l(), ball(48, 24, |_, _| 1.0)] {
            let fitted = HullFitter::default().fit(&drawn, Tolerance::STANDING);
            let mut words = Vec::new();
            fitted.write(&mut words);
            let mut reader = Reader::new(&words);
            let read = Fitted::read(&mut reader).unwrap();
            assert!(reader.is_done());
            assert_eq!(format!("{fitted:?}"), format!("{read:?}"));
        }
    }
}
