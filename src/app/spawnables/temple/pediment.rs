//! The pediments: a gable over each end, its field sunk behind a raking
//! cornice.
//!
//! ```text
//!              ╱▔╲            the raking cornice: a bar down each slope
//!          ╱▔  ⬟   ▔╲         front: the five Platonic solids, standing free
//!      ╱▔  ⬢       ◆  ▔╲      back:  Euclid's first proposition, in gilt
//!   ╱▔  ▲             ■  ▔╲   both on a lapis field
//! ```
//!
//! A gable is described with its foot at y 0, the columns' row along x, and
//! what faces out of the temple toward +z. The tympanum is the stone that
//! carries it; the bars and the solids are stones bonded to it, so a solid
//! knocked off a pediment rolls away whole.

use std::f32::consts::TAU;

use nalgebra::{Isometry3, Unit, UnitQuaternion, Vector2, Vector3};

use super::def::GILT;
use super::entablature::PAINTED;
use super::layout::TempleLayout;
use super::paint::LAPIS;
use super::piece::plain;
use crate::app::spawnables::masonry::{Solid, Stone};
use crate::app::spawnables::shared::gilt::GOLD;
use crate::geometry::PlatonicSolid;
use crate::rendering::colour::Colour;
use crate::shape::Sweep;

/// How much of a gable's depth the shelf the solids stand on may take: the
/// rest is the tympanum.
const DEEPEST_SHELF: f32 = 0.62;
/// How deep the field with Euclid's figure is sunk, as a share of the
/// columns' height.
const FIGURE_SUNK: f32 = 0.02;
/// The least depth of a bar of the raking cornice, as a share of its
/// length: the physics takes no hull thinner than a hundredth of it.
const THINNEST_BAR: f32 = 0.015;
/// Clear space round a solid, as a share of the field's height.
const CLEAR: f32 = 0.05;
/// How far a solid stands off the cornice, m: it is held by the tympanum,
/// and bears on nothing.
const OFF_FLOOR: f32 = 0.004;
/// Radius of the gilt rod down a solid's edges, m, and of the figure's
/// lines.
const EDGE: f32 = 0.013;
const LINE: f32 = 0.015;
/// How many circles stand in a row on each side of the figure, each
/// touching the one before, the base line and the slope.
const BESIDE: usize = 3;
/// Points round a circle of the figure.
const CIRCLE_POINTS: usize = 48;

/// Gold as a mesh's colour.
fn gold() -> Colour {
    Colour::new(GOLD.x, GOLD.y, GOLD.z, 1.0)
}

/// The triangle inside the raking cornice.
#[derive(Clone, Copy)]
struct Field {
    /// Half its base, and its height, m.
    half: f32,
    height: f32,
}

impl Field {
    /// The one inside a gable of the temple laid out as `lay`.
    fn of(lay: &TempleLayout) -> Self {
        let share = 1.0 - lay.raking_h / lay.pediment_h;
        Self {
            half: share * lay.eave_dist(),
            height: share * lay.pediment_h,
        }
    }

    /// How high it is `x` from its middle, m.
    fn height_at(&self, x: f32) -> f32 {
        self.height * (1.0 - x.abs() / self.half)
    }
}

/// A solid of the front pediment: which, how far from the middle as a share
/// of half the field's base, and how it is turned.
struct Figure {
    kind: PlatonicSolid,
    at: f32,
    /// The way in the solid's own frame that is turned down, then how far
    /// round it is turned, degrees.
    down: Vector3<f32>,
    yaw: f32,
}

/// The five, from the left: the cosmos in the middle, and smaller toward
/// the corners.
fn figures() -> [Figure; 5] {
    let face = |kind: PlatonicSolid| kind.polyhedron().face_normal(0);
    let figure = |kind, at, down, yaw| Figure {
        kind,
        at,
        down,
        yaw,
    };
    [
        figure(
            PlatonicSolid::Tetrahedron,
            -0.52,
            face(PlatonicSolid::Tetrahedron),
            20.0,
        ),
        figure(
            PlatonicSolid::Icosahedron,
            -0.29,
            face(PlatonicSolid::Icosahedron),
            10.0,
        ),
        figure(
            PlatonicSolid::Dodecahedron,
            0.0,
            face(PlatonicSolid::Dodecahedron),
            0.0,
        ),
        figure(PlatonicSolid::Octahedron, 0.29, -Vector3::y(), 25.0),
        figure(PlatonicSolid::Cube, 0.52, -Vector3::y(), 30.0),
    ]
}

impl Figure {
    /// It standing on the floor of `field` as big as fits there and no
    /// deeper than `deepest`, its nearest corner at `front`.
    fn standing(&self, field: Field, deepest: f32, front: f32) -> Solid {
        let stood = UnitQuaternion::rotation_between_axis(
            &Unit::new_normalize(self.down),
            &-Vector3::y_axis(),
        )
        .unwrap_or_else(|| UnitQuaternion::from_axis_angle(&Vector3::x_axis(), TAU / 2.0));
        let yaw = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), self.yaw.to_radians());
        let unit = Solid::of(self.kind.polyhedron()).turned(yaw * stood);
        let least = |axis: usize| {
            unit.corners()
                .iter()
                .map(|c| c[axis])
                .fold(f32::MAX, f32::min)
        };
        let most = |axis: usize| {
            unit.corners()
                .iter()
                .map(|c| c[axis])
                .fold(f32::MIN, f32::max)
        };
        let (foot, near) = (least(1), most(2));

        let x = self.at * field.half;
        let slope = field.height / field.half;
        // Under the slope on its own side; the middle one under both.
        let lean = (1.0 + slope * slope).sqrt();
        let room = field.height_at(x) - CLEAR * field.height - EDGE * lean;
        let radius = unit
            .corners()
            .iter()
            .map(|c| {
                let outward = if x == 0.0 {
                    c.x.abs()
                } else {
                    c.x * x.signum()
                };
                room / (c.y - foot + slope * outward)
            })
            .filter(|radius| *radius > 0.0)
            .fold(deepest / (near - least(2)), f32::min);
        unit.scaled(radius).moved(Vector3::new(
            x,
            OFF_FLOOR - radius * foot,
            front - radius * near,
        ))
    }
}

/// The stones of a gable whose field is sunk `sunk` behind its face: the
/// tympanum, `dressing` drawn on it, then the bars of the raking cornice.
fn gable(
    lay: &TempleLayout,
    sunk: f32,
    dressing: impl FnOnce(Stone, Field, f32) -> Stone,
) -> Vec<Stone> {
    let (half, height) = (lay.eave_dist(), lay.pediment_h);
    let (back, front) = (-lay.beam_depth, lay.gable_front());
    let face = front - sunk;
    let field = Field::of(lay);
    let triangle = |half: f32, height: f32| {
        [
            Vector2::new(-half, 0.0),
            Vector2::new(half, 0.0),
            Vector2::new(0.0, height),
        ]
    };

    let solid = Solid::prism(&triangle(half, height), back, face);
    let painted = Solid::prism(&triangle(field.half, field.height), face, face + PAINTED);
    let tympanum = plain(&solid).drawn(&painted, LAPIS).cracking();
    let bars = [-1.0_f32, 1.0].map(|side| {
        let profile = [
            Vector2::new(side * half, 0.0),
            Vector2::new(0.0, height),
            Vector2::new(0.0, field.height),
            Vector2::new(side * field.half, 0.0),
        ];
        plain(&Solid::prism(&profile, face, front))
    });
    [dressing(tympanum, field, face + PAINTED)]
        .into_iter()
        .chain(bars)
        .collect()
}

/// The front gable: the five solids standing on its cornice.
pub(super) fn solids_gable(lay: &TempleLayout) -> Vec<Stone> {
    let field = Field::of(lay);
    let front = lay.gable_front() - EDGE;
    let deepest = DEEPEST_SHELF * (lay.gable_front() + lay.beam_depth) - 2.0 * EDGE;
    let solids = figures().map(|figure| figure.standing(field, deepest, front));
    let back = solids
        .iter()
        .flat_map(|solid| solid.corners())
        .map(|corner| corner.z)
        .fold(f32::MAX, f32::min);

    let sunk = lay.gable_front() - back + EDGE + PAINTED;
    let mut stones = gable(lay, sunk, |tympanum, _, _| tympanum);
    stones.extend(solids.iter().zip(figures()).map(|(solid, figure)| {
        let corners = solid.corners();
        figure
            .kind
            .polyhedron()
            .edges()
            .into_iter()
            .fold(plain(solid), |stone, (a, b)| {
                let rod = Sweep::through(vec![(corners[a], EDGE), (corners[b], EDGE)])
                    .rings(1)
                    .sides(6)
                    .colour(gold());
                stone.dressed(rod, Isometry3::identity(), GILT)
            })
    }));
    stones
}

/// A circle on the back pediment.
#[derive(Clone, Copy)]
struct Circle {
    centre: Vector2<f32>,
    radius: f32,
}

impl Circle {
    fn points(&self) -> Vec<Vector2<f32>> {
        (0..CIRCLE_POINTS)
            .map(|i| {
                let angle = i as f32 / CIRCLE_POINTS as f32 * TAU;
                self.centre + self.radius * Vector2::new(angle.cos(), angle.sin())
            })
            .collect()
    }

    /// The next circle out from the middle in `field`: standing on the same
    /// line as this one, touching it and as far under the slope.
    fn next(&self, field: Field) -> Circle {
        let slope = field.height / field.half;
        let lean = (1.0 + slope * slope).sqrt();
        // Both stand on one line, so their middles are 2√(rR) apart across.
        // The slope above this one is met by a radius r where
        // r (1 + lean) + 2 slope √(rR) = R (1 + lean): a square in √r.
        let (a, b) = (1.0 + lean, slope * self.radius.sqrt());
        let root = ((b * b + a * a * self.radius).sqrt() - b) / a;
        let radius = root * root;
        let across = 2.0 * (radius * self.radius).sqrt();
        let foot = self.centre.y - self.radius;
        Circle {
            centre: Vector2::new(self.centre.x + across, foot + radius),
            radius,
        }
    }
}

/// The two circles of Euclid's first proposition as big as fit in `field`:
/// their middles a radius apart, each touching the base line and just clear
/// of the slope on its side.
fn first_proposition(field: Field) -> [Circle; 2] {
    let clear = CLEAR * field.height;
    let slope = field.height / field.half;
    let lean = (1.0 + slope * slope).sqrt();
    let radius = (field.height - clear * (1.0 + lean)) / (1.0 + lean + 0.5 * slope);
    [-0.5, 0.5].map(|x| Circle {
        centre: Vector2::new(x * radius, clear + radius),
        radius,
    })
}

/// The back gable: Euclid's first proposition, an equilateral triangle on
/// the line between two circles' middles, each circle through the other's;
/// and a row of circles dwindling into each corner.
pub(super) fn figure_gable(lay: &TempleLayout) -> Vec<Stone> {
    let sunk = (FIGURE_SUNK * lay.col_height).max(THINNEST_BAR * lay.eave_dist());
    gable(lay, sunk, |tympanum, field, face| {
        let on_face = |points: Vec<Vector2<f32>>| {
            let on = |p: Vector2<f32>| (Vector3::new(p.x, p.y, face), LINE);
            points.into_iter().map(on).collect::<Vec<_>>()
        };
        let [left, right] = first_proposition(field);
        let (a, b) = (left.centre, right.centre);
        let apex = Vector2::new(0.0, a.y + right.radius * 0.75_f32.sqrt());

        let row = std::iter::successors(Some(right), |circle| Some(circle.next(field)));
        let rings = row.take(1 + BESIDE).flat_map(|circle| {
            let across = Circle {
                centre: Vector2::new(-circle.centre.x, circle.centre.y),
                ..circle
            };
            [circle, across]
        });
        let rings = rings.map(|circle| Sweep::closed(on_face(circle.points())));
        let sides =
            [[a, b], [b, apex], [apex, a]].map(|side| Sweep::through(on_face(side.to_vec())));
        rings.chain(sides).fold(tympanum, |tympanum, line| {
            let line = line.rings(1).sides(8).colour(gold());
            tympanum.dressed(line, Isometry3::identity(), GILT)
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::spawnables::temple::TempleDef;

    fn field() -> Field {
        Field {
            half: 3.0,
            height: 0.72,
        }
    }

    /// How far `point` is under the slope of `field`, square to it.
    fn under(field: Field, point: Vector2<f32>) -> f32 {
        let slope = field.height / field.half;
        (field.height_at(point.x) - point.y) / (1.0 + slope * slope).sqrt()
    }

    #[test]
    fn the_circles_dwindle_touching_each_other_under_the_slope() {
        let field = field();
        let first = first_proposition(field)[1];
        let next = first.next(field);
        assert!(next.radius < first.radius);
        let apart = (next.centre - first.centre).norm();
        assert!((apart - first.radius - next.radius).abs() < 1e-4);
        let clear = under(field, first.centre) - first.radius;
        assert!((under(field, next.centre) - next.radius - clear).abs() < 1e-3);
    }

    #[test]
    fn the_solids_stand_clear_of_the_slope_and_of_each_other() {
        for front_columns in [2, 4, 6, 12] {
            let lay = TempleLayout::from_def(&TempleDef {
                pos: (0.0, 0.0, 0.0),
                column_height: 5.0,
                front_columns,
                side_columns: 5,
            });
            let field = Field::of(&lay);
            let mut reached = f32::MIN;
            for figure in figures() {
                let solid = figure.standing(field, 0.8, 0.0);
                let xs = || solid.corners().iter().map(|c| c.x);
                let left = xs().fold(f32::MAX, f32::min);
                assert!(
                    left > reached,
                    "{front_columns}: {:?} overlaps",
                    figure.kind
                );
                reached = xs().fold(f32::MIN, f32::max);
                for corner in solid.corners() {
                    assert!(under(field, corner.xy()) > EDGE, "{:?}", figure.kind);
                    assert!(corner.y > 0.0);
                }
            }
        }
    }
}
