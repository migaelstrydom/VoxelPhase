//! A sculpture's levels of detail, made from what was carved of it and
//! nothing else, so they are kept on disk by it (`crate::baked`).
//!
//! ```text
//!   Carving: every part's slots at their finest ─────────────▶ the finest level
//!      │     and, of shapes that make their own levels, each of those
//!      ▼ hashed
//!   baked::kept ─ there ─▶ the coarser levels
//!      └─ not ─▶ each part's slots simplified together from the level before
//!                (`simplify`; a part kept as it was if a slot would be lost),
//!                shaded as the finest is where its rounding is gone
//!                (`shading`), joined by the shapes that make their own ──▶
//!                measured against the finest ──▶ held back while the change
//!                to it shows (`seen`)
//! ```
//!
//! A change to what it answers needs [`baked::VERSION`](crate::baked::VERSION)
//! raised.

use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use super::carving::{Carving, Slots};
use super::seen::{sides, Change, Drawn};
use super::shading::shaded_as;
use super::simplify::simplified_together;
use crate::baked;
use crate::model::{Detail, Transform};
use crate::shape::measure::MeasuredAgainst;

/// How many times fewer triangles each level asks of the simplifier than
/// the level before has.
const REDUCTION: usize = 4;

/// The largest share of the level before's triangles a coarser level may
/// keep and still be worth having.
const MOST_KEPT: f32 = 0.75;

/// The most levels a sculpture has, the finest included.
const MOST_LEVELS: usize = 6;

/// The coarsest a level can be.
pub(super) const COARSEST: Detail = Detail::coarsened(MOST_LEVELS as u8 - 1);

/// How much a change of level may show, as [`Change::most`] says it: less
/// than is seen at a glance.
const SHOWS: f32 = 8.0;

/// How much farther off a level is held each time the change to it shows
/// more than that, and how many times at most.
const FARTHER: f32 = 1.3;
const MOST_HELD: usize = 7;

/// The sides a change of level is judged from: so many round, at each
/// height, degrees.
const ROUND: usize = 4;
const HEIGHTS: [f32; 2] = [-20.0, 30.0];

/// How much of a look is looked at, px across, in its middle: enough for all
/// of most looks where their levels change.
const ACROSS: usize = 450;

/// The sculpture made at one level of detail.
#[derive(Serialize, Deserialize)]
pub(super) struct Level {
    pub(super) parts: Vec<LevelPart>,
    /// How far it strays from the finest, m, or more if the change to it
    /// would show where that is a pixel.
    pub(super) deviation: f32,
}

impl Level {
    /// As it is drawn to be looked at (`seen`).
    pub(super) fn drawn(&self) -> Vec<Drawn<'_>> {
        self.parts
            .iter()
            .flat_map(|part| {
                let placed = part.transform.to_matrix();
                part.meshes.iter().map(move |(slot, mesh)| Drawn {
                    placed,
                    slot: slot.0,
                    mesh,
                })
            })
            .collect()
    }
}

/// How far `level` should be said to stray for the change to it, from the
/// one of `finer` (finest first) drawn until then, not to show: how far it
/// does, or more, so that it is first drawn from farther off.
fn held_back<'a>(finer: impl DoubleEndedIterator<Item = &'a Level>, level: &Level) -> f32 {
    let mut strays = level.deviation;
    let Some(before) = finer.rev().find(|finer| finer.deviation < strays) else {
        return strays;
    };
    let (before, after) = (before.drawn(), level.drawn());
    // Only the sides it still shows from are looked at again from farther off.
    let mut showing: Vec<(f32, f32)> = sides(ROUND, &HEIGHTS, 0.0).collect();
    for _ in 0..MOST_HELD {
        showing = showing
            .into_par_iter()
            .filter(|&side| Change::seen(&before, &after, side, strays, ACROSS).most > SHOWS)
            .collect();
        if showing.is_empty() {
            break;
        }
        strays *= FARTHER;
    }
    strays
}

/// One part as made at a level: its transform, and a mesh per slot.
#[derive(Serialize, Deserialize)]
pub(super) struct LevelPart {
    pub(super) transform: Transform,
    pub(super) meshes: Slots,
}

impl Carving {
    /// Every level worth having, finest first: the coarser ones as kept on
    /// disk, if they are.
    pub(super) fn levels(&self) -> Vec<Level> {
        let finest = self.level(joined(&self.simplified, self.own.first()), 0.0);
        let coarser = baked::kept("levels", self, || self.coarser(&finest));
        std::iter::once(finest).chain(coarser).collect()
    }

    /// The levels coarser than `finest`, for as long as one comes out worth
    /// having.
    fn coarser(&self, finest: &Level) -> Vec<Level> {
        let finest_measured: Vec<Vec<MeasuredAgainst>> = finest
            .parts
            .par_iter()
            .map(|part| {
                part.meshes
                    .par_iter()
                    .map(|(_, mesh)| MeasuredAgainst::new(mesh))
                    .collect()
            })
            .collect();
        let mut simplified = self.simplified.clone();
        let mut kept: usize = finest
            .parts
            .iter()
            .map(|part| triangles(&part.meshes))
            .sum();
        let mut deviation = 0.0f32;
        let mut levels: Vec<Level> = Vec::new();
        while levels.len() + 1 < MOST_LEVELS {
            let fewer: Vec<Slots> = simplified
                .par_iter()
                .map(|meshes| {
                    let fewer = simplified_together(meshes, triangles(meshes) / REDUCTION);
                    let emptied = fewer.iter().zip(meshes).any(|((_, less), (_, was))| {
                        less.indices.is_empty() && !was.indices.is_empty()
                    });
                    if emptied {
                        meshes.clone()
                    } else {
                        fewer
                    }
                })
                .collect();
            if (all_triangles(&fewer) as f32) <= MOST_KEPT * all_triangles(&simplified) as f32 {
                simplified = fewer;
            }
            let shaded = shaded_as_finest(&simplified, &finest.parts, &finest_measured);
            // Past the coarsest they make, it is drawn again.
            let own = self.own.get(levels.len() + 1).or(self.own.last());
            let meshes = joined(&shaded, own);
            let count = all_triangles(&meshes);
            if count as f32 > MOST_KEPT * kept as f32 {
                break;
            }
            kept = count;
            deviation = deviation.max(strays(&self.transforms, &meshes, &finest_measured));
            let mut level = self.level(meshes, deviation);
            level.deviation = held_back(std::iter::once(finest).chain(&levels), &level);
            deviation = level.deviation;
            levels.push(level);
        }
        levels
    }

    /// A level of `meshes`, one part's each, straying by `deviation`.
    fn level(&self, meshes: Vec<Slots>, deviation: f32) -> Level {
        let parts = self
            .transforms
            .iter()
            .zip(meshes)
            .map(|(transform, meshes)| LevelPart {
                transform: transform.clone(),
                meshes,
            })
            .collect();
        Level { parts, deviation }
    }
}

/// How far `meshes`, one part's each, stray from `finest`, in the model's
/// frame, into which `transforms` take the parts, m: each slot from itself,
/// not from whatever lies nearest. A gilt line smeared over the wall behind
/// it is close to the wall everywhere, and far from the line.
fn strays(transforms: &[Transform], meshes: &[Slots], finest: &[Vec<MeasuredAgainst>]) -> f32 {
    transforms
        .par_iter()
        .zip(meshes)
        .zip(finest)
        .map(|((transform, meshes), finest)| {
            let strays = meshes
                .par_iter()
                .zip(finest)
                .map(|((_, mesh), finest)| finest.deviation_of(mesh))
                .reduce(|| 0.0, f32::max);
            transform.scale.abs().max() * strays
        })
        .reduce(|| 0.0, f32::max)
}

/// `simplified`'s meshes with `own`'s, where there are any, appended slot by
/// slot: each part's.
fn joined(simplified: &[Slots], own: Option<&Vec<Slots>>) -> Vec<Slots> {
    let mut joined = simplified.to_vec();
    if let Some(own) = own {
        for (meshes, more) in joined.iter_mut().zip(own) {
            for ((_, mesh), (_, extra)) in meshes.iter_mut().zip(more) {
                mesh.append(extra.clone());
            }
        }
    }
    joined
}

/// `simplified`'s meshes, each shaded as the same slot of `finest` is. Only
/// what is drawn is shaded so: the next level is simplified from the vertices
/// as they were made.
fn shaded_as_finest(
    simplified: &[Slots],
    finest: &[LevelPart],
    measured: &[Vec<MeasuredAgainst>],
) -> Vec<Slots> {
    simplified
        .par_iter()
        .zip(finest)
        .zip(measured)
        .map(|((meshes, finest), measured)| {
            meshes
                .par_iter()
                .zip(&finest.meshes)
                .zip(measured)
                .map(|(((slot, mesh), (_, finest)), measured)| {
                    (*slot, shaded_as(mesh.clone(), finest, measured))
                })
                .collect()
        })
        .collect()
}

/// How many triangles a part's `meshes` have between them.
fn triangles(meshes: &Slots) -> usize {
    meshes.iter().map(|(_, mesh)| mesh.indices.len() / 3).sum()
}

/// How many triangles `parts` have between them.
fn all_triangles(parts: &[Slots]) -> usize {
    parts.iter().map(triangles).sum()
}

#[cfg(test)]
mod tests {
    use nalgebra::{UnitQuaternion, Vector3};

    use super::*;
    use crate::baked::reread;
    use crate::model::Mesh;
    use crate::rendering::colour::Colour;
    use crate::sculpture::Slot;
    use crate::shape::{Block, Ellipsoid, Ovoid, Shape, Sweep};

    /// A thin ring on a wall in another slot, smeared into a triangle across
    /// the wall: no point of it is far from the wall, and its middle is a
    /// radius from the ring.
    #[test]
    fn a_line_smeared_over_a_wall_is_measured_against_itself() {
        const POINTS: usize = 48;
        const SIDES: usize = 8;
        const LINE: f32 = 0.015;
        let round = |i: usize| {
            let (sin, cos) = (i as f32 / POINTS as f32 * std::f32::consts::TAU).sin_cos();
            (Vector3::new(cos, sin, 0.1), LINE)
        };
        let ring = Sweep::closed((0..POINTS).map(round).collect())
            .rings(1)
            .sides(SIDES as u32);
        let wall = Block::new(Vector3::new(2.0, 2.0, 0.1));
        let finest: Slots = vec![(Slot(0), wall.mesh()), (Slot(1), ring.mesh())];
        let mut smeared = finest.clone();
        let line = &mut smeared[1].1;
        let corners = [0, 1, 2].map(|k| line.vertices[k * POINTS / 3 * SIDES]);
        *line = Mesh::new(corners.to_vec(), vec![0, 1, 2]);

        let together = |slots: &Slots| {
            let mut all = Mesh::default();
            slots.iter().for_each(|(_, mesh)| all.append(mesh.clone()));
            all
        };
        let from_anything = MeasuredAgainst::new(&together(&finest));
        assert!(from_anything.deviation_of(&together(&smeared)) < 2.0 * LINE);

        let by_slot = finest.iter().map(|(_, mesh)| MeasuredAgainst::new(mesh));
        let strays = strays(&[Transform::default()], &[smeared], &[by_slot.collect()]);
        assert!(strays > 0.9, "it says it strays {strays} m");
    }

    /// Read back bit for bit, or a kept look would not be the one made.
    #[test]
    fn levels_are_read_as_they_were_written() {
        let ball = Ovoid::new(Ellipsoid::ball(0.3, Vector3::zeros()), Colour::WHITE);
        let carving = Carving {
            transforms: vec![Transform {
                translation: Vector3::new(0.1, 0.2, 0.3),
                rotation: UnitQuaternion::from_euler_angles(0.4, 0.5, 0.6),
                scale: Vector3::repeat(1.5),
            }],
            simplified: vec![vec![(Slot(2), ball.mesh())]],
            own: Vec::new(),
        };
        let levels = carving.levels();
        assert!(levels.len() > 2);
        let all_of = |levels: &[Level]| -> Vec<String> {
            levels
                .iter()
                .flat_map(|level| level.parts.iter().map(|part| (part, level.deviation)))
                .flat_map(|(part, deviation)| {
                    part.meshes.iter().map(move |(slot, mesh)| {
                        let (vertices, indices) = (&mesh.vertices, &mesh.indices);
                        let transform = &part.transform;
                        format!("{deviation:?} {transform:?} {slot:?} {vertices:?} {indices:?}")
                    })
                })
                .collect()
        };
        assert!(all_of(&levels) == all_of(&reread(&levels)));
    }
}
