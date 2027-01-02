//! How a burning body is drawn: where the air carries its flames, and how its
//! surface is charred.
//!
//! ```text
//!   Burning ──▶ FireLook ─┬─ Draught of each point ─▶ TongueMesh ─▶ flame shader
//!   (only read)           └─ BurnMap and its cells ─────────────▶ surface shader
//! ```
//!
//! Worked out from a [`Burning`] and kept from frame to frame, as both change
//! slowly. It is made afresh when the fire's points are another list: its body
//! has broken, or moved its origin.

use std::sync::Arc;

use nalgebra::{Isometry3, Vector3};
use specs::{Component, DenseVecStorage};

use super::burn_map::{BurnCell, BurnMap, PackedCell, CRUMBLED_AGE};
use super::burn_points::BurnPoint;
use super::burning::Burning;
use super::draught::Draught;

/// How often its charring is worked out again, s: a surface chars slowly.
const CHARS_EVERY: f32 = 0.05;
/// The cosine of the angle a body turns by before its draught is worked out
/// again.
const TURNED_COSINE: f32 = 0.985;

/// What is drawn of one body's fire, but for the heat of its flames.
#[derive(Component, Debug)]
#[storage(DenseVecStorage)]
pub struct FireLook {
    /// The points of the fire it was made over.
    points: Arc<[BurnPoint]>,
    /// Where the air the fire draws in carries each point's flame.
    draughts: Vec<Draught>,
    /// Which way was up, in the body's frame, when `draughts` was worked out.
    drawn_up: Vector3<f32>,
    /// None for a tended fire, which chars nothing.
    charring: Option<Charring>,
}

/// How a burning body's surface is charred.
#[derive(Debug)]
struct Charring {
    map: BurnMap,
    /// The state of each of the map's cells at `as_of`, on the fire's clock.
    cells: Vec<PackedCell>,
    as_of: f32,
}

impl FireLook {
    /// The look of `fire`, its body standing at `pose`.
    pub fn of(fire: &Burning, pose: &Isometry3<f32>) -> Self {
        let up = up_in(pose);
        Self {
            points: fire.points().clone(),
            draughts: Draught::over(fire.points(), &up),
            drawn_up: up,
            charring: (!fire.is_tended()).then(|| Charring::of(fire)),
        }
    }

    /// Keeps up with `fire`, its body standing at `pose`.
    pub fn follow(&mut self, fire: &Burning, pose: &Isometry3<f32>) {
        if !Arc::ptr_eq(&self.points, fire.points()) {
            *self = Self::of(fire, pose);
            return;
        }
        let up = up_in(pose);
        if up.dot(&self.drawn_up) < TURNED_COSINE {
            self.draughts = Draught::over(&self.points, &up);
            self.drawn_up = up;
        }
        if let Some(charring) = &mut self.charring {
            charring.follow(fire);
        }
    }

    /// Where the draught carries the flame of each of the fire's points.
    pub fn draughts(&self) -> &[Draught] {
        &self.draughts
    }

    /// The charring of its surface, over the box it is mapped on: none for a
    /// tended fire.
    pub fn charring(&self) -> Option<(&BurnMap, &[PackedCell])> {
        let charring = self.charring.as_ref()?;
        Some((&charring.map, &charring.cells))
    }
}

impl Charring {
    fn of(fire: &Burning) -> Self {
        let map = BurnMap::over(fire.points());
        Self {
            cells: map.cells(&states(fire)),
            map,
            as_of: fire.clock(),
        }
    }

    fn follow(&mut self, fire: &Burning) {
        let due = fire.clock() - self.as_of >= CHARS_EVERY && fire.changed_at() > self.as_of;
        if fire.crumbled() > 0.0 || due {
            self.cells = self.map.cells(&states(fire));
            self.as_of = fire.clock();
        }
    }
}

/// How each point of `fire` is shown to the surface shader: one that has burnt
/// out ages on towards `CRUMBLED_AGE` as the body crumbles.
fn states(fire: &Burning) -> Vec<BurnCell> {
    let crumbling = (CRUMBLED_AGE - 1.0) * fire.crumbled();
    (0..fire.points().len())
        .map(|i| BurnCell {
            age: fire.age(i).min(1.0) + crumbling,
            heat: fire.heat(i),
            live: fire.live(i),
        })
        .collect()
}

/// The world's up, in the frame of a body standing at `pose`.
fn up_in(pose: &Isometry3<f32>) -> Vector3<f32> {
    pose.inverse() * Vector3::y()
}

#[cfg(test)]
mod tests {
    use nalgebra::{Matrix4, UnitQuaternion};

    use super::*;
    use crate::fire::testing;

    fn burning_post() -> Burning {
        let mut fire = testing::burning_post();
        fire.advance(3.0, Isometry3::identity());
        fire
    }

    #[test]
    fn a_surface_chars_as_its_fire_burns() {
        let mut fire = burning_post();
        let pose = Isometry3::identity();
        let mut look = FireLook::of(&fire, &pose);
        let cells = |look: &FireLook| look.charring().unwrap().1.to_vec();
        let was = cells(&look);
        fire.advance(0.2 * CHARS_EVERY, pose);
        look.follow(&fire, &pose);
        assert_eq!(cells(&look), was, "too soon to tell");
        fire.advance(5.0, pose);
        look.follow(&fire, &pose);
        assert_ne!(cells(&look), was);
    }

    /// The map stays where it is in the world.
    #[test]
    fn a_look_follows_a_body_whose_origin_moves() {
        let mut fire = burning_post();
        let pose = Isometry3::identity();
        let mut look = FireLook::of(&fire, &pose);
        let to_grid =
            |look: &FireLook, pose: Matrix4<f32>| look.charring().unwrap().0.world_to_grid(&pose);
        let was = to_grid(&look, Matrix4::identity());
        let moved = Vector3::new(0.0, 0.8, 0.1);
        fire.follow_origin(moved);
        look.follow(&fire, &pose);
        let now = to_grid(&look, Matrix4::new_translation(&moved));
        assert!((now - was).norm() < 1e-3, "{now} where it was {was}");
    }

    #[test]
    fn a_body_that_falls_over_draws_its_air_from_below_again() {
        let fire = burning_post();
        let mut look = FireLook::of(&fire, &Isometry3::identity());
        let climb = |look: &FireLook| look.draughts()[0].carried(1.0);
        let standing = climb(&look);
        let over = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 1.5);
        look.follow(&fire, &Isometry3::from_parts(Vector3::zeros().into(), over));
        assert!((climb(&look) - standing).norm() > 1e-3);
    }

    /// The last of it goes out between two times that the charring is looked at.
    #[test]
    fn a_fire_that_goes_out_leaves_no_glow_behind() {
        let mut fire = burning_post();
        let pose = Isometry3::identity();
        let mut look = FireLook::of(&fire, &pose);
        fire.advance(0.2 * CHARS_EVERY, pose);
        look.follow(&fire, &pose);
        fire.douse(1.0, |_| 6.0);
        for _ in 0..3 {
            fire.advance(0.5 * CHARS_EVERY, pose);
            look.follow(&fire, &pose);
        }
        let (map, cells) = look.charring().unwrap();
        assert_eq!(cells, map.cells(&states(&fire)));
    }
}
