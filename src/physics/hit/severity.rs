//! How bad a hit was, worked out from what it was: none of it reads the
//! solver. The pair is taken to stop at a constant rate over its give, the
//! simplest contact law that orders hits rightly; a stiffer law (Hertz, a
//! flat punch) would change these functions and nothing that calls them.

use std::f32::consts::PI;

use super::event::Hit;
use super::patch::Patch;
use super::side::HitSide;

/// The least give a hit is judged over, m: a pair that claims none would
/// stop in no time, at no finite force.
const MIN_GIVE: f32 = 1.0e-4;

impl Hit {
    /// The change in velocity, m/s, the hit gave a side of the pair weighing
    /// `mass` kg: `(1 + e) · overall_approach · m_eff / m`. A body landing
    /// square on the ground with no bounce loses exactly its approach.
    pub fn delta_v(&self, mass: f32) -> f32 {
        if !mass.is_finite() || mass <= 0.0 {
            return 0.0;
        }
        self.stopping_impulse(self.effective_mass.min(mass)) / mass
    }

    /// The impulse that stopped the pair, N·s, the same on either side:
    /// `(1 + e) · overall_approach · m_eff`.
    pub fn impulse(&self) -> f32 {
        self.stopping_impulse(self.effective_mass)
    }

    /// The impulse, N·s, were all of the pair closing as fast as its fastest
    /// contact. More than it took to stop ([`Hit::impulse`]) unless the pair
    /// met square: how hard the part that came down fastest was stopped.
    pub fn impulse_at_fastest(&self) -> f32 {
        (1.0 + self.restitution) * self.approach * self.effective_mass
    }

    /// The greatest force between the pair, N: what stops the effective
    /// mass at a constant rate over the [`duration`](Self::duration).
    pub fn peak_force(&self) -> f32 {
        self.effective_mass * self.overall_approach * self.approach / (2.0 * self.give())
    }

    /// How long the pair took to stop, s.
    pub fn duration(&self) -> f32 {
        if self.approach > 0.0 {
            2.0 * self.give() / self.approach
        } else {
            f32::INFINITY
        }
    }

    /// The area the pair pressed on each other over, m²: a face's own; a line
    /// or a point pressed into the other side to the depth of the give, its
    /// contact as wide as `sqrt(bluntness · give)` (Hertz).
    pub fn contact_area(&self) -> f32 {
        let squeeze = self.bluntness * self.give();
        match self.patch {
            Patch::Point => PI * squeeze,
            Patch::Line { length } => length * 2.0 * squeeze.sqrt(),
            Patch::Face { area } => area,
        }
    }

    /// The greatest pressure between the pair, Pa: the peak force over the
    /// contact area. What decides whether a brittle side cracks where it was
    /// struck.
    pub fn peak_pressure(&self) -> f32 {
        self.peak_force() / self.contact_area()
    }

    fn give(&self) -> f32 {
        self.give.max(MIN_GIVE)
    }

    /// The impulse that stops `mass` kg closing as fast as the pair did as
    /// a whole, with its bounce, N·s: `(1 + e) · overall_approach · mass`.
    fn stopping_impulse(&self, mass: f32) -> f32 {
        (1.0 + self.restitution) * self.overall_approach * mass
    }
}

impl HitSide<'_> {
    /// The impulse the hit drove through this side, N·s: the pair's
    /// ([`Hit::impulse`]), unless this side was backed, when it stopped the
    /// other side as a wall would. What breaks a block struck where it
    /// lies: it barely moves, and passes the whole blow on to what it lies
    /// on.
    pub fn impulse_through(&self) -> f32 {
        let hit = self.hit;
        let stopped = match hit.side_masses[self.side.other().index()] {
            wall if self.backed() && wall.is_finite() => wall.max(hit.effective_mass),
            _ => hit.effective_mass,
        };
        hit.stopping_impulse(stopped)
    }

    /// The impulse, N·s along [`push`](HitSide::push), owed to a piece of
    /// this side weighing `piece_mass` kg that the hit breaks loose: what
    /// the hit would have given it alone, stopped against the other side,
    /// less what it already carries away of what the whole side was given
    /// ([`Hit::carried`]). Never negative: a piece the whole was given more
    /// than it would have had alone (a drum landing on the ground, which
    /// stops it as it would stop any piece of it) leaves as the whole does.
    ///
    /// A piece of a side held still (welded, or too heavy to move) carries
    /// nothing away, and is owed its own stop: a shard struck out of a held
    /// pane leaves with what struck it.
    pub fn impulse_owed_to_piece(&self, piece_mass: f32) -> f32 {
        if !piece_mass.is_finite() || piece_mass <= 0.0 {
            return 0.0;
        }
        let hit = self.hit;
        let struck_by = hit.side_masses[self.side.other().index()];
        let alone = hit.stopping_impulse(in_series(piece_mass, struck_by));
        let own = hit.side_masses[self.side.index()];
        let carried_away = if own.is_finite() && own > 0.0 {
            piece_mass * hit.carried / own
        } else {
            0.0
        };
        (alone - carried_away).max(0.0)
    }
}

/// Two masses in series, kg: what a contact between them stops. A side that
/// cannot move leaves the other's whole.
fn in_series(a: f32, b: f32) -> f32 {
    if b.is_finite() {
        a * b / (a + b)
    } else {
        a
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Point3, Vector3};

    use super::*;
    use crate::physics::handle::RigidBodyHandle;

    fn hit(patch: Patch, approach: f32, effective_mass: f32, give: f32) -> Hit {
        Hit {
            body_a: None,
            collider_a: None,
            body_b: RigidBodyHandle(generational_arena::Index::from_raw_parts(0, 0)),
            collider_b: None,
            point: Point3::origin(),
            normal: Vector3::y(),
            approach,
            overall_approach: approach,
            restitution: 0.0,
            give,
            bluntness: 0.01,
            effective_mass,
            side_masses: [f32::INFINITY, effective_mass],
            backed: [false; 2],
            carried: 0.0,
            patch,
            continues: false,
        }
    }

    /// A hammer on a block: the pair's impulse moves the block if nothing
    /// is behind it; if the ground is, the block stops the hammer as a wall
    /// would and passes the whole blow on.
    #[test]
    fn a_backed_side_takes_the_whole_stop_of_what_struck_it() {
        let block = RigidBodyHandle(generational_arena::Index::from_raw_parts(0, 0));
        let hammer = RigidBodyHandle(generational_arena::Index::from_raw_parts(1, 0));
        let free = Hit {
            body_a: Some(hammer),
            side_masses: [400.0, 60.0],
            ..hit(Patch::Point, 5.0, 400.0 * 60.0 / 460.0, 0.01)
        };
        let through = |hit: &Hit, body| hit.side(body).unwrap().impulse_through();
        let pair = free.impulse();
        assert_eq!(through(&free, block), pair);
        let lying = Hit {
            backed: [false, true],
            ..free
        };
        assert!((through(&lying, block) - 2000.0).abs() < 1e-2);
        assert_eq!(through(&lying, hammer), pair);
    }

    /// A 100 kg drum landing at 6 m/s, cracking: the ground stopped it as
    /// it would have stopped either half, so the half owes nothing, even
    /// with a second drum on top pressing more through the contact.
    #[test]
    fn a_piece_of_a_body_the_ground_stopped_is_owed_nothing() {
        let drum = RigidBodyHandle(generational_arena::Index::from_raw_parts(0, 0));
        let landing = Hit {
            carried: 600.0,
            ..hit(Patch::Face { area: 0.1 }, 6.0, 100.0, 0.01)
        };
        let owed = |hit: &Hit| hit.side(drum).unwrap().impulse_owed_to_piece(50.0);
        assert!(owed(&landing).abs() < 1e-3, "owed {}", owed(&landing));
        let under_another = Hit {
            carried: 900.0,
            backed: [false, true],
            ..landing
        };
        assert_eq!(owed(&under_another), 0.0);
    }

    /// A 2 kg stone at 5 m/s into a welded wall: the wall carried none of
    /// it away, so a 1 kg piece struck out is owed the stop it would have
    /// had loose, and leaves at what the stone gave it.
    #[test]
    fn a_piece_of_a_held_side_is_owed_its_own_stop() {
        let wall = RigidBodyHandle(generational_arena::Index::from_raw_parts(0, 0));
        let stone = RigidBodyHandle(generational_arena::Index::from_raw_parts(1, 0));
        let struck = Hit {
            body_a: Some(stone),
            side_masses: [2.0, f32::INFINITY],
            carried: 10.0,
            ..hit(Patch::Point, 5.0, 2.0, 0.01)
        };
        let owed = struck.side(wall).unwrap().impulse_owed_to_piece(1.0);
        let together = 2.0 * 1.0 / 3.0;
        assert!((owed - 5.0 * together).abs() < 1e-4, "owed {owed}");
    }

    /// A wall left loose but heavy barely moves: a piece of it is owed
    /// nearly its whole stop, less the little it already moved with.
    #[test]
    fn a_piece_of_a_heavy_side_keeps_what_it_moved_with() {
        let wall = RigidBodyHandle(generational_arena::Index::from_raw_parts(0, 0));
        let stone = RigidBodyHandle(generational_arena::Index::from_raw_parts(1, 0));
        let struck = Hit {
            body_a: Some(stone),
            side_masses: [2.0, 1000.0],
            carried: 10.0,
            ..hit(Patch::Point, 5.0, 2.0 * 1000.0 / 1002.0, 0.01)
        };
        let owed = struck.side(wall).unwrap().impulse_owed_to_piece(1.0);
        let alone = 5.0 * 2.0 / 3.0;
        assert!((owed - (alone - 10.0 / 1000.0)).abs() < 1e-4, "owed {owed}");
    }

    #[test]
    fn a_square_landing_without_bounce_loses_its_approach() {
        let landing = hit(Patch::Face { area: 0.25 }, 7.0, 56.0, 0.5);
        assert!((landing.delta_v(56.0) - 7.0).abs() < 1e-5);
        let bouncing = Hit {
            restitution: 0.5,
            ..landing
        };
        assert!((bouncing.delta_v(56.0) - 10.5).abs() < 1e-5);
    }

    /// Two equal bodies meeting head on share the blow: each changes speed
    /// by the approach times half.
    #[test]
    fn a_side_feels_the_effective_mass_over_its_own() {
        let head_on = hit(Patch::Point, 4.0, 0.5, 0.002);
        assert!((head_on.delta_v(1.0) - 2.0).abs() < 1e-5);
        assert_eq!(head_on.delta_v(f32::INFINITY), 0.0);
    }

    /// The worked example in docs/IMPACT_METER.md: a 125 kg crate at 5 m/s
    /// onto a pane, gives 1 mm and 3 mm. The same force either way; the
    /// pressure on a 1 cm corner hundreds of times the face's.
    #[test]
    fn a_crate_on_a_pane_presses_far_harder_with_a_corner() {
        let face = hit(Patch::Face { area: 0.25 }, 5.0, 125.0, 0.004);
        let corner = Hit {
            patch: Patch::Point,
            ..face
        };
        assert!((face.peak_force() - 390_625.0).abs() < 1.0);
        assert_eq!(face.peak_force(), corner.peak_force());
        assert!((face.peak_pressure() - 1.5625e6).abs() < 10.0);
        let ratio = corner.peak_pressure() / face.peak_pressure();
        assert!(
            (ratio - 0.25 / (PI * 0.01 * 0.004)).abs() < 1.0,
            "ratio {ratio}"
        );
        assert!((face.duration() - 0.0016).abs() < 1e-7);
    }

    #[test]
    fn an_edge_presses_a_strip_as_wide_as_its_squeeze() {
        let edge = hit(Patch::Line { length: 0.5 }, 5.0, 125.0, 0.004);
        let width = 2.0 * (0.01f32 * 0.004).sqrt();
        assert!((edge.contact_area() - 0.5 * width).abs() < 1e-7);
    }

    #[test]
    fn a_pair_that_claims_no_give_is_still_judged_finitely() {
        let rigid = hit(Patch::Point, 5.0, 1.0, 0.0);
        assert!(rigid.peak_force().is_finite());
        assert!(rigid.peak_pressure().is_finite());
    }
}
