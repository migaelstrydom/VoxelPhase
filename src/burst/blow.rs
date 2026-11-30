//! The hardest blow a body took this frame, from the physics world's hits
//! and shoves, and what it comes to for a skin.

use nalgebra::{Point3, Vector3};

use super::burstable::{BurstThresholds, Rind};
use crate::physics::{PhysicsWorld, RigidBodyHandle};

/// The hardest thing done to a body this frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Blow {
    /// The change of velocity it gave the body, m/s.
    pub delta_v: f32,
    /// Where it struck something that cannot move (the ground), if it did:
    /// the point and the ground's outward normal there.
    pub on_ground: Option<(Point3<f32>, Vector3<f32>)>,
    /// Whether it was a blast's shove rather than a knock.
    pub blast: bool,
    /// The change of velocity as a vector, m/s: which way it was driven.
    pub push: Vector3<f32>,
}

/// What a blow does to a skin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    Holds,
    Splits,
    Bursts,
}

impl Blow {
    /// The worst of `body`'s hits and shoves this frame, `None` if it took
    /// neither. A blast is weighed against a knock by how close each came
    /// to bursting it ([`BurstThresholds`]), so this needs them.
    pub fn hardest(
        world: &PhysicsWorld,
        body: RigidBodyHandle,
        thresholds: &BurstThresholds,
    ) -> Option<Self> {
        let mass = world.body(body)?.mass();
        let hits = world.hits_on(body).filter_map(|hit| {
            let side = hit.side(body)?;
            let static_partner = hit.body_a.is_none() && hit.body_b == body;
            let delta_v = hit.delta_v(mass);
            Some(Blow {
                delta_v,
                on_ground: static_partner.then(|| (hit.point, side.push())),
                blast: false,
                push: side.push() * delta_v,
            })
        });
        let shoves = world.shoves_on(body).map(|shove| {
            let push = if mass > 0.0 {
                shove.impulse / mass
            } else {
                Vector3::zeros()
            };
            Blow {
                delta_v: push.norm(),
                on_ground: None,
                blast: true,
                push,
            }
        });
        let severity = |blow: &Blow| blow.delta_v / blow.burst_threshold(thresholds);
        hits.chain(shoves)
            .max_by(|a, b| severity(a).total_cmp(&severity(b)))
    }

    /// What it does to a skin as `rind`, judged by `thresholds`.
    pub fn verdict(&self, rind: &Rind, thresholds: &BurstThresholds) -> Verdict {
        let split = if self.blast {
            thresholds.blast_split
        } else {
            thresholds.split
        };
        if self.delta_v >= self.burst_threshold(thresholds) {
            Verdict::Bursts
        } else if self.delta_v >= split && *rind == Rind::Whole {
            Verdict::Splits
        } else {
            Verdict::Holds
        }
    }

    fn burst_threshold(&self, thresholds: &BurstThresholds) -> f32 {
        if self.blast {
            thresholds.blast_burst
        } else {
            thresholds.burst
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::burst::leak::Leak;

    fn blow(delta_v: f32) -> Blow {
        Blow {
            delta_v,
            on_ground: None,
            blast: false,
            push: Vector3::zeros(),
        }
    }

    #[test]
    fn a_blast_bursts_what_a_knock_as_hard_would_not() {
        let t = BurstThresholds::default();
        let dv = t.blast_burst + 0.5;
        assert_eq!(blow(dv).verdict(&Rind::Whole, &t), Verdict::Splits);
        let blast = Blow {
            blast: true,
            ..blow(dv)
        };
        assert_eq!(blast.verdict(&Rind::Whole, &t), Verdict::Bursts);
    }

    #[test]
    fn a_soft_knock_holds() {
        let t = BurstThresholds::default();
        assert_eq!(blow(2.0).verdict(&Rind::Whole, &t), Verdict::Holds);
    }

    #[test]
    fn a_hard_one_splits_and_a_harder_one_bursts() {
        let t = BurstThresholds::default();
        assert_eq!(
            blow(t.split + 0.5).verdict(&Rind::Whole, &t),
            Verdict::Splits
        );
        assert_eq!(
            blow(t.burst + 0.5).verdict(&Rind::Whole, &t),
            Verdict::Bursts
        );
    }

    #[test]
    fn a_split_skin_does_not_split_again() {
        let t = BurstThresholds::default();
        let split = Rind::Split(Leak::new(nalgebra::Vector3::y_axis()));
        assert_eq!(blow(t.split + 0.5).verdict(&split, &t), Verdict::Holds);
        assert_eq!(blow(t.burst + 0.5).verdict(&split, &t), Verdict::Bursts);
    }
}
