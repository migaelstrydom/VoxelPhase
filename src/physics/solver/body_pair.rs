//! The masses of a contact pair, and the rows made from them.

use generational_arena::{Arena, Index};
use nalgebra::{Matrix3, Point3, Vector3};
use rustc_hash::FxHashMap;

use crate::physics::body::RigidBody;
use crate::physics::handle::RigidBodyHandle;
use crate::physics::pipeline::pair::PairHeader;

use super::contact_row::ManifoldPair;
use super::impulse_row::{ImpulseRow, PairVector};
use super::solver_bodies::{SolverBodies, SolverBody};

/// Where each body's lever arms to its contacts are measured from.
///
/// Contacts are generated once per frame, at the poses bodies had then.
/// Measured from where a body is now, a lever arm drifts through the frame's
/// substeps by however far the body has gone since: up to a frame's travel
/// behind a rolling ball, whose floor then pushes up behind its centre and
/// spins it on. Measured from where the body was when its contacts were
/// generated, each arm stays what it was relative to the body, as position
/// correction's already do.
#[derive(Clone, Copy)]
pub(crate) enum LeverOrigins<'a> {
    /// The bodies' positions now: for contacts generated at them, as CCD's are.
    Current,
    /// Each body's position when the frame's contacts were generated; a body
    /// missing from it is measured from where it is now.
    Generation(&'a FxHashMap<Index, Point3<f32>>),
}

impl LeverOrigins<'_> {
    fn of(&self, index: Index, body: &RigidBody) -> Point3<f32> {
        match self {
            Self::Current => body.position(),
            Self::Generation(positions) => positions
                .get(&index)
                .copied()
                .unwrap_or_else(|| body.position()),
        }
    }
}

/// One body of a contact pair: how it answers an impulse, fixed for the
/// substep.
#[derive(Debug, Clone, Copy)]
struct Side {
    /// Where its lever arms are measured from.
    origin: Point3<f32>,
    /// Zero, as the inertia is, for a body no impulse moves.
    inv_mass: f32,
    /// In world space.
    inv_inertia: Matrix3<f32>,
}

impl Side {
    fn new(body: &SolverBody, moves: bool, origin: Point3<f32>, shock_scale: f32) -> Self {
        let scale = if moves { shock_scale } else { 0.0 };
        Self {
            origin,
            inv_mass: body.inv_mass * scale,
            inv_inertia: body.world_inv_inertia * scale,
        }
    }

    /// The part of a row along `direction` at `point` that reads this body,
    /// and how a unit impulse there moves it.
    fn along(&self, point: Point3<f32>, direction: Vector3<f32>) -> (Half, Half) {
        let torque = (point - self.origin).cross(&direction);
        let push = (direction * self.inv_mass, self.inv_inertia * torque);
        ((direction, torque), push)
    }
}

/// One body's linear and angular part of a [`PairVector`].
type Half = (Vector3<f32>, Vector3<f32>);

/// The two bodies of a manifold as its rows are made from them: what holds
/// for the pair wherever they touch.
///
/// The masses carry the manifold's shock scales, so that every row made from
/// them does.
#[derive(Debug, Clone, Copy)]
pub(crate) struct PairMasses {
    /// `None` for static geometry.
    a: Option<Side>,
    b: Side,
    /// Whether the second body is kinematic and the first is static geometry:
    /// see [`is_kinematic_static`].
    pushes_out: bool,
}

impl PairMasses {
    /// `None` when either body is gone.
    pub fn of(
        bodies: &Arena<RigidBody>,
        solver_bodies: &SolverBodies,
        pair: &ManifoldPair,
        header: &PairHeader,
        shock_scales: (f32, f32),
        origins: LeverOrigins,
    ) -> Option<Self> {
        let origin = |handle: RigidBodyHandle| {
            let body = bodies.get(handle.0)?;
            Some(origins.of(handle.0, body))
        };
        let a = match header.body_a.zip(pair.slots.0) {
            Some((handle, slot)) => Some(Side::new(
                solver_bodies.get(slot),
                pair.moves.0,
                origin(handle)?,
                shock_scales.0,
            )),
            None => None,
        };
        let body_b = solver_bodies.get(pair.slots.1);
        Some(Self {
            a,
            b: Side::new(body_b, pair.moves.1, origin(header.body_b)?, shock_scales.1),
            pushes_out: is_kinematic_static(bodies.get(header.body_b.0)?, header),
        })
    }

    /// The row along `direction` at `point`.
    pub fn along(&self, point: Point3<f32>, direction: Vector3<f32>) -> ImpulseRow {
        let (reads_b, push_b) = self.b.along(point, direction);
        let (reads_a, push_a) = self
            .a
            .map_or_else(Default::default, |a| a.along(point, -direction));
        ImpulseRow::new(
            PairVector::new(reads_a, reads_b),
            PairVector::new(push_a, push_b),
        )
    }

    /// The row along a contact's normal. It pushes a kinematic body out of
    /// static geometry, as if it had unit mass and could not turn. The other
    /// rows leave it alone, so friction against the ground does not slow it.
    pub fn along_normal(&self, point: Point3<f32>, normal: Vector3<f32>) -> ImpulseRow {
        let row = self.along(point, normal);
        if self.pushes_out {
            let push = PairVector::new(Half::default(), (normal, Vector3::zeros()));
            ImpulseRow::new(row.reads, push)
        } else {
            row
        }
    }

    /// The row that turns the pair about `axis`.
    pub fn about(&self, axis: Vector3<f32>) -> ImpulseRow {
        let zero = Vector3::zeros();
        let turned = |side: &Side| (zero, side.inv_inertia * axis);
        let (reads_a, push_a) = self
            .a
            .map_or_else(Default::default, |a| ((zero, -axis), (zero, -turned(&a).1)));
        ImpulseRow::new(
            PairVector::new(reads_a, (zero, axis)),
            PairVector::new(push_a, turned(&self.b)),
        )
    }
}

/// Returns true if body_b is kinematic and body_a is static geometry.
#[inline]
pub(crate) fn is_kinematic_static(body: &RigidBody, header: &PairHeader) -> bool {
    body.is_kinematic() && header.body_a.is_none()
}

#[cfg(test)]
mod tests {
    use nalgebra::UnitQuaternion;

    use super::*;
    use crate::physics::body::{BodyType, RigidBodyDesc};
    use crate::physics::collider::HARD_GIVE;

    const POINT: Point3<f32> = Point3::new(0.4, 0.7, -0.2);
    const SCALES: (f32, f32) = (0.5, 1.0);

    /// A body with a mass, a lopsided inertia, a turn and a spin of its own.
    fn body(at: Point3<f32>, mass: f32, body_type: BodyType) -> RigidBody {
        let mut body = RigidBody::new(RigidBodyDesc {
            body_type,
            ..RigidBodyDesc::dynamic()
                .position(at)
                .rotation(UnitQuaternion::from_euler_angles(0.3, -0.8, 1.1))
                .linear_velocity(Vector3::new(1.0, -2.0, 0.5) / mass)
                .angular_velocity(Vector3::new(-0.7, 0.2, 1.9))
        });
        let inertia = Vector3::new(0.4, 1.3, 2.1) * mass;
        body.set_mass_properties(mass, Matrix3::from_diagonal(&inertia));
        body
    }

    fn header(a: Option<Index>, b: Index) -> PairHeader {
        PairHeader {
            body_a: a.map(RigidBodyHandle),
            body_b: RigidBodyHandle(b),
            collider_a: None,
            collider_b: None,
            restitution: 0.0,
            friction: 0.5,
            give: HARD_GIVE,
        }
    }

    /// The pair's masses and velocities, as the solver has them.
    fn gathered(bodies: &Arena<RigidBody>, header: &PairHeader) -> (PairMasses, PairVector) {
        let mut solver_bodies = SolverBodies::default();
        let pair = ManifoldPair::gather(bodies, &mut solver_bodies, header).unwrap();
        let origins = LeverOrigins::Current;
        let masses = PairMasses::of(bodies, &solver_bodies, &pair, header, SCALES, origins);
        (masses.unwrap(), solver_bodies.pair(pair.slots))
    }

    fn assert_moves(body: &RigidBody, (linear, angular): Half) {
        assert!((body.linear_velocity() - linear).norm() < 1e-5);
        assert!((body.angular_velocity() - angular).norm() < 1e-5);
    }

    /// A row does to the pair what applying its impulse to each body does,
    /// and its speed is that of their material where they touch.
    #[test]
    fn a_row_pushes_the_pair_as_an_impulse_on_each_body_would() {
        let mut bodies = Arena::new();
        let a = bodies.insert(body(Point3::new(0.0, 0.1, 0.0), 2.0, BodyType::Dynamic));
        let b = bodies.insert(body(Point3::new(0.3, 1.2, -0.4), 5.0, BodyType::Dynamic));
        let (masses, mut velocities) = gathered(&bodies, &header(Some(a), b));
        let direction = Vector3::new(0.2, 0.9, -0.4).normalize();
        let row = masses.along(POINT, direction);

        let at_point = |body: &RigidBody| {
            let lever = POINT - body.position();
            body.linear_velocity() + body.angular_velocity().cross(&lever)
        };
        let before = (at_point(&bodies[b]) - at_point(&bodies[a])).dot(&direction);
        assert!((row.speed(&velocities) - before).abs() < 1e-5);

        row.push(&mut velocities, 3.0);
        assert!((row.speed(&velocities) - before - 3.0 * row.inv_mass).abs() < 1e-5);
        bodies[a].apply_impulse_at_point(direction * -3.0 * SCALES.0, POINT);
        bodies[b].apply_impulse_at_point(direction * 3.0 * SCALES.1, POINT);
        assert_moves(&bodies[a], velocities.a());
        assert_moves(&bodies[b], velocities.b());
    }

    #[test]
    fn a_row_about_an_axis_only_turns_the_pair() {
        let mut bodies = Arena::new();
        let a = bodies.insert(body(Point3::new(0.0, 0.1, 0.0), 2.0, BodyType::Dynamic));
        let b = bodies.insert(body(Point3::new(0.3, 1.2, -0.4), 5.0, BodyType::Dynamic));
        let (masses, mut velocities) = gathered(&bodies, &header(Some(a), b));
        let axis = Vector3::new(0.2, 0.9, -0.4).normalize();
        masses.about(axis).push(&mut velocities, 3.0);

        bodies[a].apply_angular_impulse(axis * -3.0 * SCALES.0);
        bodies[b].apply_angular_impulse(axis * 3.0 * SCALES.1);
        assert_moves(&bodies[a], velocities.a());
        assert_moves(&bodies[b], velocities.b());
    }

    /// Static geometry pushes a kinematic body out along the normal, and does
    /// nothing else to it; another body does nothing to it at all.
    #[test]
    fn a_kinematic_body_is_only_pushed_out_of_static_geometry() {
        let mut bodies = Arena::new();
        let other = bodies.insert(body(Point3::origin(), 2.0, BodyType::Dynamic));
        let kinematic = bodies.insert(body(Point3::origin(), 5.0, BodyType::Kinematic));
        let up = Vector3::y();

        let (masses, still) = gathered(&bodies, &header(None, kinematic));
        let mut velocities = still;
        masses.along(POINT, up).push(&mut velocities, 3.0);
        masses.about(up).push(&mut velocities, 3.0);
        assert_eq!(velocities, still);
        masses.along_normal(POINT, up).push(&mut velocities, 3.0);
        assert_eq!(velocities.b(), (still.b().0 + up * 3.0, still.b().1));

        let (masses, still) = gathered(&bodies, &header(Some(other), kinematic));
        let mut velocities = still;
        masses.along_normal(POINT, up).push(&mut velocities, 3.0);
        assert_eq!(velocities.b(), still.b());
        assert_ne!(velocities.a(), still.a());
    }
}
