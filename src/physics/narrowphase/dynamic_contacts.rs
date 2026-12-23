//! Unified narrowphase contact generation for all body-vs-body collider pairs.

use generational_arena::Arena;
use rayon::prelude::*;

use crate::physics::body::RigidBody;
use crate::physics::collider::Collider;

use super::collider_state::collect_collider_states_into;
use super::config::{ContactHorizon, NarrowphaseConfig};
use super::pair_caches::PairCaches;
use super::pair_contacts::{PairMeeter, PairsMet};
use super::scope::ContactScope;
use super::work_buffer::NarrowphaseWorkBuffer;

/// How many pairs a thread meets at a time. A pass with no more pairs than
/// this wakes no other thread.
const MET_TOGETHER: usize = 64;

/// Generate contacts between all pairs of body colliders.
///
/// Covers dynamic, kinematic and static bodies alike; a static body is an
/// ordinary collider of infinite mass, and only pairs where *neither* side can
/// move are skipped. Static level *geometry* is a separate concern, handled by
/// [`generate_static_contacts`](super::generate_static_contacts).
///
/// Uses sort-and-sweep broadphase on the axis of greatest positional spread
/// to prune pairs before they are met. Pairs are independent, so they are met
/// in parallel, a batch at a time; the batches are taken in the pairs' order,
/// so the result does not depend on the threads. Manifolds are appended to
/// `buf`, after any the static pass has already contributed, and can be read
/// via [`NarrowphaseWorkBuffer::manifolds`]. Only pairs some body in `scope`
/// starts are generated.
pub fn generate_dynamic_contacts(
    bodies: &Arena<RigidBody>,
    colliders: &Arena<Collider>,
    config: &NarrowphaseConfig,
    horizon: ContactHorizon,
    scope: ContactScope<'_>,
    caches: &mut PairCaches,
    buf: &mut NarrowphaseWorkBuffer,
) {
    let contact_margin = config.contact_margin;
    buf.clear_pair_scratch();

    collect_collider_states_into(&mut buf.states, bodies, colliders, scope);
    if buf.states.len() < 2 {
        return;
    }

    // A collider in the speculative band is bounded over the whole frame's
    // travel, not where it stands: a pair that will meet this frame has to be
    // paired now, or there is nothing to predict for.
    let frame_dt = horizon.frame_dt();
    buf.speculative.reserve(buf.states.len());
    buf.speculative.extend(buf.states.iter().map(|s| {
        s.is_mobile()
            && config.admits_speculative(s.velocity.magnitude(), horizon, s.shape.bounding_radius())
    }));
    buf.bounds.reserve(buf.states.len());
    buf.bounds.extend(
        buf.states
            .iter()
            .zip(&buf.speculative)
            .map(|(s, &speculative)| {
                if speculative {
                    s.swept_bounds(contact_margin, s.velocity * frame_dt)
                } else {
                    s.bounds(contact_margin)
                }
            }),
    );
    let states = &buf.states;
    buf.broadphase
        .pairs_into(&buf.bounds, |i| states[i].is_mobile(), &mut buf.pairs);

    let meeter = PairMeeter {
        states: &buf.states,
        speculative: &buf.speculative,
        config,
        horizon,
        caches,
    };
    let batches: Vec<PairsMet> = buf
        .pairs
        .par_chunks(MET_TOGETHER)
        .map(|pairs| meeter.meet(pairs))
        .collect();
    for met in batches {
        buf.manifolds.extend(met.manifolds);
        caches.keep(met.caches);
    }
}
