use std::collections::hash_map::DefaultHasher;
use std::hash::Hasher;

use crate::water::field::WaterField;

/// A hash of the field's water, bit for bit: every cell's depth, current and
/// foam, every face's discharge, and which chunks are awake.
///
/// A change meant only to make the water faster, or its code clearer, must
/// leave this alone: two runs of one build always agree on it, on any number
/// of threads. Two machines need not, as their maths libraries round
/// differently.
pub fn water_fingerprint(field: &WaterField) -> u64 {
    let mut hasher = DefaultHasher::new();
    for chunk in &field.cells().chunks {
        for depth in &chunk.depth {
            hasher.write_u64(depth.to_bits());
        }
        for velocity in &chunk.velocity {
            hasher.write_u32(velocity.x.to_bits());
            hasher.write_u32(velocity.y.to_bits());
        }
        for foam in &chunk.foam {
            hasher.write_u32(foam.to_bits());
        }
        let inside = chunk.faces.iter().map(|face| face.q);
        for q in inside.chain(chunk.boundary.iter().map(|face| face.q)) {
            hasher.write_u32(q.to_bits());
        }
        hasher.write_u8(chunk.awake as u8);
    }
    hasher.finish()
}
