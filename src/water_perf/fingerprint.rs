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
    let cells = field.cells();
    for slot in 0..cells.len() {
        let (water, flow) = (cells.water(slot), cells.flow(slot));
        for depth in &water.depth {
            hasher.write_u64(depth.to_bits());
        }
        for velocity in &water.velocity {
            hasher.write_u32(velocity.x.to_bits());
            hasher.write_u32(velocity.y.to_bits());
        }
        for foam in &water.foam {
            hasher.write_u32(foam.to_bits());
        }
        for q in flow.q.iter().chain(&flow.out) {
            hasher.write_u32(q.to_bits());
        }
        hasher.write_u8(cells.awake(slot) as u8);
    }
    hasher.finish()
}
