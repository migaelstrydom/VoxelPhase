//! The lattice of the noise that tears flames and chars what they burn.
//!
//! Every texel is four random numbers, and `shader/fire_noise.glsl` makes four
//! value noises in space of them. Made once and bound once, at set 0 beside the
//! grain: worked out in the shader instead, it is most of what a fire costs.

use rand::rngs::StdRng;
use rand::{RngCore, SeedableRng};

use crate::core::error::EngineResult;
use crate::resources::textures::{TextureHandle, TextureManager};

/// Edge length of the texture, in texels, one to a point of the lattice: how
/// far the noise goes before it comes again (`FIRE_NOISE_SIDE` in the shader).
const SIDE: u32 = 256;
const SEED: u64 = 0xF1A3E;

/// Generate the shared noise. Not mipmapped: the shader reads between texels
/// at places of its own, whatever size they are on the screen.
pub fn create_fire_noise(textures: &TextureManager) -> EngineResult<TextureHandle> {
    let mut lattice = vec![0; (SIDE * SIDE * 4) as usize];
    StdRng::seed_from_u64(SEED).fill_bytes(&mut lattice);
    textures.create_data_from_rgba(SIDE, SIDE, &lattice, false)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rendering::glsl;

    #[test]
    fn the_shader_reads_a_lattice_of_this_size() {
        let source = include_str!("../../shader/fire_noise.glsl");
        assert_eq!(glsl::constant(source, "FIRE_NOISE_SIDE"), SIDE as f32);
    }
}
