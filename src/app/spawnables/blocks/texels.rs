//! What every block's carving does to its texture, texel by texel: walk the
//! face in texture coordinates, recolour, and cut the relief down.
//!
//! A texel's alpha is relief height (`1` the face itself, `0` the bottom of
//! the deepest cut its carving declares); a cut only ever lowers it, so a
//! carving's work and the bake's own surface combine by the deeper.

/// One texel of a face as a carving works it.
pub struct Texel<'a> {
    /// Where it sits on the face, `0..1` both ways, at its middle.
    pub u: f32,
    pub v: f32,
    /// Its index in the texture, row by row.
    pub index: usize,
    rgba: &'a mut [u8],
}

impl Texel<'_> {
    /// Its colour, `0..1`.
    pub fn colour(&self) -> [f32; 3] {
        [0, 1, 2].map(|c| self.rgba[c] as f32 / 255.0)
    }

    /// Set its colour, `0..1`, clamped.
    pub fn paint(&mut self, colour: [f32; 3]) {
        for (c, value) in colour.into_iter().enumerate() {
            self.rgba[c] = (value.clamp(0.0, 1.0) * 255.0).round() as u8;
        }
    }

    /// Multiply its colour by `shade`.
    pub fn shade(&mut self, shade: f32) {
        let colour = self.colour().map(|c| c * shade);
        self.paint(colour);
    }

    /// Blend its colour `amount` of the way to `colour`.
    pub fn blend(&mut self, colour: [f32; 3], amount: f32) {
        let was = self.colour();
        self.paint([0, 1, 2].map(|c| was[c] + (colour[c] - was[c]) * amount));
    }

    /// Cut it down to `height` where it stands higher.
    pub fn cut(&mut self, height: f32) {
        let was = self.rgba[3] as f32 / 255.0;
        self.rgba[3] = (was.min(height).clamp(0.0, 1.0) * 255.0).round() as u8;
    }
}

/// Visit every texel of a square RGBA8 texture `size` across.
pub fn each_texel(pixels: &mut [u8], size: u32, mut work: impl FnMut(Texel)) {
    let scale = 1.0 / size as f32;
    for (index, rgba) in pixels.chunks_exact_mut(4).enumerate() {
        let (x, y) = (index as u32 % size, index as u32 / size);
        work(Texel {
            u: (x as f32 + 0.5) * scale,
            v: (y as f32 + 0.5) * scale,
            index,
            rgba,
        });
    }
}

pub fn smoothstep(edge0: f32, edge1: f32, x: f32) -> f32 {
    let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// How much of `(u, v)` an axis-aligned rectangle about `centre` of
/// `half` extents covers, its edges softened over `soft`.
pub fn rect(u: f32, v: f32, centre: (f32, f32), half: (f32, f32), soft: f32) -> f32 {
    let outside = ((u - centre.0).abs() - half.0).max((v - centre.1).abs() - half.1);
    smoothstep(soft, -soft, outside)
}

/// How far `(u, v)` is from the nearest edge of the face.
pub fn from_edge(u: f32, v: f32) -> f32 {
    u.min(1.0 - u).min(v).min(1.0 - v)
}

/// A texture's worth of blank face for a carving's tests: grey, at full
/// height.
#[cfg(test)]
pub fn blank(size: u32) -> Vec<u8> {
    let mut pixels = vec![200; (size * size * 4) as usize];
    for texel in pixels.chunks_exact_mut(4) {
        texel[3] = 255;
    }
    pixels
}

/// The relief height of `pixels` at `(u, v)`, for a carving's tests.
#[cfg(test)]
pub fn height_at(pixels: &[u8], size: u32, u: f32, v: f32) -> f32 {
    let (x, y) = ((u * size as f32) as u32, (v * size as f32) as u32);
    pixels[((y * size + x) * 4 + 3) as usize] as f32 / 255.0
}
