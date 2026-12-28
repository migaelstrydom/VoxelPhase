//! Textures painted from code, a texel at a time, on every core.
//!
//! Each texel is worked out from its own place and nothing else, so who works
//! out which makes no difference: rows are shared out, and the picture is the
//! one a single core would paint, byte for byte. The texture cache counts on
//! that, as a texture there is known by what it was asked to be.
//!
//! On threads of its own, not rayon's: a level's textures are painted while
//! its looks are sculpted, which keeps rayon's threads busy, and rows handed to
//! those would wait their turn behind it.

use std::sync::Mutex;
use std::thread;

/// Bytes to a texel: RGBA8.
const TEXEL: usize = 4;

/// The fewest texels worth another thread: fewer are painted in less time
/// than starting it is worth.
const TEXELS_A_THREAD: usize = 4096;

/// An RGBA8 texture, row by row, whose texel in column `x` of row `y` is
/// `texel(x, y)`.
pub fn paint(width: u32, height: u32, texel: impl Fn(u32, u32) -> [u8; 4] + Sync) -> Vec<u8> {
    let mut pixels = vec![0; width as usize * height as usize * TEXEL];
    repaint(&mut pixels, width, |x, y, rgba| *rgba = texel(x, y));
    pixels
}

/// Works over every texel of an RGBA8 texture `width` across: `work` is given
/// each one's column and row, and the texel to change.
pub fn repaint(pixels: &mut [u8], width: u32, work: impl Fn(u32, u32, &mut [u8; 4]) + Sync) {
    let threads = threads_for(pixels.len() / TEXEL);
    let rows = Mutex::new(pixels.chunks_exact_mut(width as usize * TEXEL).enumerate());
    let next_row = || rows.lock().expect("no row is taken by a panic").next();
    let work_rows = || {
        while let Some((y, row)) = next_row() {
            let (texels, _) = row.as_chunks_mut::<TEXEL>();
            for (x, rgba) in texels.iter_mut().enumerate() {
                work(x as u32, y as u32, rgba);
            }
        }
    };
    thread::scope(|scope| {
        for _ in 1..threads {
            scope.spawn(work_rows);
        }
        work_rows();
    });
}

/// How many threads to work over `texels` on, the caller's among them.
fn threads_for(texels: usize) -> usize {
    let cores = thread::available_parallelism().map_or(1, usize::from);
    (texels / TEXELS_A_THREAD).clamp(1, cores)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every texel lies where it was asked for, in a texture that is not
    /// square, so neither the rows' order nor the two axes can be mixed up.
    #[test]
    fn every_texel_is_painted_in_its_place() {
        let (width, height) = (7, 200);
        let pixels = paint(width, height, |x, y| [x as u8, y as u8, 1, 2]);

        assert_eq!(pixels.len(), (width * height * 4) as usize);
        for (index, texel) in pixels.chunks_exact(4).enumerate() {
            let (x, y) = (index as u32 % width, index as u32 / width);
            assert_eq!(texel, [x as u8, y as u8, 1, 2]);
        }
    }

    #[test]
    fn repainting_starts_from_what_is_there() {
        let mut pixels = paint(5, 3, |x, _| [x as u8, 10, 0, 0]);
        repaint(&mut pixels, 5, |_, y, rgba| rgba[1] += y as u8);

        assert_eq!(pixels, paint(5, 3, |x, y| [x as u8, 10 + y as u8, 0, 0]));
    }
}
