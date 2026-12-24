//! A change of level as a picture: before, after, and where they differ.

use image::{Rgb, RgbImage};
use nalgebra::Vector3;

use crate::sculpture::seen::{Change, Picture};

/// The least height a picture is enlarged to, px.
const LEAST: usize = 420;
/// How different a pixel is drawn white.
const WHITE_AT: f32 = 25.0;

/// `change`'s pictures side by side: before, after, and brighter the more they
/// differ, each pixel enlarged to a square if they are small.
pub fn sheet(change: &Change) -> RgbImage {
    let Picture { width, height, .. } = change.before;
    let larger = (LEAST / height).max(1);
    let differs: Vec<Vector3<f32>> = change
        .differs
        .iter()
        .map(|differs| Vector3::repeat((differs / WHITE_AT).powf(2.2)))
        .collect();
    let columns = [&change.before.pixels, &change.after.pixels, &differs];
    let size = [3 * width * larger, height * larger].map(|side| side as u32);
    RgbImage::from_fn(size[0], size[1], |x, y| {
        let (x, y) = (x as usize / larger, y as usize / larger);
        let colour = columns[x / width][y * width + x % width];
        Rgb([colour.x, colour.y, colour.z]
            .map(|part| (part.clamp(0.0, 1.0).powf(1.0 / 2.2) * 255.0) as u8))
    })
}
