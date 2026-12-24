//! How different two pictures look: blurred as an eye blurs them, their
//! colours are compared where a step is as large as it looks (CIELAB).

use nalgebra::Vector3;

use super::camera::Picture;

/// How far an eye blurs a screen, px: about what it does at arm's length. A
/// line thinner than this is seen for how dark it is, and not how thin.
const BLUR: f32 = 1.5;
/// How far out the blur is reckoned, px.
const REACH: isize = 4;

/// How different each pixel of two pictures of one size looks, row by row:
/// 2 can just be told apart side by side, and 10 at a glance.
pub fn difference(a: &Picture, b: &Picture) -> Vec<f32> {
    let (a, b) = (blurred(a), blurred(b));
    a.iter()
        .zip(&b)
        .map(|(a, b)| (lab(a) - lab(b)).norm())
        .collect()
}

fn blurred(picture: &Picture) -> Vec<Vector3<f32>> {
    let (width, height) = (picture.width as isize, picture.height as isize);
    let weights: Vec<f32> = (-REACH..=REACH)
        .map(|at| (-0.5 * (at as f32 / BLUR).powi(2)).exp())
        .collect();
    let total: f32 = weights.iter().sum();
    let along = |pixels: &[Vector3<f32>], step: (isize, isize)| -> Vec<Vector3<f32>> {
        (0..width * height)
            .map(|index| {
                let (x, y) = (index % width, index / width);
                let near = (-REACH..=REACH).zip(&weights).map(|(at, weight)| {
                    let x = (x + at * step.0).clamp(0, width - 1);
                    let y = (y + at * step.1).clamp(0, height - 1);
                    pixels[(y * width + x) as usize] * *weight
                });
                near.sum::<Vector3<f32>>() / total
            })
            .collect()
    };
    along(&along(&picture.pixels, (1, 0)), (0, 1))
}

/// A linear colour in CIELAB, under the screen's own white.
fn lab(colour: &Vector3<f32>) -> Vector3<f32> {
    let c = colour.map(|part| part.clamp(0.0, 1.0));
    let xyz = Vector3::new(
        (0.4124 * c.x + 0.3576 * c.y + 0.1805 * c.z) / 0.9505,
        0.2126 * c.x + 0.7152 * c.y + 0.0722 * c.z,
        (0.0193 * c.x + 0.1192 * c.y + 0.9505 * c.z) / 1.089,
    );
    let f = xyz.map(|part| {
        if part > 0.008856 {
            part.cbrt()
        } else {
            7.787 * part + 16.0 / 116.0
        }
    });
    Vector3::new(116.0 * f.y - 16.0, 500.0 * (f.x - f.y), 200.0 * (f.y - f.z))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn picture(colour: impl Fn(usize, usize) -> f32) -> Picture {
        let (width, height) = (40, 30);
        Picture {
            width,
            height,
            pixels: (0..width * height)
                .map(|index| Vector3::repeat(colour(index % width, index / width)))
                .collect(),
        }
    }

    fn most(a: &Picture, b: &Picture) -> f32 {
        difference(a, b).into_iter().fold(0.0, f32::max)
    }

    #[test]
    fn white_and_black_are_a_hundred_apart_and_a_picture_none_from_itself() {
        let (white, black) = (picture(|_, _| 1.0), picture(|_, _| 0.0));
        assert!((most(&white, &black) - 100.0).abs() < 0.5);
        assert_eq!(most(&white, &white), 0.0);
    }

    /// A thin dark line and a wider, fainter one of the same darkness look
    /// more alike than the line and none.
    #[test]
    fn a_line_is_missed_more_than_it_is_spread() {
        let line = picture(|x, _| if x == 20 { 0.1 } else { 0.7 });
        let spread = picture(|x, _| if (19..22).contains(&x) { 0.5 } else { 0.7 });
        let none = picture(|_, _| 0.7);
        assert!(most(&line, &none) > 3.0 * most(&line, &spread));
    }
}
