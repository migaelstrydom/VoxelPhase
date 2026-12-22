//! The whole jar as a sculpture: its wall turned, its handles and a
//! stopper sealed with wax.

use std::f32::consts::TAU;

use nalgebra::Vector3;

use super::kind::Style;
use super::wall::Wall;
use crate::sculpture::{ContactShade, Mottle, Part, Sculpture, Slot};
use crate::shape::{Lathe, Sweep};

/// The slots of every look here, in [`super::JarDef`]'s materials'
/// order: the painted wall, and plain clay and wax, coloured by vertex.
pub const PAINTED: Slot = Slot(0);
pub const CLAY: Slot = Slot(1);

/// Divisions round the wall.
const SIDES: u32 = 48;

/// A jar of `style`, `height` from foot to lip, standing on the origin.
pub fn sculpture(style: &Style, height: f32) -> Sculpture {
    let wall = Wall::new(style, height);
    let mut profile = vec![(0.0, 0.0), wall.profile()[0]];
    profile.extend(wall.profile());
    // Closed under the stopper, which hides it.
    profile.push((0.0, height));
    // The texture's own span is the wall's; under the foot it is plain slip.
    let body = Lathe::new(profile, SIDES).uv_per_metre(1.0 / turned_length(&wall));
    let part = top(Part::new().shape(body, PAINTED), style, height);
    shaded(part, height)
}

/// `part` with the handles and the stopper of a jar of `style`, `height`
/// from foot to lip.
pub fn top(part: Part, style: &Style, height: f32) -> Part {
    let part = (0..style.handles).fold(part, |part, index| {
        let (sin, cos) = (index as f32 / style.handles as f32 * TAU).sin_cos();
        let path = style
            .handle
            .iter()
            .map(|&(out, up, radius)| {
                let point = Vector3::new(out * cos, up, out * sin);
                (point * height, radius * height)
            })
            .collect();
        let handle = Sweep::through(path).sides(10).colour(style.handle_colour);
        part.shape(handle, CLAY)
    });
    let stopper = style
        .stopper
        .iter()
        .map(|&(r, y)| (r * height, y * height))
        .collect();
    part.shape(
        Lathe::new(stopper, SIDES / 2).colour(style.stopper_colour),
        CLAY,
    )
}

/// A sculpture of `part`, its clay uneven and shaded where shapes meet.
fn shaded(part: Part, height: f32) -> Sculpture {
    Sculpture::new()
        .part(uneven(part, height))
        .contact_shade(ContactShade {
            reach: 0.04 * height,
            depth: 0.5,
            floor: 0.4,
        })
}

/// `part` with the unevenness of a wood-fired jar of `height`.
pub fn uneven(part: Part, height: f32) -> Part {
    let mottle = Mottle {
        frequency: 3.0 / height,
        value: 0.16,
        warmth: 0.08,
        seed: 17,
    };
    part.tint(PAINTED, mottle).tint(CLAY, mottle)
}

/// How far the turned outline runs, m: across the foot, then up the wall.
fn turned_length(wall: &Wall) -> f32 {
    wall.at(0.0).x + wall.length()
}

/// Where in the texture the wall is at `along`: past the foot's underside.
pub fn texture_v(wall: &Wall, along: f32) -> f32 {
    (wall.at(0.0).x + along * wall.length()) / turned_length(wall)
}
