//! The gate's stones, described in its frame: the arch spans along x and the
//! way through runs along z, the middle of it on the ground at the origin.
//!
//! ```text
//!          ╲ ◇ ╱      the horns' tips and the finial ┐
//!           ╲─╱       the key, between their heads    ├ the crown, one piece
//!           ╱▾╲       the hook under it               ┘
//!          ╱ ☽ ╲      the crescent, swinging from the hook's point
//!         ▟     ▙     drums, every other with a gilt collar at its foot
//!        ▐       ▌
//!       ▔█▔     ▔█▔   the plinths: a cap on a foot
//! ```

use std::f32::consts::{FRAC_PI_8, PI, TAU};

use nalgebra::{UnitQuaternion, Vector2, Vector3};

use super::def::{GILDED, LAPIS_ROCK};
use super::layout::{GateLayout, Joint, DRUMS, PLINTH_OUT, PLINTH_RADIUS, PLINTH_TOP};
use crate::app::spawnables::masonry::{Solid, Stone};
use crate::app::spawnables::shared::gilt::GOLD;
use crate::geometry::PlatonicSolid;
use crate::rendering::colour::Colour;

/// Sides of every round stone.
const SIDES: u32 = 8;

/// The collar at the foot of every other drum: how thick it is, and how far
/// it stands out of the horn, m.
const COLLAR: f32 = 0.24;
const COLLAR_OUT: f32 = 0.16;

/// The key's top, how far it reaches out there, and half its depth along the
/// way through, m.
const KEY_TOP: f32 = 12.9;
const KEY_OUT: f32 = 0.65;
const KEY_HALF_DEPTH: f32 = 0.62;
/// A horn's tip past the key: how thick it is where it leaves the key, m,
/// and from there where it bends, how thick it is there, and where it ends.
const TIP_RADIUS: f32 = 0.5;
const TIP_BEND: (Vector2<f32>, f32) = (Vector2::new(0.75, 0.8), 0.36);
const TIP_END: (Vector2<f32>, f32) = (Vector2::new(0.85, 2.1), 0.05);
/// How far across the finial is from its middle to its corners, m.
const FINIAL: f32 = 0.95;

/// The crescent: its middle's height, its radius, how thick it is in the
/// middle and at its points, half its depth, m, and how far round from the
/// bottom each horn of it reaches.
const CRESCENT_AT: f32 = 9.9;
const CRESCENT: f32 = 0.85;
const CRESCENT_THICK: (f32, f32) = (0.52, 0.06);
const CRESCENT_HALF_DEPTH: f32 = 0.13;
const CRESCENT_REACH: f32 = 2.1;
const CRESCENT_PIECES: usize = 5;
/// Half the width of the rod it hangs by, m.
const ROD: f32 = 0.035;
/// The hook, a point facing down: how wide it is at the key and at its end,
/// from its middle to its sides, and how far down it reaches, m. The rod
/// swings clear of it to about 45°.
const HOOK: f32 = 0.2;
const HOOK_TIP: f32 = 0.02;
const HOOK_DEPTH: f32 = 0.2;
/// The gap drawn between the hook's point and the rod, and how much further
/// short of it each stops colliding, m: with less than 4.5 cm between their
/// colliders the two rub, and the swing dies in seconds.
const HOOK_GAP: f32 = 0.007;
const HOOK_CLEARANCE: f32 = 0.019;

/// How each stone's lapis is shaded against its neighbours', from the
/// plinth's foot up, so that the joints read from afar.
const SHADES: [f32; 4] = [1.0, 1.3, 0.85, 1.15];

/// Cuts the stones of a gate of a given size: every solid here is described
/// at size 1.
pub(super) struct Mason {
    pub size: f32,
}

impl Mason {
    fn lapis(&self, solid: Solid, course: usize) -> Stone {
        let shade = SHADES[course % SHADES.len()];
        let solid = solid.scaled(self.size);
        Stone::new(LAPIS_ROCK, &solid)
            .drawn(&solid, Colour::new(shade, shade, shade, 1.0))
            .cracking()
    }

    fn gilded(&self, solid: Solid) -> Stone {
        self.gilded_as(solid.clone(), solid)
    }

    /// A gilded stone colliding as `solid` and drawn as `look`.
    fn gilded_as(&self, solid: Solid, look: Solid) -> Stone {
        let (solid, look) = (solid.scaled(self.size), look.scaled(self.size));
        Stone::new(GILDED, &solid).drawn(&look, Colour::new(GOLD.x, GOLD.y, GOLD.z, 1.0))
    }

    /// One leg of the gate, that on the +x side, a piece to each list: its
    /// plinth's foot and cap, and its drums from the crown down.
    pub fn leg(&self) -> Vec<Vec<Stone>> {
        // Turned to show flat faces to the front and the back.
        let round = |levels: &[(f32, f32)]| {
            let facing = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), FRAC_PI_8);
            Solid::round(levels, SIDES)
                .turned(facing)
                .moved(Vector3::x() * PLINTH_OUT)
        };
        let waist = 1.2;
        let foot = round(&[(0.0, PLINTH_RADIUS), (0.45, PLINTH_RADIUS), (waist, 1.15)]);
        let cap = round(&[(waist, 1.15), (2.0, 1.6), (PLINTH_TOP, 1.45)]);
        let joints = GateLayout::new().joints;
        let drums = (0..DRUMS).map(|drum| self.drum(joints[drum], joints[drum + 1], drum));
        [vec![self.lapis(foot, 0)], vec![self.lapis(cap, 1)]]
            .into_iter()
            .chain(drums)
            .collect()
    }

    /// The drum between two joints, `drum` down from the crown, with a collar
    /// at its foot if it is one of those that wear one.
    fn drum(&self, head: Joint, foot: Joint, drum: usize) -> Vec<Stone> {
        let course = DRUMS + 1 - drum;
        if drum % 2 == 1 {
            return vec![self.lapis(between(head, foot, 0.0), course)];
        }
        let over = Joint {
            at: foot.at - foot.down * COLLAR,
            ..foot
        };
        vec![
            self.lapis(between(head, over, 0.0), course),
            self.gilded(between(over, foot, COLLAR_OUT)),
        ]
    }

    /// The crown: the key, and on it the horns' tips, the finial and, last,
    /// the hook the crescent hangs from, each knocked off by a blast.
    pub fn crown(&self) -> Vec<Stone> {
        let about = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), PI);
        let tips = [UnitQuaternion::identity(), about]
            .into_iter()
            .flat_map(|side| {
                let [root, point] = tip().map(|solid| solid.turned(side));
                [self.lapis(root, 3), self.lapis(point, 3).joined()]
            });
        [self.lapis(key(), 2), self.gilded(finial())]
            .into_iter()
            .chain(tips)
            .chain([self.gilded_as(hook(HOOK_CLEARANCE), hook(0.0))])
            .collect()
    }

    /// The crescent and the rod it hangs by, all one part.
    pub fn crescent(&self) -> Vec<Stone> {
        let rod = |top: f32| {
            let foot = Vector3::new(-ROD, CRESCENT_AT - CRESCENT, -ROD);
            Solid::block(foot, Vector3::new(ROD, top, ROD))
        };
        let top = hook_point().y - HOOK_GAP;
        [self.gilded_as(rod(top - HOOK_CLEARANCE), rod(top))]
            .into_iter()
            .chain(crescent().map(|solid| self.gilded(solid).joined()))
            .collect()
    }

    /// The point the crescent swings about.
    pub fn pivot(&self) -> Vector3<f32> {
        hook_point() * self.size
    }
}

/// The stone a horn is between two joints, standing `out` of it: a tapering
/// octagonal rod cut off at each, so that every side of it is flat.
fn between(head: Joint, foot: Joint, out: f32) -> Solid {
    let axis = (foot.at - head.at).normalize();
    let across = Vector3::new(-axis.y, axis.x, 0.0);
    let ring = |at: Vector2<f32>, radius: f32| {
        (0..SIDES).map(move |side| {
            let (sin, cos) = (FRAC_PI_8 + side as f32 * TAU / SIDES as f32).sin_cos();
            at.push(0.0) + (across * cos + Vector3::z() * sin) * (radius + out)
        })
    };
    let (heads, feet): (Vec<_>, Vec<_>) = ring(head.at, head.radius)
        .zip(ring(foot.at, foot.radius))
        .map(|(a, b)| {
            let cut = |joint: Joint| {
                let normal = joint.down.push(0.0);
                let along = normal.dot(&(joint.at.push(0.0) - a)) / normal.dot(&(b - a));
                a + (b - a) * along
            };
            (cut(head), cut(foot))
        })
        .unzip();
    Solid::between(&heads, &feet)
}

/// The key between the horns' heads: a wedge its own weight drives down
/// between them, and level on top.
fn key() -> Solid {
    let Joint { at, down, radius } = GateLayout::new().joints[0];
    let along = Vector2::new(-down.y, down.x);
    let (inner, outer) = (at - along * radius, at + along * radius);
    let profile = [
        inner,
        outer,
        Vector2::new(KEY_OUT, KEY_TOP),
        Vector2::new(-KEY_OUT, KEY_TOP),
        Vector2::new(-outer.x, outer.y),
        Vector2::new(-inner.x, inner.y),
    ];
    Solid::prism(&profile, -KEY_HALF_DEPTH, KEY_HALF_DEPTH)
}

/// The tip of the horn that comes up from the far side, past the key on the
/// +x side: its two lengths, from the key out.
fn tip() -> [Solid; 2] {
    let Joint { at, down, radius } = GateLayout::new().joints[0];
    let shoulder = at + Vector2::new(-down.y, down.x) * radius;
    let top = Vector2::new(KEY_OUT, KEY_TOP);
    let along = (top - shoulder).normalize();
    let base = Joint {
        at: 0.5 * (shoulder + top),
        down: -Vector2::new(along.y, -along.x),
        radius: TIP_RADIUS,
    };
    let bent = (TIP_BEND.0).normalize() + (TIP_END.0 - TIP_BEND.0).normalize();
    let bend = Joint {
        at: base.at + TIP_BEND.0,
        down: -bent.normalize(),
        radius: TIP_BEND.1,
    };
    let end = Joint {
        at: base.at + TIP_END.0,
        down: (TIP_BEND.0 - TIP_END.0).normalize(),
        radius: TIP_END.1,
    };
    [between(bend, base, 0.0), between(end, bend, 0.0)]
}

/// The finial: a gilt icosahedron standing on a face.
fn finial() -> Solid {
    let polyhedron = PlatonicSolid::Icosahedron.polyhedron();
    let down = polyhedron.face_normal(0);
    let stood =
        UnitQuaternion::rotation_between(&down, &-Vector3::y()).expect("a face can be turned down");
    let solid = Solid::of(polyhedron).turned(stood).scaled(FINIAL);
    let foot = solid.corners().iter().map(|c| c.y).fold(f32::MAX, f32::min);
    solid.moved(Vector3::y() * (KEY_TOP - foot))
}

/// The height of the key's underside.
fn under_key() -> f32 {
    let heights = key().corners().iter().map(|c| c.y).collect::<Vec<_>>();
    heights.into_iter().fold(f32::MAX, f32::min)
}

/// The hook's point.
fn hook_point() -> Vector3<f32> {
    Vector3::y() * (under_key() - HOOK_DEPTH)
}

/// The hook: a square point standing out of the key's underside, cut off
/// `short` of its end.
fn hook(short: f32) -> Solid {
    let square = |half: f32, y: f32| {
        [(-half, -half), (half, -half), (half, half), (-half, half)]
            .map(|(x, z)| Vector3::new(x, y, z))
    };
    let end = hook_point().y + short;
    let half = HOOK_TIP + (HOOK - HOOK_TIP) * short / HOOK_DEPTH;
    Solid::between(&square(HOOK, under_key()), &square(half, end))
}

/// The crescent in convex lengths, its points up.
fn crescent() -> impl Iterator<Item = Solid> {
    let (thick, thin) = CRESCENT_THICK;
    // The middle of the crescent and its thickness a share `along` it, from
    // -1 to 1.
    let rim = move |along: f32, side: f32| {
        let (sin, cos) = (along * CRESCENT_REACH).sin_cos();
        let half = 0.5 * (thin + (thick - thin) * (1.0 - along * along));
        Vector2::new(sin, -cos) * (CRESCENT + side * half) + Vector2::y() * CRESCENT_AT
    };
    (0..CRESCENT_PIECES).map(move |piece| {
        let end = |i: usize| 2.0 * i as f32 / CRESCENT_PIECES as f32 - 1.0;
        let (from, to) = (end(piece), end(piece + 1));
        let profile = [rim(from, 1.0), rim(to, 1.0), rim(to, -1.0), rim(from, -1.0)];
        Solid::prism(&profile, -CRESCENT_HALF_DEPTH, CRESCENT_HALF_DEPTH)
    })
}

#[cfg(test)]
mod tests {
    use super::super::layout::CROWN;
    use super::*;

    /// The horns are laid for the crown they carry.
    #[test]
    fn the_crown_is_as_big_as_the_layout_takes_it_for() {
        let dressing: f32 = [finial(), hook(HOOK_CLEARANCE)]
            .into_iter()
            .chain(tip())
            .chain(tip())
            .map(|solid| solid.hull().compute_volume())
            .sum();
        let bulk = key().hull().compute_volume() + dressing;
        assert!((bulk / CROWN - 1.0).abs() < 0.1, "the crown is {bulk} m³");
    }
}
