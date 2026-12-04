//! The parts of bodies creatures are put together from: bare human legs and
//! feet, hands that grip, and eyes.
//!
//! ```text
//!   thigh, shin, foot   modelled for the stilt rig's bones (`animation::
//!                       stilts::Joint`): each about its own joint
//!   hand                about its wrist, fingers along +Z, curling to −Y
//!   eyeball             about its middle, looking along +Z
//!   flesh()             a clay form skinned and painted as living skin
//!   add_flesh(), add_foot()   the same as shapes in a sculpture's part, the
//!                       skin's tints marked where the limb lay (`look::InFrame`)
//! ```
//!
//! The meshes are the old way, kept for the creatures not yet sculptures;
//! a sculpted creature adds the clay (`thigh`, `shin`, `foot_clay`) to its
//! part with `add_flesh` or `add_foot`.
//!
//! Bosch's creatures unsettle because the parts are a person's and the
//! whole is not, so these are modelled as a person's: a kneecap and a calf,
//! an ankle bone, five toes, knuckles, a wet eye with a ring round its iris.

use std::f32::consts::PI;

use nalgebra::{Isometry3, UnitQuaternion, Vector2, Vector3, Vector4};

use super::look::{InFrame, Painted};
use super::palette::Paint;
use crate::animation::FootSide;
use crate::geometry::{generate_sphere_indices, generate_sphere_vertices};
use crate::model::{Mesh, MeshPrimitive};
use crate::rendering::colour::Colour;
use crate::sculpture::{Blush, Grime, Mottle, Part, Slot, Spot, Spots, Tint, Veins};
use crate::shape::{Clay, Ellipsoid, Lathe, Lump, Relief, Shape};
use crate::utils::noise::fbm_perlin_3d;

/// Skin as it is pressed in clay (linear): pale, where the blood is near
/// the surface, and on a sole or a palm.
pub const FLESH: (f32, f32, f32) = (0.5, 0.37, 0.3);
pub const FLUSH: (f32, f32, f32) = (0.52, 0.27, 0.23);
pub const SOLE: (f32, f32, f32) = (0.55, 0.36, 0.28);
/// A nail.
pub const NAIL: (f32, f32, f32) = (0.5, 0.42, 0.32);

/// How far above the sole an ankle turns, m: where a shin ends and where
/// a foot's ankle bone sits, so the two stay joined however the shin leans
/// over the foot.
pub const ANKLE_RISE: f32 = 0.05;

/// How far forward of the ankle a foot's middle is, as a share of its
/// length: the heel is short behind the leg and the toes long ahead, so
/// the back of the leg runs down into the heel.
const FOOT_AHEAD: f32 = 0.1;

/// Side of the grid flesh is skinned from, m, for a limb and for a hand or
/// a foot, whose toes need more.
pub const LIMB_GRAIN: f32 = 0.009;
pub const DIGIT_GRAIN: f32 = 0.0042;

/// The uneven colour of skin.
const SKIN_MOTTLE: Mottle = Mottle {
    frequency: 11.0,
    value: 0.16,
    warmth: 0.12,
    seed: 81,
};

/// Veins under it: few, faint and blue.
const SKIN_VEINS: Veins = Veins {
    frequency: 9.0,
    width: 0.03,
    tint: Vector3::new(0.78, 0.84, 0.95),
    seed: 82,
};

/// Blotches: broad patches where the blood sits nearer the skin.
const SKIN_BLOTCHES: Mottle = Mottle {
    frequency: 3.5,
    value: 0.16,
    warmth: 0.3,
    seed: 84,
};

/// Stubble: close-set dark points, seen only where the skin is skinned
/// finely enough to hold them.
const SKIN_STUBBLE: Spots = Spots {
    frequency: 110.0,
    presence: 0.55,
    radius: (0.2, 0.34),
    tint: Vector3::new(0.72, 0.66, 0.62),
    salt: 85,
};

/// Moles and freckles.
const SKIN_MOLES: Spots = Spots {
    frequency: 26.0,
    presence: 0.16,
    radius: (0.12, 0.3),
    tint: Vector3::new(0.55, 0.38, 0.3),
    salt: 83,
};

/// `clay` skinned from a grid of `grain` metres and painted as living
/// skin.
pub fn flesh(clay: &Clay, grain: f32) -> MeshPrimitive {
    let mut mesh = clay.skin(grain, Paint::Skin.id());
    paint_skin(&mut mesh);
    mesh
}

/// Paint a mesh's skin as [`flesh`] does, by where each vertex is: for
/// skin painted where it lay before it was stretched.
pub fn paint_skin(mesh: &mut MeshPrimitive) {
    SKIN_MOTTLE.paint(mesh);
    SKIN_BLOTCHES.paint(mesh);
    SKIN_VEINS.paint(mesh);
    SKIN_STUBBLE.paint(mesh);
    SKIN_MOLES.paint(mesh);
}

/// +1 for the side whose inner edge (its big toe, its thumb) lies toward
/// −X, −1 for the other. The rig hangs the left leg on +X.
fn inward(side: FootSide) -> f32 {
    match side {
        FootSide::Left => -1.0,
        FootSide::Right => 1.0,
    }
}

/// A bare thigh `length` long and `girth` thick at the hip: the hip at its
/// origin, the knee `length` below it, the kneecap toward +Z.
pub fn thigh(length: f32, girth: f32) -> Clay {
    Clay::new(0.6 * girth)
        .add(
            Lump::limb((0.0, 0.04, 0.0), (0.0, -length, 0.0), (girth, 0.62 * girth)),
            FLESH,
        )
        // The muscle over the front of it, and the hamstring behind.
        .add(
            Lump::mass(
                (0.8 * girth, 0.34 * length, 0.7 * girth),
                (0.0, -0.4 * length, 0.3 * girth),
            ),
            FLESH,
        )
        .add(
            Lump::mass(
                (0.7 * girth, 0.3 * length, 0.6 * girth),
                (0.0, -0.45 * length, -0.32 * girth),
            ),
            FLESH,
        )
        // The kneecap, proud of the joint.
        .smoothing(0.22 * girth)
        .add(
            Lump::mass(
                (0.36 * girth, 0.4 * girth, 0.26 * girth),
                (0.0, -length + 0.1 * girth, 0.36 * girth),
            ),
            FLUSH,
        )
}

/// A bare shin `length` long under a thigh of `girth`: the knee at its
/// origin, the ground `length` below it. It ends in an ankle,
/// [`ANKLE_RISE`] short of the ground.
pub fn shin(length: f32, girth: f32) -> Clay {
    let ankle = -length + ANKLE_RISE;
    Clay::new(0.5 * girth)
        .add(
            Lump::limb(
                (0.0, 0.0, 0.0),
                (0.0, ankle, 0.0),
                (0.6 * girth, 0.3 * girth),
            ),
            FLESH,
        )
        // The calf, high on the back.
        .add(
            Lump::mass(
                (0.5 * girth, 0.24 * length, 0.52 * girth),
                (0.0, -0.3 * length, -0.3 * girth),
            ),
            FLESH,
        )
        .smoothing(0.2 * girth)
        // The edge of the shin bone down the front.
        .add(
            Lump::limb(
                (0.0, -0.1 * length, 0.42 * girth),
                (0.0, ankle + 0.05, 0.2 * girth),
                (0.16 * girth, 0.1 * girth),
            ),
            FLESH,
        )
        // The tendon from the calf down the back to the heel.
        .add(
            Lump::limb(
                (0.0, -0.45 * length, -0.42 * girth),
                (0.0, ankle + 0.01, -0.36 * girth),
                (0.16 * girth, 0.12 * girth),
            ),
            FLESH,
        )
        .add(Lump::ball(0.2 * girth, (0.3 * girth, ankle, -0.02)), FLUSH)
        .add(
            Lump::ball(0.2 * girth, (-0.3 * girth, ankle + 0.012, -0.02)),
            FLUSH,
        )
}

/// A bare foot `length` long, standing on y = 0 with the leg coming down
/// onto its origin: toes toward +Z, the big toe on the inner side.
pub fn foot(length: f32, side: FootSide) -> MeshPrimitive {
    let mut mesh = flesh(&foot_clay(length, side), foot_grain(length));
    walked_on(length).paint(&mut mesh);
    mesh
}

/// The side of the grid a foot `length` long is skinned from, m: fine
/// enough for its toes.
pub fn foot_grain(length: f32) -> f32 {
    DIGIT_GRAIN.max(0.02 * length)
}

/// The dirt a foot `length` long has walked in, about the foot.
fn walked_on(length: f32) -> Grime {
    Grime {
        below: 0.012,
        fade: 0.07 * length + 0.02,
        tint: Vector3::new(0.42, 0.34, 0.27),
    }
}

/// A bare foot `length` long as [`foot`] makes it, in clay.
pub fn foot_clay(length: f32, side: FootSide) -> Clay {
    let l = length;
    let inner = inward(side);
    let ahead = FOOT_AHEAD * l;
    let mut clay = Clay::new(0.07 * l)
        // Heel, the column of the ankle over it, and the instep running
        // down to the ball of the foot.
        .add(Lump::ball(0.14 * l, (0.0, 0.14 * l, ahead - 0.2 * l)), SOLE)
        // The ankle bone the shin turns on, and the tendon from the heel
        // up the back of it.
        .add(Lump::ball(0.13 * l, (0.0, ANKLE_RISE, 0.0)), FLESH)
        .add(
            Lump::limb(
                (0.0, 0.16 * l, ahead - 0.26 * l),
                (0.0, ANKLE_RISE + 0.015, -0.07 * l),
                (0.05 * l, 0.04 * l),
            ),
            FLESH,
        )
        .add(
            Lump::limb(
                (0.0, 0.22 * l, ahead - 0.06 * l),
                (0.0, 0.1 * l, ahead + 0.42 * l),
                (0.17 * l, 0.1 * l),
            ),
            FLESH,
        )
        .add(
            Lump::mass(
                (0.2 * l, 0.075 * l, 0.17 * l),
                (0.01 * l * inner, 0.08 * l, ahead + 0.4 * l),
            ),
            SOLE,
        )
        .smoothing(0.025 * l);
    // Five toes, the big one inside and each shorter and thinner outward:
    // across, how far forward its root is, how long, how thick.
    let toes: [(f32, f32, f32, f32); 5] = [
        (0.13, 0.5, 0.25, 0.062),
        (0.05, 0.53, 0.2, 0.042),
        (-0.025, 0.52, 0.18, 0.04),
        (-0.095, 0.5, 0.15, 0.037),
        (-0.155, 0.46, 0.12, 0.034),
    ];
    for (across, root, reach, thick) in toes {
        let root = root + FOOT_AHEAD;
        let x = across * l * inner;
        // Splayed a little from the foot's middle line, and bent at its
        // one knuckle so its pad rests on the ground.
        let splay = across * 0.25 * inner;
        let knuckle = (
            x + splay * 0.5 * reach * l,
            0.085 * l,
            (root + 0.55 * reach) * l,
        );
        let tip = (
            x + splay * reach * l,
            0.5 * thick * l + 0.004,
            (root + reach) * l,
        );
        clay = clay
            .add(
                Lump::limb(
                    (x, 0.075 * l, root * l),
                    knuckle,
                    (thick * l, 0.9 * thick * l),
                ),
                FLESH,
            )
            .add(
                Lump::limb(knuckle, tip, (0.9 * thick * l, 0.8 * thick * l)),
                FLUSH,
            )
            // The nail, set into the top of its tip.
            .add(
                Lump::mass(
                    (0.6 * thick * l, 0.2 * thick * l, 0.55 * thick * l),
                    (tip.0, tip.1 + 0.62 * thick * l, tip.2 - 0.25 * thick * l),
                ),
                NAIL,
            );
    }
    clay
}

/// `part` with `limb` placed by `at` in `slot`, its skin painted where the
/// limb lay before it was placed, as [`flesh`] paints it.
pub fn add_flesh(part: Part, limb: impl Shape + 'static, at: Isometry3<f32>, slot: Slot) -> Part {
    part.shape_at(limb, at, slot)
        .tint(
            slot,
            InFrame {
                tint: SKIN_MOTTLE,
                placed: at,
            },
        )
        .tint(
            slot,
            InFrame {
                tint: SKIN_BLOTCHES,
                placed: at,
            },
        )
        .tint(
            slot,
            InFrame {
                tint: SKIN_VEINS,
                placed: at,
            },
        )
        .tint(
            slot,
            InFrame {
                tint: SKIN_STUBBLE,
                placed: at,
            },
        )
        .tint(
            slot,
            InFrame {
                tint: SKIN_MOLES,
                placed: at,
            },
        )
}

/// `part` with a bare foot `length` long placed by `at` in `slot`, as
/// [`foot`] makes and paints it.
pub fn add_foot(part: Part, length: f32, side: FootSide, at: Isometry3<f32>, slot: Slot) -> Part {
    // The gap between two toes may close at a coarser grid.
    let foot = foot_clay(length, side)
        .grain(foot_grain(length))
        .may_close(1);
    add_flesh(part, foot, at, slot).tint(
        slot,
        InFrame {
            tint: walked_on(length),
            placed: at,
        },
    )
}

/// The fingers: across the palm (shares of the hand's length, toward the
/// thumb), and how long against the middle one.
const FINGERS: [(f32, f32); 4] = [(-0.15, 0.86), (-0.05, 1.0), (0.05, 0.94), (0.145, 0.76)];

/// Which way a finger's bone runs `turns` joints into a curl of `curl`
/// radians a joint.
fn finger_bend(curl: f32, turns: f32) -> Vector3<f32> {
    UnitQuaternion::from_axis_angle(&Vector3::x_axis(), curl * turns) * Vector3::z()
}

/// The three bones of a finger `long` against the middle one, `across` the
/// palm, of a hand `size` long curled `curl`: where each starts and ends,
/// and how thick it is where it starts.
fn finger_bones(
    size: f32,
    curl: f32,
    across: f32,
    long: f32,
) -> [(Vector3<f32>, Vector3<f32>, f32); 3] {
    let reach = 0.56 * size * long;
    let mut at = Vector3::new(across * size, 0.0, 0.44 * size);
    let mut thick = 0.03 * size;
    let mut bones = [(Vector3::zeros(), Vector3::zeros(), 0.0); 3];
    for (bone, share) in [0.45, 0.3, 0.25].into_iter().enumerate() {
        let next = at + finger_bend(curl, bone as f32 + 0.6) * reach * share;
        bones[bone] = (at, next, thick);
        at = next;
        thick *= 0.86;
    }
    bones
}

/// Where a hand `size` long whose fingers curl `curl` holds a pipe, in the
/// hand's frame ([`hand`]), and the radius of the thickest pipe it closes
/// round there without a finger or the palm passing into it: the point
/// within the middle finger's curl furthest from every finger and the
/// palm.
pub fn grip(size: f32, curl: f32) -> (Vector3<f32>, f32) {
    let bones: Vec<_> = FINGERS
        .iter()
        .flat_map(|&(across, long)| finger_bones(size, curl, across, long))
        .collect();
    // In the plane the fingers curl in: a finger is a line there.
    let clearance = |y: f32, z: f32| {
        let point = Vector3::new(0.0, y, z);
        let palm = -PALM_HALF_DEPTH * size - y;
        bones
            .iter()
            .map(|(from, to, thick)| {
                let (from, to) = (
                    Vector3::new(0.0, from.y, from.z),
                    Vector3::new(0.0, to.y, to.z),
                );
                let run = to - from;
                let t = ((point - from).dot(&run) / run.norm_squared()).clamp(0.0, 1.0);
                (point - (from + run * t)).norm() - thick
            })
            .fold(palm, f32::min)
    };
    let middle = finger_bones(size, curl, 0.0, 1.0);
    let (mut low, mut high) = (Vector3::repeat(f32::MAX), Vector3::repeat(f32::MIN));
    for (from, to, _) in middle {
        low = low.inf(&from).inf(&to);
        high = high.sup(&from).sup(&to);
    }
    let steps = 60;
    let mut best = (Vector3::new(0.0, low.y, low.z), f32::MIN);
    for i in 0..=steps {
        for j in 0..=steps {
            let y = low.y + (high.y - low.y) * i as f32 / steps as f32;
            let z = low.z + (high.z - low.z) * j as f32 / steps as f32;
            let clear = clearance(y, z);
            if clear > best.1 {
                best = (Vector3::new(0.0, y, z), clear);
            }
        }
    }
    best
}

/// Half the depth of the palm, as a share of the hand's length.
const PALM_HALF_DEPTH: f32 = 0.06;

/// A hand `size` long from wrist to fingertip, its wrist at the origin and
/// its fingers along +Z, each joint of them curled `curl` radians toward
/// −Y: a little for a hand at rest, more to grip an edge. The thumb is on
/// the inner side.
pub fn hand(size: f32, curl: f32, side: FootSide) -> Clay {
    let s = size;
    let inner = inward(side);
    let mut clay = Clay::new(0.05 * s)
        .add(
            Lump::limb(
                (0.0, 0.0, -0.3 * s),
                (0.0, 0.0, 0.05 * s),
                (0.12 * s, 0.13 * s),
            ),
            FLESH,
        )
        .add(
            Lump::mass(
                (0.19 * s, PALM_HALF_DEPTH * s, 0.22 * s),
                (0.0, 0.0, 0.26 * s),
            ),
            FLESH,
        )
        .smoothing(0.016 * s);
    for (across, long) in FINGERS {
        let bones = finger_bones(s, curl, across * inner, long);
        // Three bones, each curled on from the last, with the knuckle each
        // turns on standing under thin skin.
        for (bone, (at, next, thick)) in bones.into_iter().enumerate() {
            let along = (next - at).normalize();
            let colour = if bone == 0 { FLESH } else { FLUSH };
            let back = Vector3::x().cross(&along);
            let knuckle = at - back * 0.25 * thick;
            clay = clay
                .add(
                    Lump::limb(
                        (at.x, at.y, at.z),
                        (next.x, next.y, next.z),
                        (thick, 0.86 * thick),
                    ),
                    colour,
                )
                .add(
                    Lump::ball(1.16 * thick, (knuckle.x, knuckle.y, knuckle.z)),
                    FLUSH,
                );
        }
        let (_, at, thick) = bones[2];
        let thick = 0.86 * thick;
        // The nail, laid along the back of the last bone.
        let along = finger_bend(curl, 2.6);
        let back = Vector3::x().cross(&along);
        let nail = at - along * 0.05 * s - back * 0.9 * thick;
        clay = clay.add(
            Lump::Ball(Ellipsoid {
                radii: Vector3::new(0.026 * s, 0.009 * s, 0.045 * s),
                centre: nail,
                turn: UnitQuaternion::rotation_between(&Vector3::z(), &along)
                    .unwrap_or_else(UnitQuaternion::identity),
            }),
            NAIL,
        );
    }
    // The thumb: from the heel of the palm, tucked in under it.
    let root = Vector3::new(0.15 * s * -inner, -0.02 * s, 0.12 * s);
    let knuckle = root + Vector3::new(0.03 * s * -inner, -0.06 * s, 0.05 * s);
    let tip = knuckle + Vector3::new(0.04 * s * inner, -0.04 * s - 0.03 * s * curl, 0.07 * s);
    clay.add(
        Lump::limb(
            (root.x, root.y, root.z),
            (knuckle.x, knuckle.y, knuckle.z),
            (0.06 * s, 0.048 * s),
        ),
        FLESH,
    )
    .add(
        Lump::limb(
            (knuckle.x, knuckle.y, knuckle.z),
            (tip.x, tip.y, tip.z),
            (0.046 * s, 0.04 * s),
        ),
        FLUSH,
    )
}

/// How an eye is coloured.
#[derive(Clone, Copy, Debug)]
pub struct EyeLook {
    /// The iris (linear).
    pub iris: (f32, f32, f32),
    /// How wide the iris is, as the angle from the eye's axis to its edge,
    /// radians, and how much of that the pupil takes.
    pub iris_angle: f32,
    pub pupil_share: f32,
    /// How bloodshot the white is, 0 to 1.
    pub bloodshot: f32,
}

impl Default for EyeLook {
    fn default() -> Self {
        Self {
            iris: (0.32, 0.4, 0.3),
            iris_angle: 0.48,
            pupil_share: 0.42,
            bloodshot: 0.45,
        }
    }
}

/// Segments round an eyeball: enough to carry the iris painted on it.
const EYE_SEGMENTS: u32 = 64;

/// An eyeball of `radius` about its own middle, looking along +Z: a wet
/// white run with blood from behind, an iris of fibres with a dark ring
/// round it, a pupil, and the bulge of the cornea over them.
pub fn eyeball(radius: f32, look: EyeLook) -> MeshPrimitive {
    let white = Vector3::new(0.86, 0.82, 0.72);
    let blood = Vector3::new(0.55, 0.06, 0.05);
    let iris = Vector3::new(look.iris.0, look.iris.1, look.iris.2);
    let mut vertices = generate_sphere_vertices(1.0, EYE_SEGMENTS, EYE_SEGMENTS, Colour::WHITE);
    for vertex in &mut vertices {
        // The sphere's own pole is +Y; the eye looks along +Z.
        let at = Vector3::new(vertex.pos.x, vertex.pos.z, vertex.pos.y);
        let off = at.z.clamp(-1.0, 1.0).acos();
        let round = at.y.atan2(at.x);
        let rim = look.iris_angle;

        let colour = if off < rim * look.pupil_share {
            Vector3::repeat(0.012)
        } else if off < rim {
            // Fibres running out from the pupil, paler near it, and a dark
            // ring where the iris meets the white.
            let out = (off / rim - look.pupil_share) / (1.0 - look.pupil_share);
            let fibre = fbm_perlin_3d(round.cos() * 9.0, round.sin() * 9.0, out * 1.5, 3, 0.6, 91);
            let ring = ((out - 0.78) / 0.22).clamp(0.0, 1.0);
            iris * (1.25 - 0.5 * out + 0.45 * fibre) * (1.0 - 0.75 * ring * ring)
        } else {
            // Veins that thicken toward the back of the eye, and the whole
            // white reddening there.
            let behind = ((off - rim) / (PI * 0.75 - rim)).clamp(0.0, 1.0);
            let field = fbm_perlin_3d(at.x * 3.2, at.y * 3.2, at.z * 3.2, 3, 0.55, 92);
            let vein = (1.0 - field.abs() * 8.0).clamp(0.0, 1.0);
            let red =
                look.bloodshot * (vein * vein * (0.25 + 0.75 * behind) + 0.35 * behind * behind);
            white.lerp(&blood, red.clamp(0.0, 0.9))
        };
        // The cornea stands a little proud of the ball.
        let bulge = 1.0 + 0.07 * (1.0 - (off / (rim * 1.25)).min(1.0).powi(2)).max(0.0);
        vertex.pos = at * radius * bulge;
        vertex.normal = at;
        vertex.color = Vector4::new(colour.x, colour.y, colour.z, 1.0);
        vertex.tex_coords = Vector2::zeros();
    }
    // Swapping two axes turned the sphere inside out: wind it back.
    let mut indices = generate_sphere_indices(EYE_SEGMENTS, EYE_SEGMENTS);
    for triangle in indices.chunks_exact_mut(3) {
        triangle.swap(1, 2);
    }
    MeshPrimitive::new(Mesh::new(vertices, indices), Paint::Wet.id())
}

/// A lid for an eye of `radius` at the origin looking along +Z: a cap of
/// skin over its top (or under it, for a lower lid) that reaches `cover`
/// radians down from the crown, hinged to turn about the X axis.
pub fn eyelid(radius: f32, cover: f32, lower: bool, colour: (f32, f32, f32)) -> MeshPrimitive {
    let outer = radius * 1.09;
    let sign = if lower { -1.0 } else { 1.0 };
    // A shell round the eye, with everything past the lid's edge cut away
    // by a ball so large its side is nearly a plane.
    let edge = outer * cover.cos();
    let huge = 40.0 * radius;
    let clay = Clay::new(0.0)
        .add(Lump::ball(outer, (0.0, 0.0, 0.0)), colour)
        .hollow(0.09 * radius)
        // Creased, as a lid is that has been held open too long.
        .relief(Relief::Folds {
            along: Vector3::x(),
            frequency: 3.5 / radius,
            depth: 0.012 * radius,
            seed: 86,
        })
        .cut(
            Lump::ball(huge, (0.0, sign * (edge - huge), 0.0)),
            0.03 * radius,
        );
    let mut mesh = clay.skin((0.07 * radius).max(0.0025), Paint::Skin.id());
    SKIN_MOTTLE.paint(&mut mesh);
    // Raw and wet along its edge.
    for vertex in &mut mesh.vertices {
        let from_edge = ((sign * vertex.pos.y - edge) / (0.16 * radius)).clamp(0.0, 1.0);
        let raw = 1.0 - from_edge;
        vertex.color.x *= 1.0 - 0.1 * raw;
        vertex.color.y *= 1.0 - 0.5 * raw;
        vertex.color.z *= 1.0 - 0.5 * raw;
    }
    Blush {
        at: Vector3::new(0.0, sign * outer, 0.0),
        radius: 0.9 * radius,
        tint: Vector3::new(0.86, 0.8, 0.82),
    }
    .paint(&mut mesh);
    mesh
}

/// Rings from the back of a sculpted eye to its front, and sides round it:
/// enough to carry the iris painted on it.
const EYE_RINGS: u32 = 64;
const EYE_SIDES: u32 = 64;

/// The paint of an eye coloured as `look` says, at `at`, the way out from
/// its middle (the eye looking along +Z): the white run with blood from
/// behind, the iris's fibres and the dark ring round it, the pupil.
fn eye_colour(at: Vector3<f32>, look: &EyeLook) -> Vector3<f32> {
    let white = Vector3::new(0.86, 0.82, 0.72);
    let blood = Vector3::new(0.55, 0.06, 0.05);
    let iris = Vector3::new(look.iris.0, look.iris.1, look.iris.2);
    let off = at.z.clamp(-1.0, 1.0).acos();
    let round = at.y.atan2(at.x);
    let rim = look.iris_angle;
    if off < rim * look.pupil_share {
        Vector3::repeat(0.012)
    } else if off < rim {
        let out = (off / rim - look.pupil_share) / (1.0 - look.pupil_share);
        let fibre = fbm_perlin_3d(round.cos() * 9.0, round.sin() * 9.0, out * 1.5, 3, 0.6, 91);
        let ring = ((out - 0.78) / 0.22).clamp(0.0, 1.0);
        iris * (1.25 - 0.5 * out + 0.45 * fibre) * (1.0 - 0.75 * ring * ring)
    } else {
        // Veins that thicken toward the back of the eye, and the whole
        // white reddening there.
        let behind = ((off - rim) / (PI * 0.75 - rim)).clamp(0.0, 1.0);
        let field = fbm_perlin_3d(at.x * 3.2, at.y * 3.2, at.z * 3.2, 3, 0.55, 92);
        let vein = (1.0 - field.abs() * 8.0).clamp(0.0, 1.0);
        let red = look.bloodshot * (vein * vein * (0.25 + 0.75 * behind) + 0.35 * behind * behind);
        white.lerp(&blood, red.clamp(0.0, 0.9))
    }
}

/// `part` with an eyeball of `radius` placed by `at` in `slot`, as
/// [`eyeball`] makes it: about its own middle, looking along +Z, the cornea
/// standing a little proud of the ball, painted as `look` says.
pub fn add_eyeball(part: Part, radius: f32, look: EyeLook, at: Isometry3<f32>, slot: Slot) -> Part {
    let rim = look.iris_angle;
    // From the back of the eye (−Z) round to the front of its cornea.
    let profile = (0..=EYE_RINGS)
        .map(|ring| {
            let off = PI * (1.0 - ring as f32 / EYE_RINGS as f32);
            let bulge = 1.0 + 0.07 * (1.0 - (off / (rim * 1.25)).min(1.0).powi(2)).max(0.0);
            (radius * bulge * off.sin(), radius * bulge * off.cos())
        })
        .collect();
    // A lathe turns about +Y; the eye looks along +Z.
    let upright = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI / 2.0);
    let painted = Painted(move |spot: &Spot, _| {
        eye_colour(
            spot.pos.try_normalize(1e-9).unwrap_or_else(Vector3::z),
            &look,
        )
    });
    part.shape_at(
        Lathe::new(profile, EYE_SIDES),
        at * Isometry3::from_parts(Vector3::zeros().into(), upright),
        slot,
    )
    .tint(
        slot,
        InFrame {
            tint: painted,
            placed: at,
        },
    )
}

/// The paint of living skin at `spot`, `paint` the colour there before it,
/// as [`flesh`] paints it: for skin painted where it lay before it was
/// stretched (a cheek blown out of a face).
pub fn skin_over(spot: &Spot, paint: Vector3<f32>) -> Vector3<f32> {
    let tints: [&dyn Tint; 5] = [
        &SKIN_MOTTLE,
        &SKIN_BLOTCHES,
        &SKIN_VEINS,
        &SKIN_STUBBLE,
        &SKIN_MOLES,
    ];
    tints
        .iter()
        .fold(paint, |paint, tint| tint.over(spot, paint))
}

/// Sides round a sculpted eyelid at its finest, and points along each arc
/// of its profile.
const LID_SIDES: u32 = 48;
const LID_ARC_POINTS: usize = 14;

/// `part` with a lid for an eye of `radius` placed by `at` in `slot`, as
/// [`eyelid`] makes and paints it: about the eye's middle, the eye looking
/// along +Z, a cap of skin over its top (or under it, for a lower lid)
/// reaching `cover` radians down from the crown, cut off square to the
/// axis it is hinged on.
pub fn add_eyelid(
    part: Part,
    radius: f32,
    cover: f32,
    lower: bool,
    colour: (f32, f32, f32),
    at: Isometry3<f32>,
    slot: Slot,
) -> Part {
    let outer = radius * 1.09;
    let sign = if lower { -1.0 } else { 1.0 };
    let edge = outer * cover.cos();
    // Turned about +Y, the inside from its crown down to the cut, across
    // the cut and up the outside to the crown again; a lower lid is the
    // same cap turned over.
    let inner_cover = (edge / radius).clamp(-1.0, 1.0).acos();
    let arc = |reach: f32, from: f32, to: f32| {
        (0..LID_ARC_POINTS).map(move |step| {
            let t = step as f32 / (LID_ARC_POINTS - 1) as f32;
            let angle = from + (to - from) * t;
            (reach * angle.sin(), reach * angle.cos())
        })
    };
    let mut profile: Vec<(f32, f32)> = arc(radius, 0.0, inner_cover).collect();
    profile.push(*profile.last().unwrap_or(&(0.0, 0.0)));
    let rim = (outer * cover.sin(), edge);
    profile.extend([rim, rim]);
    profile.extend(arc(outer, cover, 0.0).skip(1));
    let lid = Lathe::new(profile, LID_SIDES).colour(Colour::rgb(colour.0, colour.1, colour.2));
    let turned = if lower {
        UnitQuaternion::from_axis_angle(&Vector3::z_axis(), PI)
    } else {
        UnitQuaternion::identity()
    };

    let raw_edge = Painted(move |spot: &Spot, paint: Vector3<f32>| {
        let from_edge = ((sign * spot.pos.y - edge) / (0.16 * radius)).clamp(0.0, 1.0);
        let raw = 1.0 - from_edge;
        paint.component_mul(&Vector3::new(
            1.0 - 0.1 * raw,
            1.0 - 0.5 * raw,
            1.0 - 0.5 * raw,
        ))
    });
    let blush = Blush {
        at: Vector3::new(0.0, sign * outer, 0.0),
        radius: 0.9 * radius,
        tint: Vector3::new(0.86, 0.8, 0.82),
    };
    part.shape_at(lid, at * turned, slot)
        .tint(
            slot,
            InFrame {
                tint: SKIN_MOTTLE,
                placed: at,
            },
        )
        .tint(
            slot,
            InFrame {
                tint: raw_edge,
                placed: at,
            },
        )
        .tint(
            slot,
            InFrame {
                tint: blush,
                placed: at,
            },
        )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_leg_reaches_from_hip_to_ground_and_stands_on_five_toes() {
        let thigh = flesh(&thigh(0.4, 0.07), 0.01);
        let low = thigh
            .vertices
            .iter()
            .map(|v| v.pos.y)
            .fold(f32::MAX, f32::min);
        assert!((-0.47..-0.4).contains(&low), "a thigh ends at {low}");

        let foot = foot(0.24, FootSide::Left);
        let sole = foot
            .vertices
            .iter()
            .map(|v| v.pos.y)
            .fold(f32::MAX, f32::min);
        assert!(sole.abs() < 0.012, "its sole is at {sole}");
        let toes = foot
            .vertices
            .iter()
            .map(|v| v.pos.z)
            .fold(f32::MIN, f32::max);
        assert!((0.17..0.22).contains(&toes), "its toes reach {toes}");
        // The heel is short behind the ankle, a quarter of the foot at most.
        let heel = foot
            .vertices
            .iter()
            .map(|v| v.pos.z)
            .fold(f32::MAX, f32::min);
        assert!(heel > -0.25 * (toes - heel), "its heel reaches {heel}");
        // The big toe is the furthest forward, and on the inner side: −X
        // for a left foot.
        let foremost = foot
            .vertices
            .iter()
            .max_by(|a, b| a.pos.z.total_cmp(&b.pos.z))
            .unwrap();
        assert!(
            foremost.pos.x < -0.01,
            "the big toe is at x {}",
            foremost.pos.x
        );
    }

    #[test]
    fn an_eye_is_dark_at_its_pupil_and_white_at_its_side() {
        let eye = eyeball(0.05, EyeLook::default());
        let at = |dir: Vector3<f32>| {
            let nearest = eye.vertices.iter().max_by(|a, b| {
                a.pos
                    .normalize()
                    .dot(&dir)
                    .total_cmp(&b.pos.normalize().dot(&dir))
            });
            *nearest.unwrap()
        };
        assert!(at(Vector3::z()).color.x < 0.05, "no pupil ahead");
        assert!(at(Vector3::x()).color.x > 0.6, "no white at the side");
        // Wound to face outward.
        let t = &eye.indices[..3];
        let [a, b, c] = [t[0], t[1], t[2]].map(|i| eye.vertices[i as usize].pos);
        let face = (b - a).cross(&(c - a));
        assert!(
            face.dot(&((a + b + c) / 3.0)) > 0.0,
            "the eye is inside out"
        );
    }

    #[test]
    fn a_sculpted_eye_looks_where_it_is_turned_and_faces_out() {
        use crate::sculpture::Sculpture;

        // Turned to look along +X.
        let at = Isometry3::rotation(Vector3::y() * (PI / 2.0));
        let sculpted = Sculpture::new()
            .part(add_eyeball(
                Part::new(),
                0.05,
                EyeLook::default(),
                at,
                Slot(0),
            ))
            .sculpt();
        let eye = sculpted.rest_mesh(0, Slot(0));
        let toward = |dir: Vector3<f32>| {
            *eye.vertices
                .iter()
                .max_by(|a, b| {
                    a.pos
                        .normalize()
                        .dot(&dir)
                        .total_cmp(&b.pos.normalize().dot(&dir))
                })
                .unwrap()
        };
        let pupil = toward(Vector3::x());
        assert!(pupil.color.x < 0.05, "no pupil ahead");
        assert!(pupil.pos.norm() > 0.052, "no cornea standing proud");
        assert!(toward(Vector3::z()).color.x > 0.6, "no white at the side");
        for t in eye.indices.chunks_exact(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| eye.vertices[i as usize].pos);
            let face = (b - a).cross(&(c - a));
            assert!(
                face.dot(&((a + b + c) / 3.0)) >= -1e-9,
                "the eye is inside out"
            );
        }
    }

    #[test]
    fn a_sculpted_lid_caps_the_eye_from_its_crown_to_its_edge() {
        let radius = 0.045;
        let cover = 1.2;
        for lower in [false, true] {
            let part = add_eyelid(
                Part::new(),
                radius,
                cover,
                lower,
                FLESH,
                Isometry3::identity(),
                Slot(0),
            );
            let sculpture = crate::sculpture::Sculpture::new().part(part);
            for (_, shape) in sculpture.shapes() {
                crate::shape::measure::assert_honest(shape);
            }
            let sculpted = sculpture.sculpt();
            let lid = sculpted.rest_mesh(0, Slot(0));
            let sign = if lower { -1.0 } else { 1.0 };
            let crown = lid
                .vertices
                .iter()
                .map(|v| sign * v.pos.y)
                .fold(f32::MIN, f32::max);
            let rim = lid
                .vertices
                .iter()
                .map(|v| sign * v.pos.y)
                .fold(f32::MAX, f32::min);
            assert!(crown > radius, "its crown is at {crown}");
            let edge = 1.09 * radius * cover.cos();
            assert!(
                (rim - edge).abs() < 0.2 * radius,
                "its edge is at {rim}, not {edge}"
            );
            assert!(sculpted.levels() > 1);
            // Wound the way its vertices face, inside and out.
            for triangle in lid.indices.chunks_exact(3) {
                let [a, b, c] = [0, 1, 2].map(|i| lid.vertices[triangle[i] as usize]);
                let face = (b.pos - a.pos).cross(&(c.pos - a.pos));
                if face.norm() > 1e-9 {
                    assert!(face.dot(&(a.normal + b.normal + c.normal)) > 0.0);
                }
            }
        }
    }
}
