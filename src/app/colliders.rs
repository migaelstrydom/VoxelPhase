//! Every spawnable's colliders held to what it draws (`docs/COLLIDER_FIT.md`):
//! the one list of what is let off, and the door that keeps a new file
//! from making its colliders by hand.
//!
//! ```text
//!   a sculpted look ──▶ fit::HullFitter ──▶ colliders ──┐
//!   a ball, a box, a capsule that is its own look ───────┼──▶ the catalogue gauge
//!                                                        │     (fit_probe --catalogue)
//!   EXEMPTIONS, NOT_GAUGED: what it lets off, and why ───┘
//! ```
//!
//! Nothing is let off in silence: a kind whose colliders stray past the
//! tolerance has a line in [`EXEMPTIONS`] with its reason and a ceiling
//! that may only fall, a kind the gauge cannot judge has one in
//! [`NOT_GAUGED`], and a file that makes a hull or lays out colliders by
//! hand has one in `BY_HAND` or was there before the fitter (`PREDATES`).
//! The lists are counted (`fit_probe --catalogue`); they should shrink as
//! kinds move onto the fitter and stay as they are when a kind is added.

/// A kind of spawnable whose colliders are let stray past the tolerance.
#[derive(Debug, Clone, Copy)]
pub struct Exemption {
    /// The kind, as a level names it.
    pub kind: &'static str,
    /// How far its colliders may stand outside what it draws, m, whole or
    /// part by part; 0 for a kind that holds the tolerance that way.
    pub proud: f32,
    /// How far what it draws may stand outside its colliders, m; 0 for a
    /// kind that holds the tolerance that way.
    pub sunk: f32,
    /// Why it is let off.
    pub why: &'static str,
}

const fn let_off(kind: &'static str, proud_cm: f32, sunk_cm: f32, why: &'static str) -> Exemption {
    Exemption {
        kind,
        proud: proud_cm / 100.0,
        sunk: sunk_cm / 100.0,
        why,
    }
}

/// An outcrop's colliders are laid by hand over its form: phase 2 of the
/// design moves them onto cells cut from the form itself.
const OUTCROP: &str = "colliders laid by hand over its form; not yet cut from it";
/// A block drawn with its arrises worn round or bevelled, colliding as the
/// square block the look is worn from: it stands out at its corners.
const WORN_BLOCK: &str =
    "collides as the square block its look is worn or bevelled from; not yet fitted";
/// A creature collides as a contact envelope, a capsule or a ball, and
/// says apart what it stands for (`ColliderDesc::bulk`).
const CREATURE: &str = "a creature: it collides as a contact envelope by design";
/// Measured, and the cause not yet looked for.
const UNTRACED: &str = "measured, its cause not yet traced";
/// A plant is gauged with its leaves, which nothing collides with.
const LEAVES: &str = "gauged with its leaves, which nothing collides with";

/// Every kind let stray past the tolerance, with the furthest it strayed
/// when it was listed, in centimetres. A ceiling may only fall: the
/// catalogue gauge fails a kind that strays past its ceiling, and one
/// that has come to fit more than a centimetre better than it.
pub const EXEMPTIONS: &[Exemption] = &[
    let_off("Ashlar", 2.5, 0.0, WORN_BLOCK),
    let_off("Banana", 3.0, 22.5, UNTRACED),
    let_off("Brazier", 36.0, 14.5, "one hull from its feet to its lip on purpose, so that a walker pushes it and does not wedge under its bowl; what stands out of the hull is not yet traced"),
    let_off("ColumnDrum", 2.5, 0.0, UNTRACED),
    let_off("Coral", 7.5, 0.0, WORN_BLOCK),
    let_off("Cypress", 6.0, 25.5, LEAVES),
    let_off("FleshStone", 9.0, 5.0, WORN_BLOCK),
    let_off("Fountain", 13.5, 32.0, UNTRACED),
    let_off("Fruit", 9.5, 15.0, UNTRACED),
    let_off("GlazedOrb", 0.0, 30.5, UNTRACED),
    let_off("HoverSled", 13.5, 0.0, UNTRACED),
    let_off("IceBox", 6.0, 0.0, WORN_BLOCK),
    let_off("IceWall", 3.5, 0.0, WORN_BLOCK),
    let_off("Igloo", 2.5, 0.0, WORN_BLOCK),
    let_off("Menhir", 6.5, 0.0, "one hull stands over the dishes worn in its sides, and no cut brings a hull nearer them"),
    let_off("Outcrop", 69.5, 130.5, OUTCROP),
    let_off("Pendulum", 0.0, 115.5, "its arm is drawn and does not collide"),
    let_off("PlayWheel", 0.0, 4.0, UNTRACED),
    let_off("Pump", 4.5, 18.5, UNTRACED),
    let_off("Rock", 2.5, 0.0, UNTRACED),
    let_off("Roller", 20.5, 6.5, CREATURE),
    let_off("Timber", 5.0, 0.0, WORN_BLOCK),
    let_off("Trampoline", 0.0, 4.0, UNTRACED),
    let_off("Tree", 7.0, 11.5, LEAVES),
    let_off("Trilithon", 9.0, 0.0, UNTRACED),
    let_off("VoussoirArch", 12.0, 0.0, UNTRACED),
    let_off("Wicker", 8.0, 3.5, WORN_BLOCK),
];

/// A body that is moved and not simulated: the survey reads the bodies a
/// level's rest check judges, which are the dynamic ones.
const DRIVEN: &str = "driven, not dynamic: the survey does not reach it yet";
/// A thing to pick up has no body.
const PICKUP: &str = "a pickup: it has no body";

/// The kinds the catalogue gauge does not judge, and why not.
pub const NOT_GAUGED: &[(&str, &str)] = &[
    ("BellCarrier", CREATURE),
    ("EggWalker", CREATURE),
    ("FerryFish", DRIVEN),
    ("Fish", CREATURE),
    ("FishWalker", CREATURE),
    ("FlyingFish", CREATURE),
    ("HeartCritter", CREATURE),
    ("MovingPlatform", DRIVEN),
    ("Mussel", CREATURE),
    ("Peeper", CREATURE),
    ("Piper", CREATURE),
    ("Scroll", PICKUP),
    ("Shieldback", CREATURE),
    (
        "Shrub",
        "rooted, it has no body, and nothing collides with leaves",
    ),
    ("Solid", PICKUP),
    ("Stalker", CREATURE),
    ("Turtle", CREATURE),
];

/// The exemption `kind` has, if it has one.
pub fn exemption(kind: &str) -> Option<&'static Exemption> {
    EXEMPTIONS.iter().find(|exemption| exemption.kind == kind)
}

/// Why `kind` is not gauged, if it is listed as not.
pub fn not_gauged(kind: &str) -> Option<&'static str> {
    NOT_GAUGED
        .iter()
        .find(|(listed, _)| *listed == kind)
        .map(|(_, why)| *why)
}

/// The files that make a hull collider or lay out several colliders by
/// hand because a fitted one would be wrong, each with why. Add one only
/// with its reason.
#[cfg(test)]
const BY_HAND: &[(&str, &str)] = &[
    (
        "src/app/spawnables/brazier.rs",
        "one hull from its feet to its lip, so that a walker pushes it and does not wedge under its bowl",
    ),
    (
        "src/app/spawnables/dodecahedron.rs",
        "its hull is the solid it draws",
    ),
    (
        "src/app/spawnables/hex_prism.rs",
        "its hull is the solid it draws",
    ),
    (
        "src/app/spawnables/icosahedron.rs",
        "its hull is the solid it draws",
    ),
    (
        "src/app/spawnables/octahedron.rs",
        "its hull is the solid it draws",
    ),
    (
        "src/app/spawnables/tetrahedron.rs",
        "its hull is the solid it draws",
    ),
];

/// The files that made their colliders by hand before there was a fitter.
/// None may be added: the list only shrinks, as each moves onto the
/// fitter or earns a line in `BY_HAND`.
#[cfg(test)]
const PREDATES: &[&str] = &[
    "src/app/creatures/ferry_fish/def.rs",
    "src/app/spawnables/barrel/def.rs",
    "src/app/spawnables/blocks/ashlar/block.rs",
    "src/app/spawnables/blocks/coral/head.rs",
    "src/app/spawnables/blocks/drum/drum.rs",
    "src/app/spawnables/fence_post.rs",
    "src/app/spawnables/fountain/blocks.rs",
    "src/app/spawnables/fountain/tower.rs",
    "src/app/spawnables/framed_window.rs",
    "src/app/spawnables/glass_sheet.rs",
    "src/app/spawnables/house.rs",
    "src/app/spawnables/hover_sled/def.rs",
    "src/app/spawnables/ice/block.rs",
    "src/app/spawnables/outcrop/def.rs",
    "src/app/spawnables/outcrop/design.rs",
    "src/app/spawnables/pendulum.rs",
    "src/app/spawnables/plank_bridge.rs",
    "src/app/spawnables/play_wheel.rs",
    "src/app/spawnables/pump.rs",
    "src/app/spawnables/rock/def.rs",
    "src/app/spawnables/seesaw.rs",
    "src/app/spawnables/stone/block.rs",
    "src/app/spawnables/table.rs",
    "src/app/spawnables/temple.rs",
    "src/app/spawnables/trampoline.rs",
];

#[cfg(test)]
mod tests {
    use std::path::Path;

    use super::*;
    use crate::level::LevelObject;

    /// What a file that makes a hull collider by hand says.
    const A_HULL: &str = "ColliderDesc::convex_hull(";
    /// What a file says once for each ball, box or capsule it makes: one
    /// that is its own look is free, and more than one is a layout.
    const PRIMITIVES: [&str; 3] = [
        "ColliderDesc::sphere(",
        "ColliderDesc::box_shape(",
        "ColliderDesc::capsule(",
    ];

    /// Whether `source` makes a hull collider or lays out several
    /// colliders by hand, outside its tests.
    fn by_hand(source: &str) -> bool {
        let source = source
            .find("#[cfg(test)]\nmod tests")
            .map_or(source, |tests| &source[..tests]);
        let primitives: usize = PRIMITIVES
            .iter()
            .map(|made| source.matches(made).count())
            .sum();
        source.contains(A_HULL) || primitives > 1
    }

    #[test]
    fn a_hull_or_a_layout_is_by_hand_and_one_primitive_or_a_fitted_collider_is_not() {
        assert!(by_hand("let c = ColliderDesc::convex_hull(hull);"));
        assert!(by_hand(
            "ColliderDesc::box_shape(top); ColliderDesc::box_shape(leg);"
        ));
        assert!(!by_hand("ColliderDesc::sphere(radius)"));
        assert!(!by_hand(
            "for collider in fitted.colliders() { attach(collider) }"
        ));
        assert!(!by_hand(
            "ColliderDesc::sphere(r)\n#[cfg(test)]\nmod tests { ColliderDesc::convex_hull(h) }"
        ));
    }

    /// The door: a file under `app/` or `creature/` takes its colliders
    /// from the fitter, or is one ball, box or capsule, unless it is
    /// listed.
    #[test]
    fn no_collider_is_made_by_hand_but_what_is_listed() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR"));
        let listed = |file: &str| {
            BY_HAND.iter().any(|(listed, _)| *listed == file) || PREDATES.contains(&file)
        };
        let (mut unlisted, mut idle, mut seen) = (Vec::new(), Vec::new(), Vec::new());
        let mut pending = vec![root.join("src/app"), root.join("src/creature")];
        while let Some(dir) = pending.pop() {
            for entry in std::fs::read_dir(&dir).unwrap() {
                let path = entry.unwrap().path();
                if path.is_dir() {
                    pending.push(path);
                    continue;
                }
                let file = path
                    .strip_prefix(root)
                    .unwrap()
                    .to_string_lossy()
                    .replace('\\', "/");
                if !file.ends_with(".rs") || file == "src/app/colliders.rs" {
                    continue;
                }
                let made = by_hand(&std::fs::read_to_string(&path).unwrap());
                match (made, listed(&file)) {
                    (true, false) => unlisted.push(file.clone()),
                    (false, true) => idle.push(file.clone()),
                    _ => {}
                }
                seen.push(file);
            }
        }
        unlisted.sort();
        assert!(
            unlisted.is_empty(),
            "these make a hull collider or lay out several colliders by hand: take them from \
             fit::HullFitter (src/app/spawnables/README.md, \"Colliders\"), or say why not in \
             BY_HAND:\n{}",
            unlisted.join("\n")
        );
        assert!(
            idle.is_empty(),
            "these no longer make colliders by hand: take them off BY_HAND or PREDATES:\n{}",
            idle.join("\n")
        );
        let gone: Vec<&str> = BY_HAND
            .iter()
            .map(|(file, _)| *file)
            .chain(PREDATES.iter().copied())
            .filter(|file| !seen.iter().any(|seen| seen == file))
            .collect();
        assert!(gone.is_empty(), "listed and not there: {gone:?}");
    }

    #[test]
    fn what_is_let_off_is_a_kind_a_level_can_place_listed_once() {
        let kinds = LevelObject::kinds();
        let listed: Vec<&str> = EXEMPTIONS
            .iter()
            .map(|exemption| exemption.kind)
            .chain(NOT_GAUGED.iter().map(|(kind, _)| *kind))
            .collect();
        for (index, kind) in listed.iter().enumerate() {
            assert!(kinds.contains(kind), "{kind} is no kind a level can place");
            assert!(!listed[..index].contains(kind), "{kind} is listed twice");
        }
        for exemption in EXEMPTIONS {
            assert!(
                !exemption.why.is_empty(),
                "{} says no reason",
                exemption.kind
            );
            assert!(
                exemption.proud > 0.0 || exemption.sunk > 0.0,
                "{} is let off nothing",
                exemption.kind
            );
        }
    }

    #[test]
    fn every_kind_is_named_and_the_wrapper_is_not_one() {
        let kinds = LevelObject::kinds();
        assert!(kinds.contains(&"Menhir") && kinds.contains(&"Outcrop"));
        assert!(!kinds.contains(&"Dropped"));
    }
}
