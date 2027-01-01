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
//! tolerance has a line in [`EXEMPTIONS`] with its reason and ceilings
//! that may only fall, a kind the gauge cannot judge has one in
//! [`NOT_GAUGED`], and a file that makes a hull or lays out colliders by
//! hand has one in `BY_HAND` or was there before the fitter (`PREDATES`).
//! The lists are counted (`fit_probe --catalogue`); they should shrink as
//! kinds move onto the fitter and stay as they are when a kind is added.
//!
//! The door reads source, so it sees what a file says and not what it
//! does: a hull made by a route it does not know by name, or a layout it
//! cannot tell from one collider to a body, passes it. What holds those is
//! the catalogue gauge, which measures every kind whatever made it.

/// How far colliders may stray from what is drawn, m, each way: 0 for a
/// way the tolerance is held.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Astray {
    /// How far the colliders may stand outside what is drawn.
    pub proud: f32,
    /// How far what is drawn may stand outside the colliders.
    pub sunk: f32,
}

/// A kind of spawnable whose colliders are let stray past the tolerance.
#[derive(Debug, Clone, Copy)]
pub struct Exemption {
    /// The kind, as a level names it.
    pub kind: &'static str,
    /// What it is let off as it stands, whole: what the player and
    /// whatever rests on it meet.
    pub standing: Astray,
    /// What its parts are let off, each alone against its own look, as
    /// the loose piece it would be.
    pub parts: Astray,
    /// Why it is let off.
    pub why: &'static str,
}

/// `kind` let off these centimetres, proud and sunk, as it stands and
/// part by part.
const fn let_off(
    kind: &'static str,
    standing_cm: (f32, f32),
    parts_cm: (f32, f32),
    why: &'static str,
) -> Exemption {
    Exemption {
        kind,
        standing: Astray {
            proud: standing_cm.0 / 100.0,
            sunk: standing_cm.1 / 100.0,
        },
        parts: Astray {
            proud: parts_cm.0 / 100.0,
            sunk: parts_cm.1 / 100.0,
        },
        why,
    }
}

/// An outcrop stands as the triangles of its stone, reduced to within 3 cm
/// of it (`Tolerance::HELD`), where whatever else stands is held to 2 cm.
/// Once loose, each of its tiles is a hull wrapped round its look, which
/// bridges its stone's curve and folds by what the tiling lets it (12 cm),
/// and the odd one at an opening's rim, too small to split, by more. A glass
/// bubble is drawn a little past the ball it collides as, and one in an
/// opening at the foot is drawn whole and collides only above the floor,
/// under the ground.
const OUTCROP: &str = "it stands as triangles within 3 cm of its stone, its glass drawn a little past its ball; loose, a tile's hull bridges its stone by what the tiling lets it, and a rim tile too small to split by more; glass at the foot is drawn below the floor it collides above";
/// A block drawn with its arrises worn round or bevelled, colliding as the
/// square block the look is worn from: it stands out at its corners.
const WORN_BLOCK: &str =
    "collides as the square block its look is worn or bevelled from; not yet fitted";
/// A block drawn swollen out of its square: a hull fitted to it would be
/// round where a stack of them stands.
const SWOLLEN_BLOCK: &str = "collides as the square block its look swells out of and is rounded in from: the flat faces are what it stacks on, and a hull of swollen ones would rock";
/// Masonry that stands by its joints: each stone collides as the hull its
/// look is worn inward from.
const DRESSED_STONE: &str = "each stone collides as the hull its look is worn in from: the flat bearing faces meet and carry what stands on them, where fitted ones would not";
/// A creature collides as a contact envelope, a capsule or a ball, and
/// says apart what it stands for (`ColliderDesc::bulk`).
const CREATURE: &str = "a creature: it collides as a contact envelope by design";
/// Its file is one of `PREDATES`: a hull or a layout made by hand beside
/// the look, which has since drifted from it or never matched it.
const MADE_BY_HAND: &str = "colliders made by hand beside its look; not yet fitted";
/// A plant is gauged with its leaves, which nothing collides with.
const LEAVES: &str = "gauged with its leaves, which nothing collides with";

/// Every kind let stray past the tolerance, with the furthest it strayed
/// when it was listed, in centimetres: proud and sunk as it stands, then
/// proud and sunk part by part. A ceiling may only fall: the catalogue
/// gauge fails a kind that strays past one, and one that has come to fit
/// more than a centimetre better than it.
pub const EXEMPTIONS: &[Exemption] = &[
    let_off("Jar", (4.5, 3.0), (0.0, 0.0), "hulls bridge the loops of its handles and a little of its neck, and round a pithos's ropes and lid; closing those takes more hulls than a prop that rolls is worth"),
    let_off("Ashlar", (2.5, 0.0), (0.0, 0.0), WORN_BLOCK),
    let_off("Apple", (8.0, 25.0), (0.0, 0.0), "rolls, rights itself and floats as a ball, which it is hollower than at the stalk; its stalk and leaf are soft and touch nothing"),
    let_off("Banana", (3.5, 2.5), (0.0, 0.0), "four hulls bridge the inside of its curve and flatten its belly a little; holding the tolerance takes twice as many"),
    let_off("Brazier", (36.0, 14.5), (0.0, 0.0), "one hull from its feet to its lip on purpose, so that a walker pushes it and does not wedge under its bowl; what stands out of the hull is not yet traced"),
    let_off("ColumnDrum", (2.5, 0.0), (0.0, 0.0), MADE_BY_HAND),
    let_off("Coral", (7.5, 0.0), (7.5, 0.0), WORN_BLOCK),
    let_off("Cypress", (4.5, 25.5), (4.5, 25.5), LEAVES),
    let_off("FleshStone", (9.0, 5.0), (0.0, 0.0), SWOLLEN_BLOCK),
    let_off("Fountain", (16.0, 19.0), (16.0, 19.0), "one hull to a block that shatters bridges from its bead to its ends, the basin's disc lies midway between the tips of its petals and their troughs, and the arms' stems are drawn on into the base"),
    let_off("Fruit", (14.0, 39.0), (0.0, 0.0), "rolls, rights itself and floats as a ball, which a peach is flatter than at the top and a blackberry narrower than; stalks and leaves are soft and touch nothing"),
    let_off("GlazedOrb", (0.0, 2.5), (0.0, 0.0), "its gilt studs stand a little out of the ball it rolls on"),
    let_off("HoverSled", (0.0, 12.0), (0.0, 0.0), "its pods stand out under the corners of its belly and touch nothing: their upright sides would stop it at a ledge its belly rides up"),
    let_off("IceBox", (6.0, 0.0), (6.0, 0.0), WORN_BLOCK),
    let_off("IceWall", (3.5, 0.0), (3.5, 0.0), WORN_BLOCK),
    let_off("Igloo", (2.5, 0.0), (0.0, 0.0), WORN_BLOCK),
    let_off("Menhir", (6.5, 0.0), (0.0, 0.0), "one hull stands over the dishes worn in its sides, and no cut brings a hull nearer them"),
    let_off("Outcrop", (2.5, 5.0), (20.0, 35.5), OUTCROP),
    let_off("OysterShell", (4.5, 0.0), (0.0, 0.0), "the hulls round its lip bridge the lip's ripples; a hull to each ripple would double what it costs"),
    let_off("Pendulum", (0.0, 115.5), (0.0, 0.0), "its arm is drawn and does not collide"),
    let_off("PlayWheel", (0.0, 4.0), (0.0, 0.0), MADE_BY_HAND),
    let_off("Pomegranate", (13.0, 0.0), (0.0, 0.0), "one hull closes over the cup of its crown, which nothing is small enough to rest in"),
    let_off("Pump", (0.0, 3.0), (0.0, 0.0), "hulls of 64 corners leave the lobes of its bulb a little outside them"),
    let_off("Rock", (2.5, 0.0), (0.0, 0.0), MADE_BY_HAND),
    let_off("Roller", (20.5, 6.5), (0.0, 0.0), CREATURE),
    let_off("Timber", (5.0, 0.0), (5.0, 0.0), WORN_BLOCK),
    let_off("Trampoline", (0.0, 4.0), (0.0, 0.0), MADE_BY_HAND),
    let_off("Tree", (7.0, 11.5), (7.0, 11.5), LEAVES),
    let_off("Trilithon", (9.0, 0.0), (9.0, 0.0), DRESSED_STONE),
    let_off("VoussoirArch", (12.0, 0.0), (12.0, 0.0), DRESSED_STONE),
    let_off("Wicker", (8.0, 3.5), (8.0, 3.5), SWOLLEN_BLOCK),
];

/// A body that is moved and not simulated: the survey reads the bodies a
/// level's rest check judges, which physics moves or which stand held.
const DRIVEN: &str = "driven: the survey does not reach it yet";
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

/// The files that make a hull or lay out several colliders by hand and
/// are meant to, each with why. Add one only with its reason.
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
        "src/app/spawnables/fountain/blocks.rs",
        "the ball, rods and balls the base and arms are carved from, and the turned stone the rest weighs as",
    ),
    (
        "src/app/spawnables/fountain/tower.rs",
        "the collider of a wedge, which is the hull it was cut as",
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
        "src/app/spawnables/menhir.rs",
        "the hull it makes is the egg its look is worn from; what collides is fitted to the look",
    ),
    (
        "src/app/spawnables/octahedron.rs",
        "its hull is the solid it draws",
    ),
    (
        "src/app/spawnables/shared/models.rs",
        "`build_convex_hull` itself, which the files that predate the fitter call",
    ),
    (
        "src/app/spawnables/masonry/piece.rs",
        "each stone's hull is the flat-faced solid its look is dressed on; its flat bearing faces carry what stands on them",
    ),
    (
        "src/app/spawnables/masonry/solid.rs",
        "the hull of a flat-faced solid is the solid it draws",
    ),
    (
        "src/app/spawnables/temple/stylobate.rs",
        "the collider of a slab cracked off a paving block, which is the hull it was cut as",
    ),
    (
        "src/app/spawnables/tetrahedron.rs",
        "its hull is the solid it draws",
    ),
    (
        "src/app/spawnables/trilithon.rs",
        "the hull of each stone is what its look is worn in from; its flat bearing faces hold the gateway up",
    ),
    (
        "src/app/spawnables/voussoir_arch.rs",
        "the hull of each stone is what its look is worn in from; its flat joints carry the arch",
    ),
    (
        "src/creature/shell.rs",
        "re-shapes the colliders a creature already has as its shell breaks: shards of its hull, the thinner capsule and the lower box left",
    ),
    (
        "src/app/spawnables/shared/firewood.rs",
        "a box, and the wedges fire cracks it into, each the hull it was cut as",
    ),
];

/// The files that made their colliders by hand before there was a fitter.
/// None may be added: the list only shrinks, as each moves onto the
/// fitter or earns a line in `BY_HAND`.
#[cfg(test)]
const PREDATES: &[&str] = &[
    "src/app/creatures/ferry_fish/def.rs",
    "src/app/creatures/ferry_fish/form.rs",
    "src/app/spawnables/barrel/def.rs",
    "src/app/spawnables/barrel/profile.rs",
    "src/app/spawnables/blocks/ashlar/block.rs",
    "src/app/spawnables/blocks/coral/head.rs",
    "src/app/spawnables/blocks/drum/drum.rs",
    "src/app/spawnables/dolos.rs",
    "src/app/spawnables/fence_post.rs",
    "src/app/spawnables/framed_window.rs",
    "src/app/spawnables/glass_sheet.rs",
    "src/app/spawnables/house.rs",
    "src/app/spawnables/ice/block.rs",
    "src/app/spawnables/ice/igloo.rs",
    "src/app/spawnables/jack.rs",
    "src/app/spawnables/outcrop/def.rs",
    "src/app/spawnables/outcrop/design.rs",
    "src/app/spawnables/pendulum.rs",
    "src/app/spawnables/plank_bridge.rs",
    "src/app/spawnables/play_wheel.rs",
    "src/app/spawnables/rock/def.rs",
    "src/app/spawnables/seesaw.rs",
    "src/app/spawnables/stone/block.rs",
    "src/app/spawnables/table.rs",
    "src/app/spawnables/trampoline.rs",
];

#[cfg(test)]
mod tests {
    use std::path::Path;

    use super::*;
    use crate::level::LevelObject;

    /// What a file that makes a hull or a triangle surface by hand says, by
    /// any of the routes there are to one.
    const HULLS: [&str; 9] = [
        "ColliderDesc::convex_hull(",
        "build_convex_hull(",
        "ConvexHull::new(",
        "ConvexShape::Hull {",
        "StoneShape::Hull(",
        "ColliderDesc::surface(",
        "TriangleSurface::new(",
        "TriangleSurface::bordered(",
        "ColliderShape::Surface(",
    ];
    /// What a file says once for each ball, box or capsule it makes: one
    /// that is its own look is free, and more than one is a layout.
    const PRIMITIVES: [&str; 3] = [
        "ColliderDesc::sphere(",
        "ColliderDesc::box_shape(",
        "ColliderDesc::capsule(",
    ];
    /// What a file says where it makes a body.
    const A_BODY: &str = "create_body(";
    /// What comes before the bracket of an iterator's closure.
    const ADAPTERS: [&str; 4] = [".map", ".flat_map", ".filter_map", ".for_each"];

    /// `source` outside its tests and its comments.
    fn code(source: &str) -> String {
        let source = source
            .find("#[cfg(test)]\nmod tests")
            .map_or(source, |tests| &source[..tests]);
        source
            .lines()
            .map(|line| line.split("//").next().unwrap_or(line))
            .collect::<Vec<_>>()
            .join("\n")
    }

    /// Whether what stands at `at` in `code` is said once and done many
    /// times: inside a `for`, a `while` or a `loop` of its function, or
    /// the closure of an iterator.
    fn in_a_loop(code: &str, at: usize) -> bool {
        let bytes = code.as_bytes();
        let (mut braces, mut brackets) = (0usize, 0usize);
        for i in (0..at).rev() {
            match bytes[i] {
                b'}' => braces += 1,
                b')' => brackets += 1,
                b'{' if braces > 0 => braces -= 1,
                b'(' if brackets > 0 => brackets -= 1,
                // The block it stands in: what opens it says what it is.
                b'{' => {
                    let opens = code[..i]
                        .rfind([';', '{', '}'])
                        .map_or(0, |before| before + 1);
                    let header = code[opens..i].trim();
                    let words: Vec<&str> = header.split_whitespace().collect();
                    if words.contains(&"fn") {
                        return false;
                    }
                    let repeats = (words.contains(&"for") && words.contains(&"in"))
                        || words.contains(&"while")
                        || words.contains(&"loop");
                    let closure = header.ends_with('|')
                        && ADAPTERS
                            .iter()
                            .any(|adapter| header.contains(&format!("{adapter}(")));
                    if repeats || closure {
                        return true;
                    }
                }
                b'(' => {
                    let before = code[..i].trim_end();
                    if ADAPTERS.iter().any(|adapter| before.ends_with(adapter)) {
                        return true;
                    }
                }
                _ => {}
            }
        }
        false
    }

    /// Whether `source` makes a hull, or lays out several colliders on one
    /// body, by hand, outside its tests: more than one ball, box or
    /// capsule, or one made in a loop its body is not made in.
    fn by_hand(source: &str) -> bool {
        let code = code(source);
        let primitives: Vec<usize> = PRIMITIVES
            .iter()
            .flat_map(|made| code.match_indices(made).map(|(at, _)| at))
            .collect();
        let a_body_each_turn = code
            .match_indices(A_BODY)
            .any(|(at, _)| in_a_loop(&code, at));
        let laid_in_a_loop = !a_body_each_turn && primitives.iter().any(|&at| in_a_loop(&code, at));
        HULLS.iter().any(|made| code.contains(made)) || primitives.len() > 1 || laid_in_a_loop
    }

    #[test]
    fn a_hull_or_a_layout_is_by_hand_and_one_primitive_or_a_fitted_collider_is_not() {
        assert!(by_hand("let c = ColliderDesc::convex_hull(hull);"));
        assert!(by_hand(
            "StoneShape::Hull(Arc::new(build_convex_hull(&corners, &faces)))"
        ));
        assert!(by_hand("let shape = ConvexShape::Hull { hull };"));
        assert!(by_hand(
            "ColliderDesc::surface(Arc::new(TriangleSurface::new(&v, &t, id)), hull, d)"
        ));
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
        assert!(!by_hand(
            "// ColliderDesc::convex_hull( is not for you\nColliderDesc::sphere(r)"
        ));
    }

    #[test]
    fn one_primitive_said_in_a_loop_is_a_layout_unless_each_turn_makes_its_own_body() {
        // A chain of capsules on one body.
        assert!(by_hand(
            "fn spawn() { let body = world.create_body(desc);\n for link in &links {\n world.attach_collider(body, ColliderDesc::capsule(link.half, link.radius)); } }"
        ));
        assert!(by_hand(
            "fn spawn() { let body = world.create_body(desc);\n let made: Vec<_> = links.iter().map(|link| ColliderDesc::capsule(link.half, link.radius)).collect(); }"
        ));
        assert!(by_hand(
            "fn spawn() { let body = world.create_body(desc);\n links.iter().for_each(|link| {\n attach(ColliderDesc::capsule(link.half, link.radius)); }); }"
        ));
        // A stack of boxes, each a body.
        assert!(!by_hand(
            "fn spawn() { for at in places {\n let body = world.create_body(desc.position(at));\n world.attach_collider(body, ColliderDesc::box_shape(half)); } }"
        ));
        // A loop elsewhere in the function is not its loop.
        assert!(!by_hand(
            "fn spawn() { for at in places { mark(at); }\n let body = world.create_body(desc);\n world.attach_collider(body, ColliderDesc::box_shape(half)); }"
        ));
    }

    /// The door: a file under `app/` or `creature/` takes its colliders
    /// from the fitter, or is one ball, box or capsule to a body, unless
    /// it is listed.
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
            let ceilings = [exemption.standing, exemption.parts];
            assert!(
                ceilings
                    .iter()
                    .any(|astray| astray.proud > 0.0 || astray.sunk > 0.0),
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
