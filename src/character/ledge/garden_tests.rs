//! The edge test on voxel terrain, meshed as the game meshes it: the roof
//! over the Traversal Garden's cave lip, 2.5 m up, and the Ledge Garden's
//! bevelled box, and the intro's pillar, rounded and meshed at 0.5 m voxels.

use std::path::Path;

use nalgebra::{Point3, Vector3};

use crate::level::load_level;
use crate::level_check::build_terrain;
use crate::physics::{CollisionFilter, PhysicsConfig, PhysicsWorld};
use crate::terrain::TerrainWorld;
use crate::traversal::WorldCaster;

use super::{edge_at_hands, Edge, LedgeConfig, Reach};

fn garden() -> TerrainWorld {
    let level = load_level(Path::new("levels/traversal_garden.level.ron")).expect("the garden");
    build_terrain(&level)
}

/// The edge at the hands of a body facing +x at `centre`.
fn edge_at(terrain: &TerrainWorld, world: &PhysicsWorld, centre: Point3<f32>) -> Option<Edge> {
    let caster = WorldCaster {
        world,
        scenery: terrain,
        exclude: &[],
        filter: CollisionFilter::DEFAULT,
        carriers: &[],
    };
    let reach = Reach {
        centre,
        heading: Vector3::x(),
        radius: 0.25,
        half_height: 0.5,
        mass: 70.0,
    };
    edge_at_hands(&caster, &reach, &LedgeConfig::default())
}

/// Hands on a lip `top` metres up whose face stands at x = 7, from a body
/// `below` metres under it, 5 cm off the face.
fn assert_held(terrain: &TerrainWorld, z: f32, top: f32, below: f32) {
    let world = PhysicsWorld::new(PhysicsConfig::default());
    let centre = Point3::new(6.7, top - below, z);
    let edge = edge_at(terrain, &world, centre)
        .unwrap_or_else(|| panic!("no edge {below} m over a body at z {z}"));
    assert_eq!(edge.body, None);
    for hand in edge.hands {
        assert!(
            (hand.y - top).abs() < 0.05,
            "hand at {hand}, the top at {top}"
        );
        assert!(
            (hand.x - 7.04).abs() < 0.05,
            "hand at {hand}, the face at 7"
        );
    }
    assert!(
        edge.outward.x < -0.99,
        "outward {}",
        edge.outward.into_inner()
    );
    assert!(edge.climbable(), "the top at z {z} is wide and open");
}

#[test]
fn the_cave_roof_is_held_through_the_catch_band() {
    let terrain = garden();
    for below in [0.25, 0.4, 0.6] {
        assert_held(&terrain, 66.0, 2.5, below);
    }
}

/// The Ledge Garden's 0.72 m box, whose lip the voxel mesh bevels over a
/// voxel: held at its top wherever on the bevel's slope a body pushing into
/// it has been lifted to. Found from where the bevel enters the band, the
/// lip moved with the body, and a body riding up the bevel lost it.
#[test]
fn a_bevelled_lip_is_held_at_its_top_wherever_the_body_rides() {
    let level = load_level(Path::new("levels/ledge_garden.level.ron")).expect("the ledge garden");
    let terrain = build_terrain(&level);
    let world = PhysicsWorld::new(PhysicsConfig::default());
    for x in [6.5, 6.6, 6.73] {
        for y in [0.5, 0.55, 0.6, 0.65] {
            let edge = edge_at(&terrain, &world, Point3::new(x, y, 12.16))
                .unwrap_or_else(|| panic!("no edge from ({x}, {y})"));
            for hand in edge.hands {
                assert!(
                    (hand.y - 0.72).abs() < 0.02,
                    "held at {} from ({x}, {y})",
                    hand.y
                );
            }
            assert!(edge.climbable());
        }
    }
}

/// The intro's pillar for a scroll: a winding stump of stone whose brow is
/// rounded 0.35 m, meshed at 0.5 m voxels, which round it further. Caught
/// from every side by a body jumping at it, its hands about 0.55 m over its
/// centre, as a 0.25 m mesh's lip of the same shape is.
#[test]
fn the_intro_pillar_meshed_coarse_is_held_from_every_side() {
    let level = load_level(Path::new("levels/intro.level.ron")).expect("the intro");
    let terrain = build_terrain(&level);
    let world = PhysicsWorld::new(PhysicsConfig::default());
    let caster = WorldCaster {
        world: &world,
        scenery: &terrain,
        exclude: &[],
        filter: CollisionFilter::DEFAULT,
        carriers: &[],
    };
    let (middle, radius) = (Point3::new(104.0, 0.0, 22.0), 0.25);
    let refused: Vec<u32> = (0..24u32)
        .map(|side| side * 15)
        .filter(|&degrees| {
            let bearing = (degrees as f32).to_radians();
            let out = Vector3::new(bearing.cos(), 0.0, bearing.sin());
            let held = (0..40).any(|step| {
                let reach_out = 3.0 - step as f32 * 0.05;
                [5.3, 5.45, 5.6, 5.75].into_iter().any(|y| {
                    let centre = middle + out * reach_out + Vector3::y() * y;
                    let reach = Reach {
                        centre,
                        heading: -out,
                        radius,
                        half_height: 0.5,
                        mass: 70.0,
                    };
                    edge_at_hands(&caster, &reach, &LedgeConfig::default())
                        .is_some_and(|edge| edge.climbable())
                })
            });
            !held
        })
        .collect();
    assert!(refused.is_empty(), "the pillar refused from {refused:?}°");
}

/// A puzzle's lip, held along its length: the level, the lip's ends, out
/// of its face, and its top.
struct PuzzleLip {
    level: &'static str,
    from: (f32, f32),
    to: (f32, f32),
    outward: (f32, f32),
    top: f32,
}

const PUZZLE_LIPS: [PuzzleLip; 4] = [
    // The intro's ledge, where the hamper is pushed.
    PuzzleLip {
        level: "levels/intro.level.ron",
        from: (111.0, -6.0),
        to: (111.0, 10.0),
        outward: (-1.0, 0.0),
        top: 6.5,
    },
    // B1's upper island, its face over the lower one.
    PuzzleLip {
        level: "levels/rooms/b1_up_a_lip.level.ron",
        from: (15.0, 16.0),
        to: (25.0, 16.0),
        outward: (0.0, -1.0),
        top: 13.0,
    },
    // C2's two ends, over the hollow.
    PuzzleLip {
        level: "levels/rooms/c2_roller_in_the_hollow.level.ron",
        from: (18.0, 11.0),
        to: (22.0, 11.0),
        outward: (0.0, 1.0),
        top: 10.0,
    },
    PuzzleLip {
        level: "levels/rooms/c2_roller_in_the_hollow.level.ron",
        from: (18.0, 29.0),
        to: (22.0, 29.0),
        outward: (0.0, -1.0),
        top: 10.0,
    },
];

/// Where along `lip` a body come up its face, its hands at the top, finds
/// no climbable edge.
fn refused_along(lip: &PuzzleLip) -> Vec<(f32, f32)> {
    let level = load_level(Path::new(lip.level)).expect(lip.level);
    let terrain = build_terrain(&level);
    let world = PhysicsWorld::new(PhysicsConfig::default());
    let caster = WorldCaster {
        world: &world,
        scenery: &terrain,
        exclude: &[],
        filter: CollisionFilter::DEFAULT,
        carriers: &[],
    };
    let out = Vector3::new(lip.outward.0, 0.0, lip.outward.1);
    let samples = 12;
    (0..=samples)
        .map(|i| {
            let t = i as f32 / samples as f32;
            Point3::new(
                lip.from.0 + (lip.to.0 - lip.from.0) * t,
                lip.top,
                lip.from.1 + (lip.to.1 - lip.from.1) * t,
            )
        })
        .filter(|on_lip| {
            !(0..30).any(|step| {
                let off = 1.5 - step as f32 * 0.05;
                [0.45, 0.6, 0.75].into_iter().any(|below| {
                    let centre = on_lip + out * off - Vector3::y() * below;
                    let reach = Reach {
                        centre,
                        heading: -out,
                        radius: 0.25,
                        half_height: 0.5,
                        mass: 70.0,
                    };
                    edge_at_hands(&caster, &reach, &LedgeConfig::default())
                        .is_some_and(|edge| edge.climbable())
                })
            })
        })
        .map(|on_lip| (on_lip.x, on_lip.z))
        .collect()
}

/// Every puzzle's lip is held, and climbable, all along it, by a body come
/// up its face with its hands at the top.
#[test]
fn every_puzzle_lip_is_held_along_its_length() {
    let refused: Vec<String> = PUZZLE_LIPS
        .iter()
        .flat_map(|lip| {
            refused_along(lip)
                .into_iter()
                .map(move |(x, z)| format!("{} at ({x:.1}, {z:.1})", lip.level))
        })
        .collect();
    assert!(refused.is_empty(), "refused:\n  {}", refused.join("\n  "));
}
