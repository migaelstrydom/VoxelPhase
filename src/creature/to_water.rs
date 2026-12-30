//! The nearest deep water a creature could walk into, or plunge into off a
//! brow.
//!
//! ```text
//!   ways round it ──▶ how far on is there deep water, at whatever height?
//!                          │ (the water alone)         the nearest first,
//!                          ▼                           until no other can be
//!                     how far does the ground go       nearer than the best
//!                     on to some it can get into?      (`Ground::steps`)
//!                     does anything stand in the way?  (`is_clear`)
//! ```
//!
//! The ground is felt for by casts, which are dear: only a way that leads to
//! water costs any. The water found first may lie under the ground, so it
//! says only how near a way's water is at best.

use std::f32::consts::TAU;

use nalgebra::{Point3, Vector3};

use super::ground::{Ground, Step, STEP};
use crate::physics::{CastObstacles, RigidBodyHandle, SphereCast};
use crate::water::WaterQuery;

/// How far off water is looked for, m, and in how many ways round it.
const LOOKS_FOR_WATER: f32 = 24.0;
const WAYS_ROUND: usize = 24;

/// The least depth of water looked for, m: over what a body can stand in.
const DEEP: f32 = 1.0;

/// How far over the ground its water is asked for, m: clear of the ground
/// itself.
const OVER_THE_BED: f32 = 0.2;

/// What a way to the water must be clear for: a ball this wide, m, carried
/// this high over the ground.
const PASSES: f32 = 0.2;
const CARRIED_AT: f32 = 0.6;

/// The nearest water at least `DEEP` deep that can be walked to from `from`,
/// or plunged into, with nothing but `victim` in the way.
pub(super) fn nearest_water(
    ground: &Ground,
    from: Point3<f32>,
    victim: RigidBodyHandle,
) -> Option<Point3<f32>> {
    let water = ground.water?;
    let stands = ground.standing(from)?;
    let mut ways: Vec<(usize, Vector3<f32>)> = (0..WAYS_ROUND)
        .filter_map(|way| {
            let (z, x) = (TAU * way as f32 / WAYS_ROUND as f32).sin_cos();
            let way = Vector3::new(x, 0.0, z);
            Some((steps_to_deep(&water, from, way)?, way))
        })
        .collect();
    ways.sort_by_key(|&(at_best, _)| at_best);
    // The best yet: how many steps off, and where.
    let mut nearest: Option<(usize, Point3<f32>)> = None;
    let nearer = |steps: usize, nearest: Option<(usize, Point3<f32>)>| {
        nearest.is_none_or(|(best, _)| steps < best)
    };
    for (at_best, way) in ways {
        if !nearer(at_best, nearest) {
            break;
        }
        let Some(path) = path_to_water(ground, &water, from, stands, way) else {
            continue;
        };
        if nearer(path.len(), nearest) && is_clear(ground, from, &path, victim) {
            nearest = path.last().map(|&there| (path.len(), there));
        }
    }
    nearest.map(|(_, there)| there)
}

/// How many `STEP`s along `way` (level, unit length) from `from` the first
/// deep water is, at whatever height.
fn steps_to_deep(water: &WaterQuery, from: Point3<f32>, way: Vector3<f32>) -> Option<usize> {
    (1..=(LOOKS_FOR_WATER / STEP) as usize)
        .find(|&step| water.deepest_at(from + way * (step as f32 * STEP)) >= DEEP)
}

/// The ground each `STEP` along `way` (level, unit length) from `from`, which
/// stands at `stands`, up to the first water `DEEP` deep.
fn path_to_water(
    ground: &Ground,
    water: &WaterQuery,
    from: Point3<f32>,
    stands: f32,
    way: Vector3<f32>,
) -> Option<Vec<Point3<f32>>> {
    let mut path = Vec::new();
    for step in ground.steps(from, stands, way, LOOKS_FOR_WATER) {
        match step {
            Step::Firm(here) => {
                path.push(here);
                let depth = water
                    .sample(here + Vector3::y() * OVER_THE_BED)
                    .map_or(0.0, |water| water.surface - here.y);
                if depth >= DEEP {
                    return Some(path);
                }
            }
            Step::Plunge(surface) => {
                // Out over it, at the height it goes off at.
                let brow = path.last().map_or(stands, |last| last.y);
                path.push(Point3::new(surface.x, brow, surface.z));
                return Some(path);
            }
            Step::Off => return None,
        }
    }
    None
}

/// Whether nothing stands in the way along `path` from `from` but `victim`.
fn is_clear(
    ground: &Ground,
    from: Point3<f32>,
    path: &[Point3<f32>],
    victim: RigidBodyHandle,
) -> bool {
    let over = |point: &Point3<f32>| point + Vector3::y() * CARRIED_AT;
    let mut origin = from;
    path.iter().map(over).all(|next| {
        let along = next - std::mem::replace(&mut origin, next);
        let cast = SphereCast {
            origin: next - along,
            direction: along.try_normalize(1e-4).unwrap_or_else(Vector3::x),
            length: along.norm(),
            radius: PASSES,
            exclude: &[ground.me, victim],
            solid_bodies: true,
            obstacles: CastObstacles::Everything,
            filter: ground.world.filter_of(ground.me),
        };
        ground.world.cast_sphere(ground.scenery, &cast).is_none()
    })
}

#[cfg(test)]
pub(super) use tests::between_pools;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::creature::KeepsOffEdges;
    use crate::level::loader::parse_level;
    use crate::level_check::build_terrain;
    use crate::physics::{ColliderDesc, PhysicsWorld, RigidBodyDesc};
    use crate::terrain::TerrainWorld;
    use crate::water::WaterWorld;

    /// Flat rock with two round pools in it, one to the east of the origin and
    /// one to the west: how far off each one's middle is, its radius, its
    /// floor and its surface, m.
    pub fn between_pools(east: [f32; 4], west: [f32; 4]) -> (TerrainWorld, WaterWorld) {
        let basin = |x: f32, [_, radius, floor, _]: [f32; 4]| {
            format!("Basin(center: ({x:.1}, 0.0), radius: {radius:.1}, floor: {floor:.1})")
        };
        let pool = |x: f32, [.., surface]: [f32; 4]| {
            format!("Pool(seed: ({x:.1}, 0.0), surface_level: {surface:.1})")
        };
        let level = parse_level(&format!(
            r#"Level(
                name: "Between pools",
                segments: [(
                    name: "main",
                    terrain: Terrain(
                        voxel_size: 0.5,
                        bounds: (min: (-16.0, -8.0, -16.0), max: (16.0, 8.0, 16.0)),
                        base_height: 0.0,
                        material_layers: [(depth: 999.0, material: Rock)],
                        features: [{}, {}],
                    ),
                )],
                placements: [Root(segment: "main")],
                player_spawn: (0.0, 2.0, 0.0),
                water: Some((bodies: [{}, {}])),
            )"#,
            basin(east[0], east),
            basin(-west[0], west),
            pool(east[0], east),
            pool(-west[0], west),
        ))
        .unwrap();
        let terrain = build_terrain(&level);
        let water = WaterWorld::from_config(level.water.as_ref().unwrap(), &terrain);
        (terrain, water)
    }

    /// A world with a slab in it, centred at `at` and `half` its size each
    /// way, and two standing at the origin on ground at `stands`.
    fn two_by_a_slab(
        at: Point3<f32>,
        half: Vector3<f32>,
        stands: f32,
    ) -> (PhysicsWorld, [RigidBodyHandle; 2]) {
        let mut world = PhysicsWorld::default();
        let slab = world.create_body(RigidBodyDesc::static_body().position(at));
        world.attach_collider(slab, ColliderDesc::box_shape(half));
        let two = [0.0, 0.6].map(|x| {
            let at = Point3::new(x, stands + 0.8, 0.0);
            let body = world.create_body(RigidBodyDesc::dynamic().position(at));
            world.attach_collider(body, ColliderDesc::sphere(0.3).density(500.0));
            body
        });
        (world, two)
    }

    /// It steps off a bank into a puddle and goes on through it, but it is no
    /// water to haul anybody to: the pond is, though further.
    #[test]
    fn a_puddle_under_a_bank_is_not_deep_water() {
        let (terrain, water) = between_pools([5.5, 3.0, -0.4, -0.1], [10.0, 4.0, -3.0, -0.3]);
        let bank = Vector3::new(4.0, 1.05, 4.0);
        let (world, [me, them]) = two_by_a_slab(Point3::origin(), bank, bank.y);
        let from = world.body(me).unwrap().position();
        let ground = KeepsOffEdges::new(0.3, 5.0).ground(&world, &terrain, me, Some(water.query()));

        let stands = ground.standing(from).unwrap();
        let east: Vec<Step> = ground.steps(from, stands, Vector3::x(), 6.0).collect();
        assert_eq!(east.len(), 12, "it ends at {:?}", east.last());
        let Some(Step::Firm(bed)) = east.last() else {
            panic!("it ends at {:?}", east.last());
        };
        assert!(bed.y < -0.2, "{bed:?} is not in the puddle");

        let at = nearest_water(&ground, from, them).expect("no water found");
        assert!(at.x < -5.0, "{at:?}");
    }

    /// To the east there is water close by under a lid, open only at its far
    /// end; the pond to the west is further than the first and nearer than the
    /// second.
    #[test]
    fn water_under_the_ground_makes_no_way_a_near_one() {
        let (terrain, water) = between_pools([8.0, 5.0, -3.0, -0.3], [8.0, 3.0, -3.0, -0.3]);
        let lid = Vector3::new(4.5, 0.1, 8.0);
        let (world, [me, them]) = two_by_a_slab(Point3::new(5.5, 0.0, 0.0), lid, 0.0);
        let from = world.body(me).unwrap().position();
        let ground = KeepsOffEdges::new(0.3, 5.0).ground(&world, &terrain, me, Some(water.query()));

        let at_best = |way| steps_to_deep(&water.query(), from, way).unwrap();
        assert!(at_best(Vector3::x()) < at_best(-Vector3::x()));
        let at = nearest_water(&ground, from, them).expect("no water found");
        assert!(at.x < -4.0, "{at:?}");
    }
}

#[cfg(all(test, feature = "water_scenarios"))]
mod by_the_water {
    use std::path::Path;

    use super::*;
    use crate::creature::KeepsOffEdges;
    use crate::level::load_level;
    use crate::level_check::build_terrain;
    use crate::physics::{ColliderDesc, PhysicsWorld, RigidBodyDesc};
    use crate::water::WaterWorld;

    /// On the fish-walker's own lawn, the nearest water is its pond, whichever
    /// side of it one is caught on; and a pillar in the way sends it round.
    #[test]
    fn the_nearest_water_is_the_pond() {
        let level = load_level(Path::new("levels/bestiary/fish_walker.level.ron")).unwrap();
        let terrain = build_terrain(&level);
        let water = WaterWorld::from_config(level.water.as_ref().unwrap(), &terrain);
        let mut world = PhysicsWorld::default();
        let mut stand = |x: f32, z: f32| {
            let body = world.create_body(RigidBodyDesc::dynamic().position(Point3::new(x, 0.8, z)));
            world.attach_collider(body, ColliderDesc::sphere(0.3).density(500.0));
            body
        };
        let (me, them) = (stand(0.0, 6.0), stand(0.0, 5.5));
        let keeper = KeepsOffEdges::new(0.3, 5.0);
        let found = |world: &PhysicsWorld, from| {
            let ground = keeper.ground(world, &terrain, me, Some(water.query()));
            nearest_water(&ground, from, them).expect("no water found")
        };
        let from = Point3::new(0.0, 0.8, 6.0);
        let west = found(&world, from);
        assert!(
            (5.0..14.0).contains(&west.x) && (west.z - 4.0).abs() < 7.0,
            "{west:?}"
        );
        let far = Point3::new(24.0, 0.8, 4.0);
        assert!(found(&world, far).x > 12.0);
        // From anywhere within reach of it, however steep its bank there.
        for part in 0..32 {
            let round = TAU * part as f32 / 32.0;
            let from = Point3::new(12.0 + 12.0 * round.cos(), 1.0, 4.0 + 12.0 * round.sin());
            let at = found(&world, from);
            assert!((at.xz() - from.xz()).norm() < 13.0, "{at:?} from {from:?}");
        }

        // A pillar in that way.
        let pillar =
            world.create_body(RigidBodyDesc::static_body().position(from + (west - from) * 0.3));
        world.attach_collider(pillar, ColliderDesc::box_shape(Vector3::new(0.3, 3.0, 0.3)));
        let round = found(&world, from);
        assert!(
            (round - west).norm() > 0.5,
            "through the pillar to {round:?}"
        );
    }

    /// On the Cavalcade's quay the nearest water is over the brow, a few
    /// metres under it.
    #[test]
    fn it_is_over_the_brow_of_a_quay() {
        let level = load_level(Path::new("levels/cavalcade.level.ron")).unwrap();
        let terrain = build_terrain(&level);
        let water = WaterWorld::from_config(level.water.as_ref().unwrap(), &terrain);
        let mut world = PhysicsWorld::default();
        let mut stand = |x: f32| {
            let body =
                world.create_body(RigidBodyDesc::dynamic().position(Point3::new(x, 4.8, 0.0)));
            world.attach_collider(body, ColliderDesc::sphere(0.3).density(500.0));
            body
        };
        let (me, them) = (stand(-26.0), stand(-26.6));
        let from = world.body(me).unwrap().position();
        let ground = KeepsOffEdges::new(0.3, 5.0).ground(&world, &terrain, me, Some(water.query()));
        let at = nearest_water(&ground, from, them).expect("no water found");
        assert!((-21.0..-18.0).contains(&at.x), "{at:?}");
        assert!(at.y > 3.0, "it goes off at {at:?}");
    }
}
