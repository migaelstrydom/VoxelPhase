//! The systems that keep what stands in the ground honest: footings lost
//! with their ground, shared out when a compound splits, and what they no
//! longer carry let go of.

use nalgebra::{Point3, Vector3};
use specs::{Builder, Entities, Join, LazyUpdate, Read, ReadStorage, System, Write, WriteStorage};

use super::bed::from_above;
use super::components::{Footing, TerrainAnchored};
use super::support::{Held, ToppleRule, Verdict};
use crate::components::{ModelInstance, Position, RigidBodyComponent};
use crate::fracture::{let_go, CompoundFracture, PieceSplits};
use crate::model::PartLooks;
use crate::particles::{Palette, ParticleEffectType, ParticleEmitter};
use crate::physics::{PhysicsWorld, RigidBodyHandle};
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::time::Time;

/// How long something creaks before it falls, s.
const CREAK: f32 = 1.0;
/// Places round each footing that dust comes from while it creaks.
const DUST_PLACES: usize = 3;
/// Puffs a second from each, and their size beside a blast's dust.
const DUST_RATE: f32 = 10.0;
const DUST_SCALE: f32 = 0.3;
/// The dust as it rises: dry earth, where a blast's is sooty.
const DUST_COLOUR: Vector3<f32> = Vector3::new(0.21, 0.155, 0.095);

/// Takes the footings of anchored bodies whose ground has gone, and judges
/// each body that has lost one, or that pieces have split off, by what it
/// has left.
///
/// Ground is asked after only where the terrain changed. A footing that goes
/// takes its own constraints and ties. A body its footings no longer carry
/// is [let go](let_go), at once or, if it is heavy enough to creak and
/// something still holds it, after [`CREAK`] seconds of dust from round its
/// footings; judged again meanwhile, it may turn out to stand after all.
pub struct TerrainAnchorSystem;

impl<'a> System<'a> for TerrainAnchorSystem {
    #[allow(clippy::type_complexity)]
    type SystemData = (
        Entities<'a>,
        WriteStorage<'a, TerrainAnchored>,
        ReadStorage<'a, RigidBodyComponent>,
        WriteStorage<'a, ModelInstance>,
        WriteStorage<'a, CompoundFracture>,
        WriteStorage<'a, PartLooks>,
        Write<'a, PhysicsResource>,
        Option<Read<'a, TerrainWorld>>,
        Read<'a, Time>,
        Read<'a, LazyUpdate>,
    );

    fn run(
        &mut self,
        (
            entities,
            mut anchored,
            bodies,
            mut models,
            mut fractures,
            mut looks,
            mut physics,
            terrain,
            time,
            lazy,
        ): Self::SystemData,
    ) {
        let rule = ToppleRule::default();
        // Ground only goes where the terrain changed.
        let dug = terrain
            .as_ref()
            .filter(|terrain| !terrain.changed_regions().is_empty());
        let mut released = Vec::new();
        for (entity, anchor, body) in (&entities, &mut anchored, &bodies).join() {
            let world = &mut physics.world;
            let mut fracture = fractures.get_mut(entity);
            if let Some(terrain) = dug {
                let graph = fracture.as_mut().map(|fracture| &mut fracture.graph);
                for constraint in anchor.lose_ground(|point| has_gone(terrain, point), graph) {
                    world.remove_constraint(constraint);
                }
            }
            if std::mem::take(&mut anchor.unjudged) {
                match verdict(world, body.0, anchor, &rule) {
                    Verdict::Stands => anchor.creaking = None,
                    Verdict::Falls => anchor.creaking = Some(0.0),
                    Verdict::Creaks if anchor.creaking.is_none() => {
                        anchor.creaking = Some(CREAK);
                        raise_dust(&entities, &lazy, terrain.as_deref(), anchor.footings());
                    }
                    Verdict::Creaks => {}
                }
            }
            let Some(left) = &mut anchor.creaking else {
                continue;
            };
            if *left > 0.0 {
                *left -= time.delta_seconds();
                continue;
            }

            for constraint in anchor.constraints() {
                world.remove_constraint(constraint);
                if let Some(fracture) = fracture.as_mut() {
                    fracture.untie(constraint);
                }
            }
            let_go(world, body.0, fracture, looks.get_mut(entity));
            if let (Some(released), Some(model)) =
                (anchor.released_model.take(), models.get_mut(entity))
            {
                model.model = released;
            }
            released.push(entity);
        }

        for entity in released {
            anchored.remove(entity);
        }
    }
}

/// Whether the ground at `point` went in the terrain's last update.
fn has_gone(terrain: &TerrainWorld, point: &Point3<f32>) -> bool {
    let mut changed = terrain.changed_regions().iter();
    changed.any(|region| region.contains_point(*point))
        && !terrain.is_mesh_solid_at(point.x, point.y, point.z)
}

/// What becomes of `body` on the footings `anchor` has left.
fn verdict(
    world: &PhysicsWorld,
    body: RigidBodyHandle,
    anchor: &TerrainAnchored,
    rule: &ToppleRule,
) -> Verdict {
    let held = world
        .body(body)
        .and_then(|rigid| world.mass_centre_of(body, rigid.colliders()));
    let Some((mass, centre)) = held else {
        return Verdict::Falls;
    };
    let held = Held {
        mass,
        centre: from_above(centre),
    };
    anchor.verdict(&held, rule)
}

/// Dust out of the ground round `footings`, for as long as what they hold
/// creaks.
fn raise_dust(
    entities: &Entities,
    lazy: &LazyUpdate,
    terrain: Option<&TerrainWorld>,
    footings: &[Footing],
) {
    let Some(terrain) = terrain else {
        return;
    };
    for footing in footings {
        // Its points are in the ground it stands in, which is not the highest
        // there if it stands in a cave.
        let Some(foot) = footing.points.first() else {
            continue;
        };
        let corners = footing.outline.corners();
        let apart = corners.len().div_ceil(DUST_PLACES).max(1);
        for at in corners.iter().step_by(apart) {
            let Some(top) = terrain.mesh_surface_height_under(at.x, foot.y, at.y) else {
                continue;
            };
            lazy.create_entity(entities)
                .with(Position(Vector3::new(at.x, top, at.y)))
                .with(
                    ParticleEmitter::new(ParticleEffectType::BlastDust)
                        .with_spawn_rate(DUST_RATE)
                        .with_scale(DUST_SCALE)
                        .with_palette(Palette::single(DUST_COLOUR))
                        .with_lifetime(CREAK),
                )
                .build();
        }
    }
}

/// Gives a piece split off an anchored compound its share of the footings:
/// those whose constraints went with it, and those its parts have lost. The
/// piece's body is already held as the compound's was, since it took ties.
/// Both are to be judged by what they now have.
pub struct AnchorShareSystem;

impl<'a> System<'a> for AnchorShareSystem {
    type SystemData = (
        Read<'a, PieceSplits>,
        WriteStorage<'a, TerrainAnchored>,
        ReadStorage<'a, RigidBodyComponent>,
        ReadStorage<'a, CompoundFracture>,
        Read<'a, PhysicsResource>,
    );

    fn run(&mut self, (splits, mut anchored, bodies, fractures, physics): Self::SystemData) {
        for split in splits.iter() {
            let (Some(body), Some(fracture)) =
                (bodies.get(split.piece), fractures.get(split.piece))
            else {
                continue;
            };
            let Some(anchor) = anchored.get_mut(split.from) else {
                continue;
            };
            if let Some(share) = anchor.share(&physics.world, body.0, &fracture.graph) {
                let _ = anchored.insert(split.piece, share);
            }
        }
        for split in splits.iter() {
            let Some(anchor) = anchored.get_mut(split.from) else {
                continue;
            };
            anchor.keep_what_holds(&physics.world);
            if anchor.footings().is_empty() {
                anchored.remove(split.from);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use nalgebra::{Isometry3, Point3};
    use specs::{Entity, RunNow, World, WorldExt};

    use super::super::bed::{Bed, BEDDED};
    use super::super::support::Outline;
    use super::*;
    use crate::app::breakage;
    use crate::app::world_builder::WorldBuilder;
    use crate::collision::convex_hull::cube_hull;
    use crate::fracture::{Bond, PartGraph};
    use crate::level::loader::{cave_level, CAVE_FLOOR};
    use crate::level::{resolve_placements, Level};
    use crate::level_check::build_terrain;
    use crate::physics::{BodyType, ColliderDesc, RigidBodyDesc};
    use crate::rendering::material::MaterialId;
    use crate::terrain::BlastConfig;

    /// Where the menhir stands, on flat ground at y = 0.
    const MENHIR: (f32, f32) = (4.0, 4.0);

    /// A world with flat ground and one menhir bedded in it.
    fn menhir_world() -> (World, Entity) {
        let ron = format!(
            r#"
            Level(
                name: "Anchor",
                segments: [(
                    name: "main",
                    terrain: Terrain(
                        voxel_size: 1.0,
                        bounds: (min: (-32.0, -32.0, -32.0), max: (32.0, 32.0, 32.0)),
                        base_height: 0.0,
                        features: [],
                    ),
                    objects: [Menhir(pos: ({}, {}))],
                )],
                placements: [Root(segment: "main")],
                player_spawn: (0.0, 2.0, 0.0),
            )
            "#,
            MENHIR.0, MENHIR.1
        );
        let mut level: Level = ron::from_str(&ron).expect("anchor level should parse");
        level.frames = resolve_placements(&level).expect("anchor placement should resolve");

        let mut world = WorldBuilder::new()
            .with_default_resources()
            .build()
            .expect("a world with no device attached builds infallibly");
        world.insert(build_terrain(&level));
        let (_, object) = level.objects().next().expect("one object");
        let spawnable = object.to_spawnable();
        let materials = vec![MaterialId(0); spawnable.material_count()];
        let menhir = spawnable.spawn(&mut world, &materials)[0];
        (world, menhir)
    }

    /// Blow the ground at `at` away and publish the change, as a frame does.
    fn blast(world: &mut World, at: Point3<f32>) {
        let mut terrain = world.write_resource::<TerrainWorld>();
        terrain.detonate(at, &BlastConfig::default());
        terrain.update();
    }

    fn is_anchored(world: &World, menhir: Entity) -> bool {
        world.read_storage::<TerrainAnchored>().contains(menhir)
    }

    fn ignores_static(world: &World, menhir: Entity) -> bool {
        let body = world
            .read_storage::<RigidBodyComponent>()
            .get(menhir)
            .unwrap()
            .0;
        let physics = world.read_resource::<PhysicsResource>();
        physics.world.body(body).unwrap().ignores_static()
    }

    /// A bedded menhir passes through the ground it is welded into, and is
    /// left alone until the ground under it goes: by a blast somewhere else,
    /// or by none at all.
    #[test]
    fn a_menhir_stays_bedded_while_its_ground_stands() {
        let (mut world, menhir) = menhir_world();
        assert!(
            ignores_static(&world, menhir),
            "a bedded menhir should pass through the ground"
        );

        TerrainAnchorSystem.run_now(&world);
        blast(&mut world, Point3::new(-20.0, 0.0, -20.0));
        TerrainAnchorSystem.run_now(&world);

        assert!(
            is_anchored(&world, menhir),
            "a blast 30 m away released the menhir"
        );
        assert!(ignores_static(&world, menhir));
    }

    /// Once a blast takes the ground from under a menhir, it is released: its
    /// weld goes, and it meets the ground again.
    #[test]
    fn a_blast_under_a_menhir_releases_it() {
        let (mut world, menhir) = menhir_world();
        let weld = world
            .read_storage::<TerrainAnchored>()
            .get(menhir)
            .unwrap()
            .constraints()
            .next()
            .unwrap();
        blast(&mut world, Point3::new(MENHIR.0, 0.0, MENHIR.1));
        TerrainAnchorSystem.run_now(&world);

        assert!(
            !is_anchored(&world, menhir),
            "the menhir stayed anchored over a crater"
        );
        assert!(
            !ignores_static(&world, menhir),
            "the released menhir still passes through the ground"
        );
        let physics = world.read_resource::<PhysicsResource>();
        assert!(
            physics.world.constraint(weld).is_none(),
            "the menhir's weld survived release"
        );
    }

    /// A compound bedded in the ground forgets its tie to the weld a blast
    /// under it removes, so a later split does not try to move it.
    #[test]
    fn a_released_compound_forgets_its_tie() {
        let (mut world, menhir) = menhir_world();
        let weld = world
            .read_storage::<TerrainAnchored>()
            .get(menhir)
            .unwrap()
            .constraints()
            .next()
            .unwrap();
        let collider = {
            let body = world
                .read_storage::<RigidBodyComponent>()
                .get(menhir)
                .unwrap()
                .0;
            let physics = world.read_resource::<PhysicsResource>();
            physics.world.body(body).unwrap().colliders()[0]
        };
        let mut graph = PartGraph::default();
        let part = graph.add_part([collider]);
        graph.tie(weld, part);
        world
            .write_storage::<CompoundFracture>()
            .insert(menhir, CompoundFracture::new(graph))
            .unwrap();

        blast(&mut world, Point3::new(MENHIR.0, 0.0, MENHIR.1));
        TerrainAnchorSystem.run_now(&world);

        let fractures = world.read_storage::<CompoundFracture>();
        assert!(
            fractures.get(menhir).unwrap().graph.ties().is_empty(),
            "the compound still names the removed weld as a tie"
        );
    }

    /// Held static, with stone added off its centre: let go, it moves, and
    /// what its parts are bonded by is where it was.
    #[test]
    fn a_static_compound_let_go_moves_and_its_bonds_stay_where_they_were() {
        let (mut world, menhir) = menhir_world();
        let body = world
            .read_storage::<RigidBodyComponent>()
            .get(menhir)
            .unwrap()
            .0;
        let bond_at = |world: &World| {
            let physics = world.read_resource::<PhysicsResource>();
            let rigid = physics.world.body(body).unwrap();
            let pose = Isometry3::from_parts(rigid.position().coords.into(), rigid.rotation());
            let fractures = world.read_storage::<CompoundFracture>();
            pose * fractures.get(menhir).unwrap().graph.bonds()[0].anchor
        };
        {
            let mut physics = world.write_resource::<PhysicsResource>();
            physics.world.set_body_type(body, BodyType::Static);
            let foot = physics.world.body(body).unwrap().colliders()[0];
            let arm = ColliderDesc::box_shape(Vector3::repeat(1.0))
                .offset_translation(Vector3::new(3.0, 0.0, 0.0));
            let arm = physics.world.attach_collider(body, arm).unwrap();
            let mut graph = PartGraph::default();
            let (a, b) = (graph.add_part([foot]), graph.add_part([arm]));
            graph.bond(Bond {
                a,
                b,
                anchor: Point3::new(1.5, 0.0, 0.0),
                reach: 1.0,
                threshold: 10.0,
                toughness: None,
            });
            world
                .write_storage::<CompoundFracture>()
                .insert(menhir, CompoundFracture::new(graph))
                .unwrap();
        }
        let (held_at, before) = {
            let physics = world.read_resource::<PhysicsResource>();
            let held_at = physics.world.body(body).unwrap().position();
            (held_at, bond_at(&world))
        };

        blast(&mut world, Point3::new(MENHIR.0, 0.0, MENHIR.1));
        TerrainAnchorSystem.run_now(&world);

        {
            let physics = world.read_resource::<PhysicsResource>();
            let rigid = physics.world.body(body).unwrap();
            assert!(rigid.is_dynamic());
            assert!((rigid.position() - held_at).norm() > 0.05, "re-centred");
        }
        assert!((bond_at(&world) - before).norm() < 1e-4);
    }

    /// A row of three 1 m blocks welded at its two ends, each weld on a
    /// footing of 1 m², as a static compound in a world of its own.
    struct Bench {
        world: World,
        bench: Entity,
    }

    impl Bench {
        fn new(density: f32) -> Self {
            let mut world = World::new();
            breakage::register(&mut world);
            world.insert(Time::fixed(0.25));
            world.insert(PhysicsResource::default());
            let bench = {
                let physics = &mut world.write_resource::<PhysicsResource>().world;
                let body = physics.create_body(RigidBodyDesc::static_body());
                let mut graph = PartGraph::default();
                let parts = [-1.0f32, 0.0, 1.0].map(|x| {
                    let block =
                        ColliderDesc::convex_hull(Arc::new(cube_hull(Vector3::repeat(0.5))))
                            .density(density)
                            .offset_translation(Vector3::new(x, 0.0, 0.0));
                    let collider = physics.attach_collider(body, block).unwrap();
                    (graph.add_part([collider]), collider)
                });
                for pair in parts.windows(2) {
                    graph.bond(Bond {
                        a: pair[0].0,
                        b: pair[1].0,
                        anchor: Point3::origin(),
                        reach: 1.0,
                        threshold: 10.0,
                        toughness: None,
                    });
                }
                let footings = [parts[0], parts[2]].map(|(part, collider)| {
                    let bed = Bed::of_collider(physics, body, collider, |_, _| Some(0.0), BEDDED);
                    let footing = Footing::weld(physics, body, bed.unwrap()).unwrap();
                    graph.tie(footing.constraints[0], part);
                    footing
                });
                (body, graph, footings)
            };
            let (body, graph, footings) = bench;
            let bench = world
                .create_entity()
                .with(RigidBodyComponent(body))
                .with(CompoundFracture::new(graph))
                .with(TerrainAnchored::on(footings.to_vec()))
                .build();
            Self { world, bench }
        }

        /// The ground under the footing at `x` goes.
        fn undermine(&mut self, x: f32) {
            let mut anchored = self.world.write_storage::<TerrainAnchored>();
            let mut fractures = self.world.write_storage::<CompoundFracture>();
            let graph = &mut fractures.get_mut(self.bench).unwrap().graph;
            let anchor = anchored.get_mut(self.bench).unwrap();
            let gone = anchor.lose_ground(|point| (point.x - x).abs() < 0.1, Some(graph));
            assert_eq!(gone.len(), 1);
            let mut physics = self.world.write_resource::<PhysicsResource>();
            physics.world.remove_constraint(gone[0]);
        }

        /// Runs the anchor system, as one frame of a quarter of a second.
        fn frame(&mut self) {
            TerrainAnchorSystem.run_now(&self.world);
            self.world.maintain();
        }

        fn stands(&self) -> bool {
            let bodies = self.world.read_storage::<RigidBodyComponent>();
            let body = bodies.get(self.bench).unwrap().0;
            let physics = self.world.read_resource::<PhysicsResource>();
            physics.world.body(body).unwrap().is_static()
        }
    }

    #[test]
    fn a_light_thing_off_its_footings_goes_at_once() {
        let mut bench = Bench::new(100.0);
        bench.frame();
        assert!(bench.stands(), "it fell with all its ground there");
        bench.undermine(1.0);
        bench.frame();
        assert!(!bench.stands(), "it hangs from one end");
        let anchored = bench.world.read_storage::<TerrainAnchored>();
        assert!(!anchored.contains(bench.bench));
        let fractures = bench.world.read_storage::<CompoundFracture>();
        let graph = &fractures.get(bench.bench).unwrap().graph;
        assert!(graph.ties().is_empty(), "it still names a tie");
    }

    #[test]
    fn a_heavy_thing_creaks_before_it_goes_unless_nothing_holds_it() {
        let mut bench = Bench::new(2000.0);
        bench.undermine(1.0);
        let mut frames = 0;
        while bench.stands() {
            bench.frame();
            frames += 1;
            assert!(frames < 10, "it never fell");
        }
        assert_eq!(frames, 5, "a second of quarter-second frames, and one");

        let mut bench = Bench::new(2000.0);
        bench.undermine(1.0);
        bench.frame();
        assert!(bench.stands(), "it gave no warning");
        bench.undermine(-1.0);
        bench.frame();
        assert!(!bench.stands(), "it creaked on over nothing");
    }

    /// Split down the middle, each half has the footing under it, as its
    /// own whole support; a footing already lost goes with the part that
    /// stood on it.
    #[test]
    fn each_piece_is_judged_by_its_own_footings_as_built() {
        let mut bench = Bench::new(2000.0);
        bench.undermine(1.0);
        bench.frame();
        {
            let mut fractures = bench.world.write_storage::<CompoundFracture>();
            let fracture = fractures.get_mut(bench.bench).unwrap();
            let parts: Vec<_> = fracture.graph.parts().iter().map(|part| part.id).collect();
            fracture.graph.cut_loose(parts[0]);
            fracture.split_pending = true;
        }
        breakage::run(&mut bench.world);

        // The end that still stands keeps the body, being tied.
        assert!(bench.stands(), "the end on its footing fell");
        let anchored = bench.world.read_storage::<TerrainAnchored>();
        let anchor = anchored.get(bench.bench).unwrap();
        assert_eq!(anchor.footings().len(), 1);
        assert!(anchor.creaking.is_none(), "it still creaks");
        assert_eq!(
            anchor.built(),
            anchor.footings()[0].outline.area(),
            "it is held to a footing the other end has lost"
        );
        let pieces = bench.world.read_storage::<RigidBodyComponent>();
        assert_eq!(pieces.join().count(), 2);
    }

    /// What creaks in a cave raises dust from the cave's floor, not from the
    /// hill over it.
    #[test]
    fn dust_rises_from_the_ground_a_footing_stands_in() {
        let mut world = World::new();
        world.register::<Position>();
        world.register::<ParticleEmitter>();
        let terrain = build_terrain(&cave_level("None"));
        let foot = Point3::new(0.3, CAVE_FLOOR - 0.3, 0.2);
        let corners = [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)];
        let footing = Footing {
            constraints: Vec::new(),
            points: vec![foot],
            outline: Outline::round(
                corners.map(|(x, z)| from_above(foot + Vector3::new(x, 0.0, z))),
            ),
        };

        raise_dust(
            &world.entities(),
            &world.read_resource::<LazyUpdate>(),
            Some(&terrain),
            &[footing],
        );
        world.maintain();

        let positions = world.read_storage::<Position>();
        let puffs: Vec<f32> = (&positions).join().map(|at| at.0.y).collect();
        assert!(!puffs.is_empty(), "no dust rose");
        assert!(
            puffs.iter().all(|y| (y - CAVE_FLOOR).abs() < 0.5),
            "dust rose at {puffs:?}, not from the floor at {CAVE_FLOOR}"
        );
    }
}
