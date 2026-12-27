use nalgebra::Vector3;
use specs::{Entities, Join, LendJoin, Read, ReadStorage, System, Write, WriteStorage};

use super::blow::{worst, Band, Blow};
use super::component::{Death, Harm};
use super::config::HarmConfig;
use crate::character::CharacterState;
use crate::components::RigidBodyComponent;
use crate::damage::Dead;
use crate::debug::DebugLog;
use crate::physics::{PhysicsWorld, RigidBodyHandle};
use crate::projectile::Grenade;
use crate::systems::{LevelRestart, PhysicsResource};
use crate::time::Time;

/// The worst blow `body` took in the last step, of its hits and shoves
/// ([`worst`]). A hit that continues a stop split across frames is the
/// rest of a blow already judged, and is passed over; so is one with a body
/// that struck this one, whose strike counts it (`Shove::completes`), or that
/// this one struck, which it threw itself at. A hit
/// by one of `thrown` is heavy at worst. `mass` is the body's, `velocity`
/// what it moved at before the step, `in_control` whether it could brace.
pub fn worst_blow(
    world: &PhysicsWorld,
    body: RigidBodyHandle,
    mass: f32,
    velocity: Vector3<f32>,
    in_control: bool,
    thrown: &[RigidBodyHandle],
    config: &HarmConfig,
) -> Option<Blow> {
    let hits = world
        .hits_on(body)
        .filter(|hit| !hit.continues)
        .filter(|hit| {
            !world
                .shoves_on(body)
                .filter_map(|shove| shove.by)
                .any(|striker| hit.involves(striker))
        })
        .filter(|hit| {
            !world
                .shoves()
                .iter()
                .any(|shove| shove.by == Some(body) && hit.involves(shove.body))
        })
        .filter_map(|hit| {
            let blow = Blow::of_hit(hit, body, mass, velocity, in_control, config)?;
            let by_thrown = thrown.iter().any(|&thrown| hit.involves(thrown));
            Some(if by_thrown {
                blow.at_worst(Band::Heavy)
            } else {
                blow
            })
        });
    let shoves = world
        .shoves_on(body)
        .map(|shove| Blow::of_shove(shove, mass, config));
    worst(hits.chain(shoves), config)
}

/// Judges the blows each harmable body took in the step just run, and ends
/// whatever a deadly blow's beat runs out on: the room restarts for the
/// player, a creature dies.
///
/// Runs after the physics step; the knockdown it sets is taken by the
/// character's control on the next frame. A body that is no character
/// cannot brace, and nothing knocks it down. A grenade kills by its blast
/// and never by landing on a body, heavy as it is.
pub struct HarmSystem;

impl<'a> System<'a> for HarmSystem {
    type SystemData = (
        Entities<'a>,
        Read<'a, Time>,
        Read<'a, PhysicsResource>,
        Write<'a, LevelRestart>,
        Write<'a, DebugLog>,
        WriteStorage<'a, Harm>,
        WriteStorage<'a, Dead>,
        ReadStorage<'a, RigidBodyComponent>,
        ReadStorage<'a, CharacterState>,
        ReadStorage<'a, Grenade>,
    );

    fn run(
        &mut self,
        (
            entities,
            time,
            physics,
            mut restart,
            mut log,
            mut harms,
            mut deads,
            bodies,
            states,
            grenades,
        ): Self::SystemData,
    ) {
        let dt = time.delta_seconds();
        let thrown: Vec<RigidBodyHandle> = (&grenades, &bodies)
            .join()
            .map(|(_, body)| body.0)
            .collect();
        for (entity, harm, body, state) in
            (&entities, &mut harms, &bodies, (&states).maybe()).join()
        {
            harm.steady(dt);
            if harm.beat_out(dt) {
                match harm.death {
                    Death::RestartsRoom => restart.requested = true,
                    Death::Dies { lingers } => {
                        let _ = deads.insert(entity, Dead::lingering(lingers));
                    }
                }
            }
            let Some(rigid) = physics.world.body(body.0) else {
                continue;
            };
            let config = harm.config;
            let worst = worst_blow(
                &physics.world,
                body.0,
                rigid.mass(),
                harm.last_velocity,
                state.is_some_and(|state| state.locomotion.in_control()),
                &thrown,
                &config,
            );
            if let Some(blow) = worst {
                harm.last_blow = Some((blow.sudden(&config), blow.band(&config)));
                harm.suffer(&blow);
            }
            harm.last_velocity = rigid.linear_velocity();
            if let Some((sudden, band)) = harm.last_blow.filter(|_| log.is_recording()) {
                log.add(
                    format!("Harm/LastBlow/{}", entity.id()),
                    format!("{sudden:.1} m/s, {}", label(band)),
                );
            }
        }
    }
}

fn label(band: Band) -> &'static str {
    match band {
        Band::Light => "light",
        Band::Heavy => "heavy",
        Band::Deadly => "deadly",
    }
}
