//! Each frame: judge every burstable body's hardest blow, and burst or
//! split those it was too much for.

use std::sync::Arc;

use nalgebra::{Isometry3, Translation3, Unit, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use specs::{Builder, Entities, Join, LazyUpdate, Read, ReadStorage, System, Write, WriteStorage};

use super::blow::{Blow, Verdict};
use super::burstable::{Burstable, Rind};
use super::husk::Bursting;
use super::leak::{Leak, Rolling};
use super::scatter::{self, SPRAY_DROPS};
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::fracture::Debris;
use crate::model::PartLooks;
use crate::particles::{Palette, ParticleEffectType, ParticleEmitter};
use crate::sensing::ProbeTarget;
use crate::stains::{under_water, Stains};
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::water::WaterWorld;

/// How far below a fruit bursting in the air its juice is looked for on the
/// ground, in its radii.
const GROUND_REACH: f32 = 4.0;

/// A split's own splat, against the fruit's radius: juice squeezed out
/// where the skin gave, and the pulp squeezed out with it.
const SPLIT_SPLAT: f32 = 0.7;
const SPLIT_PULP: f32 = 0.3;

/// How far either side of where a blow struck the ground the surface is
/// looked for, m.
const SETTLE_REACH: f32 = 0.5;

/// How far below its centre of mass a fruit looks for the ground it rolls
/// on, in its radii: its mass sits low, so this reaches just past where it
/// rests.
const CONTACT_REACH: f32 = 1.1;

const SEED: u64 = 0x0c4e_55e7;

pub struct BurstSystem {
    rng: StdRng,
}

impl Default for BurstSystem {
    fn default() -> Self {
        Self {
            rng: StdRng::seed_from_u64(SEED),
        }
    }
}

impl<'a> System<'a> for BurstSystem {
    #[allow(clippy::type_complexity)]
    type SystemData = (
        Entities<'a>,
        Write<'a, PhysicsResource>,
        Option<Read<'a, TerrainWorld>>,
        Read<'a, LazyUpdate>,
        WriteStorage<'a, Burstable>,
        ReadStorage<'a, RigidBodyComponent>,
        Write<'a, Stains>,
        Option<Read<'a, WaterWorld>>,
    );

    fn run(
        &mut self,
        (entities, mut physics, terrain, lazy, mut burstables, bodies, mut stains, water): Self::SystemData,
    ) {
        let mut burst = Vec::new();
        for (entity, burstable, body) in (&entities, &mut burstables, &bodies).join() {
            let Some(rigid) = physics.world.body(body.0) else {
                continue;
            };
            let centre = rigid.position();
            let rotation = rigid.rotation();
            let velocity_now = rigid.linear_velocity();
            let came_in = burstable.last_velocity;
            burstable.last_velocity = velocity_now;

            if let Rind::Split(leak) = &mut burstable.rind {
                let contact = terrain.as_deref().and_then(|terrain| {
                    let reach = burstable.radius * CONTACT_REACH;
                    terrain
                        .raycast(centre, -Vector3::y(), reach)
                        .map(|hit| (hit.point, hit.normal))
                });
                let rolling = Rolling {
                    kind: burstable.juice.stain,
                    radius: burstable.radius,
                    rotation,
                    contact,
                };
                leak.step(&rolling, &mut stains, &mut self.rng);
            }

            let Some(blow) = Blow::hardest(&physics.world, body.0, &burstable.thresholds) else {
                continue;
            };
            let verdict = blow.verdict(&burstable.rind, &burstable.thresholds);
            if verdict == Verdict::Holds {
                continue;
            }

            // Where the juice meets the ground: under where it struck it,
            // or else under it. A hit is recorded before the solve closes
            // it, so where it struck may be some way off the surface: the
            // surface is found again along the ground's normal.
            let ground = terrain.as_deref().and_then(|terrain| {
                let (from, down) = match blow.on_ground {
                    Some((point, normal)) => (point + normal * SETTLE_REACH, -normal),
                    None => (centre, -Vector3::y()),
                };
                let reach = match blow.on_ground {
                    Some(_) => 2.0 * SETTLE_REACH,
                    None => burstable.radius * GROUND_REACH,
                };
                terrain
                    .raycast(from, down, reach)
                    .map(|hit| (hit.point, hit.normal))
            });
            let seed = self.rng.gen::<f32>();

            match verdict {
                Verdict::Splits => {
                    // The skin gives where its look has it open, or else
                    // where it was struck; a blast splits it anywhere.
                    let split = match &burstable.split_look {
                        Some(look) => {
                            lazy.insert(entity, ModelInstance::new(Arc::clone(&look.model)));
                            look.at
                        }
                        None => {
                            let towards = match blow.on_ground {
                                Some((point, _)) => point - centre,
                                None => {
                                    Vector3::new(self.rng.gen(), self.rng.gen(), self.rng.gen())
                                        .map(|c: f32| c - 0.5)
                                }
                            };
                            Unit::try_new(rotation.inverse() * towards, 1e-6)
                                .unwrap_or(-Vector3::y_axis())
                        }
                    };
                    burstable.rind = Rind::Split(Leak::new(split));
                    if let Some((point, normal)) = ground {
                        let mut squeezed = burstable.clone();
                        squeezed.radius *= SPLIT_SPLAT;
                        if let Some(stroke) =
                            scatter::splat(&squeezed, point, normal, came_in, rotation, seed)
                        {
                            stains.add(stroke.with_pulp(SPLIT_PULP));
                        }
                    }
                }
                Verdict::Bursts => {
                    // A blast drives the juice its own way, so the splat
                    // draws out away from it.
                    let thrown = if blow.blast {
                        came_in + blow.push
                    } else {
                        came_in
                    };
                    if let Some((point, normal)) = ground {
                        // A stain forms only on dry ground.
                        if let Some(stroke) = scatter::splat(
                            burstable, point, normal, thrown, rotation, seed,
                        )
                        .filter(|stroke| {
                            !water
                                .as_deref()
                                .is_some_and(|w| under_water(stroke, &w.query()))
                        }) {
                            stains.add(stroke);
                        }
                    }
                    let blast = blow.blast.then_some(blow.push);
                    let bursting = Bursting {
                        pose: Isometry3::from_parts(Translation3::from(centre.coords), rotation),
                        velocity: came_in,
                        blast,
                    };
                    // Its pieces fly out through its husk, which is where they
                    // were.
                    let mut broke = vec![body.0];
                    for piece in &burstable.husk {
                        let Some((freed, collider)) =
                            piece.fling(&mut physics.world, &bursting, &mut self.rng)
                        else {
                            continue;
                        };
                        broke.push(freed);
                        lazy.create_entity(&entities)
                            .with(Position((bursting.pose * piece.at).coords))
                            .with(Orientation(rotation))
                            .with(Velocity(Vector3::zeros()))
                            .with(RigidBodyComponent(freed))
                            .with(Renderable)
                            .with(PartLooks::new([(collider, piece.look.clone())]))
                            .with(Debris::new(entity, piece.size))
                            .build();
                    }
                    for (flinder, model) in
                        scatter::pieces(burstable, centre, came_in, blast, &mut self.rng)
                    {
                        lazy.create_entity(&entities)
                            .with(Position(flinder.flight.position.coords))
                            .with(Orientation(flinder.flight.orientation))
                            .with(ModelInstance::new(model))
                            .with(Renderable)
                            .with(flinder.off(broke.iter().copied()))
                            .build();
                    }
                    let scale = burstable.radius / 0.5;
                    let spray_from = ground.map_or(centre, |(point, _)| point);
                    lazy.create_entity(&entities)
                        .with(Position(spray_from.coords))
                        .with(
                            ParticleEmitter::new(ParticleEffectType::Juice)
                                .with_burst((SPRAY_DROPS as f32 * scale * scale) as u32)
                                .with_lifetime(0.05)
                                .with_scale(scale)
                                .with_palette(Palette::single(burstable.juice.spray)),
                        )
                        .build();
                    burst.push((entity, body.0));
                }
                Verdict::Holds => {}
            }
        }

        for (entity, body) in burst {
            physics.world.remove_body(body);
            let _ = entities.delete(entity);
        }
    }
}
