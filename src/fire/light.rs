//! Fire as a light source.
//!
//! ```text
//!   Burning bodies ─▶ Glow each ─▶ hearths: bodies burning side by side
//!                                     │ one light to each
//!                                     ▼
//!                      PointLight + FireLight on one of its bodies
//! ```
//!
//! A light is worked out at every pixel of the scene, so bodies that burn as
//! one fire light it as one. Nothing else has to know that fire and lighting
//! are related.

use nalgebra::Vector3;
use specs::{
    Component, DenseVecStorage, Entities, Entity, Join, LendJoin, ReadStorage, System, WriteStorage,
};

use crate::components::Position;
use crate::fire::components::FireSeat;
use crate::fire::Burning;
use crate::lighting::PointLight;
use crate::rendering::colour::Colour;

/// Colour of firelight: warm, well short of the orange of the flame itself, so
/// lit surfaces read as firelit rather than tinted orange.
const FIRE_COLOUR: Colour = Colour::rgb(1.0, 0.65, 0.3);

/// Light intensity at the middle of the flicker, as luminance.
///
/// Re-derived for the luminance convention: the old value (2.0) was a
/// multiplier on `FIRE_COLOUR` (luminance 0.699), so `2.0 * 0.699 = 1.398`
/// keeps the same cast light.
const BASE_INTENSITY: f32 = 1.398;

/// Fraction of `BASE_INTENSITY` the flicker swings either side of the middle.
const FLICKER_DEPTH: f32 = 0.25;

/// Reach of firelight for the root of the surface alight, in m²: a burning
/// crate lights more of the room than a burning pebble. And the least and the
/// most it reaches, m.
const RANGE_PER_ROOT_SURFACE: f32 = 4.25;
const RANGE: (f32, f32) = (3.0, 10.0);

/// How near a hearth a body must burn to be part of it, m.
const SIDE_BY_SIDE: f32 = 3.5;

/// Height above the entity origin where the flame is brightest: a fire stands
/// on what it burns, so its light does not come from the middle of it.
const FLAME_CENTRE_HEIGHT: f32 = 0.6;

/// Two detuned sine waves; their beat gives an irregular flicker without
/// needing a random source or any per-entity state.
const FLICKER_HZ_A: f32 = 7.3;
const FLICKER_HZ_B: f32 = 11.9;

/// The strength (`Burning::strength`) from which a fire gives all its light.
const WELL_ALIGHT: f32 = 0.35;

/// How much surface alight gives `BASE_INTENSITY`, m², and how many times that
/// the brightest hearth gives.
const BASE_SURFACE: f32 = 12.0;
const BRIGHTEST: f32 = 2.0;

/// Phase offset per entity id, in seconds. Fires lit by the same explosion
/// share a burn time, so without this they would flicker in lockstep. An
/// irrational-ish stride keeps neighbouring ids far apart in phase.
const PHASE_STAGGER: f32 = 0.618;

/// Marks a `PointLight` as owned by `FireLightSystem`.
///
/// Without this, the system cannot tell its own lights apart from lights
/// authored elsewhere (e.g. a glowing orb's permanent glow) — both are just a
/// `PointLight` on an entity. The marker lets attach/update/removal all key
/// on "does fire own this light" rather than "does this entity have a light",
/// so extinguishing a fire never touches a light it didn't create.
#[derive(Component, Debug, Default)]
#[storage(DenseVecStorage)]
pub struct FireLight;

/// What one burning body gives the light of its fire.
struct Glow {
    entity: Entity,
    /// Where its light comes from, in the world.
    at: Vector3<f32>,
    /// How much of its surface is alight, as that of a fire that has hold of
    /// half its body lights the ground as well as one that has all of it, m².
    alight: f32,
    /// How long it has burned, s.
    clock: f32,
    /// Whether it carries its fire's light already.
    lights: bool,
}

/// Bodies burning side by side, and the light they give together.
struct Hearth {
    /// The body that carries the light.
    bearer: Entity,
    /// Where the bearer's own light comes from, which is what others are
    /// beside.
    at: Vector3<f32>,
    clock: f32,
    /// The surface alight of all of them, m², and its middle, times that.
    alight: f32,
    middle: Vector3<f32>,
}

impl Hearth {
    fn around(glow: &Glow) -> Self {
        let mut hearth = Self {
            bearer: glow.entity,
            at: glow.at,
            clock: glow.clock,
            alight: 0.0,
            middle: Vector3::zeros(),
        };
        hearth.take_in(glow);
        hearth
    }

    fn take_in(&mut self, glow: &Glow) {
        self.alight += glow.alight;
        self.middle += glow.at * glow.alight;
    }

    /// Its light, the bearer's entity standing at `bearer`.
    fn light(&self, bearer: &Vector3<f32>) -> PointLight {
        let middle = if self.alight > 0.0 {
            self.middle / self.alight
        } else {
            self.at
        };
        let bright = (self.alight / BASE_SURFACE).min(BRIGHTEST);
        let range = RANGE_PER_ROOT_SURFACE * self.alight.sqrt();
        PointLight::new(
            FIRE_COLOUR,
            bright * flicker_intensity(phase(self.bearer, self.clock), self.clock),
            range.clamp(RANGE.0, RANGE.1),
        )
        .with_offset(middle - bearer)
    }
}

/// The hearths `glows` burn in. One that has a light keeps it for as long as
/// its bearer burns, or the light would jump from body to body.
fn hearths(mut glows: Vec<Glow>) -> Vec<Hearth> {
    glows.sort_by(|a, b| {
        let by_light = b.lights.cmp(&a.lights);
        by_light.then(b.alight.total_cmp(&a.alight))
    });
    let mut hearths: Vec<Hearth> = Vec::new();
    for glow in &glows {
        let off = |hearth: &Hearth| (hearth.at - glow.at).norm();
        let nearest = hearths
            .iter_mut()
            .min_by(|a, b| off(a).total_cmp(&off(b)))
            .filter(|hearth| off(hearth) < SIDE_BY_SIDE);
        match nearest {
            Some(hearth) => hearth.take_in(glow),
            None => hearths.push(Hearth::around(glow)),
        }
    }
    hearths
}

/// Gives each fire a `PointLight`, animates its flicker, and removes it when
/// the fire goes out.
///
/// Each hearth, and each tended fire, occupies one of the collector's
/// active-light slots while it burns.
pub struct FireLightSystem;

impl<'a> System<'a> for FireLightSystem {
    type SystemData = (
        Entities<'a>,
        ReadStorage<'a, Burning>,
        ReadStorage<'a, FireSeat>,
        ReadStorage<'a, Position>,
        WriteStorage<'a, PointLight>,
        WriteStorage<'a, FireLight>,
    );

    fn run(
        &mut self,
        (entities, burnings, seats, positions, mut lights, mut fire_lights): Self::SystemData,
    ) {
        let mut lit: Vec<(Entity, PointLight)> = Vec::new();
        let mut glows = Vec::new();
        for (entity, fire, position, seat) in
            (&entities, &burnings, &positions, (&seats).maybe()).join()
        {
            let clock = fire.clock();
            match seat {
                Some(seat) => {
                    let intensity = flicker_intensity(phase(entity, clock), clock);
                    let light = PointLight::new(FIRE_COLOUR, intensity, seat.light_range());
                    lit.push((entity, light.with_offset(seat.light_offset())));
                }
                None => glows.push(Glow {
                    entity,
                    at: position.0 + Vector3::new(0.0, FLAME_CENTRE_HEIGHT, 0.0),
                    alight: fire.surface() * (fire.strength() / WELL_ALIGHT).min(1.0),
                    clock,
                    lights: fire_lights.contains(entity),
                }),
            }
        }
        for hearth in hearths(glows) {
            if let Some(bearer) = positions.get(hearth.bearer) {
                lit.push((hearth.bearer, hearth.light(&bearer.0)));
            }
        }

        // A light whose fire has gone out, or is another's now, is no longer a
        // light, but only if this system is the one that put it there.
        let gone: Vec<Entity> = (&entities, &fire_lights)
            .join()
            .map(|(entity, _)| entity)
            .filter(|entity| !lit.iter().any(|(bearer, _)| bearer == entity))
            .collect();
        for entity in gone {
            lights.remove(entity);
            fire_lights.remove(entity);
        }
        for (entity, light) in lit {
            lights.insert(entity, light).ok();
            fire_lights.insert(entity, FireLight).ok();
        }
    }
}

/// Where in its flicker the light of a fire borne by `entity` is.
fn phase(entity: Entity, clock: f32) -> f32 {
    clock + entity.id() as f32 * PHASE_STAGGER
}

/// Flicker as the beat of two detuned sines, faded in over the first second so
/// a fire does not pop into existence at full brightness.
///
/// `phase` is the fire's own burn time plus a per-entity stagger, so fires do
/// not pulse in unison.
fn flicker_intensity(phase: f32, burn_time: f32) -> f32 {
    let wobble = (phase * FLICKER_HZ_A).sin() * 0.6 + (phase * FLICKER_HZ_B).sin() * 0.4;
    let ignition_fade = burn_time.clamp(0.0, 1.0);
    BASE_INTENSITY * (1.0 + wobble * FLICKER_DEPTH) * ignition_fade
}

#[cfg(test)]
mod tests {
    use specs::{Builder, RunNow, World, WorldExt};

    use super::*;

    #[test]
    fn a_point_light_without_fire_light_is_left_alone() {
        // Regression: the removal join used to key on having no fire alone, which
        // matched *any* entity with a `PointLight` and no fire — deleting
        // lights this system never created (e.g. a glowing orb's permanent
        // glow). The `FireLight` marker must be required for removal.
        let mut world = World::new();
        world.register::<Burning>();
        world.register::<FireSeat>();
        world.register::<PointLight>();
        world.register::<FireLight>();
        world.register::<Position>();

        let entity = world
            .create_entity()
            .with(PointLight::new(Colour::WHITE, 1.0, 10.0))
            .build();

        let mut system = FireLightSystem;
        system.run_now(&world);
        world.maintain();

        assert!(
            world.read_storage::<PointLight>().get(entity).is_some(),
            "FireLightSystem removed a PointLight it did not own"
        );
    }

    fn glow(world: &mut World, x: f32, alight: f32, lights: bool) -> Glow {
        Glow {
            entity: world.create_entity().build(),
            at: Vector3::new(x, 0.0, 0.0),
            alight,
            clock: 5.0,
            lights,
        }
    }

    #[test]
    fn bodies_burning_side_by_side_share_a_light_and_far_ones_do_not() {
        let mut world = World::new();
        let glows = [0.0, 1.0, 2.0, 40.0].map(|x| glow(&mut world, x, 4.0, false));
        let hearths = hearths(glows.into());
        assert_eq!(hearths.len(), 2);
        let near = &hearths[0];
        assert_eq!(near.alight, 12.0);
        // From the middle of the three.
        let light = near.light(&near.at);
        assert!((near.at + light.offset).x - 1.0 < 1e-5);
    }

    #[test]
    fn a_hearth_s_light_stays_on_the_body_that_bears_it() {
        let mut world = World::new();
        let old = glow(&mut world, 0.0, 1.0, true);
        let bearer = old.entity;
        let fiercer = glow(&mut world, 1.0, 9.0, false);
        let hearths = hearths(vec![fiercer, old]);
        assert_eq!(hearths.len(), 1);
        assert_eq!(hearths[0].bearer, bearer);
    }

    #[test]
    fn flicker_stays_within_the_intended_band() {
        // Sampled densely enough to catch the beat peaks of both sines.
        let mut min = f32::MAX;
        let mut max = f32::MIN;
        for step in 0..20_000 {
            let value = flicker_intensity(step as f32 * 0.001, 5.0);
            min = min.min(value);
            max = max.max(value);
        }
        let bound = BASE_INTENSITY * FLICKER_DEPTH;
        assert!(min >= BASE_INTENSITY - bound - 1e-3, "dipped to {}", min);
        assert!(max <= BASE_INTENSITY + bound + 1e-3, "peaked at {}", max);
        // The flicker must actually move, or it is not a flicker.
        assert!(max - min > bound, "flicker range {} too small", max - min);
    }

    #[test]
    fn a_new_fire_fades_in_rather_than_popping() {
        assert_eq!(flicker_intensity(0.0, 0.0), 0.0);
        let quarter = flicker_intensity(0.0, 0.25);
        let full = flicker_intensity(0.0, 1.0);
        assert!(quarter > 0.0 && quarter < full);
        // Fully faded in by one second, and staying there.
        assert_eq!(flicker_intensity(0.0, 1.0), flicker_intensity(0.0, 30.0));
    }
}
