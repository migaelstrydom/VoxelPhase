use specs::Dispatcher;

use crate::aim::AimPredictionSystem;
use crate::animation::critter::{CritterAnimationSystem, CritterProbeConfigSystem};
use crate::animation::fish::FishRigSystem;
use crate::animation::stilts::{StiltAnimationSystem, StiltProbeConfigSystem};
use crate::animation::swim::SwimRigSystem;
use crate::animation::thistle::ThistleRigSystem;
use crate::animation::{AnimationProbeConfigSystem, CharacterAnimationSystem};
use crate::burst::BurstSystem;
use crate::character::ledge::LedgeSensorSystem;
use crate::character::{ContactGroundingSystem, ImmersionSystem};
use crate::cleave::{SolidCleaveSystem, SolidShareSystem};
use crate::creature::{
    AlertTelegraphSystem, BrainSystem, CollectionSystem, EdgeSystem, FlyerLocomotionSystem,
    HaulSystem, LobberSystem, MeleeAttackSystem, PerceptionSystem, PunchSystem,
    RollerLocomotionSystem, ShellSystem, ShockRingSystem, SlamSystem, SnapTrapSystem,
    SwimmerLocomotionSystem,
};
use crate::damage::{
    BlastDamageSystem, BurnDamageSystem, DamageApplySystem, DeathSystem, ImpactDamageSystem,
};
use crate::explosion::{AftermathSystem, BlastLightSystem, ExplosionSystem};
use crate::fire::systems::{
    BurnSystem, BurnThroughSystem, DouseSystem, FireIgnitionSystem, FireLightSystem,
    FireLookSystem, FireShareSystem, FireSpreadSystem, PlumeSystem,
};
use crate::fizzle::FizzleSystem;
use crate::flinders::FlinderSystem;
use crate::foliage::{
    FoliageLandingSystem, FoliageRustleSystem, FoliageTrailSystem, FoliageUprootSystem,
};
use crate::footing::{AnchorShareSystem, TerrainAnchorSystem};
use crate::force_field::ForceFieldSystem;
use crate::fracture::{DebrisCullSystem, FractureSystem};
use crate::gamepad::GamepadSystem;
use crate::glass::{BubbleBurstSystem, BubbleShareSystem, GlassCrackSystem, SheetShareSystem};
use crate::hanging::HangSystem;
use crate::harm::HarmSystem;
use crate::held::HeldTilesSystem;
use crate::input::InputActionSystem;
use crate::kraken::{KrakenArmSystem, KrakenSystem};
use crate::light_shaft::LightShaftSystem;
use crate::lighting::LightCollectionSystem;
use crate::meadow::MeadowSystem;
use crate::objective::{
    AttendantSystem, BrazierSystem, CarriedSystem, EnclosedSystem, GoalSystem, HoverSystem,
    KeepSolidsSystem, ProgressSystem,
};
use crate::particles::{ParticleSpawnSystem, ParticleUpdateSystem};
use crate::plants::{PlantBareSystem, PlantShareSystem};
use crate::platform::MovingPlatformSystem;
use crate::projectile::{
    GrenadeBeltDrawSystem, GrenadeSpawnSystem, GrenadeVisualSystem, HeldGrenadeSystem,
    LifetimeSystem, ProjectileDetonationSystem,
};
use crate::pump::{PlumbingShareSystem, PumpSystem};
use crate::rubble::{BoulderCullSystem, RubbleSpawnSystem};
use crate::sensing::SensorProbeSystem;
use crate::sled::HoverSledSystem;
use crate::stains::{StainDropSystem, StainSystem};
use crate::systems::{
    CameraControlSystem, CharacterControlSystem, OutOfWorldSystem, PartDrawSystem,
    PhysicsSyncSystem, PlayerInputSystem, RenderSystem, TerrainUpdateSystem, WaterSystem,
};
use crate::trampoline::TrampolineBedSystem;
use crate::traversal::TraversalPlanSystem;

use super::system_timing::TimedDispatcherBuilder;

/// Builds the system dispatcher with proper dependency ordering.
pub fn build_dispatcher<'a, 'b>() -> Dispatcher<'a, 'b> {
    TimedDispatcherBuilder::new()
        // === Phase 1: Input processing ===
        .with(InputActionSystem, "input_actions", &[])
        .with(GamepadSystem, "gamepad", &["input_actions"])
        .with(PlayerInputSystem, "player_input", &["gamepad"])
        // Creature AI fills the same intent the keyboard does, so it belongs in
        // the input phase alongside PlayerInputSystem — both must land before
        // character_control consumes intent. Perception reads last frame's
        // synced positions, which is the same one-frame-old world the player
        // is reacting to on screen.
        .with(PerceptionSystem, "perception", &["input_actions"])
        .with(BrainSystem, "brain", &["perception"])
        // Rolling creatures consume the same intent the walk FSM does, just
        // as torque instead of velocity. Must land before physics_sync.
        // A swing is decided by the brain and timed here, so the blow it
        // throws is in the queue before `damage_apply` drains it.
        .with(MeleeAttackSystem, "melee_attack", &["brain"])
        .with(AlertTelegraphSystem, "alert_telegraph", &["brain"])
        // A creature hanging on to whom it bit hauls them instead of what it
        // meant to do; the jump that breaks its hold is let go in time for
        // `character_control` to make it.
        .with(HaulSystem, "haul", &["melee_attack", "player_input"])
        // Whoever the kraken holds only treads water: it has the last word on
        // what they mean to do and on what drags them.
        .with(KrakenSystem, "kraken", &["haul"])
        // A creature slams the ground where its body's blow does not reach.
        .with(SlamSystem, "slam", &["melee_attack", "haul"])
        // Where a creature means to go, its blow included, kept off edges
        // before anything takes it there.
        .with(EdgeSystem, "edges", &["melee_attack", "haul", "slam"])
        .with(RollerLocomotionSystem, "roller_locomotion", &["edges"])
        // Swimming creatures likewise, as thrust through the water.
        .with(SwimmerLocomotionSystem, "swimmer_locomotion", &["brain"])
        // Flying creatures, as impulses on a body gravity does not pull.
        .with(FlyerLocomotionSystem, "flyer_locomotion", &["brain"])
        // Lobbers throw at what perception found this frame, and traps bite
        // and hold it; the jump that breaks a trap's hold is let go in time
        // for `character_control` to make it.
        .with(LobberSystem, "lobber", &["perception"])
        .with(SnapTrapSystem, "snap_trap", &["perception", "player_input"])
        // The player's way across the ground ahead, planned on the world as
        // last stepped and from the player's intent; drawn on F6, captured on
        // F7, and rewriting that intent to follow it unless F8 turns tracking
        // off.
        .with(
            TraversalPlanSystem,
            "traversal_plan",
            &["player_input", "haul", "kraken"],
        )
        // The edge at the hands, from the world as last stepped; drawn with
        // the plan's overlay.
        .with(LedgeSensorSystem, "ledge_sensor", &["traversal_plan"])
        .with(
            CharacterControlSystem,
            "character_control",
            &["player_input", "edges", "traversal_plan", "ledge_sensor"],
        )
        // Platform motors state their intent as a velocity, exactly as the
        // character systems do, and must land before physics_sync turns it
        // into a drive target.
        .with(MovingPlatformSystem, "moving_platform", &["input_actions"])
        // A sled's thrust is read from where its riders stand, and lands in
        // the step this frame's physics_sync takes.
        .with(HoverSledSystem, "hover_sled", &["character_control"])
        // Physics engine (buoyancy forces computed per-substep internally)
        .with(
            PhysicsSyncSystem::default(),
            "physics_sync",
            &[
                "character_control",
                "roller_locomotion",
                "flyer_locomotion",
                "alert_telegraph",
                "moving_platform",
                "hover_sled",
            ],
        )
        // What a creature's blow gives beyond the collision, added as it
        // lands: the two are judged as one.
        .with(PunchSystem, "punch", &["physics_sync"])
        // What rings of shock strike as they run on, judged with the step's
        // own blows.
        .with(ShockRingSystem, "shock_ring", &["punch"])
        // Brittle sheets craze under this frame's impacts first, so that a
        // hit on a pane is judged against a web of shards and not one slab.
        .with(GlassCrackSystem, "glass_crack", &["physics_sync"])
        .with(BubbleBurstSystem, "bubble_burst", &["physics_sync"])
        // What has burnt through gives way beside what this frame's blows break.
        .with(BurnThroughSystem, "burn_through", &["physics_sync"])
        .with(
            SolidCleaveSystem,
            "solid_cleave",
            &["physics_sync", "burn_through"],
        )
        // Compound body fracture (uses solver impulses from this frame)
        .with(
            FractureSystem,
            "fracture",
            &[
                "physics_sync",
                "glass_crack",
                "bubble_burst",
                "burn_through",
                "solid_cleave",
            ],
        )
        // A piece split off a compound gets its owners' shares: a cluster of
        // glass its sheet, a wedge its solid, a welded piece its anchoring, a
        // branch its leaves; glass left with no stone bursts.
        .with(SheetShareSystem, "sheet_share", &["fracture"])
        .with(SolidShareSystem, "solid_share", &["fracture"])
        .with(AnchorShareSystem, "anchor_share", &["fracture"])
        .with(PlantShareSystem, "plant_share", &["fracture"])
        .with(PlantBareSystem, "plant_bare", &["plant_share"])
        .with(PlumbingShareSystem, "plumbing_share", &["fracture"])
        .with(BubbleShareSystem, "bubble_share", &["fracture"])
        // What hangs from a stone moves with it, or falls if it has gone.
        .with(HangSystem, "hang", &["fracture"])
        // Pieces the fracture freed and the level's budget will not keep.
        .with(DebrisCullSystem, "debris_cull", &["fracture"])
        // Whatever has fallen past the bottom of the world is gone; the
        // player past it asks for the level to begin again.
        .with(OutOfWorldSystem, "out_of_world", &["debris_cull"])
        // The step's blows on the player, judged: a knockdown the next
        // frame's control takes, a deadly one the room's restart a beat on.
        .with(HarmSystem, "harm", &["physics_sync", "shock_ring"])
        .with(
            BurstSystem::default(),
            "burst",
            &["physics_sync", "shock_ring"],
        )
        // Breakable bodies drawn as their parts now stand, after everything
        // that cut, split or re-centred them this frame.
        .with(
            PartDrawSystem,
            "part_draw",
            &[
                "fracture",
                "sheet_share",
                "solid_share",
                "anchor_share",
                "plant_bare",
                "plumbing_share",
                "bubble_share",
            ],
        )
        // Fire stays on the pieces of what it broke, as they are now drawn.
        .with(FireShareSystem, "fire_share", &["part_draw"])
        // Animation and sensing. Probes are configured from last-frame
        // animator state, fired against this-frame physics, and consumed
        // by the animator in the same frame — no one-frame lag on ground
        // contacts.
        .with(
            AnimationProbeConfigSystem,
            "animation_probe_config",
            &["physics_sync"],
        )
        // Critters aim their own foot probes from the same seam, into the
        // same sensor set the humanoid uses. Both must land before the
        // probes are fired.
        .with(
            CritterProbeConfigSystem,
            "critter_probe_config",
            &["physics_sync"],
        )
        .with(
            StiltProbeConfigSystem,
            "stilt_probe_config",
            &["physics_sync"],
        )
        .with(
            SensorProbeSystem,
            "sensor_probe",
            &[
                "animation_probe_config",
                "critter_probe_config",
                "stilt_probe_config",
            ],
        )
        // The one writer of `Grounding`, for every character. Runs after
        // physics, on this frame's contacts; the animator reads it in the same
        // frame and `character_control` at the top of the next.
        .with(
            ContactGroundingSystem,
            "contact_grounding",
            &["physics_sync"],
        )
        // The one writer of `Immersion`: the water in each character's
        // column, read by the animator this frame and `character_control` the
        // next, like grounding.
        .with(ImmersionSystem, "immersion", &["physics_sync"])
        .with(
            CritterAnimationSystem,
            "critter_animation",
            &["sensor_probe", "contact_grounding"],
        )
        // A peeper's eye and neck are posed from what the brain and the
        // swing decided earlier in the frame, so this also runs after both.
        .with(
            StiltAnimationSystem,
            "stilt_animation",
            &["sensor_probe", "contact_grounding", "melee_attack", "slam"],
        )
        // The kraken's arm is wound round its quarry where the step left them.
        .with(KrakenArmSystem, "kraken_arm", &["physics_sync"])
        // A fish's fins, wings and eyes are drawn from this frame's speed.
        .with(FishRigSystem, "fish_rig", &["physics_sync"])
        // A thistle's petals answer how it moves, what struck it this frame
        // and what is in their way.
        .with(ThistleRigSystem, "thistle_rig", &["physics_sync"])
        // A small swimmer's stroke is drawn from this frame's beat and speed.
        .with(
            SwimRigSystem,
            "swim_rig",
            &["swimmer_locomotion", "physics_sync"],
        )
        // Catching happens on this frame's synced positions, so a critter
        // caught at a sprint is caught where the player saw it.
        .with(
            EnclosedSystem,
            "enclosed",
            &["physics_sync", "burst", "out_of_world"],
        )
        .with(AttendantSystem, "attendant", &["enclosed"])
        .with(CarriedSystem, "carried", &["physics_sync", "out_of_world"])
        .with(
            CollectionSystem,
            "collection",
            &["physics_sync", "enclosed"],
        )
        // The objective, in the order it is decided: the clock runs, solids
        // bob into reach and are taken, the goal reads the resulting count,
        // and the brazier answers it (or is found knocked over).
        // What is taken is kept through a death only once the player has
        // been judged safe with it.
        .with(
            KeepSolidsSystem,
            "keep_solids",
            &["collection", "character_control", "harm"],
        )
        .with(ProgressSystem, "objective_progress", &["physics_sync"])
        .with(
            HoverSystem,
            "hover",
            &["physics_sync", "enclosed", "carried"],
        )
        .with(
            GoalSystem,
            "goal",
            &["collection", "objective_progress", "physics_sync"],
        )
        .with(BrazierSystem, "brazier", &["goal"])
        .with(LightShaftSystem, "light_shaft", &["brazier"])
        .with(CameraControlSystem, "camera_control", &["physics_sync"])
        .with(TrampolineBedSystem, "trampoline_bed", &["physics_sync"])
        .with(FoliageLandingSystem, "foliage_landing", &["physics_sync"])
        .with(
            FoliageRustleSystem::default(),
            "foliage_rustle",
            &["physics_sync"],
        )
        .with(
            FoliageTrailSystem::default(),
            "foliage_trail",
            &["physics_sync"],
        )
        // Where a throw would land, predicted from this frame's camera and
        // this frame's arm state — the same two things the throw itself reads,
        // so the cursor and the grenade cannot disagree.
        .with(
            AimPredictionSystem::default(),
            "aim_prediction",
            &["camera_control", "character_control"],
        )
        // Projectiles and explosions
        .with(GrenadeSpawnSystem, "grenade_spawn", &["camera_control"])
        .with(LifetimeSystem, "lifetime", &["grenade_spawn"])
        .with(
            CharacterAnimationSystem,
            "character_animation",
            // After the throw is committed, so the arm moves on the click.
            &[
                "sensor_probe",
                "contact_grounding",
                "immersion",
                "grenade_spawn",
            ],
        )
        // The grenade being wound up rides in the hand the animator drew.
        .with(HeldGrenadeSystem, "held_grenade", &["character_animation"])
        // Those left on the belt ride at the waist it drew.
        .with(
            GrenadeBeltDrawSystem,
            "grenade_belt_draw",
            &["character_animation"],
        )
        // Grenade glow tracks velocity, so it runs after physics has synced it
        // and before lights are collected for the frame.
        .with(
            GrenadeVisualSystem::default(),
            "grenade_visuals",
            &["lifetime"],
        )
        .with(
            ProjectileDetonationSystem,
            "projectile_detonation",
            &["lifetime"],
        )
        .with(
            ExplosionSystem::default(),
            "explosion",
            &["projectile_detonation"],
        )
        .with(FizzleSystem, "fizzle", &["projectile_detonation"])
        // The blast flash is the brightest light in the game and the shortest
        // lived, so it must be updated after explosions create it and before
        // the frame's lights are chosen.
        .with(BlastLightSystem, "blast_light", &["explosion"])
        .with(FireIgnitionSystem, "fire_ignition", &["explosion"])
        // A blast tears shrubs loose before its shove is let loose, so the
        // shove throws the cores it makes.
        .with(FoliageUprootSystem, "foliage_uproot", &["explosion"])
        .with(
            FireSpreadSystem::default(),
            "fire_spread",
            &["fire_ignition"],
        )
        .with(DouseSystem::default(), "fire_douse", &["fire_spread"])
        // After the pieces of what broke have had their shares of its fire,
        // which are read from where it stood when it last burnt.
        .with(
            BurnSystem,
            "burn",
            &["fire_share", "fire_ignition", "fire_douse"],
        )
        .with(FireLookSystem, "fire_look", &["burn"])
        .with(PlumeSystem, "fire_plume", &["burn"])
        // Firelight tracks the burning, so it must settle before lights are
        // collected.
        .with(FireLightSystem, "fire_light", &["burn"])
        // Damage. Each source runs after whatever produces the thing that
        // hurts: the blast reader must see explosions before
        // `world.maintain()` deletes them, and the burn reader must see this
        // frame's ignitions and burn-outs. Apply then drains all three at
        // once, so a frame's blast, burn and impact land together and only one
        // can be the killing blow.
        .with(BlastDamageSystem, "blast_damage", &["explosion"])
        .with(BurnDamageSystem, "burn_damage", &["burn"])
        .with(ImpactDamageSystem, "impact_damage", &["physics_sync"])
        .with(
            DamageApplySystem,
            "damage_apply",
            &[
                "blast_damage",
                "burn_damage",
                "impact_damage",
                "melee_attack",
                "snap_trap",
            ],
        )
        .with(DeathSystem, "death", &["damage_apply", "harm"])
        // A shell breaks the frame its deadly blow lands, from where it is
        // drawn.
        .with(ShellSystem, "shell", &["harm", "stilt_animation"])
        // A blast is spread over frames, a stage on each: carved, remeshed,
        // then swapped in, its shove and rubble let loose with it, and the
        // water caught up on the frame after.
        .with(TerrainUpdateSystem, "terrain_update", &["explosion"])
        .with(AftermathSystem, "aftermath", &["terrain_update"])
        .with(RubbleSpawnSystem::default(), "rubble_spawn", &["aftermath"])
        // Flinders fall against the terrain as remeshed this frame.
        .with(FlinderSystem::default(), "flinders", &["terrain_update"])
        .with(StainDropSystem::default(), "stain_drop", &["flinders"])
        .with(StainSystem::default(), "stains", &["stain_drop", "burst"])
        .with(
            BoulderCullSystem::default(),
            "boulder_cull",
            &["rubble_spawn"],
        )
        // Footings go with the ground carved this frame, and what pieces have
        // split off is judged by the footings it has left.
        .with(
            TerrainAnchorSystem,
            "terrain_anchor",
            &["terrain_update", "anchor_share"],
        )
        // What stands held closes behind the tiles that have left it, by a
        // break or by their ground going, before the next step meets it.
        .with(
            HeldTilesSystem,
            "held_tiles",
            &["fracture", "terrain_anchor"],
        )
        // The meadow regrows over the terrain as remeshed this frame.
        .with(MeadowSystem, "meadow", &["terrain_update"])
        // Pumps stand where their bodies are before the water steps.
        .with(PumpSystem, "pump", &["terrain_update"])
        // Water simulation (after terrain update so dirty_regions are visible)
        .with(
            WaterSystem::default(),
            "water",
            &["terrain_update", "pump", "kraken_arm"],
        )
        // Particles
        .with(
            ParticleSpawnSystem,
            "particle_spawn",
            // Grenade visuals set their trail's spawn rate for the frame, and
            // attendants shed theirs from where they have moved to.
            &["explosion", "grenade_visuals", "attendant"],
        )
        .with(ParticleUpdateSystem, "particle_update", &["particle_spawn"])
        // Force fields read the step's suspensions, throw up their kick-up
        // and move their underglow, which the lights collected next must see.
        .with(ForceFieldSystem, "force_field", &["physics_sync"])
        // Per-frame point light selection. Must see the final camera position
        // and every light attached this frame, so it runs after both the camera
        // and the systems that create or remove lights. RenderSystem is
        // thread-local, so it always runs after this.
        .with(
            LightCollectionSystem::default(),
            "light_collection",
            &[
                "camera_control",
                "fire_light",
                "grenade_visuals",
                "blast_light",
                "force_field",
            ],
        )
        // Rendering (thread-local)
        .with_thread_local(RenderSystem::default(), "render")
        .build()
}

#[cfg(test)]
mod tests {
    use specs::WorldExt;

    use super::*;
    use crate::app::world_builder::WorldBuilder;
    use crate::character::CharacterIntent;
    use crate::creature::{Brain, Perception, Roller, Swimmer};
    use crate::damage::Health;
    use crate::systems::LevelRestart;

    #[test]
    fn dependency_graph_is_valid() {
        // `DispatcherBuilder::build` panics on a dependency naming a system that
        // does not exist, which is otherwise only discovered by launching the
        // game. Cheap insurance whenever the graph is edited.
        let _ = build_dispatcher();
    }

    /// Every component a system reads must have storage in the world before
    /// anything is spawned, or the first entity carrying it panics on insert.
    ///
    /// `App` gets that by calling `Dispatcher::setup` before spawning the
    /// level; this asserts the same call covers the world `WorldBuilder`
    /// produces. Without it, a component reaching the world only through a
    /// system is a launch-time panic that no test sees — which is exactly how
    /// `Roller` shipped unregistered.
    #[test]
    fn dispatcher_setup_registers_every_system_component() {
        let mut world = WorldBuilder::new()
            .with_default_resources()
            .build()
            .unwrap();
        let mut dispatcher = build_dispatcher();

        dispatcher.setup(&mut world);

        // Spot-check the creature stack: these reach the world only via
        // `app::creatures`, so they are the ones most likely to be forgotten.
        world.write_storage::<Roller>();
        world.write_storage::<Swimmer>();
        world.write_storage::<Brain>();
        world.write_storage::<Perception>();
        world.write_storage::<Health>();
        world.write_storage::<CharacterIntent>();
    }

    /// The world must survive being built and set up twice over — a cheap
    /// guard against `setup` clobbering resources `WorldBuilder` inserted.
    #[test]
    fn setup_preserves_resources_inserted_by_the_world_builder() {
        let mut world = WorldBuilder::new()
            .with_default_resources()
            .build()
            .unwrap();
        world.write_resource::<LevelRestart>().requested = true;

        build_dispatcher().setup(&mut world);

        assert!(
            world.read_resource::<LevelRestart>().requested,
            "setup must fill gaps, not overwrite what init already configured"
        );
    }
}
