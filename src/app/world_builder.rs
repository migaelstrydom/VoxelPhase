use specs::{World, WorldExt};

use crate::aim::AimState;
use crate::animation::critter::CritterAnimator;
use crate::animation::fish::FishRig;
use crate::animation::stilts::StiltAnimator;
use crate::animation::swim::SwimRig;
use crate::animation::thistle::ThistleRig;
use crate::animation::{AnimationDebugConfig, CharacterAnimator};
use crate::burst::Burstable;
use crate::camera::{CameraConfig, FollowTarget};
use crate::character::grab::GrabConfig;
use crate::character::ledge::LedgeSensor;
use crate::character::{
    AttitudeControl, CharacterIntent, CharacterState, Dragged, Grounding, Immersion,
    LocomotionConfig, Throws,
};
use crate::cleave::BrittleSolid;
use crate::components::{
    CameraComponent, MaterialModulation, ModelInstance, Orientation, PosedModel, Position,
    ProceduralMesh, Renderable, RigidBodyComponent, Rotation, Velocity,
};
use crate::core::error::EngineResult;
use crate::creature::{
    AlertTelegraph, Brain, Collectable, Commitment, Flyer, Haul, KeepsOffEdges, Lobber,
    MeleeAttack, Perception, Roller, Shell, ShockRing, Slam, SnapTrap, Swimmer, Territory,
};
use crate::damage::{DamageConfig, DamageQueue, Dead, Health, LastVelocity, Ragdoll};
use crate::debug::{DebugConfig, DebugLines, DebugLog, DebugOverlays};
use crate::drive::{Actuator, BodyMotion, DriveIntent};
use crate::explosion::{AftermathQueue, Explosion};
use crate::fire::components::{FireSeat, Flammable, OnFire};
use crate::fire::systems::FireLight;
use crate::fire::{Burning, FireLook, Kindling};
use crate::fizzle::Fizzle;
use crate::foliage::Foliage;
use crate::footing::TerrainAnchored;
use crate::force_field::ForceFieldVisual;
use crate::fracture::{CompoundFracture, Debris, DebrisBudget, PieceSplits};
use crate::glass::BrittleSheet;
use crate::glass::GlassBubbles;
use crate::hanging::Hanging;
use crate::harm::Harm;
use crate::held::HeldTiles;
use crate::input::{GameplayActions, InputState};
use crate::light_shaft::LightShaft;
use crate::lighting::{ActiveLights, PointLight};
use crate::model::PartLooks;
use crate::objective::{Attendant, Brazier, Carried, Enclosed, Goal, Hover, LevelProgress};
use crate::particles::{ParticleConfig, ParticleEmitter, ParticlePool};
use crate::physics::PhysicsImpulseQueue;
use crate::plants::PlantPiece;
use crate::platform::{MovingPlatform, Turning};
use crate::player::{InputDriven, Player};
use crate::projectile::{Grenade, GrenadeBelt, GrenadeConfig, HeldGrenade, Lifetime, Projectile};
use crate::pump::{Plumbing, WaterPump};
use crate::rendering::material::MaterialManager;
use crate::rendering::renderer::Renderer;
use crate::resources::manager::ResourceManager;
use crate::resources::textures::TextureManager;
use crate::rubble::RubbleQueue;
use crate::sensing::{ContactCandidates, SensorSet};
use crate::sled::HoverSled;
use crate::stains::Stains;
use crate::systems::{FrameStart, LevelRestart, PhysicsResource};
use crate::terrain::TerrainWorld;
use crate::time::Time;
use crate::trampoline::Trampoline;
use crate::traversal::PlansTraversal;

/// Builds and configures the ECS World with all components and resources
pub struct WorldBuilder {
    world: World,
}

impl WorldBuilder {
    pub fn new() -> Self {
        let mut world = World::new();

        Self::register_components(&mut world);

        Self { world }
    }

    fn register_components(world: &mut World) {
        world.register::<Position>();
        world.register::<Velocity>();
        world.register::<Rotation>();
        world.register::<Orientation>();
        world.register::<ModelInstance>();
        world.register::<Burstable>();
        world.register::<ProceduralMesh>();
        world.register::<PosedModel>();
        world.register::<Renderable>();
        world.register::<CameraComponent>();
        world.register::<Player>();
        world.register::<InputDriven>();
        world.register::<PlansTraversal>();
        world.register::<LedgeSensor>();
        world.register::<CharacterIntent>();
        world.register::<CharacterState>();
        world.register::<Throws>();
        world.register::<GrenadeBelt>();
        world.register::<LocomotionConfig>();
        world.register::<Grounding>();
        world.register::<Immersion>();
        world.register::<AttitudeControl>();
        world.register::<Health>();
        world.register::<Dead>();
        world.register::<Ragdoll>();
        world.register::<Harm>();
        world.register::<LastVelocity>();
        world.register::<Brain>();
        world.register::<Perception>();
        world.register::<Roller>();
        world.register::<Swimmer>();
        world.register::<Flyer>();
        world.register::<Territory>();
        world.register::<Lobber>();
        world.register::<SnapTrap>();
        world.register::<MeleeAttack>();
        world.register::<Commitment>();
        world.register::<Slam>();
        world.register::<ShockRing>();
        world.register::<Haul>();
        world.register::<Dragged>();
        world.register::<KeepsOffEdges>();
        world.register::<Shell>();
        // Only ever registered by `AlertTelegraphSystem`'s setup before now,
        // which meant a world built without a dispatcher panicked the moment a
        // level with a creature in it was spawned.
        world.register::<AlertTelegraph>();
        world.register::<CharacterAnimator>();
        world.register::<CritterAnimator>();
        world.register::<StiltAnimator>();
        world.register::<FishRig>();
        world.register::<ThistleRig>();
        world.register::<SwimRig>();
        world.register::<Collectable>();
        world.register::<Hover>();
        world.register::<Enclosed>();
        world.register::<Carried>();
        world.register::<Attendant>();
        world.register::<Goal>();
        world.register::<Brazier>();
        world.register::<FollowTarget>();
        world.register::<SensorSet>();
        world.register::<ContactCandidates>();
        world.register::<RigidBodyComponent>();
        world.register::<Actuator>();
        world.register::<DriveIntent>();
        world.register::<BodyMotion>();
        world.register::<MovingPlatform>();
        world.register::<Turning>();
        world.register::<Trampoline>();
        world.register::<Foliage>();
        world.register::<PlantPiece>();
        world.register::<Grenade>();
        world.register::<HeldGrenade>();
        world.register::<Lifetime>();
        world.register::<Debris>();
        world.register::<Projectile>();
        world.register::<Explosion>();
        world.register::<Fizzle>();
        world.register::<ParticleEmitter>();
        world.register::<Flammable>();
        world.register::<Burning>();
        world.register::<FireLook>();
        world.register::<Kindling>();
        world.register::<OnFire>();
        world.register::<FireSeat>();
        world.register::<CompoundFracture>();
        world.register::<PartLooks>();
        world.register::<BrittleSheet>();
        world.register::<BrittleSolid>();
        world.register::<GlassBubbles>();
        world.register::<HeldTiles>();
        world.register::<TerrainAnchored>();
        world.register::<PointLight>();
        world.register::<MaterialModulation>();
        world.register::<FireLight>();
        world.register::<HoverSled>();
        world.register::<WaterPump>();
        world.register::<Plumbing>();
        world.register::<Hanging>();
        world.register::<ForceFieldVisual>();
        world.register::<LightShaft>();
    }

    pub fn with_renderer(mut self, renderer: Renderer) -> Self {
        self.world.insert(renderer);
        self
    }

    pub fn with_resource_manager(mut self, resource_manager: ResourceManager) -> Self {
        self.world.insert(resource_manager);
        self
    }

    pub fn with_texture_manager(mut self, texture_manager: TextureManager) -> Self {
        self.world.insert(texture_manager);
        self
    }

    pub fn with_material_manager(mut self, material_manager: MaterialManager) -> Self {
        self.world.insert(material_manager);
        self
    }

    pub fn with_terrain(mut self, terrain_manager: TerrainWorld) -> Self {
        self.world.insert(terrain_manager);
        self
    }

    pub fn with_default_resources(mut self) -> Self {
        self.world.insert(Time::new());
        self.world.insert(InputState::new());
        self.world.insert(GameplayActions::default());
        self.world.insert(GrabConfig::default());
        self.world.insert(CameraConfig::default());
        self.world.insert(DebugConfig::default());
        self.world.insert(AnimationDebugConfig::default());
        self.world.insert(DebugLines::default());
        self.world.insert(DebugLog::default());
        self.world.insert(DebugOverlays::default());
        self.world.insert(DamageConfig::default());
        self.world.insert(GrenadeConfig::default());
        self.world.insert(ParticleConfig::new());
        self.world.insert(ParticlePool::default());
        self.world.insert(Stains::default());
        self.world.insert(PhysicsResource::default());
        self.world.insert(FrameStart::default());
        self.world.insert(PhysicsImpulseQueue::default());
        self.world.insert(DebrisBudget::default());
        self.world.insert(LevelRestart::default());
        self.world.insert(PieceSplits::default());
        self.world.insert(AftermathQueue::default());
        self.world.insert(RubbleQueue::default());
        self.world.insert(ActiveLights::default());
        self.world.insert(DamageQueue::default());
        self.world.insert(LevelProgress::default());
        self.world.insert(AimState::default());
        self
    }

    pub fn build(self) -> EngineResult<World> {
        Ok(self.world)
    }
}

impl Default for WorldBuilder {
    fn default() -> Self {
        Self::new()
    }
}
