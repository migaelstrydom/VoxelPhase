//! Main renderer that orchestrates all rendering components.
//!
//! The Renderer is a thin orchestration layer that delegates to:
//! - `GraphicsPipeline` - immutable pipeline state
//! - `FrameOutput` - where finished frames go (a window, or an image)
//! - `FrameTargets` - what frames are drawn into
//! - `InFlightFrame` - per-frame mutable buffers, command buffer and fence,
//!   one per frame in flight
//! - `DescriptorManager` - descriptor set management
//!
//! The renderer holds its output behind the `FrameOutput` trait, so it has no
//! idea whether it is driving a window or filling an image for readback. That
//! is what lets the visual bench exercise the real pipeline and the real
//! shaders rather than a stand-in.

use std::sync::Arc;
use std::time::{Duration, Instant};

use ash::vk;
use nalgebra::{Matrix4, Vector2, Vector3};
use winit::window::Window;

use crate::core::command_buffer::ManagedCommandBuffer;
use crate::core::error::{EngineError, EngineResult};
use crate::core::vulkan_context::VulkanContext;
use crate::fire::renderer::{ActiveFire, FireRenderer};
use crate::fire::{Burning, TongueMesh};
use crate::lighting::ActiveLights;
use crate::model::{MeshPrimitive, Model};
use crate::particles::{Particle, ParticlePool, ParticleRenderer};
use crate::rendering::burn_buffer::{BurnBuffer, BurnSlot};
use crate::rendering::descriptors::DescriptorManager;
use crate::rendering::detail::{largest_scale, DetailSelector};
use crate::rendering::draw_request::{ModelDraw, Shading};
use crate::rendering::frame::{DrawInfo, LightUbo, SceneLighting, SceneUbo};
use crate::rendering::geometry_draw::{GeometryDraw, GeometryRecorder, SharedBindings};
use crate::rendering::in_flight::{FrameSlot, InFlightFrame, PerFrame};
use crate::rendering::material::{MaterialManager, SurfaceParams};
use crate::rendering::mesh_source::{MeshBindings, MeshBuffers};
use crate::rendering::overlay::{OverlayGeometry, OverlayRenderer};
use crate::rendering::pipeline::{BlendedOver, GraphicsPipeline, GraphicsPipelineConfig};
use crate::rendering::post::PostProcessRenderer;
use crate::rendering::profile::{GpuSpan, GpuTimer, RenderProfile, RenderStage};
use crate::rendering::reflection::{
    BoundingSphere, ProbeCaster, ProbeConfig, ProbeFrameStats, ProbeOwner, ProbeRenderer, Reach,
    Reflects,
};
use crate::rendering::resident::{MeshChunk, ResidentChunk, ResidentGeometry, ResidentPrimitive};
use crate::rendering::shadow::map::SHADOW_SAMPLED_LAYOUT;
use crate::rendering::shadow::{
    CasterBindings, ShadowMap, ShadowRenderer, ShadowVolume, ViewFrustum,
};
use crate::rendering::sky::SkyRenderer;
use crate::rendering::stain_buffer::StainBuffer;
use crate::rendering::surface_buffer::SurfaceBuffer;
use crate::rendering::surface_source::SurfaceSource;
use crate::rendering::target::frame_targets::DEPTH_FORMAT;
use crate::rendering::target::{
    AcquiredFrame, FrameOutput, FrameTargets, OffscreenOutput, Screenshot, SurfaceInfo,
    SwapchainOutput,
};
use crate::rendering::transparency::{BlendedDraw, BlendedShading, MeshBounds, TransparentQueue};
use crate::rendering::vertex::Vertex;
use crate::rendering::view_volume::ViewVolume;
use crate::rendering::viewport::set_full_viewport;
use crate::rendering::water::{
    Side, WaterDivide, WaterLayer, WaterRenderer, WaterScene, WaterView, NO_CLIP,
};
use crate::resources::textures::{TextureHandle, TextureManager};
use crate::stains::Stains;

/// Format of the offscreen scene target. Floating point so that emissive
/// surfaces can carry radiance above 1.0 into the post-processing resolve,
/// where tonemapping brings it back into the displayable range.
const SCENE_HDR_FORMAT: vk::Format = vk::Format::R16G16B16A16_SFLOAT;

/// Stages the geometry pipeline's single push-constant range covers.
///
/// One range spanning both stages, so every `cmd_push_constants` into this
/// layout must name both — Vulkan requires a push to cover every stage of every
/// range it overlaps, whichever stage actually reads the bytes.
pub const PUSH_CONSTANT_STAGES: vk::ShaderStageFlags = vk::ShaderStageFlags::from_raw(
    vk::ShaderStageFlags::VERTEX.as_raw() | vk::ShaderStageFlags::FRAGMENT.as_raw(),
);

/// How much wider than the camera's view an object may be and still count as
/// in view for a reflection probe, as a factor on the tangent of each
/// half-angle.
///
/// A probe is handed out the frame after it is asked for, so an object that
/// waited to be on screen would show the sky for its first frame there. The
/// margin asks a little early, as it approaches the edge of the view.
const PROBE_VIEW_MARGIN: f32 = 1.25;

/// How many pixels across an object must look to be given a reflection
/// probe. Smaller, it reflects the sky: its reflection would cover too few
/// pixels to show what surrounds it, and a probe for each far-off object
/// would share the faces refreshed each frame with the near ones that do.
const PROBE_MIN_PIXELS: f32 = 40.0;

/// Which of the frame's geometry passes a draw belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DrawPass {
    /// Depth-tested, depth-writing, no blending. Into the HDR scene target.
    Opaque,
    /// Alpha blended, no depth write, into the HDR scene target after every
    /// opaque draw. Held back and sorted rather than recorded where it is
    /// issued; see `rendering::transparency`.
    ///
    /// Not a pass a caller asks for — a draw lands here because its *material*
    /// lets light through, which is the only thing that can decide it. The
    /// alternative would let a spawnable declare ice and still be drawn opaque
    /// by a call site that forgot.
    SceneBlended,
    /// Alpha blended, no depth write. Into the composited output image, after
    /// tonemapping, where debug overlays and particles live.
    Overlay,
}

/// Whether a draw shows in the reflection probes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum InProbes {
    /// Not captured: debug geometry, which has no business in a reflection.
    Hidden,
    /// Captured by the probes whose reach its bounding sphere falls within.
    Bounded,
}

/// The share of its leaves a body must have left for them to cast a shadow.
const LEAVES_CAST: f32 = 0.45;

/// How a mesh draw participates in the frame beyond issuing its own triangles.
///
/// Grouped rather than passed as loose flags so that adding a pass does not
/// grow the signature of every draw entry point.
#[derive(Clone, Copy, Debug)]
struct DrawOptions {
    pass: DrawPass,
    /// Whether the debug backface wireframe is drawn over this mesh, when the
    /// renderer has that mode on.
    wireframe_overlay: bool,
    /// Whether the mesh is also recorded into the sun shadow pass.
    casts_shadow: bool,
    /// Whether it is also recorded into the reflection probes that see it.
    /// Only ever an opaque draw: a probe captures solid surroundings.
    in_probes: InProbes,
    /// The object the mesh belongs to, which its own probe leaves out.
    owner: Option<ProbeOwner>,
    /// How the draw is shaded if it lands in the blended pass.
    shading: BlendedShading,
}

impl DrawOptions {
    /// Ordinary solid geometry: terrain, props, characters.
    ///
    /// `casts_shadow` is what the *pass* asks for; a surface that lets too
    /// much light through overrides it, because a shadow map can only store
    /// a fully solid shadow. See `submit_draw`.
    const OPAQUE: Self = Self {
        pass: DrawPass::Opaque,
        wireframe_overlay: true,
        casts_shadow: true,
        in_probes: InProbes::Bounded,
        owner: None,
        shading: BlendedShading::Surface,
    };

    /// Debug overlay geometry, composited after tonemapping. Casts nothing:
    /// a shadow map stores one depth per texel and has no way to express
    /// partial occlusion, and a debug shape has no business in the scene's
    /// lighting anyway.
    const OVERLAY: Self = Self {
        pass: DrawPass::Overlay,
        wireframe_overlay: false,
        casts_shadow: false,
        in_probes: InProbes::Hidden,
        owner: None,
        shading: BlendedShading::Surface,
    };

    /// A force-field column: light in the blended pass, sorted with the
    /// glass and the particles. It casts nothing and no probe sees it, for
    /// the reasons the overlay casts nothing.
    const FORCE_FIELD: Self = Self {
        pass: DrawPass::SceneBlended,
        wireframe_overlay: false,
        casts_shadow: false,
        in_probes: InProbes::Hidden,
        owner: None,
        shading: BlendedShading::ForceField,
    };

    /// A body's flames: drawn as a force-field column is.
    const FLAME: Self = Self {
        shading: BlendedShading::Flame,
        ..Self::FORCE_FIELD
    };

    /// A shaft of light: drawn as a force-field column is.
    const LIGHT_SHAFT: Self = Self {
        shading: BlendedShading::LightShaft,
        ..Self::FORCE_FIELD
    };
}

/// The world-space direction the camera looks along, recovered from its view
/// matrix.
///
/// A right-handed view matrix's third row is the camera's backward axis, so
/// negating it gives forward. Taken from the matrix rather than plumbed through
/// separately, so the shadow pass cannot end up aimed at a different frame than
/// the one being drawn.
fn camera_forward(view: &Matrix4<f32>) -> Vector3<f32> {
    -Vector3::new(view[(2, 0)], view[(2, 1)], view[(2, 2)])
}

// The shadow pass also needs the *shape* of the view cone, which
// `ViewFrustum::from_projection` recovers from the projection matrix on the
// same principle as `camera_forward` above: taking both from the matrices the
// frame is drawn with means the shadow box cannot end up fitted to a different
// camera than the one being rendered. It lives beside the type it builds
// because that is where it is unit-tested against the matrix convention.

/// An opaque draw held back until the scene's draws are recorded, so that a
/// run of them shares one set of bindings.
#[derive(Clone, Copy, Debug)]
struct HeldDraw {
    /// The draw itself.
    geometry: GeometryDraw,
    /// Whether the debug backface wireframe goes over it.
    wireframe: bool,
    /// Whether it is a surface that burns or has burnt.
    burning: bool,
}

/// The camera a frame's sky is drawn for.
#[derive(Clone, Copy, Debug)]
struct SkyView {
    view: Matrix4<f32>,
    projection: Matrix4<f32>,
}

/// The main renderer that orchestrates frame rendering.
///
/// This is a thin layer that coordinates the pipeline, output, frame targets,
/// frame data and descriptor management to render frames.
pub struct Renderer {
    pub pipeline: GraphicsPipeline,
    /// Where finished frames go. Boxed rather than generic so that a caller
    /// choosing between a window and an offscreen image at runtime does not
    /// force the choice through every type that holds a renderer.
    pub output: Box<dyn FrameOutput>,
    pub targets: FrameTargets,
    /// What each frame in flight writes while it is recorded: buffers,
    /// surface table, command buffer, fence and GPU timer.
    frames: PerFrame<InFlightFrame>,
    /// The frame in flight being recorded.
    slot: FrameSlot,
    /// Models and terrain, kept on the GPU between frames and uploaded only
    /// when they change. Everything else is streamed into the frame's
    /// buffers each time it is drawn.
    resident: ResidentGeometry,
    /// A drawn model's resident primitives, copied out of `resident` so the
    /// draw can borrow the renderer; kept so the copy does not allocate.
    primitive_scratch: Vec<ResidentPrimitive>,
    /// The terrain's resident chunks, copied out the same way.
    terrain_scratch: Vec<ResidentChunk>,
    /// Frames begun so far; the number of the one being recorded.
    frames_begun: u64,
    pub descriptors: Arc<DescriptorManager>,
    pub vulkan_context: Arc<VulkanContext>,
    pub overlay: OverlayRenderer,
    pub particle_renderer: ParticleRenderer,
    pub sky_renderer: SkyRenderer,
    pub water_renderer: WaterRenderer,
    pub fire_renderer: FireRenderer,
    /// HDR resolve: tonemapping and bloom between the opaque and transparent passes.
    pub post_process: PostProcessRenderer,
    /// Sun shadow map, filled from the same draws the scene pass takes.
    pub shadow: ShadowRenderer,
    /// Reflection probes: small cube maps, captured from the same draws, of
    /// what surrounds the objects whose materials ask to reflect it.
    pub probes: ProbeRenderer,
    /// Active fire instances with their GPU resources. Keyed by entity index.
    pub active_fires: Vec<(specs::Entity, ActiveFire)>,
    /// Opaque scene draws, in the order they were issued, held back to be
    /// recorded together when the scene is drawn.
    opaque_draws: Vec<HeldDraw>,
    /// Blended scene draws held back for the sorted flush once the opaque
    /// ones are down.
    transparent_queue: TransparentQueue,
    /// This frame's water surfaces, which the flush divides blended draws
    /// and particles by. Empty until the water is submitted.
    water_divide: WaterDivide,
    /// The view this frame's sky is drawn for, held back with the rest of the
    /// scene. `None` until the sky is submitted.
    sky_view: Option<SkyView>,
    /// Where the camera is this frame, as `update_scene` was told. Held
    /// because sorting blended draws needs it and a draw call has no reason
    /// to be handed it again.
    camera_pos: Vector3<f32>,
    /// Chooses each model's level of detail from the camera `update_scene`
    /// was last told of; until then, every model is drawn at its finest.
    detail: Option<DetailSelector>,
    /// What the camera can see this frame, a little widened. Only objects in
    /// it ask for a reflection probe.
    probe_view: ViewVolume,
    /// What the camera can see this frame: terrain chunks outside it are
    /// left out of the scene pass.
    camera_view: ViewVolume,
    /// Scene lighting environment uploaded to the scene UBO each frame.
    lighting: SceneLighting,
    /// When true, backfaces are rendered in wireframe with `wireframe_color`.
    pub debug_wireframe_backfaces: bool,
    /// The solid color used for wireframe backface rendering (RGBA, 0-1).
    pub wireframe_color: [f32; 4],
    /// The output image this frame is being rendered into, between
    /// `begin_frame` and `end_frame`.
    current_frame: Option<AcquiredFrame>,
    /// The profile of the frame being recorded: stage times and counts so
    /// far.
    recording: RenderProfile,
    /// The last frame to finish on the GPU, complete with its GPU times.
    last_profile: RenderProfile,
    /// How long the CPU waited, on the GPU and for vsync, while it handled
    /// the frame most recently ended.
    last_frame_waits: Duration,
    /// The next finished frame as a picture, when asked for.
    pub screenshot: Screenshot,
    /// The window's size in pixels, for an output whose surface leaves its
    /// size to the swapchain.
    window_size: vk::Extent2D,
    /// The output no longer matches its surface — the window was resized, or
    /// an acquire or present said so — and it and everything sized to it are
    /// rebuilt before the next frame.
    output_stale: bool,
}

impl Renderer {
    /// Create a renderer that presents to a window.
    pub fn for_window(
        vulkan_context: Arc<VulkanContext>,
        window: &Window,
        window_width: u32,
        window_height: u32,
    ) -> EngineResult<Self> {
        let surface_info = SurfaceInfo::new(&vulkan_context, window)?;
        let output =
            SwapchainOutput::new(&vulkan_context, surface_info, window_width, window_height)?;

        Self::new(vulkan_context, Box::new(output))
    }

    /// Create a renderer that draws into an engine-owned image, for readback.
    ///
    /// The returned renderer is identical to the windowed one in every respect
    /// that affects pixels — same pipeline, same shaders, same post chain — so
    /// what it produces can be trusted as what the game would show.
    pub fn offscreen(
        vulkan_context: Arc<VulkanContext>,
        width: u32,
        height: u32,
    ) -> EngineResult<Self> {
        let output = OffscreenOutput::new(Arc::clone(&vulkan_context), width, height)?;
        Self::new(vulkan_context, Box::new(output))
    }

    /// Create a renderer over an already-built output.
    pub fn new(
        vulkan_context: Arc<VulkanContext>,
        output: Box<dyn FrameOutput>,
    ) -> EngineResult<Self> {
        let extent = output.extent();

        // The shadow map comes before the pipeline, which needs its comparison
        // sampler to build the scene descriptor set layout around.
        let shadow_volume = ShadowVolume::default();
        let shadow_map = ShadowMap::new(&vulkan_context, shadow_volume.resolution)?;

        // The pipeline comes next: its render passes are what the framebuffers
        // in `FrameTargets` are built against.
        let pipeline_config = GraphicsPipelineConfig {
            scene_color_format: SCENE_HDR_FORMAT,
            swapchain_format: output.format(),
            depth_format: DEPTH_FORMAT,
            extent,
            shadow_sampler: shadow_map.sampler,
        };

        let pipeline = GraphicsPipeline::new(Arc::clone(&vulkan_context.device), &pipeline_config)?;

        let targets = FrameTargets::new(
            &vulkan_context,
            output.as_ref(),
            pipeline.scene_renderpass,
            pipeline.blended_renderpass,
            pipeline.transparent_renderpass,
            SCENE_HDR_FORMAT,
        )?;

        // Post-processing resolves the HDR scene target onto the output image.
        let post_process = PostProcessRenderer::new(
            &vulkan_context,
            targets.color_target.view.handle(),
            output.image_views(),
            extent,
            output.format(),
            output.final_layout(),
        )?;

        // The shadow pass shares the geometry pipeline's layout, so it can
        // replay the same draw calls with the same push constants.
        let shadow =
            ShadowRenderer::new(&vulkan_context, shadow_map, pipeline.layout, shadow_volume)?;

        // Probes replay the same draws again, through a layout that repeats
        // the scene's descriptor sets.
        let probes = ProbeRenderer::new(
            &vulkan_context,
            ProbeConfig::default(),
            pipeline.scene_ubo_descriptor_set_layout,
            pipeline.sampler_descriptor_set_layout,
        )?;

        // Buffers, surface table, command buffer and fence for each frame in
        // flight.
        let frames = PerFrame::try_new(|_| InFlightFrame::new(&vulkan_context))?;
        let resident = ResidentGeometry::new(Arc::clone(&vulkan_context.device));

        // Create descriptor manager
        let descriptors = Arc::new(DescriptorManager::new(
            Arc::clone(&vulkan_context.device),
            pipeline.scene_ubo_descriptor_set_layout,
            pipeline.sampler_descriptor_set_layout,
            100, // initial texture descriptor capacity
        )?);

        // Point each frame's scene set at that frame's own buffers.
        for slot in FrameSlot::all() {
            let frame = &frames[slot];
            descriptors.update_scene_ubo(
                slot,
                &frame.data.scene_ubo_buffer,
                std::mem::size_of::<SceneUbo>() as vk::DeviceSize,
            );
            descriptors.update_light_ubo(
                slot,
                &frame.data.light_ubo_buffer,
                std::mem::size_of::<LightUbo>() as vk::DeviceSize,
            );
            descriptors.update_surface_table(slot, frame.surfaces.buffer(), SurfaceBuffer::SIZE);
            descriptors.update_stain_table(slot, frame.stains.buffer(), StainBuffer::SIZE);
            descriptors.update_burn_table(slot, frame.burns.buffer(), BurnBuffer::SIZE);
        }
        descriptors.update_shadow_map(shadow.map().view.handle(), SHADOW_SAMPLED_LAYOUT);
        descriptors.update_reflection_probes(probes.atlas().view.handle(), probes.atlas().sampler);

        // Create overlay renderer for debug text (transparent pass)
        let overlay = OverlayRenderer::new(
            Arc::clone(&vulkan_context),
            pipeline.transparent_renderpass,
            extent.width,
            extent.height,
        )?;

        // Create particle renderer (scene pass, interleaved with blended geometry)
        let particle_renderer = ParticleRenderer::new(Arc::clone(&vulkan_context), &pipeline)?;

        // Create sky renderer (scene pass)
        let sky_renderer =
            SkyRenderer::new(Arc::clone(&vulkan_context), pipeline.scene_renderpass)?;

        // Create water renderer (scene pass, samples the refraction target)
        let water_renderer = WaterRenderer::new(
            Arc::clone(&vulkan_context),
            pipeline.scene_renderpass,
            &targets.refraction,
        )?;

        // Create fire renderer with shared sim pool
        let fire_renderer = FireRenderer::new(
            Arc::clone(&vulkan_context.device),
            pipeline.transparent_renderpass,
            targets.depth_buffer.view.handle(),
        )?;

        Ok(Self {
            pipeline,
            output,
            targets,
            frames,
            slot: FrameSlot::default(),
            resident,
            primitive_scratch: Vec::new(),
            terrain_scratch: Vec::new(),
            frames_begun: 0,
            descriptors,
            vulkan_context,
            overlay,
            particle_renderer,
            sky_renderer,
            water_renderer,
            fire_renderer,
            post_process,
            shadow,
            probes,
            active_fires: Vec::new(),
            opaque_draws: Vec::new(),
            transparent_queue: TransparentQueue::new(),
            water_divide: WaterDivide::none(),
            sky_view: None,
            camera_pos: Vector3::zeros(),
            detail: None,
            probe_view: ViewVolume::EVERYTHING,
            camera_view: ViewVolume::EVERYTHING,
            lighting: SceneLighting::default(),
            debug_wireframe_backfaces: false,
            wireframe_color: [0.0, 0.0, 0.0, 1.0],
            current_frame: None,
            recording: RenderProfile::default(),
            last_profile: RenderProfile::default(),
            last_frame_waits: Duration::ZERO,
            screenshot: Screenshot::default(),
            window_size: extent,
            output_stale: false,
        })
    }

    /// The window is now `width` × `height` pixels: rebuild the output and
    /// everything sized to it before the next frame.
    pub fn request_resize(&mut self, width: u32, height: u32) {
        self.window_size = vk::Extent2D { width, height };
        self.output_stale = true;
    }

    /// Rebuild the output, and everything sized to it, if it has gone stale.
    /// Returns whether there is an output to draw into: there is none while
    /// the window has no area, minimised, and the rebuild waits for it.
    ///
    /// Waits for the device to go idle, which a resize can afford: it frees
    /// every image the frames in flight might still be using.
    pub fn refresh_output(&mut self) -> EngineResult<bool> {
        if self.window_size.width == 0 || self.window_size.height == 0 {
            return Ok(false);
        }
        if !self.output_stale {
            return Ok(true);
        }

        unsafe {
            self.vulkan_context
                .device()
                .device_wait_idle()
                .map_err(|e| EngineError::Swapchain(format!("wait idle for resize: {e:?}")))?;
        }
        self.output
            .resize(self.window_size.width, self.window_size.height)?;
        let extent = self.output.extent();
        if extent.width == 0 || extent.height == 0 {
            return Ok(false);
        }

        self.targets = FrameTargets::new(
            &self.vulkan_context,
            self.output.as_ref(),
            self.pipeline.scene_renderpass,
            self.pipeline.blended_renderpass,
            self.pipeline.transparent_renderpass,
            SCENE_HDR_FORMAT,
        )?;
        let post = self.post_process.config;
        self.post_process = PostProcessRenderer::new(
            &self.vulkan_context,
            self.targets.color_target.view.handle(),
            self.output.image_views(),
            extent,
            self.output.format(),
            self.output.final_layout(),
        )?;
        self.post_process.config = post;
        self.overlay.set_screen_size(extent.width, extent.height);
        self.water_renderer
            .point_refraction(&self.targets.refraction);
        self.fire_renderer
            .point_depth(self.targets.depth_buffer.view.handle());
        self.output_stale = false;
        log::info!("Output rebuilt at {}x{}", extent.width, extent.height);
        Ok(true)
    }

    /// The extent every pass renders at.
    pub fn extent(&self) -> vk::Extent2D {
        self.targets.extent
    }

    /// Get the descriptor manager (for creating texture managers)
    pub fn descriptor_manager(&self) -> Arc<DescriptorManager> {
        Arc::clone(&self.descriptors)
    }

    /// Begin a new frame: wait for the frame that last used this slot, acquire
    /// an output image, start the command buffer. The scene is then submitted
    /// in any order, and drawn by [`Self::begin_transparent_pass`].
    ///
    /// The wait is for the frame before last, not the last one: that one may
    /// still be drawing while this one is recorded.
    pub fn begin_frame(&mut self) -> EngineResult<(vk::CommandBuffer, u32)> {
        if !self.refresh_output()? {
            return Err(EngineError::SwapchainOutOfDate);
        }
        self.slot = self.slot.next();
        self.frames_begun += 1;
        let slot = self.slot;

        // The fence is *not* reset here — `end_frame` resets it immediately
        // before the submit that re-signals it, so a frame abandoned in
        // between leaves it signalled rather than stranding every later frame
        // on a signal that never arrives.
        let fence_wait = Instant::now();
        let finished = self.frames[slot].wait()?;
        let fence_wait = fence_wait.elapsed();

        // The frame this slot last carried is now finished on both sides, so
        // its profile is complete.
        if let Some(finished) = finished {
            self.last_profile = finished;
        }
        self.recording = RenderProfile::for_frame(self.frames_begun);
        self.recording.record(RenderStage::FenceWait, fence_wait);

        // Now that the GPU is done with this slot, its buffers can be rewound
        // and whatever was retired while it was in flight freed.
        self.descriptors.begin_frame();
        self.frames[slot].rewind();
        self.resident.begin_frame(self.frames_begun);
        // Must be rewound with the buffers it indexes into: a held-over entry
        // would point at geometry that is about to be overwritten.
        self.transparent_queue.begin_frame();
        self.opaque_draws.clear();
        self.particle_renderer.begin_frame(slot);
        self.overlay.begin_frame(slot);
        self.water_renderer.begin_frame(slot);
        self.water_divide = WaterDivide::none();
        self.sky_view = None;

        // Everything fallible that costs nothing to redo goes first, so the
        // acquire is the last step that can fail. An acquired swapchain image
        // has to be handed back by a present; if a later step in here failed we
        // would be holding one with no way to return it, and after a few frames
        // the acquire would block on an exhausted pool.
        //
        // A frame given up between here and its submit leaves its command
        // buffers recording, and beginning one that is still recording is
        // invalid: every way out of that stretch resets them
        // (`abandon_recording`).

        // The shadow pass records into its own command buffer, filled by the
        // same draw calls that fill the geometry one. Opening it here means a
        // caller cannot forget to.
        let begun = self.begin_recording(slot);
        if let Err(e) = begun {
            self.abandon_recording();
            return Err(e);
        }

        let acquire = Instant::now();
        let acquired = match self.output.acquire(&self.frames[slot].sync) {
            Ok(acquired) => acquired,
            Err(e) => {
                if matches!(e, EngineError::SwapchainOutOfDate) {
                    self.output_stale = true;
                }
                self.abandon_recording();
                return Err(e);
            }
        };
        self.recording
            .record(RenderStage::Acquire, acquire.elapsed());
        let image_index = acquired.index;
        self.current_frame = Some(acquired);

        let cb = self.frames[slot].command_buffer.raw();
        self.timer().begin(cb, GpuSpan::FireSim);

        Ok((cb, image_index))
    }

    /// Open the slot's command buffers: the shadow and probe passes' and the
    /// geometry pass's.
    fn begin_recording(&mut self, slot: FrameSlot) -> EngineResult<()> {
        let frame = &self.frames[slot];
        self.shadow.begin_frame(slot, &frame.timer)?;
        self.probes.begin_frame(slot, &frame.timer)?;
        frame
            .command_buffer
            .begin(vk::CommandBufferUsageFlags::ONE_TIME_SUBMIT)
    }

    /// Return the current slot's command buffers to their initial state, for
    /// a frame given up before its submit: whatever was recorded is dropped,
    /// and the next frame on this slot can begin them again. None of them is
    /// pending: the slot's fence was waited on before they were begun.
    fn abandon_recording(&self) {
        let release = vk::CommandBufferResetFlags::empty();
        for buffer in [
            self.shadow.command_buffer(),
            self.probes.command_buffer(),
            &self.frames[self.slot].command_buffer,
        ] {
            if let Err(e) = buffer.reset(release) {
                log::error!("Failed to reset an abandoned command buffer: {e}");
            }
        }
    }

    /// The frame in flight being recorded.
    fn frame(&self) -> &InFlightFrame {
        &self.frames[self.slot]
    }

    fn frame_mut(&mut self) -> &mut InFlightFrame {
        &mut self.frames[self.slot]
    }

    /// The GPU timer of the frame being recorded.
    fn timer(&self) -> &GpuTimer {
        &self.frame().timer
    }

    /// Update per-frame scene data (camera and lighting).
    /// Call this once at the start of each frame, before any draw calls.
    ///
    /// The sun direction is taken from the sky renderer so that shaded geometry
    /// and the visible sun disc always agree.
    ///
    /// Also aims the shadow pass, which needs the same camera and sun. Doing it
    /// here rather than in `begin_frame` costs nothing — the light matrix is
    /// uniform data, and casters are transformed by it at draw time, not when
    /// they were recorded.
    pub fn update_scene(
        &mut self,
        view: &Matrix4<f32>,
        proj: &Matrix4<f32>,
        camera_pos: &Vector3<f32>,
    ) -> EngineResult<()> {
        self.camera_pos = *camera_pos;
        self.probe_view = ViewVolume::new(view, proj, PROBE_VIEW_MARGIN);
        self.camera_view = ViewVolume::new(view, proj, 1.0);
        self.detail = Some(DetailSelector::new(
            proj,
            *camera_pos,
            self.targets.extent.height,
        ));

        let sun_direction = self.sky_renderer.sun_direction();
        let lighting = SceneLighting {
            sun_direction,
            ..self.lighting
        };

        self.shadow.aim(
            &ViewFrustum::from_projection(proj),
            camera_pos,
            &camera_forward(view),
            &sun_direction,
        );

        let shadow = self.shadow.uniforms();
        self.frame_mut()
            .data
            .update_scene_ubo(view, proj, camera_pos, &lighting, &shadow)
    }

    /// Upload the frame's point light set.
    ///
    /// Call once per frame alongside `update_scene`. The buffer is already
    /// bound to set 0, binding 1; this only refreshes its contents.
    pub fn update_lights(&mut self, active: &ActiveLights) -> EngineResult<()> {
        self.frame_mut().data.update_light_ubo(active)
    }

    /// Upload the stains on the ground. Call once per frame after
    /// `begin_frame`, alongside `update_lights`; a frame that does not call
    /// it draws none.
    pub fn update_stains(&mut self, stains: &Stains) {
        self.frame_mut().stains.write(stains);
    }

    /// Light the scene: the sun (which the sky draws where the lighting says
    /// it stands), the fill and the haze.
    pub fn set_lighting(&mut self, lighting: SceneLighting) {
        self.sky_renderer.set_sun_direction(lighting.sun_direction);
        self.sky_renderer
            .set_air(lighting.aerial_visibility_uniform(), lighting.cloud_floor);
        self.lighting = lighting;
    }

    /// Update sky renderer with delta time for cloud animation.
    pub fn update_sky(&mut self, delta_time: f32) {
        self.sky_renderer.update(delta_time);
    }

    /// Hand the frame's sky to the renderer, to be drawn behind everything
    /// else in the scene. A frame without one shows the clear colour.
    pub fn submit_sky(&mut self, view: &Matrix4<f32>, projection: &Matrix4<f32>) {
        self.sky_view = Some(SkyView {
            view: *view,
            projection: *projection,
        });
    }

    /// Draw a complete model with per-part transforms applied.
    ///
    /// The model's meshes are resident: uploaded the first time this `Arc`
    /// is drawn, and drawn from the GPU's copy every time after, until the
    /// last `Arc` to it is dropped. A model that changes shape — a compound
    /// losing a piece — is a new `Arc`, and so a new upload.
    ///
    /// Only a model in view, or nearly, asks for the reflection probe its
    /// `owner` may hold: an object off screen has no reflection to show.
    pub fn draw_model(
        &mut self,
        cb: vk::CommandBuffer,
        draw: &ModelDraw,
        material_manager: &MaterialManager,
        texture_manager: &TextureManager,
    ) -> EngineResult<()> {
        let level = self.level_to_draw(draw.model, draw.world_transform)?;
        let mut primitives = std::mem::take(&mut self.primitive_scratch);
        primitives.clear();
        primitives.extend_from_slice(self.resident.model(level)?);
        let drawn = self.draw_model_primitives(
            cb,
            level,
            &primitives,
            draw,
            material_manager,
            texture_manager,
        );
        self.primitive_scratch = primitives;
        drawn
    }

    /// Which of `model`'s levels of detail to draw at `world_transform`:
    /// the finest, unless it has coarser levels and the scene's camera is
    /// far enough away for one to stand in for it.
    ///
    /// How near the model comes is judged by its coarsest level's bounds,
    /// so that a model only ever seen from far away never uploads its
    /// finest. The coarsest strays from the finest by no more than its
    /// deviation, which is too little to matter to the choice.
    fn level_to_draw<'m>(
        &mut self,
        model: &'m Arc<Model>,
        world_transform: &Matrix4<f32>,
    ) -> EngineResult<&'m Arc<Model>> {
        let (Some(selector), Some(coarsest)) = (self.detail, model.coarser().last()) else {
            return Ok(model);
        };
        let primitives = self.resident.model(&coarsest.model)?;
        let placements = coarsest.model.parts().iter().flat_map(|part| {
            let placed = world_transform * part.local_transform.to_matrix();
            part.primitives.iter().map(move |_| placed)
        });
        let distance = placements
            .zip(primitives)
            .map(|(placed, primitive)| {
                let sphere = BoundingSphere::around(&primitive.bounds, &placed);
                selector.distance_to(&sphere.centre, sphere.radius)
            })
            .fold(f32::INFINITY, f32::min);
        let chosen = selector.choose(model, distance, largest_scale(world_transform));
        if !Arc::ptr_eq(chosen, model) {
            self.recording.counters.coarser_models += 1;
        }
        Ok(chosen)
    }

    /// The body of [`Self::draw_model`]: `draw` at its level of detail
    /// `model`, over that level's resident `primitives`.
    fn draw_model_primitives(
        &mut self,
        cb: vk::CommandBuffer,
        model: &Model,
        primitives: &[ResidentPrimitive],
        draw: &ModelDraw,
        material_manager: &MaterialManager,
        texture_manager: &TextureManager,
    ) -> EngineResult<()> {
        let ModelDraw {
            world_transform,
            part_transforms,
            modulation,
            owner,
            ..
        } = *draw;
        let mut resident = primitives.iter().copied();

        let reflects_surroundings =
            model
                .parts()
                .iter()
                .flat_map(|part| &part.primitives)
                .any(|primitive| {
                    material_manager.get(primitive.material).reflects == Reflects::Surroundings
                });
        let probe = match owner {
            Some(owner)
                if reflects_surroundings
                    && self.wants_probe(model, primitives, world_transform) =>
            {
                let centre = world_transform.fixed_view::<3, 1>(0, 3).into_owned();
                self.probes.request(owner, centre, &self.camera_pos)
            }
            _ => None,
        };
        let options = DrawOptions {
            owner,
            ..DrawOptions::OPAQUE
        };

        for (part_idx, part) in model.parts().iter().enumerate() {
            // Get the animated/modified transform for this part
            let part_transform = if part_idx < part_transforms.len() {
                part.local_transform.compose(&part_transforms[part_idx])
            } else {
                part.local_transform.clone()
            };

            let part_matrix = part_transform.to_matrix();
            let final_transform = world_transform * part_matrix;

            // Draw each primitive in this part
            for primitive in &part.primitives {
                let Some(uploaded) = resident.next() else {
                    break;
                };
                if uploaded.mesh.is_empty() {
                    continue;
                }
                let texture = material_manager.get_effective_texture(primitive.material);
                let mut surface = material_manager
                    .get_surface_params(primitive.material)
                    .modulated(modulation);
                let mut options = options;
                if surface.source.contains(SurfaceSource::FOLIAGE) {
                    if modulation.leaves <= 0.0 {
                        continue;
                    }
                    // The shadow map draws leaves whole: once most are burnt
                    // away, no shadow is nearer the truth.
                    options.casts_shadow &= modulation.leaves > LEAVES_CAST;
                }
                if surface.reflects == Reflects::Surroundings {
                    surface = surface.with_probe(probe);
                }

                self.submit_draw(
                    cb,
                    uploaded.mesh.draw_info(),
                    || uploaded.bounds,
                    &final_transform,
                    Shading::of(texture, surface, texture_manager)?,
                    options,
                )?;
            }
        }

        Ok(())
    }

    /// Draw every primitive of `model` with one `texture` and `surface`, in
    /// place of the materials its primitives name. Resident like
    /// [`Self::draw_model`]: uploaded the first time this `Arc` is drawn,
    /// and drawn at the level of detail it would choose.
    ///
    /// For a mesh shaded as something the material library does not hold,
    /// such as a piece of terrain, whose texture the terrain owns.
    pub fn draw_model_as(
        &mut self,
        cb: vk::CommandBuffer,
        model: &Arc<Model>,
        world_transform: &Matrix4<f32>,
        texture: &TextureHandle,
        surface: SurfaceParams,
        texture_manager: &TextureManager,
    ) -> EngineResult<()> {
        let model = self.level_to_draw(model, world_transform)?;
        let shading = Shading::of(texture, surface, texture_manager)?;
        let mut primitives = std::mem::take(&mut self.primitive_scratch);
        primitives.clear();
        primitives.extend_from_slice(self.resident.model(model)?);
        let mut drawn = Ok(());
        let mut resident = primitives.iter().copied();
        'parts: for part in model.parts() {
            let transform = world_transform * part.local_transform.to_matrix();
            for _ in &part.primitives {
                let Some(uploaded) = resident.next() else {
                    break 'parts;
                };
                if uploaded.mesh.is_empty() {
                    continue;
                }
                drawn = self.submit_draw(
                    cb,
                    uploaded.mesh.draw_info(),
                    || uploaded.bounds,
                    &transform,
                    shading,
                    DrawOptions::OPAQUE,
                );
                if drawn.is_err() {
                    break 'parts;
                }
            }
        }
        self.primitive_scratch = primitives;
        drawn
    }

    /// Whether `model`, drawn at `world_transform`, is to be given a
    /// reflection probe: whether any of its primitives is in the widened
    /// view that decides who asks for one, and looks at least
    /// [`PROBE_MIN_PIXELS`] across.
    ///
    /// Each part is placed by its resting transform; the per-frame part
    /// transforms `draw_model` takes are animation's, and nudge a part far
    /// less than the view's margin.
    fn wants_probe(
        &self,
        model: &Model,
        primitives: &[ResidentPrimitive],
        world_transform: &Matrix4<f32>,
    ) -> bool {
        let placements = model.parts().iter().flat_map(|part| {
            let placed = world_transform * part.local_transform.to_matrix();
            part.primitives.iter().map(move |_| placed)
        });
        placements.zip(primitives).any(|(placed, primitive)| {
            let sphere = BoundingSphere::around(&primitive.bounds, &placed);
            let large_enough = self.detail.is_none_or(|detail| {
                detail.pixels_across(&sphere.centre, sphere.radius) >= PROBE_MIN_PIXELS
            });
            large_enough && self.probe_view.contains(&sphere)
        })
    }

    /// Draw the level's terrain, kept on the GPU chunk by chunk.
    ///
    /// The chunks are brought up to `version` first: `chunks` lists them,
    /// and is only called when the version is not the one already held, so
    /// a quiet frame walks nothing. Each chunk is then its own opaque draw,
    /// all of them sharing one row of the surface table, and each pass
    /// decides about each chunk for itself: the scene draws those the
    /// camera can see, while one out of view still casts its shadow into
    /// view and still shows in the probes.
    pub fn draw_terrain<'a, I>(
        &mut self,
        version: u64,
        chunks: impl FnOnce() -> I,
        texture: &TextureHandle,
        surface: SurfaceParams,
        texture_manager: &TextureManager,
    ) -> EngineResult<()>
    where
        I: IntoIterator<Item = MeshChunk<'a>>,
    {
        self.resident.sync_terrain(version, chunks)?;
        let mut held = std::mem::take(&mut self.terrain_scratch);
        held.clear();
        held.extend_from_slice(self.resident.terrain_chunks());
        if held.is_empty() {
            self.terrain_scratch = held;
            return Ok(());
        }

        let surface_index = self.frame_mut().surfaces.push(surface.to_gpu());
        let texture_set = Shading::of(texture, surface, texture_manager)?.texture_set;
        let casts_shadow = surface.transparency.casts_shadow() && self.shadow.enabled;
        for chunk in &held {
            let geometry = GeometryDraw {
                model: Matrix4::identity(),
                draw: chunk.mesh.draw_info(),
                surface_index,
                texture_set,
            };
            if casts_shadow
                && self
                    .shadow
                    .add_caster(&geometry.model, &geometry.draw, Some(&chunk.bounds))
            {
                self.recording.counters.shadow_casters += 1;
            }
            self.offer_to_probes(geometry, None, || Some((chunk.sphere, Reach::Ground)));
            if self.camera_view.contains_box(&chunk.bounds) {
                self.recording.counters.triangles += (geometry.draw.index_count / 3) as u64;
                self.hold_opaque(geometry, self.debug_wireframe_backfaces, false);
            }
        }
        self.terrain_scratch = held;
        Ok(())
    }

    /// Let the terrain's chunks go: the level has no terrain.
    pub fn forget_terrain(&mut self) {
        self.resident.forget_terrain();
    }

    /// Draw a primitive rebuilt this frame, shaded by its own material: what
    /// `draw_model` does for a resident model's primitive, for one whose
    /// vertices are uploaded afresh. Returns whether anything shows it: one
    /// out of sight of the camera, the shadow map and the probes is not
    /// uploaded.
    pub fn draw_procedural_primitive(
        &mut self,
        cb: vk::CommandBuffer,
        primitive: &MeshPrimitive,
        world_transform: &Matrix4<f32>,
        material_manager: &MaterialManager,
        texture_manager: &TextureManager,
    ) -> EngineResult<bool> {
        if primitive.vertices.is_empty() {
            return Ok(false);
        }
        let bounds = MeshBounds::of(&primitive.vertices);
        if !self.shows(&BoundingSphere::around(&bounds, world_transform)) {
            return Ok(false);
        }
        let texture = material_manager.get_effective_texture(primitive.material);
        let surface = material_manager.get_surface_params(primitive.material);
        self.draw_streamed(
            cb,
            &primitive.vertices,
            &primitive.indices,
            || bounds,
            world_transform,
            Shading::of(texture, surface, texture_manager)?,
            DrawOptions::OPAQUE,
        )?;
        Ok(true)
    }

    /// Whether a solid object within `sphere` might show anywhere this frame:
    /// to the camera, in the shadow map or in a reflection.
    fn shows(&self, sphere: &BoundingSphere) -> bool {
        self.camera_view.contains(sphere)
            || self.shadow.takes(&sphere.bounding_box())
            || self.probes.reach_object(sphere)
    }

    /// Draw a procedural mesh (like a skeleton character or terrain chunk) using vertex colours.
    /// Uses a default white texture so vertex colours show through.
    pub fn draw_procedural_mesh(
        &mut self,
        cb: vk::CommandBuffer,
        vertices: &[Vertex],
        indices: &[u32],
        world_transform: &Matrix4<f32>,
        material_manager: &MaterialManager,
        texture_manager: &TextureManager,
    ) -> EngineResult<()> {
        if vertices.is_empty() || indices.is_empty() {
            return Ok(());
        }

        let white_texture = material_manager.fallback_texture();
        self.draw_mesh_internal(
            cb,
            vertices,
            indices,
            world_transform,
            Shading::of(white_texture, SurfaceParams::MATTE, texture_manager)?,
            DrawOptions::OPAQUE,
        )
    }

    /// Draw a procedural mesh using the transparent (alpha-blended) pipeline.
    /// No wireframe overlay is applied.
    pub fn draw_procedural_mesh_transparent(
        &mut self,
        cb: vk::CommandBuffer,
        vertices: &[Vertex],
        indices: &[u32],
        world_transform: &Matrix4<f32>,
        material_manager: &MaterialManager,
        texture_manager: &TextureManager,
    ) -> EngineResult<()> {
        if vertices.is_empty() || indices.is_empty() {
            return Ok(());
        }

        let white_texture = material_manager.fallback_texture();
        self.draw_mesh_internal(
            cb,
            vertices,
            indices,
            world_transform,
            Shading::of(white_texture, SurfaceParams::MATTE, texture_manager)?,
            DrawOptions::OVERLAY,
        )
    }

    /// Draw a force-field column, built this frame in world space by
    /// `force_field::column`, as light in the sorted blended pass.
    ///
    /// The column's shader reads nothing but its vertices and the scene, but
    /// every geometry draw binds a texture set, so it is given the fallback.
    pub fn draw_force_field(
        &mut self,
        cb: vk::CommandBuffer,
        vertices: &[Vertex],
        indices: &[u32],
        material_manager: &MaterialManager,
        texture_manager: &TextureManager,
    ) -> EngineResult<()> {
        self.draw_mesh_internal(
            cb,
            vertices,
            indices,
            &Matrix4::identity(),
            Shading::of(
                material_manager.fallback_texture(),
                SurfaceParams::MATTE,
                texture_manager,
            )?,
            DrawOptions::FORCE_FIELD,
        )
    }

    /// Draw the flames of one burning body, built this frame by
    /// `fire::tongues`, as light in the sorted blended pass.
    pub fn draw_flames(
        &mut self,
        cb: vk::CommandBuffer,
        flames: &TongueMesh,
        material_manager: &MaterialManager,
        texture_manager: &TextureManager,
    ) -> EngineResult<()> {
        self.draw_mesh_internal(
            cb,
            &flames.vertices,
            &flames.indices,
            &Matrix4::new_translation(&flames.origin),
            Shading::of(
                material_manager.fallback_texture(),
                SurfaceParams::MATTE,
                texture_manager,
            )?,
            DrawOptions::FLAME,
        )
    }

    /// Hand over how a body standing at `body_to_world` is charred, for its
    /// draws this frame to name in their `SurfaceModulation`. `None` for a
    /// fire that chars nothing, and once the frame has all it can hold.
    pub fn push_burn_map(
        &mut self,
        fire: &Burning,
        body_to_world: &Matrix4<f32>,
    ) -> Option<BurnSlot> {
        let (map, cells) = fire.charring()?;
        let world_to_grid = map.world_to_grid(body_to_world);
        self.frame_mut().burns.push(&world_to_grid, &cells)
    }

    /// Draw the frame's shafts of light, built this frame in world space by
    /// `light_shaft::mesh`, as light in the sorted blended pass.
    pub fn draw_light_shaft(
        &mut self,
        cb: vk::CommandBuffer,
        vertices: &[Vertex],
        indices: &[u32],
        material_manager: &MaterialManager,
        texture_manager: &TextureManager,
    ) -> EngineResult<()> {
        self.draw_mesh_internal(
            cb,
            vertices,
            indices,
            &Matrix4::identity(),
            Shading::of(
                material_manager.fallback_texture(),
                SurfaceParams::MATTE,
                texture_manager,
            )?,
            DrawOptions::LIGHT_SHAFT,
        )
    }

    /// Draw a mesh, streamed this frame, as solid geometry shaded by
    /// `shading`.
    pub fn draw_mesh_with_texture(
        &mut self,
        cb: vk::CommandBuffer,
        vertices: &[Vertex],
        indices: &[u32],
        model: &Matrix4<f32>,
        shading: Shading,
    ) -> EngineResult<()> {
        self.draw_mesh_internal(cb, vertices, indices, model, shading, DrawOptions::OPAQUE)
    }

    /// Stream a mesh into the frame's buffers, then draw it.
    ///
    /// For geometry that changes from one frame to the next. Anything that
    /// holds still between frames belongs in the resident arena instead —
    /// see [`Self::draw_model`] and [`Self::draw_terrain`].
    fn draw_mesh_internal(
        &mut self,
        cb: vk::CommandBuffer,
        vertices: &[Vertex],
        indices: &[u32],
        model: &Matrix4<f32>,
        shading: Shading,
        options: DrawOptions,
    ) -> EngineResult<()> {
        self.draw_streamed(
            cb,
            vertices,
            indices,
            || MeshBounds::of(vertices),
            model,
            shading,
            options,
        )
    }

    /// [`Self::draw_mesh_internal`] for a caller that knows, or can tell more
    /// cheaply, the box round `vertices`.
    #[allow(clippy::too_many_arguments)]
    fn draw_streamed(
        &mut self,
        cb: vk::CommandBuffer,
        vertices: &[Vertex],
        indices: &[u32],
        bounds: impl FnOnce() -> MeshBounds,
        model: &Matrix4<f32>,
        shading: Shading,
        options: DrawOptions,
    ) -> EngineResult<()> {
        if vertices.is_empty() || indices.is_empty() {
            return Ok(());
        }

        let data = &mut self.frame_mut().data;
        let buffer_sizes = data.mesh_buffer_sizes();
        let draw_info = data.append_mesh_data(vertices, indices)?;
        let grew = data.mesh_buffer_sizes() != buffer_sizes;
        self.recording.counters.record_upload(
            std::mem::size_of_val(vertices) + std::mem::size_of_val(indices),
            grew,
        );

        self.submit_draw(cb, draw_info, bounds, model, shading, options)
    }

    /// Draw geometry already in a buffer, and hold the draw back or record
    /// it.
    ///
    /// Everything else a draw needs is committed here — the shading
    /// parameters into the frame's surface table, the caster into the shadow
    /// pass. Scene draws are then held back and recorded together when the
    /// scene is drawn: blended ones because their order depends on what
    /// else the frame contains, opaque ones so a run of them shares one set
    /// of bindings. Overlay draws land after the scene is resolved and are
    /// recorded where they are issued.
    ///
    /// Each pass culls a scene draw for itself, by a sphere around `bounds`:
    /// the shadow map takes it only where it can cast into the map, the
    /// scene only where the camera sees it, and the probes, which judge for
    /// themselves, whether the camera sees it or not. Overlay draws are never
    /// culled, and never ask for `bounds`.
    fn submit_draw(
        &mut self,
        cb: vk::CommandBuffer,
        draw_info: DrawInfo,
        bounds: impl FnOnce() -> MeshBounds,
        model: &Matrix4<f32>,
        shading: Shading,
        options: DrawOptions,
    ) -> EngineResult<()> {
        let Shading {
            texture_set,
            surface,
        } = shading;
        let wireframe = options.wireframe_overlay && self.debug_wireframe_backfaces;
        if options.pass == DrawPass::Overlay {
            let geometry = self.committed(model, draw_info, surface, texture_set);
            self.recording.counters.overlay_draws += 1;
            self.recording.counters.triangles += (draw_info.index_count / 3) as u64;
            let mut recorder = self.geometry_recorder(cb);
            recorder.draw(self.pipeline.transparent, &geometry);
            if wireframe {
                recorder.overdraw(
                    self.pipeline.wireframe_backface,
                    self.wireframe_color,
                    &geometry,
                );
            }
            return Ok(());
        }

        let bounds = bounds();
        let sphere = BoundingSphere::around(&bounds, model);

        // A shadow map stores one depth per texel and has no way to express
        // partial occlusion, so a transmissive caster can only throw a fully
        // solid shadow. Whether that is better or worse than none is the
        // material's call, not the pass's — a cloudy block wants the shadow,
        // a window would only put a hard black bite behind itself.
        if options.casts_shadow
            && surface.transparency.casts_shadow()
            && self.shadow.enabled
            && self
                .shadow
                .add_caster(model, &draw_info, Some(&sphere.bounding_box()))
        {
            self.recording.counters.shadow_casters += 1;
        }

        let in_view = self.camera_view.contains(&sphere);
        // Drawn blended when asked for (light: a force field, a shaft), and
        // whenever the material lets light through, whatever pass was asked
        // for. The call site does not know what it is drawing — a model
        // carries whatever material its spawnable gave it — so that decision
        // belongs to the surface.
        if options.pass == DrawPass::SceneBlended || surface.transparency.is_blended() {
            if in_view {
                let geometry = self.committed(model, draw_info, surface, texture_set);
                self.recording.counters.blended_draws += 1;
                self.recording.counters.triangles += (draw_info.index_count / 3) as u64;
                self.transparent_queue.push(
                    BlendedDraw::new(geometry)
                        .shaded(options.shading)
                        .sorted_from(&self.camera_pos, &bounds),
                );
            }
            return Ok(());
        }

        let wanted_by_probes = self.probes.collecting() && options.in_probes == InProbes::Bounded;
        if !in_view && !wanted_by_probes {
            return Ok(());
        }
        let geometry = self.committed(model, draw_info, surface, texture_set);
        if wanted_by_probes {
            self.probes.add_caster(ProbeCaster {
                geometry,
                sphere,
                reach: Reach::Object,
                owner: options.owner,
            });
        }
        if in_view {
            self.recording.counters.triangles += (draw_info.index_count / 3) as u64;
            self.hold_opaque(geometry, wireframe, surface.burn.is_some());
        }
        Ok(())
    }

    /// A draw of `draw_info` at `model`, its shading parameters parked in
    /// the frame's surface table.
    fn committed(
        &mut self,
        model: &Matrix4<f32>,
        draw_info: DrawInfo,
        surface: SurfaceParams,
        texture_set: vk::DescriptorSet,
    ) -> GeometryDraw {
        let surface_index = self.frame_mut().surfaces.push(surface.to_gpu());
        GeometryDraw {
            model: *model,
            draw: draw_info,
            surface_index,
            texture_set,
        }
    }

    /// Hand an opaque draw to the reflection probes, while any is live.
    /// `in_probes` says where it is and how far off it is seen, `None` for
    /// not at all; it is only asked while a probe is live.
    fn offer_to_probes(
        &mut self,
        geometry: GeometryDraw,
        owner: Option<ProbeOwner>,
        in_probes: impl FnOnce() -> Option<(BoundingSphere, Reach)>,
    ) {
        if !self.probes.collecting() {
            return;
        }
        if let Some((sphere, reach)) = in_probes() {
            self.probes.add_caster(ProbeCaster {
                geometry,
                sphere,
                reach,
                owner,
            });
        }
    }

    /// Hold an opaque draw back for the scene pass.
    fn hold_opaque(&mut self, geometry: GeometryDraw, wireframe: bool, burning: bool) {
        self.recording.counters.opaque_draws += 1;
        self.opaque_draws.push(HeldDraw {
            geometry,
            wireframe,
            burning,
        });
    }

    /// Set the dynamic viewport and scissor to the whole target.
    fn set_full_viewport(&self, cb: vk::CommandBuffer) {
        set_full_viewport(self.vulkan_context.device(), cb, self.targets.extent);
    }

    /// The buffer pairs this frame's draws read from, as they stand now.
    ///
    /// Read when the draws are recorded, not when they are issued, so bindings
    /// taken after the last mesh is committed name buffers that hold every
    /// mesh — a buffer that grows carries what it held across (see
    /// `FrameData` and `MeshArena`).
    fn mesh_bindings(&self) -> MeshBindings {
        let data = &self.frame().data;
        MeshBindings {
            frame: MeshBuffers {
                vertex: data.vertex_buffer.buffer,
                index: data.index_buffer.buffer,
            },
            resident: self.resident.buffers(),
        }
    }

    /// A recorder of geometry draws into `cb`, over this frame's bindings.
    fn geometry_recorder(&self, cb: vk::CommandBuffer) -> GeometryRecorder<'_> {
        GeometryRecorder::new(
            self.vulkan_context.device(),
            cb,
            self.pipeline.layout,
            SharedBindings {
                extent: self.targets.extent,
                scene_set: self.descriptors.scene_set(self.slot),
                meshes: self.mesh_bindings(),
            },
        )
    }

    /// Draw the frame's scene into the HDR scene target: the sky, the held
    /// opaque draws in the order they were issued, then the blended ones
    /// farthest first, so that glass is exposed, tonemapped and bloomed with
    /// everything behind it rather than pasted on after the resolve.
    ///
    /// Call once, when the whole scene has been submitted. Begins the render
    /// pass it leaves open: how much of the scene the first one draws depends
    /// on whether there is water in view.
    ///
    /// Two blended streams are merged here, both ordered by distance from the
    /// camera: the blended meshes held back by the queue, and the frame's
    /// particles.
    ///
    /// ```text
    ///   geometry:  ────────■──────────────■────────────▶ near
    ///   particles: ░░░░░░░░ ░░░░░░░░░░░░░░ ░░░░░░░░░░░░
    ///              └ drawn ┘              └ drawn after the glass in front ┘
    /// ```
    ///
    /// Merging them is what lets an explosion read through an ice wall: a
    /// particle behind the glass is composited first and the glass tints it,
    /// and one in front is composited over the glass. Drawing all the particles
    /// on either side of the glass gets one of those two cases wrong.
    ///
    /// Each blended mesh is recorded twice, back faces then front faces.
    /// Sorting can only order whole draws, and a closed mesh contains its own
    /// far and near surfaces; splitting them by cull mode is what puts those
    /// two in order.
    ///
    /// The sky and the opaque draws are multisampled, and resolved before the
    /// blended ones go over them. Water divides the blended draws in two
    /// ([`WaterDivide`]). It is multisampled too, so that at the edge of what
    /// stands in front of it, it covers what that leaves of the pixel and no
    /// more. With water in view, what lies beyond the surface is therefore
    /// drawn over the scene's samples, which are resolved for the water to
    /// refract and then taken up again for the water itself:
    ///
    /// ```text
    ///   sky ─▶ opaque ─▶ blended beyond ─▶ ┊resolve┊ ─▶ water ─▶ ┊resolve┊ ─▶ blended near
    ///   └────── beyond-water pass ──────┘   samples   └ water ┘               └ blended ──┘
    ///                                         kept       pass                      pass
    /// ```
    ///
    /// The water pass lays the surfaces, then what is this side of them but
    /// behind a fall, then the falling water ([`WaterLayer`]), so that a fall
    /// covers the smoke behind it and that smoke the pool behind it.
    ///
    /// A mesh through the surface is drawn on both sides of it, each time
    /// clipped to its own side of the level. Returns the GPU span left open,
    /// which closes with the pass.
    fn record_scene_draws(&mut self, cb: vk::CommandBuffer) -> GpuSpan {
        self.timer().end(cb, GpuSpan::FireSim);
        self.timer().begin(cb, GpuSpan::Scene);
        let (pipeline, targets) = (&self.pipeline, &self.targets);
        let has_water = !self.water_renderer.is_empty();
        if has_water {
            self.begin_scene_pass(
                cb,
                pipeline.beyond_water_renderpass,
                targets.beyond_water_framebuffer,
            );
        } else {
            self.begin_scene_pass(cb, pipeline.scene_renderpass, targets.scene_framebuffer);
        }
        if let Some(sky) = &self.sky_view {
            self.sky_renderer
                .render(cb, &sky.view, &sky.projection, targets.extent);
        }

        // Taken out of the queue so the recording loop is not holding a borrow
        // of `self` through calls that need `&self` for the device.
        let (divide, water) = (&self.water_divide, &self.water_renderer);
        let blended: Vec<(BlendedDraw, Side, WaterLayer)> = self
            .transparent_queue
            .sorted()
            .iter()
            .map(|draw| {
                let (centre, radius) = draw.sphere();
                let side = divide.of_sphere(centre, radius);
                (*draw, side, water.layer_this_side(centre, 0.0))
            })
            .collect();
        let pipeline = &self.pipeline;
        let mut recorder = self.geometry_recorder(cb);

        for held in &self.opaque_draws {
            let solid = if held.burning {
                pipeline.opaque_burning
            } else {
                pipeline.opaque
            };
            recorder.draw(solid, &held.geometry);
            if held.wireframe {
                recorder.overdraw(
                    pipeline.wireframe_backface,
                    self.wireframe_color,
                    &held.geometry,
                );
            }
        }

        let particles = &self.particle_renderer;
        let device = self.vulkan_context.device();
        if !has_water {
            unsafe { device.cmd_end_render_pass(cb) };
            self.begin_blended_pass(cb);
            recorder.interrupted();
            let all = blended.iter().map(|(draw, ..)| (draw, NO_CLIP));
            let over = BlendedOver::Pixels;
            let particles = particles.in_layer(WaterLayer::Near);
            self.record_blended(&mut recorder, cb, over, all, particles);
            return GpuSpan::Scene;
        }
        let beyond = blended
            .iter()
            .filter(|(_, side, _)| side.reaches_beyond())
            .map(|(draw, side, _)| (draw, side.clip_planes().0));
        self.record_blended(
            &mut recorder,
            cb,
            BlendedOver::Samples,
            beyond,
            particles.in_layer(WaterLayer::Beyond),
        );

        unsafe { device.cmd_end_render_pass(cb) };
        self.timer().end(cb, GpuSpan::Scene);
        self.timer().begin(cb, GpuSpan::Water);
        self.begin_scene_pass(
            cb,
            pipeline.water_renderpass,
            self.targets.scene_framebuffer,
        );
        self.set_full_viewport(cb);
        self.water_renderer.record_surfaces(cb);
        recorder.interrupted();
        let this_side = |wanted: WaterLayer| {
            blended
                .iter()
                .filter(move |(_, side, layer)| side.reaches_near() && *layer == wanted)
                .map(|(draw, side, _)| (draw, side.clip_planes().1))
        };
        self.record_blended(
            &mut recorder,
            cb,
            BlendedOver::Samples,
            this_side(WaterLayer::BehindFalls),
            particles.in_layer(WaterLayer::BehindFalls),
        );
        self.water_renderer.record_falls(cb);
        unsafe { device.cmd_end_render_pass(cb) };

        self.begin_blended_pass(cb);
        recorder.interrupted();
        self.record_blended(
            &mut recorder,
            cb,
            BlendedOver::Pixels,
            this_side(WaterLayer::Near),
            particles.in_layer(WaterLayer::Near),
        );
        GpuSpan::Water
    }

    /// Begin the pass that blends over the resolved scene.
    fn begin_blended_pass(&self, cb: vk::CommandBuffer) {
        let begin = vk::RenderPassBeginInfo::default()
            .render_pass(self.pipeline.blended_renderpass)
            .framebuffer(self.targets.blended_framebuffer)
            .render_area(self.targets.extent.into());
        unsafe {
            self.vulkan_context.device().cmd_begin_render_pass(
                cb,
                &begin,
                vk::SubpassContents::INLINE,
            );
        }
    }

    /// Begin a render pass over the scene's samples. The clear values apply
    /// only to a pass that starts from none; the water's loads what it is
    /// given.
    fn begin_scene_pass(
        &self,
        cb: vk::CommandBuffer,
        render_pass: vk::RenderPass,
        framebuffer: vk::Framebuffer,
    ) {
        let clear_values = [
            vk::ClearValue {
                color: vk::ClearColorValue {
                    float32: [0.3, 0.5, 0.8, 1.0],
                },
            },
            vk::ClearValue {
                depth_stencil: vk::ClearDepthStencilValue {
                    depth: 1.0,
                    stencil: 0,
                },
            },
        ];
        let begin = vk::RenderPassBeginInfo::default()
            .render_pass(render_pass)
            .framebuffer(framebuffer)
            .render_area(self.targets.extent.into())
            .clear_values(&clear_values);
        unsafe {
            self.vulkan_context.device().cmd_begin_render_pass(
                cb,
                &begin,
                vk::SubpassContents::INLINE,
            );
        }
    }

    /// Record blended draws, farthest first, merged with the particles in
    /// `particles` of the draw order, in a pass whose target is what they go
    /// `over`. Each draw is clipped to its plane.
    fn record_blended<'d>(
        &self,
        recorder: &mut GeometryRecorder<'_>,
        cb: vk::CommandBuffer,
        over: BlendedOver,
        draws: impl Iterator<Item = (&'d BlendedDraw, [f32; 4])>,
        particles: std::ops::Range<usize>,
    ) {
        let exposure = self.post_process.config.exposure;
        let pipelines = self.pipeline.blended(over);
        let particle_renderer = &self.particle_renderer;

        // The particle pipeline takes its viewport dynamically and the flush
        // may record a particle before any mesh has set one.
        self.set_full_viewport(cb);

        let mut particles_drawn = particles.start;
        for (draw, clip) in draws {
            // Everything behind this mesh goes down before it does.
            let behind = particle_renderer.count_beyond(particles.clone(), draw.depth_key());
            if behind > particles_drawn {
                particle_renderer.bind(cb, exposure, over);
                particle_renderer.draw_range(cb, particles_drawn, behind);
                particles_drawn = behind;
                recorder.interrupted();
            }

            match draw.shading {
                BlendedShading::Surface => {
                    recorder.draw_clipped(pipelines.back, &draw.geometry, clip);
                    recorder.draw_clipped(pipelines.front, &draw.geometry, clip);
                }
                BlendedShading::ForceField => {
                    recorder.draw_clipped(pipelines.force_field, &draw.geometry, clip);
                }
                BlendedShading::Flame => {
                    recorder.draw_clipped(pipelines.flame, &draw.geometry, clip);
                }
                BlendedShading::LightShaft => {
                    recorder.draw_clipped(pipelines.light_shaft, &draw.geometry, clip);
                }
            }
        }

        if particles_drawn < particles.end {
            particle_renderer.bind(cb, exposure, over);
            particle_renderer.draw_range(cb, particles_drawn, particles.end);
            recorder.interrupted();
        }
    }

    /// End the scene render pass, resolve the HDR scene onto the output image
    /// (tonemap + bloom), and begin the transparent render pass.
    ///
    /// Must be called after all opaque geometry is drawn, and the water and
    /// particles submitted, and before fire or overlay rendering.
    ///
    /// The frame's blended scene geometry and water are recorded here, on the
    /// way out of the scene pass: they belong to the HDR target, and this is
    /// the one point every caller already passes through on leaving it, so no
    /// call site has to remember to flush the queue itself.
    ///
    /// The scene render pass leaves the HDR colour target in
    /// `SHADER_READ_ONLY_OPTIMAL`, and the composite pass leaves the output
    /// image in `COLOR_ATTACHMENT_OPTIMAL`, so no manual barriers are needed
    /// between the three passes.
    pub fn begin_transparent_pass(&mut self, cb: vk::CommandBuffer, image_index: u32) {
        let scene_draws = Instant::now();
        let open = self.record_scene_draws(cb);
        self.recording
            .record(RenderStage::SceneDraws, scene_draws.elapsed());

        let device = self.vulkan_context.device();
        let extent = self.targets.extent;

        unsafe {
            device.cmd_end_render_pass(cb);
            self.timer().end(cb, open);

            self.timer().begin(cb, GpuSpan::Resolve);
            self.post_process.resolve(cb, image_index, extent);
            self.timer().end(cb, GpuSpan::Resolve);
            self.timer().begin(cb, GpuSpan::Composite);

            // Begin transparent render pass (loads composited colour + depth).
            let render_pass_begin = vk::RenderPassBeginInfo::default()
                .render_pass(self.pipeline.transparent_renderpass)
                .framebuffer(self.targets.transparent_framebuffers[image_index as usize])
                .render_area(extent.into());

            device.cmd_begin_render_pass(cb, &render_pass_begin, vk::SubpassContents::INLINE);
        }
    }

    /// Hand the frame's water to the renderer, to be drawn inside the scene
    /// pass: over what lies beyond its surface, under what lies this side.
    ///
    /// Records nothing itself; the water is recorded with the blended
    /// geometry when the scene pass closes. Call before
    /// [`Self::submit_particles`], which sorts the particles by the side of
    /// the water they are on.
    pub fn submit_water(
        &mut self,
        water: &dyn WaterScene,
        view_matrix: &Matrix4<f32>,
        proj_matrix: &Matrix4<f32>,
        camera_pos: &Vector3<f32>,
        time: f32,
    ) -> EngineResult<()> {
        debug_assert!(
            self.particle_renderer.is_empty(),
            "water must be submitted before the particles it divides"
        );
        let extent = self.targets.extent;
        let view = WaterView {
            view: *view_matrix,
            projection: *proj_matrix,
            camera: *camera_pos,
            sun: self.sky_renderer.sun_direction(),
            time,
            screen: Vector2::new(extent.width as f32, extent.height as f32),
            aerial_visibility: self.lighting.aerial_visibility_uniform(),
        };
        let patches = self.water_renderer.prepare(water, &view)?;
        self.water_divide = WaterDivide::new(patches, *camera_pos);
        Ok(())
    }

    /// Run fire simulation compute dispatches. Call after `begin_frame()`
    /// but before `begin_transparent_pass()`.
    pub fn simulate_fire(&mut self, cb: vk::CommandBuffer, dt: f32, total_time: f32) {
        if self.active_fires.is_empty() {
            return;
        }

        let fires: Vec<&ActiveFire> = self.active_fires.iter().map(|(_, f)| f).collect();
        self.fire_renderer.simulate(cb, &fires, dt, total_time);
    }

    /// Render fire volumes via raymarching. Call during transparent pass,
    /// after water and before particles.
    pub fn render_fire(
        &self,
        cb: vk::CommandBuffer,
        view_matrix: &Matrix4<f32>,
        proj_matrix: &Matrix4<f32>,
        camera_pos: &Vector3<f32>,
    ) {
        if self.active_fires.is_empty() {
            return;
        }

        self.set_full_viewport(cb);

        let fires: Vec<&ActiveFire> = self.active_fires.iter().map(|(_, f)| f).collect();
        self.fire_renderer
            .render(cb, &fires, view_matrix, proj_matrix, camera_pos);
    }

    /// Create a lightweight fire entry assigned to the least-used sim slot.
    pub fn create_active_fire(
        &mut self,
        entity: specs::Entity,
        volume_to_world: Matrix4<f32>,
        initial_fuel: f32,
    ) {
        let slot = self.fire_renderer.assign_slot(&self.active_fires);
        self.active_fires.push((
            entity,
            ActiveFire {
                sim_slot: slot,
                volume_to_world,
                fuel_remaining: initial_fuel,
                initial_fuel,
                burn_time: 0.0,
            },
        ));
    }

    /// Remove the active fire associated with an entity.
    /// No GPU cleanup needed — sim slots are permanent and shared.
    pub fn remove_active_fire(&mut self, entity: specs::Entity) {
        self.active_fires.retain(|(e, _)| *e != entity);
    }

    /// Forget everything held on behalf of the scene being drawn, for a new
    /// one to take its place: fires, reflection probes and water meshes, all
    /// named by ids a new scene will reuse. Models and terrain need nothing:
    /// a model is let go once nothing draws it, and every terrain has its own
    /// render version.
    ///
    /// The device must be idle, since the GPU may still be reading what this
    /// lets go of.
    pub fn forget_scene(&mut self) {
        self.active_fires.clear();
        self.probes.forget_captures();
        self.water_renderer.forget_water();
    }

    /// Hand the frame's particles to the renderer, to be recorded with the
    /// rest of the scene's blended geometry.
    ///
    /// Records nothing itself. Particles are blended surfaces in the scene, so
    /// they belong in the same sorted flush as glass and ice — see
    /// [`Self::record_scene_draws`] — and that flush cannot run until
    /// every blended draw of the frame is known.
    pub fn submit_particles(
        &mut self,
        pool: &ParticlePool,
        view_matrix: &Matrix4<f32>,
        proj_matrix: &Matrix4<f32>,
    ) -> EngineResult<()> {
        let camera_pos = self.camera_pos;
        let (divide, water) = (&self.water_divide, &self.water_renderer);
        let layer_of = |particle: &Particle| {
            if water.is_empty() {
                WaterLayer::Near
            } else if divide.of_point(particle.position) == Side::Beyond {
                WaterLayer::Beyond
            } else {
                water.layer_this_side(particle.position, particle.drawn_size())
            }
        };
        let prepared = self.particle_renderer.prepare(
            pool,
            view_matrix,
            proj_matrix,
            &camera_pos,
            layer_of,
        )?;
        self.recording.counters.particles = prepared as u32;
        Ok(())
    }

    /// Draw a frame's overlay geometry — debug text and HUD together.
    ///
    /// Should be called after drawing the 3D scene but before end_frame.
    pub fn render_overlay(
        &mut self,
        cb: vk::CommandBuffer,
        geometry: &OverlayGeometry,
    ) -> EngineResult<()> {
        self.set_full_viewport(cb);

        self.overlay.render(cb, geometry)
    }

    /// End the frame: finish the transparent render pass, submit, and hand the
    /// image to the output.
    ///
    /// Returns without waiting for the GPU. The frame's profile is parked on
    /// its slot and published once the slot's fence is next waited on.
    pub fn end_frame(&mut self, cb: vk::CommandBuffer, image_index: u32) -> EngineResult<()> {
        let result = self.submit_frame(cb, image_index);
        if matches!(result, Err(EngineError::SwapchainOutOfDate)) {
            self.output_stale = true;
        }
        let uploaded = self.resident.take_tally();
        self.recording.counters.uploaded_mesh_bytes += uploaded.bytes;
        self.recording.counters.buffer_growths += uploaded.growths;
        self.last_frame_waits = self.recording.waits();
        let profile = std::mem::take(&mut self.recording);
        self.frame_mut().park(profile);
        result
    }

    fn submit_frame(&mut self, cb: vk::CommandBuffer, image_index: u32) -> EngineResult<()> {
        let frame = self
            .current_frame
            .take()
            .ok_or_else(|| EngineError::Swapchain("end_frame without begin_frame".to_string()))?;

        let submit = Instant::now();

        unsafe {
            self.vulkan_context.device().cmd_end_render_pass(cb);
        }
        self.timer().end(cb, GpuSpan::Composite);

        // Bloom goes on last so transparent surfaces cannot paint over a halo
        // that belongs in front of them. This is also the pass that transitions
        // the output image into the layout its consumer expects.
        self.timer().begin(cb, GpuSpan::Bloom);
        self.post_process
            .apply_bloom(cb, image_index, self.targets.extent);
        self.timer().end(cb, GpuSpan::Bloom);

        // Everything from here to the present must hand the acquired image
        // back: its acquire semaphore is waited on by this frame's submit
        // and nothing else, and the image is returned to the swapchain only
        // by a present. If recording fails, an empty submit still waits on
        // the one and signals the fence and the present's semaphore, and the
        // image is presented, before the error is returned.
        let recording = Instant::now();
        let recorded = self.finish_recording();
        let recording = recording.elapsed();

        // Only a swapchain acquire produces semaphores to synchronize against;
        // an engine-owned image is ready the moment it is asked for, and the
        // draw fence alone orders one frame against the next.
        let wait: Vec<vk::Semaphore> = frame.wait.into_iter().collect();
        let signal: Vec<vk::Semaphore> = frame.signal.into_iter().collect();
        let wait_stages = vec![vk::PipelineStageFlags::COLOR_ATTACHMENT_OUTPUT; wait.len()];

        let in_flight = &self.frames[self.slot];
        in_flight.sync.reset()?;

        let queue_submit = Instant::now();

        // The shadow map goes first: the probes and the geometry pass sample
        // it, and the ordering plus the shadow pass's own external dependency
        // are what make that read see this frame's contents rather than the
        // last one's. The probes go next, on the same terms, for the geometry
        // pass that samples them.
        if recorded.is_err() {
            self.abandon_recording();
        }
        let in_flight = &self.frames[self.slot];
        let command_buffers: &[&ManagedCommandBuffer] = if recorded.is_ok() {
            &[
                self.shadow.command_buffer(),
                self.probes.command_buffer(),
                &in_flight.command_buffer,
            ]
        } else {
            &[]
        };
        self.vulkan_context
            .command_buffer_manager
            .submit_recorded_graphics_batch_async(
                command_buffers,
                in_flight.sync.draw_fence,
                &wait,
                &signal,
                &wait_stages,
            )?;
        let queue_submit = queue_submit.elapsed();
        self.recording
            .record(RenderStage::QueueSubmit, queue_submit);
        if recorded.is_ok() {
            self.frame_mut().timer.mark_submitted();
        }

        // A failed picture must not keep the frame from its present, which
        // the acquire's semaphores are waiting on.
        let in_flight = &self.frames[self.slot];
        if let Err(error) = self.screenshot.capture(
            &self.vulkan_context,
            self.output.as_ref(),
            &frame,
            &in_flight.sync,
        ) {
            log::error!("Screenshot failed: {error}");
        }

        let released = self.output.release(
            &frame,
            self.vulkan_context.command_buffer_manager.graphics_queue,
        );
        self.recording.record(
            RenderStage::Submit,
            submit
                .elapsed()
                .saturating_sub(recording)
                .saturating_sub(queue_submit),
        );
        let probes = recorded?;
        self.recording.counters.probes = probes.probes;
        self.recording.counters.probe_faces = probes.faces;
        self.recording.counters.probe_draws = probes.draws;
        released
    }

    /// Close the frame's command buffers: the geometry pass's, and the
    /// shadow and probe passes recorded from the draws it collected.
    fn finish_recording(&mut self) -> EngineResult<ProbeFrameStats> {
        let meshes = self.mesh_bindings();
        let scene_set = self.descriptors.scene_set(self.slot);
        let in_flight = &self.frames[self.slot];
        in_flight.command_buffer.end()?;

        // Records the casters collected alongside every opaque draw this
        // frame, now that the buffers hold all of them, and closes the pass.
        self.shadow.end_frame(
            self.vulkan_context.device(),
            &in_flight.timer,
            CasterBindings {
                scene_set,
                meshes: meshes.clone(),
            },
        )?;
        let probing = Instant::now();
        let probes = self.probes.end_frame(&in_flight.timer, scene_set, meshes)?;
        self.recording
            .record(RenderStage::Probes, probing.elapsed());
        Ok(probes)
    }

    /// The number of the frame most recently begun, counted from 1. Matches
    /// the `frame` of its profile once that is published.
    pub fn frame_number(&self) -> u64 {
        self.frames_begun
    }

    /// The last frame the GPU finished: CPU time per stage, GPU time per span,
    /// and what it drew.
    pub fn profile(&self) -> &RenderProfile {
        &self.last_profile
    }

    /// How long the CPU waited, on the GPU and for vsync, while it handled
    /// the frame most recently ended. Unlike [`Renderer::profile`] this is the
    /// frame just recorded, not one still in flight.
    pub fn frame_waits(&self) -> Duration {
        self.last_frame_waits
    }

    /// Add CPU time to a stage of the frame being recorded. For the stages a
    /// caller drives; the renderer times its own.
    pub fn record_stage(&mut self, stage: RenderStage, elapsed: Duration) {
        self.recording.record(stage, elapsed);
    }

    /// Block until every frame submitted by `end_frame` has finished on the
    /// GPU.
    ///
    /// Only meaningful for outputs that are read back rather than presented;
    /// the windowed path lets `begin_frame` do the waiting, one slot at a time.
    pub fn wait_for_frame(&self) -> EngineResult<()> {
        self.frames.iter().try_for_each(|frame| frame.sync.wait())
    }
}

impl Drop for Renderer {
    fn drop(&mut self) {
        unsafe {
            log::info!("Renderer::drop - waiting for device idle");
            let _ = self.vulkan_context.device().device_wait_idle();
        }
        // Flush any pending buffer deletions now that GPU is idle
        for frame in self.frames.iter_mut() {
            frame.data.cleanup();
        }
        // Components drop in reverse order due to struct field ordering
    }
}
