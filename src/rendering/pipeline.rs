//! Graphics pipeline management.
//!
//! Provides a [`PipelineFactory`] for creating standard-geometry pipeline
//! variants from [`PipelineVariantConfig`] descriptors, and a
//! [`GraphicsPipeline`] that owns the render passes, descriptor set layouts,
//! and the standard set of pipeline variants used by the engine.

use std::mem;
use std::sync::Arc;

use ash::vk;

use crate::core::device::ManagedDevice;
use crate::core::error::{EngineError, EngineResult};
use crate::rendering::material::GEOMETRY_PUSH_SIZE;
use crate::rendering::shaders::ShaderManager;
use crate::rendering::target::frame_targets::SCENE_SAMPLES;
use crate::rendering::vertex::Vertex;

/// How the fragment colour is blended with the framebuffer.
#[derive(Debug, Clone, Copy)]
pub enum BlendMode {
    /// No blending -- fragment overwrites framebuffer.
    Opaque,
    /// Standard alpha blending: src*a + dst*(1-a).
    Alpha,
    /// Additive blending: src + dst.
    Additive,
    /// Premultiplied alpha: src + dst*(1-a). The source carries its own
    /// light in rgb and how much of what is behind it it hides in alpha, so
    /// one draw can both glow and tint.
    Premultiplied,
}

/// Which shader pair a pipeline variant runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShaderProgram {
    /// `triangle.vert/frag`: every lit surface in the scene.
    Surface,
    /// The same, compiled to char and eat away what burns (`burn.glsl`).
    /// Apart because what it eats away is discarded, and a shader that may
    /// discard gives up the hidden-surface removal the rest of the scene
    /// draws by.
    BurningSurface,
    /// `flame.vert/frag`: the tongues of a fire (see `fire::tongues`).
    Flame,
    /// `force_field.vert/frag`: the field a suspension stands on, shaded as
    /// light (see `force_field::column`).
    ForceField,
    /// `force_field.vert` and `light_shaft.frag`: a shaft of light standing
    /// into the sky (see `light_shaft::mesh`).
    LightShaft,
}

/// Configurable state for a standard geometry pipeline variant.
///
/// All variants share the same vertex format ([`Vertex`]), pipeline layout,
/// and descriptor set layouts. The shader pair, rasterization, depth, and
/// blend state vary between variants.
pub struct PipelineVariantConfig {
    /// The shaders the variant runs.
    pub program: ShaderProgram,
    /// Polygon fill mode (fill, line, point).
    pub polygon_mode: vk::PolygonMode,
    /// Which faces to cull (back, front, none).
    pub cull_mode: vk::CullModeFlags,
    /// Whether fragments write to the depth buffer.
    pub depth_write: bool,
    /// How fragment colour is combined with the framebuffer.
    pub blend_mode: BlendMode,
    /// Samples a pixel, as its render pass has.
    pub samples: vk::SampleCountFlags,
}

/// A vertex and fragment shader module, loaded together.
#[derive(Clone, Copy)]
struct ShaderPair {
    vertex: vk::ShaderModule,
    fragment: vk::ShaderModule,
}

/// Creates standard-geometry `vk::Pipeline` handles from variant configs.
///
/// Owns the shader modules of every [`ShaderProgram`] and stamps out
/// pipelines that all use the same vertex format ([`Vertex`]).
pub struct PipelineFactory {
    device: Arc<ManagedDevice>,
    surface: ShaderPair,
    flame: ShaderPair,
    force_field: ShaderPair,
    /// Its own fragment stage; the vertex stage is the force field's.
    light_shaft_fragment: vk::ShaderModule,
    extent: vk::Extent2D,
}

impl PipelineFactory {
    fn new(device: Arc<ManagedDevice>, extent: vk::Extent2D) -> EngineResult<Self> {
        let surface = ShaderPair {
            vertex: ShaderManager::load_main_vertex(&device)?,
            fragment: ShaderManager::load_main_fragment(&device)?,
        };
        let flame = ShaderPair {
            vertex: ShaderManager::load_flame_vertex(&device)?,
            fragment: ShaderManager::load_flame_fragment(&device)?,
        };
        let force_field = ShaderPair {
            vertex: ShaderManager::load_force_field_vertex(&device)?,
            fragment: ShaderManager::load_force_field_fragment(&device)?,
        };
        let light_shaft_fragment = ShaderManager::load_light_shaft_fragment(&device)?;
        Ok(Self {
            device,
            surface,
            flame,
            force_field,
            light_shaft_fragment,
            extent,
        })
    }

    fn shaders(&self, program: ShaderProgram) -> ShaderPair {
        match program {
            ShaderProgram::Surface | ShaderProgram::BurningSurface => self.surface,
            ShaderProgram::Flame => self.flame,
            ShaderProgram::ForceField => self.force_field,
            ShaderProgram::LightShaft => ShaderPair {
                vertex: self.force_field.vertex,
                fragment: self.light_shaft_fragment,
            },
        }
    }

    /// Create a pipeline variant with the given fixed-function configuration.
    pub fn create(
        &self,
        render_pass: vk::RenderPass,
        layout: vk::PipelineLayout,
        config: &PipelineVariantConfig,
    ) -> EngineResult<vk::Pipeline> {
        let binding_descriptions = [vk::VertexInputBindingDescription {
            binding: 0,
            stride: mem::size_of::<Vertex>() as u32,
            input_rate: vk::VertexInputRate::VERTEX,
        }];

        let attribute_descriptions = Vertex::get_attribute_descriptions();

        let vertex_input_state = vk::PipelineVertexInputStateCreateInfo::default()
            .vertex_binding_descriptions(&binding_descriptions)
            .vertex_attribute_descriptions(&attribute_descriptions);

        let entry_name = c"main";
        let shaders = self.shaders(config.program);
        // `BURNS` in triangle.frag, the surface shader's one constant.
        let burns = [vk::SpecializationMapEntry::default()
            .constant_id(0)
            .size(mem::size_of::<vk::Bool32>())];
        let burns_on = vk::TRUE.to_ne_bytes();
        let burning = vk::SpecializationInfo::default()
            .map_entries(&burns)
            .data(&burns_on);
        let as_written = vk::SpecializationInfo::default();
        let specialization = match config.program {
            ShaderProgram::BurningSurface => &burning,
            _ => &as_written,
        };
        let shader_stages = [
            vk::PipelineShaderStageCreateInfo::default()
                .stage(vk::ShaderStageFlags::VERTEX)
                .module(shaders.vertex)
                .name(entry_name),
            vk::PipelineShaderStageCreateInfo::default()
                .stage(vk::ShaderStageFlags::FRAGMENT)
                .module(shaders.fragment)
                .name(entry_name)
                .specialization_info(specialization),
        ];

        let input_assembly = vk::PipelineInputAssemblyStateCreateInfo::default()
            .topology(vk::PrimitiveTopology::TRIANGLE_LIST);

        let viewports = [vk::Viewport {
            x: 0.0,
            y: 0.0,
            width: self.extent.width as f32,
            height: self.extent.height as f32,
            min_depth: 0.0,
            max_depth: 1.0,
        }];

        let scissors = [self.extent.into()];

        let viewport_state = vk::PipelineViewportStateCreateInfo::default()
            .viewports(&viewports)
            .scissors(&scissors);

        let rasterization = vk::PipelineRasterizationStateCreateInfo::default()
            .polygon_mode(config.polygon_mode)
            .cull_mode(config.cull_mode)
            .front_face(vk::FrontFace::COUNTER_CLOCKWISE)
            .line_width(1.0);

        let multisample =
            vk::PipelineMultisampleStateCreateInfo::default().rasterization_samples(config.samples);

        let stencil_op = vk::StencilOpState {
            fail_op: vk::StencilOp::KEEP,
            pass_op: vk::StencilOp::KEEP,
            depth_fail_op: vk::StencilOp::KEEP,
            compare_op: vk::CompareOp::ALWAYS,
            ..Default::default()
        };

        let depth_stencil = vk::PipelineDepthStencilStateCreateInfo::default()
            .depth_test_enable(true)
            .depth_write_enable(config.depth_write)
            .depth_compare_op(vk::CompareOp::LESS_OR_EQUAL)
            .front(stencil_op)
            .back(stencil_op)
            .max_depth_bounds(1.0);

        let color_blend_attachment = match config.blend_mode {
            BlendMode::Opaque => vk::PipelineColorBlendAttachmentState {
                blend_enable: vk::FALSE,
                color_write_mask: vk::ColorComponentFlags::RGBA,
                ..Default::default()
            },
            BlendMode::Alpha => vk::PipelineColorBlendAttachmentState {
                blend_enable: vk::TRUE,
                src_color_blend_factor: vk::BlendFactor::SRC_ALPHA,
                dst_color_blend_factor: vk::BlendFactor::ONE_MINUS_SRC_ALPHA,
                color_blend_op: vk::BlendOp::ADD,
                src_alpha_blend_factor: vk::BlendFactor::ONE,
                dst_alpha_blend_factor: vk::BlendFactor::ONE_MINUS_SRC_ALPHA,
                alpha_blend_op: vk::BlendOp::ADD,
                color_write_mask: vk::ColorComponentFlags::RGBA,
            },
            BlendMode::Additive => vk::PipelineColorBlendAttachmentState {
                blend_enable: vk::TRUE,
                src_color_blend_factor: vk::BlendFactor::ONE,
                dst_color_blend_factor: vk::BlendFactor::ONE,
                color_blend_op: vk::BlendOp::ADD,
                src_alpha_blend_factor: vk::BlendFactor::ONE,
                dst_alpha_blend_factor: vk::BlendFactor::ONE,
                alpha_blend_op: vk::BlendOp::ADD,
                color_write_mask: vk::ColorComponentFlags::RGBA,
            },
            BlendMode::Premultiplied => vk::PipelineColorBlendAttachmentState {
                blend_enable: vk::TRUE,
                src_color_blend_factor: vk::BlendFactor::ONE,
                dst_color_blend_factor: vk::BlendFactor::ONE_MINUS_SRC_ALPHA,
                color_blend_op: vk::BlendOp::ADD,
                src_alpha_blend_factor: vk::BlendFactor::ONE,
                dst_alpha_blend_factor: vk::BlendFactor::ONE_MINUS_SRC_ALPHA,
                alpha_blend_op: vk::BlendOp::ADD,
                color_write_mask: vk::ColorComponentFlags::RGBA,
            },
        };

        let color_blend_attachments = [color_blend_attachment];
        let color_blend =
            vk::PipelineColorBlendStateCreateInfo::default().attachments(&color_blend_attachments);

        let dynamic_states = [vk::DynamicState::VIEWPORT, vk::DynamicState::SCISSOR];
        let dynamic_state =
            vk::PipelineDynamicStateCreateInfo::default().dynamic_states(&dynamic_states);

        let pipeline_info = vk::GraphicsPipelineCreateInfo::default()
            .stages(&shader_stages)
            .vertex_input_state(&vertex_input_state)
            .input_assembly_state(&input_assembly)
            .viewport_state(&viewport_state)
            .rasterization_state(&rasterization)
            .multisample_state(&multisample)
            .depth_stencil_state(&depth_stencil)
            .color_blend_state(&color_blend)
            .dynamic_state(&dynamic_state)
            .layout(layout)
            .render_pass(render_pass);

        unsafe {
            let pipelines = self
                .device
                .device
                .create_graphics_pipelines(vk::PipelineCache::null(), &[pipeline_info], None)
                .map_err(|(_pipelines, e)| EngineError::Pipeline(format!("creation: {:?}", e)))?;

            Ok(pipelines[0])
        }
    }
}

impl Drop for PipelineFactory {
    fn drop(&mut self) {
        unsafe {
            for pair in [self.surface, self.flame, self.force_field] {
                self.device.device.destroy_shader_module(pair.vertex, None);
                self.device
                    .device
                    .destroy_shader_module(pair.fragment, None);
            }
            self.device
                .device
                .destroy_shader_module(self.light_shaft_fragment, None);
        }
    }
}

/// Configuration for creating a [`GraphicsPipeline`].
pub struct GraphicsPipelineConfig {
    /// Format of the offscreen target the scene pass renders into. Floating
    /// point, so emissive surfaces can carry radiance above 1.0 through to the
    /// post-processing resolve.
    pub scene_color_format: vk::Format,
    /// Format of the swapchain images the transparent pass renders into.
    pub swapchain_format: vk::Format,
    pub depth_format: vk::Format,
    pub extent: vk::Extent2D,
    /// The comparison sampler the shadow map is read through.
    ///
    /// Baked into the scene descriptor set layout as an immutable sampler.
    /// Metal — and so MoltenVK — cannot take a comparison function from a
    /// descriptor write, only from the layout, so this is not merely an
    /// optimisation: writing one at runtime fails on macOS.
    pub shadow_sampler: vk::Sampler,
}

/// How much of the scene a scene render pass draws.
#[derive(Clone, Copy, Debug)]
enum ScenePart {
    /// All of it: a frame with no water in view.
    Whole,
    /// The opaque scene and what is blended beyond the water. Its samples are
    /// kept, and it is resolved for the water to refract.
    BeyondWater,
    /// The water, over the kept samples.
    Water,
}

/// What a blended draw goes over.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BlendedOver {
    /// The scene's samples, before water is drawn over them: the water's
    /// surface, or what falls from it.
    Samples,
    /// The finished scene, resolved: a pixel's one colour, which is a good
    /// deal cheaper to lay smoke over than its samples are.
    Pixels,
}

/// What a pipeline has to be made for to blend over one of [`BlendedOver`].
#[derive(Clone, Copy, Debug)]
pub struct BlendedTarget {
    pub render_pass: vk::RenderPass,
    /// Samples a pixel, as the render pass has.
    pub samples: vk::SampleCountFlags,
}

/// The pipelines that draw blended scene geometry over one of
/// [`BlendedOver`].
pub struct BlendedPipelines {
    /// What they are made for.
    target: BlendedTarget,
    /// Back faces only (front-face culled): the first of the two draws every
    /// blended mesh takes.
    ///
    /// Recorded into the HDR scene rather than after the tonemap, so glass is
    /// exposed and bloomed with the rest of the scene instead of being pasted
    /// on after. Writes depth, because the passes drawn after the resolve test
    /// against it — see the pipeline's configuration for why that is safe here.
    pub back: vk::Pipeline,
    /// Front faces only. The second of the two draws.
    pub front: vk::Pipeline,
    /// Force-field columns: premultiplied, both faces in one draw, and no
    /// depth written, since a field is light and hides nothing drawn after it.
    pub force_field: vk::Pipeline,
    /// Light shafts: as the force field, premultiplied, both faces, no depth.
    pub light_shaft: vk::Pipeline,
    /// Flames: as the force field too.
    pub flame: vk::Pipeline,
}

impl BlendedPipelines {
    fn new(
        factory: &PipelineFactory,
        layout: vk::PipelineLayout,
        target: BlendedTarget,
    ) -> EngineResult<Self> {
        let BlendedTarget {
            render_pass,
            samples,
        } = target;
        // Blended scene geometry, drawn as two passes over the same mesh.
        // Within one draw the rasteriser has no ordering to offer — a mesh's
        // own far and near faces arrive in index order — so the far half is
        // separated out by culling and recorded first. Exact for a convex
        // shape, which is what an ice cube is.
        //
        // Depth *is* written, which is unusual for blended geometry and is
        // affordable only because these draws are sorted back to front before
        // they are recorded: each one is nearer than everything already in the
        // buffer, so it passes the test it would otherwise have to be excused
        // from. What that buys is whatever is drawn after the scene resolves
        // (the debug shapes), which tests against this depth and has no other
        // way of knowing the glass is there.
        //
        // It also means anything drawn after a blended mesh is occluded by it,
        // which is why particles are recorded in the same pass, interleaved
        // with these draws, rather than after the resolve. The water goes down
        // before any blended mesh in front of it; one that crosses the surface
        // is clipped at it and drawn in two halves, so its depth never hides
        // the water behind it.
        let surface = |cull_mode| PipelineVariantConfig {
            program: ShaderProgram::Surface,
            polygon_mode: vk::PolygonMode::FILL,
            cull_mode,
            depth_write: true,
            blend_mode: BlendMode::Alpha,
            samples,
        };

        let back = factory.create(render_pass, layout, &surface(vk::CullModeFlags::FRONT))?;

        let front = factory.create(render_pass, layout, &surface(vk::CullModeFlags::BACK))?;

        // Light, which hides little or nothing drawn after it.
        let light = |program| PipelineVariantConfig {
            program,
            polygon_mode: vk::PolygonMode::FILL,
            cull_mode: vk::CullModeFlags::NONE,
            depth_write: false,
            blend_mode: BlendMode::Premultiplied,
            samples,
        };
        let force_field = factory.create(render_pass, layout, &light(ShaderProgram::ForceField))?;
        let light_shaft = factory.create(render_pass, layout, &light(ShaderProgram::LightShaft))?;
        let flame = factory.create(render_pass, layout, &light(ShaderProgram::Flame))?;

        Ok(Self {
            target,
            back,
            front,
            force_field,
            light_shaft,
            flame,
        })
    }

    fn all(&self) -> [vk::Pipeline; 5] {
        [
            self.back,
            self.front,
            self.force_field,
            self.light_shaft,
            self.flame,
        ]
    }
}

/// Immutable graphics pipeline configuration and state.
///
/// Owns the render passes, descriptor set layouts, pipeline layout, and the
/// standard set of pipeline variants (opaque, wireframe, transparent).
pub struct GraphicsPipeline {
    /// Standard opaque fill pipeline (back-face culled, depth write, no blend).
    pub opaque: vk::Pipeline,
    /// The same for a surface that burns or has burnt
    /// ([`ShaderProgram::BurningSurface`]).
    pub opaque_burning: vk::Pipeline,
    /// Wireframe pipeline rendering only backfaces (front-face culled).
    pub wireframe_backface: vk::Pipeline,
    /// Alpha-blended pipeline for transparent geometry (no cull, no depth write).
    pub transparent: vk::Pipeline,
    /// What is blended beyond the water, over the scene's samples.
    blended_over_samples: BlendedPipelines,
    /// What is blended over the finished scene.
    blended_over_pixels: BlendedPipelines,
    /// Pipeline layout shared by all standard geometry variants.
    pub layout: vk::PipelineLayout,
    /// Render pass for the opaque HDR scene, multisampled and resolved.
    /// Compatible with the two below, so a pipeline made for one serves all.
    pub scene_renderpass: vk::RenderPass,
    /// Render pass for the scene beyond the water, resolved for the water to
    /// refract and its samples kept.
    pub beyond_water_renderpass: vk::RenderPass,
    /// Render pass that takes up those samples for the water, and resolves
    /// them.
    pub water_renderpass: vk::RenderPass,
    /// Render pass for what is blended over the resolved scene, one sample a
    /// pixel.
    pub blended_renderpass: vk::RenderPass,
    /// Render pass for transparent geometry (loads existing colour + depth read-only).
    pub transparent_renderpass: vk::RenderPass,
    pub scene_ubo_descriptor_set_layout: vk::DescriptorSetLayout,
    pub sampler_descriptor_set_layout: vk::DescriptorSetLayout,
    #[allow(dead_code)]
    factory: PipelineFactory,
    device: Arc<ManagedDevice>,
}

impl GraphicsPipeline {
    /// Create a new graphics pipeline with the given configuration.
    pub fn new(device: Arc<ManagedDevice>, config: &GraphicsPipelineConfig) -> EngineResult<Self> {
        // Create descriptor set layouts
        let scene_ubo_descriptor_set_layout =
            Self::create_ubo_descriptor_layout(&device, config.shadow_sampler)?;
        let sampler_descriptor_set_layout = Self::create_sampler_descriptor_layout(&device)?;

        // Create pipeline layout with push constants for per-object data
        let set_layouts = [
            scene_ubo_descriptor_set_layout,
            sampler_descriptor_set_layout,
        ];

        // Push constants, one range covering both stages:
        // - mat4 model            (offset  0, 64 bytes) — vertex, and fragment,
        //     which reads its rotation to place an object-space grain
        // - vec4 colourOverride   (offset 64, 16 bytes) — fragment
        // - uint surfaceIndex     (offset 80,  4 bytes) — fragment
        // - vec4 clipPlane        (offset 96, 16 bytes) — vertex, where the
        //     water divides a blended mesh that crosses its surface
        //
        // A single range rather than one per stage: two ranges may not declare
        // the same stage, and the fragment block now starts at offset 0.
        //
        // The parameters themselves live in the surface table (set 0, binding
        // 3); only the index travels here. See `rendering::surface_buffer`.
        let push_constant_ranges = [vk::PushConstantRange {
            stage_flags: vk::ShaderStageFlags::VERTEX | vk::ShaderStageFlags::FRAGMENT,
            offset: 0,
            size: GEOMETRY_PUSH_SIZE,
        }];

        let pipeline_layout_create_info = vk::PipelineLayoutCreateInfo::default()
            .set_layouts(&set_layouts)
            .push_constant_ranges(&push_constant_ranges);
        let layout = unsafe {
            device
                .device
                .create_pipeline_layout(&pipeline_layout_create_info, None)
                .map_err(|e| EngineError::Pipeline(format!("layout creation: {:?}", e)))?
        };

        // Create render passes
        let scene_pass = |part| Self::create_scene_render_pass(&device, config, part);
        let scene_renderpass = scene_pass(ScenePart::Whole)?;
        let beyond_water_renderpass = scene_pass(ScenePart::BeyondWater)?;
        let water_renderpass = scene_pass(ScenePart::Water)?;
        let blended_renderpass = Self::create_blended_render_pass(&device, config)?;
        let transparent_renderpass = Self::create_transparent_render_pass(
            &device,
            config.swapchain_format,
            config.depth_format,
        )?;

        // Create pipeline factory and stamp out standard variants
        let factory = PipelineFactory::new(Arc::clone(&device), config.extent)?;

        let solid = |program| PipelineVariantConfig {
            program,
            polygon_mode: vk::PolygonMode::FILL,
            cull_mode: vk::CullModeFlags::BACK,
            depth_write: true,
            blend_mode: BlendMode::Opaque,
            samples: SCENE_SAMPLES,
        };
        let opaque = factory.create(scene_renderpass, layout, &solid(ShaderProgram::Surface))?;
        let opaque_burning = factory.create(
            scene_renderpass,
            layout,
            &solid(ShaderProgram::BurningSurface),
        )?;

        let wireframe_backface = factory.create(
            scene_renderpass,
            layout,
            &PipelineVariantConfig {
                program: ShaderProgram::Surface,
                polygon_mode: vk::PolygonMode::LINE,
                cull_mode: vk::CullModeFlags::FRONT,
                depth_write: true,
                blend_mode: BlendMode::Opaque,
                samples: SCENE_SAMPLES,
            },
        )?;

        let over_samples = BlendedTarget {
            render_pass: scene_renderpass,
            samples: SCENE_SAMPLES,
        };
        let over_pixels = BlendedTarget {
            render_pass: blended_renderpass,
            samples: vk::SampleCountFlags::TYPE_1,
        };
        let blended_over_samples = BlendedPipelines::new(&factory, layout, over_samples)?;
        let blended_over_pixels = BlendedPipelines::new(&factory, layout, over_pixels)?;

        let transparent = factory.create(
            transparent_renderpass,
            layout,
            &PipelineVariantConfig {
                program: ShaderProgram::Surface,
                polygon_mode: vk::PolygonMode::FILL,
                cull_mode: vk::CullModeFlags::NONE,
                depth_write: false,
                blend_mode: BlendMode::Alpha,
                samples: vk::SampleCountFlags::TYPE_1,
            },
        )?;

        Ok(Self {
            opaque,
            opaque_burning,
            wireframe_backface,
            transparent,
            blended_over_samples,
            blended_over_pixels,
            layout,
            scene_renderpass,
            beyond_water_renderpass,
            water_renderpass,
            blended_renderpass,
            transparent_renderpass,
            scene_ubo_descriptor_set_layout,
            sampler_descriptor_set_layout,
            factory,
            device,
        })
    }

    /// What a pipeline of another's has to be made for to blend `over` what is
    /// drawn.
    pub fn blended_target(&self, over: BlendedOver) -> BlendedTarget {
        match over {
            BlendedOver::Samples => self.blended_over_samples.target,
            BlendedOver::Pixels => self.blended_over_pixels.target,
        }
    }

    /// The pipelines that blend scene geometry `over` what is drawn.
    pub fn blended(&self, over: BlendedOver) -> &BlendedPipelines {
        match over {
            BlendedOver::Samples => &self.blended_over_samples,
            BlendedOver::Pixels => &self.blended_over_pixels,
        }
    }

    fn create_ubo_descriptor_layout(
        device: &ManagedDevice,
        shadow_sampler: vk::Sampler,
    ) -> EngineResult<vk::DescriptorSetLayout> {
        // Binding 0: the vertex stage reads the matrices; the fragment stage
        // reads the camera position and sun lighting from the same block.
        // Binding 1: the per-frame point light set, fragment stage only.
        // Binding 2: the sun shadow map, sampled through an immutable
        // comparison sampler (see `GraphicsPipelineConfig::shadow_sampler`).
        // Binding 3: the frame's surface table, indexed by the push constant.
        //   A storage buffer rather than a uniform one because it is sized for
        //   the worst frame rather than for a fixed small count.
        // Binding 4: the shared grain texture, one microstructure atlas for
        //   every material in the scene rather than one per material.
        // Binding 5: the reflection probes, one cube-map array holding every
        //   live probe (see `rendering::reflection`).
        // Binding 6: the frame's stain table (`rendering::stain_buffer`),
        //   read by the terrain's shading.
        // Binding 7: the frame's burn maps (`rendering::burn_buffer`).
        // Binding 8: the noise of flames and charring
        //   (`rendering::fire_noise`).
        let immutable_shadow_sampler = [shadow_sampler];
        let bindings = [
            vk::DescriptorSetLayoutBinding::default()
                .binding(0)
                .descriptor_type(vk::DescriptorType::UNIFORM_BUFFER)
                .descriptor_count(1)
                .stage_flags(vk::ShaderStageFlags::VERTEX | vk::ShaderStageFlags::FRAGMENT),
            vk::DescriptorSetLayoutBinding::default()
                .binding(1)
                .descriptor_type(vk::DescriptorType::UNIFORM_BUFFER)
                .descriptor_count(1)
                .stage_flags(vk::ShaderStageFlags::FRAGMENT),
            vk::DescriptorSetLayoutBinding::default()
                .binding(2)
                .descriptor_type(vk::DescriptorType::COMBINED_IMAGE_SAMPLER)
                .stage_flags(vk::ShaderStageFlags::FRAGMENT)
                // Sets descriptor_count from the slice length, so it must come
                // after any explicit count rather than before it.
                .immutable_samplers(&immutable_shadow_sampler),
            vk::DescriptorSetLayoutBinding::default()
                .binding(3)
                .descriptor_type(vk::DescriptorType::STORAGE_BUFFER)
                .descriptor_count(1)
                .stage_flags(vk::ShaderStageFlags::FRAGMENT),
            vk::DescriptorSetLayoutBinding::default()
                .binding(4)
                .descriptor_type(vk::DescriptorType::COMBINED_IMAGE_SAMPLER)
                .descriptor_count(1)
                .stage_flags(vk::ShaderStageFlags::FRAGMENT),
            vk::DescriptorSetLayoutBinding::default()
                .binding(5)
                .descriptor_type(vk::DescriptorType::COMBINED_IMAGE_SAMPLER)
                .descriptor_count(1)
                .stage_flags(vk::ShaderStageFlags::FRAGMENT),
            vk::DescriptorSetLayoutBinding::default()
                .binding(6)
                .descriptor_type(vk::DescriptorType::STORAGE_BUFFER)
                .descriptor_count(1)
                .stage_flags(vk::ShaderStageFlags::FRAGMENT),
            vk::DescriptorSetLayoutBinding::default()
                .binding(7)
                .descriptor_type(vk::DescriptorType::STORAGE_BUFFER)
                .descriptor_count(1)
                .stage_flags(vk::ShaderStageFlags::FRAGMENT),
            vk::DescriptorSetLayoutBinding::default()
                .binding(8)
                .descriptor_type(vk::DescriptorType::COMBINED_IMAGE_SAMPLER)
                .descriptor_count(1)
                .stage_flags(vk::ShaderStageFlags::FRAGMENT),
        ];

        let create_info = vk::DescriptorSetLayoutCreateInfo::default().bindings(&bindings);

        unsafe {
            device
                .device
                .create_descriptor_set_layout(&create_info, None)
                .map_err(|e| EngineError::Descriptor(format!("UBO layout creation: {:?}", e)))
        }
    }

    fn create_sampler_descriptor_layout(
        device: &ManagedDevice,
    ) -> EngineResult<vk::DescriptorSetLayout> {
        let bindings = [vk::DescriptorSetLayoutBinding::default()
            .binding(0)
            .descriptor_type(vk::DescriptorType::COMBINED_IMAGE_SAMPLER)
            .descriptor_count(1)
            .stage_flags(vk::ShaderStageFlags::FRAGMENT)];

        let create_info = vk::DescriptorSetLayoutCreateInfo::default().bindings(&bindings);

        unsafe {
            device
                .device
                .create_descriptor_set_layout(&create_info, None)
                .map_err(|e| EngineError::Descriptor(format!("sampler layout creation: {:?}", e)))
        }
    }

    /// Render pass for the `part` of the scene that is drawn with several
    /// samples a pixel.
    ///
    /// Drawn with [`SCENE_SAMPLES`] a pixel, and resolved as the pass ends:
    /// colour to the samples' mean, depth to the farthest of them. The farthest,
    /// so that where the edge of something is seen against what lies beyond,
    /// what reads the depth finds what lies beyond: the water would otherwise
    /// take the edge for ground right behind its surface and thin out there.
    ///
    /// The three parts differ in nothing but how attachments are loaded, stored
    /// and laid out, which is what makes them compatible: one pipeline and one
    /// framebuffer layout serve them all.
    fn create_scene_render_pass(
        device: &ManagedDevice,
        config: &GraphicsPipelineConfig,
        part: ScenePart,
    ) -> EngineResult<vk::RenderPass> {
        let colour_layout = vk::ImageLayout::COLOR_ATTACHMENT_OPTIMAL;
        let depth_layout = vk::ImageLayout::DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
        let sampled_layout = vk::ImageLayout::SHADER_READ_ONLY_OPTIMAL;
        let (load_op, store_op) = match part {
            ScenePart::Whole => (
                vk::AttachmentLoadOp::CLEAR,
                vk::AttachmentStoreOp::DONT_CARE,
            ),
            ScenePart::BeyondWater => (vk::AttachmentLoadOp::CLEAR, vk::AttachmentStoreOp::STORE),
            ScenePart::Water => (vk::AttachmentLoadOp::LOAD, vk::AttachmentStoreOp::DONT_CARE),
        };
        let samples = |format, layout| {
            vk::AttachmentDescription2::default()
                .format(format)
                .samples(SCENE_SAMPLES)
                .load_op(load_op)
                .store_op(store_op)
                .initial_layout(match part {
                    ScenePart::Whole | ScenePart::BeyondWater => vk::ImageLayout::UNDEFINED,
                    ScenePart::Water => layout,
                })
                .final_layout(layout)
        };
        let resolved = |format, layout| {
            vk::AttachmentDescription2::default()
                .format(format)
                .samples(vk::SampleCountFlags::TYPE_1)
                .load_op(vk::AttachmentLoadOp::DONT_CARE)
                .store_op(vk::AttachmentStoreOp::STORE)
                .initial_layout(vk::ImageLayout::UNDEFINED)
                .final_layout(layout)
        };
        // The water samples the depth beyond it; the passes after the scene
        // test against the whole's.
        let resolved_depth_layout = match part {
            ScenePart::BeyondWater => sampled_layout,
            ScenePart::Whole | ScenePart::Water => depth_layout,
        };
        let attachments = [
            samples(config.scene_color_format, colour_layout),
            samples(config.depth_format, depth_layout),
            resolved(config.scene_color_format, sampled_layout),
            resolved(config.depth_format, resolved_depth_layout),
        ];
        let reference = |attachment, layout, aspect| {
            vk::AttachmentReference2::default()
                .attachment(attachment)
                .layout(layout)
                .aspect_mask(aspect)
        };
        let colour = [reference(0, colour_layout, vk::ImageAspectFlags::COLOR)];
        let depth = reference(1, depth_layout, vk::ImageAspectFlags::DEPTH);
        let resolved_colour = [reference(2, colour_layout, vk::ImageAspectFlags::COLOR)];
        let resolved_depth = reference(3, depth_layout, vk::ImageAspectFlags::DEPTH);
        let mut depth_resolve = vk::SubpassDescriptionDepthStencilResolve::default()
            .depth_resolve_mode(device.farthest_depth_resolve)
            .stencil_resolve_mode(vk::ResolveModeFlags::NONE)
            .depth_stencil_resolve_attachment(&resolved_depth);
        let subpass = vk::SubpassDescription2::default()
            .pipeline_bind_point(vk::PipelineBindPoint::GRAPHICS)
            .color_attachments(&colour)
            .resolve_attachments(&resolved_colour)
            .depth_stencil_attachment(&depth)
            .push_next(&mut depth_resolve);

        // Before it, the previous frame may still be on the GPU, drawing into
        // these same targets, sampling them, or testing against the depth in
        // its transparent pass; or this is the water's part, and loads what
        // the part beyond it stored. After it, the water or the post chain
        // samples what was resolved. Both resolves, the depth's too, are
        // colour output.
        let written = vk::AccessFlags::COLOR_ATTACHMENT_WRITE
            | vk::AccessFlags::DEPTH_STENCIL_ATTACHMENT_WRITE;
        let attachment_stages = vk::PipelineStageFlags::COLOR_ATTACHMENT_OUTPUT
            | vk::PipelineStageFlags::EARLY_FRAGMENT_TESTS
            | vk::PipelineStageFlags::LATE_FRAGMENT_TESTS;
        let shading = vk::PipelineStageFlags::FRAGMENT_SHADER;
        let attached = written
            | vk::AccessFlags::COLOR_ATTACHMENT_READ
            | vk::AccessFlags::DEPTH_STENCIL_ATTACHMENT_READ;
        let dependencies = [
            vk::SubpassDependency2::default()
                .src_subpass(vk::SUBPASS_EXTERNAL)
                .dst_subpass(0)
                .src_stage_mask(attachment_stages | shading)
                .src_access_mask(written)
                .dst_stage_mask(attachment_stages)
                .dst_access_mask(attached),
            vk::SubpassDependency2::default()
                .src_subpass(0)
                .dst_subpass(vk::SUBPASS_EXTERNAL)
                .src_stage_mask(attachment_stages)
                .src_access_mask(written)
                .dst_stage_mask(attachment_stages | shading)
                .dst_access_mask(attached | vk::AccessFlags::SHADER_READ),
        ];

        let create_info = vk::RenderPassCreateInfo2::default()
            .attachments(&attachments)
            .subpasses(std::slice::from_ref(&subpass))
            .dependencies(&dependencies);
        unsafe { device.render_pass2.create_render_pass2(&create_info, None) }
            .map_err(|e| EngineError::RenderPass(format!("scene ({part:?}) creation: {e:?}")))
    }

    /// Render pass for what is blended over the resolved scene (glass, fields,
    /// particles).
    ///
    /// The colour attachment transitions to `SHADER_READ_ONLY_OPTIMAL` at the
    /// end, ready to be sampled by the post-processing resolve. Depth is
    /// stored: the passes after the resolve read it.
    fn create_blended_render_pass(
        device: &ManagedDevice,
        config: &GraphicsPipelineConfig,
    ) -> EngineResult<vk::RenderPass> {
        let load_op = vk::AttachmentLoadOp::LOAD;
        let attachments = [
            vk::AttachmentDescription {
                format: config.scene_color_format,
                samples: vk::SampleCountFlags::TYPE_1,
                load_op,
                store_op: vk::AttachmentStoreOp::STORE,
                initial_layout: vk::ImageLayout::SHADER_READ_ONLY_OPTIMAL,
                final_layout: vk::ImageLayout::SHADER_READ_ONLY_OPTIMAL,
                ..Default::default()
            },
            vk::AttachmentDescription {
                format: config.depth_format,
                samples: vk::SampleCountFlags::TYPE_1,
                load_op,
                store_op: vk::AttachmentStoreOp::STORE,
                initial_layout: vk::ImageLayout::DEPTH_STENCIL_ATTACHMENT_OPTIMAL,
                final_layout: vk::ImageLayout::DEPTH_STENCIL_ATTACHMENT_OPTIMAL,
                ..Default::default()
            },
        ];

        let color_refs = [vk::AttachmentReference {
            attachment: 0,
            layout: vk::ImageLayout::COLOR_ATTACHMENT_OPTIMAL,
        }];

        let depth_ref = vk::AttachmentReference {
            attachment: 1,
            layout: vk::ImageLayout::DEPTH_STENCIL_ATTACHMENT_OPTIMAL,
        };

        // Follows the scene pass's resolves, whose depth is written as colour
        // output; the post chain samples the colour after it.
        let attachment_stages = vk::PipelineStageFlags::COLOR_ATTACHMENT_OUTPUT
            | vk::PipelineStageFlags::EARLY_FRAGMENT_TESTS
            | vk::PipelineStageFlags::LATE_FRAGMENT_TESTS;
        let written = vk::AccessFlags::COLOR_ATTACHMENT_WRITE
            | vk::AccessFlags::DEPTH_STENCIL_ATTACHMENT_WRITE;
        let attached = written
            | vk::AccessFlags::COLOR_ATTACHMENT_READ
            | vk::AccessFlags::DEPTH_STENCIL_ATTACHMENT_READ;
        let dependencies = [
            vk::SubpassDependency {
                src_subpass: vk::SUBPASS_EXTERNAL,
                dst_subpass: 0,
                src_stage_mask: attachment_stages,
                src_access_mask: written,
                dst_stage_mask: attachment_stages,
                dst_access_mask: attached,
                ..Default::default()
            },
            vk::SubpassDependency {
                src_subpass: 0,
                dst_subpass: vk::SUBPASS_EXTERNAL,
                src_stage_mask: attachment_stages,
                src_access_mask: written,
                dst_stage_mask: attachment_stages | vk::PipelineStageFlags::FRAGMENT_SHADER,
                dst_access_mask: attached | vk::AccessFlags::SHADER_READ,
                ..Default::default()
            },
        ];

        let subpass = vk::SubpassDescription::default()
            .color_attachments(&color_refs)
            .depth_stencil_attachment(&depth_ref)
            .pipeline_bind_point(vk::PipelineBindPoint::GRAPHICS);

        let create_info = vk::RenderPassCreateInfo::default()
            .attachments(&attachments)
            .subpasses(std::slice::from_ref(&subpass))
            .dependencies(&dependencies);

        unsafe {
            device
                .device
                .create_render_pass(&create_info, None)
                .map_err(|e| EngineError::RenderPass(format!("blended creation: {:?}", e)))
        }
    }

    /// Render pass for what is composited after the HDR resolve (the debug
    /// shapes, the overlay).
    ///
    /// Writes to the swapchain image (loaded from the blit of the scene pass).
    /// Depth is loaded from the scene pass as a read-only depth-stencil
    /// attachment.
    pub fn create_transparent_render_pass(
        device: &ManagedDevice,
        color_format: vk::Format,
        depth_format: vk::Format,
    ) -> EngineResult<vk::RenderPass> {
        let attachments = [
            vk::AttachmentDescription {
                format: color_format,
                samples: vk::SampleCountFlags::TYPE_1,
                load_op: vk::AttachmentLoadOp::LOAD,
                store_op: vk::AttachmentStoreOp::STORE,
                initial_layout: vk::ImageLayout::COLOR_ATTACHMENT_OPTIMAL,
                // Stays a colour attachment: the bloom overlay pass runs after
                // this one and is what finally transitions to PRESENT_SRC_KHR.
                final_layout: vk::ImageLayout::COLOR_ATTACHMENT_OPTIMAL,
                ..Default::default()
            },
            vk::AttachmentDescription {
                format: depth_format,
                samples: vk::SampleCountFlags::TYPE_1,
                load_op: vk::AttachmentLoadOp::LOAD,
                store_op: vk::AttachmentStoreOp::DONT_CARE,
                initial_layout: vk::ImageLayout::DEPTH_STENCIL_ATTACHMENT_OPTIMAL,
                final_layout: vk::ImageLayout::DEPTH_STENCIL_ATTACHMENT_OPTIMAL,
                ..Default::default()
            },
        ];

        let color_refs = [vk::AttachmentReference {
            attachment: 0,
            layout: vk::ImageLayout::COLOR_ATTACHMENT_OPTIMAL,
        }];

        let depth_ref = vk::AttachmentReference {
            attachment: 1,
            layout: vk::ImageLayout::DEPTH_STENCIL_READ_ONLY_OPTIMAL,
        };

        // Depth goes read-only for this pass and back afterwards, and both
        // layout transitions are writes: the first must follow the scene
        // pass's depth writes, and the next frame's scene pass must follow
        // the second.
        let depth_stages = vk::PipelineStageFlags::EARLY_FRAGMENT_TESTS
            | vk::PipelineStageFlags::LATE_FRAGMENT_TESTS;
        let dependencies = [
            vk::SubpassDependency {
                src_subpass: vk::SUBPASS_EXTERNAL,
                dst_subpass: 0,
                src_stage_mask: vk::PipelineStageFlags::COLOR_ATTACHMENT_OUTPUT
                    | vk::PipelineStageFlags::TRANSFER
                    | vk::PipelineStageFlags::LATE_FRAGMENT_TESTS,
                src_access_mask: vk::AccessFlags::DEPTH_STENCIL_ATTACHMENT_WRITE,
                dst_stage_mask: vk::PipelineStageFlags::COLOR_ATTACHMENT_OUTPUT
                    | vk::PipelineStageFlags::FRAGMENT_SHADER
                    | vk::PipelineStageFlags::EARLY_FRAGMENT_TESTS,
                dst_access_mask: vk::AccessFlags::COLOR_ATTACHMENT_WRITE
                    | vk::AccessFlags::DEPTH_STENCIL_ATTACHMENT_READ,
                ..Default::default()
            },
            vk::SubpassDependency {
                src_subpass: 0,
                dst_subpass: vk::SUBPASS_EXTERNAL,
                src_stage_mask: vk::PipelineStageFlags::COLOR_ATTACHMENT_OUTPUT | depth_stages,
                // Discarding depth at the end of the pass is a store, and so a
                // write the transition back must follow.
                src_access_mask: vk::AccessFlags::COLOR_ATTACHMENT_WRITE
                    | vk::AccessFlags::DEPTH_STENCIL_ATTACHMENT_WRITE,
                dst_stage_mask: vk::PipelineStageFlags::COLOR_ATTACHMENT_OUTPUT
                    | vk::PipelineStageFlags::FRAGMENT_SHADER
                    | depth_stages,
                dst_access_mask: vk::AccessFlags::COLOR_ATTACHMENT_READ
                    | vk::AccessFlags::COLOR_ATTACHMENT_WRITE
                    | vk::AccessFlags::SHADER_READ
                    | vk::AccessFlags::DEPTH_STENCIL_ATTACHMENT_READ
                    | vk::AccessFlags::DEPTH_STENCIL_ATTACHMENT_WRITE,
                ..Default::default()
            },
        ];

        let subpass = vk::SubpassDescription::default()
            .color_attachments(&color_refs)
            .depth_stencil_attachment(&depth_ref)
            .pipeline_bind_point(vk::PipelineBindPoint::GRAPHICS);

        let create_info = vk::RenderPassCreateInfo::default()
            .attachments(&attachments)
            .subpasses(std::slice::from_ref(&subpass))
            .dependencies(&dependencies);

        unsafe {
            device
                .device
                .create_render_pass(&create_info, None)
                .map_err(|e| EngineError::RenderPass(format!("transparent pass creation: {:?}", e)))
        }
    }
}

impl Drop for GraphicsPipeline {
    fn drop(&mut self) {
        unsafe {
            log::debug!("GraphicsPipeline::drop - cleaning up pipeline resources");

            self.device.device.destroy_pipeline(self.opaque, None);
            self.device
                .device
                .destroy_pipeline(self.opaque_burning, None);
            self.device
                .device
                .destroy_pipeline(self.wireframe_backface, None);
            self.device.device.destroy_pipeline(self.transparent, None);
            for blended in [&self.blended_over_samples, &self.blended_over_pixels] {
                for pipeline in blended.all() {
                    self.device.device.destroy_pipeline(pipeline, None);
                }
            }
            self.device
                .device
                .destroy_pipeline_layout(self.layout, None);
            self.device
                .device
                .destroy_render_pass(self.scene_renderpass, None);
            self.device
                .device
                .destroy_render_pass(self.beyond_water_renderpass, None);
            self.device
                .device
                .destroy_render_pass(self.water_renderpass, None);
            self.device
                .device
                .destroy_render_pass(self.blended_renderpass, None);
            self.device
                .device
                .destroy_render_pass(self.transparent_renderpass, None);
            self.device
                .device
                .destroy_descriptor_set_layout(self.scene_ubo_descriptor_set_layout, None);
            self.device
                .device
                .destroy_descriptor_set_layout(self.sampler_descriptor_set_layout, None);
            // PipelineFactory Drop handles shader module cleanup
        }
    }
}
