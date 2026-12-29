//! The images and framebuffers a frame is drawn into.
//!
//! Built on top of whatever `FrameOutput` provides, and identical either way:
//! the HDR scene target, the depth buffer and the framebuffers do not care
//! whether the final image ends up on a screen or in a file.

use std::sync::Arc;

use ash::vk;

use crate::core::device::ManagedDevice;
use crate::core::error::{EngineError, EngineResult};
use crate::core::vulkan_context::VulkanContext;
use crate::rendering::target::images::{ColorTarget, DepthBuffer, MultisampledTarget};
use crate::rendering::target::output::FrameOutput;
use crate::rendering::target::refraction::RefractionTarget;

/// Depth format used by both render passes. 32-bit: the water reads the
/// ground's depth below its surface from it to the pixel, which 16 bits
/// resolve only to centimetres a few metres out.
pub const DEPTH_FORMAT: vk::Format = vk::Format::D32_SFLOAT;

/// How many samples a pixel the scene is drawn with, so its edges and what is
/// thinner than a pixel are smooth. Every Vulkan device can do four.
pub const SCENE_SAMPLES: vk::SampleCountFlags = vk::SampleCountFlags::TYPE_4;

/// What geometry is drawn into.
///
/// One set, shared by every frame in flight: these are written and read only
/// by the GPU, and consecutive frames take turns with them in submission
/// order, kept apart by the render passes' external dependencies.
pub struct FrameTargets {
    pub extent: vk::Extent2D,

    /// The scene, before its samples are resolved into `color_target` and
    /// `depth_buffer`.
    pub multisampled_color: MultisampledTarget,
    pub multisampled_depth: MultisampledTarget,

    /// Offscreen HDR colour target for the scene passes. Resolved to the output
    /// image by the post-processing chain between passes.
    pub color_target: ColorTarget,

    /// Depth buffer shared by both render passes.
    pub depth_buffer: DepthBuffer,

    /// The scene beyond the water, for the water to refract.
    pub refraction: RefractionTarget,

    /// Framebuffer for the scene pass that finishes the scene: the
    /// multisampled targets, resolved into the colour target and the depth
    /// buffer.
    pub scene_framebuffer: vk::Framebuffer,

    /// Framebuffer for the scene beyond the water: the same samples, resolved
    /// into `refraction`.
    pub beyond_water_framebuffer: vk::Framebuffer,

    /// Framebuffer for what is blended over the resolved scene: the colour
    /// target and the depth buffer.
    pub blended_framebuffer: vk::Framebuffer,

    /// One per output image, for the transparent render pass.
    pub transparent_framebuffers: Vec<vk::Framebuffer>,

    device: Arc<ManagedDevice>,
}

impl FrameTargets {
    pub fn new(
        vulkan_context: &VulkanContext,
        output: &dyn FrameOutput,
        scene_renderpass: vk::RenderPass,
        blended_renderpass: vk::RenderPass,
        transparent_renderpass: vk::RenderPass,
        scene_color_format: vk::Format,
    ) -> EngineResult<Self> {
        let device = Arc::clone(&vulkan_context.device);
        let extent = output.extent();

        // The scene target is HDR, not the output format: the post-processing
        // resolve tonemaps it down to the displayable range.
        let color_target = ColorTarget::new(vulkan_context, extent, scene_color_format)?;
        let depth_buffer = DepthBuffer::new(vulkan_context, extent, DEPTH_FORMAT)?;
        let refraction =
            RefractionTarget::new(vulkan_context, extent, scene_color_format, DEPTH_FORMAT)?;

        let multisampled_color =
            MultisampledTarget::colour(vulkan_context, extent, scene_color_format, SCENE_SAMPLES)?;
        let multisampled_depth =
            MultisampledTarget::depth(vulkan_context, extent, DEPTH_FORMAT, SCENE_SAMPLES)?;

        let framebuffer = |render_pass, attachments: &[vk::ImageView]| {
            let info = vk::FramebufferCreateInfo::default()
                .render_pass(render_pass)
                .attachments(attachments)
                .width(extent.width)
                .height(extent.height)
                .layers(1);
            unsafe { device.device.create_framebuffer(&info, None) }
        };
        let resolving_into = |colour, depth| {
            let samples = [
                multisampled_color.view.handle(),
                multisampled_depth.view.handle(),
            ];
            framebuffer(scene_renderpass, &[samples[0], samples[1], colour, depth])
                .map_err(|e| EngineError::Framebuffer(format!("scene creation: {:?}", e)))
        };
        let resolved = [color_target.view.handle(), depth_buffer.view.handle()];
        let scene_framebuffer = resolving_into(resolved[0], resolved[1])?;
        let beyond_water_framebuffer =
            resolving_into(refraction.colour_view(), refraction.depth_view())?;
        let blended_framebuffer = framebuffer(blended_renderpass, &resolved)
            .map_err(|e| EngineError::Framebuffer(format!("blended creation: {:?}", e)))?;

        let transparent_framebuffers = output
            .image_views()
            .iter()
            .map(|&view| framebuffer(transparent_renderpass, &[view, depth_buffer.view.handle()]))
            .collect::<Result<Vec<_>, _>>()
            .map_err(|e| EngineError::Framebuffer(format!("transparent creation: {:?}", e)))?;

        Ok(Self {
            extent,
            multisampled_color,
            multisampled_depth,
            color_target,
            depth_buffer,
            refraction,
            scene_framebuffer,
            beyond_water_framebuffer,
            blended_framebuffer,
            transparent_framebuffers,
            device,
        })
    }
}

impl Drop for FrameTargets {
    fn drop(&mut self) {
        unsafe {
            self.device
                .device
                .destroy_framebuffer(self.scene_framebuffer, None);
            self.device
                .device
                .destroy_framebuffer(self.beyond_water_framebuffer, None);
            self.device
                .device
                .destroy_framebuffer(self.blended_framebuffer, None);
            for &fb in &self.transparent_framebuffers {
                self.device.device.destroy_framebuffer(fb, None);
            }
        }
    }
}
