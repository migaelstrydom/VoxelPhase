//! The scene beyond the water, for the water to refract and to measure its
//! depth against.
//!
//! The water is drawn into the scene target it reads, so it cannot sample that
//! target directly. The scene pass is ended once everything beyond the water
//! is down and resolved into here, its samples kept, and a pass that loads
//! them takes the scene up again:
//!
//! ```text
//!   scene beyond the water ──resolve──▶ RefractionTarget ──sampled by──▶ water
//!        │                                                                │
//!        └─samples kept─▶ the water and what is this side of it ◀─────────┘
//! ```
//!
//! One shared by every frame in flight, like the other targets: the scene
//! pass's external dependency waits for an earlier frame's water to finish
//! reading it.

use ash::vk;

use crate::core::error::EngineResult;
use crate::core::vulkan_context::VulkanContext;
use crate::rendering::target::images::{ColorTarget, DepthBuffer};

/// The colour and depth of the scene beyond the water, one sample a pixel.
pub struct RefractionTarget {
    colour: ColorTarget,
    depth: DepthBuffer,
}

impl RefractionTarget {
    pub fn new(
        vulkan_context: &VulkanContext,
        extent: vk::Extent2D,
        colour_format: vk::Format,
        depth_format: vk::Format,
    ) -> EngineResult<Self> {
        let colour_usage = vk::ImageUsageFlags::COLOR_ATTACHMENT | vk::ImageUsageFlags::SAMPLED;
        Ok(Self {
            colour: ColorTarget::with_usage(vulkan_context, extent, colour_format, colour_usage)?,
            depth: DepthBuffer::new(vulkan_context, extent, depth_format)?,
        })
    }

    pub fn colour_view(&self) -> vk::ImageView {
        self.colour.view.handle()
    }

    pub fn depth_view(&self) -> vk::ImageView {
        self.depth.view.handle()
    }
}
