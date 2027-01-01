//! Rendering module: Vulkan-based graphics pipeline and resources.

pub mod burn_buffer;
pub mod camera;
pub mod carving;
pub mod colour;
pub mod compute;
pub mod debug_render;
pub mod deletion_queue;
pub mod descriptors;
pub mod detail;
pub mod device_image;
pub mod draw_request;
pub mod engraving;
pub mod fire_noise;
pub mod frame;
pub mod geometry_draw;
#[cfg(test)]
pub mod glsl;
pub mod grain;
pub mod in_flight;
pub mod material;
pub mod mesh_source;
pub mod overlay;
pub mod painting;
pub mod pattern;
pub mod physical_finish;
pub mod pipeline;
pub mod post;
pub mod profile;
pub mod reflection;
pub mod renderer;
pub mod resident;
pub mod shaders;
pub mod shadow;
pub mod sky;
pub mod stain_buffer;
pub mod substance;
pub mod surface_buffer;
pub mod surface_source;
pub mod target;
pub mod texture;
pub mod transparency;
pub mod triplanar;
pub mod typeface;
pub mod vertex;
pub mod view_volume;
pub mod viewport;
pub mod visual_bench;
pub mod water;

// Re-export commonly used types
pub use colour::Colour;
