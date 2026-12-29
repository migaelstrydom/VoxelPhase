//! Particle rendering module.
//!
//! Renders particles as camera-facing billboards using instanced geometry.
//!
//! Particles are blended scene geometry, so they are drawn in the scene pass
//! alongside glass and ice rather than after the HDR resolve, and recording is
//! split in two to let the renderer interleave them with that geometry:
//!
//! ```text
//!   prepare ──▶ sorted far-to-near, uploaded ──▶ bind ──▶ draw_range × n
//! ```
//!
//! `prepare` orders the whole pool once; the renderer then asks
//! [`ParticleRenderer::count_beyond`] where a blended mesh falls in that order
//! and emits the particles behind it before recording the mesh.
//!
//! The scene's water divides the order in two. Particles beyond the surface
//! are drawn before the water, which refracts them, and the rest after it:
//!
//! ```text
//!   draw order: [ beyond the water, far → near | near side, far → near ]
//!                0                   beyond_water_end()                 len
//! ```
//!
//! Drawing into the scene target means the composite's exposure and tonemap now
//! stand between a particle and the screen. The shader takes that into account
//! (see `particle.frag`) so that what an effect resolves to is what it resolved
//! to when it was tuned.

use std::sync::Arc;

use ash::vk;
use nalgebra::{Matrix4, Vector2, Vector3, Vector4};

use crate::core::device::ManagedDevice;
use crate::core::error::EngineResult;
use crate::core::vulkan_context::VulkanContext;
use crate::rendering::in_flight::{FrameSlot, PerFrame, StreamedMesh};
use crate::rendering::pipeline::{BlendedOver, GraphicsPipeline};

use super::particle::{Particle, ParticlePool};
use super::pipeline::ParticlePipeline;
use super::vertex::ParticleVertex;

/// Maximum particles that can be rendered in a single draw call.
const MAX_PARTICLES: usize = 10000;

/// Particle renderer for visual effects.
///
/// Renders particles as camera-facing billboards using a dedicated pipeline
/// with additive blending.
pub struct ParticleRenderer {
    device: Arc<ManagedDevice>,
    /// Draws what is beyond the water, over the scene's samples.
    over_samples: ParticlePipeline,
    /// Draws the rest, over the finished scene.
    over_pixels: ParticlePipeline,
    /// Billboard buffers, one pair per frame in flight.
    meshes: PerFrame<StreamedMesh>,
    /// The frame being recorded, as [`Self::begin_frame`] was told.
    slot: FrameSlot,
    /// Particle indices ordered far-to-near for this frame, paired with the
    /// squared distance from the camera that ordered them. Kept between frames
    /// so the sort does not allocate every time.
    draw_order: Vec<(f32, usize)>,
    /// Where the particles beyond the water end in `draw_order`.
    beyond_end: usize,
    /// The near-side half of `draw_order` while it is partitioned, kept so
    /// the partition does not allocate.
    partition_scratch: Vec<(f32, usize)>,
    /// This frame's billboard vertices, kept so they do not allocate.
    vertices: Vec<ParticleVertex>,

    /// View and projection matrices `prepare` was given, pushed at bind time.
    matrices: Option<(Matrix4<f32>, Matrix4<f32>)>,
}

impl ParticleRenderer {
    /// Create a new particle renderer.
    pub fn new(vulkan_context: Arc<VulkanContext>, scene: &GraphicsPipeline) -> EngineResult<Self> {
        let device = Arc::clone(&vulkan_context.device);

        let pipeline =
            |over| ParticlePipeline::new(Arc::clone(&device), scene.blended_target(over));
        let over_samples = pipeline(BlendedOver::Samples)?;
        let over_pixels = pipeline(BlendedOver::Pixels)?;

        // Buffer sizes for MAX_PARTICLES quads (4 verts, 6 indices each)
        let vertex_buffer_size =
            (MAX_PARTICLES * 4 * std::mem::size_of::<ParticleVertex>()) as vk::DeviceSize;
        let index_buffer_size = (MAX_PARTICLES * 6 * std::mem::size_of::<u32>()) as vk::DeviceSize;

        // Every particle is a quad of two triangles, 0-1-2 and 0-2-3, and the
        // quads are laid down in draw order, so the indices never change.
        let quad_indices: Vec<u32> = (0..MAX_PARTICLES as u32)
            .flat_map(|quad| {
                let base = quad * 4;
                [base, base + 1, base + 2, base, base + 2, base + 3]
            })
            .collect();
        let meshes = PerFrame::try_new(|_| {
            let mesh = StreamedMesh::new(&device, vertex_buffer_size, index_buffer_size)?;
            mesh.upload_indices(&quad_indices)?;
            Ok(mesh)
        })?;

        Ok(Self {
            device,
            over_samples,
            over_pixels,
            meshes,
            slot: FrameSlot::default(),
            draw_order: Vec::with_capacity(MAX_PARTICLES),
            beyond_end: 0,
            partition_scratch: Vec::with_capacity(MAX_PARTICLES),
            vertices: Vec::with_capacity(MAX_PARTICLES * 4),
            matrices: None,
        })
    }

    /// Drop last frame's prepared particles.
    ///
    /// Called from the renderer's own `begin_frame`, so a frame that never
    /// submits a pool — a tool that drives the renderer without particles —
    /// records nothing rather than replaying the last order it was given.
    pub fn begin_frame(&mut self, slot: FrameSlot) {
        self.slot = slot;
        self.draw_order.clear();
        self.beyond_end = 0;
        self.matrices = None;
    }

    /// Sort the frame's particles far to near, those `beyond` the water first,
    /// and upload their billboards.
    ///
    /// Records nothing. Call once per frame before the scene pass begins
    /// recording blended geometry; [`Self::bind`] and [`Self::draw_range`] then
    /// emit whatever slices of this stream the interleaving asks for.
    ///
    /// Returns the number of particles prepared, which is the pool's count
    /// capped at [`MAX_PARTICLES`].
    pub fn prepare(
        &mut self,
        pool: &ParticlePool,
        view_matrix: &Matrix4<f32>,
        proj_matrix: &Matrix4<f32>,
        camera_pos: &Vector3<f32>,
        beyond: impl Fn(&Vector3<f32>) -> bool,
    ) -> EngineResult<usize> {
        self.draw_order.clear();
        self.beyond_end = 0;
        self.matrices = None;

        if pool.is_empty() {
            return Ok(0);
        }

        let particles = pool.particles();
        sort_far_to_near(particles, camera_pos, &mut self.draw_order);
        self.beyond_end = partition_stable(
            &mut self.draw_order,
            &mut self.partition_scratch,
            |&(_, index)| beyond(&particles[index].position),
        );
        let particle_count = self.draw_order.len();

        // Generate billboard vertices for each particle
        let vertices = &mut self.vertices;
        vertices.clear();

        // Billboard corner offsets
        let corners = [
            Vector2::new(-1.0, -1.0), // Bottom-left
            Vector2::new(1.0, -1.0),  // Bottom-right
            Vector2::new(1.0, 1.0),   // Top-right
            Vector2::new(-1.0, 1.0),  // Top-left
        ];

        for &(_, particle_index) in &self.draw_order {
            let particle = &particles[particle_index];
            let life_normalized = particle.normalized_age();
            let motion = particle.velocity * particle.stretch;
            let shape = Vector4::new(
                particle.angle,
                particle.additive,
                particle.billow,
                particle.seed,
            );
            let size = particle.drawn_size();
            let form = Vector2::new(particle.silhouette.code(), particle.flutter);

            // Create 4 vertices for this particle's billboard
            for corner in &corners {
                vertices.push(ParticleVertex {
                    center: particle.position,
                    corner: *corner,
                    size,
                    color: particle.colour,
                    life: life_normalized,
                    motion,
                    shape,
                    form,
                });
            }
        }

        self.meshes[self.slot].upload_vertices(vertices)?;

        self.matrices = Some((*view_matrix, *proj_matrix));

        Ok(particle_count)
    }

    /// Whether `prepare` left any particles to draw this frame.
    pub fn is_empty(&self) -> bool {
        self.draw_order.is_empty()
    }

    /// Where the particles beyond the water end in the draw order, and the
    /// rest begin.
    pub fn beyond_water_end(&self) -> usize {
        self.beyond_end
    }

    /// The end of the draw order.
    pub fn len(&self) -> usize {
        self.draw_order.len()
    }

    /// Of the prepared particles in `range` of the draw order, the index just
    /// past those at or beyond `distance_sq` from the camera — that is, where
    /// the stretch that must be recorded before something at that distance
    /// ends.
    ///
    /// Each side of the water is ordered far to near, so this is a binary
    /// search on a descending key rather than a scan.
    pub fn count_beyond(&self, range: std::ops::Range<usize>, distance_sq: f32) -> usize {
        let start = range.start;
        start + self.draw_order[range].partition_point(|&(key, _)| key >= distance_sq)
    }

    /// Bind the particle pipeline and this frame's buffers and matrices.
    ///
    /// Call once before the first [`Self::draw_range`], and again after any
    /// other pipeline has been bound in between.
    pub fn bind(&self, cb: vk::CommandBuffer, exposure: f32, over: BlendedOver) {
        let pipeline = match over {
            BlendedOver::Samples => &self.over_samples,
            BlendedOver::Pixels => &self.over_pixels,
        };
        let Some((view_matrix, proj_matrix)) = self.matrices else {
            return;
        };

        unsafe {
            self.device.device.cmd_bind_pipeline(
                cb,
                vk::PipelineBindPoint::GRAPHICS,
                pipeline.pipeline(),
            );

            // Push view and projection matrices
            let view_bytes: &[u8] = bytemuck_cast_slice(view_matrix.as_slice());
            let proj_bytes: &[u8] = bytemuck_cast_slice(proj_matrix.as_slice());

            let mut push_data = [0u8; 128];
            push_data[0..64].copy_from_slice(view_bytes);
            push_data[64..128].copy_from_slice(proj_bytes);

            self.device.device.cmd_push_constants(
                cb,
                pipeline.layout(),
                vk::ShaderStageFlags::VERTEX,
                0,
                &push_data,
            );

            self.device.device.cmd_push_constants(
                cb,
                pipeline.layout(),
                vk::ShaderStageFlags::FRAGMENT,
                128,
                &exposure.to_ne_bytes(),
            );

            self.meshes[self.slot].bind(&self.device.device, cb);
        }
    }

    /// Draw the prepared particles in `first..end`, indices into the far-to-near
    /// draw order. An empty or out-of-range slice records nothing.
    pub fn draw_range(&self, cb: vk::CommandBuffer, first: usize, end: usize) {
        let end = end.min(self.draw_order.len());
        if first >= end {
            return;
        }

        // Six indices per particle, laid down in draw order by `prepare`, so a
        // contiguous slice of the order is a contiguous slice of the buffer.
        const INDICES_PER_PARTICLE: u32 = 6;
        let first_index = first as u32 * INDICES_PER_PARTICLE;
        let index_count = (end - first) as u32 * INDICES_PER_PARTICLE;

        unsafe {
            self.device
                .device
                .cmd_draw_indexed(cb, index_count, 1, first_index, 0, 0);
        }
    }
}

/// Fill `draw_order` with particle indices, furthest from the camera first.
///
/// Blended particles composite in draw order, so an unsorted pool lets a
/// near smoke puff be drawn before a far one and darken it — visible as
/// patches of a cloud flickering as the camera moves. Sorting by distance
/// is O(n log n) on a few thousand floats, which is cheaper than any of the
/// alternatives that avoid the problem in the blend state.
///
/// Distance from the camera rather than view-space depth because the same
/// key orders the blended geometry these draws are interleaved with; two
/// streams sorted by different measures of "far" cannot be merged.
///
/// The pool is capped at [`MAX_PARTICLES`] here rather than at spawn time,
/// so an overfull pool drops its most distant particles — the ones covering
/// the fewest pixels — instead of an arbitrary slice of them.
fn sort_far_to_near(
    particles: &[Particle],
    camera_pos: &Vector3<f32>,
    draw_order: &mut Vec<(f32, usize)>,
) {
    draw_order.clear();
    draw_order.extend(
        particles
            .iter()
            .enumerate()
            .map(|(index, particle)| ((particle.position - camera_pos).norm_squared(), index)),
    );

    // Furthest first: the largest distance is drawn before the smallest.
    draw_order.sort_unstable_by(|a, b| b.0.total_cmp(&a.0));

    // Trimmed from the front, which is the far end: an overfull pool loses
    // the particles covering the fewest pixels.
    if draw_order.len() > MAX_PARTICLES {
        let excess = draw_order.len() - MAX_PARTICLES;
        draw_order.drain(..excess);
    }
}

/// Move the items `first` picks to the front, keeping the order within each
/// side, with `scratch` holding the others meanwhile. Returns where the others
/// begin.
fn partition_stable<T: Copy>(
    items: &mut Vec<T>,
    scratch: &mut Vec<T>,
    first: impl Fn(&T) -> bool,
) -> usize {
    scratch.clear();
    items.retain(|item| {
        let keep = first(item);
        if !keep {
            scratch.push(*item);
        }
        keep
    });
    let split = items.len();
    items.extend_from_slice(scratch);
    split
}

/// Helper to cast a slice of f32 to bytes.
fn bytemuck_cast_slice(slice: &[f32]) -> &[u8] {
    unsafe { std::slice::from_raw_parts(slice.as_ptr() as *const u8, std::mem::size_of_val(slice)) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn particles_are_ordered_furthest_first() {
        let along = [3.0, -7.0, 0.5, 5.0];
        let particles = along.map(|x| Particle {
            position: Vector3::new(x, 0.0, 0.0),
            ..Particle::default()
        });
        let mut order = Vec::new();
        sort_far_to_near(&particles, &Vector3::zeros(), &mut order);
        let indices: Vec<usize> = order.iter().map(|&(_, index)| index).collect();
        assert_eq!(indices, [1, 3, 0, 2]);
    }

    /// A sort may panic when its order contradicts itself, as it does if a
    /// distance that is not a number is held equal to every other.
    #[test]
    fn a_particle_at_no_real_place_does_not_stop_the_sort() {
        let mut order = Vec::new();
        for count in 20..200 {
            let mut particles: Vec<Particle> = (0..count)
                .map(|k| Particle {
                    position: Vector3::new((k as f32 * 0.754_877_7).fract() * 40.0, 0.0, 0.0),
                    ..Particle::default()
                })
                .collect();
            particles[count / 3].position.x = f32::NAN;
            sort_far_to_near(&particles, &Vector3::zeros(), &mut order);
            assert_eq!(order.len(), count);
        }
    }
}
