//! The stains as the terrain's shader reads them: one storage buffer per
//! frame in flight, bound at set 0, binding 6.
//!
//! ```text
//!   Stains ──StainBins::build──▶ header │ buckets │ kinds │ strokes │ indices
//!                                         └──────── StainBlock (std430) ─────┘
//! ```
//!
//! Its layout is `StainBlock` in `shader/stain.glsl`. Like the surface table
//! its size is fixed and it is bound once, so no descriptor is ever
//! rewritten under a frame in flight. The kinds are written once; the rest is
//! rewritten each frame, since strokes dry and wash as they lie, and a frame
//! that writes nothing draws no stains.

use std::mem::{offset_of, size_of};
use std::sync::Arc;

use ash::vk;

use crate::core::device::ManagedDevice;
use crate::core::error::EngineResult;
use crate::rendering::frame::ManagedBuffer;
use crate::stains::{
    StainBins, StainKind, StainLook, Stains, Stroke, STAIN_BUCKETS, STAIN_CAPACITY,
    STAIN_MAX_INDICES,
};

/// Rows in the kind table. Room for more kinds than there are.
pub const STAIN_KIND_ROWS: usize = 8;

const _: () = assert!(StainKind::ALL.len() <= STAIN_KIND_ROWS);

/// One kind's look, as `StainKindGpu` in `shader/stain.glsl`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GpuStainKind {
    /// rgb wet film, a its opacity.
    film_wet: [f32; 4],
    /// rgb dry film, a its opacity.
    film_dry: [f32; 4],
    /// rgb dye, a rim width.
    dye: [f32; 4],
    /// rgb rim, a pulp extent.
    rim: [f32; 4],
    /// rgb pulp, a pulp roughness.
    pulp: [f32; 4],
    /// x edge amplitude, y edge frequency, z droplet density, w droplet reach.
    shape: [f32; 4],
    /// rgb speck, a speck size.
    speck: [f32; 4],
    /// x speck density, y wet roughness, z soak, w unused.
    finish: [f32; 4],
    /// x spike amplitude, y spike frequency, zw unused.
    spikes: [f32; 4],
}

impl From<StainLook> for GpuStainKind {
    fn from(look: StainLook) -> Self {
        let rgb = |c: nalgebra::Vector3<f32>, a: f32| [c.x, c.y, c.z, a];
        Self {
            film_wet: rgb(look.film_wet, look.film_wet_opacity),
            film_dry: rgb(look.film_dry, look.film_dry_opacity),
            dye: rgb(look.dye, look.rim_width),
            rim: rgb(look.rim, look.pulp_extent),
            pulp: rgb(look.pulp, look.pulp_roughness),
            shape: [
                look.edge_amplitude,
                look.edge_frequency,
                look.droplet_density,
                look.droplet_reach,
            ],
            speck: rgb(look.speck, look.speck_size),
            finish: [look.speck_density, look.wet_roughness, look.soak, 0.0],
            spikes: [look.spike_amplitude, look.spike_frequency, 0.0, 0.0],
        }
    }
}

/// One stroke, as `StainStrokeGpu` in `shader/stain.glsl`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GpuStroke {
    /// xyz head, w its radius.
    start: [f32; 4],
    /// xyz tail, w its radius.
    end: [f32; 4],
    /// xyz the ground's normal, w the kind's row.
    normal: [f32; 4],
    /// x seed, y strength, z wetness, w pulp.
    state: [f32; 4],
    /// x violence, y age (s), z 1 if pressed, w unused.
    extra: [f32; 4],
}

impl From<&Stroke> for GpuStroke {
    fn from(s: &Stroke) -> Self {
        Self {
            start: [s.start.x, s.start.y, s.start.z, s.start_radius],
            end: [s.end.x, s.end.y, s.end.z, s.end_radius],
            normal: [s.normal.x, s.normal.y, s.normal.z, s.kind.index() as f32],
            state: [s.seed, s.strength, s.wetness(), s.pulp],
            extra: [s.violence, s.age, if s.pressed { 1.0 } else { 0.0 }, 0.0],
        }
    }
}

/// The whole block, laid out as std430 lays out `StainBlock`: every member
/// is whole vec4s or packed scalars, so Rust's layout and the GPU's agree.
#[repr(C)]
struct GpuStainBlock {
    /// x stroke count.
    header: [u32; 4],
    buckets: [[u32; 2]; STAIN_BUCKETS],
    kinds: [GpuStainKind; STAIN_KIND_ROWS],
    strokes: [GpuStroke; STAIN_CAPACITY],
    indices: [u32; STAIN_MAX_INDICES],
}

const _: () = assert!(offset_of!(GpuStainBlock, kinds) % 16 == 0);
const _: () = assert!(offset_of!(GpuStainBlock, strokes) % 16 == 0);

/// One frame's stain table.
pub struct StainBuffer {
    buffer: ManagedBuffer,
    /// Persistent mapping of `buffer`. Host-coherent, so writes need no flush.
    mapped: *mut GpuStainBlock,
}

// The mapping is owned by this struct alone and written only through
// `&mut self`; see `SurfaceBuffer`, which reasons the same way.
unsafe impl Send for StainBuffer {}
unsafe impl Sync for StainBuffer {}

impl StainBuffer {
    /// Size of the table in bytes, for the descriptor write.
    pub const SIZE: vk::DeviceSize = size_of::<GpuStainBlock>() as vk::DeviceSize;

    /// Allocate the table, empty, with every kind's row written.
    pub fn new(device: Arc<ManagedDevice>) -> EngineResult<Self> {
        let buffer = ManagedBuffer::new(
            device,
            Self::SIZE,
            vk::BufferUsageFlags::STORAGE_BUFFER,
            vk::MemoryPropertyFlags::HOST_VISIBLE | vk::MemoryPropertyFlags::HOST_COHERENT,
        )?;
        let mapped = unsafe { buffer.mapped()? } as *mut GpuStainBlock;

        // Vulkan does not zero memory: a count read from garbage would send
        // the shader through strokes that were never written.
        let mut kinds = [GpuStainKind::default(); STAIN_KIND_ROWS];
        for kind in StainKind::ALL {
            kinds[kind.index() as usize] = kind.look().into();
        }
        unsafe {
            std::ptr::addr_of_mut!((*mapped).header).write([0; 4]);
            std::ptr::addr_of_mut!((*mapped).kinds).write(kinds);
        }

        Ok(Self { buffer, mapped })
    }

    /// The underlying buffer, for the descriptor write that binds it.
    pub fn buffer(&self) -> &ManagedBuffer {
        &self.buffer
    }

    /// Empty the table for a new frame. Only after the frame's fence.
    pub fn begin_frame(&mut self) {
        unsafe {
            std::ptr::addr_of_mut!((*self.mapped).header).write([0; 4]);
        }
    }

    /// Write this frame's strokes and their bins.
    pub fn write(&mut self, stains: &Stains) {
        let bins = StainBins::build(stains.iter());
        let strokes: Vec<GpuStroke> = stains.iter().map(GpuStroke::from).collect();
        unsafe {
            let block = self.mapped;
            std::ptr::copy_nonoverlapping(
                bins.buckets.as_ptr(),
                std::ptr::addr_of_mut!((*block).buckets) as *mut [u32; 2],
                STAIN_BUCKETS,
            );
            std::ptr::copy_nonoverlapping(
                strokes.as_ptr(),
                std::ptr::addr_of_mut!((*block).strokes) as *mut GpuStroke,
                strokes.len(),
            );
            std::ptr::copy_nonoverlapping(
                bins.indices.as_ptr(),
                std::ptr::addr_of_mut!((*block).indices) as *mut u32,
                bins.indices.len(),
            );
            std::ptr::addr_of_mut!((*block).header).write([strokes.len() as u32, 0, 0, 0]);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// std430 strides: a struct of whole vec4s is its own size, so these
    /// must stay multiples of 16 or the shader reads every row after the
    /// first misaligned.
    #[test]
    fn rows_are_whole_vec4s() {
        assert_eq!(size_of::<GpuStainKind>() % 16, 0);
        assert_eq!(size_of::<GpuStroke>() % 16, 0);
        assert_eq!(size_of::<GpuStroke>(), 80);
        assert_eq!(size_of::<GpuStainKind>(), 144);
    }

    /// The offsets `shader/stain.glsl` assumes, by std430's rules.
    #[test]
    fn the_block_lays_out_as_std430() {
        assert_eq!(offset_of!(GpuStainBlock, buckets), 16);
        assert_eq!(offset_of!(GpuStainBlock, kinds), 16 + 8 * STAIN_BUCKETS);
        assert_eq!(
            offset_of!(GpuStainBlock, strokes),
            offset_of!(GpuStainBlock, kinds) + 144 * STAIN_KIND_ROWS
        );
        assert_eq!(
            offset_of!(GpuStainBlock, indices),
            offset_of!(GpuStainBlock, strokes) + 80 * STAIN_CAPACITY
        );
    }
}
