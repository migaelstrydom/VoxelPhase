//! The burning bodies' burn maps as the surface shader reads them: one
//! storage buffer per frame in flight, bound at set 0, binding 7.
//!
//! ```text
//!   Burning ──charring──▶ BurnBuffer::push ──▶ BurnSlot ──surface table──▶ shader/burn.glsl
//! ```
//!
//! Like the surface table its size is fixed and it is bound once. A body
//! past the last map burns without charring.

use std::mem::size_of;
use std::sync::Arc;

use ash::vk;
use nalgebra::Matrix4;

use crate::core::device::ManagedDevice;
use crate::core::error::EngineResult;
use crate::fire::{BurnCell, BURN_MAP_CELLS};
use crate::rendering::frame::ManagedBuffer;

/// The most bodies charred at once, those burnt out included.
const CAPACITY: usize = 256;

/// One body's map, as `BurnMapGpu` in `shader/burn.glsl`.
#[repr(C)]
struct GpuBurnMap {
    /// The first three rows of the world-to-grid matrix.
    to_grid: [[f32; 4]; 3],
    /// The body's own number, in x.
    seed: [f32; 4],
    cells: [u32; BURN_MAP_CELLS],
}

// std430 strides an array of these by 16 bytes' alignment.
const _: () = assert!(size_of::<GpuBurnMap>().is_multiple_of(16));

/// Which of the frame's burn maps a surface is charred by.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BurnSlot(u32);

impl BurnSlot {
    /// As the surface table carries it: 0 is no map.
    pub fn packed(slot: Option<Self>) -> u32 {
        slot.map_or(0, |slot| slot.0 + 1)
    }
}

/// One frame's burn maps.
pub struct BurnBuffer {
    buffer: ManagedBuffer,
    /// Persistent mapping of `buffer`. Host-coherent, so writes need no flush.
    mapped: *mut GpuBurnMap,
    /// How many maps the frame has so far.
    used: usize,
}

// The mapping is owned by this struct alone and written only through
// `&mut self`; see `SurfaceBuffer`, which reasons the same way.
unsafe impl Send for BurnBuffer {}
unsafe impl Sync for BurnBuffer {}

impl BurnBuffer {
    /// Size of the table in bytes, for the descriptor write.
    pub const SIZE: vk::DeviceSize = (CAPACITY * size_of::<GpuBurnMap>()) as vk::DeviceSize;

    pub fn new(device: Arc<ManagedDevice>) -> EngineResult<Self> {
        let buffer = ManagedBuffer::new(
            device,
            Self::SIZE,
            vk::BufferUsageFlags::STORAGE_BUFFER,
            vk::MemoryPropertyFlags::HOST_VISIBLE | vk::MemoryPropertyFlags::HOST_COHERENT,
        )?;
        let mapped = unsafe { buffer.mapped()? } as *mut GpuBurnMap;
        Ok(Self {
            buffer,
            mapped,
            used: 0,
        })
    }

    /// The underlying buffer, for the descriptor write that binds it.
    pub fn buffer(&self) -> &ManagedBuffer {
        &self.buffer
    }

    /// Empty the table for a new frame. Only after the frame's fence.
    pub fn begin_frame(&mut self) {
        self.used = 0;
    }

    /// Add a body's map, charred in a way of its own by `seed`, in 0..1, or
    /// `None` if the table is full.
    pub fn push(
        &mut self,
        world_to_grid: &Matrix4<f32>,
        seed: f32,
        cells: &[BurnCell],
    ) -> Option<BurnSlot> {
        debug_assert_eq!(cells.len(), BURN_MAP_CELLS);
        if self.used == CAPACITY {
            return None;
        }
        let row = |r: usize| std::array::from_fn(|c| world_to_grid[(r, c)]);
        let mut packed = [0; BURN_MAP_CELLS];
        for (to, cell) in packed.iter_mut().zip(cells) {
            *to = cell.packed();
        }
        let map = GpuBurnMap {
            to_grid: [row(0), row(1), row(2)],
            seed: [seed, 0.0, 0.0, 0.0],
            cells: packed,
        };
        unsafe { self.mapped.add(self.used).write(map) };
        self.used += 1;
        Some(BurnSlot(self.used as u32 - 1))
    }
}
