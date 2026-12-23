//! Dense numbers for the bodies one piece of work touches.

use generational_arena::Index;

/// Marks an arena slot whose body has no number.
const NO_SLOT: u32 = u32::MAX;

/// Numbers bodies from zero in the order they are first met, so that what is
/// kept about them can be kept in a plain slice.
#[derive(Debug, Default)]
pub(crate) struct BodySlots {
    /// Arena index of each body, in slot order.
    handles: Vec<Index>,
    /// Slot per arena slot number, [`NO_SLOT`] where there is none.
    slot_of: Vec<u32>,
}

impl BodySlots {
    /// Forget every body. Keeps the buffers.
    pub fn clear(&mut self) {
        for handle in &self.handles {
            self.slot_of[handle.into_raw_parts().0] = NO_SLOT;
        }
        self.handles.clear();
    }

    /// The body's slot, if it has one.
    pub fn get(&self, index: Index) -> Option<usize> {
        let slot = *self.slot_of.get(index.into_raw_parts().0)?;
        (slot != NO_SLOT && self.handles[slot as usize] == index).then_some(slot as usize)
    }

    /// Give a body that has no slot the next one.
    pub fn add(&mut self, index: Index) -> usize {
        let (arena_slot, _) = index.into_raw_parts();
        if self.slot_of.len() <= arena_slot {
            self.slot_of.resize(arena_slot + 1, NO_SLOT);
        }
        let slot = self.handles.len();
        self.slot_of[arena_slot] = slot as u32;
        self.handles.push(index);
        slot
    }

    /// Every body, in slot order.
    pub fn handles(&self) -> &[Index] {
        &self.handles
    }
}
