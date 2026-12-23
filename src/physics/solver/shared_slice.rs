//! A slice several threads write at once, each to elements of its own.

use std::marker::PhantomData;

/// An exclusively borrowed slice, handed out element by element to threads
/// that have agreed who touches which.
///
/// The borrow checker cannot see such an agreement, so every access is
/// `unsafe` and says what it relies on. Indices are still checked.
pub(crate) struct SharedSlice<'a, T> {
    first: *mut T,
    len: usize,
    /// The exclusive borrow the pointer comes from, held as long as this is.
    borrow: PhantomData<&'a mut [T]>,
}

// SAFETY: elements are only reached through unsafe methods, whose callers
// promise that none is written while another thread uses it. What is left is
// elements passing from thread to thread, and several reading one at once.
unsafe impl<T: Send + Sync> Sync for SharedSlice<'_, T> {}

impl<'a, T> SharedSlice<'a, T> {
    pub fn new(slice: &'a mut [T]) -> Self {
        Self {
            first: slice.as_mut_ptr(),
            len: slice.len(),
            borrow: PhantomData,
        }
    }

    /// Where element `index` is.
    fn at(&self, index: usize) -> *mut T {
        assert!(index < self.len, "element {index} of {}", self.len);
        // SAFETY: the index is inside the slice.
        unsafe { self.first.add(index) }
    }

    /// A copy of element `index`.
    ///
    /// # Safety
    /// No other thread may write the element meanwhile.
    pub unsafe fn read(&self, index: usize) -> T
    where
        T: Copy,
    {
        *self.at(index)
    }

    /// Element `index`, to change.
    ///
    /// # Safety
    /// Nothing else may use the element while the borrow lasts.
    #[allow(clippy::mut_from_ref)]
    pub unsafe fn get_mut(&self, index: usize) -> &mut T {
        &mut *self.at(index)
    }

    /// Every element, to change.
    ///
    /// # Safety
    /// Nothing else may use any element while the borrow lasts.
    #[allow(clippy::mut_from_ref)]
    pub unsafe fn all_mut(&self) -> &mut [T] {
        std::slice::from_raw_parts_mut(self.first, self.len)
    }
}
