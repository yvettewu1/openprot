// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

//! AST1040/AST1080 SCU low-level register access.

use ast1080_pac as device;
use core::marker::PhantomData;

/// Safe wrapper around the AST10x0 SCU register block.
pub struct ScuRegisters {
    base: *const device::scu::RegisterBlock,
    /// Prevent `Send` and `Sync`.
    ///
    /// MMIO register blocks must not be transferred across threads or
    /// shared by reference due to potential side effects and lack of
    /// synchronization guarantees.
    _not_send_sync: PhantomData<*const ()>,
}

impl ScuRegisters {
    /// Create a register accessor from a raw SCU register block pointer.
    ///
    /// # Safety
    /// Caller must ensure:
    /// - `base` points to a valid SCU register block.
    /// - access to the SCU instance is serialized appropriately.
    const unsafe fn new(base: *const device::scu::RegisterBlock) -> Self {
        Self {
            base,
            _not_send_sync: PhantomData,
        }
    }

    /// Create a register accessor for the global SCU instance.
    ///
    /// # Safety
    /// Caller must ensure access to the singleton SCU is coordinated.
    pub(crate) const unsafe fn new_global() -> Self {
        // SAFETY: Caller upholds the singleton access contract.
        unsafe { Self::new(device::Scu::ptr()) }
    }

    /// Create an accessor for the unprotected AST1040/AST1080 SCU.
    ///
    /// The legacy name is retained for board setup callers. SCU000 is the
    /// silicon revision register on this SoC, not a write-protection register.
    ///
    /// # Safety
    /// Caller must ensure access to the singleton SCU is coordinated.
    pub unsafe fn new_global_unlocked() -> Self {
        // SAFETY: Caller upholds the singleton access contract.
        unsafe { Self::new_global() }
    }

    #[inline]
    pub fn regs(&self) -> &device::scu::RegisterBlock {
        // SAFETY: Constructor guarantees a valid SCU register block pointer.
        unsafe { &*self.base }
    }

    /// Run a pinctrl register update without AST1060 write-protection writes.
    ///
    /// Shared pinctrl code uses this interface for both SoCs. AST1040/AST1080
    /// has no SCU protection key; access serialization remains the caller's job.
    #[inline]
    pub(crate) fn unlock_and_lock_after<F, R>(&self, f: F) -> R
    where
        F: FnOnce(&ScuRegisters) -> R,
    {
        f(self)
    }
}
