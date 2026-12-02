// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

//! CPU synchronization shared by the CM4 and SSMCU views of ASPEED HCI.
//! This does not choose DMA addresses or perform cache maintenance.

/// Order descriptor/data accesses and MMIO ownership updates. The ring code
/// still checks device completion and DMA-idle status separately.
#[inline(always)]
pub(crate) fn io_barrier() {
    #[cfg(target_arch = "arm")]
    // SAFETY: DSB orders memory and device accesses; it changes no Rust-owned
    // memory. Keep the existing CM4 barrier at each publication/consumption site.
    unsafe {
        core::arch::asm!("dsb sy", options(nostack, preserves_flags));
    }

    #[cfg(target_arch = "riscv32")]
    // SAFETY: FENCE orders reads/writes of both memory and I/O on the SSMCU.
    // Omitting nomem/readonly also prevents compiler motion across the barrier.
    unsafe {
        core::arch::asm!("fence iorw, iorw", options(nostack));
    }

    // The host FIFO model has no physical DMA or device memory.
    #[cfg(not(any(target_arch = "arm", target_arch = "riscv32")))]
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

// CM4 keeps exactly the native atomics used by the working driver.
#[cfg(target_has_atomic = "32")]
pub(crate) type AtomicU32 = core::sync::atomic::AtomicU32;

#[cfg(not(target_has_atomic = "32"))]
pub(crate) use single_core::AtomicU32;

/// RV32IMC has no atomic read/modify/write instructions. Serialize the driver's
/// software latches/claims against its ISR using the runtime's critical section.
/// One CPU must own each HCI port; this is not inter-core locking or DMA fencing.
#[cfg(not(target_has_atomic = "32"))]
mod single_core {
    use core::{cell::Cell, sync::atomic::Ordering};
    use critical_section::Mutex;

    pub(crate) struct AtomicU32(Mutex<Cell<u32>>);

    impl AtomicU32 {
        pub(crate) const fn new(value: u32) -> Self {
            Self(Mutex::new(Cell::new(value)))
        }

        // Every access is serialized by the same acquire/release critical
        // section, including calls requesting weaker ordering. The runtime must
        // provide nesting-safe exclusion for task and HCI interrupt contexts.
        pub(crate) fn load(&self, _order: Ordering) -> u32 {
            critical_section::with(|cs| self.0.borrow(cs).get())
        }

        pub(crate) fn store(&self, value: u32, _order: Ordering) {
            critical_section::with(|cs| self.0.borrow(cs).set(value));
        }

        pub(crate) fn swap(&self, value: u32, _order: Ordering) -> u32 {
            critical_section::with(|cs| self.0.borrow(cs).replace(value))
        }

        pub(crate) fn fetch_or(&self, value: u32, _order: Ordering) -> u32 {
            self.update(|old| old | value)
        }

        pub(crate) fn fetch_and(&self, value: u32, _order: Ordering) -> u32 {
            self.update(|old| old & value)
        }

        pub(crate) fn fetch_add(&self, value: u32, _order: Ordering) -> u32 {
            self.update(|old| old.wrapping_add(value))
        }

        fn update(&self, f: impl FnOnce(u32) -> u32) -> u32 {
            critical_section::with(|cs| {
                let state = self.0.borrow(cs);
                let old = state.get();
                state.set(f(old));
                old
            })
        }
    }
}
