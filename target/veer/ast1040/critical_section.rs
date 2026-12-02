// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

//! Single-hart, nesting-safe critical-section provider for the SSMCU image.
//! Pigweed's RISC-V locks use the same MSTATUS.MIE exclusion. This provider is
//! linked only by this image; it does not implement a second interrupt handler.

struct SsmcuCriticalSection;
critical_section::set_impl!(SsmcuCriticalSection);

// SAFETY: only one VeeR hart runs this image. Clearing MIE excludes preemption
// and external IRQ handlers until the matching release; nested calls preserve
// the previous state. No protected state is accessed by another core or NMI.
unsafe impl critical_section::Impl for SsmcuCriticalSection {
    unsafe fn acquire() -> critical_section::RawRestoreState {
        let previous: usize;
        // SAFETY: machine-mode CSR access atomically saves and clears MIE.
        // Omit nomem so compiler memory accesses cannot cross this boundary.
        unsafe {
            core::arch::asm!("csrrci {}, mstatus, 8", out(reg) previous, options(nostack));
        }
        previous & 8 != 0
    }

    unsafe fn release(was_enabled: critical_section::RawRestoreState) {
        // Publish protected writes before a handler or another thread can run.
        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
        if was_enabled {
            // SAFETY: the matching acquire observed MIE set; restoring only that
            // bit leaves all other machine-status fields unchanged.
            unsafe {
                core::arch::asm!("csrsi mstatus, 8", options(nostack));
            }
        }
    }
}
