// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

//! Shared memory contract for the standalone SSMCU HCI DMA image.
//! CPU accesses use the C-window with LSU selector 0. This bring-up test uses
//! the hardware-validated HyperRAM byte offset as the HCI DMA address.
//! Only the platform memory library consumes this layout and readiness gate.
//! These constants do not translate peripheral/PAC addresses.

use core::cell::Cell;
use critical_section::Mutex;

// Reserve 128 KiB of internal HyperRAM at offset 1 MiB, below the 14 MiB
// ECC usable limit. CM4 would see this pool at 0x00100000, as does HCI;
// SSMCU LSU uses 0xc0100000 with selector zero. MCU SRAM is separate.
// Keep the linker HCI_DMA region in sync; validate it before any RAM access.
pub const CPU_BASE: usize = 0xc010_0000;
// HCI DMA address for this test; distinct from the SoC MBUS system address.
pub const BUS_BASE: u32 = 0x0010_0000;
pub const SIZE: usize = 128 * 1024;

unsafe extern "C" {
    // Addresses only: do not dereference these linker symbols.
    static __hci_dma_region_start: u8;
    static __hci_dma_region_end: u8;
}

/// Check the scratch reservation before the board initializes or probes it.
/// Ring setup uses the same check; an inconsistent linker script must never
/// cause the board to overwrite memory outside its reserved pool.
pub fn validate_layout() -> bool {
    layout_matches(
        core::ptr::addr_of!(__hci_dma_region_start) as usize,
        core::ptr::addr_of!(__hci_dma_region_end) as usize,
    )
}

fn layout_matches(start: usize, end: usize) -> bool {
    start == CPU_BASE && end.checked_sub(start) == Some(SIZE)
}

const _: () = {
    assert!(SIZE > 0 && SIZE % 64 == 0 && CPU_BASE % 64 == 0 && BUS_BASE % 64 == 0);
    assert!(CPU_BASE >= 0xc000_0000 && CPU_BASE <= 0xc0e0_0000 - SIZE);
    assert!(BUS_BASE as usize == (CPU_BASE & 0x0fff_ffff));
};

static READY: Mutex<Cell<bool>> = Mutex::new(Cell::new(false));

pub fn is_ready() -> bool {
    critical_section::with(|cs| READY.borrow(cs).get())
}

/// Publish access only after the BSP has established mapping, uncached access
/// and initialized/probed the complete reservation.
///
/// # Safety
/// The caller exclusively owns the reserved HyperRAM, its LSU mapping and cache
/// policy for the lifetime of all DMA users. No other core may use this pool.
pub unsafe fn publish_ready() {
    critical_section::with(|cs| READY.borrow(cs).set(true));
}

/// Prevent new allocations. The board must still stop/reset hardware before
/// changing the mapping or reusing memory.
pub fn revoke() {
    critical_section::with(|cs| READY.borrow(cs).set(false));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_wrong_alias_size_and_reversed_reservations() {
        assert!(layout_matches(CPU_BASE, CPU_BASE + SIZE));
        assert!(!layout_matches(BUS_BASE as usize, BUS_BASE as usize + SIZE));
        assert!(!layout_matches(CPU_BASE, CPU_BASE + SIZE - 64));
        assert!(!layout_matches(CPU_BASE, CPU_BASE + SIZE + 64));
        assert!(!layout_matches(CPU_BASE, CPU_BASE - 64));
        assert!(!layout_matches(0x21c6_0000, 0x21c8_0000));
    }
}
