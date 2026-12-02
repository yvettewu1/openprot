// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

//! AST1040 SSMCU platform, independent of the generic VeeR emulator/FPGA maps.
//! Reference: caliptra-mcu-sw 98d8659, platforms/ast1040/config/src/lib.rs.
//! No ASPEED HCI PIC numbers are assumed or registered by the polling image.

use core::ops::Range;
use memory_config::MemoryRegion;

pub use kernel_config::{
    ClintTimerConfigInterface, ExceptionMode, KernelConfigInterface, RiscVKernelConfigInterface,
    VeerPicConfigInterface,
};

pub struct KernelConfig;

impl KernelConfigInterface for KernelConfig {
    // Matches the reference AST1040 runtime TIMER_FREQUENCY_HZ.
    const SYSTEM_CLOCK_HZ: u64 = 400_000_000;
}

impl RiscVKernelConfigInterface for KernelConfig {
    type Timer = TimerConfig;
    const MTIME_HZ: u64 = Self::SYSTEM_CLOCK_HZ;
    const PMP_ENTRIES: usize = 16;
    const PMP_USERSPACE_ENTRIES: Range<usize> = 0..16;
    const PMP_GRANULARITY: usize = 0;
    // Kernel-only M-mode image, matching the existing VeeR kernel policy.
    const KERNEL_MEMORY_REGIONS: &'static [MemoryRegion] = &[];

    fn get_exception_mode() -> ExceptionMode {
        // SAFETY: entry.rs defines the aligned, immutable vector table.
        ExceptionMode::Vectored(unsafe { MTVEC_TABLE.as_ptr() as usize })
    }
}

pub struct VeerPicConfig;

impl VeerPicConfigInterface for VeerPicConfig {
    const PIC_BASE_ADDRESS: usize = 0x6000_0000;
    const MAX_IRQS: u32 = 256;
    // First 1 KiB of DCCM; leave the ROM handoff at 0x5000_3c00 intact.
    const MEIVT_BASE_ADDRESS: usize = 0x5000_0000;
}

pub struct TimerConfig;

impl ClintTimerConfigInterface for TimerConfig {
    // SSMCU MCI, not the ASPEED I/O-die peripheral window.
    const MTIME_REGISTER: usize = 0x2100_00e4;
    const MTIMECMP_REGISTER: usize = 0x2100_00ec;
}

unsafe extern "C" {
    #[link_name = "_mtvec_table"]
    static MTVEC_TABLE: [u32; 32];
}
