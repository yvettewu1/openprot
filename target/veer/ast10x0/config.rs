// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

//! HCI test stack budget over upstream VeeR's AST1080/AST1040 configuration.
//! The parent platform selects target_type=ast1080; no address map is duplicated.

use core::ops::Range;
use memory_config::MemoryRegion;

pub use kernel_config::{
    ClintTimerConfigInterface, ExceptionMode, KernelConfigInterface, RiscVKernelConfigInterface,
    VeerPicConfigInterface,
};
pub use veer_config::{MCI_BASE, TimerConfig, VeerPicConfig};

pub struct KernelConfig;

impl KernelConfigInterface for KernelConfig {
    const SYSTEM_CLOCK_HZ: u64 = veer_config::KernelConfig::SYSTEM_CLOCK_HZ;
    // Both HCI sessions execute on the initial kernel thread.
    const KERNEL_STACK_SIZE_BYTES: usize = 16_384;
}

impl RiscVKernelConfigInterface for KernelConfig {
    type Timer = <veer_config::KernelConfig as RiscVKernelConfigInterface>::Timer;
    const MTIME_HZ: u64 = veer_config::KernelConfig::MTIME_HZ;
    const PMP_ENTRIES: usize = veer_config::KernelConfig::PMP_ENTRIES;
    const PMP_USERSPACE_ENTRIES: Range<usize> = veer_config::KernelConfig::PMP_USERSPACE_ENTRIES;
    const PMP_GRANULARITY: usize = veer_config::KernelConfig::PMP_GRANULARITY;
    const KERNEL_MEMORY_REGIONS: &'static [MemoryRegion] =
        veer_config::KernelConfig::KERNEL_MEMORY_REGIONS;

    fn get_exception_mode() -> ExceptionMode {
        veer_config::KernelConfig::get_exception_mode()
    }
}
