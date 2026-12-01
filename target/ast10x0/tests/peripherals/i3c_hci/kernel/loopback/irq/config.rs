// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

pub use kernel_config::{CortexMKernelConfigInterface, KernelConfigInterface, NvicConfigInterface};

pub struct KernelConfig;
impl CortexMKernelConfigInterface for KernelConfig {
    // AST1040 EVB CM4: matches ASPEED Zephyr's cm4_defconfig. This is the CPU
    // clock used by SysTick, not the requested I3C SCL rate.
    const SYS_TICK_HZ: u32 = 400_000_000;
    const NUM_MPU_REGIONS: usize = 8;
}
impl KernelConfigInterface for KernelConfig {
    const SYSTEM_CLOCK_HZ: u64 = 400_000_000;
    const SCHEDULER_TICK_HZ: u32 = 1_000;
    const KERNEL_STACK_SIZE_BYTES: usize = 16_384;
}
pub struct NvicConfig;
impl NvicConfigInterface for NvicConfig {
    const MAX_IRQS: u32 = 240;
}
