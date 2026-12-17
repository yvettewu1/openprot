// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

use riscv::register::mcycle;
use veer_mci::{Mmio, MmioBlock, Reg};
use veer_wdt::Wdt;

pub fn mci_reset_reason() -> u32 {
    // SAFETY: The AST1080 kernel maps the MCI block and this only reads RESET_REASON.
    let mci = unsafe { MmioBlock::new(kernel_config::MCI_BASE) };
    mci.read(Reg::ResetReason)
}

pub fn stop_watchdog() {
    // SAFETY: This kernel-only EVB image owns the mapped MCI watchdog.
    unsafe { Wdt::new(kernel_config::MCI_BASE) }.stop();
}

pub fn delay_us(us: u32) {
    use kernel_config::KernelConfigInterface as _;
    let cycles_per_us = (kernel_config::KernelConfig::SYSTEM_CLOCK_HZ / 1_000_000) as usize;
    let cycles = (us as usize).saturating_mul(cycles_per_us);
    let start = mcycle::read();
    while mcycle::read().wrapping_sub(start) < cycles {
        core::hint::spin_loop();
    }
}
