// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

use core::marker::PhantomData;

pub(crate) const COMMAND_SLOTS: usize = 32;
pub(crate) const REGION_SLOTS: usize = 64;

// The AST1080 Zephyr monitor path sets MULTI_PASSTHROUGH, ENABLE and
// MUX_SEL together. The generic PAC descriptions leave MUX_SEL reserved.
pub(crate) const FILTER_MODE: u32 = (1 << 1) | (1 << 2) | (1 << 3);
pub(crate) const SINGLE_PASSTHROUGH: u32 = 1;
pub(crate) const DEASSERT_CS_ON_RISING_EDGE: u32 = 1 << 6;
pub(crate) const CLEAR_FIFO: u32 = 1 << 8;
pub(crate) const RESET: u32 = 1 << 15;
pub(crate) const FIFO_AND_RESET_LOCK: u32 = (1 << 22) | (1 << 23);
pub(crate) const CONTROL_AND_LOG_LOCK: u32 = (1 << 0) | (1 << 4) | (1 << 5);
pub(crate) const REGION_LOCK: u32 = 1 << 31;

/// Exclusive MMIO access to the first AST1080 SPI monitor and its SPI controller.
pub struct Channel0Registers {
    monitor: *mut u32,
    spi: *const u32,
    _single_owner: PhantomData<*mut ()>,
}

impl Channel0Registers {
    /// The addresses are in the calling CPU's view.
    ///
    /// # Safety
    /// Both bases must be aligned and mapped to the first AST1080 monitor and
    /// the SPI controller it watches. The caller owns the monitor and must
    /// keep the SPI controller's decode windows stable for this handle's life.
    pub const unsafe fn new(monitor_base: usize, spi_base: usize) -> Self {
        Self {
            monitor: monitor_base as *mut u32,
            spi: spi_base as *const u32,
            _single_owner: PhantomData,
        }
    }

    fn read(&self, offset: usize) -> u32 {
        // SAFETY: The constructor requires a valid MMIO mapping. Callers below
        // use aligned register offsets within the monitor's register block.
        unsafe { self.monitor.wrapping_add(offset / 4).read_volatile() }
    }

    fn write(&mut self, offset: usize, value: u32) {
        // SAFETY: The constructor requires exclusive access to the mapped
        // monitor. Callers below use aligned offsets in its register block.
        unsafe { self.monitor.wrapping_add(offset / 4).write_volatile(value) }
        // SAFETY: This orders the register write before subsequent device
        // accesses and readbacks on the SSMCU. It uses no memory operands.
        #[cfg(target_arch = "riscv32")]
        unsafe {
            core::arch::asm!("fence iorw, iorw", options(nostack));
        }
    }

    pub(crate) fn spi_windows(&self) -> [u32; 2] {
        // SAFETY: These are the SPI controller's aligned CS0/CS1 decode
        // registers, which the caller keeps stable while the monitor is used.
        unsafe {
            [
                self.spi.wrapping_add(0x30 / 4).read_volatile(),
                self.spi.wrapping_add(0x34 / 4).read_volatile(),
            ]
        }
    }

    pub(crate) fn control(&self) -> u32 {
        self.read(0)
    }

    pub(crate) fn update_control(&mut self, clear: u32, set: u32) {
        self.write(0, (self.control() & !clear) | set);
    }

    pub(crate) fn lock_status(&self) -> u32 {
        self.read(0x7c)
    }

    pub(crate) fn lock_control_and_log(&mut self) {
        self.write(0x7c, self.lock_status() | CONTROL_AND_LOG_LOCK);
    }

    // Zephyr writes both consecutive CS windows. The PAC exposes only CS0.
    pub(crate) fn window(&self, slot: usize) -> u32 {
        self.read(0x20 + slot * 4)
    }

    pub(crate) fn write_window(&mut self, slot: usize, value: u32) {
        self.write(0x20 + slot * 4, value);
    }

    pub(crate) fn command(&self, slot: usize) -> u32 {
        self.read(0x80 + slot * 4)
    }

    pub(crate) fn write_command(&mut self, slot: usize, value: u32) {
        self.write(0x80 + slot * 4, value);
    }

    // The PAC declares each region as u64. Use the two 32-bit accesses
    // specified by the vendor driver on the RV32 SSMCU.
    pub(crate) fn region(&self, slot: usize) -> (u32, u32) {
        let offset = 0x100 + slot * 8;
        (self.read(offset), self.read(offset + 4))
    }

    pub(crate) fn write_region(&mut self, slot: usize, start: u32, length: u32) {
        let offset = 0x100 + slot * 8;
        self.write(offset, 0);
        self.write(offset + 4, length);
        self.write(offset, start);
    }

    pub(crate) fn lock_region(&mut self, slot: usize) {
        self.write(0x104 + slot * 8, self.region(slot).1 | REGION_LOCK);
    }

    pub(crate) fn pop_fifo(&self) -> Option<u32> {
        (self.control() & (0x7 << 24) != 0).then(|| self.read(0x0c))
    }
}
