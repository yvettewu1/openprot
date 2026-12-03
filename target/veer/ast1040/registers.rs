// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

//! Board boundary for SCU/UART through the PAC and the MCI watchdog through
//! the existing VeeR watchdog driver.
//! The loopback image exclusively owns HCI0/HCI1 and their LV pins. Other HCI clocks
//! are not modified. DMA preparation additionally owns the shared I3C DMA
//! reset, HyperRAM and subsystem LSU/cache setup. Other DMA/memory users must
//! be inactive; PIO does not change memory setup.

use core::{cell::Cell, marker::PhantomData};
use critical_section::Mutex;

pub use dma_memory::HyperRamReport;
use ssmcu_dma_memory as dma_memory;

const HCI01_RESET_CLOCK_MASK: u32 = 0x0003_0000;
const I3C_DMA_RESET_MASK: u32 = 1 << 31;
const UART_POLLS: u32 = 1_000_000;
const RESET_POLLS: u32 = 100_000;
static CLAIMED: Mutex<Cell<bool>> = Mutex::new(Cell::new(false));

/// Standalone CPU-only HyperRAM test. Shares the board claim with LoopbackBoard,
/// so the memory callback cannot overlap an HCI session in this image.
pub struct HyperRamBoard {
    attempted: bool,
    memory: dma_memory::DmaMemory,
    _not_send_sync: PhantomData<*const ()>,
}

impl HyperRamBoard {
    pub fn take() -> Option<Self> {
        critical_section::with(|cs| {
            if CLAIMED.borrow(cs).replace(true) {
                None
            } else {
                Some(Self {
                    attempted: false,
                    memory: dma_memory::DmaMemory::take()?,
                    _not_send_sync: PhantomData,
                })
            }
        })
    }

    /// Prepare only HyperRAM and its LSU/cache mapping. HCI pins, clocks, resets
    /// and rings are not touched, and DMA readiness is never published.
    ///
    /// # Safety
    /// This SRAM image must exclusively own HyperRAM and LSU/cache setup. All
    /// external RAM/DMA clients, including CM4, must be inactive with no dirty
    /// inherited cache data. Call stop on every returned result, including errors.
    pub unsafe fn prepare(&mut self) -> Result<HyperRamReport, &'static str> {
        if self.attempted {
            return Err("HyperRAM board preparation is single-use");
        }
        self.attempted = true;
        // SAFETY: this standalone board claim owns the ROM-started MCI watchdog.
        // The kernel timer uses separate registers; no watchdog service is active.
        unsafe { veer_wdt::Wdt::new(kernel_config::MCI_BASE) }.stop();
        // SAFETY: the caller guarantees exclusive memory and cache ownership.
        unsafe { self.memory.prepare_cpu() }
    }

    /// Borrow the checked CPU window for one synchronous test callback.
    /// Rejected before successful preparation and after cleanup.
    pub fn with_memory<R>(
        &mut self,
        test: impl FnOnce(&mut [core::mem::MaybeUninit<u32>]) -> R,
    ) -> Result<R, &'static str> {
        self.memory.with_cpu_memory(test)
    }

    /// Restore the original LSU C selector; keep cache bypass and the board claim.
    /// No HCI/DMA engine was enabled by this session.
    pub fn stop(&mut self) -> Result<(), &'static str> {
        // SAFETY: this owner never published DMA readiness; the exclusive
        // scratch callback has ended before stop can borrow the board.
        unsafe { self.memory.finish() }
    }
}

/// Read-only SCU evidence for DMA bring-up. Offsets are relative to the PAC's
/// SCU base; interpreting/formatting the values belongs to the test.
#[derive(Debug, Clone, Copy)]
pub struct DmaSetupSnapshot {
    pub reset_200: u32,
    pub dma_reset_220: u32,
    pub clock_stop_240: u32,
    pub clock_select_280: u32,
    pub clock_select_284: u32,
}

pub struct LoopbackBoard {
    dma_prepared: bool,
    memory: dma_memory::DmaMemory,
    _not_send_sync: PhantomData<*const ()>,
}

impl LoopbackBoard {
    /// Take the test's two ports once. The standalone image must not run the
    /// CM4 HCI tests or another core's HCI driver at the same time.
    pub fn take() -> Option<Self> {
        critical_section::with(|cs| {
            if CLAIMED.borrow(cs).replace(true) {
                None
            } else {
                Some(Self {
                    dma_prepared: false,
                    memory: dma_memory::DmaMemory::take()?,
                    _not_send_sync: PhantomData,
                })
            }
        })
    }

    pub fn prepare(&mut self) {
        self.prepare_internal(false);
    }

    /// Prepare HCI0/HCI1 and reset the shared I3C DMA engine.
    ///
    /// # Safety
    /// The standalone image must exclusively own the shared DMA engine until
    /// stop() returns. No CM4 service or other HCI instance may use DMA.
    /// HyperRAM and the LSU/cache setup must have no other users or dirty live
    /// data. The image executes entirely in MCU SRAM. Cold RAM is initialized
    /// for the standalone test; warm AES/ECC/protection settings are preserved.
    /// Call stop() on both success and error; a cleanup failure retains ownership.
    pub unsafe fn prepare_dma(&mut self) -> Result<HyperRamReport, &'static str> {
        if self.dma_prepared {
            return Err("DMA board preparation is single-use");
        }
        self.prepare_internal(true);
        // The caller must stop the board even if memory setup fails partway.
        // Keep ownership until stop() confirms reset and restores the LSU window.
        // SAFETY: prepare_dma's caller owns all memory/DMA clients until stop.
        unsafe { self.memory.prepare() }
    }

    /// Mapping provider for HCI; memory setup must complete before ring init.
    pub fn hci_dma_memory(&self) -> dma_memory::HciDmaMapper<'_> {
        self.memory.hci()
    }

    fn prepare_internal(&mut self, dma: bool) {
        // Match PR #730's standalone kernel test: the ROM starts the MCU
        // watchdog, but this test has no watchdog service to feed it.
        // SAFETY: MCI_BASE is the mapped SSMCU-local MCI block. This single-use
        // board token exclusively owns its watchdog for the whole test. The
        // kernel CLINT timer uses different MCI registers; no WDT ISR is wired.
        unsafe { veer_wdt::Wdt::new(kernel_config::MCI_BASE) }.stop();

        // SAFETY: the board's PAC supplies the SCU register block. This test owns
        // SCU pin/clock/reset changes; the console uses only UART registers.
        // The PAC reference does not escape this method.
        let scu = unsafe { &*device::Scu::ptr() };
        // AST1040 SCU000 is silicon ID, not an AST1060 protection key.
        // Only IO000..003: HCI0 SCL/SDA and HCI1 SCL/SDA, function 1 (LV).
        // SAFETY: preserve other mux fields and reserved bits.
        scu.scu400()
            .modify(|r, w| unsafe { w.bits((r.bits() & !0x0000_7777) | 0x0000_1111) });
        // Preserve the working board's reset/clock ordering, scoped to HCI0/1.
        // SAFETY: W1S clock-stop bits for the exclusively owned ports.
        scu.scu240()
            .write(|w| unsafe { w.bits(HCI01_RESET_CLOCK_MASK) });
        settle(100_000);
        // SAFETY: W1S reset bits for HCI0/1; no DMA or other port is reset.
        scu.scu200()
            .write(|w| unsafe { w.bits(HCI01_RESET_CLOCK_MASK) });
        settle(1_000_000);
        // SAFETY: W1C reset bits for HCI0/1.
        scu.scu204()
            .write(|w| unsafe { w.bits(HCI01_RESET_CLOCK_MASK) });
        settle(1_000_000);
        if dma {
            // Track ownership before touching the engine so stop() also resets
            // it after an incomplete initialization or a failed ring shutdown.
            self.dma_prepared = true;
            // SAFETY: the caller owns the shared engine. W1S/W1C affect only
            // I3C DMA reset, preserving unrelated SCU220 reset bits.
            scu.scu220()
                .write(|w| unsafe { w.bits(I3C_DMA_RESET_MASK) });
            settle(100_000);
            // SAFETY: release only the shared I3C DMA reset.
            scu.scu224()
                .write(|w| unsafe { w.bits(I3C_DMA_RESET_MASK) });
            settle(100_000);
        }
        // SAFETY: W1C clock-stop bits for HCI0/1.
        scu.scu244()
            .write(|w| unsafe { w.bits(HCI01_RESET_CLOCK_MASK) });
        settle(100_000);
    }

    /// Capture reset/clock state without changing any peripheral or DMA state.
    pub fn dma_setup_snapshot(&self) -> DmaSetupSnapshot {
        // SAFETY: the board token owns SCU setup and retains its claim until
        // shutdown. These PAC reads do not clear status or expose registers.
        let scu = unsafe { &*device::Scu::ptr() };
        DmaSetupSnapshot {
            reset_200: scu.scu200().read().bits(),
            dma_reset_220: scu.scu220().read().bits(),
            clock_stop_240: scu.scu240().read().bits(),
            clock_select_280: scu.scu280().read().bits(),
            clock_select_284: scu.scu284().read().bits(),
        }
    }

    /// Final stop on success and every error path.
    /// Keep the claim: a second setup must not silently race another owner.
    ///
    /// # Safety
    /// All HCI sessions, rings and CPU users of mapped DMA buffers must have
    /// ended, and any ISR accessing them must be detached. Rings own static
    /// buffers without borrowing this board, so a mutable board borrow alone
    /// cannot prove this. Reset stops hardware but cannot invalidate a live
    /// software handle safely. A failed ring stop is permitted after its handle
    /// is dropped: confirmed reset below provides the final hardware quiescence.
    pub unsafe fn stop(&mut self) -> Result<(), &'static str> {
        if self.dma_prepared {
            self.memory.revoke();
        }
        // SAFETY: the board's PAC supplies the SCU register block and this token
        // retains exclusive ownership. Assert reset before gating the two ports.
        let scu = unsafe { &*device::Scu::ptr() };
        // SAFETY: reset only the owned HCI0/1 blocks.
        scu.scu200()
            .write(|w| unsafe { w.bits(HCI01_RESET_CLOCK_MASK) });
        settle(100_000);
        let stopped = if self.dma_prepared {
            // SAFETY: ownership from prepare_dma() still applies. Keep DMA in
            // reset on exit, even when a session could not prove engine idle.
            scu.scu220()
                .write(|w| unsafe { w.bits(I3C_DMA_RESET_MASK) });
            settle(100_000);
            let mut reset = false;
            for _ in 0..RESET_POLLS {
                if scu.scu200().read().bits() & HCI01_RESET_CLOCK_MASK == HCI01_RESET_CLOCK_MASK
                    && scu.scu220().read().bits() & I3C_DMA_RESET_MASK == I3C_DMA_RESET_MASK
                {
                    reset = true;
                    break;
                }
                core::hint::spin_loop();
            }
            if reset {
                // SAFETY: stop's caller guarantees that software users ended.
                // Reset readback confirms all owned HCI/DMA engines stopped,
                // including failed ring stops.
                unsafe { self.memory.finish() }
            } else {
                // Retain the mapping, cache bypass and board claim. Hardware may
                // still own memory; the caller must not report a successful stop.
                Err("HCI/DMA reset not confirmed; HyperRAM mapping retained")
            }
        } else {
            Ok(())
        };
        // SAFETY: stop only the owned HCI0/1 clocks, including after cleanup error.
        scu.scu240()
            .write(|w| unsafe { w.bits(HCI01_RESET_CLOCK_MASK) });
        stopped
    }
}

fn settle(iterations: u32) {
    for _ in 0..iterations {
        core::hint::spin_loop();
    }
}

/// UART clock, baud and routing are inherited from the authenticated loader.
/// Match PR #730's loader handoff: use only LSR/THR, preserving UART setup.
/// Each byte is serialized against kernel preemption.
pub fn write_console(bytes: &[u8]) -> bool {
    for &byte in bytes {
        if byte == b'\n' && !write_byte(b'\r') {
            return false;
        }
        if !write_byte(byte) {
            return false;
        }
    }
    true
}

fn write_byte(byte: u8) -> bool {
    for _ in 0..UART_POLLS {
        if critical_section::with(|_| {
            // SAFETY: the board's PAC supplies the loader UART register block.
            // All image console access uses this interrupt-masked boundary.
            let uart = unsafe { &*device::Uart5::ptr() };
            if !uart.uartlsr().read().thre().bit() {
                return false;
            }
            // SAFETY: the loader leaves the UART ready for output (DLAB=0),
            // as in PR #730. LSR reports room; this image never changes LCR.
            uart.uartthr().write(|w| unsafe { w.bits(u32::from(byte)) });
            true
        }) {
            return true;
        }
        core::hint::spin_loop();
    }
    false
}
