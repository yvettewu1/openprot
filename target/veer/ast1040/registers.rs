// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

//! Board boundary for SCU/UART through the PAC and the MCI watchdog through
//! the existing VeeR watchdog driver.
//! The image exclusively owns HCI0/HCI1 and their LV pins. Other HCI clocks,
//! the shared DMA reset and cache settings are deliberately not modified.

use core::{cell::Cell, marker::PhantomData};
use critical_section::Mutex;

const HCI01_RESET_CLOCK_MASK: u32 = 0x0003_0000;
const UART_POLLS: u32 = 1_000_000;
static CLAIMED: Mutex<Cell<bool>> = Mutex::new(Cell::new(false));

pub struct LoopbackBoard {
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
                    _not_send_sync: PhantomData,
                })
            }
        })
    }

    pub fn prepare(&mut self) {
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
        // SAFETY: W1C clock-stop bits for HCI0/1.
        scu.scu244()
            .write(|w| unsafe { w.bits(HCI01_RESET_CLOCK_MASK) });
        settle(100_000);
    }

    /// Final stop on success and every error path, after session borrows end.
    /// Keep the claim: a second setup must not silently race another owner.
    pub fn stop(&mut self) {
        // SAFETY: the board's PAC supplies the SCU register block and this token
        // retains exclusive ownership. Assert reset before gating the two ports.
        let scu = unsafe { &*device::Scu::ptr() };
        // SAFETY: reset only the owned HCI0/1 blocks.
        scu.scu200()
            .write(|w| unsafe { w.bits(HCI01_RESET_CLOCK_MASK) });
        settle(100_000);
        // SAFETY: stop only the owned HCI0/1 clocks.
        scu.scu240()
            .write(|w| unsafe { w.bits(HCI01_RESET_CLOCK_MASK) });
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
