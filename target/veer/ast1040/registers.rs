// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

//! PAC boundary for the standalone SSMCU test's SCU and loader UART.
//! The image exclusively owns HCI0/HCI1 and their LV pins. Other HCI clocks,
//! the shared DMA reset and cache settings are deliberately not modified.

use core::{cell::Cell, marker::PhantomData};
use critical_section::Mutex;

const HCI01_RESET_CLOCK_MASK: u32 = 0x0003_0000;
const UART_POLLS: u32 = 1_000_000;
static CLAIMED: Mutex<Cell<bool>> = Mutex::new(Cell::new(false));

/// Verify the selected PAC before touching peripherals. These constants are
/// checks, never alternate MMIO pointers or CM4-to-SSMCU address translation.
pub fn pac_matches_ssmcu() -> bool {
    device::I3c::ptr() as usize == 0x34c2_0000
        && device::I3c1::ptr() as usize == 0x34c2_1000
        && device::Scu::ptr() as usize == 0x34c0_2000
        && device::Uart5::ptr() as usize == 0x34c3_3c00
}

pub struct LoopbackBoard {
    _not_send_sync: PhantomData<*const ()>,
}

impl LoopbackBoard {
    /// Take the test's two ports once. The standalone image must not run the
    /// CM4 HCI tests or another core's HCI driver at the same time.
    pub fn take() -> Option<Self> {
        if !pac_matches_ssmcu() {
            return None;
        }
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
        // SAFETY: take() verified the PAC address. This single-thread test owns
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
        // SAFETY: this board token retains exclusive ownership and the PAC was
        // checked by take(). Assert reset before gating the two ports.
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
/// Each byte is serialized against kernel preemption; no UART IRQ is enabled.
pub fn write_console(bytes: &[u8]) -> bool {
    if device::Uart5::ptr() as usize != 0x34c3_3c00 {
        return false;
    }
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
            // SAFETY: write_console verified the SSMCU PAC UART address.
            // All image console access uses this interrupt-masked boundary.
            let uart = unsafe { &*device::Uart5::ptr() };
            uart.uartlcr().modify(|_, w| w.dlab().clear_bit());
            // SAFETY: use polling only; preserve the loader baud/FIFO setup.
            uart.uartier().write(|w| unsafe { w.bits(0) });
            if !uart.uartlsr().read().thre().bit() {
                return false;
            }
            // SAFETY: THR is selected (DLAB=0) and has room for this byte.
            uart.uartthr().write(|w| unsafe { w.bits(u32::from(byte)) });
            true
        }) {
            return true;
        }
        core::hint::spin_loop();
    }
    false
}
