// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

//! UART12/BMC-UART access for the AST1040 replacement kernel test image.
//! Linked only by its runtime. The loader owns clock/baud/pinmux setup; all
//! subsequent console writes in that image use this boundary. It never exposes
//! a register reference, retains a buffer, or takes a kernel lock.

/// Keep the loader's baud/FIFO setup and select THR instead of divisor access.
pub fn prepare_console() {
    cortex_m::interrupt::free(|_| {
        // SAFETY: this image exclusively owns UART12 (PAC Uart5). CPU interrupt
        // masking serializes task/ISR register access on this single-core MCU;
        // the mapped PAC reference stays inside this access.
        let uart = unsafe { &*ast1080_pac::Uart5::ptr() };
        uart.uartlcr().modify(|_, w| w.dlab().clear_bit());
        // SAFETY: disable UART interrupt sources; console TX is polled.
        uart.uartier().write(|w| unsafe { w.bits(0) });
    });
}

/// Try one TX byte. Never waits for FIFO space and never changes UART setup.
/// The ready check and write are indivisible with respect to IRQ preemption,
/// so another context cannot consume space between the check and write.
pub fn try_write_console_byte(byte: u8) -> bool {
    cortex_m::interrupt::free(|_| {
        // SAFETY: the same exclusive image ownership and short interrupt-masked
        // access as prepare_console. No register reference escapes.
        let uart = unsafe { &*ast1080_pac::Uart5::ptr() };
        if !uart.uartlsr().read().thre().bit() {
            return false;
        }
        // SAFETY: DLAB was cleared by prepare_console before enabling HCI IRQs;
        // only the byte-wide TX value is written through the PAC.
        uart.uartthr().write(|w| unsafe { w.bits(u32::from(byte)) });
        true
    })
}
