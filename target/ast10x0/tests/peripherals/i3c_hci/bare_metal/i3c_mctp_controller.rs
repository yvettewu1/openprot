// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
//! CM4 board lifecycle for the shared external MCTP controller protocol.
use ast10x0_i3c_hci::{CommandDescriptor, IoMode};
use hci_mctp_test::mode_name;
pub type Result<T> = hci_mctp_test::Result<T>;

/// # Safety
/// Call once at standalone boot with exclusive ownership of SCU and all HCI ports.
pub unsafe fn run(io: IoMode, irq: bool) -> Result<()> {
    let format = (io == IoMode::Dma).then_some(CommandDescriptor::V1);
    // SAFETY: forward the caller's exclusive standalone board ownership;
    // the protocol callback borrows the session only for this call.
    unsafe {
        crate::i3c_controller::run(io, irq, format, |bus| {
            hci_mctp_test::controller::run(bus, io, crate::log)
        })
    }
}

/// Report only after the shared runner has shut down the controller.
pub fn finish(result: Result<()>, io: IoMode) -> ! {
    match result {
        Ok(()) => crate::write_all(b"TEST_RESULT:PASS\n"),
        Err(error) => {
            crate::error!("MCTP {} controller echo failed: {}", mode_name(io), error);
            crate::write_all(b"TEST_RESULT:FAIL\n");
        }
    }
    loop {
        core::hint::spin_loop();
    }
}
