// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
//! CM4 target lifecycle; exchange logic is shared with SSMCU.
use ast10x0_i3c_hci::{I3cHciCore, I3cHciTarget, IoMode};
use hci_mctp_test::mode_name;
pub type Result<T> = hci_mctp_test::Result<T>;

/// Run six write/IBI/read exchanges with an external AST2700 controller.
///
/// # Safety
/// Call once at standalone boot with exclusive ownership of SCU, HCI ports,
/// and their DMA storage. The caller must not run another bus session.
pub unsafe fn run(io: IoMode) -> Result<()> {
    // SAFETY: forwards the caller's exclusive board ownership.
    unsafe { run_with_irq(io, false) }
}

/// Select ISR draining for a PIO target; DMA retains its existing polling path.
///
/// # Safety
/// Same exclusive board ownership as run().
pub unsafe fn run_with_irq(io: IoMode, irq: bool) -> Result<()> {
    if irq && io != IoMode::Pio {
        return Err("target IRQ draining requires PIO");
    }
    let mode = mode_name(io);
    let (bus_id, config) = crate::i3c_setup::test_bus(false, io)?;
    let identity = config.role.identity().ok_or("target identity missing")?;
    if identity.dcr != 0xcc || identity.bcr & 6 != 6 {
        return Err("board target must advertise MCTP DCR=cc and IBI payload support");
    }
    cortex_m::peripheral::NVIC::mask(crate::i3c_setup::bus_interrupt(bus_id));
    // SAFETY: standalone test owns SCU, all HCI instances and their DMA storage.
    unsafe { crate::i3c_setup::prepare_loopback(&[bus_id], false) };
    crate::info!(
        "MCTP {} TARGET: HCI{} PID={:012x}; external AST2700 is controller",
        mode,
        bus_id,
        identity.pid
    );
    // SAFETY: this test exclusively owns the board's dedicated target port.
    let mut core = unsafe { I3cHciCore::from_board_with_io(bus_id, io, |_| {}) }
        .map_err(|_| "target core creation failed")?;
    let mut irq_guard = None;
    let mut pio_error = None;
    let mut shutdown_error = None;
    let outcome = (|| -> Result<()> {
        core.init_configured()
            .map_err(|_| "target core init failed")?;
        core.trace_timing(|args| crate::info!("{}", args));
        core.enable_irq_signals();
        if irq {
            irq_guard = Some(crate::i3c_setup::TargetPioIrq::register(&core)?);
        } // Otherwise NVIC stays masked: polling owns completions.
        let mut target =
            I3cHciTarget::from_configured_core(&mut core, |_| {}).map_err(|error| {
                if io == IoMode::Pio {
                    pio_error = Some(error);
                } else {
                    crate::error!("Target {} setup failed: {:?}", mode, error);
                }
                "target setup failed"
            })?;
        let result = (|| {
            if let Some(guard) = &irq_guard {
                guard.arm(&mut target)?;
            } else if io == IoMode::Pio {
                crate::info!("HCI{} PIO target polling enabled", bus_id);
            }
            hci_mctp_test::target::run(&mut target, io, &mut pio_error, crate::log)
        })();
        if let Some(guard) = &irq_guard {
            guard.mask();
        }
        // Always stop, including failure after queueing just one descriptor.
        // A failed stop retains the DMA memory claim in the driver.
        let stopped = target.shutdown().map_err(|error| {
            shutdown_error = Some(error);
            "target shutdown failed"
        });
        result?;
        stopped
    })();
    // Cover setup failures too; no interrupt can outlive its target session.
    drop(irq_guard);
    if io == IoMode::Pio {
        // Session ownership has ended. Disable bus participation before slow
        // UART output so diagnostics cannot cause a new FIFO backlog.
        core.disable_irq_signals();
        core.regs().set_bus_enable(false);
    }
    if let Some(error) = pio_error {
        crate::error!("Target PIO failure (after shutdown): {:?}", error);
    }
    if let Some(error) = shutdown_error {
        crate::error!("Target {} shutdown failed: {:?}", mode, error);
        if io == IoMode::Dma {
            crate::error!("DMA memory remains reserved");
        }
    }
    if outcome.is_err() {
        crate::i3c_setup::show_loopback_failure(core.regs(), io);
    }
    core.disable_irq_signals();
    outcome
}

/// Report the result only after run() has completed target shutdown.
pub fn finish(result: Result<()>, io: IoMode) -> ! {
    match result {
        Ok(()) => crate::write_all(b"TEST_RESULT:PASS\n"),
        Err(error) => {
            crate::error!("MCTP {} target test failed: {}", mode_name(io), error);
            crate::write_all(b"TEST_RESULT:FAIL\n");
        }
    }
    loop {
        core::hint::spin_loop();
    }
}
