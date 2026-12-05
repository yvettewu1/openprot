// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
//! SSMCU external MCTP lifecycle; all four images share the same protocol checks.
#![no_std]

use aspeed_i3c_hci::{CommandDescriptor, CompletionMode, I3cController, I3cTarget, IoMode, config};
use ssmcu_hci_test::{Core, Result, driver_error, log, no_yield, snapshot};

#[derive(Clone, Copy)]
pub enum Role {
    Controller,
    Target,
}

fn run_port(role: Role, io: IoMode, memory: &dyn openprot_hal_dma::DmaMapper) -> Result<()> {
    let bus_id = match role {
        Role::Controller => config::CONTROLLER_BUS,
        Role::Target => config::TARGET_BUS,
    };
    let cfg = config::bus_config(bus_id).map_err(|e| driver_error("board config", e))?;
    let mode = hci_mctp_test::mode_name(io);
    match role {
        Role::Controller => {
            if !matches!(cfg.role, config::BusRole::Controller { .. }) {
                return Err("dedicated controller port has a target role");
            }
            log(
                "INF",
                format_args!(
                    "MCTP {} CONTROLLER: HCI{}; external AST2700 is target; polling only",
                    mode, bus_id
                ),
            );
        }
        Role::Target => {
            let identity = cfg.role.identity().ok_or("target identity missing")?;
            if identity.dcr != 0xcc || identity.bcr & 6 != 6 {
                return Err("board target must advertise MCTP DCR=cc and IBI payload support");
            }
            log(
                "INF",
                format_args!(
                    "MCTP {} TARGET: HCI{} PID={:012x}; external AST2700 is controller; polling only",
                    mode, bus_id, identity.pid
                ),
            );
            if io == IoMode::Pio {
                // Before bus enable: no UART formatting in the CCC receive loop.
                log(
                    "INF",
                    format_args!(
                        "PIO target polls responses; SSMCU HCI PIC routing is not configured"
                    ),
                );
            }
        }
    }
    // SAFETY: with_board holds the two-port claim. This callback owns only the
    // selected HCI session; no CM4 service, local peer, or HCI ISR is running.
    let mut core = unsafe { Core::from_board_with_io(bus_id, io, no_yield as fn(u32)) }
        .map_err(|e| driver_error("core construction", e))?;
    let mut pio_error = None;
    let mut shutdown_error = None;
    let outcome = (|| {
        core.init_configured()
            .map_err(|e| driver_error("core init", e))?;
        core.trace_timing(|args| log("INF", args));
        core.disable_irq_signals();
        match role {
            Role::Controller => {
                // Preserve the working MCTP DMA V1-only diagnostic.
                if io == IoMode::Dma && core.command_descriptor() != Some(CommandDescriptor::V1) {
                    return Err("controller command format unsupported");
                }
                let mut controller = ssmcu_hci_test::controller::<8>(&core, memory)?;
                let tested = (|| {
                    I3cController::set_completion_mode(&mut controller, CompletionMode::Polling)
                        .map_err(|e| driver_error("controller polling", e))?;
                    hci_mctp_test::controller::run(&mut controller, io, log)
                })();
                // Always stop, including ENEC bypass followed by a transfer fault.
                let stopped = controller
                    .shutdown()
                    .map_err(|e| driver_error("controller shutdown", e));
                tested.and(stopped)
            }
            Role::Target => {
                let mut target = ssmcu_hci_test::target(&core, memory, false)?;
                let tested = (|| {
                    I3cTarget::set_completion_mode(&mut target, CompletionMode::Polling).map_err(
                        |error| {
                            if io == IoMode::Pio {
                                pio_error = Some(error);
                                "target polling"
                            } else {
                                driver_error("target polling", error)
                            }
                        },
                    )?;
                    hci_mctp_test::target::run(&mut target, io, &mut pio_error, log)
                })();
                // A queue-read/start failure may leave an IBI descriptor owned
                // by hardware. Shutdown runs even after only one queue succeeds.
                let stopped = target.shutdown().map_err(|error| {
                    shutdown_error = Some(error);
                    "target shutdown"
                });
                tested.and(stopped)
            }
        }
    })();
    // Session handles have ended. Stop bus participation before deferred UART
    // diagnostics; board cleanup then confirms reset before restoring mapping.
    core.disable_irq_signals();
    core.regs().set_bus_enable(false);
    if let Some(error) = pio_error {
        driver_error("Target PIO failure (after shutdown)", error);
    }
    if let Some(error) = shutdown_error {
        driver_error("target shutdown", error);
    }
    if outcome.is_err() {
        snapshot(&core);
    }
    outcome
}

/// Standalone kernel image with shared MCTP protocol and SSMCU memory/startup.
/// No HCI IRQ is routed; other cores must not own these ports or shared DMA.
pub fn run(role: Role, io: IoMode) -> Result<()> {
    // SAFETY: the standalone image owns HCI0/1 and memory policy. run_port
    // consumes/drops every session before returning; no ISR or handle escapes.
    unsafe {
        ssmcu_hci_test::with_board(io == IoMode::Dma, |memory| {
            log(
                "INF",
                format_args!(
                    "External MCTP: remove HCI0/HCI1 jumpers; connect only the selected port to AST2700"
                ),
            );
            run_port(role, io, memory)
        })
    }
}
