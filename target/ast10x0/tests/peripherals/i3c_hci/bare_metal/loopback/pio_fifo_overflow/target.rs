// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
//! Intentionally starve the target response FIFO to test the internal-error hypothesis.
#![no_std]
#![no_main]

use ast10x0_i3c_hci::{
    CommandDescriptor, HC_CONTROL_ABORT, HC_CONTROL_BUS_ENABLE, HC_CONTROL_PIO_MODE,
    HC_CONTROL_RESUME, I3C_CCC_GETBCR, I3cController, I3cHciError, I3cHciRegisters, I3cTarget,
    INTR_HC_INTERNAL_ERR, IoMode, PioTargetFifoState, TargetEvent,
};
use bare_metal::i3c_loopback::{Core, Result};

const POLLS: u32 = 1_000_000;
const DEPTH: usize = 4;
const FULL_HOLD_POLLS: u32 = 10_000;
const PIO_RESP_READY: u32 = 1 << 4;
const PIO_ERRORS: u32 = (1 << 9) | (1 << 5); // TRANSFER_ERR / TRANSFER_ABORT.
const RUNNING: u32 = HC_CONTROL_BUS_ENABLE | HC_CONTROL_PIO_MODE;
const SUSPENDED: u32 = RUNNING | HC_CONTROL_RESUME; // 0xc0000040 on a PIO target.

fn snapshot(regs: &I3cHciRegisters) -> PioTargetFifoState {
    PioTargetFifoState {
        hc_control: regs.hc_control(),
        core_status: regs.intr_status(),
        pio_status: regs.pio_intr_status(),
        queue_ptr0: regs.aspeed_queue_pointers(),
        queue_ptr1: regs.aspeed_rx_queue_pointers(),
    }
}

fn response_write(state: PioTargetFifoState) -> u32 {
    (state.queue_ptr0 >> 4) & 3
}

fn response_read(state: PioTargetFifoState) -> u32 {
    (state.queue_ptr0 >> 6) & 3
}

fn healthy(state: PioTargetFifoState) -> bool {
    state.hc_control == RUNNING && state.core_status == 0 && state.pio_status & PIO_ERRORS == 0
}

fn empty(state: PioTargetFifoState) -> bool {
    healthy(state)
        && state.pio_status & PIO_RESP_READY == 0
        && response_write(state) == response_read(state)
}

fn signature(state: PioTargetFifoState) -> bool {
    state.hc_control == SUSPENDED && state.core_status == INTR_HC_INTERNAL_ERR
}

#[derive(Clone, Copy)]
struct Probe {
    result: core::result::Result<usize, I3cHciError>,
    bcr: u8,
    state: PioTargetFifoState,
}

struct Capture {
    baseline: Option<PioTargetFifoState>,
    full_hold: Option<PioTargetFifoState>,
    probes: [Option<Probe>; DEPTH + 1],
}

impl Capture {
    fn dump(&self, bus: u8) {
        if let Some(state) = self.baseline {
            dump_state(bus, 0, state);
        }
        for (index, probe) in self.probes.iter().enumerate() {
            if index == DEPTH {
                if let Some(state) = self.full_hold {
                    bare_metal::info!(
                        "Full FIFO hold before fifth CCC (up to {} polls)",
                        FULL_HOLD_POLLS
                    );
                    dump_state(bus, DEPTH, state);
                }
            }
            if let Some(probe) = probe {
                bare_metal::info!(
                    "GETBCR #{} controller result={:?} BCR={:02x}",
                    index + 1,
                    probe.result,
                    probe.bcr
                );
                dump_state(bus, index + 1, probe.state);
            }
        }
    }
}

fn dump_state(bus: u8, sent: usize, state: PioTargetFifoState) {
    bare_metal::info!(
        "HCI{} after {} held CCCs: HC={:08x} CORE={:08x} PIO={:08x} PTR0={:08x} PTR1={:08x} RESP W/R={}/{} RX W/R={}/{}",
        bus,
        sent,
        state.hc_control,
        state.core_status,
        state.pio_status,
        state.queue_ptr0,
        state.queue_ptr1,
        response_write(state),
        response_read(state),
        state.queue_ptr1 & 0x1f,
        (state.queue_ptr1 >> 8) & 0x1f
    );
}

fn exercise(
    core: &Core,
    peer_core: &Core,
    master: &mut dyn I3cController,
    peer: &mut dyn I3cTarget,
    pid: u64,
    capture: &mut Capture,
) -> Result<()> {
    let regs = peer_core.regs();
    let queue_size = regs.pio_queue_size();
    bare_metal::info!(
        "PIO FIFO overflow diagnostic: HCI{} QUEUE_SIZE={:08x} response depth={}",
        regs.bus(),
        queue_size,
        queue_size & 0xff
    );
    // ASPEED pointer fields below are two bits; do not apply this experiment to
    // a different queue depth. CR_QUEUE_SIZE is a literal entry count.
    if queue_size & 0xff != DEPTH as u32 {
        return Err("FIFO diagnostic requires a four-entry response queue");
    }
    if (regs.pio_queue_thld_ctrl() >> 8) & 0xff != 1 {
        return Err("FIFO diagnostic requires response threshold one");
    }

    let mut rx = [0u8; 16];
    let device = bare_metal::i3c_loopback::discover_and_enable_ibi(
        core, peer_core, master, peer, pid, &mut rx, POLLS,
    )?;
    if !empty(snapshot(regs)) {
        return Err("target not running with an empty response queue after discovery");
    }

    // Control phase: the same five commands must work when each notification is
    // consumed. GETBCR is served by hardware and its target notification has no
    // RX payload, keeping RX FIFO pressure out of the experiment.
    for _ in 0..=DEPTH {
        let mut bcr = [0u8; 1];
        let len = master
            .ccc_read(device, I3C_CCC_GETBCR, &mut bcr)
            .map_err(|error| {
                bare_metal::error!("GETBCR control phase failed: {:?}", error);
                "control-phase GETBCR failed"
            })?;
        if len != 1 || bcr[0] != device.bcr {
            return Err("control-phase GETBCR returned unexpected BCR/length");
        }
        match bare_metal::i3c_loopback::next_target_event(peer, &mut rx, POLLS)? {
            TargetEvent::CccReceived {
                ccc: I3C_CCC_GETBCR,
                len: 0,
            } => {}
            _ => return Err("control-phase target notification is not GETBCR"),
        }
        if !empty(snapshot(regs)) {
            return Err("control-phase target faulted or response queue did not empty");
        }
    }
    bare_metal::info!("Control PASS: five GETBCR notifications drained individually");
    bare_metal::info!("Holding four GETBCR responses, then issuing a fifth; target polling paused");

    let baseline = snapshot(regs);
    capture.baseline = Some(baseline);
    if !empty(baseline) {
        return Err("target not empty immediately before FIFO fill");
    }

    // From here to the final capture, never poll the target, read its response
    // port, acknowledge its interrupts, reset queues, or format UART messages.
    // The shared runner keeps both NVIC lines masked; no ISR consumes entries.
    for index in 0..DEPTH {
        let mut bcr = [0u8; 1];
        let result = master.ccc_read(device, I3C_CCC_GETBCR, &mut bcr);
        let expected_write = (response_write(baseline) + index as u32 + 1) % DEPTH as u32;
        let mut state = snapshot(regs);
        for _ in 0..POLLS {
            if !healthy(state)
                || (response_write(state) == expected_write
                    && state.pio_status & PIO_RESP_READY != 0)
            {
                break;
            }
            core::hint::spin_loop();
            state = snapshot(regs);
        }
        capture.probes[index] = Some(Probe {
            result,
            bcr: bcr[0],
            state,
        });
        if !healthy(state) {
            return Err("target faulted before fifth CCC; inspect first failing fill snapshot");
        }
        if result != Ok(1) || bcr[0] != device.bcr {
            return Err("controller GETBCR failed before fifth CCC");
        }
        if response_write(state) != expected_write
            || response_read(state) != response_read(baseline)
            || state.pio_status & PIO_RESP_READY == 0
        {
            return Err("response FIFO did not retain the expected CCC count");
        }
        if state.queue_ptr1 != baseline.queue_ptr1 {
            return Err("RX/IBI pointers changed during response-only FIFO fill");
        }
    }

    // Let any delayed fault from the fourth response become visible before
    // sending the fifth. This is status-only observation, not target service.
    let mut held = snapshot(regs);
    for _ in 0..FULL_HOLD_POLLS {
        if !healthy(held) {
            break;
        }
        core::hint::spin_loop();
        held = snapshot(regs);
    }
    capture.full_hold = Some(held);
    if !healthy(held) {
        return Err("target faulted while holding four responses, before fifth CCC");
    }
    if response_write(held) != response_write(baseline)
        || response_read(held) != response_read(baseline)
        || held.pio_status & PIO_RESP_READY == 0
        || held.queue_ptr1 != baseline.queue_ptr1
    {
        return Err("four responses did not remain queued before fifth CCC");
    }

    // Four successful CCCs + four observed write advances + no read advances +
    // RESP_READY distinguish full from empty even though W/R wrap to equality.
    let mut bcr = [0u8; 1];
    let result = master.ccc_read(device, I3C_CCC_GETBCR, &mut bcr);
    let mut state = snapshot(regs);
    for _ in 0..POLLS {
        if signature(state) {
            break;
        }
        core::hint::spin_loop();
        state = snapshot(regs);
    }
    capture.probes[DEPTH] = Some(Probe {
        result,
        bcr: bcr[0],
        state,
    });
    // The fifth controller transaction may succeed or fail. The target's own
    // pre-cleanup registers, not the controller result, decide reproduction.
    if !signature(state) {
        return Err("fifth CCC did not reproduce HC=c0000040 and CORE=00000400");
    }
    if response_read(state) != response_read(baseline) || state.queue_ptr1 != baseline.queue_ptr1 {
        return Err("unexpected FIFO consumer or RX/IBI activity during fifth CCC");
    }
    Ok(())
}

fn run() -> Result<()> {
    // SAFETY: standalone startup owns SCU, all HCI instances and I3C DMA.
    unsafe {
        bare_metal::i3c_loopback::run(
            IoMode::Pio,
            IoMode::Pio,
            CommandDescriptor::V1,
            |core, peer_core, master, peer, pid| {
                let mut capture = Capture {
                    baseline: None,
                    full_hold: None,
                    probes: [None; DEPTH + 1],
                };
                let outcome = exercise(core, peer_core, master, peer, pid, &mut capture);
                let final_target = snapshot(peer_core.regs());

                // This diagnostic deliberately leaves a full or faulted FIFO.
                // Stop both PIO buses on every callback exit before dumping.
                // Write RESUME/ABORT as zero: neither action may erase evidence.
                // The shared runner still owns session shutdown and IRQ cleanup.
                core.disable_irq_signals();
                peer_core.disable_irq_signals();
                let stop = HC_CONTROL_BUS_ENABLE | HC_CONTROL_RESUME | HC_CONTROL_ABORT;
                core.regs().clear_hc_control(stop);
                peer_core.regs().clear_hc_control(stop);

                capture.dump(peer_core.regs().bus());
                bare_metal::info!(
                    "Target before stop: HC={:08x} CORE={:08x} PIO={:08x}",
                    final_target.hc_control,
                    final_target.core_status,
                    final_target.pio_status
                );
                if outcome.is_ok() {
                    bare_metal::info!(
                        "FIFO overflow reproduced: four CCC responses held; fifth caused HC=c0000040 CORE=00000400"
                    );
                }
                outcome
            },
        )
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn test_main() -> ! {
    bare_metal::i3c_loopback::finish(run(), "PIO FIFO overflow diagnostic")
}
