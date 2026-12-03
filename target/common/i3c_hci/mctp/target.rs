// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
//! CM4-derived target flow: write -> queue IBI/read -> signal -> completions.
use crate::{Log, ROUNDS, RX_CAPACITY, Result, mode_name};
use i3c_hci::{I3cHciError, I3cTarget, IoMode, TargetEvent};

const PIO_DRAIN_BURST: u32 = 16;
const COMPLETION_POLLS: u32 = 10_000_000; // Iterations, not microseconds.

fn failure(
    io: IoMode,
    pio_error: &mut Option<I3cHciError>,
    log: Log,
    stage: &'static str,
    error: I3cHciError,
) -> &'static str {
    if io == IoMode::Pio {
        // Queue/start failures can leave partially submitted work too. Return
        // promptly to the owner's shutdown path, without stalling RX for UART.
        *pio_error = Some(error);
    } else {
        error!(log, "{} {}: {:?}", mode_name(io), stage, error);
    }
    stage
}

fn poll(
    bus: &mut dyn I3cTarget,
    rx: &mut [u8],
    io: IoMode,
    idle: bool,
    pio_error: &mut Option<I3cHciError>,
    log: Log,
) -> Result<Option<TargetEvent>> {
    // Drain discovery notifications back-to-back, without logging or delaying
    // between responses. Return application-owned events immediately so their
    // RX bytes cannot be overwritten. DMA retains its one-event polling path.
    let burst = if io == IoMode::Pio && idle {
        PIO_DRAIN_BURST
    } else {
        1
    };
    for _ in 0..burst {
        match bus.poll_event(rx) {
            Ok(Some(TargetEvent::CccReceived { .. } | TargetEvent::Other))
                if io == IoMode::Pio && idle => {}
            Ok(event) => return Ok(event),
            Err(error) => {
                return Err(failure(io, pio_error, log, "target event failed", error));
            }
        }
    }
    Ok(None)
}

fn capture_request(
    rx: &[u8],
    len: usize,
    pending: &mut [u8],
    display: bool,
    log: Log,
) -> Result<usize> {
    let data = rx.get(..len).ok_or("target RX length exceeds buffer")?;
    if data.is_empty() {
        return Err("empty packet cannot be echoed");
    }
    let destination = pending
        .get_mut(..len)
        .ok_or("target echo exceeds capacity")?;
    destination.copy_from_slice(data);
    if display {
        info!(log, "MCTP RX len={} data={:02x?}", len, data);
    }
    Ok(len)
}

/// Echo six arbitrary packets; the caller owns session shutdown and deferred error output.
pub fn run(
    bus: &mut dyn I3cTarget,
    io: IoMode,
    pio_error: &mut Option<I3cHciError>,
    log: Log,
) -> Result<()> {
    // Linux may negotiate MRL/MWL and query identity/status before private traffic.
    let mut rx = [0u8; RX_CAPACITY];
    let mut pending = [0u8; RX_CAPACITY];
    // Preserve the current PIO packet for display after the echo completes,
    // even when a subsequent request is already saved in pending.
    let mut completed_data = [0u8; RX_CAPACITY];
    let pio = io == IoMode::Pio;
    let mode = mode_name(io);
    info!(
        log,
        "READY: start AST2700 discovery, then mctp-i3c -w <data> -r -c 6 (echo)"
    );
    let mut request_len = None;
    for round in 0..ROUNDS {
        // Operator/discovery waits have no deadline. Hardware handles CCCs; keep
        // draining their RX/CCC records so they cannot block the private write.
        while request_len.is_none() {
            match poll(bus, &mut rx, io, true, pio_error, log)? {
                Some(TargetEvent::WriteReceived { len }) => {
                    request_len = Some(capture_request(&rx, len, &mut pending, !pio, log)?);
                }
                Some(TargetEvent::CccReceived { .. }) | Some(TargetEvent::Other) => {}
                None if pio => core::hint::spin_loop(),
                None => {}
                _ => return Err("unexpected completion before request"),
            }
            if !pio {
                core::hint::spin_loop();
            }
        }
        let len = request_len.take().ok_or("target echo request missing")?;
        let data = pending
            .get(..len)
            .ok_or("pending echo length outside buffer")?;
        let address = bus.address().ok_or("target has no dynamic address")?;
        let ibi = crate::ibi_payload(address, 0xae);
        if pio {
            completed_data
                .get_mut(..len)
                .ok_or("completed echo length outside buffer")?
                .copy_from_slice(data);
        } else {
            info!(log, "MCTP TX len={} data={:02x?}", len, data);
        }
        // FIFO order matters: Linux's target pending-read flow queues IBI first,
        // then read data, then raises IBI. Both descriptors must be ready before
        // the external controller reacts; queueing read first can block the IBI.
        bus.queue_ibi(&ibi)
            .map_err(|error| failure(io, pio_error, log, "target IBI queue failed", error))?;
        bus.queue_read(data)
            .map_err(|error| failure(io, pio_error, log, "target read-data queue failed", error))?;
        bus.start_ibi().map_err(|error| {
            failure(
                io,
                pio_error,
                log,
                "IBI start failed (master must enable SIR)",
                error,
            )
        })?;

        let mut ibi_done = false;
        let mut read_done = false;
        let mut drain_left = PIO_DRAIN_BURST;
        for _ in 0..COMPLETION_POLLS {
            let event = poll(bus, &mut rx, io, false, pio_error, log)?;
            let idle = event.is_none();
            match event {
                Some(TargetEvent::IbiComplete) if !ibi_done => ibi_done = true,
                Some(TargetEvent::ReadComplete { remaining: 0 }) if !read_done => {
                    read_done = true;
                }
                Some(TargetEvent::ReadComplete { .. }) => {
                    return Err("target read incomplete or duplicate completion");
                }
                // RX records have priority over TX completions in the target API.
                // The master may already have read the response and sent its next
                // request before we consume ReadComplete. Retain its bytes separately
                // from RX scratch so later CCC notifications cannot corrupt the echo.
                Some(TargetEvent::WriteReceived { len })
                    if request_len.is_none() && round.saturating_add(1) < ROUNDS =>
                {
                    request_len = Some(capture_request(&rx, len, &mut pending, !pio, log)?);
                }
                // Queries are harmless; a bus reset/reconfiguration in the middle
                // of a pending response is not a successful exchange.
                Some(TargetEvent::CccReceived {
                    ccc: 0x8b..=0x90 | 0x94,
                    ..
                }) => {}
                Some(TargetEvent::Other) | None => {}
                _ => return Err("unexpected event while response pending"),
            }
            if ibi_done && read_done {
                // Before UART display, drain already-ready PIO notifications.
                // Bound the extra work even if the controller keeps sending.
                drain_left = drain_left.saturating_sub(1);
                if !pio || idle || drain_left == 0 {
                    break;
                }
            }
            if !pio || idle {
                core::hint::spin_loop();
            }
        }
        if !ibi_done {
            return Err("target IBI completion timeout");
        }
        if !read_done {
            return Err("AST2700 private read completion timeout");
        }
        if pio {
            let data = completed_data
                .get(..len)
                .ok_or("completed echo length outside buffer")?;
            info!(log, "MCTP RX len={} data={:02x?}", len, data);
            info!(log, "MCTP TX len={} data={:02x?}", len, data);
        }
        info!(
            log,
            "ROUND {} PASS: {} RX received, IBI={:02x?} DA={:02x}, {} TX completed",
            round,
            mode,
            ibi,
            address,
            mode
        );
    }
    Ok(())
}
