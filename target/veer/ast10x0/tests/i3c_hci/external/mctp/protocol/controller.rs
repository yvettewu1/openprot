// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
//! CM4-derived controller flow: IBI -> private read -> echo private write.
use crate::{Log, ROUNDS, RX_CAPACITY, Result, mode_name};
use i3c_hci::{ControllerEvent, I3cController, I3cDevice, IoMode};

fn wait_notification(
    bus: &mut (impl I3cController + ?Sized),
    device: I3cDevice,
    io: IoMode,
    notification: &mut [u8],
    log: Log,
) -> Result<usize> {
    loop {
        match bus.poll_event(notification).map_err(|error| {
            error!(log, "IBI receive failed: {:?}", error);
            "IBI receive failed"
        })? {
            None => core::hint::spin_loop(),
            Some(ControllerEvent::TargetInterrupt {
                dynamic_addr,
                payload_len,
            }) => {
                if dynamic_addr != device.dynamic_addr {
                    if io == IoMode::Dma {
                        // Preserve the DMA diagnostic's source-filter policy.
                        error!(
                            log,
                            "Ignoring IBI from unexpected source {:02x}", dynamic_addr
                        );
                        continue;
                    }
                    return Err("IBI source mismatch");
                }
                let valid_len = match io {
                    IoMode::Dma => payload_len == 2,
                    IoMode::Pio => (1..=2).contains(&payload_len),
                };
                if !valid_len || notification.first().copied().ok_or("missing IBI MDB")? != 0xae {
                    return Err("IBI is not an MCTP pending-read notification");
                }
                // Keep the PIO optional-PEC check and the DMA diagnostic policy.
                if io == IoMode::Pio && payload_len == 2 {
                    let [_, expected_pec] = crate::ibi_payload(dynamic_addr, 0xae);
                    if notification.get(1).copied() != Some(expected_pec) {
                        return Err("IBI PEC mismatch");
                    }
                }
                return Ok(payload_len);
            }
            Some(_) => return Err("unexpected controller event"),
        }
    }
}

fn echo_packets(
    bus: &mut (impl I3cController + ?Sized),
    device: I3cDevice,
    io: IoMode,
    log: Log,
) -> Result<()> {
    match (io, bus.enable_ibi(device, 2)) {
        (IoMode::Dma, Ok(())) => {
            info!(log, "ENEC completed (diagnostic bypass enabled)");
        }
        (IoMode::Dma, Err(error)) => {
            // Preserve the explicit ENEC diagnostic bypass. Driver response
            // validation and command-fault protection are not bypassed.
            info!(log, "ENEC error (diagnostic bypass): {:?}", error);
        }
        (IoMode::Pio, Err(error)) => {
            error!(log, "Enable IBI failed: {:?}", error);
            return Err("enable IBI failed");
        }
        (IoMode::Pio, Ok(())) => {}
    }
    info!(
        log,
        "READY: AST2700 target mctp-i3c -w <data> -r -c 6; echo up to 128 bytes"
    );
    let mut notification = [0u8; 128];
    let mut packet = [0u8; RX_CAPACITY];
    for round in 0..ROUNDS {
        let payload_len = wait_notification(bus, device, io, &mut notification, log)?;
        // Read promptly: the Linux target has a pending-read timeout.
        let len = bus.read(device, &mut packet).map_err(|error| {
            error!(log, "Private read failed: {:?}", error);
            "private read failed"
        })?;
        let data = packet.get(..len).ok_or("read exceeds receive capacity")?;
        if data.is_empty() {
            return Err("empty packet cannot be echoed");
        }
        info!(
            log,
            "IBI source={:02x} payload={:02x?}",
            device.dynamic_addr,
            notification
                .get(..payload_len)
                .ok_or("IBI exceeds notification buffer")?
        );
        info!(log, "MCTP RX len={} data={:02x?}", len, data);
        // Echo precisely the actual bytes, without framing, padding or data PEC.
        // The synchronous driver owns/copies the buffer until completion.
        bus.write(device, data).map_err(|error| {
            error!(log, "Echo private write failed: {:?}", error);
            "echo private write failed"
        })?;
        info!(log, "MCTP TX len={} data={:02x?}", len, data);
        info!(log, "ROUND {} {} ECHO PASS", round, mode_name(io));
    }
    Ok(())
}

/// Discover one MCTP peer, then echo six packets. The caller owns shutdown.
pub fn run(bus: &mut (impl I3cController + ?Sized), io: IoMode, log: Log) -> Result<()> {
    bus.discover().map_err(|error| {
        error!(log, "Discovery failed: {:?}", error);
        "discovery failed"
    })?;
    let device = (8..0x7f)
        .filter_map(|address| bus.device_by_address(address))
        .find(|device| device.dcr == 0xcc && device.bcr & 6 == 6)
        .ok_or("No MCTP target with IBI payload support discovered")?;
    info!(
        log,
        "Target DA={:02x} PID={:012x}", device.dynamic_addr, device.pid
    );

    let result = echo_packets(bus, device, io, log);
    if io == IoMode::Dma {
        // Keep the DMA diagnostic's existing stop-only cleanup and ENEC bypass.
        // The shared controller runner stops its ring on success or error.
        return result;
    }
    // PIO attempts IBI cleanup even after a partially successful ENEC or a
    // protocol failure. Preserve the original failure if cleanup also fails.
    let cleanup = bus.disable_ibi(device).map_err(|error| {
        error!(log, "Disable IBI cleanup failed: {:?}", error);
        "disable IBI failed"
    });
    result?;
    cleanup
}
