// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

//! Shared polling loopback lifecycle and protocol checks for SSMCU HCI tests.

#![no_std]

use aspeed_i3c_hci::{
    CompletionMode, Controller, ControllerEvent, I3cController, I3cDevice, I3cHciCore, I3cHciError,
    I3cHciMaster, I3cHciTarget, I3cTarget, IoMode, Ring, TargetEvent, config,
};
use ssmcu_board::LoopbackBoard;

pub type Result<T> = core::result::Result<T, &'static str>;
type Core = I3cHciCore<fn(u32)>;
const POLLS: u32 = 1_000_000;
const IBI: [u8; 2] = [0xae, 0x2b];

macro_rules! info {
    ($($arg:tt)*) => {
        console_backend::print(format_args!("[INF] {}\n", format_args!($($arg)*)))
    };
}

fn driver_error(stage: &'static str, error: I3cHciError) -> &'static str {
    console_backend::print(format_args!("[ERR] {}: {:?}\n", stage, error));
    stage
}

// Only used after rejecting an event, never while draining a valid PIO response.
fn unexpected_target_event(reason: &'static str, event: TargetEvent, rx: &[u8]) -> &'static str {
    let len = match event {
        TargetEvent::CccReceived { len, .. } | TargetEvent::WriteReceived { len } => len,
        _ => 0,
    };
    let prefix = match rx.get(..len.min(rx.len()).min(8)) {
        Some(bytes) => bytes,
        None => &[],
    };
    console_backend::print(format_args!(
        "[ERR] {}: event={:?} RX_PREFIX={:02x?}\n",
        reason, event, prefix
    ));
    reason
}

fn no_yield(_: u32) {}

fn settle() {
    // Preserve the proven loopback's short hardware-settling delay. Iterations,
    // not microseconds; completion and event waits remain separately bounded.
    for _ in 0..0x10_0000 {
        core::hint::spin_loop();
    }
}

fn next_target(target: &mut dyn I3cTarget, rx: &mut [u8]) -> Result<TargetEvent> {
    for _ in 0..POLLS {
        if let Some(event) = target
            .poll_event(rx)
            .map_err(|e| driver_error("target event", e))?
        {
            return Ok(event);
        }
        core::hint::spin_loop();
    }
    Err("target event timeout")
}

fn discover(
    controller: &mut dyn I3cController,
    target: &mut dyn I3cTarget,
    pid: u64,
    rx: &mut [u8],
    core: &Core,
) -> Result<I3cDevice> {
    controller
        .discover()
        .map_err(|e| driver_error("ENTDAA", e))?;
    let device = controller
        .device_by_pid(pid)
        .ok_or("local target not discovered")?;
    if target.address() != Some(device.dynamic_addr) {
        return Err("controller/target dynamic addresses differ");
    }

    // DAA may issue more than one command. Drain every available notification
    // before ENEC so this single-thread loopback does not fill the target FIFO.
    let mut drained = false;
    for _ in 0..POLLS {
        match target
            .poll_event(rx)
            .map_err(|e| driver_error("target discovery event", e))?
        {
            Some(TargetEvent::CccReceived { ccc: 0x07, len: 0 }) => {}
            None => {
                drained = true;
                break;
            }
            Some(event) => {
                return Err(unexpected_target_event(
                    "unexpected target event during discovery",
                    event,
                    rx,
                ));
            }
        }
    }
    if !drained {
        return Err("target discovery drain timeout");
    }
    let _ = core.clear_hc_irq();
    controller
        .enable_ibi(device, 2)
        .map_err(|e| driver_error("ENEC", e))?;
    let mut enec_seen = false;
    for _ in 0..POLLS {
        match target
            .poll_event(rx)
            .map_err(|e| driver_error("target ENEC event", e))?
        {
            // Allow a late DAA notification, as the existing CM4 loopback does.
            Some(TargetEvent::CccReceived { ccc: 0x07, len: 0 }) | None => {}
            Some(TargetEvent::CccReceived { ccc: 0x80, len: 1 }) if rx.first() == Some(&1) => {
                enec_seen = true;
            }
            Some(event) => {
                return Err(unexpected_target_event(
                    "expected target ENEC payload 01",
                    event,
                    rx,
                ));
            }
        }
        if enec_seen && target.ibi_enabled() {
            break;
        }
        core::hint::spin_loop();
    }
    if !enec_seen || !target.ibi_enabled() {
        return Err("target ENEC notification or SIR enable missing");
    }
    let _ = core.clear_hc_irq();
    Ok(device)
}

fn exchange(
    controller: &mut dyn I3cController,
    target: &mut dyn I3cTarget,
    device: I3cDevice,
    data: &[u8],
) -> Result<()> {
    let mut target_rx = [0u8; 64];
    controller
        .write(device, data)
        .map_err(|e| driver_error("private write", e))?;
    match next_target(target, &mut target_rx)? {
        TargetEvent::WriteReceived { len }
            if len == data.len() && target_rx.get(..len) == Some(data) => {}
        _ => return Err("target write data/length mismatch"),
    }

    // Copy the validated RX before later events reuse the scratch buffer.
    let echo = target_rx;
    target
        .queue_ibi(&IBI)
        .map_err(|e| driver_error("queue IBI", e))?;
    target
        .start_ibi()
        .map_err(|e| driver_error("start IBI", e))?;
    settle();
    let mut payload = [0u8; 8];
    let mut controller_done = false;
    let mut target_done = false;
    for _ in 0..POLLS {
        if !controller_done {
            if let Some(event) = controller
                .poll_event(&mut payload)
                .map_err(|e| driver_error("controller IBI", e))?
            {
                if event
                    != (ControllerEvent::TargetInterrupt {
                        dynamic_addr: device.dynamic_addr,
                        payload_len: IBI.len(),
                    })
                    || payload.get(..IBI.len()) != Some(IBI.as_slice())
                {
                    return Err("IBI address/payload mismatch");
                }
                controller_done = true;
            }
        }
        if !target_done {
            if let Some(event) = target
                .poll_event(&mut target_rx)
                .map_err(|e| driver_error("target IBI completion", e))?
            {
                if event != TargetEvent::IbiComplete {
                    return Err("unexpected target event during IBI");
                }
                target_done = true;
            }
        }
        if controller_done && target_done {
            break;
        }
        core::hint::spin_loop();
    }
    if !controller_done || !target_done {
        return Err("IBI receive/completion timeout");
    }

    // Echo the actual received bytes, preserving target command FIFO order:
    // complete IBI first, then queue private-read data.
    target
        .queue_read(
            echo.get(..data.len())
                .ok_or("echo length outside test buffer")?,
        )
        .map_err(|e| driver_error("queue read", e))?;
    settle();
    let mut read = [0u8; 64];
    let destination = read.get_mut(..data.len()).ok_or("read buffer too small")?;
    let len = controller
        .read(device, destination)
        .map_err(|e| driver_error("private read", e))?;
    if len != data.len() || destination != data {
        return Err("controller read data/length mismatch");
    }
    match next_target(target, &mut target_rx)? {
        TargetEvent::ReadComplete { remaining: 0 } => {}
        _ => return Err("target read completion mismatch"),
    }
    Ok(())
}

fn exercise(
    controller: &mut dyn I3cController,
    target: &mut dyn I3cTarget,
    pid: u64,
    core: &Core,
) -> Result<()> {
    controller
        .set_completion_mode(CompletionMode::Polling)
        .map_err(|e| driver_error("controller polling mode", e))?;
    target
        .set_completion_mode(CompletionMode::Polling)
        .map_err(|e| driver_error("target polling mode", e))?;
    let mut rx = [0u8; 64];
    if core.selected_io() == Some(IoMode::Dma) {
        info!("DMA discovery/ENEC starting");
    }
    let device = discover(controller, target, pid, &mut rx, core)?;
    info!("Local target DA={:02x}", device.dynamic_addr);

    let outcome = (|| {
        for (round, len) in [1usize, 3, 8, 15, 31, 64].into_iter().enumerate() {
            let mut data = [0u8; 64];
            for (i, byte) in data.iter_mut().enumerate() {
                *byte = (i as u8).wrapping_mul(17).wrapping_add(round as u8);
            }
            exchange(
                controller,
                target,
                device,
                data.get(..len).ok_or("invalid test length")?,
            )?;
            info!(
                "ROUND {} {} PASS: len={} write -> IBI ae 2b -> read",
                round,
                if core.selected_io() == Some(IoMode::Dma) {
                    "DMA"
                } else {
                    "PIO"
                },
                len
            );
        }
        Ok(())
    })();
    // Attempt DISEC even after a protocol failure; preserve the original error.
    let disabled = controller
        .disable_ibi(device)
        .map_err(|e| driver_error("DISEC cleanup", e));
    let drained = if disabled.is_ok() {
        match next_target(target, &mut rx) {
            Ok(TargetEvent::CccReceived { ccc: 0x81, len: 1 }) if rx.first() == Some(&1) => Ok(()),
            Ok(_) => Err("unexpected target DISEC notification"),
            Err(error) => Err(error),
        }
    } else {
        Ok(())
    };
    if let Err(error) = drained {
        console_backend::print(format_args!("[ERR] DISEC drain cleanup: {}\n", error));
    }
    outcome.and(disabled).and(drained)
}

fn snapshot(core: &Core) {
    let regs = core.regs();
    console_backend::print(format_args!(
        "[ERR] HCI{} HC={:08x} CORE={:08x} PIO={:08x} ASPEED={:08x}\n",
        regs.bus(),
        regs.hc_control(),
        regs.intr_status(),
        regs.pio_intr_status(),
        regs.aspeed_status()
    ));
    if core.selected_io() == Some(IoMode::Dma) {
        // Capture before UART output adds delay. All reads use the PAC facade
        // and are non-destructive; never pop a FIFO or acknowledge an event.
        let ring = (
            regs.dma_ring_control(),
            regs.dma_ring_status(),
            regs.dma_ring_intr_status(),
            regs.dma_ring_operation1(),
            regs.dma_ring_operation2(),
            regs.dma_ring_chunk_control(),
        );
        let engines = (
            regs.aspeed_wdma_debug_low(),
            regs.aspeed_rdma_debug_low(),
            regs.dma_ring_cr_setup(),
            regs.dma_ring_intr_status_enable(),
        );
        console_backend::print(format_args!(
            "[ERR] HCI{} DMA CONTROL={:08x} STATUS={:08x} INTR={:08x} OP1={:08x} OP2={:08x} CHUNK={:08x}\n",
            regs.bus(),
            ring.0,
            ring.1,
            ring.2,
            ring.3,
            ring.4,
            ring.5,
        ));
        console_backend::print(format_args!(
            "[ERR] HCI{} DMA WDMA={:08x} RDMA={:08x} CR_SETUP={:08x} STATUS_EN={:08x}\n",
            regs.bus(),
            engines.0,
            engines.1,
            engines.2,
            engines.3,
        ));
    }
}

fn dma_command_failure(args: core::fmt::Arguments<'_>) {
    console_backend::print(format_args!("[ERR] {}\n", args));
}

fn init_ring(core: &Core, memory: &dyn openprot_hal_dma::DmaMapper) -> Result<Ring> {
    let ring = Ring::init(core, memory)
        .map_err(|e| driver_error("DMA ring init", e.into()))?
        .with_failure_trace(dma_command_failure);
    // Status generation stays enabled; HCI sources are polled without a PIC route.
    core.disable_irq_signals();
    let regs = core.regs();
    let (command_stride, response_stride) = regs.dma_descriptor_sizes();
    info!(
        "HCI{} DMA: cmd={:08x} resp={:08x} IBI status={:08x} data={:08x} strides={}/{}/{}",
        regs.bus(),
        regs.dma_ring_cmd_base_lo(),
        regs.dma_ring_resp_base_lo(),
        regs.dma_ring_ibi_status_base_lo(),
        regs.dma_ring_ibi_data_base_lo(),
        command_stride,
        response_stride,
        regs.dma_ibi_status_stride(),
    );
    info!(
        "HCI{} DMA RUN: CONTROL={:08x} STATUS={:08x} INTR={:08x} WDMA={:08x} RDMA={:08x}",
        regs.bus(),
        regs.dma_ring_control(),
        regs.dma_ring_status(),
        regs.dma_ring_intr_status(),
        regs.aspeed_wdma_debug_low(),
        regs.aspeed_rdma_debug_low(),
    );
    Ok(ring)
}

fn run_ports(
    controller_io: IoMode,
    target_io: IoMode,
    memory: &dyn openprot_hal_dma::DmaMapper,
) -> Result<()> {
    let controller_bus = config::CONTROLLER_BUS;
    let target_bus = config::TARGET_BUS;
    if controller_bus != 0 || target_bus != 1 {
        return Err("SSMCU board setup currently requires HCI0 controller and HCI1 target");
    }
    let controller_config = config::bus_config(controller_bus)
        .map_err(|e| driver_error("controller board config", e))?;
    let target_config =
        config::bus_config(target_bus).map_err(|e| driver_error("target board config", e))?;
    let identity = target_config
        .role
        .identity()
        .ok_or("target identity missing")?;

    // SAFETY: the standalone board token owns these ports; no HCI ISR, CM4
    // service or second session accesses them. Construction performs no MMIO.
    let mut controller_core =
        unsafe { Core::from_board_with_io(controller_bus, controller_io, no_yield as fn(u32)) }
            .map_err(|e| driver_error("controller construction", e))?;
    // SAFETY: same exclusive ownership, for the distinct HCI1 port.
    let mut target_core =
        unsafe { Core::from_board_with_io(target_bus, target_io, no_yield as fn(u32)) }
            .map_err(|e| driver_error("target construction", e))?;

    let mut failure_captured = false;
    let outcome = (|| {
        target_core
            .init_configured()
            .map_err(|e| driver_error("target init", e))?;
        target_core.trace_timing(|args| info!("{}", args));
        let mut target = I3cHciTarget::new(target_core.regs(), no_yield as fn(u32))
            .with_poll_budget(target_config.poll_budget);
        if target_io == IoMode::Dma {
            target = target
                // Bring-up diagnostics for the target status/response rings.
                // The existing trace includes raw status before OP1 returns the
                // entry. PIO receive formatting remains disabled.
                .with_dma(init_ring(&target_core, memory)?.with_trace(|args| info!("{}", args)))
                .map_err(|e| driver_error("target DMA attachment", e))?;
        }
        let outcome = (|| {
            target
                .configure(&identity)
                .map_err(|e| driver_error("target identity", e))?;
            target
                .enable_with_mode(target_config.role.init_mode())
                .map_err(|e| driver_error("target enable", e))?;
            // enable_with_mode configures PIO signaling; polling needs status
            // generation but no signal to the CPU.
            target_core.disable_irq_signals();
            controller_core
                .init_configured()
                .map_err(|e| driver_error("controller init", e))?;
            controller_core.trace_timing(|args| info!("{}", args));
            controller_core.disable_irq_signals();

            let format = controller_core
                .command_descriptor()
                .ok_or("missing command format")?;
            let mut master = I3cHciMaster::new(
                controller_core.regs(),
                controller_core.sections(),
                controller_config.scl_hz,
                no_yield as fn(u32),
            )
            .with_poll_budget(controller_config.poll_budget)
            .with_command_descriptor(format);
            if controller_io == IoMode::Dma {
                master = master
                    .with_dma(init_ring(&controller_core, memory)?)
                    .map_err(|e| driver_error("controller DMA attachment", e))?;
            }
            let mut controller = Controller::<_, 4>::from_master(master)
                .map_err(|e| driver_error("controller session", e))?;
            let tested = exercise(&mut controller, &mut target, identity.pid, &controller_core);
            if tested.is_err() {
                info!("FAILURE BEFORE SESSION SHUTDOWN: capturing both HCI ports");
                snapshot(&controller_core);
                snapshot(&target_core);
                failure_captured = true;
            }
            let stopped = controller
                .shutdown()
                .map_err(|e| driver_error("controller shutdown", e));
            tested.and(stopped)
        })();
        if outcome.is_err() && !failure_captured {
            // A construction/attachment error may already have dropped the
            // controller ring, but the target session has not been stopped yet.
            info!("FAILURE BEFORE TARGET SHUTDOWN: controller may already be stopped");
            snapshot(&controller_core);
            snapshot(&target_core);
            failure_captured = true;
        }
        let stopped = target
            .shutdown()
            .map_err(|e| driver_error("target shutdown", e));
        outcome.and(stopped)
    })();

    if outcome.is_err() && !failure_captured {
        // Initialization or shutdown failed outside the live-session snapshots.
        info!("POST-SHUTDOWN FAILURE: cleanup may have changed these registers");
        snapshot(&controller_core);
        snapshot(&target_core);
    }
    controller_core.disable_irq_signals();
    target_core.disable_irq_signals();
    outcome
}

/// Run once in the standalone kernel image; no HCI ISR is registered.
/// DMA requires exclusive ownership of the shared I3C DMA engine and a
/// prepared HyperRAM pool. Other cores must not use HCI DMA or HyperRAM.
pub fn run(controller_io: IoMode, target_io: IoMode) -> Result<()> {
    let mut board = LoopbackBoard::take().ok_or("HCI ports already owned")?;
    let dma = controller_io == IoMode::Dma || target_io == IoMode::Dma;
    let outcome = (|| {
        if dma {
            // SAFETY: this standalone image owns HCI0/1, shared DMA, HyperRAM and
            // its LSU/cache policy. No CM4 service or other memory client is active.
            let memory = unsafe { board.prepare_dma() }?;
            info!(
                "HyperRAM {}: CPU={:08x} BUS={:08x} bytes={} LSU={:08x}",
                if memory.reused {
                    "reused"
                } else {
                    "initialized"
                },
                memory.cpu_base,
                memory.bus_base,
                memory.bytes,
                memory.lsu_map
            );
            info!(
                "HyperRAM DMA memory PASS: CACHE={:08x}/{:08x} CTRL={:08x} PHY={:08x}/{:08x}",
                memory.cache_regions, memory.cache_global, memory.control, memory.phy0, memory.phy1
            );
            let scu = board.dma_setup_snapshot();
            info!(
                "DMA SCU readback: 200={:08x} 220={:08x} 240={:08x} 280={:08x} 284={:08x}",
                scu.reset_200,
                scu.dma_reset_220,
                scu.clock_stop_240,
                scu.clock_select_280,
                scu.clock_select_284,
            );
        } else {
            board.prepare();
        }
        info!(
            "SSMCU LOOPBACK: HCI0 {:?} -> HCI1 {:?}; polling only",
            controller_io, target_io
        );
        info!("Wire LV SCL0-SCL1 and SDA0-SDA1; isolate AST2700; CM4 must not own HCI");
        run_ports(controller_io, target_io, &board.hci_dma_memory())
    })();
    // SAFETY: run_ports has returned and all its sessions/rings have dropped;
    // no HCI ISR is registered. Reset can now stop hardware even after a failed
    // ring shutdown, before restoring the mapping. This also runs when memory
    // preparation fails before any session exists.
    let stopped = unsafe { board.stop() };
    if let Err(error) = stopped {
        console_backend::print(format_args!("[ERR] Board cleanup failed: {}\n", error));
    }
    outcome.and(stopped)
}
