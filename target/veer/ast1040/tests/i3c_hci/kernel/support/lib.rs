// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
//! Shared standalone SSMCU HCI test setup, sessions, diagnostics and cleanup.
#![no_std]
use aspeed_i3c_hci::{
    Controller, I3cHciCore, I3cHciError, I3cHciMaster, I3cHciTarget, IoMode, Ring, config,
};
use ssmcu_board::LoopbackBoard;

pub type Result<T> = core::result::Result<T, &'static str>;
pub type Core = I3cHciCore<fn(u32)>;

pub fn log(level: &str, args: core::fmt::Arguments<'_>) {
    console_backend::print(format_args!("[{}] {}\n", level, args));
}
macro_rules! info {
    ($($arg:tt)*) => { log("INF", format_args!($($arg)*)) };
}
pub fn no_yield(_: u32) {}

pub fn driver_error(stage: &'static str, error: I3cHciError) -> &'static str {
    console_backend::print(format_args!("[ERR] {}: {:?}\n", stage, error));
    stage
}

pub fn snapshot(core: &Core) {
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

/// Attach the controller transport using the initialized board role/timing.
pub fn controller<'a, const N: usize>(
    core: &'a Core,
    memory: &dyn openprot_hal_dma::DmaMapper,
) -> Result<Controller<'a, fn(u32), N>> {
    let cfg = core
        .board_config()
        .ok_or("controller board config missing")?;
    if !matches!(cfg.role, config::BusRole::Controller { .. })
        || core.init_mode() != Some(cfg.role.init_mode())
        || core.selected_io() != Some(cfg.io_mode)
    {
        return Err("controller role/transport mismatch");
    }
    let format = core.command_descriptor().ok_or("missing command format")?;
    let mut master = I3cHciMaster::new(
        core.regs(),
        core.sections(),
        cfg.scl_hz,
        no_yield as fn(u32),
    )
    .with_poll_budget(cfg.poll_budget)
    .with_command_descriptor(format);
    if cfg.io_mode == IoMode::Dma {
        master = master
            .with_dma(init_ring(core, memory)?)
            .map_err(|e| driver_error("controller DMA attachment", e))?;
    }
    Controller::<_, N>::from_master(master).map_err(|e| driver_error("controller session", e))
}

/// Configure/enable the target only after its DMA ring is ready, when selected.
/// RX formatting remains off for PIO; loopback may opt into DMA diagnostics.
pub fn target<'a>(
    core: &'a Core,
    memory: &dyn openprot_hal_dma::DmaMapper,
    trace_dma: bool,
) -> Result<I3cHciTarget<'a, fn(u32)>> {
    let cfg = core.board_config().ok_or("target board config missing")?;
    let identity = cfg.role.identity().ok_or("target identity missing")?;
    if core.init_mode() != Some(cfg.role.init_mode()) || core.selected_io() != Some(cfg.io_mode) {
        return Err("target role/transport mismatch");
    }
    let mut target =
        I3cHciTarget::new(core.regs(), no_yield as fn(u32)).with_poll_budget(cfg.poll_budget);
    if cfg.io_mode == IoMode::Dma {
        let mut ring = init_ring(core, memory)?;
        if trace_dma {
            ring = ring.with_trace(|args| info!("{}", args));
        }
        target = target
            .with_dma(ring)
            .map_err(|e| driver_error("target DMA attachment", e))?;
    }
    let configured = target
        .configure(&identity)
        .and_then(|_| target.enable_with_mode(cfg.role.init_mode()));
    core.disable_irq_signals(); // Status remains enabled; PIC routing is unknown.
    if let Err(error) = configured {
        let stopped = target.shutdown();
        // The session has ended; stop bus participation before slow setup/error
        // output. Board cleanup still owns the final reset and mapping lifetime.
        core.disable_irq_signals();
        core.regs().set_bus_enable(false);
        if let Err(stop_error) = stopped {
            driver_error("target setup shutdown", stop_error);
        }
        return Err(driver_error("target setup", error));
    }
    Ok(target)
}

/// Own board/mapping until the callback's sessions have ended, then always stop.
///
/// # Safety
/// The standalone image must exclusively own HCI0/1, shared DMA and the memory
/// policy. The callback must end every session/ring and CPU buffer user before
/// returning, without leaving an ISR or software handle accessing them.
pub unsafe fn with_board(
    dma: bool,
    test: impl FnOnce(&dyn openprot_hal_dma::DmaMapper) -> Result<()>,
) -> Result<()> {
    if config::CONTROLLER_BUS != 0 || config::TARGET_BUS != 1 {
        return Err("SSMCU board setup currently requires HCI0 controller and HCI1 target");
    }
    let mut board = LoopbackBoard::take().ok_or("HCI ports already owned")?;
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
        test(&board.hci_dma_memory())
    })();
    // SAFETY: the synchronous callback returned and all its sessions/rings dropped;
    // no HCI ISR is registered. Reset can now stop hardware even after a failed
    // ring shutdown, before restoring the mapping. This also runs when memory
    // preparation fails before any session exists.
    let stopped = unsafe { board.stop() };
    if let Err(error) = stopped {
        console_backend::print(format_args!("[ERR] Board cleanup failed: {}\n", error));
    }
    outcome.and(stopped)
}
