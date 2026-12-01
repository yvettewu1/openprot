// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
//! Shared external-controller MCTP target test over PIO or DMA.
//! Applications use I3cTarget for RX, queued replies, IBI, and completion events.

use ast10x0_i3c_hci::{
    I3cHciCore, I3cHciError, I3cHciTarget, I3cTarget, IoMode, PioTargetTrace, TargetEvent,
};
use core::cell::RefCell;
use cortex_m::interrupt::{self, Mutex};

// Capture fixed-size records only. Formatting even into RAM can delay service
// of the four-entry response FIFO during external-controller discovery.
const PIO_TRACE_RECORDS: usize = 64;
const PIO_DRAIN_BURST: u32 = 16;
struct PioTrace {
    records: [Option<PioTargetTrace>; PIO_TRACE_RECORDS],
    start: usize,
    len: usize,
    overwritten: usize,
    event_error: Option<I3cHciError>,
}
impl PioTrace {
    const fn new() -> Self {
        Self {
            records: [None; PIO_TRACE_RECORDS],
            start: 0,
            len: 0,
            overwritten: 0,
            event_error: None,
        }
    }
    fn clear(&mut self) {
        self.start = 0;
        self.len = 0;
        self.overwritten = 0;
        self.event_error = None;
    }
    fn push(&mut self, record: PioTargetTrace) {
        self.records[(self.start + self.len) % PIO_TRACE_RECORDS] = Some(record);
        if self.len < PIO_TRACE_RECORDS {
            self.len += 1;
        } else {
            self.start = (self.start + 1) % PIO_TRACE_RECORDS;
            self.overwritten = self.overwritten.saturating_add(1);
        }
    }
    fn pop(&mut self) -> Option<PioTargetTrace> {
        if self.len == 0 {
            return None;
        }
        let record = self.records[self.start].take();
        self.start = (self.start + 1) % PIO_TRACE_RECORDS;
        self.len -= 1;
        record
    }
}
static PIO_TRACE: Mutex<RefCell<PioTrace>> = Mutex::new(RefCell::new(PioTrace::new()));

fn record_pio_trace(record: PioTargetTrace) {
    interrupt::free(|cs| PIO_TRACE.borrow(cs).borrow_mut().push(record));
}

fn dump_pio_trace(bus_id: u8) {
    // Standalone test only: no target session or trace producer remains active.
    let (len, overwritten, event_error) = interrupt::free(|cs| {
        let trace = PIO_TRACE.borrow(cs).borrow();
        (trace.len, trace.overwritten, trace.event_error)
    });
    if let Some(error) = event_error {
        crate::error!("Target PIO event failed (deferred): {:?}", error);
    }
    crate::info!(
        "Buffered PIO trace: {} records, {} oldest records overwritten",
        len,
        overwritten
    );
    while let Some(record) = interrupt::free(|cs| PIO_TRACE.borrow(cs).borrow_mut().pop()) {
        record.trace(bus_id, |args| crate::info!("{}", args));
    }
    interrupt::free(|cs| PIO_TRACE.borrow(cs).borrow_mut().clear());
}

pub type Result<T> = core::result::Result<T, &'static str>;
const ROUNDS: u8 = 6; // Same coverage in both modes; wraps the DMA command ring.
const COMPLETION_POLLS: u32 = 10_000_000; // Iterations, not microseconds.
const RX_CAPACITY: usize = 128;

fn poll(
    bus: &mut impl I3cTarget,
    rx: &mut [u8],
    mode: &str,
    idle: bool,
) -> Result<Option<TargetEvent>> {
    // Drain discovery notifications back-to-back, without logging or delaying
    // between responses. Return application-owned events immediately so their
    // RX bytes cannot be overwritten. DMA retains its one-event polling path.
    let burst = if mode == "PIO" && idle {
        PIO_DRAIN_BURST
    } else {
        1
    };
    for _ in 0..burst {
        match bus.poll_event(rx) {
            Ok(Some(TargetEvent::CccReceived { .. } | TargetEvent::Other))
                if mode == "PIO" && idle => {}
            Ok(event) => return Ok(event),
            Err(error) => {
                if mode == "PIO" {
                    // This diagnostic ends on the first recovered fault, even
                    // during discovery. Otherwise idle waiting hides the trace.
                    // Retain details without UART/formatting until shutdown.
                    interrupt::free(|cs| {
                        PIO_TRACE.borrow(cs).borrow_mut().event_error = Some(error)
                    });
                } else {
                    crate::error!("Target {} event failed: {:?}", mode, error);
                }
                return Err("target event failed");
            }
        }
    }
    Ok(None)
}

fn capture_request(rx: &[u8], len: usize, pending: &mut [u8], display: bool) -> Result<usize> {
    let data = rx.get(..len).ok_or("target RX length exceeds buffer")?;
    if data.is_empty() {
        return Err("empty packet cannot be echoed");
    }
    let destination = pending
        .get_mut(..len)
        .ok_or("target echo exceeds capacity")?;
    destination.copy_from_slice(data);
    if display {
        crate::info!("MCTP RX len={} data={:02x?}", len, data);
    }
    Ok(len)
}

fn exchange(bus: &mut impl I3cTarget, mode: &str) -> Result<()> {
    // Linux may negotiate MRL/MWL and query identity/status before private traffic.
    let mut rx = [0u8; RX_CAPACITY];
    let mut pending = [0u8; RX_CAPACITY];
    // Preserve the current PIO packet for display after the echo completes,
    // even when a subsequent request is already saved in pending.
    let mut completed_data = [0u8; RX_CAPACITY];
    let pio = mode == "PIO";
    crate::info!("READY: start AST2700 discovery, then mctp-i3c -w <data> -r -c 6 (echo)");
    let mut request_len = None;
    for round in 0..ROUNDS {
        // Operator/discovery waits have no deadline. Hardware handles CCCs; keep
        // draining their RX/CCC records so they cannot block the private write.
        while request_len.is_none() {
            match poll(bus, &mut rx, mode, true)? {
                Some(TargetEvent::WriteReceived { len }) => {
                    request_len = Some(capture_request(&rx, len, &mut pending, !pio)?);
                }
                Some(TargetEvent::CccReceived { .. }) | Some(TargetEvent::Other) => {}
                None if pio => {
                    // Optional operator stop, sampled only after FIFO servicing.
                    // This also exposes traces when Linux fails without a local
                    // HCI error. It does not reset or print from the receive path.
                    if matches!(crate::try_read_byte(), Some(b'd' | b'D')) {
                        return Err("PIO diagnostic dump requested; reload before retry");
                    }
                    core::hint::spin_loop();
                }
                None => {}
                _ => return Err("unexpected completion before request"),
            }
            if !pio {
                core::hint::spin_loop();
            }
        }
        let len = request_len.take().ok_or("target echo request missing")?;
        let data = &pending[..len];
        let address = bus.address().ok_or("target has no dynamic address")?;
        let ibi = crate::i3c_mctp_setup::ibi_payload(address, 0xae);
        if pio {
            completed_data[..len].copy_from_slice(data);
        } else {
            crate::info!("MCTP TX len={} data={:02x?}", len, data);
        }
        // FIFO order matters: Linux's target pending-read flow queues IBI first,
        // then read data, then raises IBI. Both descriptors must be ready before
        // the external controller reacts; queueing read first can block the IBI.
        bus.queue_ibi(&ibi).map_err(|error| {
            crate::error!("{} IBI queue failed: {:?}", mode, error);
            "target IBI queue failed"
        })?;
        bus.queue_read(data).map_err(|error| {
            crate::error!("{} read-data queue failed: {:?}", mode, error);
            "target read-data queue failed"
        })?;
        bus.start_ibi().map_err(|error| {
            crate::error!("IBI start failed (master must enable SIR): {:?}", error);
            "IBI start failed"
        })?;

        let mut ibi_done = false;
        let mut read_done = false;
        let mut drain_left = PIO_DRAIN_BURST;
        for _ in 0..COMPLETION_POLLS {
            let event = poll(bus, &mut rx, mode, false)?;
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
                    if request_len.is_none() && round + 1 < ROUNDS =>
                {
                    request_len = Some(capture_request(&rx, len, &mut pending, !pio)?);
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
                drain_left -= 1;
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
            let data = &completed_data[..len];
            crate::info!("MCTP RX len={} data={:02x?}", len, data);
            crate::info!("MCTP TX len={} data={:02x?}", len, data);
        }
        crate::info!(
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

/// Run six write/IBI/read exchanges with an external AST2700 controller.
///
/// # Safety
/// Call once at standalone boot with exclusive ownership of SCU, HCI ports,
/// and their DMA storage. The caller must not run another bus session.
pub unsafe fn run(io: IoMode) -> Result<()> {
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
    let outcome = (|| -> Result<()> {
        core.init_configured()
            .map_err(|_| "target core init failed")?;
        core.trace_timing(|args| crate::info!("{}", args));
        if io == IoMode::Pio {
            crate::info!(
                "PIO target bit-14 comparison: ASPEED_CTRL={:08x} CLOCK_STALL={}",
                core.regs().aspeed_ctrl(),
                (core.regs().aspeed_ctrl() >> 14) & 1
            );
        }
        core.enable_irq_signals();
        if irq {
            irq_guard = Some(crate::i3c_setup::TargetPioIrq::register(&core)?);
        } // Otherwise NVIC stays masked: polling owns completions.
        let mut target =
            I3cHciTarget::from_configured_core(&mut core, |_| {}).map_err(|error| {
                crate::error!("Target {} setup failed: {:?}", mode, error);
                "target setup failed"
            })?;
        if io == IoMode::Pio {
            // External-controller PIO discovery diagnostics. DMA keeps its
            // existing quiet path; this installs no interrupt handler.
            interrupt::free(|cs| PIO_TRACE.borrow(cs).borrow_mut().clear());
            // Discard a bounded amount of loader console input before arming d.
            for _ in 0..64 {
                if crate::try_read_byte().is_none() {
                    break;
                }
            }
            crate::info!(
                "Target PIO debug: stop/dump on first fault; type d to stop/dump while idle"
            );
            target = target.with_pio_target_trace(record_pio_trace);
        }
        let result = (|| {
            if let Some(guard) = &irq_guard {
                guard.arm(&mut target)?;
            }
            exchange(&mut target, mode)
        })();
        if let Some(guard) = &irq_guard {
            guard.mask();
        }
        // Always stop, including failure after queueing just one descriptor.
        // A failed stop retains the DMA memory claim in the driver.
        let stopped = target.shutdown().map_err(|error| {
            crate::error!("Target {} shutdown failed: {:?}", mode, error);
            if io == IoMode::Dma {
                crate::error!("DMA memory remains reserved");
            }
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
        let hc_before_stop = core.regs().hc_control();
        core.disable_irq_signals();
        core.regs().set_bus_enable(false);
        crate::info!(
            "PIO trace stopped: HC_BEFORE_STOP={:08x} DA={:02x?} SIR_ENABLED={}",
            hc_before_stop,
            core.regs().aspeed_target_dynamic_addr(),
            core.regs().aspeed_slave_status1() & ast10x0_i3c_hci::ASPEED_I3C_SLV_STS1_IBI_EN != 0
        );
    }
    if outcome.is_err() {
        crate::i3c_setup::show_loopback_failure(core.regs(), io);
    }
    core.disable_irq_signals();
    if io == IoMode::Pio {
        dump_pio_trace(bus_id);
    }
    outcome
}

fn mode_name(io: IoMode) -> &'static str {
    match io {
        IoMode::Pio => "PIO",
        IoMode::Dma => "DMA",
    }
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
