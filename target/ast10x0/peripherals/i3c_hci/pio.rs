// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

//! PIO transport with shared progress and selectable completion waiting.
//!
//! This follows the command/data/response ordering in Zephyr pio.c: queue data,
//! queue response expectation, write command descriptor words, then process the
//! response and trailing RX. Polling is the default completion policy.

use super::cmd::{HciCommand, HciCommandKind, HciResponse, HciTargetCommand};
use super::completion::{CompletionMode, WaitReason};
use super::constants;
use super::error::{I3cHciError, Result};
use super::irq::{IsrEvents, PioTargetIrqQueue, TargetIrqHandle, isr_events};
use super::master::{HciTransfer, HciTransferResult, validate_transfer};
use super::registers::I3cHciRegisters;

pub const STAT_TRANSFER_BLOCKED: u32 = 1 << 25;
pub const STAT_PERR_RESP_UFLOW: u32 = 1 << 24;
pub const STAT_PERR_CMD_OFLOW: u32 = 1 << 23;
pub const STAT_PERR_IBI_UFLOW: u32 = 1 << 22;
pub const STAT_PERR_RX_UFLOW: u32 = 1 << 21;
pub const STAT_PERR_TX_OFLOW: u32 = 1 << 20;
pub const STAT_ERR_RESP_QUEUE_FULL: u32 = 1 << 19;
pub const STAT_ERR_IBI_QUEUE_FULL: u32 = 1 << 17;
pub const STAT_ERR_RX_DATA_FULL: u32 = 1 << 15;
pub const STAT_ERR_TX_DATA_EMPTY: u32 = 1 << 13;
pub const STAT_TRANSFER_ERR: u32 = 1 << 9;
pub const STAT_TRANSFER_ABORT: u32 = 1 << 5;
pub const STAT_RESP_READY: u32 = 1 << 4;
pub const STAT_CMD_QUEUE_READY: u32 = 1 << 3;
pub const STAT_IBI_STATUS_THLD: u32 = 1 << 2;
pub const STAT_TX_THLD: u32 = 1 << 0;

pub const STAT_PROG_ERRORS: u32 = STAT_TRANSFER_BLOCKED
    | STAT_PERR_RESP_UFLOW
    | STAT_PERR_CMD_OFLOW
    | STAT_PERR_IBI_UFLOW
    | STAT_PERR_RX_UFLOW
    | STAT_PERR_TX_OFLOW;
pub const STAT_LATENCY_ERRORS: u32 = STAT_ERR_RESP_QUEUE_FULL
    | STAT_ERR_IBI_QUEUE_FULL
    | STAT_ERR_RX_DATA_FULL
    | STAT_ERR_TX_DATA_EMPTY;
pub const STAT_ALL_ERRORS: u32 =
    STAT_TRANSFER_ABORT | STAT_TRANSFER_ERR | STAT_LATENCY_ERRORS | STAT_PROG_ERRORS;

pub struct PioTransferPairResult {
    pub first_response: HciResponse,
    pub second_response: HciResponse,
    pub rx_len: usize,
}

pub use super::cmd::{IbiStatus, TargetResponse};

/// State of a segmented IBI. No payload allocation: callers retain the same
/// output buffer until the event completes (or the controller is reset).
#[derive(Default)]
struct IbiAssembly {
    total: usize,
    source: Option<(u8, bool)>,
    failure: Option<I3cHciError>,
    buffer: usize,
    capacity: usize,
    discard: bool,
}

/// Non-destructive FIFO evidence sampled before queue reset. Pointer pairs are
/// modulo counters, not unambiguous FIFO occupancy/full indicators.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PioTargetFaultSnapshot {
    pub hc_control: u32,
    pub core_status: u32,
    pub core_errors: u32,
    pub pio_status: u32,
    pub pio_errors: u32,
    pub queue_ptr0: u32,
    pub queue_ptr1: u32,
    pub last_response: Option<u32>,
}

/// Non-destructive state sampled at a receive-path boundary. These reads do
/// not pop a response/data FIFO or acknowledge interrupts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PioTargetFifoState {
    pub hc_control: u32,
    pub core_status: u32,
    pub pio_status: u32,
    pub queue_ptr0: u32,
    pub queue_ptr1: u32,
}

/// Binary records for deferred diagnostics. Receiving/resetting never formats
/// these records; the callback must only copy them into bounded storage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PioTargetTrace {
    Response {
        raw: u32,
        state: PioTargetFifoState,
    },
    RxDrained {
        response: Option<u32>,
        requested: usize,
        copied: usize,
        first_word: u32,
        state: PioTargetFifoState,
    },
    /// A response discarded only after fault capture, immediately before reset.
    /// It never completes an application request and authorizes no RX reads.
    DiscardedResponse(u32),
    Fault(PioTargetFaultSnapshot),
    Resumed {
        hc_control: u32,
    },
    RecoveryTimeout {
        reset: u32,
        hc_control: u32,
    },
}

// Target recovery is advanced by poll_event, never by the ISR. Reset includes
// CMD_QUEUE so queued IBI/read descriptors cannot survive after their TX bytes
// have been discarded. Do not reset identity, the dynamic address, or DAT.
const TARGET_QUEUE_RESET: u32 = constants::CMD_QUEUE_RST
    | constants::RESP_QUEUE_RST
    | constants::TX_FIFO_RST
    | constants::RX_FIFO_RST
    | constants::IBI_QUEUE_RST;

#[derive(Clone, Copy)]
enum TargetRecoveryPhase {
    Reset,
    Resume,
}

struct TargetRecovery {
    phase: TargetRecoveryPhase,
    polls_left: u32,
    core_status: u32,
    pio_status: u32,
    core_signals: u32,
    pio_signals: u32,
    irq_overflow: bool,
}

pub struct I3cHciPio<'a, Y: FnMut(u32)> {
    regs: &'a I3cHciRegisters,
    ibi: Option<IbiAssembly>,
    ibi_faulted: bool,
    command_faulted: bool,
    target_recovery: Option<TargetRecovery>,
    target_ibi_queued: bool,
    target_trace: Option<fn(PioTargetTrace)>,
    last_target_response: Option<u32>,
    yield_us: Y,
    poll_budget: u32,
    completion: CompletionMode,
    irq_events: Option<&'static IsrEvents>,
    target_irq: Option<TargetIrqHandle>,
    pending_irq_status: u32,
    trace: Option<fn(core::fmt::Arguments<'_>)>,
}

impl<'a, Y: FnMut(u32)> I3cHciPio<'a, Y> {
    #[must_use]
    pub const fn new(regs: &'a I3cHciRegisters, yield_us: Y) -> Self {
        Self {
            regs,
            ibi: None,
            ibi_faulted: false,
            command_faulted: false,
            target_recovery: None,
            target_ibi_queued: false,
            target_trace: None,
            last_target_response: None,
            yield_us,
            poll_budget: 10_000,
            completion: CompletionMode::Polling,
            irq_events: None,
            target_irq: None,
            pending_irq_status: 0,
            trace: None,
        }
    }

    #[must_use]
    pub const fn with_poll_budget(mut self, poll_budget: u32) -> Self {
        self.poll_budget = poll_budget;
        self
    }

    /// Select waiting independently of transport. Register the matching ISR
    /// waiter first. with_irq_events() alone retains polling completion.
    pub fn set_completion_mode(&mut self, completion: CompletionMode) -> Result<()> {
        completion.validate_bus(self.regs.bus() as usize)?;
        if !completion.is_polling() {
            self.irq_events = isr_events(self.regs.bus() as usize);
        }
        self.completion = completion;
        Ok(())
    }

    pub(crate) fn completion_mode(&self) -> CompletionMode {
        self.completion
    }

    fn wait_signal_guard(&self) -> Option<PioWaitSignals<'a>> {
        if self.completion.is_polling() || self.target_irq.is_some() {
            return None;
        }
        let events = self.irq_events?;
        let policy = events.quiesce_io_signals(|saved| saved | self.regs.pio_intr_signal_enable());
        Some(PioWaitSignals {
            regs: self.regs,
            events,
            policy,
            completion: self.completion,
        })
    }

    #[must_use]
    pub fn with_irq_events(mut self, bus: usize) -> Self {
        if bus == self.regs.bus() as usize {
            self.irq_events = isr_events(bus);
            if let Some(events) = self.irq_events {
                self.pending_irq_status |= events.take_io_status() & STAT_ALL_ERRORS;
            }
        }
        self
    }

    /// Optional synchronous diagnostics. The callback must not access this controller.
    /// Logging adds latency; no callback is installed by default.
    #[must_use]
    pub fn with_trace(mut self, trace: fn(core::fmt::Arguments<'_>)) -> Self {
        self.trace = Some(trace);
        self
    }

    /// Install a bounded binary recorder; never format/log or access this HCI
    /// from the callback. Decode records after stopping the target session.
    pub fn set_target_trace(&mut self, trace: fn(PioTargetTrace)) {
        self.target_trace = Some(trace);
    }

    fn target_fifo_state(&self) -> PioTargetFifoState {
        PioTargetFifoState {
            hc_control: self.regs.hc_control(),
            core_status: self.regs.intr_status(),
            pio_status: self.regs.pio_intr_status(),
            queue_ptr0: self.regs.aspeed_queue_pointers(),
            queue_ptr1: self.regs.aspeed_rx_queue_pointers(),
        }
    }

    fn record_target(&self, record: PioTargetTrace) {
        if let Some(trace) = self.target_trace {
            trace(record);
        }
    }

    pub fn submit(&mut self, transfer: HciTransfer<'_>) -> Result<HciTransferResult> {
        let result = self.submit_raw(transfer)?;
        if !result.response.success() {
            return Err(I3cHciError::Transfer(result.response.status));
        }
        Ok(result)
    }

    pub fn submit_raw(&mut self, transfer: HciTransfer<'_>) -> Result<HciTransferResult> {
        let budget = self.poll_budget.saturating_add(1);
        let completion = self.completion;
        let operation = self.begin_command(transfer)?;
        completion.run(
            operation,
            budget,
            I3cHciError::Timeout,
            I3cHciError::Cancelled,
        )
    }

    pub(crate) fn begin_command<'operation, 'buffer>(
        &'operation mut self,
        transfer: HciTransfer<'buffer>,
    ) -> Result<PioCommandOperation<'operation, 'a, 'buffer, Y>> {
        self.require_command_ready()?;
        validate_transfer(&transfer)?;
        if !transfer.command.expects_response() {
            return Err(I3cHciError::Unsupported);
        }
        self.check_errors()?;
        if let Some(trace) = self.trace {
            trace(format_args!(
                "HCI{} submit TID={} TX={} RX={}",
                self.regs.bus(),
                transfer.command.tid(),
                transfer.tx.len(),
                transfer.rx.len()
            ));
            for (index, word) in transfer.command.words().iter().enumerate() {
                trace(format_args!("CMD[{}]={:08x}", index, word));
            }
        }
        let pending = PioCommand {
            transfer,
            tx_offset: 0,
            phase: PioPhase::Tx,
        };
        let signals = self.wait_signal_guard();
        Ok(PioCommandOperation {
            signals,
            pio: self,
            pending,
            completed: false,
        })
    }

    /// One bounded hardware step. The descriptor's words remain contiguous.
    fn progress_command(
        &mut self,
        pending: &mut PioCommand<'_>,
    ) -> Result<super::completion::Progress<HciTransferResult>> {
        use super::completion::Progress;
        match pending.phase {
            PioPhase::Tx => {
                if pending.tx_offset == pending.transfer.tx.len() {
                    pending.phase = PioPhase::Command;
                    return Ok(Progress::Advanced);
                }
                if !self.try_status(STAT_TX_THLD)? {
                    return Ok(Progress::Pending);
                }
                let end = (pending.tx_offset + 4).min(pending.transfer.tx.len());
                self.regs.write_pio_tx_data_port(word_from_bytes(
                    &pending.transfer.tx[pending.tx_offset..end],
                ));
                pending.tx_offset = end;
                Ok(Progress::Advanced)
            }
            PioPhase::Command => {
                if !self.try_status(STAT_CMD_QUEUE_READY)? {
                    return Ok(Progress::Pending);
                }
                self.write_command_words(pending.transfer.command.words());
                pending.phase = PioPhase::Response;
                Ok(Progress::Advanced)
            }
            PioPhase::Response => {
                if !self.try_status(STAT_RESP_READY)? {
                    return Ok(Progress::Pending);
                }
                let response = self.consume_response(pending.transfer.command.tid())?;
                // V1 DAA reports assignment count; writes report untransferred
                // TX length. Neither authorizes an RX FIFO read. V2 paired DAA
                // handles its PID payload in submit_pair_raw().
                let received = if pending.transfer.command.read()
                    && pending.transfer.command.kind() != HciCommandKind::AddressAssignment
                {
                    response.data_len
                } else {
                    0
                };
                let rx_len = self.read_rx_data(pending.transfer.rx, received)?;
                if self.completion.is_polling() {
                    self.rearm_pio_irqs(STAT_RESP_READY | STAT_ALL_ERRORS);
                }
                Ok(Progress::Complete(HciTransferResult { response, rx_len }))
            }
        }
    }

    pub fn submit_no_response(&mut self, transfer: HciTransfer<'_>) -> Result<()> {
        self.require_command_ready()?;
        validate_transfer(&transfer)?;
        if transfer.command.expects_response() {
            return Err(I3cHciError::InvalidArgs);
        }
        self.check_errors()?;
        self.command_sequence(|pio| {
            pio.write_tx_data(transfer.tx)?;
            pio.queue_command_words(transfer.command.words())?;
            pio.rearm_pio_irqs(STAT_RESP_READY | STAT_ALL_ERRORS);
            Ok(())
        })
    }

    pub fn submit_pair_raw(
        &mut self,
        first: HciCommand,
        second: HciCommand,
        rx: &mut [u8],
    ) -> Result<PioTransferPairResult> {
        self.require_command_ready()?;
        if !first.expects_response() || !second.expects_response() {
            return Err(I3cHciError::InvalidArgs);
        }
        if !first.read() && first.data_len() != 0 {
            return Err(I3cHciError::InvalidArgs);
        }
        if second.read() || second.data_len() != 0 {
            return Err(I3cHciError::InvalidArgs);
        }

        self.check_errors()?;
        self.command_sequence(|pio| {
            pio.queue_command_words(first.words())?;
            pio.queue_command_words(second.words())?;

            let first_response = pio.wait_response(first.tid())?;
            let rx_len = pio.read_rx_data(rx, first_response.data_len)?;
            let second_response = pio.wait_response(second.tid())?;
            pio.rearm_pio_irqs(STAT_RESP_READY | STAT_ALL_ERRORS);

            Ok(PioTransferPairResult {
                first_response,
                second_response,
                rx_len,
            })
        })
    }

    pub(crate) fn enable_target_irq<const N: usize, const B: usize>(
        &mut self,
        storage: &'static PioTargetIrqQueue<N, B>,
    ) -> Result<()> {
        if self.target_irq.is_some() || self.target_recovery.is_some() || self.command_faulted {
            return Err(I3cHciError::Busy);
        }
        let bus = self.regs.bus() as usize;
        let handle = TargetIrqHandle::attach(bus, storage)?;
        self.irq_events = isr_events(bus);
        self.target_irq = Some(handle);
        Ok(())
    }

    pub(crate) fn has_target_irq(&self) -> bool {
        self.target_irq.is_some()
    }

    pub(crate) fn stop_target_irq(&mut self) {
        // Drop masks PIO signaling before releasing the static storage claim.
        self.target_irq = None;
    }

    /// One event with its RX bytes already copied, regardless of transport
    /// delivery. An IRQ subscriber must never also pop the hardware FIFO.
    pub(crate) fn target_poll_event(&mut self, rx: &mut [u8]) -> Result<Option<TargetResponse>> {
        if self.target_irq.is_none() {
            let Some(response) = self.target_poll_response()? else {
                return Ok(None);
            };
            if response.target_received {
                let result = self.target_read_rx(rx, response.data_len);
                // Legacy latch-only IRQ delivery must rearm even on NoSpace,
                // after the complete hardware payload has been drained.
                if result.is_err() {
                    self.rearm_pio_irqs(STAT_RESP_READY | STAT_ALL_ERRORS);
                }
                result?;
            }
            return Ok(Some(response));
        }
        if self.target_recovery.is_some() {
            return self.progress_target_recovery();
        }
        self.require_command_ready()?;
        if self.detect_target_fault()? {
            return Ok(None);
        }
        let result = self
            .target_irq
            .as_ref()
            .ok_or(I3cHciError::RecoveryRequired)?
            .pop(rx);
        let (response, fits) = match result {
            Ok(Some(event)) => event,
            Ok(None) => return Ok(None),
            Err(I3cHciError::NoSpace | I3cHciError::Transfer(_)) => {
                // An IRQ may have faulted after the initial fault check.
                self.detect_target_fault()?;
                return Ok(None);
            }
            Err(error) => return Err(error),
        };
        self.last_target_response = Some(response.raw);
        if !response.ccc && !response.target_received && response.tid == super::cmd::TID_TARGET_IBI
        {
            self.target_ibi_queued = false;
        }
        if !fits {
            return Err(I3cHciError::NoSpace);
        }
        Ok(Some(response))
    }

    pub(crate) fn target_next_event(&mut self, rx: &mut [u8]) -> Result<TargetResponse> {
        let completion = self.completion;
        completion.wait_event(self.poll_budget.saturating_add(1), || {
            let response = self.target_poll_event(rx)?;
            if response.is_none() && completion.is_polling() {
                (self.yield_us)(1);
            }
            Ok(response)
        })
    }

    pub fn target_next_response(&mut self) -> Result<TargetResponse> {
        let completion = self.completion;
        completion.wait_event(self.poll_budget.saturating_add(1), || {
            let response = self.target_poll_response()?;
            if response.is_none() && completion.is_polling() {
                (self.yield_us)(1);
            }
            Ok(response)
        })
    }

    pub(crate) fn target_poll_response(&mut self) -> Result<Option<TargetResponse>> {
        if self.target_irq.is_some() {
            return Err(I3cHciError::Unsupported);
        }
        if self.target_recovery.is_some() {
            return self.progress_target_recovery();
        }
        self.require_command_ready()?;
        if self.detect_target_fault()? {
            return Ok(None);
        }
        if self.regs.pio_intr_status() & STAT_RESP_READY == 0 {
            return Ok(None);
        }
        match self.target_consume_response() {
            Ok(response) => {
                if !response.ccc
                    && !response.target_received
                    && response.tid == super::cmd::TID_TARGET_IBI
                {
                    self.target_ibi_queued = false;
                }
                Ok(Some(response))
            }
            Err(error) => {
                self.recover_target_error(error);
                Ok(None)
            }
        }
    }

    /// Check before queueing or raising IBI. Only poll_event advances recovery;
    /// callers must observe its cancellation result before submitting more work.
    pub(crate) fn target_prepare_command(&mut self) -> Result<()> {
        if self.target_recovery.is_some() {
            return Err(I3cHciError::Busy);
        }
        self.require_command_ready()?;
        if self.detect_target_fault()? {
            return Err(I3cHciError::Busy);
        }
        Ok(())
    }

    pub(crate) fn target_prepare_ibi(&mut self) -> Result<()> {
        self.target_prepare_command()?;
        if !self.target_ibi_queued {
            return Err(I3cHciError::InvalidArgs);
        }
        Ok(())
    }

    fn target_core_status(&self) -> u32 {
        let mask = constants::INTR_HC_INTERNAL_ERR;
        match self.irq_events {
            Some(events) => {
                let (live, latched) = events.snapshot_core_status(mask, || self.regs.intr_status());
                live | latched
            }
            None => self.regs.intr_status() & mask,
        }
    }

    fn detect_target_fault(&mut self) -> Result<bool> {
        let irq_fault = match &self.target_irq {
            Some(handle) => handle.fault()?,
            None => None,
        };
        let core_status = self.target_core_status();
        let mut pio_status = self.event_status() & STAT_ALL_ERRORS;
        if matches!(irq_fault, Some(I3cHciError::Transfer(_))) {
            pio_status |= STAT_TRANSFER_ERR;
        }
        // RESUME is read as 1 when suspended, including when an ISR has already
        // acknowledged the hardware's internal-error notification.
        let halted = self.regs.hc_control() & constants::HC_CONTROL_RESUME != 0;
        if core_status == 0 && pio_status == 0 && !halted && irq_fault.is_none() {
            return Ok(false);
        }
        self.begin_target_recovery(
            core_status,
            pio_status,
            irq_fault == Some(I3cHciError::NoSpace),
        );
        Ok(true)
    }

    fn recover_target_error(&mut self, error: I3cHciError) {
        let pio_status = match error {
            I3cHciError::TransferStatus(status) => status & STAT_ALL_ERRORS,
            I3cHciError::Transfer(_) => STAT_TRANSFER_ERR,
            _ => 0,
        };
        self.begin_target_recovery(self.target_core_status(), pio_status, false);
    }

    fn begin_target_recovery(&mut self, core_status: u32, pio_status: u32, irq_overflow: bool) {
        if let Some(handle) = &self.target_irq {
            // Pause the ISR and invalidate all buffered completions before
            // resetting hardware. Never report cancelled records as success.
            handle.reset(false);
        }
        self.command_faulted = true;
        self.target_ibi_queued = false;
        // Serialize policy capture/masking with the ISR. Saved subscriptions
        // matter when the ISR has already masked level-triggered PIO signals.
        let mask_signals = |saved| {
            let mask_core = |saved_core| {
                let policy = self.regs.intr_signal_enable() | saved_core;
                self.regs.write_intr_signal_enable(0);
                policy
            };
            let core_signals = match self.irq_events {
                Some(events) => events.quiesce_core_signals(mask_core),
                None => mask_core(0),
            };
            let pio_signals = self.regs.pio_intr_signal_enable() | saved;
            self.regs.write_pio_intr_signal_enable(0);
            (core_signals, pio_signals)
        };
        let (core_signals, pio_signals) = match self.irq_events {
            Some(events) => events.quiesce_io_signals(mask_signals),
            None => mask_signals(0),
        };
        let pio_status = pio_status | (self.event_status() & STAT_ALL_ERRORS);
        // Read raw status and both FIFO pointer registers before any reset or
        // acknowledgement destroys evidence. No FIFO port reads or formatting.
        self.record_target(PioTargetTrace::Fault(PioTargetFaultSnapshot {
            hc_control: self.regs.hc_control(),
            core_status: self.regs.intr_status(),
            core_errors: core_status,
            pio_status: self.regs.pio_intr_status(),
            pio_errors: pio_status,
            queue_ptr0: self.regs.aspeed_queue_pointers(),
            queue_ptr1: self.regs.aspeed_rx_queue_pointers(),
            last_response: self.last_target_response,
        }));
        // All target payloads were copied into FIFOs, so reset cancels their
        // hardware ownership without retaining references to caller buffers.
        // Withdraw requests that must not run after their queued bytes are lost.
        let requests = constants::ASPEED_I3C_SLV_CAP_CTRL_IBI_REQ
            | constants::ASPEED_I3C_SLV_CAP_CTRL_HJ_REQ
            | constants::ASPEED_I3C_SLV_CAP_CTRL_MR_REQ;
        self.regs
            .write_aspeed_slave_cap_ctrl(self.regs.aspeed_slave_cap_ctrl() & !requests);
        if self.target_trace.is_some() {
            // Queues are already condemned. Zephyr logs an orphan response on
            // PIO error; retain up to one FIFO's worth for this diagnostic.
            // Sample RESP_READY live before every destructive read. Never read
            // RX data from these records or report their commands completed.
            let depth = (self.regs.pio_queue_size() & 0xff).max(1);
            for _ in 0..depth {
                if self.regs.pio_intr_status() & STAT_RESP_READY == 0 {
                    break;
                }
                self.record_target(PioTargetTrace::DiscardedResponse(
                    self.regs.pio_response_queue_port(),
                ));
            }
        }
        self.regs.write_reset_control(TARGET_QUEUE_RESET);
        self.target_recovery = Some(TargetRecovery {
            phase: TargetRecoveryPhase::Reset,
            polls_left: self.poll_budget.max(1),
            core_status,
            pio_status,
            core_signals,
            pio_signals,
            irq_overflow,
        });
    }

    /// One bounded step; no wait/yield here so IRQ-driven callers can defer it.
    /// Interrupts stay masked and submissions stay faulted if either phase fails.
    fn progress_target_recovery(&mut self) -> Result<Option<TargetResponse>> {
        let mut recovery = self
            .target_recovery
            .take()
            .ok_or(I3cHciError::RecoveryRequired)?;
        let waiting = match recovery.phase {
            TargetRecoveryPhase::Reset => self.regs.reset_control() & TARGET_QUEUE_RESET != 0,
            TargetRecoveryPhase::Resume => {
                self.regs.hc_control() & constants::HC_CONTROL_RESUME != 0
            }
        };
        if waiting {
            recovery.polls_left = recovery.polls_left.saturating_sub(1);
            if recovery.polls_left == 0 {
                self.record_target(PioTargetTrace::RecoveryTimeout {
                    reset: self.regs.reset_control(),
                    hc_control: self.regs.hc_control(),
                });
                return Err(I3cHciError::Timeout);
            }
            self.target_recovery = Some(recovery);
            return Ok(None);
        }
        if matches!(recovery.phase, TargetRecoveryPhase::Reset) {
            // Retire stale hardware/software faults *before* RESUME. Never
            // acknowledge after resuming: that could erase the next transaction.
            let ack_core = || {
                let status = self.regs.intr_status() & constants::INTR_HC_INTERNAL_ERR;
                self.regs.write_intr_status(status);
                status
            };
            if let Some(events) = self.irq_events {
                let _ = events.snapshot_core_status(constants::INTR_HC_INTERNAL_ERR, ack_core);
                events.ack_io_status(u32::MAX, || {
                    self.regs.write_pio_intr_status(STAT_ALL_ERRORS)
                });
            } else {
                ack_core();
                self.regs.write_pio_intr_status(STAT_ALL_ERRORS);
            }
            self.pending_irq_status = 0;
            self.regs.write_hc_control(
                (self.regs.hc_control() & !constants::HC_CONTROL_ABORT)
                    | constants::HC_CONTROL_RESUME,
            );
            recovery.phase = TargetRecoveryPhase::Resume;
            recovery.polls_left = self.poll_budget.max(1);
            self.target_recovery = Some(recovery);
            return Ok(None);
        }
        // Clearing the failure latch does not make cancelled operations succeed.
        // Deliver exactly one cancellation result before accepting new commands.
        self.command_faulted = false;
        if let Some(handle) = &self.target_irq {
            handle.reset(true);
        }
        self.regs.write_pio_intr_signal_enable(recovery.pio_signals);
        self.regs.write_intr_signal_enable(recovery.core_signals);
        self.last_target_response = None;
        self.record_target(PioTargetTrace::Resumed {
            hc_control: self.regs.hc_control(),
        });
        if recovery.irq_overflow {
            Err(I3cHciError::TargetIrqOverflow)
        } else {
            Err(I3cHciError::TargetTransfersCancelled {
                core_status: recovery.core_status,
                pio_status: recovery.pio_status,
            })
        }
    }

    /// Caller has established RESP_READY; consume exactly one response.
    pub(crate) fn target_consume_response(&mut self) -> Result<TargetResponse> {
        let raw = self.regs.pio_response_queue_port();
        let response = TargetResponse::parse(raw);
        self.last_target_response = Some(raw);
        if self.target_trace.is_some() {
            self.record_target(PioTargetTrace::Response {
                raw,
                state: self.target_fifo_state(),
            });
        }
        // Preserve live errors until recovery captures the raw FIFO state.
        // Controller error handling retains its existing acknowledgement path.
        let errors = self.event_status() & STAT_ALL_ERRORS;
        if !response.success() {
            let other_errors = errors & !STAT_TRANSFER_ERR;
            if other_errors != 0 {
                return Err(I3cHciError::TransferStatus(other_errors));
            }
            return Err(I3cHciError::Transfer(response.status));
        }
        if errors != 0 {
            return Err(I3cHciError::TransferStatus(errors));
        }
        Ok(response)
    }

    pub fn target_read_rx(&mut self, buf: &mut [u8], count: usize) -> Result<usize> {
        if self.target_irq.is_some() {
            return Err(I3cHciError::Unsupported);
        }
        // A consumed response authorizes every word, including the tail.
        // Do not wait for RX_THLD; drain even when the output is too small.
        let result = drain_fifo(buf, count, || Ok(self.regs.pio_rx_data_port()));
        if self.target_trace.is_some() {
            let copied = buf.len().min(count);
            self.record_target(PioTargetTrace::RxDrained {
                response: self.last_target_response,
                requested: count,
                copied,
                first_word: word_from_bytes(&buf[..copied.min(4)]),
                state: self.target_fifo_state(),
            });
        }
        result
    }

    pub fn target_queue_read_data(&mut self, data: &[u8]) -> Result<()> {
        let command = HciTargetCommand::read_data(data.len())?;
        self.target_queue_command(command, data)
    }

    pub fn target_queue_ibi_payload(&mut self, data: &[u8]) -> Result<()> {
        // Match ASPEED Linux prep_ibi_xfer: encode MDB in the descriptor,
        // and put only the remaining bytes into the target TX FIFO.
        let (command, payload) = match data.split_first() {
            Some((&mdb, payload)) => (HciTargetCommand::ibi_with_mdb(mdb, payload.len())?, payload),
            None => (HciTargetCommand::ibi_payload(0)?, data),
        };
        self.target_queue_command(command, payload)
    }

    /// Receive one complete IBI, returning the final descriptor and total bytes.
    /// A descriptor's data_len describes only its segment, not the whole IBI.
    /// Oversized/error transactions are drained through LAST_STATUS before failing.
    /// Blocking compatibility adapter over the same nonblocking receive path.
    pub fn next_ibi(&mut self, payload: &mut [u8]) -> Result<(IbiStatus, usize)> {
        use super::completion::Progress;
        if self.ibi.as_ref().is_some_and(|state| state.discard) {
            return Err(I3cHciError::Busy);
        }
        // Bound malformed streams while giving each segment its own wait budget.
        let mut segments_left = self.poll_budget.max(1);
        let completion = self.completion;
        completion.drive(
            self.poll_budget.max(1),
            WaitReason::Recheck,
            || {
                if segments_left == 0 {
                    return Err(I3cHciError::Timeout);
                }
                let progress = self.poll_ibi_progress(payload)?;
                match progress {
                    Progress::Pending => {
                        if completion.is_polling() {
                            (self.yield_us)(1);
                        }
                    }
                    Progress::Advanced => segments_left -= 1,
                    Progress::Complete(_) => {}
                }
                Ok(progress)
            },
            I3cHciError::Timeout,
            I3cHciError::Cancelled,
        )
    }

    /// Consume at most one available status and its authorized data. Never wait
    /// for another segment. Keep the same buffer across calls returning None.
    pub(crate) fn poll_ibi(&mut self, payload: &mut [u8]) -> Result<Option<(IbiStatus, usize)>> {
        use super::completion::Progress;
        let discarding = self.ibi.as_ref().is_some_and(|state| state.discard);
        Ok(match self.poll_ibi_progress(payload)? {
            Progress::Complete(event) if !discarding => Some(event),
            _ => None,
        })
    }

    /// Abandon only a partially consumed notification. Each call drains at most
    /// one available segment; no FIFO reset and no wait for another status.
    /// True means no partial event remains. A queued, untouched event is retained.
    pub fn discard_partial_ibi(&mut self) -> Result<bool> {
        if self.ibi_faulted {
            return Err(I3cHciError::RecoveryRequired);
        }
        let Some(state) = &mut self.ibi else {
            return Ok(true);
        };
        state.discard = true;
        // Buffer overflow is irrelevant once the caller abandons its payload.
        if state.failure == Some(I3cHciError::NoSpace) {
            state.failure = None;
        }
        self.poll_ibi_progress(&mut [])?;
        Ok(self.ibi.is_none())
    }

    fn poll_ibi_progress(
        &mut self,
        payload: &mut [u8],
    ) -> Result<super::completion::Progress<(IbiStatus, usize)>> {
        use super::completion::Progress;
        if self.ibi_faulted {
            return Err(I3cHciError::RecoveryRequired);
        }
        let buffer = payload.as_mut_ptr() as usize;
        if let Some(state) = &self.ibi {
            if !state.discard && (state.buffer != buffer || state.capacity != payload.len()) {
                return Err(I3cHciError::InvalidArgs);
            }
        }
        if !self.try_status(STAT_IBI_STATUS_THLD)? {
            return Ok(Progress::Pending);
        }
        let status = self.consume_ibi_status()?;
        let mut state = self.ibi.take().unwrap_or(IbiAssembly {
            buffer,
            capacity: payload.len(),
            ..IbiAssembly::default()
        });
        let identity = (status.target_addr, status.read);
        if state.source.is_some_and(|previous| previous != identity) {
            state.failure = Some(I3cHciError::TransferStatus(status.raw));
        }
        state.source = Some(identity);
        let offset = state.total.min(payload.len());
        let output = if state.discard {
            &mut [][..]
        } else {
            &mut payload[offset..]
        };
        if let Err(error) = self.read_ibi_data(output, status.data_len) {
            if error != I3cHciError::NoSpace {
                // Status is already popped, but the remaining payload position
                // is uncertain. Never parse a payload word as a new status.
                self.ibi = Some(state);
                self.ibi_faulted = true;
                return Err(error);
            }
            if !state.discard {
                state.failure.get_or_insert(error);
            }
        }
        state.total = state.total.saturating_add(status.data_len);
        if status.error {
            state.failure = Some(I3cHciError::TransferStatus(status.raw));
        }
        // The ISR masks level-triggered PIO signals while FIFO work is deferred.
        // Rearm after the entire segment is drained, including intermediate ones.
        self.rearm_pio_irqs(STAT_IBI_STATUS_THLD | STAT_ALL_ERRORS);
        if status.last || !status.read {
            if let Some(error) = state.failure {
                return Err(error);
            }
            return Ok(Progress::Complete((status, state.total)));
        }
        self.ibi = Some(state);
        Ok(Progress::Advanced)
    }

    fn read_ibi_status(&mut self) -> Result<IbiStatus> {
        self.wait_status(STAT_IBI_STATUS_THLD)?;
        self.consume_ibi_status()
    }

    fn consume_ibi_status(&mut self) -> Result<IbiStatus> {
        let raw = self.regs.pio_ibi_port();
        if let Some(trace) = self.trace {
            trace(format_args!("IBI raw status = 0x{:08x}", raw));
        }

        let status = IbiStatus::parse(raw);
        if let Some(trace) = self.trace {
            trace(format_args!(
                "IBI len={} addr=0x{:02x} last={} error={}",
                status.data_len, status.target_addr, status.last, status.error
            ));
        }
        // FIFO readiness is checked live. Preserve only deferred error evidence.
        if let Some(events) = self.irq_events {
            self.pending_irq_status |= events.take_io_status() & STAT_ALL_ERRORS;
        }
        Ok(status)
    }

    /// Low-level single-segment API. Use next_ibi for completed notifications.
    pub fn next_ibi_status(&mut self, payload: &mut [u8]) -> Result<IbiStatus> {
        if self.ibi_faulted {
            return Err(I3cHciError::RecoveryRequired);
        }
        if self.ibi.is_some() {
            return Err(I3cHciError::Busy);
        }
        let status = self.read_ibi_status()?;
        let read = self.read_ibi_data(payload, status.data_len);
        if read
            .as_ref()
            .is_err_and(|error| *error != I3cHciError::NoSpace)
        {
            self.ibi_faulted = true;
        } else {
            // Even a short output buffer drains the full segment. Restore
            // notification delivery after returning its FIFO ownership.
            self.rearm_pio_irqs(STAT_IBI_STATUS_THLD | STAT_ALL_ERRORS);
        }

        if status.error {
            return Err(I3cHciError::TransferStatus(status.raw));
        }

        read.map(|_| status)
    }

    pub(crate) fn target_queue_command(
        &mut self,
        command: HciTargetCommand,
        data: &[u8],
    ) -> Result<()> {
        if command.data_len != data.len() {
            return Err(I3cHciError::InvalidArgs);
        }
        self.target_prepare_command()?;
        if let Some(trace) = self.trace {
            trace(format_args!(
                "TARGET HCI{} queue cmd={:08x} tid={} bytes={} payload={:02x?} HC={:08x} PIO={:08x}",
                self.regs.bus(),
                command.word,
                command.tid,
                data.len(),
                data,
                self.regs.hc_control(),
                self.regs.pio_intr_status()
            ));
        }

        /*
         * Zephyr queues target TX/IBI data before putting the target
         * descriptor into the command queue.
         */
        if let Some(trace) = self.trace {
            self.regs
                .trace_transfer_state("before target TX fill", trace);
        }
        let result = (|| {
            self.write_tx_data(data)?;
            if let Some(trace) = self.trace {
                self.regs
                    .trace_transfer_state("after target TX fill", trace);
            }

            self.wait_status(STAT_CMD_QUEUE_READY)?;

            /*
             * Target command descriptors are one word.
             */
            self.regs.write_pio_command_queue_port(command.word);
            // Publish the queued target transfer before the other local HCI is
            // allowed to initiate its controller read.
            #[cfg(target_arch = "arm")]
            unsafe {
                core::arch::asm!("dsb sy", options(nostack, preserves_flags));
            }
            if let Some(trace) = self.trace {
                trace(format_args!(
                    "TARGET HCI{} queued HC={:08x} PIO={:08x}",
                    self.regs.bus(),
                    self.regs.hc_control(),
                    self.regs.pio_intr_status()
                ));
                self.regs
                    .trace_transfer_state("after target command", trace);
            }

            Ok(())
        })();
        if let Err(error) = result {
            // Includes a timeout after a partial TX fill: those bytes cannot
            // be reused for a later command without cancelling/resetting.
            self.recover_target_error(error);
            return Err(error);
        }
        if command.tid == super::cmd::TID_TARGET_IBI {
            self.target_ibi_queued = true;
        }
        Ok(())
    }

    pub fn wait_aspeed_cap_ctrl_clear(&mut self, mask: u32) -> Result<()> {
        self.wait_register_clear(
            I3cHciRegisters::aspeed_slave_cap_ctrl,
            mask,
            self.poll_budget,
        )
    }

    fn write_command_words(&self, words: &[u32]) {
        for &word in words {
            self.regs.write_pio_command_queue_port(word);
        }
    }

    fn queue_command_words(&mut self, words: &[u32]) -> Result<()> {
        self.wait_status(STAT_CMD_QUEUE_READY)?;
        self.write_command_words(words);
        Ok(())
    }

    fn write_tx_data(&mut self, tx: &[u8]) -> Result<()> {
        let mut offset = 0;
        while offset < tx.len() {
            self.wait_status(STAT_TX_THLD)?;
            let chunk = core::cmp::min(4, tx.len() - offset);
            self.regs
                .write_pio_tx_data_port(word_from_bytes(&tx[offset..offset + chunk]));
            offset += chunk;
        }
        Ok(())
    }

    fn read_rx_data(&mut self, rx: &mut [u8], expected: usize) -> Result<usize> {
        // Drain the entire response on overflow, so the next transfer cannot
        // consume stale words. drain_fifo copies only the caller's capacity.
        let mut offset = 0;
        // Completion authorizes the short tail even when RX_THLD is clear.
        drain_fifo(rx, expected, || {
            let word = self.regs.pio_rx_data_port();
            let chunk = (expected - offset).min(4);
            if let Some(trace) = self.trace {
                trace(format_args!(
                    "RX offset={} bytes={} raw=0x{:08x} PIO_STATUS=0x{:08x}",
                    offset,
                    chunk,
                    word,
                    self.regs.pio_intr_status()
                ));
            }
            offset += chunk;
            Ok(word)
        })
    }

    fn read_ibi_data(&mut self, buf: &mut [u8], count: usize) -> Result<usize> {
        // STATUS_THLD counts status entries, not payload words. The popped
        // descriptor authorizes draining its complete payload without a wait.
        let mut remaining = count;
        let copied = drain_fifo(buf, count, || {
            self.check_errors()?;
            let word = self.regs.pio_ibi_port();
            if let Some(trace) = self.trace {
                trace(format_args!(
                    "IBI remaining={}, IBI FIFO raw word={:#010x}",
                    remaining, word
                ));
            }
            remaining -= remaining.min(4);
            Ok(word)
        });
        // A hardware read failure stops immediately. Overflow is reported only
        // after the final status check, once the full payload has been drained.
        if let Err(error) = &copied {
            if !matches!(error, I3cHciError::NoSpace) {
                return copied;
            }
        }
        self.check_errors()?;
        copied
    }

    /// Recover after a consumed end-of-DAA NACK, with no other commands queued.
    /// ASPEED Zephyr hci_pio_err resets command/data/response queues, then resumes.
    pub(crate) fn recover_after_daa_nack(&mut self) -> Result<()> {
        use super::constants;
        let mask = constants::CMD_QUEUE_RST
            | constants::RESP_QUEUE_RST
            | constants::TX_FIFO_RST
            | constants::RX_FIFO_RST;
        if let Some(trace) = self.trace {
            trace(format_args!(
                "DAA end recovery: HC_CONTROL=0x{:08x} HC_STATUS=0x{:08x} PIO_STATUS=0x{:08x}",
                self.regs.hc_control(),
                self.regs.intr_status(),
                self.regs.pio_intr_status()
            ));
        }
        self.command_faulted = true;
        let core_signals = self.irq_events.map(|events| {
            events.quiesce_core_signals(|saved| {
                let enabled = self.regs.intr_signal_enable();
                self.regs
                    .write_intr_signal_enable(enabled & !constants::INTR_HC_INTERNAL_ERR);
                (enabled | saved) & constants::INTR_HC_INTERNAL_ERR
            })
        });
        self.regs.write_reset_control(mask);
        self.wait_register_clear(
            I3cHciRegisters::reset_control,
            mask,
            constants::MIPI_I3C_HCI_RESET_TIMEOUT_US,
        )?;
        // No other commands are queued. Retire the terminal DAA fault before
        // RESUME, preserving unrelated core notifications and all IBI evidence.
        let ack_core = || {
            let status = self.regs.intr_status() & constants::INTR_HC_INTERNAL_ERR;
            self.regs.write_intr_status(status);
            status
        };
        if let Some(events) = self.irq_events {
            let _ = events.snapshot_core_status(constants::INTR_HC_INTERNAL_ERR, ack_core);
        } else {
            ack_core();
        }
        self.regs.set_hc_control(constants::HC_CONTROL_RESUME);
        self.wait_register_clear(
            I3cHciRegisters::hc_control,
            constants::HC_CONTROL_RESUME,
            constants::MIPI_I3C_HCI_RESET_TIMEOUT_US,
        )?;
        if let Some(saved) = core_signals {
            self.regs
                .write_intr_signal_enable(self.regs.intr_signal_enable() | saved);
        }
        if let Some(trace) = self.trace {
            trace(format_args!(
                "DAA end recovery: queues reset; RESUME requested; HC_CONTROL=0x{:08x}",
                self.regs.hc_control()
            ));
        }
        self.command_faulted = false;
        Ok(())
    }

    fn wait_response(&mut self, tid: u8) -> Result<HciResponse> {
        self.wait_status(STAT_RESP_READY)?;
        self.consume_response(tid)
    }

    fn consume_response(&mut self, tid: u8) -> Result<HciResponse> {
        let raw = self.regs.pio_response_queue_port();
        let response = HciResponse::parse(raw);
        if let Some(trace) = self.trace {
            trace(format_args!(
                "Response raw=0x{:08x} TID={} expected_TID={} status=0x{:02x} data_len={}",
                raw, response.tid, tid, response.status, response.data_len
            ));
        }
        if response.tid != tid {
            return Err(I3cHciError::InvalidArgs);
        }
        let status = self.event_status();
        // DAA's terminal NACK may assert TRANSFER_ERR with a valid response.
        // Consume that summary only after preserving the detailed response.
        if !response.success() {
            self.ack_errors(STAT_TRANSFER_ERR);
        }
        self.check_status_errors(if response.success() {
            status
        } else {
            status & !STAT_TRANSFER_ERR
        })?;
        Ok(response)
    }

    /// Return live readiness plus latched errors. A FIFO-ready notification
    /// cannot authorize a read/write after its level has deasserted.
    fn event_status(&mut self) -> u32 {
        let (live, latched) = match self.irq_events {
            Some(events) => events.snapshot_io_status(|| self.regs.pio_intr_status()),
            None => (self.regs.pio_intr_status(), 0),
        };
        self.pending_irq_status |= (live | latched) & STAT_ALL_ERRORS;
        live | self.pending_irq_status
    }

    /// Inspect readiness once. Both latched and live fatal errors take precedence.
    fn try_status(&mut self, mask: u32) -> Result<bool> {
        let status = self.event_status();
        if mask == STAT_RESP_READY
            && status & STAT_RESP_READY != 0
            && status & (STAT_ALL_ERRORS & !STAT_TRANSFER_ERR) == 0
        {
            return Ok(true);
        }
        self.check_status_errors(status)?;
        Ok(status & mask != 0)
    }

    fn ack_errors(&mut self, mask: u32) {
        if let Some(events) = self.irq_events {
            events.ack_io_status(mask, || self.regs.write_pio_intr_status(mask));
        } else {
            self.regs.write_pio_intr_status(mask);
        }
        self.pending_irq_status &= !mask;
    }

    /// Preserve existing subscriptions when the ISR temporarily masks sources.
    pub(crate) fn enable_irq_signals(&self, mask: u32) {
        if let Some(events) = self.irq_events {
            events.rearm_io_signals(|saved| {
                self.regs.write_pio_intr_signal_enable(
                    self.regs.pio_intr_signal_enable() | saved | mask,
                );
            });
        } else {
            self.regs
                .write_pio_intr_signal_enable(self.regs.pio_intr_signal_enable() | mask);
        }
    }

    pub(crate) fn rearm_pio_irqs(&self, mask: u32) {
        // Target drain IRQs remain enabled until a fault, whose recovery owns
        // rearming. Application delivery must not unmask a newly faulted ISR.
        if self.irq_events.is_some() && self.target_irq.is_none() {
            self.enable_irq_signals(mask);
        }
    }

    fn check_errors(&mut self) -> Result<()> {
        let status = self.event_status();
        self.check_status_errors(status)
    }

    fn check_status_errors(&mut self, status: u32) -> Result<()> {
        let errors = status & STAT_ALL_ERRORS;
        if errors != 0 {
            if let Some(trace) = self.trace {
                trace(format_args!(
                    "HCI{} PIO error before W1C: status=0x{:08x} errors=0x{:08x}",
                    self.regs.bus(),
                    status,
                    errors
                ));
            }
            self.ack_errors(errors);
            return Err(I3cHciError::TransferStatus(errors));
        }
        Ok(())
    }
}

#[must_use]
pub fn word_from_bytes(bytes: &[u8]) -> u32 {
    let mut word = 0;
    let mut i = 0;
    while i < bytes.len() {
        word |= (bytes[i] as u32) << (i as u32 * 8);
        i += 1;
    }
    word
}

pub fn bytes_from_word(word: u32, out: &mut [u8]) {
    let mut i = 0;
    while i < out.len() {
        out[i] = ((word >> (i as u32 * 8)) & 0xff) as u8;
        i += 1;
    }
}

/// Drain the advertised byte count, including a padded final FIFO word.
/// Truncation never leaves unread words for the next transaction.
fn drain_fifo(
    output: &mut [u8],
    count: usize,
    mut read_word: impl FnMut() -> Result<u32>,
) -> Result<usize> {
    let copy_len = output.len().min(count);
    let mut offset = 0;
    while offset < count {
        let word = read_word()?;
        let chunk = (count - offset).min(4);
        if offset < copy_len {
            let copied = chunk.min(copy_len - offset);
            bytes_from_word(word, &mut output[offset..offset + copied]);
        }
        offset += chunk;
    }
    if count > output.len() {
        return Err(I3cHciError::NoSpace);
    }
    Ok(copy_len)
}

impl<Y: FnMut(u32)> I3cHciPio<'_, Y> {
    fn wait_status(&mut self, mask: u32) -> Result<()> {
        let completion = self.completion;
        let signals = self.wait_signal_guard();
        let result = completion.wait_event(self.poll_budget.saturating_add(1), || {
            if let Some(signals) = &signals {
                signals.arm(mask);
            }
            if self.try_status(mask)? {
                return Ok(Some(()));
            }
            if completion.is_polling() {
                (self.yield_us)(1);
            }
            Ok(None)
        });
        if result == Err(I3cHciError::Timeout) {
            if let Some(trace) = self.trace {
                trace(format_args!(
                    "HCI{} timeout mask={:08x} status={:08x} pending={:08x}",
                    self.regs.bus(),
                    mask,
                    self.regs.pio_intr_status(),
                    self.pending_irq_status
                ));
                self.regs.trace_transfer_state("PIO timeout", trace);
            }
        }
        result
    }
    fn wait_register_clear(
        &mut self,
        read: fn(&I3cHciRegisters) -> u32,
        mask: u32,
        budget: u32,
    ) -> Result<()> {
        let completion = self.completion;
        completion.wait_event(budget.saturating_add(1), || {
            if read(self.regs) & mask == 0 {
                return Ok(Some(()));
            }
            if completion.is_polling() {
                (self.yield_us)(1);
            }
            Ok(None)
        })
    }
    pub(crate) fn poll_yield(&mut self) {
        (self.yield_us)(1);
    }

    pub(crate) fn poll_budget(&self) -> u32 {
        self.poll_budget
    }
}

impl<Y: FnMut(u32)> I3cHciPio<'_, Y> {
    pub(crate) fn trace_callback(&self) -> Option<fn(core::fmt::Arguments<'_>)> {
        self.trace
    }

    pub(crate) fn uses_irq_events(&self) -> bool {
        self.irq_events.is_some()
    }

    pub(crate) fn into_wait_context(self) -> (Y, u32) {
        (self.yield_us, self.poll_budget)
    }
}

enum PioPhase {
    Tx,
    Command,
    Response,
}
struct PioCommand<'a> {
    transfer: HciTransfer<'a>,
    tx_offset: usize,
    phase: PioPhase,
}

pub(crate) struct PioCommandOperation<'operation, 'regs, 'buffer, Y: FnMut(u32)> {
    pio: &'operation mut I3cHciPio<'regs, Y>,
    signals: Option<PioWaitSignals<'regs>>,
    pending: PioCommand<'buffer>,
    completed: bool,
}
impl<Y: FnMut(u32)> super::completion::Operation for PioCommandOperation<'_, '_, '_, Y> {
    type Output = HciTransferResult;
    type Error = I3cHciError;
    fn advance(&mut self) -> Result<super::completion::Progress<HciTransferResult>> {
        let progress = self.pio.progress_command(&mut self.pending)?;
        if matches!(&progress, super::completion::Progress::Complete(_)) {
            self.completed = true;
        }
        Ok(progress)
    }
    fn prepare_wait(&mut self) -> WaitReason {
        let Some(signals) = &self.signals else {
            return WaitReason::Recheck;
        };
        signals.arm(match self.pending.phase {
            PioPhase::Tx => STAT_TX_THLD,
            PioPhase::Command => STAT_CMD_QUEUE_READY,
            PioPhase::Response => STAT_RESP_READY,
        });
        WaitReason::Interrupt
    }
    fn on_poll_pending(&mut self) {
        (self.pio.yield_us)(1);
    }
}
impl<Y: FnMut(u32)> Drop for PioCommandOperation<'_, '_, '_, Y> {
    fn drop(&mut self) {
        if !self.completed {
            self.pio.command_faulted = true;
        }
    }
}
impl<Y: FnMut(u32)> I3cHciPio<'_, Y> {
    /// Synchronous multi-step paths need the same failure latch as operation
    /// guards: a timeout may leave a partial TX or an unconsumed response.
    fn command_sequence<T>(&mut self, sequence: impl FnOnce(&mut Self) -> Result<T>) -> Result<T> {
        self.require_command_ready()?;
        self.command_faulted = true;
        let value = sequence(self)?;
        self.command_faulted = false;
        Ok(value)
    }

    fn require_command_ready(&self) -> Result<()> {
        self.completion.check_active()?;
        if self.command_faulted {
            Err(I3cHciError::RecoveryRequired)
        } else {
            Ok(())
        }
    }
}

// Scope temporary controller FIFO-ready IRQs to the wait. CMD/TX readiness is
// normally asserted while idle, so leaving these enabled causes an IRQ storm.
// Target drain ISR subscriptions are never replaced by this guard.
struct PioWaitSignals<'a> {
    regs: &'a I3cHciRegisters,
    events: &'static IsrEvents,
    policy: u32,
    completion: CompletionMode,
}
impl PioWaitSignals<'_> {
    fn arm(&self, source: u32) {
        self.events.quiesce_io_signals(|_| {
            let mask = source | STAT_ALL_ERRORS;
            self.regs
                .write_pio_intr_status_enable(self.regs.pio_intr_status_enable() | mask);
            self.regs.write_pio_intr_signal_enable(mask);
        });
    }
}
impl Drop for PioWaitSignals<'_> {
    fn drop(&mut self) {
        // A new registration owns its own policy. Never re-enable an old one.
        critical_section::with(|_| {
            if self
                .completion
                .validate_bus(self.regs.bus() as usize)
                .is_ok()
            {
                self.events.quiesce_io_signals(|_| {
                    self.regs.write_pio_intr_signal_enable(self.policy);
                });
            }
        });
    }
}
