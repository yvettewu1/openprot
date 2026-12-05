// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
//! Opt-in non-destructive register dumps; never consume FIFO ports.
use super::cmd::{HciCommand, HciCommandV1, HciResponse};
use super::error::DmaError;
use super::registers::I3cHciRegisters;
use core::ptr::read_volatile;

impl super::irq::IrqDiagnostics {
    /// Format previously captured RAM only; call from normal task context.
    pub fn trace(&self, bus: u8, output: fn(core::fmt::Arguments<'_>)) {
        output(format_args!(
            "IRQ HCI{} counts: ENTER={} SERVICE_EXIT={} DISPATCH_EXIT={}",
            bus, self.entered, self.serviced, self.dispatch_exited,
        ));
        for (stage, snapshot) in [("ENTRY", self.entry), ("SERVICE_EXIT", self.service_exit)] {
            output(format_args!(
                "IRQ HCI{} {}: SUMMARY={:08x} PRIVATE={:08x} PRIVATE_STATUS_EN={:08x} PRIVATE_SIGNAL_EN={:08x} CORE={:08x} CORE_SIGNAL_EN={:08x} IO={:08x} IO_SIGNAL_EN={:08x}",
                bus,
                stage,
                snapshot.summary,
                snapshot.private_status,
                snapshot.private_status_enable,
                snapshot.private_signal_enable,
                snapshot.core_status,
                snapshot.core_signal_enable,
                snapshot.io_status,
                snapshot.io_signal_enable,
            ));
        }
    }
}

impl super::pio::PioTargetTrace {
    /// Format a previously captured binary record after FIFO service has stopped.
    /// No register reads here: fault evidence must describe the pre-reset state.
    pub fn trace(&self, bus: u8, output: fn(core::fmt::Arguments<'_>)) {
        use super::pio::{PioTargetTrace, TargetResponse};
        match *self {
            PioTargetTrace::Response { raw, state } => {
                let r = TargetResponse::parse(raw);
                output(format_args!(
                    "HCI{} PIO response={:08x} status={} tid={} received={} ccc={} hdr={:02x} len={}",
                    bus, raw, r.status, r.tid, r.target_received, r.ccc, r.ccc_hdr, r.data_len
                ));
                state.trace(bus, "RESPONSE_POP", output);
            }
            PioTargetTrace::RxDrained {
                response,
                requested,
                copied,
                first_word,
                state,
            } => {
                let head_len = copied.min(4);
                let head = first_word.to_le_bytes();
                output(format_args!(
                    "HCI{} PIO RX_DRAIN: response={:08x?} requested={} copied={} first_bytes={:02x?}",
                    bus,
                    response,
                    requested,
                    copied,
                    &head[..head_len]
                ));
                state.trace(bus, "RX_DRAIN", output);
            }
            PioTargetTrace::DiscardedResponse(raw) => {
                let r = TargetResponse::parse(raw);
                output(format_args!(
                    "HCI{} PIO CANCELLED_RESPONSE: raw={:08x} status={} received={} ccc={} hdr={:02x} len={}",
                    bus, raw, r.status, r.target_received, r.ccc, r.ccc_hdr, r.data_len
                ));
            }
            PioTargetTrace::Fault(s) => {
                output(format_args!(
                    "HCI{} PIO PRE-RESET: HC={:08x} CORE_RAW={:08x} CORE_ERRORS={:08x} PIO_RAW={:08x} PIO_ERRORS={:08x} LAST_RESP={:08x?}",
                    bus,
                    s.hc_control,
                    s.core_status,
                    s.core_errors,
                    s.pio_status,
                    s.pio_errors,
                    s.last_response
                ));
                output(format_args!(
                    "HCI{} PIO PRE-RESET: PTR0={:08x} CMD W/R={}/{} RESP W/R={}/{} TX W/R={}/{}",
                    bus,
                    s.queue_ptr0,
                    s.queue_ptr0 & 3,
                    (s.queue_ptr0 >> 2) & 3,
                    (s.queue_ptr0 >> 4) & 3,
                    (s.queue_ptr0 >> 6) & 3,
                    (s.queue_ptr0 >> 12) & 0x1f,
                    (s.queue_ptr0 >> 20) & 0x1f
                ));
                output(format_args!(
                    "HCI{} PIO PRE-RESET: PTR1={:08x} RX W/R={}/{} IBI_DATA W/R={}/{}",
                    bus,
                    s.queue_ptr1,
                    s.queue_ptr1 & 0x1f,
                    (s.queue_ptr1 >> 8) & 0x1f,
                    (s.queue_ptr1 >> 16) & 0x1f,
                    (s.queue_ptr1 >> 24) & 0x1f
                ));
            }
            PioTargetTrace::Resumed { hc_control } => output(format_args!(
                "HCI{} target PIO resumed: HC={:08x}; pending transfers cancelled",
                bus, hc_control
            )),
            PioTargetTrace::RecoveryTimeout { reset, hc_control } => output(format_args!(
                "HCI{} target PIO recovery timeout: RESET={:08x} HC={:08x}; reinitialize required",
                bus, reset, hc_control
            )),
        }
    }
}

impl super::pio::PioTargetFifoState {
    fn trace(&self, bus: u8, stage: &str, output: fn(core::fmt::Arguments<'_>)) {
        output(format_args!(
            "HCI{} PIO {}: HC={:08x} CORE={:08x} PIO={:08x} PTR0={:08x} PTR1={:08x} RESP W/R={}/{} RX W/R={}/{}",
            bus,
            stage,
            self.hc_control,
            self.core_status,
            self.pio_status,
            self.queue_ptr0,
            self.queue_ptr1,
            (self.queue_ptr0 >> 4) & 3,
            (self.queue_ptr0 >> 6) & 3,
            self.queue_ptr1 & 0x1f,
            (self.queue_ptr1 >> 8) & 0x1f
        ));
    }
}

impl I3cHciRegisters {
    /// Target setup snapshot for opt-in tracing. These are non-destructive
    /// status/configuration reads; never consume a response or data FIFO.
    pub(crate) fn trace_target_state(&self, trace: fn(core::fmt::Arguments<'_>)) {
        let hc_control = self.hc_control();
        trace(format_args!(
            "HCI{} target setup: HC={:08x} PIO_MODE={} CTRL={:08x} ASPEED={:08x} TARGET={:08x}",
            self.bus(),
            hc_control,
            hc_control & super::constants::HC_CONTROL_PIO_MODE != 0,
            self.aspeed_ctrl(),
            self.aspeed_status(),
            self.aspeed_slave_status1()
        ));
        trace(format_args!(
            "HCI{} target PIO: STATUS={:08x} STATUS_EN={:08x} SIGNAL_EN={:08x} QUEUE_THLD={:08x} DATA_THLD={:08x}",
            self.bus(),
            self.pio_intr_status(),
            self.pio_intr_status_enable(),
            self.pio_intr_signal_enable(),
            self.pio_queue_thld_ctrl(),
            self.pio_data_buffer_thld_ctrl()
        ));
        trace(format_args!(
            "HCI{} target IRQ: HC_INTR={:08x} SUMMARY={:08x} PRESENT={:08x} CAP_CTRL={:08x}",
            self.bus(),
            self.intr_status(),
            self.aspeed_intr_summary(),
            self.present_state(),
            self.aspeed_slave_cap_ctrl()
        ));
        trace(format_args!(
            "HCI{} target queues: SIZE={:08x} PTR0={:08x}",
            self.bus(),
            self.pio_queue_size(),
            self.aspeed_queue_pointers()
        ));
    }

    /// Non-destructive snapshots; never read FIFO ports for diagnostics.
    pub fn trace_transfer_state(&self, stage: &str, trace: fn(core::fmt::Arguments<'_>)) {
        let queue = self.aspeed_queue_pointers();
        trace(format_args!(
            "HCI{} {} QUEUE_PTR0={:08x} CMD W/R={}/{} TX W/R={}/{} CTRL={:08x}",
            self.bus(),
            stage,
            queue,
            queue & 3,
            (queue >> 2) & 3,
            (queue >> 12) & 0x1f,
            (queue >> 20) & 0x1f,
            self.aspeed_ctrl()
        ));
        trace(format_args!(
            "HCI{} PHY SDR0 SCL={:08x} TBIT={:08x} HOLD={:08x} TARGET_HOLD={:08x} OPTION={:08x}",
            self.bus(),
            self.phy_038(),
            self.phy_03c(),
            self.phy_040(),
            self.phy_090(),
            self.phy_0cc()
        ));
        trace(format_args!(
            "HCI{} PHY SDR4 SCL={:08x} TBIT={:08x} HOLD={:08x}",
            self.bus(),
            self.phy_068(),
            self.phy_06c(),
            self.phy_070()
        ));
    }
}

impl<Y: FnMut(u32)> super::core::I3cHciCore<Y> {
    /// Print the successful initialization's calculated timing, once at bring-up.
    /// counter_scl is derived from SCL counts; it is not a wire measurement.
    pub fn trace_timing(&self, trace: fn(core::fmt::Arguments<'_>)) {
        let Some(timing) = self.programmed_timing() else {
            trace(format_args!(
                "HCI{} TIMING: no configured timing programmed",
                self.regs().bus()
            ));
            return;
        };
        let source = if self
            .board_config()
            .is_some_and(|b| b.timing.input_clock_hz.is_some())
        {
            "override"
        } else {
            "SCU"
        };
        let high = (timing.sdr[0] >> 16) & 0x7ff;
        let low = timing.sdr[0] & 0x7ff;
        trace(format_args!(
            "HCI{} TIMING input={}Hz ({}) requested_scl={}Hz counter_scl={}Hz bank=SDR{}",
            self.regs().bus(),
            timing.input_hz,
            source,
            timing.requested_scl_hz,
            timing.input_hz / (high + low + 2),
            timing.bank
        ));
        trace(format_args!(
            "HCI{} PHY calculated SCL={:08x} (H={} L={}) TBIT={:08x} HOLD={:08x} OD={:08x}",
            self.regs().bus(),
            timing.sdr[0],
            high,
            low,
            timing.sdr[1],
            timing.sdr[2],
            timing.od[1]
        ));
        let readback = [
            self.regs().phy_038(),
            self.regs().phy_03c(),
            self.regs().phy_040(),
        ];
        if readback != timing.sdr {
            trace(format_args!(
                "HCI{} PHY SDR0 readback mismatch: SCL={:08x} TBIT={:08x} HOLD={:08x}",
                self.regs().bus(),
                readback[0],
                readback[1],
                readback[2]
            ));
        }
    }
}

impl super::dma::Ring {
    pub(super) fn dump_dma_state(&self, stage: &str) {
        if let Some((regs, status, trace)) = self.diagnostic_context() {
            trace(format_args!(
                "{}: DMA:: RING_STATUS={:08x} INTR={:08x} OP1={:08x} OP2={:08x}",
                stage,
                regs.dma_ring_status(),
                status,
                regs.dma_ring_operation1(),
                regs.dma_ring_operation2(),
            ));
        }
    }
    pub fn dump_ibi_state(&self) {
        if let Some((regs, status, trace)) = self.diagnostic_context() {
            trace(format_args!(
                "IBI controller: HC_CONTROL={:08x} HC_INTR_STATUS={:08x} ASPEED_STATUS={:08x} IBI_TERMINATE={:08x}",
                regs.hc_control(),
                regs.intr_status(),
                regs.aspeed_status(),
                regs.aspeed_ibi_terminate_control(),
            ));
            trace(format_args!(
                "DMA: RING_STATUS={:08x} RING_CONTROL={:08x} CR_SETUP={:08x} IBI_SETUP={:08x}",
                regs.dma_ring_status(),
                regs.dma_ring_control(),
                regs.dma_ring_cr_setup(),
                regs.dma_ring_ibi_setup(),
            ));

            trace(format_args!(
                "DMA: INTR={:08x} INTR_EN={:08x} OP1={:08x} OP2={:08x} CHUNK={:08x}",
                status,
                regs.dma_ring_intr_status_enable(),
                regs.dma_ring_operation1(),
                regs.dma_ring_operation2(),
                regs.dma_ring_chunk_control(),
            ));

            trace(format_args!(
                "DMA: IBI_STATUS_BASE={:08x}:{:08x} IBI_DATA_BASE={:08x}:{:08x}",
                regs.dma_ring_ibi_status_base_hi(),
                regs.dma_ring_ibi_status_base_lo(),
                regs.dma_ring_ibi_data_base_hi(),
                regs.dma_ring_ibi_data_base_lo(),
            ));
        }
    }
    pub(super) fn snapshot(&self) {
        if let Some((regs, status, trace)) = self.diagnostic_context() {
            trace(format_args!(
                "DMA ring status={:08x} intr={:08x} op1={:08x} op2={:08x}",
                regs.dma_ring_status(),
                status,
                regs.dma_ring_operation1(),
                regs.dma_ring_operation2()
            ));
        }
    }
}

impl super::dma::Ring {
    /// Legacy diagnostic helper: compare RX with expected bytes.
    /// Applications use I3cController::read/write instead.
    pub fn transfer(
        &mut self,
        command: HciCommandV1,
        tid: u8,
        read: bool,
        xfer_data: &[u8],
    ) -> core::result::Result<HciResponse, DmaError> {
        let (result, buffer) =
            self.transfer_buffered(HciCommand::V1(command), tid, read, xfer_data)?;
        if !result.success() {
            return Err(DmaError::Fault("DMA response reports transfer failure"));
        }
        if read {
            if result.data_len != xfer_data.len() {
                return Err(DmaError::Fault("DMA read length mismatch"));
            }
            for (i, expected) in xfer_data.iter().enumerate() {
                let actual = unsafe { read_volatile(buffer.add(i)) };
                if actual != *expected {
                    return Err(DmaError::Fault("DMA read payload mismatch"));
                }
            }
        } else if result.data_len != 0 {
            return Err(DmaError::Fault("DMA write reports untransferred bytes"));
        }
        Ok(result)
    }
}

// Captured by the operation owner while its DMA memory claim is still live.
// This contains scalar values only; it never extends a DMA buffer reference.
pub(super) struct DmaCommandFailure {
    pub(super) bus: u8,
    pub(super) phase: &'static str,
    pub(super) event_status: u32,
    pub(super) slot: usize,
    pub(super) expected_tid: u8,
    pub(super) command_cpu: usize,
    pub(super) response_cpu: usize,
    pub(super) response: u32,
    pub(super) words: [u32; 7],
    pub(super) count: usize,
}

impl DmaCommandFailure {
    pub(super) fn trace(
        &self,
        regs: &super::registers::I3cHciRegisters,
        trace: fn(core::fmt::Arguments<'_>),
    ) {
        // Snapshot all non-destructive MMIO before formatting can add delay.
        let ring = (
            regs.dma_ring_intr_status(),
            regs.dma_ring_operation1(),
            regs.dma_ring_operation2(),
            regs.aspeed_wdma_debug_low(),
            regs.aspeed_rdma_debug_low(),
        );
        let bases = (
            regs.dma_ring_cmd_base_hi(),
            regs.dma_ring_cmd_base_lo(),
            regs.dma_ring_resp_base_hi(),
            regs.dma_ring_resp_base_lo(),
        );
        trace(format_args!(
            "HCI{} DMA COMMAND FAILURE: phase={} slot={} expected_tid={} EVENT={:08x} LIVE={:08x} OP1={:08x} OP2={:08x}",
            self.bus,
            self.phase,
            self.slot,
            self.expected_tid,
            self.event_status,
            ring.0,
            ring.1,
            ring.2,
        ));
        trace(format_args!(
            "HCI{} DMA MEMORY: CMD_CPU={:08x} RESP_CPU={:08x} RESP_RAW={:08x} WDMA={:08x} RDMA={:08x}",
            self.bus, self.command_cpu, self.response_cpu, self.response, ring.3, ring.4,
        ));
        trace(format_args!(
            "HCI{} DMA BASES: CMD_BUS={:08x}:{:08x} RESP_BUS={:08x}:{:08x}",
            self.bus, bases.0, bases.1, bases.2, bases.3,
        ));
        trace(format_args!(
            "HCI{} DMA CMD_WORDS={:08x?}",
            self.bus,
            self.words.get(..self.count).unwrap_or(&[]),
        ));
    }
}
