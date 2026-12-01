// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

//! Interrupt dispatch for the AST1080 MIPI I3C HCI.
//!
//! Controller PIO and DMA retain flag-and-defer handling. Opt-in target PIO
//! drains responses and RX bytes into caller-sized static storage in the ISR:
//!
//! - the ISR owns a separate MMIO register facade;
//! - the ISR never borrows `I3cHciCore`, `I3cHciMaster`, or `I3cHciPio`;
//! - interrupt state is latched into per-bus atomics;
//! - target IRQ storage is independent of application/driver borrows;
//! - application event delivery and recovery remain in normal context;
//! - the integration layer owns the NVIC vector and mask.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicU32, Ordering};

use critical_section::Mutex;

use super::constants::{
    ASPEED_INTR_SUM_CAP, ASPEED_INTR_SUM_INHOUSE, ASPEED_INTR_SUM_PIO, ASPEED_INTR_SUM_RHS,
    HC_CONTROL_RESUME, INTR_HC_INTERNAL_ERR, MAX_BUSES, MIPI_I3C_HCI_CORE_IRQS,
};
use super::core::IoMode;
use super::error::{I3cHciError, Result};
use super::pio::{STAT_ALL_ERRORS, STAT_RESP_READY, TargetResponse};
use super::registers::I3cHciRegisters;

/// Everything needed directly by the ISR for one HCI instance.
///
/// This context intentionally contains no references to thread-owned driver
/// objects.
pub struct IsrCtx {
    regs: I3cHciRegisters,
    io_mode: IoMode,
    target: Option<TargetIrqBinding>,
}

// SAFETY:
// `IsrCtx` contains an MMIO facade and optionally shared static IRQ storage.
// Access to a parked context is serialized by `critical_section`.
unsafe impl Send for IsrCtx {}

impl IsrCtx {
    /// Construct an ISR context for one HCI bus.
    ///
    /// # Safety
    ///
    /// The caller must ensure this register handle refers to the same physical
    /// controller whose normal driver access is serialized against the ISR.
    pub unsafe fn new(bus: u8, io_mode: IoMode) -> Option<Self> {
        let regs = unsafe { I3cHciRegisters::new(bus) }?;

        Some(Self {
            regs,
            io_mode,
            target: None,
        })
    }
}

/// State passed from ISR context back to normal driver context.
///
/// The ISR latches status here. Target response/RX data uses separate static
/// storage; thread-owned transfer buffers are never accessed from the ISR.
pub struct IsrEvents {
    core_status: AtomicU32,
    io_status: AtomicU32,
    vendor_status: AtomicU32,
    masked_io_signals: AtomicU32,
    target_generation: AtomicU32,
}

impl IsrEvents {
    const fn new() -> Self {
        Self {
            core_status: AtomicU32::new(0),
            io_status: AtomicU32::new(0),
            vendor_status: AtomicU32::new(0),
            masked_io_signals: AtomicU32::new(0),
            target_generation: AtomicU32::new(0),
        }
    }

    /// Atomically take the pending HCI core interrupt bits.
    pub fn take_core_status(&self) -> u32 {
        self.core_status.swap(0, Ordering::AcqRel)
    }

    /// Atomically take the pending PIO/DMA interrupt bits.
    pub fn take_io_status(&self) -> u32 {
        self.io_status.swap(0, Ordering::AcqRel)
    }

    /// Serialize task-side sampling with ISR latching/masking. FIFO levels in
    /// the latch are wakeup hints only; callers must use the live level.
    pub(crate) fn snapshot_io_status(&self, read: impl FnOnce() -> u32) -> (u32, u32) {
        critical_section::with(|_| (read(), self.take_io_status()))
    }

    /// Sample selected core faults with the ISR excluded. Leave unrelated
    /// core notifications and all I/O readiness/error evidence for their owner.
    pub(crate) fn snapshot_core_status(&self, mask: u32, read: impl FnOnce() -> u32) -> (u32, u32) {
        critical_section::with(|_| {
            (
                read() & mask,
                self.core_status.fetch_and(!mask, Ordering::AcqRel) & mask,
            )
        })
    }

    /// Capture the ISR's saved I/O policy and mask hardware as one operation.
    /// Recovery retains that policy until queues have been reset and resumed.
    pub(crate) fn quiesce_io_signals<T>(&self, quiesce: impl FnOnce(u32) -> T) -> T {
        critical_section::with(|_| quiesce(self.masked_io_signals.swap(0, Ordering::AcqRel)))
    }

    /// The deferred consumer owns W1C. Retire only its sampled bits while the
    /// ISR is excluded, preserving unrelated command/IBI evidence.
    pub(crate) fn ack_io_status(&self, mask: u32, acknowledge: impl FnOnce()) {
        critical_section::with(|_| {
            acknowledge();
            self.io_status.fetch_and(!mask, Ordering::AcqRel);
        });
    }

    pub(crate) fn rearm_io_signals(&self, rearm: impl FnOnce(u32)) {
        critical_section::with(|_| {
            rearm(self.masked_io_signals.swap(0, Ordering::AcqRel));
        });
    }

    /// Peek at pending PIO/DMA interrupt bits without clearing them.
    pub fn pending_io_status(&self) -> u32 {
        self.io_status.load(Ordering::Acquire)
    }

    /// Atomically take pending ASPEED vendor/private summary bits.
    pub fn take_vendor_status(&self) -> u32 {
        self.vendor_status.swap(0, Ordering::AcqRel)
    }

    /// Drop stale software state while NVIC is masked, before registration.
    /// This does not acknowledge hardware or restore masked signal enables.
    /// Never clear an active transport's latch.
    pub fn clear(&self) {
        self.core_status.store(0, Ordering::Release);
        self.io_status.store(0, Ordering::Release);
        self.vendor_status.store(0, Ordering::Release);
        self.masked_io_signals.store(0, Ordering::Release);
    }
}

static ISR_EVENTS: [IsrEvents; MAX_BUSES] = [
    IsrEvents::new(),
    IsrEvents::new(),
    IsrEvents::new(),
    IsrEvents::new(),
    IsrEvents::new(),
    IsrEvents::new(),
    IsrEvents::new(),
    IsrEvents::new(),
];

static BUS_ISR: [Mutex<UnsafeCell<Option<IsrCtx>>>; MAX_BUSES] = [
    Mutex::new(UnsafeCell::new(None)),
    Mutex::new(UnsafeCell::new(None)),
    Mutex::new(UnsafeCell::new(None)),
    Mutex::new(UnsafeCell::new(None)),
    Mutex::new(UnsafeCell::new(None)),
    Mutex::new(UnsafeCell::new(None)),
    Mutex::new(UnsafeCell::new(None)),
    Mutex::new(UnsafeCell::new(None)),
];

#[must_use]
pub fn isr_events(bus: usize) -> Option<&'static IsrEvents> {
    ISR_EVENTS.get(bus)
}

/// Claim the interrupt-dispatch slot for one HCI bus.
///
/// One live HCI controller is allowed per physical bus.
#[must_use]
pub fn register_i3c_hci_irq_handler(bus: usize, ctx: IsrCtx) -> bool {
    if bus != usize::from(ctx.regs.bus()) {
        return false;
    }
    let Some(slot) = BUS_ISR.get(bus) else {
        return false;
    };

    critical_section::with(|cs| {
        // SAFETY:
        // Access is serialized by the critical section and the reference does
        // not escape this function.
        let parked = unsafe { &mut *slot.borrow(cs).get() };

        if parked.is_some() {
            return false;
        }

        *parked = Some(ctx);

        if let Some(events) = ISR_EVENTS.get(bus) {
            events.clear();
        }

        true
    })
}

/// Release an ISR slot after a failed bring-up.
///
/// Do not call this on a live controller.
pub fn unregister_i3c_hci_irq_handler(bus: usize) {
    let Some(slot) = BUS_ISR.get(bus) else {
        return;
    };

    critical_section::with(|cs| {
        // SAFETY: serialized by the critical section.
        let parked = unsafe { &mut *slot.borrow(cs).get() };
        if let Some(ctx) = parked.take() {
            if let Some(binding) = ctx.target {
                ctx.regs.write_pio_intr_signal_enable(0);
                binding.storage.release();
            }
        }
    });
}

/// Entry point called by the platform/kernel interrupt vector.
#[inline]
pub fn dispatch_i3c_hci_irq(bus: usize) {
    critical_section::with(|cs| {
        let Some(slot) = BUS_ISR.get(bus) else {
            return;
        };

        // SAFETY:
        // The critical section excludes registration/unregistration while this
        // borrowed context is in use.
        let parked = unsafe { &*slot.borrow(cs).get() };

        if let Some(ctx) = parked {
            isr_service(ctx);
        }
    });
}

fn isr_service(ctx: &IsrCtx) {
    let regs = &ctx.regs;
    let bus = usize::from(regs.bus());

    let Some(events) = ISR_EVENTS.get(bus) else {
        return;
    };

    let mut summary = regs.aspeed_intr_summary();

    /*
     * Match the Zephyr vendor IRQ routing:
     *
     * CAP       -> HCI core
     * PIO/RHS   -> selected I/O backend
     * INHOUSE   -> ASPEED private/vendor events
     */

    if (summary & ASPEED_INTR_SUM_CAP) != 0 {
        handle_core_irq(regs, events);
        summary &= !ASPEED_INTR_SUM_CAP;
    }

    if (summary & (ASPEED_INTR_SUM_PIO | ASPEED_INTR_SUM_RHS)) != 0 {
        match ctx.io_mode {
            IoMode::Pio => {
                if let Some(binding) = &ctx.target {
                    // A core fault already acknowledged above still takes
                    // precedence over queued responses; recovery will cancel.
                    // Wake hint only: the task checks the software queue,
                    // since the hardware level may clear while draining.
                    events.io_status.fetch_or(STAT_RESP_READY, Ordering::AcqRel);
                    if events.core_status.load(Ordering::Acquire) & INTR_HC_INTERNAL_ERR != 0
                        || !binding.storage.drain(regs)
                    {
                        // Software overflow can happen after the last response
                        // was popped, so masking must also work with status=0.
                        mask_pio_irq(regs, events, regs.pio_intr_status());
                    }
                } else {
                    handle_pio_irq(regs, events);
                }
            }

            IoMode::Dma => handle_rhs_irq(regs, events),
        }

        summary &= !(ASPEED_INTR_SUM_PIO | ASPEED_INTR_SUM_RHS);
    }

    if (summary & ASPEED_INTR_SUM_INHOUSE) != 0 {
        /*
         * Preserve the fact that a vendor interrupt occurred without touching
         * target/IBI state in the ISR. Normal context can decode it later.
         */
        events
            .vendor_status
            .fetch_or(ASPEED_INTR_SUM_INHOUSE, Ordering::AcqRel);

        summary &= !ASPEED_INTR_SUM_INHOUSE;
    }

    /*
     * AST1080/ASPEED interrupt aggregator acknowledgement.
     */
    regs.aspeed_intr_renew();

    /*
     * Preserve unexpected summary bits for diagnostics instead of silently
     * discarding them.
     */
    if summary != 0 {
        events.vendor_status.fetch_or(summary, Ordering::AcqRel);
    }
}

fn handle_core_irq(regs: &I3cHciRegisters, events: &IsrEvents) {
    let status = regs.intr_status();

    if status == 0 {
        return;
    }

    /*
     * INTR_STATUS is W1C. Latch before clearing so normal driver context can
     * decide whether recovery is required.
     */
    let relevant = status & MIPI_I3C_HCI_CORE_IRQS;

    if relevant != 0 {
        events.core_status.fetch_or(relevant, Ordering::AcqRel);
    }

    regs.write_intr_status(status);
}

fn handle_rhs_irq(regs: &I3cHciRegisters, events: &IsrEvents) {
    let status = regs.dma_ring_intr_status();

    if status == 0 {
        return;
    }

    events.io_status.fetch_or(status, Ordering::AcqRel);
    // Leave W1C to the task: a second acknowledgement here/there could clear
    // a newer same-bit notification. Mask until the consumer acknowledges.
    events
        .masked_io_signals
        .fetch_or(regs.dma_ring_intr_signal_enable(), Ordering::AcqRel);
    regs.write_dma_ring_intr_signal_enable(0);
}
fn handle_pio_irq(regs: &I3cHciRegisters, events: &IsrEvents) {
    let status = regs.pio_intr_status();
    if status != 0 {
        // Controller/legacy target: borrowed FIFO buffers stay task-owned.
        mask_pio_irq(regs, events, status);
    }
}

fn mask_pio_irq(regs: &I3cHciRegisters, events: &IsrEvents, status: u32) {
    events.io_status.fetch_or(status, Ordering::AcqRel);
    // Save the complete policy, including IBI, before masking level sources.
    // The deferred owner retains responsibility for W1C and recovery.
    events
        .masked_io_signals
        .fetch_or(regs.pio_intr_signal_enable(), Ordering::AcqRel);
    regs.write_pio_intr_signal_enable(0);
}

/// Static, caller-sized storage for target PIO interrupt reception.
///
/// ENTRIES counts response descriptors; BYTES is the total RX payload capacity,
/// shared by all queued responses. Hardware-served CCC reads and target TX/IBI
/// completions consume no payload space. Only one target may claim this storage.
/// The ISR never retains references to application buffers or invokes callbacks.
pub struct PioTargetIrqQueue<const ENTRIES: usize, const BYTES: usize> {
    state: Mutex<UnsafeCell<TargetQueueState<ENTRIES, BYTES>>>,
}

// SAFETY: every access to state is enclosed in critical_section::with.
unsafe impl<const N: usize, const B: usize> Sync for PioTargetIrqQueue<N, B> {}

impl<const N: usize, const B: usize> PioTargetIrqQueue<N, B> {
    pub const fn new() -> Self {
        Self {
            state: Mutex::new(UnsafeCell::new(TargetQueueState::new())),
        }
    }

    fn with_state<T>(&self, f: impl FnOnce(&mut TargetQueueState<N, B>) -> T) -> T {
        critical_section::with(|cs| {
            // SAFETY: the reference stays inside the critical section.
            f(unsafe { &mut *self.state.borrow(cs).get() })
        })
    }
}

impl<const N: usize, const B: usize> Default for PioTargetIrqQueue<N, B> {
    fn default() -> Self {
        Self::new()
    }
}

struct TargetQueueState<const N: usize, const B: usize> {
    records: [u32; N],
    payload: [u8; B],
    read: usize,
    write: usize,
    count: usize,
    byte_read: usize,
    byte_write: usize,
    bytes_used: usize,
    claimed: bool,
    active: bool,
    fault: Option<I3cHciError>,
}

impl<const N: usize, const B: usize> TargetQueueState<N, B> {
    const fn new() -> Self {
        Self {
            records: [0; N],
            payload: [0; B],
            read: 0,
            write: 0,
            count: 0,
            byte_read: 0,
            byte_write: 0,
            bytes_used: 0,
            claimed: false,
            active: false,
            fault: None,
        }
    }

    fn reset(&mut self, active: bool) {
        self.read = 0;
        self.write = 0;
        self.count = 0;
        self.byte_read = 0;
        self.byte_write = 0;
        self.bytes_used = 0;
        self.fault = None;
        self.active = active;
    }

    fn fail(&mut self, fault: I3cHciError) {
        self.fault = Some(fault);
        self.active = false;
    }

    fn push(&mut self, raw: u32, mut read_word: impl FnMut() -> u32) {
        let response = TargetResponse::parse(raw);
        if !response.success() {
            self.fail(I3cHciError::Transfer(response.status));
            return;
        }
        let count = response.received_len();
        if self.count == N || count > B - self.bytes_used {
            self.fail(I3cHciError::NoSpace);
            return;
        }
        // One descriptor authorizes its complete RX payload, including a short
        // final DWORD. Never wait on RX_THLD, and never read RX for a CCC reply.
        let mut left = count;
        while left != 0 {
            let word = read_word().to_le_bytes();
            let part = left.min(4);
            for byte in &word[..part] {
                self.payload[self.byte_write] = *byte;
                self.byte_write = (self.byte_write + 1) % B;
            }
            left -= part;
        }
        self.bytes_used += count;
        self.records[self.write] = raw;
        self.write = (self.write + 1) % N;
        self.count += 1;
    }

    fn drain(
        &mut self,
        mut status: impl FnMut() -> u32,
        mut halted: impl FnMut() -> bool,
        mut response: impl FnMut() -> u32,
        mut rx_word: impl FnMut() -> u32,
    ) -> bool {
        if !self.active {
            return false;
        }
        loop {
            let status = status();
            if status & STAT_ALL_ERRORS != 0 || halted() {
                // Preserve hardware faults for task-side cancellation/reset.
                return false;
            }
            if status & STAT_RESP_READY == 0 {
                return true;
            }
            if self.count == N {
                self.fail(I3cHciError::NoSpace);
                return false;
            }
            self.push(response(), &mut rx_word);
            if self.fault.is_some() {
                return false;
            }
            // Consumer excluded: work is bounded by ENTRIES/BYTES of storage.
            // No waiting, formatting, application callbacks or borrowed buffers.
        }
    }

    fn pop(&mut self, out: &mut [u8]) -> Result<Option<(TargetResponse, bool)>> {
        if let Some(error) = self.fault {
            return Err(error);
        }
        if self.count == 0 {
            return Ok(None);
        }
        let response = TargetResponse::parse(self.records[self.read]);
        let len = response.received_len();
        for offset in 0..len {
            if offset < out.len() {
                out[offset] = self.payload[self.byte_read];
            }
            self.byte_read = (self.byte_read + 1) % B;
        }
        self.bytes_used -= len;
        self.read = (self.read + 1) % N;
        self.count -= 1;
        // A small caller buffer discards only this complete event, as the
        // polling path does; it cannot misalign the following response/payload.
        Ok(Some((response, len <= out.len())))
    }
}

trait TargetIrqStorage: Sync {
    fn claim(&self) -> bool;
    fn release(&self);
    fn reset(&self, active: bool);
    fn fault(&self) -> Option<I3cHciError>;
    fn drain(&self, regs: &I3cHciRegisters) -> bool;
    fn pop(&self, out: &mut [u8]) -> Result<Option<(TargetResponse, bool)>>;
}

impl<const N: usize, const B: usize> TargetIrqStorage for PioTargetIrqQueue<N, B> {
    fn claim(&self) -> bool {
        self.with_state(|state| {
            if N == 0 || B == 0 || state.claimed {
                return false;
            }
            state.claimed = true;
            state.reset(true);
            true
        })
    }
    fn release(&self) {
        self.with_state(|state| {
            state.reset(false);
            state.claimed = false;
        });
    }
    fn reset(&self, active: bool) {
        self.with_state(|state| state.reset(active));
    }
    fn fault(&self) -> Option<I3cHciError> {
        self.with_state(|state| state.fault)
    }
    fn pop(&self, out: &mut [u8]) -> Result<Option<(TargetResponse, bool)>> {
        self.with_state(|state| state.pop(out))
    }
    fn drain(&self, regs: &I3cHciRegisters) -> bool {
        self.with_state(|state| {
            state.drain(
                || regs.pio_intr_status(),
                || {
                    regs.intr_status() & INTR_HC_INTERNAL_ERR != 0
                        || regs.hc_control() & HC_CONTROL_RESUME != 0
                },
                || regs.pio_response_queue_port(),
                || regs.pio_rx_data_port(),
            )
        })
    }
}

struct TargetIrqBinding {
    generation: u32,
    storage: &'static dyn TargetIrqStorage,
}

/// Owns a subscription, not the static storage. A stale handle must never
/// detach a newly registered session or access its hardware.
pub(crate) struct TargetIrqHandle {
    bus: usize,
    generation: u32,
}

impl TargetIrqHandle {
    pub(crate) fn attach<const N: usize, const B: usize>(
        bus: usize,
        storage: &'static PioTargetIrqQueue<N, B>,
    ) -> Result<Self> {
        if N == 0 || B == 0 {
            return Err(I3cHciError::InvalidArgs);
        }
        let slot = BUS_ISR.get(bus).ok_or(I3cHciError::InvalidBus)?;
        critical_section::with(|cs| {
            // SAFETY: registration and IRQ dispatch use this same lock.
            let ctx = unsafe { &mut *slot.borrow(cs).get() }
                .as_mut()
                .ok_or(I3cHciError::InvalidArgs)?;
            if ctx.io_mode != IoMode::Pio || !ctx.regs.aspeed_target_role().target {
                return Err(I3cHciError::InvalidArgs);
            }
            if ctx.target.is_some() {
                return Err(I3cHciError::Busy);
            }
            let events = &ISR_EVENTS[bus];
            let generation = events
                .target_generation
                .load(Ordering::Relaxed)
                .checked_add(1)
                .ok_or(I3cHciError::NoSpace)?;
            if !storage.claim() {
                return Err(I3cHciError::Busy);
            }
            events
                .target_generation
                .store(generation, Ordering::Relaxed);
            ctx.target = Some(TargetIrqBinding {
                generation,
                storage,
            });
            Ok(Self { bus, generation })
        })
    }

    fn with_binding<T>(&self, f: impl FnOnce(&TargetIrqBinding) -> T) -> Result<T> {
        critical_section::with(|cs| {
            let slot = BUS_ISR.get(self.bus).ok_or(I3cHciError::InvalidBus)?;
            // SAFETY: the parked context cannot change inside this section.
            let ctx = unsafe { &*slot.borrow(cs).get() };
            let binding = ctx
                .as_ref()
                .and_then(|ctx| ctx.target.as_ref())
                .filter(|binding| binding.generation == self.generation)
                .ok_or(I3cHciError::RecoveryRequired)?;
            Ok(f(binding))
        })
    }
    pub(crate) fn fault(&self) -> Result<Option<I3cHciError>> {
        self.with_binding(|binding| binding.storage.fault())
    }
    pub(crate) fn pop(&self, out: &mut [u8]) -> Result<Option<(TargetResponse, bool)>> {
        self.with_binding(|binding| binding.storage.pop(out))?
    }
    pub(crate) fn reset(&self, active: bool) {
        let _ = self.with_binding(|binding| binding.storage.reset(active));
    }
}

impl Drop for TargetIrqHandle {
    fn drop(&mut self) {
        critical_section::with(|cs| {
            let Some(slot) = BUS_ISR.get(self.bus) else {
                return;
            };
            // SAFETY: serialized with ISR/registration.
            let ctx = unsafe { &mut *slot.borrow(cs).get() };
            if let Some(ctx) = ctx {
                if ctx
                    .target
                    .as_ref()
                    .is_some_and(|b| b.generation == self.generation)
                {
                    ctx.regs.write_pio_intr_signal_enable(0);
                    if let Some(binding) = ctx.target.take() {
                        binding.storage.release();
                    }
                }
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn acknowledgement_preserves_unrelated_events() {
        let events = IsrEvents::new();
        events
            .io_status
            .store((1 << 11) | (1 << 12), Ordering::Release);
        events.ack_io_status(1 << 11, || {});
        assert_eq!(events.pending_io_status(), 1 << 12);
    }
    #[test]
    fn rearm_takes_saved_subscription_once() {
        let events = IsrEvents::new();
        events.masked_io_signals.store(0x1010, Ordering::Release);
        events.rearm_io_signals(|saved| assert_eq!(saved, 0x1010));
        events.rearm_io_signals(|saved| assert_eq!(saved, 0));
    }
    #[test]
    fn recovery_captures_saved_signals_without_discarding_fault_evidence() {
        let events = IsrEvents::new();
        events.masked_io_signals.store(0x230, Ordering::Release);
        events.io_status.store(0x210, Ordering::Release);
        let policy = events.quiesce_io_signals(|saved| saved | 0x10);
        assert_eq!(policy, 0x230);
        assert_eq!(events.pending_io_status(), 0x210);
        events.rearm_io_signals(|saved| assert_eq!(saved, 0));
    }

    #[test]
    fn core_fault_snapshot_preserves_other_notifications() {
        let events = IsrEvents::new();
        let internal_error = super::super::constants::INTR_HC_INTERNAL_ERR;
        let sequence_cancel = super::super::constants::INTR_HC_SEQ_CANCEL;
        events
            .core_status
            .store(internal_error | sequence_cancel, Ordering::Release);
        events.io_status.store(0x10, Ordering::Release);
        // The ISR may already have acknowledged the hardware core fault.
        assert_eq!(
            events.snapshot_core_status(internal_error, || 0),
            (0, internal_error)
        );
        assert_eq!(events.take_core_status(), sequence_cancel);
        assert_eq!(events.pending_io_status(), 0x10);
        // Polling also sees a live fault with no ISR/latch contribution.
        assert_eq!(
            events.snapshot_core_status(internal_error, || internal_error),
            (internal_error, 0)
        );
    }

    #[test]
    fn snapshot_keeps_live_levels_separate_from_latched_hints() {
        let events = IsrEvents::new();
        events.io_status.store(0x10, Ordering::Release);
        assert_eq!(events.snapshot_io_status(|| 0), (0, 0x10));
        assert_eq!(events.pending_io_status(), 0);
    }

    #[test]
    fn target_irq_drains_more_than_four_cccs_without_reading_rx() {
        use core::cell::Cell;
        let mut queue = TargetQueueState::<8, 8>::new();
        queue.reset(true);
        let popped = Cell::new(0);
        assert!(queue.drain(
            || if popped.get() < 8 { STAT_RESP_READY } else { 0 },
            || false,
            || {
                popped.set(popped.get() + 1);
                0x048e0001
            },
            || panic!("hardware-served GETBCR has no RX payload"),
        ));
        assert_eq!(popped.get(), 8);
        for _ in 0..8 {
            assert_eq!(queue.pop(&mut []).unwrap().unwrap().0.raw, 0x048e0001);
        }
        assert_eq!(queue.pop(&mut []).unwrap(), None);
    }

    #[test]
    fn target_irq_keeps_rx_tails_and_completion_order_across_wrap() {
        let mut queue = TargetQueueState::<3, 7>::new();
        queue.reset(true);
        queue.push(0x0c010001, || 0x0b); // DISEC write
        queue.push(0x08000005, {
            let mut words = [0x44332211, 0xeeeeee55].into_iter();
            move || words.next().expect("extra RX read")
        });
        let mut out = [0xa5; 8];
        assert_eq!(queue.pop(&mut out).unwrap().unwrap().0.ccc_hdr, 1);
        assert_eq!(out[0], 0x0b);
        assert_eq!(queue.pop(&mut out).unwrap().unwrap().0.data_len, 5);
        assert_eq!(&out[..5], &[0x11, 0x22, 0x33, 0x44, 0x55]);
        queue.push(0x01000000, || panic!("IBI completion read RX"));
        queue.push(0x08000003, || 0xffccbbaa); // wraps byte and record rings
        queue.push(0x02000000, || panic!("private read completion read RX"));
        assert_eq!(queue.pop(&mut out).unwrap().unwrap().0.tid, 1);
        assert_eq!(queue.pop(&mut out).unwrap().unwrap().0.received_len(), 3);
        assert_eq!(&out[..3], &[0xaa, 0xbb, 0xcc]);
        assert_eq!(queue.pop(&mut out).unwrap().unwrap().0.tid, 2);
        assert_eq!(queue.bytes_used, 0);
    }

    #[test]
    fn target_irq_short_caller_buffer_discards_only_that_payload() {
        let mut queue = TargetQueueState::<2, 8>::new();
        queue.reset(true);
        queue.push(0x08000004, || 0x44332211);
        queue.push(0x08000002, || 0x0000bbaa);
        let mut short = [0; 2];
        let (first, fits) = queue.pop(&mut short).unwrap().unwrap();
        assert_eq!(first.data_len, 4);
        assert!(!fits);
        assert_eq!(short, [0x11, 0x22]);
        assert!(queue.pop(&mut short).unwrap().unwrap().1);
        assert_eq!(short, [0xaa, 0xbb]);
        assert_eq!(queue.fault, None);
    }

    #[test]
    fn target_irq_storage_overflow_faults_before_extra_fifo_reads() {
        let mut queue = TargetQueueState::<1, 2>::new();
        queue.reset(true);
        queue.push(0x048e0000, || unreachable!());
        assert!(!queue.drain(
            || STAT_RESP_READY,
            || false,
            || panic!("response popped without metadata space"),
            || panic!("RX popped without metadata space")
        ));
        assert_eq!(queue.pop(&mut []), Err(I3cHciError::NoSpace));
        queue.reset(true); // recovery cancels all previously buffered records
        assert_eq!(queue.pop(&mut []), Ok(None));
        queue.push(0x08000003, || panic!("RX popped without payload space"));
        assert_eq!(queue.pop(&mut []), Err(I3cHciError::NoSpace));
        assert!(!queue.active);
    }

    #[test]
    fn target_irq_fault_or_quiesce_stops_draining_and_reset_discards_records() {
        let mut queue = TargetQueueState::<2, 4>::new();
        queue.reset(true);
        queue.push(0x048d0000, || unreachable!());
        assert!(!queue.drain(
            || STAT_RESP_READY,
            || true,
            || panic!("read after core fault"),
            || unreachable!()
        ));
        assert_eq!(queue.count, 1);
        queue.reset(false);
        assert!(!queue.drain(
            || panic!("inactive queue sampled"),
            || false,
            || unreachable!(),
            || unreachable!()
        ));
        queue.reset(true);
        assert_eq!(queue.pop(&mut []), Ok(None));
        queue.push(0xa1000002, || panic!("RX read for failed IBI"));
        assert_eq!(queue.pop(&mut []), Err(I3cHciError::Transfer(10)));
    }

    #[test]
    fn target_irq_storage_has_single_owner_and_releases_cleanly() {
        let queue = PioTargetIrqQueue::<4, 8>::new();
        assert!(queue.claim());
        assert!(!queue.claim());
        queue.with_state(|state| state.push(0x048e0000, || unreachable!()));
        queue.release();
        assert!(queue.claim());
        assert_eq!(queue.pop(&mut []), Ok(None));
        queue.release();
        assert!(!PioTargetIrqQueue::<0, 8>::new().claim());
        assert!(!PioTargetIrqQueue::<4, 0>::new().claim());
    }
}
