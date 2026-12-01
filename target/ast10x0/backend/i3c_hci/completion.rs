// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

//! Pigweed kernel-thread completion for the kernel-independent I3C HCI driver.
//! One static instance per registered bus and one serialized task-side owner.
//! This is a kernel-space adapter; it must not be called through userspace
//! syscalls or from a raw ISR that lacks Pigweed's InterruptGuard wrapper.

use ast10x0_i3c_hci::{CompletionWait, WaitOutcome};
use core::sync::atomic::{AtomicBool, Ordering};
use kernel::sync::event::{Event, EventConfig};
use kernel::{Instant, Kernel};
use pw_time_core::Clock;

/// Static event storage, with cancellation sticky for the entire registration.
///
/// Construct in static storage before attaching it with
/// IsrCtx::with_completion_waiter. Enable the NVIC only after registration and
/// transport attachment. Mask the source before stopping the session, then
/// unregister; keep this storage alive through any already-dispatched callback.
/// prepare/wait_until belong to that one owner; only notify/cancel may run
/// concurrently. Cancellation is terminal: use a new instance after cancellation.
pub struct PwKernelCompletion<K: Kernel> {
    kernel: K,
    event: Event<K>,
    cancelled: AtomicBool,
}

impl<K: Kernel> PwKernelCompletion<K> {
    pub const fn new(kernel: K) -> Self {
        Self {
            kernel,
            event: Event::new(kernel, EventConfig::AutoReset),
            cancelled: AtomicBool::new(false),
        }
    }

    /// Cancel task waits and wake an already blocked owner. ISR-safe.
    /// This does not stop DMA or cancel hardware TX; the owner must shut down
    /// its session before releasing buffers, just as for a polling timeout.
    pub fn cancel(&self) {
        self.cancelled.store(true, Ordering::Release);
        self.notify();
    }

    pub fn is_cancelled(&self) -> bool {
        self.cancelled.load(Ordering::Acquire)
    }
}

impl<K: Kernel> CompletionWait for PwKernelCompletion<K> {
    fn now_us(&self) -> u64 {
        ticks_to_us(self.kernel.now().ticks(), K::Clock::TICKS_PER_SEC).unwrap_or(u64::MAX)
    }

    fn prepare(&self) {
        // Driver arms before rechecking hardware/queued responses. Never clear
        // the separate cancellation state: cancel racing with unsignal must
        // still wake the following wait.
        self.event.get_signaler().unsignal();
        if self.is_cancelled() {
            self.notify();
        }
    }

    fn wait_until(&self, deadline_us: u64) -> WaitOutcome {
        if self.is_cancelled() {
            return WaitOutcome::Cancelled;
        }
        let Some(ticks) = us_to_ticks_ceil(deadline_us, K::Clock::TICKS_PER_SEC) else {
            self.cancel();
            return WaitOutcome::Cancelled;
        };
        // Absolute conversion preserves the driver's deadline across spurious
        // wakes. Round up to avoid an early timeout at sub-microsecond edges.
        let result = self.event.wait_until(Instant::from_ticks(ticks));
        if self.is_cancelled() {
            return WaitOutcome::Cancelled;
        }
        match result {
            Ok(()) => WaitOutcome::Notified,
            Err(pw_status::Error::DeadlineExceeded) => WaitOutcome::TimedOut,
            // Includes kernel thread termination. Do not turn interruption or
            // an unexpected wait failure into a successful hardware completion.
            Err(_) => {
                self.cancel();
                WaitOutcome::Cancelled
            }
        }
    }

    fn notify(&self) {
        // Pinned pw_kernel consumes the signaler before waking/rescheduling.
        // Event is static, and get_signaler does not allocate. The driver's
        // dispatcher invokes this outside its register/queue critical section.
        self.event.get_signaler().signal_and_wake();
    }
}

fn ticks_to_us(ticks: u64, hz: u64) -> Option<u64> {
    let micros = u128::from(ticks)
        .checked_mul(1_000_000)?
        .checked_div(u128::from(hz))?;
    u64::try_from(micros).ok()
}

fn us_to_ticks_ceil(micros: u64, hz: u64) -> Option<u64> {
    if hz == 0 {
        return None;
    }
    let ticks = u128::from(micros)
        .checked_mul(u128::from(hz))?
        .checked_add(999_999)?
        .checked_div(1_000_000)?;
    u64::try_from(ticks).ok()
}
