// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
//! Kernel-independent scheduling policy. No MMIO or FIFO ownership.
//! Polling budgets count unsuccessful probes; interrupt waits use a monotonic
//! deadline and an integration-owned notification primitive.

use super::error::{I3cHciError, Result as HciResult};

/// Result of waiting on an integration-owned notification.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WaitOutcome {
    Notified,
    TimedOut,
    Cancelled,
}

/// One serialized bus owner waits here; its ISR only calls notify().
///
/// Implement this using the eventual runtime's event and monotonic clock.
/// prepare() clears stale notifications BEFORE the driver rechecks hardware.
/// A notification arriving after prepare(), including before wait_until(), MUST
/// remain pending and make wait_until() return immediately. Cancellation must be
/// sticky across prepare() and must wake a blocked waiter. Spurious wakes are OK.
///
/// notify() must be bounded, nonblocking and ISR-safe. It must not access this
/// driver, invoke application callbacks or take a lock held by the waiting task.
/// The dispatcher invokes it after leaving its register/queue critical section.
/// now_us() must be monotonic (no wrap during a session); wait_until() must return
/// by that absolute deadline even if no IRQ arrives. Static storage is required
/// because an ISR can have captured the reference just before unregistration.
pub trait CompletionWait: Sync {
    fn now_us(&self) -> u64;
    fn prepare(&self);
    fn wait_until(&self, deadline_us: u64) -> WaitOutcome;
    fn notify(&self);
}

/// Whether hardware can finish this phase without generating another IRQ.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WaitReason {
    Interrupt,
    /// DMA writeback, engine idle, queue reset/resume or partial event assembly.
    Recheck,
}

/// Bound to one registered ISR generation, not just a reusable bus number.
#[derive(Clone, Copy)]
pub struct InterruptCompletion {
    bus: usize,
    generation: u32,
    waiter: &'static dyn CompletionWait,
    timeout_us: u32,
    recheck_us: u32,
}

impl InterruptCompletion {
    /// Register IsrCtx::with_completion_waiter(waiter) first, with the platform IRQ masked.
    /// Each bus requires its own waiter and one serialized task-side owner.
    pub fn new(
        bus: usize,
        waiter: &'static dyn CompletionWait,
        timeout_us: u32,
        recheck_us: u32,
    ) -> HciResult<Self> {
        if timeout_us == 0 || recheck_us == 0 {
            return Err(I3cHciError::InvalidArgs);
        }
        let generation =
            super::irq::completion_generation(bus, waiter).ok_or(I3cHciError::InvalidArgs)?;
        Ok(Self {
            bus,
            generation,
            waiter,
            timeout_us,
            recheck_us,
        })
    }

    fn active(self) -> bool {
        super::irq::completion_generation(self.bus, self.waiter) == Some(self.generation)
    }
}

/// Transport-independent completion policy. Existing callers retain polling.
#[derive(Clone, Copy, Default)]
pub enum CompletionMode {
    #[default]
    Polling,
    Interrupt(InterruptCompletion),
}

impl CompletionMode {
    pub const fn is_polling(self) -> bool {
        matches!(self, Self::Polling)
    }

    pub(crate) fn check_active(self) -> HciResult<()> {
        match self {
            Self::Interrupt(wait) if !wait.active() => Err(I3cHciError::Cancelled),
            _ => Ok(()),
        }
    }

    pub(crate) fn validate_bus(self, bus: usize) -> HciResult<()> {
        match self {
            Self::Polling => Ok(()),
            Self::Interrupt(wait) if wait.bus == bus && wait.active() => Ok(()),
            _ => Err(I3cHciError::InvalidArgs),
        }
    }

    pub(crate) fn run<O: Operation>(
        self,
        operation: O,
        budget: u32,
        timeout: O::Error,
        cancelled: O::Error,
    ) -> core::result::Result<O::Output, O::Error> {
        match self {
            Self::Polling => Polling { budget }.run(operation, timeout),
            Self::Interrupt(wait) => run_interrupt(
                operation,
                wait.waiter,
                wait.timeout_us,
                wait.recheck_us,
                || wait.active(),
                timeout,
                cancelled,
            ),
        }
    }

    pub(crate) fn drive<T, E>(
        self,
        budget: u32,
        reason: WaitReason,
        step: impl FnMut() -> core::result::Result<Progress<T>, E>,
        timeout: E,
        cancelled: E,
    ) -> core::result::Result<T, E> {
        self.run(StepOperation { step, reason }, budget, timeout, cancelled)
    }

    /// Wait for an HCI event while retaining each caller's polling budget and
    /// probe/yield behavior. Partial FIFO/ring assembly may need a timed recheck
    /// even when no new interrupt will arrive.
    pub(crate) fn wait_event<T>(
        self,
        budget: u32,
        step: impl FnMut() -> HciResult<Option<T>>,
    ) -> HciResult<T> {
        self.poll(
            budget,
            WaitReason::Recheck,
            step,
            I3cHciError::Timeout,
            I3cHciError::Cancelled,
        )
    }

    pub(crate) fn poll<T, E>(
        self,
        budget: u32,
        reason: WaitReason,
        mut step: impl FnMut() -> core::result::Result<Option<T>, E>,
        timeout: E,
        cancelled: E,
    ) -> core::result::Result<T, E> {
        self.drive(
            budget,
            reason,
            || {
                step().map(|value| match value {
                    Some(value) => Progress::Complete(value),
                    None => Progress::Pending,
                })
            },
            timeout,
            cancelled,
        )
    }
}

struct StepOperation<F> {
    step: F,
    reason: WaitReason,
}
impl<T, E, F: FnMut() -> core::result::Result<Progress<T>, E>> Operation for StepOperation<F> {
    type Output = T;
    type Error = E;
    fn advance(&mut self) -> core::result::Result<Progress<T>, E> {
        (self.step)()
    }
    fn prepare_wait(&mut self) -> WaitReason {
        self.reason
    }
}

/// Arm the notification before probing, arm hardware before probing again.
/// Neither IRQ bits nor wake counts imply completion: only advance() does.
fn run_interrupt<O: Operation>(
    mut operation: O,
    waiter: &dyn CompletionWait,
    timeout_us: u32,
    recheck_us: u32,
    active: impl Fn() -> bool,
    timeout: O::Error,
    cancelled: O::Error,
) -> core::result::Result<O::Output, O::Error> {
    let deadline = waiter.now_us().saturating_add(u64::from(timeout_us));
    loop {
        if !active() {
            return Err(cancelled);
        }
        waiter.prepare();
        let progress = operation.advance()?;
        let reason = match progress {
            Progress::Complete(value) => return Ok(value),
            Progress::Advanced => {
                if waiter.now_us() >= deadline {
                    return Err(timeout);
                }
                continue;
            }
            Progress::Pending => operation.prepare_wait(),
        };
        if !active() {
            return Err(cancelled);
        }
        // Enabling a level source can immediately dispatch an IRQ. Recheck
        // queued data as well, since it needs no second hardware interrupt.
        match operation.advance()? {
            Progress::Complete(value) => return Ok(value),
            Progress::Advanced => {
                if waiter.now_us() >= deadline {
                    return Err(timeout);
                }
                continue;
            }
            Progress::Pending => {}
        }
        if !active() {
            return Err(cancelled);
        }
        let now = waiter.now_us();
        if now >= deadline {
            return Err(timeout);
        }
        let until = match reason {
            WaitReason::Interrupt => deadline,
            WaitReason::Recheck => deadline.min(now.saturating_add(u64::from(recheck_us))),
        };
        if waiter.wait_until(until) == WaitOutcome::Cancelled {
            return Err(cancelled);
        }
        // Both IRQ and timer wakes recheck the same hardware state machine.
    }
}

/// An in-flight operation owns its engine and buffers until the adapter returns.
/// Kernel wakeups can drive advance without giving FIFO/ring ownership to ISRs.
/// A task wait must arm/register its wakeup before rechecking advance, then
/// block only while still pending. Some DMA phases (idle/writeback) need a
/// bounded recheck without a new IRQ. Complete is terminal; do not advance again.
pub(crate) trait Operation {
    type Output;
    type Error;
    fn advance(&mut self) -> Result<Progress<Self::Output>, Self::Error>;
    /// Called only by an interrupt adapter after advance() reports Pending.
    /// Rearm the phase's sources without consuming data or acknowledging faults.
    /// Default to a timed recheck for phases that have no guaranteed IRQ.
    fn prepare_wait(&mut self) -> WaitReason {
        WaitReason::Recheck
    }
    /// Bare-metal polling only. IRQ/task adapters choose their own wait mechanism.
    fn on_poll_pending(&mut self) {}
}
pub(crate) struct Polling {
    pub budget: u32,
}
impl Polling {
    pub fn run<O: Operation>(
        &self,
        mut operation: O,
        timeout: O::Error,
    ) -> Result<O::Output, O::Error> {
        drive(
            self.budget,
            || {
                let progress = operation.advance()?;
                if matches!(&progress, Progress::Pending) {
                    operation.on_poll_pending();
                }
                Ok(progress)
            },
            timeout,
        )
    }
}

pub(crate) enum Progress<T> {
    Pending,
    Advanced,
    Complete(T),
}

pub(crate) fn drive<T, E>(
    attempts: u32,
    mut step: impl FnMut() -> Result<Progress<T>, E>,
    timeout: E,
) -> Result<T, E> {
    let budget = attempts.max(1);
    let mut remaining = budget;
    loop {
        match step()? {
            Progress::Complete(value) => return Ok(value),
            Progress::Advanced => remaining = budget,
            Progress::Pending => {
                remaining -= 1;
                if remaining == 0 {
                    return Err(timeout);
                }
                core::hint::spin_loop();
            }
        }
    }
}

pub(crate) fn poll<T, E>(
    attempts: u32,
    mut step: impl FnMut() -> Result<Option<T>, E>,
    timeout: E,
) -> Result<T, E> {
    drive(
        attempts,
        || {
            step().map(|result| match result {
                Some(value) => Progress::Complete(value),
                None => Progress::Pending,
            })
        },
        timeout,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn progress_resets_only_the_wait_budget() {
        let mut calls = 0;
        let result = drive(
            2,
            || {
                calls += 1;
                Ok::<_, ()>(match calls {
                    1 | 3 => Progress::Pending,
                    2 => Progress::Advanced,
                    _ => Progress::Complete(7),
                })
            },
            (),
        );
        assert_eq!(result, Ok(7));
        assert_eq!(calls, 4);
    }
    #[test]
    fn pending_is_bounded_and_step_errors_propagate() {
        let mut calls = 0;
        assert_eq!(
            poll::<(), _>(
                3,
                || {
                    calls += 1;
                    Ok(None)
                },
                "timeout"
            ),
            Err("timeout")
        );
        assert_eq!(calls, 3);
        assert_eq!(
            poll::<(), _>(3, || Err("hardware"), "timeout"),
            Err("hardware")
        );
    }
}

#[cfg(test)]
mod operation_tests {
    use super::*;
    use core::cell::Cell;
    struct Pending<'a>(&'a Cell<bool>);
    impl Operation for Pending<'_> {
        type Output = ();
        type Error = ();
        fn advance(&mut self) -> Result<Progress<()>, ()> {
            Ok(Progress::Pending)
        }
    }
    impl Drop for Pending<'_> {
        fn drop(&mut self) {
            self.0.set(true);
        }
    }
    #[test]
    fn polling_timeout_releases_the_operation_guard() {
        let cancelled = Cell::new(false);
        assert_eq!(Polling { budget: 1 }.run(Pending(&cancelled), ()), Err(()));
        assert!(cancelled.get());
    }
}

#[cfg(test)]
mod scheduling_tests {
    use super::*;
    struct Steps {
        probes: usize,
        yields: usize,
    }
    impl Operation for Steps {
        type Output = usize;
        type Error = ();
        fn advance(&mut self) -> Result<Progress<usize>, ()> {
            self.probes += 1;
            Ok(match self.probes {
                1 => Progress::Pending,
                2 => Progress::Advanced,
                _ => Progress::Complete(self.yields),
            })
        }
        fn on_poll_pending(&mut self) {
            self.yields += 1;
        }
    }
    #[test]
    fn polling_yields_only_on_pending_and_progress_can_run_without_yield() {
        assert_eq!(
            Polling { budget: 2 }.run(
                Steps {
                    probes: 0,
                    yields: 0
                },
                ()
            ),
            Ok(1)
        );
        let mut task = Steps {
            probes: 0,
            yields: 0,
        };
        assert!(matches!(task.advance(), Ok(Progress::Pending)));
        assert!(matches!(task.advance(), Ok(Progress::Advanced)));
        assert!(matches!(task.advance(), Ok(Progress::Complete(0))));
    }
}

#[cfg(test)]
mod interrupt_tests {
    use super::*;
    use core::cell::Cell;
    use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

    struct Waiter {
        clock: AtomicU32,
        notified: AtomicBool,
        cancel: AtomicBool,
        waits: AtomicU32,
        last_deadline: AtomicU32,
    }
    impl Waiter {
        fn new() -> Self {
            Self {
                clock: AtomicU32::new(0),
                notified: AtomicBool::new(false),
                cancel: AtomicBool::new(false),
                waits: AtomicU32::new(0),
                last_deadline: AtomicU32::new(0),
            }
        }
    }
    impl CompletionWait for Waiter {
        fn now_us(&self) -> u64 {
            u64::from(self.clock.load(Ordering::SeqCst))
        }
        fn prepare(&self) {
            self.notified.store(false, Ordering::SeqCst);
        }
        fn notify(&self) {
            self.notified.store(true, Ordering::SeqCst);
        }
        fn wait_until(&self, deadline: u64) -> WaitOutcome {
            self.waits.fetch_add(1, Ordering::SeqCst);
            self.last_deadline.store(deadline as u32, Ordering::SeqCst);
            if self.cancel.load(Ordering::SeqCst) {
                return WaitOutcome::Cancelled;
            }
            if self.notified.swap(false, Ordering::SeqCst) {
                return WaitOutcome::Notified;
            }
            self.clock.store(deadline as u32, Ordering::SeqCst);
            WaitOutcome::TimedOut
        }
    }

    #[test]
    fn notification_between_probe_and_wait_is_not_lost() {
        let waiter = Waiter::new();
        let mut probes = 0;
        let op = StepOperation {
            reason: WaitReason::Interrupt,
            step: || {
                probes += 1;
                if probes == 2 {
                    waiter.notify();
                }
                Ok::<_, &str>(if probes == 3 {
                    Progress::Complete(17)
                } else {
                    Progress::Pending
                })
            },
        };
        assert_eq!(
            run_interrupt(op, &waiter, 100, 5, || true, "timeout", "cancelled"),
            Ok(17)
        );
        assert_eq!(waiter.waits.load(Ordering::SeqCst), 1);
        assert_eq!(waiter.now_us(), 0);
    }

    #[test]
    fn queued_completion_on_recheck_does_not_sleep() {
        let waiter = Waiter::new();
        let mut probes = 0;
        let op = StepOperation {
            reason: WaitReason::Interrupt,
            step: || {
                probes += 1;
                Ok::<_, ()>(if probes == 2 {
                    Progress::Complete(9)
                } else {
                    Progress::Pending
                })
            },
        };
        assert_eq!(run_interrupt(op, &waiter, 100, 5, || true, (), ()), Ok(9));
        assert_eq!(waiter.waits.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn writeback_is_rechecked_without_another_interrupt() {
        let waiter = Waiter::new();
        let op = StepOperation {
            reason: WaitReason::Recheck,
            step: || {
                Ok::<_, ()>(if waiter.now_us() >= 7 {
                    Progress::Complete(23)
                } else {
                    Progress::Pending
                })
            },
        };
        assert_eq!(run_interrupt(op, &waiter, 100, 7, || true, (), ()), Ok(23));
        assert_eq!(waiter.last_deadline.load(Ordering::SeqCst), 7);
    }

    #[test]
    fn timed_rechecks_stop_at_deadline_and_drop_pending_operation() {
        let waiter = Waiter::new();
        let dropped = Cell::new(false);
        struct Pending<'a>(&'a Cell<bool>);
        impl Operation for Pending<'_> {
            type Output = ();
            type Error = &'static str;
            fn advance(&mut self) -> core::result::Result<Progress<()>, &'static str> {
                Ok(Progress::Pending)
            }
        }
        impl Drop for Pending<'_> {
            fn drop(&mut self) {
                self.0.set(true);
            }
        }
        assert_eq!(
            run_interrupt(
                Pending(&dropped),
                &waiter,
                10,
                7,
                || true,
                "timeout",
                "cancelled"
            ),
            Err("timeout")
        );
        assert_eq!(waiter.now_us(), 10);
        assert_eq!(waiter.waits.load(Ordering::SeqCst), 2);
        assert!(dropped.get());
        dropped.set(false);
        waiter.cancel.store(true, Ordering::SeqCst);
        assert_eq!(
            run_interrupt(
                Pending(&dropped),
                &waiter,
                10,
                7,
                || true,
                "timeout",
                "cancelled"
            ),
            Err("cancelled")
        );
        assert!(dropped.get());
    }

    #[test]
    fn registration_removed_during_probe_cancels_before_wait() {
        let waiter = Waiter::new();
        let active = Cell::new(true);
        let op = StepOperation {
            reason: WaitReason::Interrupt,
            step: || {
                active.set(false);
                Ok::<Progress<()>, &str>(Progress::Pending)
            },
        };
        assert_eq!(
            run_interrupt(op, &waiter, 100, 5, || active.get(), "timeout", "cancelled"),
            Err("cancelled")
        );
        assert_eq!(waiter.waits.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn spurious_wake_does_not_complete_an_operation_or_extend_deadline() {
        let waiter = Waiter::new();
        let op = StepOperation {
            reason: WaitReason::Interrupt,
            step: || {
                waiter.clock.fetch_add(1, Ordering::SeqCst);
                waiter.notify();
                Ok::<Progress<()>, &str>(Progress::Pending)
            },
        };
        assert_eq!(
            run_interrupt(op, &waiter, 8, 2, || true, "timeout", "cancelled"),
            Err("timeout")
        );
        assert_eq!(waiter.now_us(), 8);
    }
}
