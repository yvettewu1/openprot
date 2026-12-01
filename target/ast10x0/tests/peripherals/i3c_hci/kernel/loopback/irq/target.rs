// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]
#![no_main]

use arch_arm_cortex_m::Arch;
use ast10x0_i3c_hci::{
    CommandDescriptor, CompletionWait, I3cController, I3cHciError, I3cTarget, IoMode, TargetEvent,
    WaitOutcome,
    config::{CONTROLLER_BUS, TARGET_BUS},
};
use ast10x0_i3c_hci_kernel::PwKernelCompletion;
use bare_metal::i3c_loopback::{self, Core, IrqCompletion};
// Link the flag-selected UART backend used by Pigweed's extern console hook.
use console_backend as _;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use entry as _;
use exit_status::ExitStatus;
use kernel::scheduler::{
    JoinResult, Priority, Stack, StackStorage, StackStorageExt, Thread, ThreadHandle,
};
use kernel::sync::event::{Event, EventConfig};
use kernel::{Arch as _, Duration, Instant, Kernel};
use target_common::{TargetInterface, declare_target};

type Result<T> = core::result::Result<T, &'static str>;
static CONTROLLER_WAIT: PwKernelCompletion<Arch> = PwKernelCompletion::new(Arch);
static TARGET_WAIT: PwKernelCompletion<Arch> = PwKernelCompletion::new(Arch);
static PROBE_WAIT: PwKernelCompletion<Arch> = PwKernelCompletion::new(Arch);
static CANCEL_WAIT: PwKernelCompletion<Arch> = PwKernelCompletion::new(Arch);
static WORK: Event<Arch> = Event::new(Arch, EventConfig::AutoReset);
static ACTION: AtomicU32 = AtomicU32::new(0);
static WORKER_RAN: AtomicBool = AtomicBool::new(false);
static WORKER_FAILED: AtomicBool = AtomicBool::new(false);
static WORKER_STOP: AtomicBool = AtomicBool::new(false);
static PROBE_IRQ: AtomicBool = AtomicBool::new(false);
static PROBE_COUNT: AtomicU32 = AtomicU32::new(0);
static CONTROLLER_IRQS: AtomicU32 = AtomicU32::new(0);
static TARGET_IRQS: AtomicU32 = AtomicU32::new(0);

const HARDWARE_TIMEOUT_US: u32 = 500_000;

static mut WORKER_THREAD: Thread<Arch> = Thread::new("irq-probe", Priority::Level10, Stack::new());
static mut WORKER_STACK: StackStorage<4096> = StackStorage::ZEROED;

pub struct Target;
impl TargetInterface for Target {
    const NAME: &'static str = "AST1040 I3C HCI kernel IRQ loopback";

    fn main() -> ! {
        bare_metal::info!("KERNEL IRQ: SRAM .bin; CPU/SysTick=400000000Hz tick=1000Hz");
        // SAFETY: Target::main is entered once. These statics are exclusively
        // transferred to the scheduler; the worker only accesses static events.
        let worker = unsafe {
            kernel::scheduler::init_thread_in(
                Arch,
                &mut *core::ptr::addr_of_mut!(WORKER_THREAD),
                &mut *core::ptr::addr_of_mut!(WORKER_STACK),
                "irq-probe",
                Priority::Level10,
                worker_entry,
                0usize,
            )
        };
        let worker = kernel::start_thread(Arch, worker);
        let controller_io = if cfg!(feature = "controller-pio") {
            IoMode::Pio
        } else {
            IoMode::Dma
        };
        let target_io = if cfg!(feature = "target-dma") {
            IoMode::Dma
        } else {
            IoMode::Pio
        };
        let mut irq_test_started = false;
        // SAFETY: this replacement kernel image exclusively owns all HCI/SCU
        // setup. Generated wrappers below supply Pigweed InterruptGuard.
        let result = unsafe {
            i3c_loopback::run_with_completion(
                controller_io,
                target_io,
                CommandDescriptor::V1,
                IrqCompletion {
                    controller: &CONTROLLER_WAIT,
                    target: &TARGET_WAIT,
                    timeout_us: HARDWARE_TIMEOUT_US,
                    recheck_us: 1_000,
                },
                |core, peer_core, controller, target, pid| {
                    irq_test_started = true;
                    completion_contract()?;
                    hardware_rounds(core, peer_core, controller, target, pid)
                },
            )
        };
        // Hardware cleanup precedes worker cleanup. Static worker/event storage
        // stays reserved even if termination cannot be confirmed.
        let worker_stopped = stop_worker(worker);
        if irq_test_started {
            // The body only runs after board-port validation. An early config
            // error must not call bus_interrupt with an invalid configured bus.
            cortex_m::peripheral::NVIC::unpend(bare_metal::i3c_setup::bus_interrupt(
                CONTROLLER_BUS,
            ));
        }
        if let Err(error) = worker_stopped {
            // Do not hide cleanup failures behind an earlier hardware error.
            bare_metal::error!("Kernel IRQ worker cleanup failed: {}", error);
        }
        let result = result.and(worker_stopped);
        match result {
            Ok(()) => bare_metal::write_all(b"TEST_RESULT:PASS\r\n"),
            Err(error) => {
                bare_metal::error!("Kernel IRQ test failed: {}", error);
                bare_metal::write_all(b"TEST_RESULT:FAIL\r\n");
            }
        }
        // IRQ delivery is masked; failed DMA stops retain storage. Leave the kernel idle.
        loop {
            if let Ok(until) = deadline(1_000_000) {
                let _ = kernel::sleep_until(Arch, until);
            }
        }
    }
}

fn deadline(micros: u64) -> Result<Instant<<Arch as kernel::Arch>::Clock>> {
    // Call sites use bounded constants, so Duration construction cannot overflow.
    if micros > 1_000_000 {
        return Err("test deadline exceeds one second");
    }
    Arch.now()
        .checked_add_duration(Duration::from_micros(micros))
        .ok_or("kernel clock overflow")
}

/// Join owns the static Thread until the kernel returns it; never discard a
/// live handle on the first timeout. Forced termination is a cleanup failure,
/// even when the second join succeeds.
fn stop_worker(worker: ThreadHandle<Arch>) -> Result<()> {
    PROBE_IRQ.store(false, Ordering::Release);
    WORKER_STOP.store(true, Ordering::Release);
    WORK.get_signaler().signal_and_wake();

    // Saturate only on clock exhaustion: an expired MAX deadline cannot
    // justify an unbounded join. The handle still follows the failure path.
    let until = deadline(1_000_000).unwrap_or(Instant::MAX);
    match worker.join_until(Arch, until) {
        JoinResult::Joined(thread, status) => {
            // ForeignBox must be consumed; its static allocation is not freed.
            let _ = thread.consume();
            if status != ExitStatus::Success(0) || WORKER_FAILED.load(Ordering::Acquire) {
                bare_metal::error!("Probe worker exit: {:?}", status);
                return Err("probe worker exited abnormally");
            }
            Ok(())
        }
        JoinResult::Err { error, mut thread } => {
            bare_metal::error!(
                "Probe worker join failed: {:?}; requesting termination",
                error
            );
            // This worker owns only static events/atomics, never an HCI session
            // or DMA buffer. Cancellation interrupts its Event::wait().
            if let Err(error) = thread.terminate(Arch, ExitStatus::TerminatedByKernel) {
                // It may have exited between join and termination. Still join
                // again so neither that race nor an error skips reclamation.
                bare_metal::error!("Probe worker termination request failed: {:?}", error);
            }
            let until = deadline(1_000_000).unwrap_or(Instant::MAX);
            match thread.join_until(Arch, until) {
                JoinResult::Joined(thread, _) => {
                    let _ = thread.consume();
                    Err("probe worker required forced termination")
                }
                JoinResult::Err { error, .. } => {
                    bare_metal::error!("Probe worker termination join failed: {:?}", error);
                    // The scheduler still owns the thread. Static stack/events
                    // are never reclaimed or reused, and bus IRQs remain masked.
                    Err("probe worker termination unconfirmed; storage retained")
                }
            }
        }
    }
}

fn worker_entry(_kernel: Arch, _arg: usize) {
    loop {
        if WORK.wait().is_err() {
            if !WORKER_STOP.load(Ordering::Acquire) {
                WORKER_FAILED.store(true, Ordering::Release);
            }
            return;
        }
        // Stop is separate from ACTION so it cannot be consumed/replaced by a
        // wake or action already in flight during an error-path teardown.
        if WORKER_STOP.load(Ordering::Acquire) {
            return;
        }
        match ACTION.swap(0, Ordering::AcqRel) {
            1 => {
                // Lower-priority worker cannot run until the test owner blocks.
                // Publish the probe and pend its IRQ atomically with respect
                // to IRQ dispatch. A coincident HCI IRQ must not wake the owner
                // before this worker has actually pended the synthetic IRQ.
                cortex_m::interrupt::free(|_| {
                    WORKER_RAN.store(true, Ordering::Release);
                    <Arch as kernel::Arch>::InterruptController::trigger_interrupt(
                        96u32.saturating_add(u32::from(CONTROLLER_BUS)),
                    );
                });
            }
            2 => CANCEL_WAIT.cancel(),
            _ => {
                WORKER_FAILED.store(true, Ordering::Release);
                return;
            }
        }
    }
}

fn completion_contract() -> Result<()> {
    // Queue a notification before wait: it must not be lost.
    PROBE_WAIT.prepare();
    PROBE_WAIT.notify();
    let until = PROBE_WAIT.now_us().saturating_add(100_000);
    if PROBE_WAIT.wait_until(until) != WaitOutcome::Notified {
        return Err("notification before wait was lost");
    }

    // A real NVIC IRQ wakes a blocked kernel thread, not a WFI polling loop.
    PROBE_WAIT.prepare();
    PROBE_IRQ.store(true, Ordering::Release);
    ACTION.store(1, Ordering::Release);
    WORK.get_signaler().signal_and_wake();
    let outcome = PROBE_WAIT.wait_until(PROBE_WAIT.now_us().saturating_add(100_000));
    PROBE_IRQ.store(false, Ordering::Release);
    if outcome != WaitOutcome::Notified
        || !WORKER_RAN.load(Ordering::Acquire)
        || PROBE_COUNT.load(Ordering::Acquire) != 1
    {
        return Err("blocked kernel thread was not woken by the NVIC IRQ");
    }

    PROBE_WAIT.prepare();
    let until = PROBE_WAIT.now_us().saturating_add(5_000);
    if PROBE_WAIT.wait_until(until) != WaitOutcome::TimedOut || PROBE_WAIT.now_us() < until {
        return Err("kernel event deadline did not expire correctly");
    }

    CANCEL_WAIT.prepare();
    ACTION.store(2, Ordering::Release);
    WORK.get_signaler().signal_and_wake();
    if CANCEL_WAIT.wait_until(CANCEL_WAIT.now_us().saturating_add(100_000))
        != WaitOutcome::Cancelled
    {
        return Err("cancellation did not wake the blocked owner");
    }
    CANCEL_WAIT.prepare();
    if CANCEL_WAIT.wait_until(CANCEL_WAIT.now_us().saturating_add(100_000))
        != WaitOutcome::Cancelled
    {
        return Err("prepare cleared sticky cancellation");
    }
    bare_metal::info!(
        "Kernel completion PASS: retained wake, blocked IRQ wake, deadline, cancellation"
    );
    Ok(())
}

fn target_event(target: &mut dyn I3cTarget, data: &mut [u8]) -> Result<TargetEvent> {
    for _ in 0..16 {
        match target.wait_event(data).map_err(|e| {
            bare_metal::error!("Target IRQ event: {:?}", e);
            "target IRQ wait failed"
        })? {
            TargetEvent::CccReceived { .. } | TargetEvent::Other => {}
            event => return Ok(event),
        }
    }
    Err("too many unrelated target events")
}

fn hardware_rounds(
    core: &Core,
    peer_core: &Core,
    controller: &mut dyn I3cController,
    target: &mut dyn I3cTarget,
    pid: u64,
) -> Result<()> {
    const IBI: [u8; 2] = [0xae, 0x2b];
    let mut rx = [0u8; 128];
    let mut ibi = [0u8; 8];
    let device = i3c_loopback::discover_and_enable_ibi(
        core, peer_core, controller, target, pid, &mut rx, 1_000_000,
    )?;
    // Idle IBI wait must time out without damaging the next transaction.
    if !matches!(controller.wait_event(&mut ibi), Err(I3cHciError::Timeout)) {
        return Err("idle controller IBI wait did not time out");
    }
    bare_metal::info!("Idle IBI timeout PASS");

    // Discovery/probe IRQs alone must not satisfy the traffic IRQ check.
    let controller_irqs_before = CONTROLLER_IRQS.load(Ordering::Acquire);
    let target_irqs_before = TARGET_IRQS.load(Ordering::Acquire);
    let mut pattern = [0u8; 64];
    let mut readback = [0u8; 64];
    for len in [1usize, 3, 8, 31, 64] {
        for (index, byte) in pattern.iter_mut().take(len).enumerate() {
            *byte = u8::try_from(index)
                .map_err(|_| "pattern offset overflow")?
                .wrapping_add(0x31);
        }
        let data = pattern.get(..len).ok_or("pattern length invalid")?;
        controller.write(device, data).map_err(|e| {
            bare_metal::error!("Controller write: {:?}", e);
            "controller IRQ write failed"
        })?;
        if target_event(target, &mut rx)? != (TargetEvent::WriteReceived { len })
            || rx.get(..len) != Some(data)
        {
            return Err("target IRQ write payload mismatch");
        }

        // Retain the working loopback order: IBI -> completion -> queue read.
        target.queue_ibi(&IBI).map_err(|_| "IBI queue failed")?;
        target.start_ibi().map_err(|_| "IBI start failed")?;
        let event = controller
            .wait_event(&mut ibi)
            .map_err(|_| "controller IRQ IBI failed")?;
        i3c_loopback::check_ibi(event, &ibi, device, &IBI)?;

        if target_event(target, &mut rx)? != TargetEvent::IbiComplete {
            return Err("target IRQ IBI did not complete");
        }

        target
            .queue_read(data)
            .map_err(|_| "target read queue failed")?;
        // Same proven target-prefetch delay as the DMA loopback.
        bare_metal::i3c_setup::spin_sleep(0x10_0000);
        let output = readback.get_mut(..len).ok_or("read length invalid")?;
        let actual = controller.read(device, output).map_err(|e| {
            bare_metal::error!("Controller read: {:?}", e);
            "controller IRQ read failed"
        })?;
        if actual != len || output != data {
            return Err("controller IRQ read payload mismatch");
        }
        if target_event(target, &mut rx)? != (TargetEvent::ReadComplete { remaining: 0 }) {
            return Err("target IRQ read did not complete");
        }
        bare_metal::info!("IRQ LOOPBACK PASS: len={} write -> IBI ae 2b -> read", len);
    }

    let controller_irqs = CONTROLLER_IRQS
        .load(Ordering::Acquire)
        .wrapping_sub(controller_irqs_before);
    let target_irqs = TARGET_IRQS
        .load(Ordering::Acquire)
        .wrapping_sub(target_irqs_before);
    if controller_irqs == 0 || target_irqs == 0 {
        return Err("hardware transfers completed without IRQ delivery on both ports");
    }
    bare_metal::info!(
        "Hardware IRQs: controller={} target={}",
        controller_irqs,
        target_irqs
    );
    Ok(())
}

fn dispatch(bus: u8) {
    // The probe shares an HCI vector. Always service a simultaneous hardware
    // source before waking the probe, or a level IRQ can retrigger indefinitely.
    ast10x0_i3c_hci::dispatch_i3c_hci_irq(usize::from(bus));
    if bus == CONTROLLER_BUS
        && WORKER_RAN.load(Ordering::Acquire)
        && PROBE_IRQ.swap(false, Ordering::AcqRel)
    {
        PROBE_COUNT.fetch_add(1, Ordering::Relaxed);
        PROBE_WAIT.notify();
        return;
    }
    if bus == CONTROLLER_BUS {
        CONTROLLER_IRQS.fetch_add(1, Ordering::Relaxed);
    } else if bus == TARGET_BUS {
        TARGET_IRQS.fetch_add(1, Ordering::Relaxed);
    }
}
macro_rules! handlers {
    ($($name:ident => $bus:literal),* $(,)?) => {$(
        fn $name<K: Kernel>(_kernel: K) { dispatch($bus); }
    )*};
}
handlers!(irq0 => 0, irq1 => 1, irq2 => 2, irq3 => 3, irq4 => 4, irq5 => 5, irq6 => 6, irq7 => 7);
codegen::declare_kernel_interrupt_handlers!();
declare_target!(Target);
