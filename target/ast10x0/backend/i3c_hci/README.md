# I3C HCI Pigweed completion

`PwKernelCompletion<K>` connects the kernel-independent
`CompletionWait` contract to the repository-pinned `pw_kernel` (Maize).
The peripheral driver still has no kernel dependency. This adapter is for
privileged kernel threads; a userspace driver needs a separate syscall/object
adapter.

Use one static instance per bus and one serialized thread-side owner per
session. The event retains a notification arriving before the wait. Absolute
microsecond deadlines are converted to kernel ticks with upward rounding;
notifications do not restart the deadline. Cancellation is sticky, wakes the
owner, and survives `prepare()`. A cancelled instance cannot be reset/reused.
Only the serialized owner calls `prepare()`/`wait_until()`; an ISR or another
thread may call `notify()`/`cancel()`. A second thread calling `prepare()` could
clear a wake intended for the first, so sharing one waiter across owners is not
supported.

## Integration

1. With the bus NVIC source masked, register `core.isr_ctx()` with
   `.with_completion_waiter(&WAITER)`.
2. Attach transport storage. PIO targets also need the existing static IRQ RX
   queue so the ISR drains hardware responses while the thread sleeps.
3. Create `InterruptCompletion::new(bus, &WAITER, timeout_us, recheck_us)`,
   then select `CompletionMode::Interrupt` through the generic controller or
   target API.
4. Install Pigweed-generated kernel IRQ wrappers and unmask the bus. The wrapper
   supplies `InterruptGuard`; its handler calls
   `dispatch_i3c_hci_irq(bus)`. Do not use bare-metal vector stubs here.
5. To stop from another thread, request cancellation and let the owner mask
   its source, stop its session, and unregister the ISR before exiting. Then
   join that owner. Do not forcibly terminate a thread that still owns live DMA.
   Keep waiter storage alive through any already-dispatched callback. A failed
   DMA stop keeps the existing SRAM reservation.

The dispatcher notifies after leaving the driver critical section. The adapter
uses the pinned EventSignaler's ISR-safe `signal_and_wake()`; it does not
acknowledge hardware or consume descriptors. Those operations, IBI handling and
the MCTP diagnostic ENEC bypass remain with their existing owners.

`poll_event()` stays nonblocking. `wait_event()`, transfers, CCCs and
discovery use the selected completion policy. Periodic rechecks remain necessary
for DMA visibility and recovery phases without a guaranteed further interrupt.
Startup and shutdown still use bounded polling.

The [kernel IRQ loopback](../../tests/peripherals/i3c_hci/kernel/loopback/irq/README.md)
is a complete SRAM-loadable image exercising this adapter. Existing standalone
tests do not acquire a Pigweed dependency.
