# AST1040 kernel IRQ loopback

This is a complete `pw_kernel` (Maize) image, including startup, kernel stacks,
timer, interrupt vectors, completion adapter and the I3C test. The raw
`irq.bin` can use the same CM4 HyperRAM-at-zero handoff as the existing standalone
test binaries. It is not a task binary to load into an already-running kernel.

## Wiring and board settings

Use the dedicated controller and target ports from
[config.rs](../../../../../../peripherals/i3c_hci/config.rs), normally HCI0 and HCI1.
Connect SCL to SCL and SDA to SDA with compatible levels, isolated from AST2700.
The shared board setup resets all HCI instances, so no other HCI session may
remain active.

The default is a **DMA controller and PIO target**, both using kernel completion.
The target ISR retains immediate FIFO draining. Select DMA target and/or PIO
controller with the flags below; board roles and port numbers stay unchanged.
The test uses V1 descriptors, matching AST1040.

## Building when ready

From the repository root:

```sh
bazel build //target/ast10x0/tests/peripherals/i3c_hci/kernel/loopback/irq:irq
```

The image rule selects its own AST1040 kernel platform. Outputs:

- `bazel-bin/target/ast10x0/tests/peripherals/i3c_hci/kernel/loopback/irq/irq.bin`
- `bazel-bin/target/ast10x0/tests/peripherals/i3c_hci/kernel/loopback/irq/irq.elf`

Optional flags, appended to that build command:

```sh
# DMA controller -> DMA target
--//target/ast10x0/tests/peripherals/i3c_hci/kernel/loopback/irq:target_dma=true

# PIO controller -> PIO target
--//target/ast10x0/tests/peripherals/i3c_hci/kernel/loopback/irq:controller_pio=true
```

Combining both selects PIO controller -> DMA target. Existing loopback and MCTP
images retain their defaults and standalone startup.

## Loading the raw binary

Load the complete binary at CM4 CPU HyperRAM address `0x00000000`. Use its vector
table: initial MSP is word 0, and the Thumb entry address is word 1 (`Boot`).
Do not jump directly to the Rust test function. If the existing PLDM updater
packages the payload, package this complete `irq.bin` in the same way.

The loader must finish its own DMA and hand off in privileged Thread mode, with
UART12 already configured, as required by the existing standalone tests.
Boot clears inherited NVIC/SysTick/PendSV state, sets MSP/VTOR and disables the
inherited MPU. A PAC pre-init hook applies the working G2 cache-disable settings
before cortex-m-rt initializes kernel RAM. Pigweed then installs its exception
handling, scheduler and timer.

The linker keeps vectors at zero, code/data load image below `0x60000`,
kernel data/stacks in `0x60000..0xa0000`, and existing identity-mapped DMA
HyperRAM in `0xa0000..0xc0000`. The DMA section is NOLOAD and the driver
initializes it. Link-time assertions guard overlaps. All these ranges are
within AST1040 internal HyperRAM, which must already be usable before the image
is loaded. The kernel pre-init hook changes cache policy, not HyperRAM controller
initialization. See the [CM4/SSMCU/HCI memory mapping](../../../../../../../veer/ast1040/README.md#ast1040-hyperram-address-views).

The private [kernel config](config.rs) assumes the AST1040 EVB CM4's 400 MHz CPU
clock, consistent with the
[ASPEED Zephyr configuration](https://github.com/AspeedTech-BMC/zephyr/blob/aspeed-main-v3.7.0/boards/aspeed/ast1040_evb/ast1040_evb_cm4_defconfig).
It uses a 1 kHz scheduler tick. This is separate from the I3C input-clock/SCL
calculation. If the loader changes the CPU clock, update both kernel clock
constants before using deadline results. The existing AST10x0 kernel platform's
clock configuration is not changed.

## Coverage and expected output

First, the test checks retained notification, a real software-pended NVIC IRQ
waking a blocked kernel thread, an expired deadline, and cancellation while
blocked. A lower-priority worker can run only after the owner sleeps; this
distinguishes scheduler blocking from a polling loop. The probe always services
the shared HCI vector as well; it cannot leave a hardware level interrupt
unacknowledged while testing the scheduler wake.

Then it discovers the local target, enables IBI, checks an idle IBI timeout,
and performs write -> IBI `ae 2b` -> read for lengths 1, 3, 8, 31 and 64.
The generic APIs retain the proven IBI/read ordering and target-prefetch delay.
Payloads and lengths are checked; both ports must deliver IRQs during the
write/IBI/read traffic. Discovery and scheduler-probe IRQs do not satisfy this
check. A ready fast-path operation is still allowed to finish without sleeping.

Expected markers include:

```text
Kernel completion PASS: retained wake, blocked IRQ wake, deadline, cancellation
Local target DA=09
Idle IBI timeout PASS
IRQ LOOPBACK PASS: len=... write -> IBI ae 2b -> read
Hardware IRQs: controller=... target=...
TEST_RESULT:PASS
```

### Logging and cleanup

Normal output contains startup and PHY timing, the completion-contract result,
the discovered target address, the expected idle IBI timeout result, per-length
loopback results, hardware IRQ totals and the final test result. No UART output
runs in the HCI IRQ dispatcher or completion prepare/wait/notify path.

Each port uses a static `PwKernelCompletion` directly. Shared loopback helpers
own setup/cleanup and IBI assertions; this test owns blocking waits, cancellation
checks and per-port IRQ counts. Optional driver RAM diagnostics are disabled by
default. Failures still report errors and the shared loopback helper captures
non-destructive controller/target state before shutdown.

`Idle IBI timeout PASS` confirms that the deliberately idle wait expired.
The subsequent write/IBI/read rounds verify that timeout did not damage the
transport. Timeout budgets, IRQ service/acknowledgement, transfer ordering,
payload checks and the MCTP response bypass are unchanged.

PASS requires masked bus IRQs, successful transport shutdown, unregistered
callbacks, and a joined worker with a normal exit status. The worker stop flag
is independent of pending probe actions. A failed join requests termination and
performs a second bounded join; forced or unconfirmed termination fails the test.
That worker owns no hardware session, so terminating it cannot abandon DMA.

Cleanup errors are logged even if the hardware test already failed. Static
thread/event storage remains reserved if termination cannot be confirmed, and
DMA storage remains reserved if an engine cannot stop. Assertions or processor
faults are fatal and do not promise normal cleanup.
