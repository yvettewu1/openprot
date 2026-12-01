# AST1040 PIO target / AST2700 MCTP controller

This is the PIO counterpart of [target_dma](../target_dma/README.md).
AST1040 uses the dedicated `config::TARGET_BUS` (HCI1 by default) with PIO
selected before initialization. No board-config edit is required when switching
between the two images. AST2700 remains the I3C controller.

Firmware labels:

- `//target/ast10x0/tests/peripherals/i3c_hci/mctp/target_pio:target_pio`
- `//target/ast10x0/tests/peripherals/i3c_hci/mctp/target_pio:target_pio.elf`

Both target tests call `bare_metal::i3c_mctp_target` for the same six-round
exchange, board setup, completion checks, and cleanup. The PIO entry point
selects `IoMode::Pio`; it does not initialize a DMA ring or start a local
controller. Identity, clocks, timing, and pins come from the board configuration.
The driver handles PIO FIFO/response access behind the generic `I3cTarget` API.

## Hardware and command

Connect AST1040's configured target SCL/SDA to the AST2700 controller port using
compatible voltage and a common ground. Remove local HCI0/HCI1 loopback jumpers.
Use the same wiring, master-mode configuration, discovery, and device selection
as `target_dma`. Load the firmware, wait for `READY`, then repeat AST2700
discovery so it assigns an address and enables SIR.

Use the AST2700 master character node `/dev/i3c-mctp-N` matching the printed
AST1040 PID, not a `/dev/i3c-mctp-target-N` node:

```sh
mctp-i3c -d /dev/i3c-mctp-N \
  -w 0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88 \
  -r -c 6 -m 10000
```

Keep write and read in the same foreground invocation. To send different data,
use six sequential invocations with `-c 1` and a different `-w` list each
time. Wait for each command to return before starting the next; only one
process may hold the device open.

## What it exercises

For each request, AST1040:

1. Receives a private write through the PIO RX FIFO. No fixed packet length
   or byte-pattern comparison is made. Use nonempty packets within the 128-byte application
   buffer and the hardware/negotiated limits in both directions.
2. Calculates `ae <PEC>` from its assigned I3C address.
3. Queues the IBI command and the received bytes as the reply, then raises IBI.
   Both commands are queued before AST2700 can respond to that request.
4. Waits for successful IBI completion and read completion with zero remaining
   bytes. The Linux controller's IBI handler performs the SDR private read;
   userspace `-r` retrieves the packet collected by that handler.
5. Displays `MCTP RX` and `MCTP TX` data after the echo completes and a bounded
   burst of already-ready PIO events has been serviced.

The reply has exactly the received bytes and length, without an added header,
padding, or data PEC. Hardware-serviced CCC notifications are drained while
waiting for requests. A next request arriving before the previous TX completions
are consumed is copied into a separate pending buffer, so later CCC notifications
cannot overwrite its bytes. Unexpected, duplicate, failed, or incomplete completions fail the test.

Expect `MCTP PIO TARGET` at startup, `ROUND 0 PASS` through
`ROUND 5 PASS` with PIO RX/TX labels, then `TEST_RESULT:PASS`.
PASS checks transfers and completion events, not payload correctness or MCTP
endpoint behavior. The test is a raw transport diagnostic, not an EID/PLDM stack.

Operator/request waits are indefinite. After raising IBI, completion is bounded
by `COMPLETION_POLLS` polling iterations, not a wall-clock timer.
By default NVIC remains masked and the test polls the hardware. Enable the
IRQ option below to drain response/RX FIFOs in the interrupt handler.
Every returned exchange result attempts session shutdown; peripheral signaling
is disabled before returning. After six rounds or a failure, reload the test
and repeat controller discovery.

No build, test execution, or hardware validation was performed when adding this
test. In particular, the external-controller PIO sequence with IBI and read
commands queued together still requires board validation.

## Target IRQ response draining

Enable this option for the AST2700 discovery overflow investigation:

```sh
bazel build --platforms=//target/ast10x0 \
  --//target/ast10x0/tests/peripherals/i3c_hci/mctp/target_pio:irq=true \
  //target/ast10x0/tests/peripherals/i3c_hci/mctp/target_pio:target_pio
```

The startup log must say `PIO target IRQ drain enabled: 32 responses, 1024 RX bytes`.
The default flag is false, preserving polling for comparison. Neither mode uses
DMA. The IRQ handler follows [Zephyr's response-drain loop](https://github.com/AspeedTech-BMC/zephyr/blob/aspeed-main-v3.7.0/drivers/i3c/mipi_hci/pio.c):
it repeatedly checks RESP_READY, pops a response and drains its RX bytes, including
the partial final word, before checking the next response. Hardware-served CCC
reads and target IBI/read completions do not cause RX reads.

Records and RX bytes are kept in test-owned static storage. `I3cTarget::poll_event`
delivers them in order into the application's buffer. The ISR does no formatting
or application callbacks. Hardware fault capture, cancellation/reset/resume, and
echo protocol handling remain in normal context. Software storage exhaustion
also cancels pending work and returns `TargetIrqOverflow` after recovery; it
never silently drops a packet or reports cancelled transfers as successful.

The shared runner registers before binding the queue and unmasking NVIC. Every
returned path masks NVIC before target shutdown and unregisters afterward.
IRQ receive records are not copied into the diagnostic trace, so RESPONSE_POP
and RX_DRAIN traces are available only in polling mode; fault snapshots remain.

This addresses the reproduced fifth-response overflow, but requires a hardware
rerun. Delayed interrupts or exhausting the software queue can still cause loss
and explicit cancellation. The bare-metal application still polls for events;
this does not test Pigweed thread wakeup/sleep integration.

## Discovery diagnostics

The PIO test prints `Target PIO debug: stop/dump on first fault`. Polling receive and recovery
paths copy fixed-size records into a 64-entry RAM ring without string formatting.
It retains the latest records and reports how many were overwritten. Records are
formatted only after target shutdown and interrupt masking, on failure or after
all six exchanges. A single successful exchange leaves the test waiting for the
remaining five; it does not automatically flush the trace. For this diagnostic,
a recovered fault during discovery also ends the test and dumps the trace. The
driver still completes its reset/resume sequence before reporting cancellation.

If AST2700 fails discovery but AST1040 remains at `READY`, type `d` on the
**AST1040 UART console**, not in the AST2700 shell. This nonblocking command is
checked only while waiting for a request. It ends the session, disables PIO bus
participation, and prints the trace without waiting for six packets.
`TEST_RESULT:FAIL` then indicates a requested diagnostic stop, not a new
hardware fault. Reload the image before another discovery attempt.

The test drains discovery CCC/other notifications in bounded bursts, with no
formatting or waiting between ready responses. Application events are returned
immediately to preserve their RX bytes; queued echo completions remain checked.
The AST1040 response FIFO reports four entries. Removing both UART output and
RAM string formatting from reception reduces service latency without changing
RX word counts, response interpretation, or queue thresholds.

The latest discovery trace shows DISEC's RX word fully consumed (RX W/R = 1/1),
followed by four successful responses still queued at the core fault: RSTDAA,
ENTDAA, GETPID and GETBCR. Response pointers advance from 2/1 to 3/1 and wrap
to 1/1 while RESP_READY remains set. Together with those four popped responses,
this identifies a full response FIFO. The separate FIFO-overflow loopback
subsequently reproduced HC=0xc0000040 and CORE=0x400 on the fifth GETBCR when
four notifications were held, while the individually drained control passed.

The default `fastbuild` configuration now optimizes both the I3C driver and
shared bare-metal runtime at `-Copt-level=s`, matching the image's existing
setting. Setting this flag only on the executable leaves separately compiled
libraries at their toolchain default (zero in fastbuild). Explicit `-c dbg`
and `-c opt` keep their existing library optimization policy. Polling target
completion also skips interrupt-signal rearming. Legacy ISR-latch delivery
restores masked sources after consumption; the new target-drain IRQ keeps
RESP_READY signaling enabled during normal operation. These
changes reduce service overhead without changing FIFO word counts or recovery.
They have not been built or tested on hardware; rerun discovery to check whether
the backlog disappears before testing the echo exchange.

Before queue reset, a binary fault record captures HC_CONTROL, raw core/PIO
status, latched error causes, both vendor FIFO-pointer registers, and the last
consumed response. The deferred `PIO PRE-RESET` lines show CMD, response, TX,
RX and IBI-data pointer pairs. These modulo pointers alone cannot distinguish
a full FIFO from an empty one. The state snapshots do not read FIFO ports.
Each consumed response now captures a `RESPONSE_POP` state (HC_CONTROL, core/PIO
status, response and RX pointers). Each RX drain captures `RX_DRAIN` state,
requested/copied lengths, and up to four bytes from the buffer already filled by
normal reception. No extra RX FIFO read is performed for logging.

After the pre-reset snapshot, a fault-only diagnostic reads at most one response
FIFO's depth of already-ready entries and records `CANCELLED_RESPONSE`. Recovery
was going to discard these entries; they do not complete requests and their
payload is not read. This identifies a pending CCC/error response that would
otherwise be lost in reset. FIFO service formats none of these records.

The post-shutdown `PIO trace stopped` line includes HC_CONTROL from before
disabling bus participation, plus the target address and SIR state. MCTP packet
bytes are still displayed after successful echo completion.

For the bit-14 comparison, ASPEED `REG_EN_CLOCK_STALL` is cleared only for PIO
secondary/target initialization, before BUS_ENABLE and when enabling the target.
The default secondary target prints `ASPEED_CTRL=00000011` instead of
`00004011`. DMA retains bit 14 and its existing control word; PIO primary
controller setup also retains bit 14. This is an isolated hardware comparison,
not proof that clock stalling caused the discovery fault.

Target PIO recovery checks live and IRQ-latched core/PIO errors and the
HC_CONTROL suspended bit. It masks signaling, cancels all queued IBI/read
commands and unread RX records, withdraws pending target requests, resets
command/response/data/IBI queues, acknowledges stale faults, then requests
RESUME. Polling advances reset and resume without waiting inside `poll_event`.
After resume, it restores the previous interrupt policy and returns
`I3cHciError::TargetTransfersCancelled` once. No cancelled command is reported
as successfully completed, and its data is not automatically retried.

The standalone PIO diagnostic treats any reported cancellation as a failed run,
including during discovery. It stops and dumps the first fault instead of hiding
repeated recovery in an indefinite request wait. This is test policy; the driver
still resumes and returns cancellation so other applications can choose retry.
A reset/resume timeout leaves submissions blocked until reinitialization.
Logs identify `RESPONSE_POP`, `RX_DRAIN`, `PIO PRE-RESET`,
`CANCELLED_RESPONSE`, `target PIO resumed`, and any deferred event error.
The successful DMA, controller PIO, IBI framing and response-bypass paths are
unchanged.

For a Linux controller response status of 4, capture these firmware lines from
startup through rescan and the failed write. [ASPEED Linux](https://github.com/AspeedTech-BMC/linux/blob/aspeed-master-v6.18/drivers/i3c/master/mipi-i3c-hci/cmd.h)
labels status 4 as an address-header error (also broadcast 0x7e NACK), so a discovered PID alone does
not establish that subsequent CCCs or private transfers succeeded. The original
status-4 log alone does not identify why that address phase fails. The later
trace shows PIO mode enabled and successful DISEC/RSTDAA/ENTDAA/GETPID/GETBCR
notifications, with HC_CONTROL changing to 0xc0000040 during discovery.
Bit 30 reads as suspended; writing 1 requests RESUME. It does not identify
the fault that suspended the HCI.
Capture the core fault/status to distinguish the underlying failure. The
buffered trace and reset/resume recovery require a hardware rerun for validation.

Also collect the controller's view, substituting the actual bus and PID:

```sh
cat /sys/bus/i3c/devices/11-123456789abc/dynamic_address
cat /sys/bus/i3c/devices/14c2b000.i3c11/i3c_scl_frequency
```

The configured AST1040 SCL rate is not a measurement of the external
controller's clock. Compare Linux's address with the target's reported DA.
IBI can start only after the controller enables SIR; the test still checks this
through the target API when raising IBI.
