# AST1040 PIO target / AST2700 MCTP controller

This is the PIO counterpart of [target_dma](../target_dma/README.md).
AST1040 uses the dedicated `config::TARGET_BUS` (HCI1 by default) with PIO
selected before initialization. No board-config edit is required when switching
between the two images. AST2700 remains the I3C controller. Target PIO uses IRQ draining by default.

Firmware labels:

- `//target/ast10x0/tests/peripherals/i3c_hci/bare_metal/external/mctp/target_pio:target_pio`
- `//target/ast10x0/tests/peripherals/i3c_hci/bare_metal/external/mctp/target_pio:target_pio.elf`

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
IRQ mode is the default. Discovery and the full AST2700 write -> IBI -> private-read
echo have been confirmed working on hardware in this mode. After six rounds or
a failure, reload the test and repeat controller discovery.

## IRQ and polling selection

Build the default IRQ image:

```sh
bazel build --platforms=//target/ast10x0 \
  //target/ast10x0/tests/peripherals/i3c_hci/bare_metal/external/mctp/target_pio:target_pio
```

Select polling explicitly with the same firmware target:

```sh
bazel build --platforms=//target/ast10x0 \
  --//target/ast10x0/tests/peripherals/i3c_hci/bare_metal/external/mctp/target_pio:irq=false \
  //target/ast10x0/tests/peripherals/i3c_hci/bare_metal/external/mctp/target_pio:target_pio
```

The setting is a command-line option with a leading `--`, separate from the
firmware target. Polling remains available for comparison; IRQ mode prevents
the response FIFO backlog reproduced during AST2700 discovery. This default
applies only to this external PIO target test; the PIO loopback keeps its separate opt-in IRQ flag.

IRQ startup prints `PIO target IRQ drain enabled: 32 responses, 1024 RX bytes`.
Polling startup prints `PIO target polling enabled`. Neither mode uses DMA.
The IRQ handler drains ready responses and their RX bytes immediately, including
partial final words. Hardware-served CCC reads and target IBI/read completions
do not cause RX reads. Records and payload bytes are kept in test-owned static
storage; the generic `I3cTarget::poll_event` delivers them in order.

The ISR does no formatting or application callbacks. The shared runner registers
before binding storage and unmasking NVIC, then masks NVIC before target shutdown
and unregisters afterward. Polling mode leaves NVIC masked. Both modes still
poll the generic event API in normal context; this does not test Pigweed thread
wakeup/sleep integration.

## Logs and failure handling

Normal output contains the selected target, PHY timing, IRQ/polling mode, READY,
packet RX/TX data, round results, and TEST_RESULT. The temporary bit-14 comparison,
binary trace buffer, per-response dumps, and console `d` dump command are removed.
Removing the comparison print does not change the PHY or clock-stall settings.
The driver's optional trace API remains available to diagnostics.

PIO event errors are retained until target shutdown and bus disable, then
printed with a compact hardware failure snapshot. This keeps error formatting
out of FIFO servicing. Any recovered cancellation fails this test instead of
being reported as a successful exchange.

Fault recovery still cancels pending transfers, resets queues, and resumes the
target. Hardware faults return `TargetTransfersCancelled`; exhaustion of static
IRQ storage returns `TargetIrqOverflow` after recovery. Reset/resume timeout
requires session reinitialization. No cancelled transfer is retried automatically.
DMA, IBI framing, and the separate DMA controller ENEC response bypass are unchanged.

## Shared CM4/SSMCU protocol

The [protocol implementation](../../../../../../../../common/i3c_hci/mctp/README.md) is shared with the SSMCU external
MCTP images. The bare-metal modules linked above now retain only CM4 lifecycle
and result reporting (plus the PEC compatibility export). Transport choices,
IRQ defaults, polling budgets, queue order and DMA ENEC bypass are preserved.
