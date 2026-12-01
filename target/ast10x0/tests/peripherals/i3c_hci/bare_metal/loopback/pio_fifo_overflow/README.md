# PIO target response FIFO overflow diagnostic

Use the board-configured controller and target ports (normally HCI0 and HCI1),
both in PIO mode. Connect their SCL pins together and their SDA pins together;
isolate these wires from AST2700. No board configuration edit is needed when
switching from the other loopback tests.

Build the standalone image with:

```sh
bazel build --platforms=//target/ast10x0 \
  //target/ast10x0/tests/peripherals/i3c_hci/bare_metal/loopback/pio_fifo_overflow:pio_fifo_overflow
```

The image uses the shared board setup, linker script and session cleanup. It
requires command V1, a four-entry command/response queue, and response threshold
one. Discovery and ENEC use the existing generic PIO controller/target APIs.

## Sequence

1. Verify discovery left the target running with an empty response FIFO.
2. Send five direct GETBCR (`0x8e`) commands, consuming each target notification
   immediately. Check the returned BCR and each zero-payload CCC notification.
   This is the control phase.
3. Pause target event polling. Send four more GETBCR commands, verifying each
   controller read succeeds and the target response write pointer advances.
   The response read pointer and RX/IBI pointers must stay unchanged. Observe
   the full FIFO for 10,000 status-only polls before the fifth command, so a
   delayed fault from the fourth response is identified separately.
4. Send a fifth GETBCR without draining the target. Record the controller result
   and poll only non-destructive target registers for a bounded interval.
5. Capture evidence before recovery, then disable both buses and print the saved
   snapshots. The shared runner finishes session shutdown and masks interrupts.

GETBCR produces a hardware-served response and a zero-payload target CCC
notification. It tests response FIFO pressure without filling the RX FIFO.
Both NVIC interrupts remain masked. During the fill/fifth-command phase, the
test never calls target event handling, pops a target FIFO, acknowledges target
status, resets queues, or formats per-command logs.

Each saved step includes `HC`, `CORE`, `PIO`, queue pointers and response/RX W/R
indices. After four notifications the two-bit response pointers wrap to equality;
the observed write advances, unchanged read pointer and asserted `RESP_READY`
distinguish a full FIFO from an empty one.

## Interpretation

`TEST_RESULT:PASS` means the suspected failure was **reproduced**: the target
remained healthy with four held responses, then the fifth CCC produced exactly
`HC=0xc0000040` and core interrupt status `0x400`. The fifth controller CCC may
succeed or fail; its result is logged separately.

A fault before the fifth CCC, a missing notification, or no matching signature
after the fifth is `FAIL` with the captured stage. These are diagnostic results:
do not infer that FIFO fullness causes the original AST2700 discovery failure
unless the experiment reproduces it. A target that safely stalls or handles the
fifth CCC without this signature will not pass this reproduction test.

No target recovery runs before capture. Both PIO buses are disabled after the
experiment, including callback error exits; the FIFO evidence is not reset.
Reload/restart the image to repeat. Existing DMA, IBI and response-bypass paths
are unchanged.
