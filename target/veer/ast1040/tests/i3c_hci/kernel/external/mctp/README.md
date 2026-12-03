# SSMCU external MCTP echo tests

These are the CM4 external MCTP tests ported to the AST1040 VeeR SSMCU.
CM4 and SSMCU use the same [protocol sources](../../../../../../../common/i3c_hci/mctp/README.md).
Four small BUILD files select role and transport; [one entry](target.rs),
[kernel configuration](system.json5) and [lifecycle](lib.rs) serve all four.
The [shared SSMCU support](../../support/lib.rs) also serves the loopback tests.

| Image | AST1040 port / role | AST2700 peer | Exchange |
| --- | --- | --- | --- |
| `controller_dma` | HCI0 controller, DMA | I3C target | receive IBI -> private read -> echo write |
| `controller_pio` | HCI0 controller, PIO | I3C target | receive IBI -> private read -> echo write |
| `target_dma` | HCI1 target, DMA | I3C controller | receive write -> IBI -> controller reads echo |
| `target_pio` | HCI1 target, PIO | I3C controller | receive write -> IBI -> controller reads echo |

Ports and identities come from [the board config](../../../../../peripherals/i3c_hci/config.rs).
The table shows defaults; selecting an image changes transport without editing
the board table. The current SCU helper supports the designated HCI0/HCI1 pair
only and rejects a different assignment. It reserves/resets both ports, but
starts a session only on the selected external port. No local loopback peer
is enabled.

## Wiring and ownership

Remove HCI0/HCI1 loopback jumpers. Connect the selected AST1040 port's LV SCL/SDA
to the chosen AST2700 port, with compatible voltage and common ground.
Use only one controller on the test wires. Keep the separate streaming-boot
connection separate from this external test bus.

CM4 and other firmware must not own HCI0/HCI1. DMA images additionally own the
shared I3C DMA engine, HyperRAM reservation and LSU/cache policy. They reuse
the working mapping: CPU `0xc0100000` -> HCI `0x00100000`, LSU selector zero.
PIO images do not prepare HyperRAM or initialize a DMA ring.

Pigweed boots all four images. **HCI completion is polling-only**; the PIC table
has no HCI route. Unlike CM4 `target_pio`, SSMCU `target_pio` has no IRQ drain.
The fast polling loop drains CCC notifications without UART formatting, but
a fast external controller can still fill the four-entry PIO response FIFO
during discovery. Use `target_dma` for the initial external target test.
A polling failure is not evidence that the working CM4 IRQ path regressed.

## Build and load

Example DMA controller and DMA target builds (run these yourself):

```sh
bazel build --platforms=//target/veer/ast1040 \
  //target/veer/ast1040/tests/i3c_hci/kernel/external/mctp/controller_dma:controller_dma

bazel build --platforms=//target/veer/ast1040 \
  //target/veer/ast1040/tests/i3c_hci/kernel/external/mctp/target_dma:target_dma
```

The other labels follow the same naming:

```text
//target/veer/ast1040/tests/i3c_hci/kernel/external/mctp/controller_pio:controller_pio
//target/veer/ast1040/tests/i3c_hci/kernel/external/mctp/target_pio:target_pio
```

Load the matching file:

```text
bazel-bin/target/veer/ast1040/tests/i3c_hci/kernel/external/mctp/<name>/<name>.bin
```

Use the same authenticated **SSMCU runtime** packaging/streaming-boot procedure
as the [working DMA loopback](../../loopback/dma_dma/README.md). Replace the
SSMCU runtime payload with this image, with the corresponding alignment/signing
and manifest update required by that procedure. This is not a CM4 PLDM payload;
do not use it as the CM4 update image. Do not start a competing CM4 HCI test.
No separate startup or linker layout is introduced here.

## AST1040 as controller

Configure the connected AST2700 port as an I3C **target** before starting the
SSMCU image. The SSMCU discovers the first device advertising MCTP DCR `cc`
and BCR IBI/payload support, enables two-byte IBIs, then prints `READY`.
Use the matching AST2700 target character node:

```sh
mctp-i3c -d /dev/i3c-mctp-target-N \
  -w 0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88 \
  -r -c 6 -m 10000
```

Replace `N` with the node belonging to that physical port. The target raises
an IBI; SSMCU reads the packet immediately, displays it, and writes the same
bytes back. The DMA controller retains CM4's ENEC response diagnostic bypass:
enable errors are logged and IBI waiting continues, but driver fault guards
and later response validation are not bypassed. DMA uses its existing stop-only
cleanup; PIO attempts DISEC before shutdown.

## AST1040 as target

Configure the connected AST2700 port as controller. Start the SSMCU image and
wait for `READY`, then perform AST2700 discovery. For the previously tested
AST2700 I3C11 wiring:

```sh
echo 1 > /sys/bus/i3c/devices/14c2b000.i3c11/rescan
cat /sys/bus/i3c/devices/11-123456789abc/dynamic_address
```

Use your actual controller path and the board-configured PID printed by the
firmware. The controller must enable SIR/IBI and bind the discovered device to
the ASPEED MCTP master character driver. Use its `i3c-mctp-N` node:

```sh
mctp-i3c -d /dev/i3c-mctp-N \
  -w 0xaa,0xee,0x33,0x44,0x55,0x66,0x77,0x88 \
  -r -c 6 -m 10000
```

SSMCU echoes exactly the incoming bytes. It queues IBI first, read data second,
and then starts IBI, so both descriptors are ready when AST2700 reacts.
The notification is `ae <PEC>`, calculated from the assigned dynamic address
(`ae 2b` at `09`). The Linux controller's IBI callback performs the private
read; userspace `-r` consumes the received packet.

## Data, logs and completion

Keep `-w` and `-r` in one foreground invocation. Only one process should use
the character device. To send different data, run six sequential `-c 1`
invocations with different `-w` lists. Do not put spaces inside the comma-separated
byte list. Use nonempty packets up to the 128-byte test buffer and within peer,
negotiated and hardware limits. No fixed byte pattern, padding, header or data
PEC is added. This is a raw transport echo diagnostic, not an EID/PLDM stack.

Expected logs include:

```text
[INF] MCTP DMA CONTROLLER: HCI0; external AST2700 is target; polling only
[INF] Target DA=09 PID=...
[INF] READY: AST2700 target mctp-i3c -w <data> -r -c 6; echo up to 128 bytes
[INF] MCTP RX len=8 data=[...]
[INF] MCTP TX len=8 data=[...]
[INF] ROUND 0 DMA ECHO PASS
...
TEST_RESULT:PASS
```

Target images instead print `MCTP DMA TARGET: HCI1 PID=123456789abc` (or PIO),
`READY: start AST2700 discovery...`, and `ROUND 0 PASS: DMA RX received,
IBI=[ae, 2b] DA=09, DMA TX completed` through round 5.

DMA startup also prints HyperRAM initialized/reused, CPU/bus mapping and ring
bases through the same support as loopback. New operator packets wait indefinitely;
transfers and pending target completions use bounded polling budgets, not
elapsed-time deadlines. PASS confirms six completed exchanges, not a separate
payload-pattern comparison.

Session shutdown is attempted on success and every returned protocol error,
including partial queue submission and ENEC bypass errors. Sessions end before
the shared board reset; DMA reset is confirmed before restoring the LSU selector.
A failed reset retains the mapping. PIO receive, queue and IBI-start errors
are retained without UART output until the session and bus participation stop.
Target setup/shutdown diagnostics also follow bus stop. Failed cleanup fails
the test without hiding the original exchange failure.
Reload the image and repeat discovery for another run.

These new SSMCU external images have not been built or run on hardware yet.
