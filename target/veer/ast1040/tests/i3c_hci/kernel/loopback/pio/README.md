# SSMCU HCI polling PIO loopback

Standalone AST1040 SSMCU image: Pigweed kernel, HCI0 controller and HCI1 target,
PIO and polling on both ports. It uses the existing generic I3C controller/target
APIs and the shared board identities/timing. It does not enable HCI IRQ delivery,
allocate DMA rings, or start OpenPRoT services.

## Build after the PAC is available

Register the new SSMCU PAC repository/commit as described in the
[platform guide](../../../../../README.md). `PAC_TARGET` below must contain that
repository's actual Bazel `rust_library` label:

```bash
bazel build --platforms=//target/veer/ast1040 \
  --//target/veer/ast1040:pac="$PAC_TARGET" \
  //target/veer/ast1040/tests/i3c_hci/kernel/loopback/pio:pio
```

Expected binary:

```text
bazel-bin/target/veer/ast1040/tests/i3c_hci/kernel/loopback/pio/pio.bin
```

No build has been run. Until the SSMCU PAC is selected, the default dependency
fails analysis deliberately. The CM4 PAC is not a substitute.

## Load and wire

Use the authenticated SSMCU runtime image slot, with entry/load address
`0x21c00000`. The loader/manifest must match this image's 256 KiB executable SRAM
partition ending at `0x21c40000`. Bundle/sign it using the SSMCU boot flow; the
existing CM4 PLDM update payload is a different image. The build target emits
a raw binary, not a signed firmware bundle.

Connect the same LV HCI0/HCI1 pins as the CM4 loopback: SCL0 to SCL1 and SDA0 to
SDA1, with compatible voltage levels. Isolate AST2700 and ensure no CM4 firmware
owns the ports. UART output uses the loader-configured UART at `0x34c33c00`.

## Checks and expected output

The test resets only HCI0/HCI1, initializes the target before the controller,
discovers the configured PID, drains DAA notifications, and enables a two-byte
IBI payload. It checks the ENEC notification and hardware SIR enable.

Six exchanges use lengths 1, 3, 8, 15, 31 and 64. Each checks:

1. Controller private write and target receive bytes.
2. Target IBI, controller payload `ae 2b`, and target IBI completion.
3. Target echo of received bytes, controller private read, and target completion.

RX bytes are saved separately from event scratch storage before issuing IBI.
The four-entry target response FIFO is drained between controlled operations;
this test does not cover external-controller discovery bursts.

Expected application output, in addition to kernel startup and PHY timing:

```text
[INF] SSMCU LOOPBACK: HCI0 PIO -> HCI1 PIO; polling only
[INF] Local target DA=09
[INF] ROUND 0 PIO PASS: len=1 write -> IBI ae 2b -> read
[INF] ROUND 1 PIO PASS: len=3 write -> IBI ae 2b -> read
[INF] ROUND 2 PIO PASS: len=8 write -> IBI ae 2b -> read
[INF] ROUND 3 PIO PASS: len=15 write -> IBI ae 2b -> read
[INF] ROUND 4 PIO PASS: len=31 write -> IBI ae 2b -> read
[INF] ROUND 5 PIO PASS: len=64 write -> IBI ae 2b -> read
TEST_RESULT:PASS
```

DA depends on the board configuration. Waits use bounded polling iterations,
not microsecond deadlines. Returned failures print the failing stage and a
non-destructive register snapshot. DISEC is attempted after the exchange phase,
both sessions are shut down, and the board resets/gates both ports before the
final result. Cleanup failures are reported without replacing the first failure.

Existing CM4 images, polling/IRQ selection, DMA, IBI handling and the MCTP
ENEC diagnostic response bypass are unchanged by this image.
