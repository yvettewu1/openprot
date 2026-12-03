# SSMCU polling DMA controller / PIO target loopback

HCI0 is the DMA controller; HCI1 is the PIO target. This image calls
[the shared runner](../common.rs) with `run(IoMode::Dma, IoMode::Pio)`.
It uses the designated board ports, identity and timing. Pigweed boots the
kernel image; both HCI ports use polling, with no HCI PIC routing configured.

Discovery and ENEC use controller DMA from the start. This isolates the
controller DMA command fetch, response writeback, RX/TX and IBI receive paths
with a PIO target. It does not switch transports after PIO discovery.

## Build and load

```bash
bazel build --platforms=//target/veer/ast1040 \
  //target/veer/ast1040/tests/i3c_hci/kernel/loopback/dma_pio:dma_pio
```

Raw binary:

```text
bazel-bin/target/veer/ast1040/tests/i3c_hci/kernel/loopback/dma_pio/dma_pio.bin
```

Package/sign this binary as the SSMCU runtime and regenerate the matching
authentication manifest using the same streaming-boot flow as the PIO image.
It is not a CM4 PLDM payload.

Wire LV HCI0 SCL to HCI1 SCL and HCI0 SDA to HCI1 SDA. Isolate AST2700 from this
loopback bus, and ensure CM4 does not own either HCI port.

## Memory and cleanup

Even with one PIO port, this image needs the existing HyperRAM preparation,
LSU mapping, cache bypass and shared I3C DMA reset. Only HCI0 gets a DMA ring;
the other port uses its PIO FIFOs. See the shared
[HyperRAM setup and ownership requirements](../dma_dma/README.md#hyperram-setup).
The HyperRAM CPU memory check does not establish HCI DMA reachability.

The shared runner attempts session shutdown on success or returned failure,
then resets both ports and shared DMA before restoring the LSU mapping.
No transport switching or extra reset/retry logic is added by this entry point.
PIO, DMA, IBI and the existing response-bypass behavior use the unchanged driver.

## Checks and expected logs

After discovery and ENEC, the runner checks six write -> IBI `ae 2b` -> read
exchanges of 1, 3, 8, 15, 31 and 64 bytes. The round's DMA/PIO label describes
the controller transport; the startup banner identifies both transports.
Selected expected success lines:

```text
[INF] SSMCU LOOPBACK: HCI0 Dma -> HCI1 Pio; polling only
[INF] HCI0 DMA: cmd=f01... resp=f01... IBI status=f01... data=f01... strides=...
[INF] DMA discovery/ENEC starting
[INF] Local target DA=09
[INF] ROUND 0 DMA PASS: len=1 write -> IBI ae 2b -> read
...
[INF] ROUND 5 DMA PASS: len=64 write -> IBI ae 2b -> read
TEST_RESULT:PASS
```

HyperRAM setup logs appear before these lines; initialization may reuse a warm
loader's configuration. DMA ring addresses/strides come from the actual allocation
and hardware, and should not be inferred from the other test's log.
On failure, retain both ports' pre-shutdown snapshots and any DMA command failure
snapshot; see the [diagnostic guide](../dma_dma/README.md#checks-and-diagnostics).
