# SSMCU polling DMA loopback

HCI0 controller and HCI1 target use DMA from discovery through ENEC, private
writes, IBI and private reads. Pigweed boots the image; HCI completion is polled.
The working PIO test remains available. The [DMA/PIO](../dma_pio/README.md)
and [PIO/DMA](../pio_dma/README.md) tests isolate one DMA port at a time.
All four use [the shared runner](../common.rs) and the same board ports,
identities, transfer ordering and shutdown.

## HyperRAM setup

The descriptors, response/IBI rings and payload pools occupy a separate 128 KiB
NOLOAD region at offset 1 MiB in AST1040 internal HyperRAM:

| View | Reserved range (end exclusive) |
| --- | --- |
| VeeR LSU, C-window | `0xc0100000..0xc0120000` |
| HCI DMA, HyperRAM offset | `0x00100000..0x00120000` |

[The board memory contract](../../../../../dma_region.rs) and
[linker](../../../../../runtime.ld.jinja) define this reservation. The platform
DMA memory library verifies their agreement, bounds, alignment and mapping.
HCI receives generic mapped buffers; it does not know the HyperRAM aliases.
See the [CM4/SSMCU/HCI address views](../../../../../README.md#ast1040-hyperram-address-views)
for the physical memory distinction and shared HyperRAM initialization versus
SSMCU-specific LSU/cache setup.

The former MCU SRAM reservation at `0x21c60000` is no longer used by DMA.
The hardware-stride-sized descriptor storage and separate 4096-byte payload
pool per enabled port are unchanged.

The supplied ASPEED **2755/1040 Caliptra Subsystem Bus AXI Overview** describes
AST1040 SS C-window access to SoC MBUS `0xf0000000` with selector zero.
HCI descriptors use HyperRAM offsets starting at
`0x00100000` instead of the SoC system address `0xf0100000`. This HCI
address view has passed the DMA-controller/PIO-target loopback, and target DMA
was reported working after its RX publication fix. The CPU mapping and linker reservation are
unchanged. All DMA loopback variants share this address setting.
The board programs and reads back **LSU `0x10000148[7:0] = 0`**; it preserves
the D/E/F fields. `0x10000094` is the separate IFU/SB/core-DMA selector and is
not changed. This is memory translation, independent of direct PAC MMIO access.

Before exposing any DMA storage, [the platform DMA memory library](../../../../../dma_memory.rs):

1. Checks the linker reservation against the shared CPU base and size before
   any HyperRAM probe or calibration write.
2. Disables the subsystem's four cache ranges (`0x10000140[3:0]`) and global
   cache enable (`0x10000144[0]`), verifies bypass and fences memory/I/O.
   The invalidate command bit is not treated as a busy flag or replayed during
   the update. CM4 cache controls such as SCU918 are not touched.
3. Programs the LSU C-window. The image executes in MCU SRAM throughout.
4. If HyperRAM RESET_DONE is already set, preserves the loader's clocks, PHY,
   AES, ECC and protection settings. Otherwise, programs the reference AST1040
   timing, waits for reset, calibrates both PHY taps using only reserved scratch
   memory, and enables ECC over the 14 MiB usable region if requested by OTP.
   Cold standalone bring-up uses reset-default AES bypass; it does not provision
   encryption keys or replace the production secure-memory initialization.
5. Checks and zeroes only the reserved 128 KiB pool. No global HyperRAM wipe.
6. Publishes readiness. A DMA ring cannot claim memory before this step succeeds.

Controller reset/timing, calibration and memory qualification in steps 4–5
are delegated to the separate [HyperRAM peripheral driver](../../../../../peripherals/hyperram.rs).
It borrows the pool exclusively for the duration of initialization; it neither
stores that borrow nor publishes DMA readiness. The board owns the LSU/cache
boundary and makes the pool available only after the driver succeeds.

The shared runner passes board.hci_dma_memory() to Ring::init. The generic
mapper produces CPU/device buffer views once during setup. The HCI allocator
retains its static arrays and claims, uses CPU pointers internally and takes
device addresses from those mapped views. Existing RISC-V fences order ownership transfers; they are not
cache flushes. Caching remains bypassed for the entire test and after shutdown,
so stale cached lines are never re-enabled.

**This image exclusively owns HyperRAM, the LSU/cache configuration and the
shared I3C DMA engine.** No CM4 service or other HyperRAM/HCI DMA client may run
concurrently, and the handoff must not contain dirty live HyperRAM cache data.
Reserve this region in any future multi-client firmware before reusing it.
Re-run this test after the platform-memory refactor; no build or hardware run
was performed as part of that refactor.

## Build and load

No build has been run for this change.

```bash
bazel build --platforms=//target/veer/ast1040 \
  //target/veer/ast1040/tests/i3c_hci/kernel/loopback/dma_dma:dma_dma
```

Raw binary:

```text
bazel-bin/target/veer/ast1040/tests/i3c_hci/kernel/loopback/dma_dma/dma_dma.bin
```

Use the same authenticated SSMCU runtime packaging/loading flow as the PIO
test. The output is not a CM4 PLDM payload. NOLOAD keeps HyperRAM out of the
streamed binary and out of the startup BSS clear. Wire LV HCI0 SCL/SDA to HCI1
SCL/SDA and isolate AST2700.

## Checks and diagnostics

The board reports whether it reused or initialized HyperRAM, the CPU/bus
addresses, LSU mapping, cache controls, HyperRAM control and PHY counters.
Cold calibration can take longer than warm startup. A CPU memory check is a
prerequisite; only the later HCI transactions validate HCI DMA reachability.

The test prints each ring's programmed bus bases and actual descriptor strides.
It discovers the target through DMA, validates ENEC, then checks six
write -> IBI `ae 2b` -> read exchanges of 1, 3, 8, 15, 31 and 64 bytes.
The rounds exercise command-ring wraparound and independent target responses.
The transfer size is a test choice; driver payload allocations remain variable-size.

Expected success includes:

```text
[INF] HyperRAM reused: CPU=c0100000 BUS=00100000 bytes=131072 LSU=...
[INF] HyperRAM DMA memory PASS: CACHE=.../... CTRL=... PHY=.../...
[INF] SSMCU LOOPBACK: HCI0 Dma -> HCI1 Dma; polling only
[INF] HCI1 DMA: cmd=00102800 resp=00102c00 IBI status=00103000 data=00105200 strides=16/4/4
[INF] HCI0 DMA: cmd=00100000 resp=00100400 IBI status=00100800 data=00105000 strides=20/4/4
[INF] DMA discovery/ENEC starting
[INF] Local target DA=09
[INF] ROUND 0 DMA PASS: len=1 write -> IBI ae 2b -> read
...
[INF] ROUND 5 DMA PASS: len=64 write -> IBI ae 2b -> read
TEST_RESULT:PASS
```

Preparation failure prevents ring startup and resets both ports/shared DMA.
DMA images also print a read-only SCU snapshot after board preparation:
`200` bits 16/17 (HCI0/1 reset), `220` bit 31 (shared I3C DMA reset),
and `240` bits 16/17 (HCI0/1 clock stop) should be clear. `280/284` record
the memory/I3C clock selections. These are observations, not extra register writes.

For a DMA target, the loopback enables the existing raw target RX/response trace.
A discovery failure now prints the rejected generic event and up to eight valid
RX bytes. Correlate that event with `HCI1 target RX[0] raw=...` before its
status entry is returned. Target RX acknowledges sampled READY/ring-full bits
before reading the producer pointer, and also probes queued entries when no new
notification is present. This handles coalesced notifications and enqueue-pointer
updates that become visible after READY was acknowledged. It waits nonblockingly
for WDMA idle and a status word different from the unwritten marker (0xffffffff),
without returning the slot or RX chunks early. Each consumed slot is marked
unwritten again before reuse, including ring wrap. No notification is acknowledged
after copying, so one arriving during consumption remains pending.
A custom event loop must recheck after None, or use wait_event with its bounded
timed rechecks; pending writeback need not generate a second IRQ.

Expected discovery notification fields are CCC=true, header=07 and received
length=0. ENEC should report raw=0c800001 and RX data=01. A zero word after this
change is no longer the initialization value; it is still delivered as an
unclassified event and rejected by the loopback rather than silently skipped.
Missing writeback remains pending until the caller's existing timeout. PIO
receive-path formatting stays disabled.

Each ring prints a DMA RUN baseline after initialization. Transfer failures
capture both ports under FAILURE BEFORE SESSION SHUTDOWN, including ring
control/status, interrupt status, pointers and WDMA/RDMA debug registers.
A failed controller command also prints a failure-only snapshot before session
shutdown, including its wait phase, the event status captured before acknowledgment,
current interrupt status, descriptor CPU/bus addresses, raw response word and
command words. No normal submission/wait logging is enabled.

| Failure phase | Interpretation |
| --- | --- |
| event | No matching completion/error event and expected hardware dequeue pointer were observed together. Compare EVENT/LIVE and OP2. |
| dma-idle | A matching event was acknowledged, but WDMA or RDMA still reported busy. |
| response | The event was acknowledged and both engines were idle, but the response word remained the unwritten sentinel (0xffffffff) throughout the wait. |

EVENT is the captured status from the successful event check, not a new hardware
read; it is zero if that check has not completed. LIVE is the current ring status.
A zero LIVE value after acknowledgment does not prove a missing interrupt.
OP2 advancement proves command consumption, not successful DAA or valid response
writeback. The failure snapshot reads memory again, so a late response may appear
after the polling budget has expired.

These reads do not acknowledge events or pop FIFOs. Initialization/cleanup
failures outside that scope are explicitly labeled; post-shutdown STATUS=0
and INTR=0x20 (transfer aborted) must not be treated as proof of the original
fault. Both session shutdowns are still attempted; then the board holds both
ports and shared DMA in
reset before restoring the original LSU C-window selector. Reset and mapping
restoration are checked by readback. If reset cannot be confirmed, the mapping
is retained and cleanup reports an error. A cleanup error fails an otherwise
successful test; an earlier test error is preserved and cleanup is logged
separately. Cache bypass remains active. Failed cold PHY calibration restores
the original tap registers before returning an error.
Failed ring stops retain their memory claim. There is no retry that reuses
possibly active storage. Panic/CPU-fault paths do not unwind; reset the board
after such a failure or failed cold HyperRAM calibration.

The PIO/PIO image never calls the HyperRAM preparation path; either mixed-mode
image does because it has one DMA port. The HCI command, PIO, IBI,
completion and response-bypass implementations are unchanged.

## Reference

HyperRAM timing, reset, PHY calibration and register layouts are based on
[caliptra-mcu-sw at 98d8659](https://github.com/AspeedTech-BMC/caliptra-mcu-sw/blob/98d8659be399656e4f7ffd5cf12fcad5cf652e41/platforms/ast1040/runtime/kernel/drivers/hyperram/src/lib.rs).
The standalone DMA initializer is a scoped adaptation, not the full production
initializer. The differences are deliberate:

| Behavior | Pinned reference | Standalone DMA test |
| --- | --- | --- |
| Cold clock/reset/timing | MEMCLK_DIV=1 and the fixed AST1040 timing values | Same values and register order; extra readback checks |
| PHY calibration | 64 taps, 8-bit inherited preference, minimum width 3, March B, CFG1 seed 0x0e and refinement | Same sweep/selection and March B access sequence, in the reserved scratch pool; conservative settling delay, final alias check and restoration on failure |
| AES on cold start | Provisions keys/IVs/seeds and enables both datapaths | Keeps AES bypass; no secure-mailbox/key provisioning |
| ECC on cold start | FORCE_ECC_WITHOUT_OTP=true, then clears the usable 14 MiB | Enables ECC only when OTP requests it; initializes only the owned 128 KiB pool |
| Already initialized RAM | Returns without modifying RAM or HyperRAM registers | Preserves HyperRAM registers, but checks/clears the owned DMA pool |
| LSU mapping/cache/cleanup | Outside this HyperRAM driver | Board configures the LSU window/cache bypass and restores the window only after confirmed HCI/DMA reset |

The test must not expose the rest of cold RAM to other clients: unlike the
reference, it does not initialize their ECC contents. A warm loader's AES/ECC
configuration is retained. The LSU/HCI address relationship comes from the
supplied bus map, not from this reference driver.

The selected SSMCU PAC supplies HCI/SCU/UART directly but does not contain the
subsystem cache/LSU or HyperRAM blocks; their reference typed register layouts
are kept inside the board LSU/cache boundary and peripheral HyperRAM boundary,
respectively. The pinned project's FMC/SPI paths
use CPU transfers and are not evidence of HCI DMA memory reachability.
