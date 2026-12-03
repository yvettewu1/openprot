# SSMCU HyperRAM memory test

This standalone Pigweed kernel image tests CPU access to the reserved HyperRAM
pool without starting I3C or DMA. It uses the same
[HyperRAM peripheral driver](../../../peripherals/hyperram.rs),
[board LSU/cache setup](../../../dma_memory.rs) and
[shared linker](../../../runtime.ld.jinja) as the HCI DMA loopback.

## Scope

The test exclusively owns CPU addresses 0xc0100000..0xc0120000 (128 KiB).
Code, stacks and the console run from MCU SRAM. No whole-HyperRAM clear occurs,
and no HCI wiring is required. Other cores and RAM/DMA clients must be inactive;
do not leave CM4 or another service using HyperRAM or dirty cached data.

The board establishes the LSU C-window and disables subsystem caching, then the
driver initializes/calibrates cold HyperRAM or preserves a warm setup. Its
March B and address checks run first. The test then performs three rounds:

- Full-pool word writes and readback: zeros, ones, 0x55555555 and 0xaaaaaaaa.
- Full-pool address-derived patterns and their inverses, changing the seed per
  round; the entire write pass finishes before verification to expose aliasing.
- Walking ones and zeros at the beginning, middle and final word.
- Byte writes to each lane of every word, verifying the other lanes remain intact.
- Aligned halfword writes to each half of every word, verifying the other half.

The final successful check leaves the reserved pool zeroed. A mismatch prints
the stage, byte offset from CPU base, expected word and actual word.
The latest stage-start message also locates a CPU access fault or hang.

The board's CPU-only session never publishes DMA readiness. It shares the
singleton claim with the HCI loopback board and lends the memory through an
exclusive callback. Preparation failure, pattern failure and success all attempt
LSU restoration; cache bypass remains enabled. Cleanup errors produce FAIL and
do not replace an earlier error. A CPU fault/panic cannot unwind this test;
reset the board before rerunning.

A PASS validates CPU-side HyperRAM access, including byte/halfword access.
It does not prove that HCI can reach the printed BUS address, fetch descriptors
or write responses. The I3C DMA loopback remains the test for that path.

## Build and run

No build or hardware run was performed while adding this test.

~~~bash
bazel build --platforms=//target/veer/ast1040 \
  //target/veer/ast1040/tests/hyperram/kernel:hyperram
~~~

Raw output:

~~~text
bazel-bin/target/veer/ast1040/tests/hyperram/kernel/hyperram.bin
~~~

Use the same authenticated SSMCU runtime packaging and streaming-boot procedure
as the working SSMCU PIO image, with a manifest generated for this image.
The shared NOLOAD reservation keeps HyperRAM contents out of the streamed binary.
The existing BOOT_ONLY=1 flow can load the packaged runtime without the CM4
PLDM update step.

## Expected output

Cold PHY calibration happens between setup starting and the initialized report;
a warm run prints reused instead. Addresses below describe the board reservation,
not an independently verified DMA mapping.

~~~text
[INF] Welcome to Maize on AST1040 SSMCU HyperRAM memory test!
...
[INF] HYPERRAM TEST: CPU-only; no I3C/DMA started
[INF] HyperRAM setup starting
[INF] HyperRAM initialized: CPU=c0100000 BUS=00100000 bytes=131072 LSU=...
[INF] HyperRAM setup PASS: CACHE=00000000/00000000 CTRL=... PHY=.../...
[INF] ROUND 0 HyperRAM word/address patterns
[INF] ROUND 0 HyperRAM walking bits
[INF] ROUND 0 HyperRAM byte lanes
[INF] ROUND 0 HyperRAM halfword lanes
[INF] ROUND 0 HyperRAM PASS
...
[INF] ROUND 2 HyperRAM PASS
[INF] HyperRAM cleanup PASS: LSU restored; cache bypass retained
TEST_RESULT:PASS
~~~
