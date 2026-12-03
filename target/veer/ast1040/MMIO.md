# AST1040 SSMCU MMIO boundaries

The repository [MMIO policy](../../../docs/src/design/mmio.md) applies.

- [`registers.rs`](registers.rs) is the PAC boundary for the standalone board's
  SCU pin/clock/reset setup and polled loader UART. The same boundary stops the
  ROM-started MCI watchdog through `//target/veer/peripherals:wdt`, matching
  PR #730's standalone test. This existing driver uses Caliptra MCI register
  definitions; MCI is not in the ASPEED PAC. The boundary exposes a single-use
  board token and byte output, with no public register pointers or PAC types.
- [peripherals/hyperram/registers.rs](peripherals/hyperram/registers.rs) is the
  HyperRAM controller boundary. The SSMCU PAC lacks HYPERARB/HYPERCSR, so it uses
  the typed reference layouts at 0x34c1c000 and 0x34c1d000. SCU memory-clock and
  OTP accesses still use the PAC. A single-use claim is moved into the
  [HyperRAM driver](peripherals/hyperram.rs); no public API exposes MMIO pointers
  or register-crate types. Dropping the claim does not reset RAM or release it.
  The driver borrows caller-owned scratch RAM only during calibration/checking.
- [dma_memory.rs](dma_memory.rs), the independent :dma_memory platform library, owns
  subsystem LSU/cache setup, the reserved pool and readiness publication.
  Its missing PAC block uses the typed SOC 0x10000000 reference layout.
  The board validates its linker reservation and establishes uncached mapping
  before lending a mutable MaybeUninit slice to the peripheral driver.
  That borrow ends before HCI can claim the pool. The board retains cleanup
  responsibility on initialization errors. LoopbackBoard::stop requires an
  unsafe call after all session/ring handles end and ISRs detach, since mapped
  buffer views do not borrow the board. Confirmed HCI/DMA reset is also required
  before restoring the LSU mapping; a failed reset retains it.
- [`dma_region.rs`](dma_region.rs) defines the memory layout and readiness
  gate without MMIO or kernel dependencies. Only the platform memory library publishes readiness
  after successful setup; the HCI mapper rejects earlier access. Its single-use
  owner is shared by the loopback and CPU-only board wrappers.
- HCI access lives in the VeeR
  [`i3c_hci/registers.rs`](peripherals/i3c_hci/registers.rs) boundary, compiled
  against the board PAC. PAC accessors supply peripheral addresses directly.
  Command and event logic stays in the driver.
- [`config.rs`](config.rs) supplies address constants to Pigweed's existing PIC,
  CLINT timer and PMP boundaries. It performs no raw peripheral accesses.
- [`critical_section.rs`](critical_section.rs) controls machine-mode MSTATUS.MIE.
  It is CPU synchronization, not peripheral MMIO. One hart and no access from
  NMI/other cores are required.

The standalone test owns HCI0/HCI1 for its complete lifetime. No CM4 service or
other thread may touch these ports. SCU updates preserve unrelated mux fields;
clock/reset writes affect only these two ports in PIO mode. DMA preparation
additionally owns SCU220/224 bit 31 for the shared I3C DMA engine; no other
HCI DMA user may be active. DMA mode also requires exclusive HyperRAM and
LSU/cache ownership with no dirty live inherited data. It bypasses subsystem
caching, programs only the C-window LSU selector, and preserves D/E/F.
On normal returned errors, cleanup asserts HCI/shared DMA reset and checks
readback before restoring the LSU C-window selector. Failed reset retains the
mapping and is reported; restoration also requires successful readback.
Caching stays disabled. PIO changes none of these memory controls.
DMA memory address validation is separate from PAC access. The board verifies
the linker's HyperRAM reservation against dma_region.rs before probing memory;
the platform HCI mapper repeats that check for each complete driver allocation.
HCI consumes generic DmaBuffer views and retains its own static storage claims;
it has no dependency on HyperRAM, LSU/cache controls or platform address constants.
UART access is serialized with
interrupt-masked critical sections, and its loader-established baud is retained.
No raw MMIO is permitted in the test body or console formatting layer.

Review checks are source inspection for PAC pointer/volatile access outside
these boundaries, safety comments for every unsafe access, and shutdown on
all returned error paths. No SSMCU-specific automated MMIO checker exists yet.

The standalone [HyperRAM test](tests/hyperram/kernel/README.md) uses
HyperRamBoard, which shares the claim with LoopbackBoard but touches no HCI
pins, clocks, resets or rings. Its prepare path leaves DMA readiness false.
It lends only the validated pool through an exclusive callback, then restores
the LSU selector with readback on every returned result. All external memory
clients must remain inactive. Test volatile accesses target RAM only; MMIO
continues to live in the named board/peripheral boundaries.
