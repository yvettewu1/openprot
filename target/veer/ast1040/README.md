# AST1040 SSMCU I3C bring-up

This platform runs the VeeR-owned ASPEED HCI driver on the SSMCU core.
It has its own kernel configuration, UART backend, SRAM linker layout and PAC
selection. Existing CM4 and other VeeR targets keep their configurations.

The [HCI0/HCI1 polling PIO loopback](tests/i3c_hci/kernel/loopback/pio/README.md)
has passed on hardware. The [DMA loopback](tests/i3c_hci/kernel/loopback/dma_dma/README.md)
uses the same protocol checks with a separate HyperRAM DMA pool.
Mixed-mode tests isolate each DMA port using the same shared runner:

| Test | HCI0 controller | HCI1 target | Discovery |
| --- | --- | --- | --- |
| [dma_pio](tests/i3c_hci/kernel/loopback/dma_pio/README.md) | DMA | PIO | DMA |
| [pio_dma](tests/i3c_hci/kernel/loopback/pio_dma/README.md) | PIO | DMA | PIO |

Any image with a DMA port prepares the LSU mapping/cache bypass in
the standalone platform library
[ssmcu_dma_memory](dma_memory.rs) (//target/veer/ast1040:dma_memory) and calls the separate
[HyperRAM peripheral driver](peripherals/hyperram.rs) before allowing ring
startup. All loopback images boot Pigweed `pw_kernel` without
applications or OpenPRoT services. HCI completion is polled; the kernel timer
still uses interrupts. No HCI PIC routing is assumed.

## PAC selection

The platform selects `@ast1080_cptra_ss_pac//:ast1080_cptra_ss_pac` by default.
[ASPEED's `cptra-ss` PAC](https://github.com/AspeedTech-BMC/ast1080-pac/tree/14ce26571acfeea8f37398dcc2920ba83b9364ae)
is pinned to commit `14ce26571acfeea8f37398dcc2920ba83b9364ae` in
[the repository extension](../../../third_party/ast1080_cptra_ss_pac.bzl).
It exposes the existing register API with SSMCU addresses:

| Peripheral | PAC type | Base address |
| --- | --- | --- |
| HCI0 | `I3c` | `0x34c20000` |
| HCI1 | `I3c1` | `0x34c21000` |
| SCU | `Scu` | `0x34c02000` |
| Loader UART | `Uart5` | `0x34c33c00` |

The [BUILD overlay](../../../third_party/ast1080_cptra_ss_pac.BUILD.bazel) uses
the PAC's RISC-V dependency and leaves its optional `rt` feature disabled.
Pigweed's existing entry/runtime owns startup and interrupt dispatch. The
separate CM4 PAC dependency is unchanged.

No PAC flag is required for this platform. For PAC development, an alternate
SSMCU-compatible `rust_library` can still be selected with:

```text
--//target/veer/ast1040:pac=<SSMCU PAC rust_library label>
```

The [peripheral package](peripherals/README.md) uses the selected PAC directly
for ASPEED HCI, SCU and UART accesses. The PAC owns their addresses; there are
no hardcoded base-address comparisons or CPU-view translation in the driver.
This port drives ASPEED HCI0/HCI1. The PAC's interrupt enum is not a validated
SSMCU PIC routing map; this image continues to poll HCI.

## AST1040 HyperRAM address views

AST1040 has **16 MiB of internal HyperRAM**, shared by CPUs and peripheral DMA
controllers. This is the memory described in the AST1040 datasheet section
1.2.4, *Internal HyperRAM*. It is separate from the SSMCU's MCU SRAM at
`0x21c00000`, where this VeeR test's kernel, data and stacks reside.
[ASPEED's AST1040 QEMU model](https://github.com/qemu/qemu/blob/master/hw/arm/aspeed_ast1040.c)
also identifies the 16 MiB region at CM4 address zero as HyperRAM, even though
the model uses the legacy identifier `SRAM1`.

The same HyperRAM byte has different addresses depending on the accessing
master. The MCU LSU column below assumes C-window selector zero:

| Reservation | Offset within HyperRAM | CM4 CPU address | SSMCU CPU address (MCU LSU) | HCI DMA address |
| --- | --- | --- | --- | --- |
| CM4 I3C test pool, 128 KiB | `0x000a0000` (640 KiB) | `0x000a0000` | `0xc00a0000` | `0x000a0000` |
| SSMCU I3C test pool, 128 KiB | `0x00100000` (1 MiB) | `0x00100000` | `0xc0100000` | `0x00100000` |

These rows are different reservations in one physical memory, not different
memory types. The 128 KiB pool sizes are firmware choices, not the capacity of
HyperRAM. With ECC enabled, the usable data region is 14 MiB; both reservations
are below that limit. The alias columns describe the same locations; they do
not authorize simultaneous ownership by both test images.

For example, the CM4 driver's response pointer `0x000a0400` is programmed
unchanged into HCI. In the SSMCU pool, response pointer `0xc0100400` is
mapped to HCI address `0x00100400` by the platform DMA memory library:
`BUS_BASE + (CPU_pointer - CPU_BASE)`. HCI receives a bus address, while
software reads the buffer through its CPU pointer.

The supplied ASPEED *2755/1040 Caliptra Subsystem Bus AXI Overview* documents
the SSMCU LSU mapping. `0x10000148[7:0] = 0` selects the C-window used here.
Its SoC MBUS destination is described as `0xf0000000`, but HCI's tested DMA
interface uses HyperRAM byte offsets: **do not program `0xf0100000` or
`0xc0100000` as the HCI DMA base for this pool**. The separate
`0x10000094` selector belongs to IFU/SB/Caliptra-core DMA, not MCU LSU
loads/stores.

The [CM4 shared linker](../../ast10x0/tests/peripherals/i3c_hci/bare_metal/runtime.ld)
and [CM4 DMA mapping](../../ast10x0/peripherals/i3c_hci/dma_memory.rs)
retain the lower reservation. The SSMCU [memory contract](dma_region.rs),
[linker](runtime.ld.jinja) and [platform DMA memory library](dma_memory.rs)
own the upper reservation and its mapping. HCI transfer code receives generic
mapped buffers on SSMCU and does not need to know the HyperRAM aliases.

Names such as `SRAM`, `RAM_NC` and `.dma_nc` in the existing CM4 linker and
diagnostics are historical labels. They do not establish the physical memory
type or configure caching. This AST1040 mapping does not redefine the SRAM
layout of other AST10x0 parts.

### HyperRAM initialization versus CPU access setup

HyperRAM controller/PHY initialization is shared hardware setup, not an
SSMCU-only requirement. Our CM4 I3C test images assume HyperRAM is already
usable when the loader places the image there. Their startup does **not** call
the HyperRAM peripheral driver's cold-initialization routine. In the tested
streaming-boot/PLDM flow, this is a prerequisite supplied by the earlier boot
environment. The CM4 tests should not reset or recalibrate the memory from
which their code and stacks are running.

The [CM4 LV board setup](../../ast10x0/tests/peripherals/i3c_hci/bare_metal/i3c_setup.rs)
disables the CM4 cache controls at SCU910/SCU918; the
[kernel pre-init hook](../../ast10x0/tests/peripherals/i3c_hci/kernel/loopback/irq/entry.rs)
does so before kernel data initialization. The DMA driver also initializes
its NOLOAD descriptor and IBI storage before enabling the rings. Cache
setup and clearing buffers are distinct from initializing the HyperRAM
controller.

The SSMCU test executes in separate MCU SRAM. Before giving DMA buffers to
HCI, its platform library configures the LSU C-window, verifies subsystem
cache bypass at `0x10000140/144`, then calls
[`HyperRam::initialize()`](peripherals/hyperram.rs). That method reuses an
already initialized controller, preserving its AES/ECC/PHY settings; otherwise
it performs cold initialization and PHY calibration. In either case it checks
and clears only the supplied reserved pool. Other memory clients must be
quiescent while this preparation runs. SSMCU mapping/cache setup does not
replace shared HyperRAM initialization, and does not use CM4 SCU918.

## Memory and startup

The board/startup reference is [OpenPRoT PR #730](https://github.com/OpenPRoT/openprot/pull/730),
reviewed at head `4f734850f5c18a3fd60e850f55fe0a1c2abd9c06`. Its AST1080
platform uses the ASPEED AST1040 SSMCU
[memory map](https://github.com/wmaroneAMD/openprot/blob/4f734850f5c18a3fd60e850f55fe0a1c2abd9c06/target/veer/ast1080_memory_map.rs).
This image follows that map, 400 MHz timer configuration, common RISC-V kernel
entry, single-window kernel SRAM layout and loader-configured UART handoff.

The PR's internal Caliptra I3C bases and PIC IRQs 2/3 do not describe the ASPEED
HCI0/HCI1 ports. HCI addresses continue to come directly from the selected PAC;
HCI PIC routing is still unspecified.

| Use | Range / address |
| --- | --- |
| Kernel code, data, BSS and stacks | `0x21c00000..0x21c40000` (256 KiB) |
| Unused SRAM | `0x21c40000..0x21c80000` (256 KiB) |
| Reserved DMA/IBI pool, VeeR LSU view | `0xc0100000..0xc0120000` (128 KiB, NOLOAD) |
| Same HyperRAM pool, HCI DMA view | `0x00100000..0x00120000` |
| PIC redirect table in DCCM | `0x50000000..0x50000400` |
| ROM handoff, untouched | `0x50003c00..0x50004000` |
| VeeR PIC | `0x60000000` |
| MCI MTIME / MTIMECMP | `0x210000e4` / `0x210000ec` |

As in the PR's linker script, the system configuration's `flash` window is
SRAM holding the whole kernel; its `ram` window is for app placement, not a
separate kernel data segment. Initialized data loads at its runtime address.
The previous separate code/data layout and 4 KiB upper-SRAM reservation are
removed.

The HCI test retains a 256 KiB kernel budget rather than the PR's I3C service
test's 64 KiB budget. Its dedicated linker retains the single-hart restriction,
small-data sections (including `.sdata2`) and an 8 KiB minimum reset stack.
Link-time checks require the raw binary's reset entry at SRAM start, aligned
data/BSS/stack boundaries, and no data/BSS/reset-stack overlap. Pigweed kernel thread
stacks are separately set to 16 KiB, matching the working CM4 HCI kernel test;
this is a test budget, not a measured SSMCU stack high-water mark. Kernel logs
remain plaintext for the existing loopback console workflow.

Use the authenticated **SSMCU runtime** loading flow. This is not a CM4 PLDM
payload and is not a complete replacement for the reference firmware bundle.
Image signing, bundling and loader integration are not added here. The PR's
[board boot guide](https://github.com/wmaroneAMD/openprot/blob/4f734850f5c18a3fd60e850f55fe0a1c2abd9c06/target/veer/README_AST1080.md)
describes its complete signed firmware bundle; this test still emits a raw
kernel binary to integrate with that SSMCU loading flow. The tested PR is the
board reference. The PIO image and CPU-only HyperRAM memory test have passed
on hardware.
The DMA-controller/PIO-target loopback has also passed discovery, ENEC and all
six write/IBI/read rounds with the offset DMA address below. Target DMA was also
reported working after the RX publication fix. The platform-memory refactor
still needs a hardware retest.

The console inherits the loader's UART clock, baud, FIFO and pin routing. Like
the reference, it only reads LSR and writes THR; it does not rewrite LCR, IER or
baud divisors. The loader must leave DLAB clear. It polls `Uart5` through the PAC,
adds CR before LF, and uses bounded byte waits. The image provides
a nesting-safe, single-hart `critical-section` implementation; do not link a
second provider or let another core access the same HCI ports.

## Board ownership and scope

The test uses the designated controller/target in the VeeR HCI
[board config](peripherals/i3c_hci/config.rs), currently HCI0/HCI1, with their
configured identities and PHY timing. Each test selects PIO or DMA and
`CompletionMode::Polling`. The default transport remains PIO; both enabled
ports reserve 4096 payload bytes plus independent descriptor/IBI pools.
`ssmcu_dma_region::BUS_BASE` is `0x00100000` for HCI DMA;
CPU pointers remain at `0xc0100000` with LSU C-window selector zero. HCI
controller access at this offset has passed the DMA/PIO loopback. Allocation stays
blocked until board preparation verifies the LSU mapping, bypasses caching,
initializes or reuses HyperRAM and checks the reserved pool. The CM4 driver
and board configuration are independent.

Like the reference kernel test, preparation first stops the ROM-started MCI
watchdog using OpenPRoT's existing VeeR watchdog driver, before printing the
test banners or starting HCI transactions. Pigweed's earlier bootstrap is
unchanged. This standalone image
has no watchdog service; the watchdog stays stopped after the test. MCI is
SSMCU-local and separate from the ASPEED PAC peripheral window.

HCI preparation changes only the HCI0/HCI1 LV mux fields and their clock/reset bits.
AST1040 SCU000 is silicon ID; no AST1060 unlock-key write is used. The image
does not change other ports' reset/clock bits. The PIO/PIO image does not touch
the shared DMA reset or memory/cache policy. Any image with a DMA port
additionally resets the shared I3C DMA engine via SCU220/224 bit 31 and owns
HyperRAM plus LSU/cache setup.
Other HCI DMA and HyperRAM users must be inactive. DMA uses subsystem cache
bypass at 0x10000140/144, not CM4 SCU918. A warm initialized HyperRAM retains
its AES/ECC/PHY settings; standalone cold initialization does not provision AES
keys. Only the reserved pool is tested/cleared; see the DMA README for details.
Kernel startup masks external PIC sources, and HCI signaling stays disabled.
Disable conflicting CM4 services before running any loopback image.

After success or a returned failure, both sessions are shut down, interrupt
signals are masked, and both ports are reset and clock-gated. DMA preparation
also owns the shared DMA reset and leaves it asserted on exit, including after
a ring shutdown error. Reset readback must succeed before the original LSU
C-window selector is restored and checked. Failed reset retains the mapping;
cleanup errors are reported and fail the test. Cache bypass remains active to
avoid stale lines. Panic/CPU-fault
paths do not unwind; restart the board after such a failure.

HCI IRQ completion remains future work until its actual PIC routing is known.
DMA has a separate NOLOAD reservation, bounds-checked bus address mapping and
polling tests. Re-run the hardware tests after memory/driver changes. See [MMIO boundaries](MMIO.md) and the DMA test
for setup, ownership requirements and expected logs.

## DMA memory interface

The platform memory library owns HyperRAM preparation, LSU/cache policy,
readiness and CPU-to-device mapping. The HCI library depends only on
[openprot_hal_dma](../../../hal/dma/README.md), not on the platform memory
constants or the HyperRAM driver.

The driver retains its static descriptor/IBI/payload arrays in .dma_nc and their
exclusive per-port claims. A platform mapper returns generic DmaBuffer views
with CPU pointers, device addresses and bounds; it does not take ownership of
those arrays. Mapping failure releases an unarmed claim. An active DMA claim
is released only after successful stop; failed stops retain it.

The shared runner supplies the mapper explicitly:

~~~rust
let memory = board.hci_dma_memory();
let ring = Ring::init(&core, &memory)?;
~~~

For configured sessions, use Controller::from_configured_core_with_memory or
I3cHciTarget::from_configured_core_with_memory with Some(&memory).
The original constructors remain available for PIO. DMA without a mapper is
rejected before ring startup. Static placement, hardware strides, payload
budgets, polling/IRQ completion, IBI handling and response bypass are unchanged.

Mapped views remain valid after the temporary mapper handle drops. Platform
initialization is single-use, including after partial failure or finish; a repeat
attempt leaves readiness and the current mapping untouched. Drop never restores
the mapping. All sessions and ring handles must end before restoring it, even
when a ring has already stopped.

LoopbackBoard::stop is unsafe because mapped buffers do not borrow the board.
Its caller must end all software users and detach any ISR first. The shared runner
does this by returning from run_ports before calling stop on every outcome,
including preparation errors. Stop then confirms HCI/shared-DMA reset before
calling the platform's unsafe finish; failed reset retains the mapping.
The CPU-only HyperRamBoard::stop remains safe because its exclusive callback has
ended and it never exposes DMA mappings. The platform finish contract also covers
future memory clients; HCI reset alone would not stop another DMA peripheral.
Other DMA initiators require their own verified platform address view.

## Standalone HyperRAM test

The [HyperRAM kernel test](tests/hyperram/kernel/README.md) checks the reserved
128 KiB pool independently of I3C/DMA, using the same driver and board mapping.
Build //target/veer/ast1040/tests/hyperram/kernel:hyperram on this platform.
It exercises word/address patterns, walking bits, byte lanes and halfword lanes.
Its PASS establishes CPU memory access only; use the DMA loopback afterward
to check HCI access to the bus address.

## External MCTP tests against AST2700

[External MCTP tests](tests/i3c_hci/kernel/external/mctp/README.md) provide
controller_dma, controller_pio, target_dma and target_pio images. They share
CM4's echo protocol and the SSMCU loopback board/session support. HCI completion
remains polling-only; no PIC IRQ mapping is added. The guide includes build
labels, SSMCU image loading, wiring and AST2700 commands.
