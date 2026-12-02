# AST1040 SSMCU I3C bring-up

This platform runs the VeeR-owned ASPEED HCI driver on the SSMCU core.
It has its own kernel configuration, UART backend, SRAM linker layout and PAC
selection. Existing CM4 and other VeeR targets keep their configurations.

The first image is the [HCI0/HCI1 polling PIO loopback](tests/i3c_hci/kernel/loopback/pio/README.md).
It boots Pigweed `pw_kernel` with no applications or OpenPRoT services. HCI
transactions use polling; the kernel timer still uses interrupts. No HCI PIC
routing or HCI DMA address conversion is assumed.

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
| Remaining SRAM, unused by this image | `0x21c40000..0x21c80000` (256 KiB) |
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
board reference, not evidence that this HCI image has run. No image has been
built or validated on hardware here.

The console inherits the loader's UART clock, baud, FIFO and pin routing. Like
the reference, it only reads LSR and writes THR; it does not rewrite LCR, IER or
baud divisors. The loader must leave DLAB clear. It polls `Uart5` through the PAC,
adds CR before LF, and uses bounded byte waits. The image provides
a nesting-safe, single-hart `critical-section` implementation; do not link a
second provider or let another core access the same HCI ports.

## Board ownership and scope

The test uses the designated controller/target in the VeeR HCI
[board config](peripherals/i3c_hci/config.rs), currently HCI0/HCI1, with their
configured identities and PHY timing. It selects PIO and
`CompletionMode::Polling`. Board defaults are PIO with zero DMA storage.
The CM4 driver and its board configuration are independent.

Like the reference kernel test, preparation first stops the ROM-started MCI
watchdog using OpenPRoT's existing VeeR watchdog driver, before printing the
test banners or starting HCI transactions. Pigweed's earlier bootstrap is
unchanged. This standalone image
has no watchdog service; the watchdog stays stopped after the test. MCI is
SSMCU-local and separate from the ASPEED PAC peripheral window.

HCI preparation changes only the HCI0/HCI1 LV mux fields and their clock/reset bits.
AST1040 SCU000 is silicon ID; no AST1060 unlock-key write is used. The image
does not change cache policy, DMA reset or other HCI ports. Kernel startup masks
external PIC sources, and HCI interrupt signaling is disabled for this test.
Disable any CM4 service that owns either HCI port before running it.

After success or a returned failure, both sessions are shut down, interrupt
signals are masked, and both ports are reset and clock-gated. Panic/CPU-fault
paths do not unwind; restart the board after such a failure.

HCI IRQ completion and DMA remain future work: supply the actual HCI PIC routing
and verify a DMA-accessible memory reservation and CPU-to-bus mapping first.
See [MMIO boundaries](MMIO.md).
