# AST1040 SSMCU I3C bring-up

This platform runs the existing ASPEED HCI driver on the SSMCU VeeR core.
It has its own kernel configuration, UART backend, SRAM linker layout and PAC
selection. Existing CM4 and other VeeR targets keep their configurations.

The first image is the [HCI0/HCI1 polling PIO loopback](tests/i3c_hci/kernel/loopback/pio/README.md).
It boots Pigweed `pw_kernel` with no applications or OpenPRoT services. HCI
transactions use polling; the kernel timer still uses interrupts. No HCI PIC
routing or HCI DMA address conversion is assumed.

## PAC selection

The SSMCU PAC must expose the existing `ast1080-pac` register API with SSMCU
peripheral addresses. Add its repository/commit and a `rust_library` target to
the workspace, then select that target with:

```text
--//target/veer/ast1040:pac=<SSMCU PAC rust_library label>
```

The repository/commit is pending. The default deliberately fails analysis with
an explanatory message instead of using the CM4 PAC. No dependency is downloaded
or pinned by this change. The selected PAC and its dependencies must compile for
RV32IMC; retain the register API without requiring ARM startup.

The board boundary checks these PAC pointers before HCI setup:

| Peripheral | SSMCU address |
| --- | --- |
| ASPEED HCI0 | `0x34c20000` |
| ASPEED HCI1 | `0x34c21000` |
| ASPEED SCU | `0x34c02000` |
| Loader UART (`Uart5`) | `0x34c33c00` |

These are the ASPEED peripherals in the SSMCU view, not the Caliptra internal
I3C blocks at `0x20004000` and `0x20005000`. The shared driver obtains pointers
from the selected PAC; it does not translate CM4 pointers at runtime.

## Memory and startup

The platform map follows the AST1040
[configuration](https://github.com/AspeedTech-BMC/caliptra-mcu-sw/blob/98d8659be399656e4f7ffd5cf12fcad5cf652e41/platforms/ast1040/config/src/lib.rs)
and [peripheral map](https://github.com/AspeedTech-BMC/caliptra-mcu-sw/blob/98d8659be399656e4f7ffd5cf12fcad5cf652e41/platforms/ast1040/config/src/peri.rs).

| Use | Range / address |
| --- | --- |
| SRAM executable partition | `0x21c00000..0x21c40000` (256 KiB) |
| SRAM data, BSS, stacks | `0x21c40000..0x21c7f000` (252 KiB) |
| Reserved upper SRAM | `0x21c7f000..0x21c80000` (4 KiB) |
| PIC redirect table in DCCM | `0x50000000..0x50000400` |
| ROM handoff, untouched | `0x50003c00..0x50004000` |
| VeeR PIC | `0x60000000` |
| MCI MTIME / MTIMECMP | `0x210000e4` / `0x210000ec` |

The 256 KiB executable partition is this image's layout choice; the authenticated
loader/manifest must configure the same boundary. Initialized data is carried
in the code load image and copied to writable SRAM by RISC-V startup. The linker
requires at least 8 KiB for the bootstrap stack. The timer is configured for
400 MHz, matching the reference AST1040 runtime.

Use the authenticated **SSMCU runtime** loading flow. This is not a CM4 PLDM
payload and is not a complete replacement for the reference firmware bundle.
Image signing, bundling and loader integration are not added here. No image has
been built or validated on hardware.

The console inherits the loader's UART clock, baud, FIFO and pin routing. It
polls `Uart5`, adds CR before LF, and uses bounded byte waits. The image provides
a nesting-safe, single-hart `critical-section` implementation; do not link a
second provider or let another core access the same HCI ports.

## Board ownership and scope

The test uses the designated controller/target in the shared HCI board config,
currently HCI0/HCI1, with their configured identities and PHY timing. It explicitly
selects PIO and `CompletionMode::Polling`. The new `ssmcu-pio` driver feature makes
this image's board defaults PIO and reserves zero DMA bytes. CM4 defaults remain
DMA with the existing budgets.

Preparation changes only the HCI0/HCI1 LV mux fields and their clock/reset bits.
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
