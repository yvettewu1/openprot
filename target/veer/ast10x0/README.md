# AST10x0 VeeR SSMCU ASPEED I3C HCI

This package adds ASPEED HCI0/HCI1 and hardware tests for VeeR. It reuses
upstream [entry](../entry.rs), [AST1080/AST1040 configuration](../config.rs)
and [UART backend](../console.rs). It does not change CM4 code or Caliptra's
internal I3C driver.

The family name covers AST1040 and AST1080 testing. Current clock, SRAM,
HyperRAM and DMA defaults retain the tested AST1040 configuration; AST1080
hardware validation is pending.

## Migration onto main

Base: OpenPRoT `34e3d853e094cbc525eb266ab0fd23672588d333`.
Source: `VeeR_i3c` at `4a9bc46`, including `2891ad8`, `4a70968` and `451fcde`.
Those commits also contained CM4 changes, so this port selects the VeeR files
and required dependencies instead of replaying complete commits.

The HCI driver, HyperRAM driver, DMA mapper, loopback runner and external MCTP
protocol retain the working implementation. The [config adapter](config.rs)
preserves the 16 KiB kernel-thread stack while delegating PIC, timer, PMP and
addresses to upstream. [Console formatting](console.rs) uses Pigweed's console
interface; there is no second UART backend or reset entry.

The [linker](runtime.ld.jinja) retains the streaming-boot layout, single-hart
guard, minimum reset stack and NOLOAD HyperRAM reservation. No upstream entry,
console, linker, memory map, Pigweed pin or Rust toolchain pin is changed.
The only additions outside this directory are the generic
[DMA buffer contract](../../../hal/dma/README.md) and SSMCU PAC dependency.

This migrated branch has not been built or run on hardware. Source-branch
hardware passes do not validate this upstream integration.

## Tests and loading

All images boot Pigweed without userspace and **poll HCI completion**.
The kernel timer uses interrupts. ASPEED HCI PIC routes are not known;
Caliptra internal I3C IRQs 2/3 must not be substituted.

| Test | HCI0 controller | HCI1 target |
| --- | --- | --- |
| [pio](tests/i3c_hci/loopback/pio/README.md) | PIO | PIO |
| [dma_dma](tests/i3c_hci/loopback/dma_dma/README.md) | DMA | DMA |
| [dma_pio](tests/i3c_hci/loopback/dma_pio/README.md) | DMA | PIO |
| [pio_dma](tests/i3c_hci/loopback/pio_dma/README.md) | PIO | DMA |

[External MCTP](tests/i3c_hci/external/mctp/README.md) provides
`controller_dma`, `controller_pio`, `target_dma` and `target_pio` against
AST2700, sharing the loopback's board/session support. The DMA ENEC response
diagnostic bypass remains; other responses and transfers are still checked.

Example build (not run during migration):

```sh
bazel build --platforms=//target/veer/ast10x0 \
  //target/veer/ast10x0/tests/i3c_hci/loopback/dma_dma:dma_dma
```

The platform selects upstream `target_type=ast1080` and plaintext kernel logs.
Load `bazel-bin/target/veer/ast10x0/tests/i3c_hci/loopback/dma_dma/dma_dma.bin`
using the authenticated **SSMCU runtime** packaging/streaming-boot procedure,
with matching alignment, signature and manifest. This is not a CM4 PLDM payload.
Loopback requires LV SCL0-SCL1 and SDA0-SDA1. External tests require removing
those jumpers and connecting only the selected port to AST2700.

## PAC and memory

The [cptra-ss PAC](https://github.com/AspeedTech-BMC/ast1080-pac/tree/14ce26571acfeea8f37398dcc2920ba83b9364ae)
is pinned to `14ce26571acfeea8f37398dcc2920ba83b9364ae` with its optional runtime
disabled. It supplies HCI0 `0x34c20000`, HCI1 `0x34c21000` and SCU `0x34c02000`
directly. The driver does not translate peripheral addresses.

Ports, roles and timing come from [HCI configuration](peripherals/i3c_hci/config.rs).
Board setup supports HCI0 controller/HCI1 target; images select PIO or DMA.

### HyperRAM and DMA memory

AST1040's 16 MiB internal HyperRAM is separate from MCU SRAM. With ECC enabled,
14 MiB is available for data. The test reserves 128 KiB at offset 1 MiB.

| Use | CPU address | HCI DMA address |
| --- | --- | --- |
| Kernel, data, BSS, stacks | `0x21c00000..0x21c40000` | Not used for DMA |
| HyperRAM pool | `0xc0100000..0xc0120000` | `0x00100000..0x00120000` |
| Response buffer example | `0xc0100400` | `0x00100400` |

The [platform memory library](dma_memory.rs) sets LSU C selector
`0x10000148[7:0]` to zero, preserves D/E/F, and bypasses caches at
`0x10000140/144`. The separate `0x10000094` map is not used by MCU LSU.

The [HyperRAM driver](peripherals/hyperram.rs) reuses initialized hardware,
preserving AES/ECC/PHY settings, or initializes/calibrates a cold controller.
Only the reserved pool is probed/cleared. Checked allocations map using
`0x00100000 + (CPU_pointer - 0xc0100000)`. HCI uses this tested byte offset,
not the CPU alias or `0xf0100000`.

HCI receives generic `DmaBuffer` views through `DmaMapper`. Descriptor, IBI
and payload arrays stay in `.dma_nc`. Mapping/cache setup and initialization
precede ring publication. NOLOAD excludes the pool from the streamed image
and kernel BSS clear; linker symbols validate the reservation.

## Ownership and cleanup

The standalone image owns HCI0/HCI1 and stops the ROM-started MCI watchdog.
Other cores/services must not access those ports. DMA additionally requires
exclusive shared I3C DMA, HyperRAM-pool and LSU/cache ownership, with no dirty
inherited cache data. PIO does not change DMA/memory setup.

Sessions end before board cleanup on every returned result. Cleanup checks
HCI/shared-DMA reset before restoring the LSU C selector. Failed reset retains
the mapping; cleanup errors fail the test. Cache bypass stays active.
Panic/CPU-fault paths do not unwind; restart after such failures.

The critical-section provider is single-hart and nesting-safe; NMI/other cores
must not access protected state. All buffer users must end and hardware must
stop before restoring mappings. See [MMIO boundaries](MMIO.md).
