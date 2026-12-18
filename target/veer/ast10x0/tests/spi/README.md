# AST1040/AST1080 SSMCU SPI flash test

The [SSMCU SPI flash driver](../../peripherals/spi_flash/lib.rs) probes
CS0 and CS1 on both SPI0 and SPI1, matching the Aspeed SSMCU runtime. A chip
select must return the same JEDEC ID twice before the test reads the SFDP
table and compares two 16-byte reads from flash offset zero. The UART reports
the result per chip select. Before testing the SPI masters, the image reads
the JEDEC ID twice from FMC CE0 using the inherited boot-flash decode window.
The FMC probe reads each response with one 32-bit aperture load. It runs
from SRAM, restores the controller's command and read
control and CE0 write enable, and issues only the JEDEC ID command.

Before each JEDEC probe, the MMIO test reads the first 128 bytes once using
the configured memory-mapped read mode. The UART shows the read-control
value and prints the data as four 32-bit hex words per line, with the
SSMCU address at the start of each line. FMC uses the inherited boot
configuration. SPI0 and SPI1 use the initialized decode windows and the
selected AHBC aperture.

```sh
bazel build --platforms=//target/veer/ast10x0 \
  //target/veer/ast10x0/tests/spi:spi_flash
```

Package `bazel-bin/target/veer/ast10x0/tests/spi/spi_flash.bin` as the SSMCU
runtime in the full flash image for your AST1040 or AST1080 EVB and regenerate the authentication
manifest for that runtime. Cold-power-cycle the EVB into flash boot. This
standalone SSMCU test has no CM4 image loader or release path and checks
the CM4 reset-hold readback in `SCU900` before touching SPI. Use the EVB's
existing master-to-flash connections and keep other SPI initiators idle. A chip select without a connected flash can return an empty
response. Setup failures report separately.

## Standalone SPI0 write test

```sh
bazel build --platforms=//target/veer/ast10x0 \
  //target/veer/ast10x0/tests/spi:spi_write
```

Use `bazel-bin/target/veer/ast10x0/tests/spi/spi_write.bin` as the SSMCU
runtime. With CM4 held in reset, it programs a different 128-byte payload
at flash offset `0x00100000` on SPI0 CS0 and CS1. The randomly generated
payloads are fixed in the image. Each chip select must return a stable JEDEC
ID and valid SFDP geometry. The test verifies that the destination is in range
and erased, then compares all 128 bytes on readback. The UART shows the write
payload and the readback for each chip select as eight rows of four 32-bit
little-endian hex words, with the flash offset at the start of each row. The
test issues no erase commands and leaves the payloads in flash. A second boot
skips programming bytes that already contain data.

## Standalone SPI DMA read test

```sh
bazel build --platforms=//target/veer/ast10x0 \
  //target/veer/ast10x0/tests/spi:spi_dma_read
```

Package `bazel-bin/target/veer/ast10x0/tests/spi/spi_dma_read.bin` as the
SSMCU runtime. With CM4 held in reset, the test reads 128 bytes from each
device and compares the SPI DMA destination against CPU aperture loads.
Both dumps use four 32-bit little-endian hex words per row. The test does
not program or erase NOR flash.

| Device | Flash offset | SPI DMA source offset |
| --- | --- | --- |
| FMC CS0 | `0x00000000` | `0x00000000` with the standard boot decode |
| SPI0 CS0 | `0x00100000` | `0x00100000` |
| SPI0 CS1 | `0x00100000` | `0x01100000` |

Following the [VeeR I3C memory setup](https://github.com/yvettewu1/openprot/blob/veer-i3c-main/target/veer/ast10x0/dma_memory.rs),
the test reserves and qualifies 128 KiB of uncached HyperRAM at SSMCU
address `0xc0100000`. The SPI DMA engine writes to its physical bus address
`0xf0100000`. The runtime and stack remain in on-chip SRAM. The test
leaves the HyperRAM mapping and cache bypass in effect when it halts.

## Optional scratch program in the read test

The default image prints `SPI write test disabled`. After the read test passes
on the EVB, populate `SCRATCH` in [nor.rs](nor.rs) with the chosen controller,
chip select, observed three-byte JEDEC ID, and a nonzero offset in a reserved,
already-erased test area. Rebuild the same image. Use a disposable flash or
an area reserved for test data. A successful run leaves a 16-byte pattern at
the selected offset.

The image verifies the expected ID, SFDP geometry, flash capacity, page
boundary, and erased contents before sending Write Enable. It programs once,
polls for completion, and compares all 16 bytes on readback. For parts that
also support four-byte addresses, the test requires SFDP to advertise the
dedicated Read and Page Program commands used by the test. The image issues no
erase commands and will skip an area that has already been programmed.
SPI controller write-enable and NOR write-enable must both succeed.

The test inherits the SPI reset and clock state from boot. When a controller's
`SPI1E8.SOC_RST` is set, the test writes and verifies `0xFFFFFFFF` in
`SPI1F4` before updating the protected configuration. `SPI1F4` is write-once
and can stay latched after the test. Following Aspeed's
SSMCU runtime, it selects the direct SPIM pads with pin function 1, including
DQ2 and DQ3, and selects the shared SSMCU aperture for each chip select. It sets
and verifies that chip select's write enable in `SPI000`, then programs and
verifies its 16 MiB decode window and read-control register. A failed readback
stops that controller's probe. The test restores the previous aperture after
each operation.

## CPU addresses for SPI

| Block | CM4 controller registers | SSMCU controller registers | CM4 flash window | SSMCU flash window |
| --- | --- | --- | --- | --- |
| FMC | `0x74000000` | `0x34000000` | `0x80000000` | `0x40000000` |
| SPI0 | `0x74010000` | `0x34010000` | `0xa0000000` | `0x30000000` with selector `0x04` |
| SPI1 | `0x74020000` | `0x34020000` | `0xc0000000` | `0x30000000` with selector `0x06` |

The SSMCU selects SPI0 or SPI1 in the low byte of `0x1000008c`. The selected
chip's data port is the SSMCU flash window base plus its configured decode
offset. The CPU writes the opcode to that port in user mode. The SPI
controller shifts the command and response over the physical SPI bus.

## Controller register readback failures

The console startup hook prints a read-only reset snapshot before the Maize
welcome banner, watchdog setup, and SPI initialization. It includes `MCI_RESET_REASON`,
`SCU070`, and the raw `SPI1E8` values from both controllers.

Before initialization, the image logs SCU reset, reset lock, clock-stop, mux, and SSMCU
aperture state, plus the raw CM4 control register `SCU900`. It also logs the
controller's configuration, command control, CS0 control and window, and
write-lock words at offsets `0x1f0` through `0x1fc`. After each initialization
attempt it prints `SPI000`, `SPI010`, `SPI030`, `SPI034`, and
`SPI1E8.SOC_RST`. On failure, these values reflect rollback and the error
reports the readback from the failed write.

The [Zephyr AST1080 EVB](https://github.com/AspeedTech-BMC/zephyr/blob/aspeed-main-v3.7.0/boards/aspeed/ast1080_evb/ast1080_evb_cm4.dts#L336)
uses the CM4 view of the SPI blocks. Both
[SPI master nodes](https://github.com/AspeedTech-BMC/zephyr/blob/aspeed-main-v3.7.0/dts/arm/aspeed/ast10x0-g2.dtsi#L1107)
use the AHB clock. The [Zephyr initialization path](https://github.com/AspeedTech-BMC/zephyr/blob/aspeed-main-v3.7.0/drivers/spi/spi_aspeed.c#L1704)
programs the controller and CS decode registers, then applies pinctrl. The
Aspeed [SSMCU runtime initialization](https://github.com/AspeedTech-BMC/caliptra-mcu-sw/blob/v00.01.00/platforms/ast1040/runtime/src/peripherals.rs#L222)
uses the shared SSMCU aperture and likewise programs the controller directly.
An ignored controller-register write occurs before a flash transaction.
Compare the lock state and register readback with those reference paths when
determining which boot stage owns controller configuration.

After initialization, the JEDEC probe sends opcode `0x9f` in user mode and
reads three bytes through the selected chip's data port. SPI1 reads the
response with one 32-bit aperture load, while SPI0 uses byte reads. Capture the register
snapshots and the first failed readback when comparing against the reference
runtime on the same EVB boot bundle.
