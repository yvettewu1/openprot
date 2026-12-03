# AST1040 VeeR peripherals

ASPEED peripheral ports for the AST1040 SSMCU belong here. The existing
`target/veer/peripherals/i3c` driver is for Caliptra's internal I3C block;
the ASPEED HCI controller/target driver is [i3c_hci](i3c_hci/README.md).

The board-selected PAC supplies HCI, SCU and UART register addresses. Driver
boundaries use PAC accessors directly. No address prefix replacement, offset
translation or numerical comparison with a second address map is performed.

I3C HCI sources are owned by this package and its crate
is `aspeed_i3c_hci`. The existing CM4 implementation remains at its original
location. Port other ASPEED peripherals individually: their CPU barriers,
critical sections, interrupts, DMA memory and startup dependencies need review
as well as their PAC binding.

SCU pin/clock/reset setup and the loader UART currently live in the board's
[register boundary](../registers.rs). SRAM, PIC and kernel timer configuration
remain in the platform/linker configuration; those are separate from the
ASPEED peripheral PAC. See the [MMIO policy](../MMIO.md).

The [HyperRAM driver](hyperram.rs) is a separate no_std crate,
aspeed_hyperram, built by :hyperram. It owns controller reset/timing, PHY
calibration, OTP-controlled ECC setup, warm-state preservation and bounded
scratch-memory qualification. [Its private boundary](hyperram/registers.rs)
contains the typed reference HYPERARB/HYPERCSR layouts missing from the PAC;
SCU accesses use the PAC directly.

The [board memory setup](../dma_memory.rs) retains LSU mapping, cache policy,
the reservation from [dma_region.rs](../dma_region.rs), readiness publication
and cleanup ordering. The driver has no dependency on the DMA allocator, HCI
or Pigweed. It accepts an exclusive scratch slice instead of knowing the
board's CPU/bus aliases. Existing test APIs and logs are unchanged.

The [standalone HyperRAM memory test](../tests/hyperram/kernel/README.md)
runs this driver without I3C or DMA, then checks word/address patterns and
byte/halfword access throughout the reserved pool.
