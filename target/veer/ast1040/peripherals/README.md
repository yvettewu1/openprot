# AST1040 VeeR peripherals

ASPEED peripheral ports for the AST1040 SSMCU belong here. The existing
`target/veer/peripherals/i3c` driver is for Caliptra's internal I3C block;
the ASPEED HCI controller/target driver is [i3c_hci](i3c_hci/README.md).

The board-selected PAC supplies every peripheral register address. Driver
boundaries use PAC accessors directly. No address prefix replacement, offset
translation or numerical comparison with a second address map is performed.

I3C HCI is the first port. Its sources are owned by this package and its crate
is `aspeed_i3c_hci`. The existing CM4 implementation remains at its original
location. Port other ASPEED peripherals individually: their CPU barriers,
critical sections, interrupts, DMA memory and startup dependencies need review
as well as their PAC binding.

SCU pin/clock/reset setup and the loader UART currently live in the board's
[register boundary](../registers.rs). SRAM, PIC and kernel timer configuration
remain in the platform/linker configuration; those are separate from the
ASPEED peripheral PAC. See the [MMIO policy](../MMIO.md).
