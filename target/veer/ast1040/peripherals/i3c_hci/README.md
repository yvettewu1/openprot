# ASPEED I3C HCI on AST1040 VeeR

This package owns the SSMCU port of the working ASPEED HCI implementation.
Applications use `I3cController` / `I3cTarget` and the `Controller` /
`I3cHciTarget` sessions exported by `aspeed_i3c_hci`.

- `registers.rs` confines HCI/PHY/SCU register access to the selected PAC.
- `config.rs` defines board roles, identities, timing and transport resources.
- `cpu.rs` provides the VeeR I/O fence and single-hart critical-section atomics.
- `cmd.rs`, `ccc.rs`, `daa.rs`, `dat.rs` and `dct.rs` retain command encoding,
  CCC definitions, discovery and hardware-table handling.
- `pio.rs` / `dma.rs` implement transport operations; `completion.rs` and
  `irq.rs` keep waiting and interrupt dispatch separate from protocol logic.

The initial board config selects HCI0 controller and HCI1 secondary/target,
PIO on both ports, and zero DMA storage. No build feature is needed to select
the CPU address map: the PAC owns the peripheral pointers.

DMA and IRQ protocol interfaces, IBI handling, recovery and the diagnostic
ENEC response bypass are retained from the working driver. HCI IRQ delivery
is not enabled until its PIC routing is supplied. DMA memory setup explicitly
returns an error until an SSMCU reservation and CPU-to-HCI mapping are provided.
A peripheral PAC does not define DMA access to CPU memory.

The [kernel polling loopback](../../tests/i3c_hci/kernel/loopback/pio/README.md)
checks discovery, ENEC, private write, IBI and private read. It closes both
sessions and resets/gates the board ports on success and returned errors.
No SSMCU build or hardware run has been performed.
