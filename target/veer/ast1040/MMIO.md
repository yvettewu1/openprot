# AST1040 SSMCU MMIO boundaries

The repository [MMIO policy](../../../docs/src/design/mmio.md) applies.

- [`registers.rs`](registers.rs) is the PAC boundary for the standalone board's
  SCU pin/clock/reset setup and polled loader UART. The same boundary stops the
  ROM-started MCI watchdog through `//target/veer/peripherals:wdt`, matching
  PR #730's standalone test. This existing driver uses Caliptra MCI register
  definitions; MCI is not in the ASPEED PAC. The boundary exposes a single-use
  board token and byte output, with no public register pointers or PAC types.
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
clock/reset writes affect only these two ports. UART access is serialized with
interrupt-masked critical sections, and its loader-established baud is retained.
No raw MMIO is permitted in the test body or console formatting layer.

Review checks are source inspection for PAC pointer/volatile access outside
these boundaries, safety comments for every unsafe access, and shutdown on
all returned error paths. No SSMCU-specific automated MMIO checker exists yet.
