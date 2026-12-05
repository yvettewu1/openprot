# SSMCU ASPEED I3C HCI tests

All current SSMCU HCI images use the Pigweed kernel and **poll HCI completion**.
Tests are grouped by connection under `loopback/` and `external/`; shared setup
lives in `support/`. No ASPEED HCI PIC routing is assumed.

| Category | Tests | Connection |
| --- | --- | --- |
| [Local loopback](loopback/dma_dma/README.md) | `pio`, `dma_dma`, `dma_pio`, `pio_dma` | HCI0 controller to HCI1 target |
| [External MCTP](external/mctp/README.md) | `controller_dma`, `controller_pio`, `target_dma`, `target_pio` | One dedicated port to AST2700 |

Loopback and external tests share [board/session support](support/lib.rs).
The four external images share a VeeR-local protocol implementation. Board roles come from
[config.rs](../../peripherals/i3c_hci/config.rs), and images select transport.

Use the external guide for AST2700 tests; remove local loopback jumpers first.
The SSMCU PIO target is polling-only and may overflow during fast discovery;
prefer target DMA for initial external testing.
