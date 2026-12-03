# SSMCU ASPEED I3C HCI tests

All current SSMCU HCI images use Pigweed startup and **poll HCI completion**.
No ASPEED HCI PIC routing is assumed.

| Category | Tests | Connection |
| --- | --- | --- |
| [Local loopback](kernel/loopback/dma_dma/README.md) | `pio`, `dma_dma`, `dma_pio`, `pio_dma` | HCI0 controller to HCI1 target |
| [External MCTP](kernel/external/mctp/README.md) | `controller_dma`, `controller_pio`, `target_dma`, `target_pio` | One dedicated port to AST2700 |

Loopback and external tests share [board/session support](kernel/support/lib.rs).
External exchange logic is also shared with the CM4 tests; only the platform
startup, memory mapping and interrupt delivery differ. Board roles come from
[config.rs](../../peripherals/i3c_hci/config.rs), and images select transport.

Use the external guide for AST2700 tests; remove local loopback jumpers first.
The SSMCU PIO target is polling-only and may overflow during fast discovery;
the CM4 target PIO IRQ default is unchanged.
