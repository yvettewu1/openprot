# Bare-metal I3C HCI tests

These standalone AST1040 images do not start Pigweed. IRQ-enabled variants
remain bare metal: their ISR captures/drains events and the foreground loop
consumes them. See the [test guide](../README.md) for board configuration,
wiring, completion policies and cleanup behavior.

The second directory level identifies the hardware setup: local checks require
no I3C peer; loopback uses two AST1040 ports; external tests use AST2700.
In external MCTP names, controller/target always describes the AST1040 role.

| Test | Purpose |
| --- | --- |
| [local/register_smoke](local/register_smoke/README.md) | Register/section decoding; no peer |
| [local/driver_logic](local/driver_logic/README.md) | Pure encoding/validation; no bus traffic |
| [external/controller_ccc](external/controller_ccc/README.md) | Optional external-target CCC regression |
| [loopback/pio](loopback/pio/README.md) | PIO controller and PIO target |
| [loopback/dma_pio](loopback/dma_pio/README.md) | DMA controller and PIO target |
| [loopback/dma_dma](loopback/dma_dma/README.md) | DMA controller and DMA target |
| [loopback/dma_v2](loopback/dma_v2/README.md) | V2 DMA loopback; SKIP on V1-only hardware |
| [loopback/pio_fifo_overflow](loopback/pio_fifo_overflow/README.md) | Deliberate target response FIFO overflow |
| [external/mctp/controller_pio](external/mctp/controller_pio/README.md) | AST1040 PIO controller, external AST2700 target |
| [external/mctp/controller_dma](external/mctp/controller_dma/README.md) | AST1040 DMA controller, external AST2700 target |
| [external/mctp/target_pio](external/mctp/target_pio/README.md) | AST1040 PIO target; IRQ default, polling selectable |
| [external/mctp/target_dma](external/mctp/target_dma/README.md) | AST1040 DMA target, external AST2700 controller |

Build a single image, for example:

```sh
bazel build --platforms=//target/ast10x0 \
  //target/ast10x0/tests/peripherals/i3c_hci/bare_metal/loopback/dma_dma:dma_dma
```

The output is
`bazel-bin/target/ast10x0/tests/peripherals/i3c_hci/bare_metal/loopback/dma_dma/dma_dma.bin`.
For a polling PIO target, use:

```sh
bazel build --platforms=//target/ast10x0 \
  --//target/ast10x0/tests/peripherals/i3c_hci/bare_metal/external/mctp/target_pio:irq=false \
  //target/ast10x0/tests/peripherals/i3c_hci/bare_metal/external/mctp/target_pio:target_pio
```

The shared `bare_metal_image()` macro, `runtime` library and `runtime.ld`
supply standalone images. Build labels, flags and binary names do not depend on
the internal helper layout.

The `runtime_kernel` library is an existing build variant of the same board and
protocol helpers. It excludes standalone startup, vectors and panic handling so
[kernel tests](../kernel/README.md) can reuse the helpers with Pigweed startup.


## Shared test code

- `i3c_setup.rs` owns board preparation and IRQ registration guards. External
  controller and loopback tests use the same register/arm/mask/unregister lifecycle.
- `i3c_loopback.rs` owns paired setup, discovery/ENEC and shutdown. Its IRQ
  guards outlive the borrowed sessions; both ports are masked before shutdown.
  Cleanup still attempts both transports even when one fails.
- Shared assertions check copied writes, target read completion and IBI identity/
  payload. The paired polling helper consumes both IBI reception and target
  completion, including a target completion after a malformed notification.
- Individual loopback scenarios retain their ordering: DMA/PIO does write →
  read → IBI; PIO/PIO and DMA/DMA do write → IBI → read. Existing prefetch delays,
  polling budgets and IRQ-burst coverage remain at their original boundaries.
- Kernel loopback reuses the assertions but retains kernel completion waits.
  Polling helpers do not replace its blocking IRQ checks.
- MCTP controller/target helpers use application traits. Target mode decisions
  use `IoMode`; log labels do not select behavior. External DMA-controller
  ENEC response bypass stays explicit in `i3c_mctp_controller.rs`.
