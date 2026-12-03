# Kernel I3C HCI tests

These AST1040 images start Pigweed pw_kernel. They test blocking completion and
real IRQ wakeups, deadlines and cancellation rather than a foreground polling
loop. Board ports and transports follow the [shared test guide](../README.md).

Currently [loopback/irq](loopback/irq/README.md) is the kernel loopback test. Its default is a DMA
controller and PIO target; both transports can be selected independently.
Both roles run on AST1040, using its dedicated controller and target ports.
No external AST2700 participates in this test.

```sh
bazel build --platforms=//target/ast10x0 \
  //target/ast10x0/tests/peripherals/i3c_hci/kernel/loopback/irq:irq
```

Load the complete
`bazel-bin/target/ast10x0/tests/peripherals/i3c_hci/kernel/loopback/irq/irq.bin`.
The [IRQ test guide](loopback/irq/README.md) describes transport flags, CM4 HyperRAM image loading,
wiring and expected logs. The package moved under `kernel/loopback/`;
the binary name, image layout and startup are unchanged.

Bare-metal tests with IRQ enabled, such as
[target_pio](../bare_metal/external/mctp/target_pio/README.md), remain under
`bare_metal/` because they do not start a kernel.
