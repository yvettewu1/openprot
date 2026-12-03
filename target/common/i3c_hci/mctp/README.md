# Shared external I3C MCTP test protocol

The CM4 and SSMCU external tests compile these same sources against their own
HCI driver using the `i3c_hci` dependency alias. This shares the existing CM4
protocol without linking its PAC, NVIC, startup, linker or board code into VeeR.
It is a raw transport test, not a production MCTP endpoint or PLDM service.

- [controller.rs](controller.rs): discover an MCTP peer, enable IBI, receive a
  notification, private-read its bytes, then private-write the same bytes.
- [target.rs](target.rs): drain discovery CCCs, receive a private write, queue
  IBI then read data, raise IBI, and await both successful completions.
- [lib.rs](lib.rs): six rounds, 128-byte application buffers, mode labels and
  address-derived MDB/PEC. There is no fixed packet pattern or eight-byte limit.
- [defs.bzl](defs.bzl): compile the protocol once per platform driver with the
  polling loop optimized even in fastbuild.

The caller owns session startup/shutdown and supplies logging. The shared code
uses only `I3cController` / `I3cTarget`; it has no MMIO, DMA address mapping,
kernel or interrupt-controller access. The CM4 target's default IRQ drain remains
in its platform wrapper; the SSMCU tests currently poll.

Preserved CM4 behavior includes the controller DMA ENEC diagnostic bypass,
DMA source filtering/two-byte IBI policy, PIO optional-PEC validation and DISEC
cleanup, indefinite operator waits, bounded target completion polling,
deferred PIO receive/submission-error output, and saving a next request separately
from RX scratch. Queue APIs copy the outgoing bytes before that storage can be reused.
The caller must shut down on all returned errors, including after partial queue
submission, and print deferred PIO errors after stopping bus participation.

[CM4 wrappers](../../../ast10x0/tests/peripherals/i3c_hci/bare_metal/i3c_mctp_target.rs)
are described in the [CM4 test guide](../../../ast10x0/tests/peripherals/i3c_hci/README.md).
The [SSMCU guide](../../../veer/ast1040/tests/i3c_hci/kernel/external/mctp/README.md)
contains image labels, loading and AST2700 commands.
