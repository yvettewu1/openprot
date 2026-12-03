# SSMCU MCTP controller / DMA

Build `//target/veer/ast1040/tests/i3c_hci/kernel/external/mctp/controller_dma:controller_dma`
with `--platforms=//target/veer/ast1040`. Load `controller_dma/controller_dma.bin` from that
Bazel output package as the SSMCU runtime image.

See the [shared external MCTP guide](../README.md) for wiring, streaming boot,
AST2700 commands, echo behavior and polling limitations. This image uses the
same protocol as the CM4 tests and the same board/memory support as SSMCU loopback.
