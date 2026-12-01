# AST1040 PIO/PIO loopback

Uses the dedicated `CONTROLLER_BUS` and `TARGET_BUS` from the
[board configuration guide](../../../README.md), defaulting to HCI0 and HCI1.
The test selects PIO for the controller and PIO for the target before
initialization; no `config.rs` edit is needed when switching tests. Roles,
identity, timing and DMA reservations remain board-configured. Connect the SCL
pins of those ports and their SDA pins at compatible voltage levels, isolated
from AST2700. The selected hardware bus numbers are printed at startup.

Firmware target: `//target/ast10x0/tests/peripherals/i3c_hci/bare_metal/loopback/pio:pio_pio`
(ELF target suffix `.elf`).

The test uses the configured target PID for discovery, validates its assigned
address and ENEC, then runs six rounds of eight-byte private write/read and
two-byte IBI (`ae 2b`). It checks both payloads and target completions. Six rounds
exercise DMA command-ring wraparound where DMA is selected. Target hardware
executes DAA and standard CCCs; software drains their notifications.

Waits are bounded polling iterations, not measured microseconds. Both HCI NVIC sources remain masked by default. All phases must succeed before `TEST_RESULT:PASS`; this loopback
does not use the separate MCTP DMA diagnostic's ENEC response bypass.

Protocol checks now use `I3cController` / `I3cTarget`. The shared lifecycle owns
board setup, discovery state and cleanup; tests do not manage DAT entries or
DMA rings. The selected transport, payloads and transfer ordering are retained.


## Target IRQ variant

Set `--//target/ast10x0/tests/peripherals/i3c_hci/bare_metal/loopback/pio:irq=true` on the
same firmware label. The controller still uses polling. The target drains
response/RX FIFOs in its ISR into 32 response slots and 1024 shared RX bytes.
After discovery/ENEC, eight GETBCR commands run without application target
polling. The test then checks all eight notifications in order and runs the
existing six private write/read/IBI rounds. Expect `IRQ BURST PASS` before
the round logs. The standalone FIFO-overflow diagnostic remains polling-only.

The IRQ variant has not been built, executed or hardware-validated. It is
intended to validate removal of the four-entry response FIFO service bottleneck.
Faults cancel pending operations; masking/unregistration covers returned
setup, exchange and cleanup failures.
