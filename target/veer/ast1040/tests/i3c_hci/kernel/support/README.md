# Shared SSMCU HCI test support

[lib.rs](lib.rs) centralizes the existing loopback board preparation, HyperRAM
mapping/reporting, DMA ring initialization, controller/target session setup,
failure snapshots and final board reset. Both loopback and external MCTP images
use it. Protocol exchange loops stay outside this library.

`with_board` owns the board and mapping until its callback returns, then attempts
cleanup even after preparation or protocol failure. Its unsafe contract requires
all session/ring handles and CPU buffer users to end before return, with no ISR
left registered. The runners keep those handles local and consume shutdown
results; failed stops retain driver reservations until board reset is confirmed.
This is unchanged from the original loopback lifecycle.

HCI remains polling-only. PIO does not initialize memory or DMA; DMA uses the
generic mapper supplied by the platform, with no HyperRAM addresses in test
exchange code. The board helper still owns HCI0/HCI1 together; external tests
start only the selected port's session.
