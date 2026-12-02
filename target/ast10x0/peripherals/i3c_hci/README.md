# I3C HCI public interface

Application code uses `I3cController` or `I3cTarget`. Board bring-up owns pins, clock/reset, cache/DMA mapping, role initialization and the core. Configured initialization calculates and programs PHY timing from the board settings. Use `I3cBusManagement` for topology changes so the active session retains correct address bookkeeping.

`api.rs` defines the public traits, device identity and events. `master.rs` implements the controller session; `target.rs` implements the target trait.

## Controller flow

1. Initialize a primary `I3cHciCore` with PIO or DMA selected and correct board timing.
2. Create `Controller::<_, N>::new(&mut core, scl_preset, yield_us)`. It applies the detected command format and initializes the selected transport. The mutable core borrow prevents another session being created through that core while this one is active.
3. Call `discover()`. The session owns its device table and DAT allocator. Repeated discovery preserves existing assignments and adds new targets.
4. Select a device with `device_by_pid`, `device_by_address`, or `devices()`.
5. Use `read`, `write`, `ccc_read`, `ccc_write`, `enable_ibi`, and `poll_event`. Applications never pass DAT indices or touch the ring.
6. Disable any enabled IBIs, then consume the session with `shutdown()`. Errors are returned explicitly; there is no fallible cleanup hidden in Drop.

For MCTP: enable IBI, wait for the target notification, validate MDB/optional PEC in the protocol layer, then promptly perform a private read. MCTP bytes and PEC policy do not belong in the HCI driver.

Hardware protocol tests under `tests/peripherals/i3c_hci` use the generic traits.
The two MCTP controller tests (`controller_pio` and `controller_dma`) use
`I3cController`. `mctp/target_dma` and `mctp/target_pio` share an
`I3cTarget` exchange with the chosen transport. Loopbacks use both traits; the CCC suite uses `I3cBusManagement`.
Board setup selects PIO/DMA and owns register diagnostics. Pure encoding and
FIFO-model tests intentionally exercise lower-level code. All four MCTP tests
echo the actual received bytes through the public traits, with protocol state
in the shared bare-metal helpers. The DMA controller test retains its ENEC
diagnostic bypass; normal driver response validation remains.

### Explicit bus management

`I3cBusManagement: I3cController` exposes non-address-changing broadcast CCCs,
`reset_addresses(None)` (broadcast RSTDAA), optional single-device legacy direct
RSTDAA, `set_address` (SETNEWDA), and `assign_static_address` (SETDASA for a known
unaddressed target). These operations belong to idle-bus setup/management, not
an active IBI exchange. Successful address changes update the session table;
use returned identities instead of old-address handles. SETDASA requires the
caller to know the target's actual static address and verified identity.

Generic raw CCC methods reject address-changing commands that would bypass
bookkeeping. After an uncertain address-changing failure the session enters RecoveryRequired: cached identities and ordinary traffic are blocked. A successful broadcast reset_addresses(None) restores known topology; if the command engine itself faulted, stop/reinitialize first. `read` and `ccc_read` reject responses clipped to the supplied buffer rather than
reporting a misleading length. Successful SETNEWDA moves the DAT entry and its
allocation to the new address; the old slot becomes available for later discovery.

`Controller::from_master` is for board lifecycle code that already owns a fresh,
undiscovered low-level master. It consumes that transport into a generic session.
Do not create multiple sessions over the same hardware. Normal applications
should use `from_configured_core`.

## Target flow

Board setup configures and enables `I3cHciTarget` with its chosen transport. Protocol code uses `I3cTarget` to queue data, queue/request an IBI, and poll completions. PIO and DMA IBI completions map to the same `TargetEvent::IbiComplete`. `ReadComplete.remaining` is the target TX response field, not the controller RX byte count.

Queue operations copy payloads into driver-owned DMA storage or hardware FIFO before returning. An IBI request is not completion; wait for the event before reusing the pending IBI operation. Queue order remains explicit, because the target's command FIFO order matters.

## Boundaries and current limits

- Board code owns IRQ/NVIC setup. Transfers are synchronous with selectable polling or runtime-supplied interrupt waiting. The driver has no kernel dependency; the [Pigweed kernel adapter](../../backend/i3c_hci/README.md) supplies thread waiting separately.
- A notification poll returns `None` when no event is ready; draining an event may perform bounded hardware polling. The controller poll preserves the caller's PIO signal-enable policy.
- DMA faults/timeouts retain their diagnostic string in `I3cHciError::Dma`. Runtime cancellation maps to I3cHciError::Cancelled.
- Raw address-changing CCCs are rejected. Use I3cBusManagement so address changes and cached device state remain coordinated.
- DMA payloads use variable-length, DWORD-aligned allocations from the reserved-SRAM budget assigned to each enabled DMA instance in `config::BUSES`. Controller transfers can use the available pool; concurrent target TX commands share it. Descriptor length and available contiguous SRAM bound each request, with no 64-byte per-transfer limit. Configured pools plus descriptor/IBI storage must fit the existing 128 KiB DMA region; a compile-time assertion enforces the driver budget. IBI receive capacity remains independently bounded by its chunk ring. `with_poll_budget` controls unsuccessful probes per phase in both transports. These are iteration budgets, not elapsed microseconds. PIO retains its existing yield hook; DMA retains tight polling.
- A completed transfer releases its payload allocation. Failed/timed-out controller submissions retain their allocation because DMA may still reference it. Stop and reinitialize the ring before reusing those slots. Caller buffers may be reused when the synchronous API returns, since hardware uses driver-owned SRAM.
- PIO and DMA retain separate FIFO/chunk consumption rules. Shared controller IBI status decoding lives in cmd.rs.
- With `from_board()` / `init_configured()`, `scl_hz` selects the command bank and generates PHY counters. Explicit low-level constructors still require BSP-provided timing matching their command rate.
- Existing low-level APIs remain for diagnostics and incremental migration. This refactor establishes the application boundary; it does not remove all register/debug code from the backend.

## Internal responsibilities

| Module | Responsibility |
| --- | --- |
| `api.rs` | Application controller/target traits and transport-independent events |
| `core.rs`, `config.rs`, `aspeed.rs` | Board configuration, initialization, logical roles and PHY timing |
| `master.rs` | Controller commands, shared transfer validation and discovered-device session |
| `target.rs` | Target configuration, queueing and fallible conversion to application events |
| `cmd.rs` | Controller/target descriptor encodings and response/IBI decoding |
| `ccc.rs` | CCC definitions, kept separate from descriptor encoding |
| `daa.rs`, `dat.rs`, `dct.rs` | Separate discovery, address-table and characteristic-table responsibilities |
| `transport.rs` | Exactly one active PIO or DMA transport per session |
| `completion.rs` | Polling/IRQ scheduling, deadlines, cancellation and shared event waiting |
| `pio.rs` | FIFO ordering, partial IBI assembly and target fault recovery |
| `dma.rs` | Descriptor progress, response acknowledgement and IBI chunk reclamation |
| `dma_memory.rs` | Sole owner of descriptor, IBI and payload storage and the live DMA claim |
| `irq.rs` | IRQ latching, source masking and optional target PIO FIFO draining |
| `registers.rs` | PAC access only |
| `diagnostics.rs` | Optional diagnostic formatting |

The Pigweed adapter remains outside the driver in `backend/i3c_hci`.
Both completion policies drive the same transport state machines. Shared event
waiting retains each caller's budget and yield behavior; it does not move FIFO
or DMA ownership into the scheduler.

`TargetResponse` is decoded in `cmd.rs` for both transports; the crate-root
export is unchanged. `TryFrom<HciTargetEvent> for TargetEvent` rejects failed
transmissions and keeps unsolicited DMA status and automatic CCC replies from
being mistaken for queued IBI/private-read completion.

DMA barriers, acknowledgement and pointer publication stay explicit at their
call sites. The memory claim is retained on failed shutdown. Controller, target
and paired V2 DAA completion remain separate state machines.

## Initialization role and wait boundary

DMA mode follows `core.init_mode()`: `init_primary()` selects controller transfers; `init_secondary()` and `init_target()` select target transfers. Plain `init()` does not choose a logical role, so DMA ring initialization rejects it. Role is recorded only after successful initialization. The bus number selects independent SRAM storage, never the role. Later controller-role handoff requires stopping/reconfiguring the ring; this change does not implement dynamic role switching.

Controller DMA follows descriptor publication → sampled event acknowledgement → DMA-idle probe → response-visibility probe → response dequeue. `progress_command` implements these phases; the selected completion adapter drives them. Both policies use the same probes, response processing and ownership guards. V2 DAA similarly separates pair publication, readiness observation, and completion/cancellation. PIO separates status readiness, waiting and response consumption. Target `poll_event` consumes an already-ready PIO response without entering the blocking response waiter.

Polling is the default wait policy. CompletionMode::Interrupt selects a registered runtime notification and deadline adapter, independent of PIO/DMA. The existing ISR owns latching; deferred consumers retain acknowledgment and buffer ownership. The separate Pigweed adapter supplies only notification, clock and waiting functions.

## Firmware bus configuration

`config.rs` is the firmware-owned board description, analogous to I3C nodes in DTS. Configure `BUSES[hardware_bus_number]` with:

- `enabled`, `role` (`Controller`, `Secondary`, or pure `Target`/slave), and default `io_mode` (`Pio` or `Dma`).
- Controller dynamic address, or target PID/BCR/DCR/static address through the role value.
- Requested SDR `scl_hz`, `TimingConfig`, data endianness and PIO timeout.
- Per-instance DMA TX/RX pool reservation, independent of selected transport; zero disables DMA and is required for disabled nodes.

The PAC contains slots 0 through 7. Enable only the seven instances actually present/available on your board, using their hardware numbers; an unavailable slot stays disabled. Defaults retain HCI0 controller and HCI1 secondary with DMA for existing diagnostics; other nodes are disabled. These are example firmware defaults, not fixed driver roles. Assign unique target identities appropriate to the board.

`CONTROLLER_BUS` and `TARGET_BUS` designate the board ports used by MCTP and loopback tests (HCI0 and HCI1 by default). Other enabled nodes do not affect that selection. Each test selects its PIO/DMA combination before initialization, retaining the board roles, identity and timing. No configuration edit is needed when switching tests.

Both Bazel driver libraries include `config.rs`. Edit that file and rebuild the application when ready. The former `dma_config.rs` aliases are removed; there is one source of configuration.

After BSP pin/clock/voltage/cache preparation, production code can initialize an enabled node and select its session:

```rust
let mut core = unsafe { I3cHciCore::from_board(bus_number, yield_us)? };
core.init_configured()?;
// For a Controller node:
let controller = Controller::<_, 8>::from_configured_core(&mut core, yield_us)?;
// For a Secondary or Target node instead:
let target = I3cHciTarget::from_configured_core(&mut core, yield_us)?;
```

`from_board()` uses the configured default transport. To select a different transport before initialization, use `I3cHciCore::from_board_with_io(bus_number, IoMode::Pio, yield_us)` (or `IoMode::Dma`). DMA selection requires a nonzero board reservation; PIO selection does not discard it. This constructor does not switch the transport of an active core.

The two session alternatives are mutually exclusive. The target constructor applies identity and preserves the configured Secondary/Target mode. Low-level constructors remain available to hardware tests with explicit initialization. DMA on those paths still requires an enabled DMA allocation in the firmware table.

DMA storage is compactly allocated for enabled nodes with a nonzero DMA reservation on any supported bus, independent of role and selected transport. Each instance has private descriptor storage, an IBI-data ring and an aligned TX/RX pool segment. Disabled and zero-budget nodes allocate none of these DMA resources. Selecting PIO on a DMA-capable node retains its static reservation, so another test image can select DMA without editing the board table. All seven board instances can be configured, but their combined DMA budgets must fit the board SRAM region (for example, seven 4 KiB payload budgets plus current ring storage fit 128 KiB). Descriptor strides remain hardware-reported and validated separately from payload budgets.

SCU/pinmux and physical wiring remain board responsibilities. DMA polling still uses its existing fixed budget. IRQ waiting is selected separately through the completion interface. Automatic secondary-to-active-controller handoff is not implemented.

### PHY timing

`BusConfig::timing` replaces the SDR4-copy workaround. `TimingConfig::automatic()` reads SCU300 HPLL parameters and SCU284's I3C divider without changing either register. BSP must finish clock setup first and keep that clock stable during operation. `input_clock_hz: Some(hz)` overrides detection for boards with a separately known PHY input clock; this is the peripheral input clock, not CPU Hz or desired SCL Hz. A disabled/reset PLL or an invalid rate is rejected rather than silently assuming a clock.

`scl_hz` requests 1..=12,500,000 Hz. Following ASPEED Zephyr's `vendor_aspeed.c`, initialization computes the SCL high/low counters from `ceil(input_hz / scl_hz) - 2`, uses the pure-I3C 40/60 split or mixed-bus 41 ns high-time calculation, and enforces the 60 ns minimum T-bit timing. Counter quantization means the physical rate can differ slightly from the request. It programs the selected SDR bank, SDR0 (including default/IBI timing), DDR timing, I2C FM/FMP defaults and open-drain/start/stop/hold timing before BUS_ENABLE. Programming these DDR counters does not add HDR transfer support. All 11-bit fields are range-checked before any PHY write.

`push_pull` and `open_drain` optionally provide `SclPeriods { high_ns, low_ns }`, equivalent to Zephyr's explicit DTS timing periods. Both periods must be nonzero. Explicit push-pull periods take precedence over the frequency-based counters; `scl_hz` still selects the command bank. `sda_tx_hold_ns: 0` selects the 10 ns default. `pure_i3c_bus` must be false when legacy I2C devices share the wires. `internal_pullup` is the ASPEED 0..7 encoding; zero leaves software pull-up override unchanged, matching Zephyr. PHY pull-up-enable initialization otherwise follows Zephyr.

For example, to retain a symmetric 1 MHz push-pull period instead of the calculated duty cycle:

```rust
scl_hz: 1_000_000,
timing: TimingConfig {
    push_pull: Some(SclPeriods { high_ns: 500, low_ns: 500 }),
    ..TimingConfig::automatic()
},
```

The default HCI0/HCI1 configuration uses automatic clock detection, a requested 1 MHz rate and calculated pure-I3C timing. Both ports use the same policy. DMA memory, descriptor/response ordering, IBI payload handling and the MCTP ENEC diagnostic bypass are independent of this timing setup.

Reference: [ASPEED Zephyr PHY timing](https://github.com/AspeedTech-BMC/zephyr/blob/aspeed-main-v3.7.0/drivers/i3c/mipi_hci/vendor_aspeed.c) and [AST10x0 G2 input clock calculation](https://github.com/AspeedTech-BMC/zephyr/blob/aspeed-main-v3.7.0/drivers/clock_control/clock_control_ast10x0_g2.c).

## Refactored responsibilities

- `master.rs`: application `Controller` session, device resolution, bus operations and a low-level executor retained for hardware diagnostics. `controller.rs` is removed. Repeated address/PID wrappers are replaced by resolving an `I3cDevice` through the session once.
- `cmd.rs`: pure V1/V2 encoding and rate selection. `ccc.rs`, `daa.rs`, `dat.rs`, and `dct.rs` remain separate. The device table now lives with DAT allocation.
- `transport.rs`: one selected PIO or DMA backend; attachment validates bus, role and controller format. Controller DMA is no longer restricted to HCI0. Target `with_dma` now returns `Result`.
- `completion.rs`: shared progress, polling and interrupt waiting. Polling progress resets the per-stage attempt budget; interrupt waits use a fixed monotonic deadline with timed rechecks for phases lacking a guaranteed IRQ.
- `dma_memory.rs`: aligned storage, hardware-reported stride checks, address mapping and exclusive per-bus memory claims. Duplicate ring initialization is rejected before MMIO changes. Claims release on drop only after a confirmed stop; dropping a live or failed-to-stop ring retains its reservation. SRAM layout and identity bus mapping are unchanged.
- `registers.rs`: PAC access only, including raw DWORD access to dynamic table windows not represented as PAC arrays. `aspeed.rs` owns vendor setup sequences. `diagnostics.rs` owns opt-in register dump formatting.
- `error.rs`: typed DMA timeout versus fault classification; no message-string comparisons decide recovery.

Ordinary PIO private/CCC transfers and DMA commands use nonblocking progress functions under the selected synchronous completion adapter. V2 DAA retains its paired publication and special terminal-NACK cleanup. Target command encoding, IBI chunk reclamation, DMA barriers, ACK-before-response order, and target TX length interpretation are retained.

PIO controller event polling consumes only an available segment and does not wait for a later one. Keep the same output buffer until a complete event is returned. Both transports retain raw IBI metadata until controller event classification. Existing IRQ event latches can feed DMA completion without losing status already acknowledged by the ISR; the separate Pigweed adapter and kernel IRQ test now provide blocking waits and guarded NVIC dispatch.

Call `shutdown()` for both controller and target sessions. Loopback cleanup now stops both DMA sides before releasing their storage. Explicit reset/recovery remains necessary after a failed shutdown; a successful response alone does not authorize reusing an outstanding DMA buffer.

The MCTP DMA test's ENEC diagnostic response bypass remains in the test. The production completion path still checks response visibility, TID and status. This refactor has been source-reviewed and formatted only: no compilation, tests or hardware runs were performed.

### Cleanup and ownership review

Sessions borrow their core/register lifetime; loopback callbacks return no borrowed
session. The ISR context owns an MMIO facade, not a reference to a stack session.
Board code enables NVIC delivery only after the transport and event subscription
are ready, and masks it before session shutdown. It then disables global signals
and unregisters its ISR context on success and returned failures.

Target shutdown always runs target disable, including a failed DMA stop. Global
signal/NVIC masking is still the board layer's responsibility. If target creation
fails and its cleanup also fails, the constructor reports that combined condition
instead of hiding the stop failure. Static DMA memory is released only after the
existing stop path confirms idle; a stop failure retains the reservation.

These guarantees cover returned errors. Panic/abort does not unwind or run cleanup.
No additional reset or FIFO/ACK sequence was introduced by this review.

## Scheduling and ownership

The internal Operation::advance method performs hardware progress without
scheduling. Polling owns the unsuccessful-probe budget and invokes the PIO yield
hook. Interrupt completion arms notification before probing, rearms relevant
sources, probes again and waits with a deadline. No kernel primitive is imported.
Regular commands borrow their engine exclusively; PIO guards also borrow caller
buffers. V2 paired DAA and recovery retain their specialized sequences.

Controller PIO/DMA ISRs latch and mask I/O sources; deferred consumers own W1C,
response consumption and DMA memory reclamation. The PIO target drain ISR is
deliberately different: it drains response/RX FIFO data into static storage
immediately to protect discovery bursts. It never accesses caller buffers.
Notification runs after publishing data and leaving the driver's critical section.

ASPEED private interrupts use a separate source latch: the ISR samples private
status, saves it, acknowledges that sampled W1C mask, then renews the aggregator.
`take_vendor_status()` retains its existing summary-bit meaning;
`take_private_status()` returns the underlying private source bits. This does
not acknowledge DMA/PIO status or consume response/IBI data.

IRQ diagnostics are opt-in through `IsrEvents::set_diagnostics_enabled(true)`.
`diagnostics()` copies the latest entry and hardware-service-exit snapshots
plus cumulative entry/service/dispatch-exit counts. Snapshots read only status
and enable registers. `IrqDiagnostics::trace()` formats the saved copy in task
context, after the lock is released. Dispatch-exit increments after the waiter
notification returns; it does not represent Cortex-M exception return. Clearing
or unregistering the ISR disables capture and discards the snapshots. Capture
does not consume any event latch or change interrupt masks.

Cancelled/failed controller commands block new submissions until recovery or
reinitialization; live DMA storage stays reserved. Interrupted DAA recovery also
retains the fault latch. IBI draining remains available for the ENEC diagnostic
response bypass. A cancelled event wait alone does not cancel queued target TX.

discard_partial_ibi() abandons a partially copied PIO notification. Repeated
calls drain at most one available segment each, without resetting shared FIFOs.
Once it returns true, a different output buffer may receive the next notification.
An untouched event is never discarded by this operation. DMA has not copied a
partial event, so it returns true and leaves that event queued in SRAM.

Controller and target sessions share transport shutdown. Callers still mask the
board/global interrupt path first; target disable runs even if DMA stop fails.
Explicit shutdown reports failures; Drop never releases storage still owned by
hardware. Raw constructors remain for board bring-up and diagnostics, with
exclusive hardware ownership required; applications use configured-core sessions.

daa.rs owns V1/V2 discovery orchestration; DAT/DCT modules remain separate.
diagnostics.rs owns ring dumps and the legacy expected-payload comparison helper.
registers.rs remains PAC access only. DMA timeouts retain their phase text in
I3cHciError::Dma(DmaError::Timeout(...)).

Regression cases cover pointer-field preservation/wrap, operation guard
cancellation, uncertain topology and partial-IBI discard. They were added but
not compiled or executed; validation for this change is source review and
formatting only.

## Refactor error-path review

PIO paired commands and commands without responses now retain the recovery
latch if a sequence fails after it starts. Oversized controller reads drain
their complete advertised RX payload before reporting NoSpace. DAA assignment
counts and write residual counts never cause controller RX FIFO reads.

An interrupted PIO IBI payload drain requires controller recovery: subsequent
poll/discard calls cannot reinterpret the uncertain payload tail as a status.
Normal partial-IBI discard remains nonblocking and preserves the next event.
The host FIFO-model cases cover these failures alongside the existing IBI cases.
These additional cases have not been built or executed.

## IRQ latch review

PIO FIFO readiness is sampled live. A latched RESP_READY, TX/RX threshold or IBI
threshold is only a wakeup hint; it cannot authorize FIFO access later.
Latched and live error bits are checked together before accepting readiness.
A response with a terminal DAA NACK still takes precedence over TRANSFER_ERR.

PIO/DMA ISRs latch status and save/mask I/O signal enables. They do not clear
I/O W1C bits: the deferred engine acknowledges those once at its existing
completion/IBI boundary. Snapshot and acknowledgement helpers serialize with
the ISR, and rearming restores saved subscriptions instead of replacing the
IBI mask with a command-only mask. Core IRQ acknowledgement remains in the ISR;
core/vendor latches remain available to integration diagnostics.

Target PIO polling uses the same latch-aware response path and rearms after RX
draining, including a fully drained NoSpace result. The raw PIO IBI-segment API
also restores IRQ delivery after successful draining or output overflow. I3cHciTarget::with_irq_events subscribes to a pre-registered bus latch,
matching the controller API. Registration rejects a mismatched bus/context.
Shutdown masks DMA ring signaling as well as core/PIO signals. Board code still
masks NVIC before shutdown and unregisters after the session stops.

The runtime-neutral notification/wait interface is implemented; a concrete
Pigweed adapter remains separate integration work. Idle/writeback/pointer
visibility uses timed rechecks without requiring a second IRQ. Neither the new
wait adapter nor its regression cases have been built or run on hardware.

## Kernel-independent completion integration

Existing standalone hardware tests keep their current completion policy. In
particular, target_pio still defaults to its working FIFO-draining ISR; enabling
that ISR does not select a scheduler or change transfer completion policy.

The driver now exposes CompletionWait, InterruptCompletion, and CompletionMode
for runtime adapters. The [Pigweed adapter](../../backend/i3c_hci/README.md) implements this contract without adding a kernel dependency to the peripheral crate.

Integration order (with the bus NVIC interrupt masked):

1. Provide one static CompletionWait implementation per bus. It needs an
   ISR-safe, sticky notification, a monotonic microsecond clock, and an absolute
   deadline wait. Cancellation must remain set across prepare() and wake the
   waiter. prepare() must never discard notifications arriving afterward.
2. Register the usual core.isr_ctx() after adding
   .with_completion_waiter(&WAITER). Retain existing global/I/O signal setup.
3. For PIO targets, retain enable_pio_irq(&STATIC_QUEUE) so responses/RX are
   drained immediately in the ISR while the task sleeps. A deferred task alone
   cannot protect the four-entry hardware response FIFO during discovery.
4. Create InterruptCompletion::new(bus, &WAITER, timeout_us, recheck_us) and
   select CompletionMode::Interrupt(completion) through the generic
   I3cController::set_completion_mode or I3cTarget::set_completion_mode API.
5. Unmask the bus interrupt. Existing private/CCC/discovery/target queue calls
   use the selected policy. wait_event() waits for one application event;
   poll_event() remains nonblocking. Drain buffered events until None.
6. On teardown, cancel/wake and join the bus owner first, then mask interrupts,
   stop the session, and unregister its ISR. Unregistration invalidates old
   completion tokens and notifies their waiter. Static waiter storage must
   outlive any already-dispatched callback. Never replace a live bus session.

The waiting task arms notification before probing, arms phase-specific hardware
sources, then probes again before blocking. IRQs are hints; only hardware/queue
state establishes completion. DMA writeback/idle, partial event assembly, and
recovery use bounded timer rechecks because no further IRQ is guaranteed.
Interrupt timeouts are elapsed microseconds per wait/operation; legacy polling
budgets remain iteration counts. Multi-command calls can contain several waits.

Timeout/cancellation does not imply hardware stopped. Pending controller
operations retain their existing fault/ownership guards; DMA SRAM is not
reused until explicit stop succeeds. A cancelled target event wait leaves
queued TX/IBI owned by hardware: resume event handling or shut down. After
a cancelled/expired PIO IBI receive, retain its buffer or complete
discard_partial_ibi() before reuse.

Startup and DMA shutdown retain bounded polling because IRQ delivery may be
disabled there. The ENEC diagnostic response bypass, descriptor layouts,
response acknowledgment/OP1 ordering and IBI payload handling are unchanged.

The new completion race/cancellation tests are in the driver's existing
completion.rs test module. They do not require an RTOS. The separate
[kernel IRQ image](../../tests/peripherals/i3c_hci/kernel/loopback/irq/README.md)
exercises real Pigweed blocking, cancellation, deadlines and I3C traffic.
Use CompletionMode::Polling to return to polling while retaining an existing
target drain ISR.

## AST1040 SSMCU polling bring-up

The [SSMCU platform](../../../veer/ast1040/README.md) compiles this same driver
against a separately selected PAC with the existing register API and SSMCU
addresses: HCI0 `0x34c20000`, HCI1 `0x34c21000`, SCU `0x34c02000`.
CM4 continues using its existing PAC. Register pointers come from the selected
PAC; no runtime address translation or Caliptra internal I3C driver is used.

The private CPU synchronization layer preserves CM4's DSB instructions and
native atomic latches. RV32 uses I/O/memory fences and, when native atomics are
unavailable, the runtime's nesting-safe critical section. Each port must have
one CPU owner.

The new kernel-booted loopback explicitly selects PIO with polling completion.
Its `ssmcu-pio` build feature reserves no DMA storage; CM4's board defaults and
DMA budgets remain unchanged. The SSMCU PAC revision is still pending, so the
new image is source-only until that dependency is supplied and validated.

HCI IRQ routing and DMA memory mapping remain separate work. Do not reuse CM4's
DMA reservation by changing its address prefix. The SSMCU image belongs in the
authenticated SSMCU runtime slot, not the CM4 PLDM payload. Existing CM4 tests
and the MCTP ENEC response bypass retain their behavior.
