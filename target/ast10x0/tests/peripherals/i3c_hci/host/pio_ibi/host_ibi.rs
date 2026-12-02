// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

//! Host regression tests exercising production PIO transfers and IBI with a G7 FIFO model.
//! Run: rustc --edition 2024 --test host_ibi.rs -o /tmp/hci-ibi-tests && /tmp/hci-ibi-tests
#![allow(dead_code)]

// Production PIO uses a critical section when restoring its IRQ signal policy.
// This model has thread-local latches, per-test registers and no concurrent ISR;
// the shim only preserves that call boundary, not real interrupt exclusion.
extern crate self as critical_section;
pub fn with<R>(f: impl FnOnce(()) -> R) -> R {
    f(())
}

#[path = "../../../../../peripherals/i3c_hci/cmd.rs"]
mod cmd;
#[path = "../../../../../peripherals/i3c_hci/completion.rs"]
mod completion;
#[path = "../../../../../peripherals/i3c_hci/constants.rs"]
mod constants;
#[path = "../../../../../peripherals/i3c_hci/cpu.rs"]
mod cpu;
#[path = "../../../../../peripherals/i3c_hci/error.rs"]
mod error;
#[path = "../../../../../peripherals/i3c_hci/pio.rs"]
mod pio;

// Minimal master types for this standalone FIFO model. All transfer fixtures
// below are valid encoder outputs. Production validation lives in master.rs
// and is covered by driver_logic; this model tests FIFO/progress/error behavior.
mod master {
    pub struct HciTransfer<'a> {
        pub command: super::cmd::HciCommand,
        pub tx: &'a [u8],
        pub rx: &'a mut [u8],
    }
    pub struct HciTransferResult {
        pub response: super::cmd::HciResponse,
        pub rx_len: usize,
    }
    pub fn validate_transfer(_: &HciTransfer<'_>) -> super::error::Result<()> {
        Ok(())
    }
}

mod irq {
    // This model exercises polling and latch-only delivery. IRQ queue/drain
    // coverage lives in production irq.rs and the opt-in PIO loopback test.
    // This FIFO model does not register a runtime completion waiter.
    pub(crate) fn completion_generation(
        _: usize,
        _: &'static dyn super::completion::CompletionWait,
    ) -> Option<u32> {
        None
    }
    pub struct PioTargetIrqQueue<const N: usize, const B: usize>;
    pub struct TargetIrqHandle;
    impl TargetIrqHandle {
        pub fn attach<const N: usize, const B: usize>(
            _: usize,
            _: &'static PioTargetIrqQueue<N, B>,
        ) -> super::error::Result<Self> {
            Err(super::error::I3cHciError::Unsupported)
        }
        pub fn fault(&self) -> super::error::Result<Option<super::error::I3cHciError>> {
            unreachable!("IRQ drain not registered in this polling model")
        }
        pub fn pop(
            &self,
            _: &mut [u8],
        ) -> super::error::Result<Option<(super::pio::TargetResponse, bool)>> {
            unreachable!("IRQ drain not registered in this polling model")
        }
        pub fn reset(&self, _: bool) {
            unreachable!("IRQ drain not registered in this polling model")
        }
    }
    use std::cell::Cell;
    std::thread_local! {
        static LATCH: Cell<u32> = const { Cell::new(0) };
        static MASKED: Cell<u32> = const { Cell::new(0) };
        static CORE_LATCH: Cell<u32> = const { Cell::new(0) };
        static CORE_MASKED: Cell<u32> = const { Cell::new(0) };
    }
    pub fn reset() {
        LATCH.set(0);
        MASKED.set(0);
        CORE_LATCH.set(0);
        CORE_MASKED.set(0);
    }
    pub fn inject(status: u32, masked: u32) {
        LATCH.set(LATCH.get() | status);
        MASKED.set(MASKED.get() | masked);
    }
    pub fn inject_core(status: u32) {
        CORE_LATCH.set(CORE_LATCH.get() | status);
    }
    pub fn mask_core(signals: u32) {
        CORE_MASKED.set(CORE_MASKED.get() | signals);
    }
    pub fn pending_core() -> u32 {
        CORE_LATCH.get()
    }
    pub struct IsrEvents;
    impl IsrEvents {
        pub fn take_io_status(&self) -> u32 {
            LATCH.replace(0)
        }
        pub fn snapshot_io_status(&self, read: impl FnOnce() -> u32) -> (u32, u32) {
            (read(), self.take_io_status())
        }
        pub fn snapshot_core_status(&self, mask: u32, read: impl FnOnce() -> u32) -> (u32, u32) {
            let live = read() & mask;
            let latched = CORE_LATCH.get() & mask;
            CORE_LATCH.set(CORE_LATCH.get() & !mask);
            (live, latched)
        }
        pub fn quiesce_core_signals<T>(&self, quiesce: impl FnOnce(u32) -> T) -> T {
            quiesce(CORE_MASKED.replace(0))
        }
        pub fn quiesce_io_signals<T>(&self, quiesce: impl FnOnce(u32) -> T) -> T {
            quiesce(MASKED.replace(0))
        }
        pub fn ack_io_status(&self, mask: u32, acknowledge: impl FnOnce()) {
            acknowledge();
            LATCH.set(LATCH.get() & !mask);
        }
        pub fn rearm_io_signals(&self, rearm: impl FnOnce(u32)) {
            rearm(MASKED.replace(0));
        }
    }
    static EVENTS: IsrEvents = IsrEvents;
    pub fn isr_events(bus: usize) -> Option<&'static IsrEvents> {
        (bus == 0).then_some(&EVENTS)
    }
}

mod registers {
    use std::{
        cell::{Cell, RefCell},
        collections::VecDeque,
    };
    pub struct I3cHciRegisters {
        words: RefCell<VecDeque<(bool, u32)>>,
        signal_enable: Cell<u32>,
        status_enable: Cell<u32>,
        pub status: Cell<u32>,
        pub hc: Cell<u32>,
        pub core_status: Cell<u32>,
        pub core_signals: Cell<u32>,
        pub cap_ctrl: Cell<u32>,
        pub queue_ptr0: Cell<u32>,
        pub queue_ptr1: Cell<u32>,
        pub reset: Cell<u32>,
        pub hold_reset: Cell<bool>,
        pub hold_resume: Cell<bool>,
        pub commands: RefCell<Vec<u32>>,
        pub actions: RefCell<Vec<(&'static str, u32)>>,
        pub ibi_reads_until_error: Cell<Option<usize>>,
        pub commands_written: Cell<usize>,
        pub tx_words_written: Cell<usize>,
        pub tx_words: RefCell<Vec<u32>>,
        pub responses: RefCell<VecDeque<u32>>,
        pub rx_words: RefCell<VecDeque<u32>>,
    }
    impl I3cHciRegisters {
        pub fn new(words: Vec<(bool, u32)>) -> Self {
            super::irq::reset();
            Self {
                words: RefCell::new(words.into()),
                signal_enable: Cell::new(0),
                status_enable: Cell::new(0),
                status: Cell::new(0),
                hc: Cell::new(0),
                core_status: Cell::new(0),
                core_signals: Cell::new(0),
                cap_ctrl: Cell::new(0),
                queue_ptr0: Cell::new(0),
                queue_ptr1: Cell::new(0),
                reset: Cell::new(0),
                hold_reset: Cell::new(false),
                hold_resume: Cell::new(false),
                commands: RefCell::new(Vec::new()),
                actions: RefCell::new(Vec::new()),
                ibi_reads_until_error: Cell::new(None),
                commands_written: Cell::new(0),
                tx_words_written: Cell::new(0),
                tx_words: RefCell::new(Vec::new()),
                responses: RefCell::new(VecDeque::new()),
                rx_words: RefCell::new(VecDeque::new()),
            }
        }
        pub fn append(&self, words: Vec<(bool, u32)>) {
            self.words.borrow_mut().extend(words);
        }
        pub fn empty(&self) -> bool {
            self.words.borrow().is_empty()
        }
        pub fn pio_intr_status(&self) -> u32 {
            // G7: payload availability must NOT assert STATUS_THLD.
            let mut status = self.status.get();
            if self.ibi_reads_until_error.get() == Some(0) {
                status |= super::pio::STAT_TRANSFER_ERR;
            }
            if self.words.borrow().front().is_some_and(|entry| entry.0) {
                status |= super::pio::STAT_IBI_STATUS_THLD;
            }
            if !self.responses.borrow().is_empty() {
                status |= super::pio::STAT_RESP_READY;
            }
            status
        }
        pub fn pio_ibi_port(&self) -> u32 {
            if let Some(remaining) = self.ibi_reads_until_error.get() {
                self.ibi_reads_until_error
                    .set(Some(remaining.saturating_sub(1)));
            }
            self.words
                .borrow_mut()
                .pop_front()
                .expect("IBI FIFO underflow")
                .1
        }
        pub fn trace_transfer_state(&self, _: &str, _: fn(core::fmt::Arguments<'_>)) {}
        pub fn trace_target_state(&self, _: fn(core::fmt::Arguments<'_>)) {}
        pub fn bus(&self) -> u8 {
            0
        }
        pub fn aspeed_queue_pointers(&self) -> u32 {
            self.queue_ptr0.get()
        }
        pub fn aspeed_rx_queue_pointers(&self) -> u32 {
            self.queue_ptr1.get()
        }
        pub fn aspeed_slave_cap_ctrl(&self) -> u32 {
            self.cap_ctrl.get()
        }
        pub fn write_aspeed_slave_cap_ctrl(&self, value: u32) {
            self.cap_ctrl.set(value);
        }
        pub fn pio_response_queue_port(&self) -> u32 {
            self.responses
                .borrow_mut()
                .pop_front()
                .expect("unexpected response read")
        }
        pub fn pio_rx_data_port(&self) -> u32 {
            self.rx_words
                .borrow_mut()
                .pop_front()
                .expect("unexpected RX read")
        }
        pub fn hc_control(&self) -> u32 {
            self.hc.get()
        }
        pub fn intr_status(&self) -> u32 {
            self.core_status.get()
        }
        pub fn write_intr_status(&self, mask: u32) {
            self.actions.borrow_mut().push(("ack_core", mask));
            self.core_status.set(self.core_status.get() & !mask);
        }
        pub fn intr_signal_enable(&self) -> u32 {
            self.core_signals.get()
        }
        pub fn write_intr_signal_enable(&self, mask: u32) {
            self.actions.borrow_mut().push(("core_signals", mask));
            self.core_signals.set(mask);
        }
        pub fn pio_intr_signal_enable(&self) -> u32 {
            self.signal_enable.get()
        }
        pub fn pio_intr_status_enable(&self) -> u32 {
            self.status_enable.get()
        }
        pub fn write_pio_intr_status_enable(&self, mask: u32) {
            self.status_enable.set(mask);
        }
        pub fn pio_queue_size(&self) -> u32 {
            0x04042004 // G7: four response entries.
        }
        pub fn pio_queue_thld_ctrl(&self) -> u32 {
            0
        }
        pub fn present_state(&self) -> u32 {
            0
        }
        pub fn reset_control(&self) -> u32 {
            self.reset.get()
        }
        pub fn set_hc_control(&self, mask: u32) {
            self.write_hc_control(self.hc.get() | mask);
        }
        pub fn write_hc_control(&self, value: u32) {
            self.actions.borrow_mut().push(("hc", value));
            let value = if self.hold_resume.get() {
                value
            } else {
                value & !super::constants::HC_CONTROL_RESUME
            };
            self.hc.set(value);
        }
        pub fn write_pio_command_queue_port(&self, word: u32) {
            self.commands_written.set(self.commands_written.get() + 1);
            self.commands.borrow_mut().push(word);
        }
        pub fn write_pio_tx_data_port(&self, word: u32) {
            self.tx_words_written.set(self.tx_words_written.get() + 1);
            self.tx_words.borrow_mut().push(word);
        }
        pub fn write_pio_intr_signal_enable(&self, mask: u32) {
            self.actions.borrow_mut().push(("pio_signals", mask));
            self.signal_enable.set(mask);
        }
        pub fn write_pio_intr_status(&self, mask: u32) {
            self.actions.borrow_mut().push(("ack_pio", mask));
            self.status.set(self.status.get() & !mask);
            if mask & super::pio::STAT_TRANSFER_ERR != 0 {
                self.ibi_reads_until_error.set(None);
            }
        }
        pub fn write_reset_control(&self, mask: u32) {
            use super::constants::*;
            self.actions.borrow_mut().push(("reset", mask));
            self.queue_ptr0.set(0);
            self.queue_ptr1.set(0);
            if mask & CMD_QUEUE_RST != 0 {
                self.commands.borrow_mut().clear();
            }
            if mask & RESP_QUEUE_RST != 0 {
                self.responses.borrow_mut().clear();
            }
            if mask & TX_FIFO_RST != 0 {
                self.tx_words.borrow_mut().clear();
            }
            if mask & RX_FIFO_RST != 0 {
                self.rx_words.borrow_mut().clear();
            }
            if mask & IBI_QUEUE_RST != 0 {
                self.words.borrow_mut().clear();
            }
            self.reset.set(if self.hold_reset.get() { mask } else { 0 });
        }
    }
}

fn segment(words: &mut Vec<(bool, u32)>, addr: u8, last: bool, error: bool, data: &[u8]) {
    words.push((
        true,
        ((addr as u32) << 9)
            | (1 << 8)
            | ((last as u32) << 24)
            | ((error as u32) << 30)
            | data.len() as u32,
    ));
    for chunk in data.chunks(4) {
        words.push((false, pio::word_from_bytes(chunk)));
    }
}

#[test]
fn short_notification_reads_payload_after_status_bit_clears() {
    let mut words = vec![];
    segment(&mut words, 9, true, false, &[0xae, 0x12]);
    let regs = registers::I3cHciRegisters::new(words);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {}).with_poll_budget(3);
    let mut payload = [0; 8];
    let (status, len) = driver.next_ibi(&mut payload).unwrap();
    assert!(status.last);
    assert_eq!(len, 2);
    assert_eq!(&payload[..len], &[0xae, 0x12]);
    assert!(regs.empty());
}

#[test]
fn assembles_segments_without_copying_word_padding() {
    let mut words = vec![];
    segment(&mut words, 9, false, false, &[1, 2, 3]);
    segment(&mut words, 9, true, false, &[4, 5, 6, 7, 8]);
    let regs = registers::I3cHciRegisters::new(words);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {});
    let mut payload = [0; 8];
    let (status, len) = driver.next_ibi(&mut payload).unwrap();
    assert_eq!(status.data_len, 5); // Final descriptor remains unmodified.
    assert_eq!(len, 8);
    assert_eq!(payload, [1, 2, 3, 4, 5, 6, 7, 8]);
    assert!(regs.empty());
}

#[test]
fn overflow_drains_all_segments_and_preserves_next_event() {
    let mut words = vec![];
    segment(&mut words, 9, false, false, &[1, 2, 3, 4, 5]);
    segment(&mut words, 9, true, false, &[6, 7]);
    segment(&mut words, 9, true, false, &[0xae]);
    let regs = registers::I3cHciRegisters::new(words);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {});
    let mut payload = [0; 2];
    assert_eq!(
        driver.next_ibi(&mut payload),
        Err(error::I3cHciError::NoSpace)
    );
    assert_eq!(driver.next_ibi(&mut payload).unwrap().1, 1);
    assert_eq!(payload[0], 0xae);
    assert!(regs.empty());
}

#[test]
fn nonfinal_error_is_not_hidden_by_successful_final_status() {
    let mut words = vec![];
    segment(&mut words, 9, false, true, &[1]);
    segment(&mut words, 9, true, false, &[2]);
    let regs = registers::I3cHciRegisters::new(words);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {});
    assert!(matches!(
        driver.next_ibi(&mut [0; 8]),
        Err(error::I3cHciError::TransferStatus(_))
    ));
    assert!(regs.empty());
}

#[test]
fn changed_source_is_rejected() {
    let mut words = vec![];
    segment(&mut words, 9, false, false, &[1]);
    segment(&mut words, 10, true, false, &[2]);
    let regs = registers::I3cHciRegisters::new(words);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {});
    assert!(matches!(
        driver.next_ibi(&mut [0; 8]),
        Err(error::I3cHciError::TransferStatus(_))
    ));
}

#[test]
fn incomplete_transaction_never_returns_success() {
    let mut words = vec![];
    segment(&mut words, 9, false, false, &[0xae]);
    let regs = registers::I3cHciRegisters::new(words);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {}).with_poll_budget(3);
    assert_eq!(
        driver.next_ibi(&mut [0; 8]),
        Err(error::I3cHciError::Timeout)
    );
}

#[test]
fn hotjoin_without_last_bit_does_not_wait_for_another_descriptor() {
    let regs = registers::I3cHciRegisters::new(vec![(true, 2 << 9)]);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {});
    let (status, len) = driver.next_ibi(&mut []).unwrap();
    assert!(!status.read);
    assert_eq!(status.target_addr, 2);
    assert_eq!(len, 0);
}

#[test]
fn reported_hardware_error_41001304_is_rejected_after_draining() {
    let mut words = vec![];
    segment(&mut words, 9, false, false, &[0xff; 64]);
    segment(&mut words, 9, true, true, &[0xff; 4]);
    let regs = registers::I3cHciRegisters::new(words);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {});
    assert_eq!(
        driver.next_ibi(&mut [0; 128]),
        Err(error::I3cHciError::TransferStatus(0x41001304))
    );
    assert!(regs.empty());
}

#[test]
fn poll_ibi_returns_between_segments_without_yielding() {
    let mut words = vec![];
    segment(&mut words, 9, false, false, &[0xae]);
    segment(&mut words, 9, true, false, &[0x2b]);
    let regs = registers::I3cHciRegisters::new(words);
    let mut driver = pio::I3cHciPio::new(&regs, |_| panic!("poll must not wait"));
    let mut payload = [0; 2];
    assert!(driver.poll_ibi(&mut payload).unwrap().is_none());
    assert_eq!(payload[0], 0xae);
    assert_eq!(driver.poll_ibi(&mut payload).unwrap().unwrap().1, 2);
    assert_eq!(payload, [0xae, 0x2b]);
    assert!(regs.empty());
}

#[test]
fn segmented_wait_budget_resets_after_progress() {
    let mut words = vec![];
    segment(&mut words, 9, false, false, &[0xae]);
    let regs = registers::I3cHciRegisters::new(words);
    let mut yields = 0;
    let mut driver = pio::I3cHciPio::new(&regs, |_| {
        yields += 1;
        let mut tail = vec![];
        segment(&mut tail, 9, true, false, &[0x2b]);
        regs.append(tail);
    })
    .with_poll_budget(2);
    let mut payload = [0; 2];
    assert_eq!(driver.next_ibi(&mut payload).unwrap().1, 2);
    drop(driver);
    assert_eq!(yields, 1);
    assert_eq!(payload, [0xae, 0x2b]);
    assert!(regs.empty());
}

#[test]
fn partial_poll_rejects_buffer_changes_without_consuming_tail() {
    let mut words = vec![];
    segment(&mut words, 9, false, false, &[0xae]);
    segment(&mut words, 9, true, false, &[0x2b]);
    let regs = registers::I3cHciRegisters::new(words);
    let mut driver = pio::I3cHciPio::new(&regs, |_| panic!("poll must not wait"));
    let mut payload = [0; 2];
    let mut other = [0; 2];
    assert!(driver.poll_ibi(&mut payload).unwrap().is_none());
    assert_eq!(
        driver.poll_ibi(&mut other),
        Err(error::I3cHciError::InvalidArgs)
    );
    assert!(!regs.empty());
    assert_eq!(driver.poll_ibi(&mut payload).unwrap().unwrap().1, 2);
    assert_eq!(payload, [0xae, 0x2b]);
}

#[test]
fn polling_drains_overflow_then_accepts_next_notification() {
    let mut words = vec![];
    segment(&mut words, 9, false, false, &[1, 2, 3]);
    segment(&mut words, 9, true, false, &[4]);
    segment(&mut words, 9, true, false, &[0xae, 0x2b]);
    let regs = registers::I3cHciRegisters::new(words);
    let mut driver = pio::I3cHciPio::new(&regs, |_| panic!("poll must not wait"));
    let mut payload = [0; 2];
    assert!(driver.poll_ibi(&mut payload).unwrap().is_none());
    assert_eq!(
        driver.poll_ibi(&mut payload),
        Err(error::I3cHciError::NoSpace)
    );
    assert_eq!(driver.poll_ibi(&mut payload).unwrap().unwrap().1, 2);
    assert_eq!(payload, [0xae, 0x2b]);
    assert!(regs.empty());
}

#[test]
fn deferred_ibi_rearms_each_segment_only_when_irq_delivery_selected() {
    for use_irq in [false, true] {
        let mut words = vec![];
        segment(&mut words, 9, false, false, &[0xae]);
        segment(&mut words, 9, true, false, &[0x2b]);
        let regs = registers::I3cHciRegisters::new(words);
        let driver = pio::I3cHciPio::new(&regs, |_| panic!("poll must not wait"));
        let mut driver = if use_irq {
            driver.with_irq_events(0)
        } else {
            driver
        };
        let mut payload = [0; 2];
        for complete in [false, true] {
            regs.write_pio_intr_signal_enable(0); // Model ISR masking the source.
            assert_eq!(driver.poll_ibi(&mut payload).unwrap().is_some(), complete);
            let expected = if use_irq {
                pio::STAT_IBI_STATUS_THLD | pio::STAT_ALL_ERRORS
            } else {
                0
            };
            assert_eq!(regs.pio_intr_signal_enable(), expected);
        }
        assert_eq!(payload, [0xae, 0x2b]);
    }
}

#[test]
fn discard_partial_ibi_waits_for_tail_and_preserves_next_event() {
    let mut words = vec![];
    segment(&mut words, 9, false, false, &[1, 2, 3]);
    let regs = registers::I3cHciRegisters::new(words);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {});
    let mut original = [0; 8];
    assert!(driver.poll_ibi(&mut original).unwrap().is_none());
    assert!(!driver.discard_partial_ibi().unwrap());
    let mut tail = vec![];
    segment(&mut tail, 9, true, false, &[4, 5]);
    segment(&mut tail, 9, true, false, &[0xae, 0x2b]);
    regs.append(tail);
    assert!(driver.discard_partial_ibi().unwrap());
    let mut replacement = [0; 2];
    assert_eq!(driver.poll_ibi(&mut replacement).unwrap().unwrap().1, 2);
    assert_eq!(replacement, [0xae, 0x2b]);
    assert_eq!(&original[..3], &[1, 2, 3]);
    assert!(regs.empty());
}

#[test]
fn discard_without_partial_event_does_not_pop_queued_notification() {
    let mut words = vec![];
    segment(&mut words, 9, true, false, &[0xae]);
    let regs = registers::I3cHciRegisters::new(words);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {});
    assert!(driver.discard_partial_ibi().unwrap());
    let mut payload = [0; 1];
    assert_eq!(driver.poll_ibi(&mut payload).unwrap().unwrap().1, 1);
    assert_eq!(payload, [0xae]);
}

#[test]
fn oversized_controller_response_drains_full_rx_before_error() {
    let regs = registers::I3cHciRegisters::new(vec![]);
    regs.status.set(pio::STAT_CMD_QUEUE_READY);
    regs.responses.borrow_mut().push_back(0x01000008);
    regs.rx_words.borrow_mut().extend([0x04030201, 0x08070605]);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {}).with_poll_budget(1);
    let command = cmd::HciCommand::V1(
        cmd::HciCommandV1::i3c_private_read(9, 1, 4, 0)
            .unwrap()
            .with_roc(),
    );
    let mut output = [0; 4];
    assert!(matches!(
        driver.submit_raw(master::HciTransfer {
            command,
            tx: &[],
            rx: &mut output,
        }),
        Err(error::I3cHciError::NoSpace)
    ));
    assert_eq!(output, [1, 2, 3, 4]);
    assert!(regs.rx_words.borrow().is_empty());
}

#[test]
fn daa_assignment_count_does_not_read_rx_fifo() {
    let regs = registers::I3cHciRegisters::new(vec![]);
    regs.status.set(pio::STAT_CMD_QUEUE_READY);
    regs.responses.borrow_mut().push_back(0x50000001);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {}).with_poll_budget(1);
    let command = cmd::HciCommand::V1(cmd::HciCommandV1 {
        words: [0xc4090382, 0],
        tid: 0,
        kind: cmd::HciCommandKind::AddressAssignment,
        read: true,
        data_len: 0,
    });
    let response = driver
        .submit_raw(master::HciTransfer {
            command,
            tx: &[],
            rx: &mut [],
        })
        .unwrap();
    assert_eq!(response.response.data_len, 1);
    assert_eq!(response.rx_len, 0);
    // RX reads panic: the assignment count is not one byte of FIFO data.
}

#[test]
fn failed_no_response_submission_blocks_reuse_of_partial_tx() {
    let regs = registers::I3cHciRegisters::new(vec![]);
    regs.status.set(pio::STAT_TX_THLD); // TX accepted, command queue never ready.
    let mut driver = pio::I3cHciPio::new(&regs, |_| {}).with_poll_budget(1);
    let command =
        cmd::HciCommand::V1(cmd::HciCommandV1::i3c_private_write_regular(9, 1, 1, 0).unwrap());
    assert_eq!(
        driver.submit_no_response(master::HciTransfer {
            command,
            tx: &[0xae],
            rx: &mut [],
        }),
        Err(error::I3cHciError::Timeout)
    );
    assert_eq!(regs.tx_words_written.get(), 1);
    assert_eq!(
        driver.submit_no_response(master::HciTransfer {
            command,
            tx: &[0xae],
            rx: &mut [],
        }),
        Err(error::I3cHciError::RecoveryRequired)
    );
    assert_eq!(regs.tx_words_written.get(), 1);
}

#[test]
fn failed_paired_submission_blocks_another_pair() {
    let regs = registers::I3cHciRegisters::new(vec![]);
    regs.status.set(pio::STAT_CMD_QUEUE_READY); // Both queued, no response.
    let mut driver = pio::I3cHciPio::new(&regs, |_| {}).with_poll_budget(1);
    let first = cmd::HciCommand::V2(cmd::HciCommandV2::daa_read_pid(1, 8).unwrap().with_roc());
    let second = cmd::HciCommand::V2(
        cmd::HciCommandV2::daa_assign_address(2, 9)
            .unwrap()
            .with_roc()
            .with_toc(),
    );
    assert!(matches!(
        driver.submit_pair_raw(first, second, &mut [0; 8]),
        Err(error::I3cHciError::Timeout)
    ));
    let count = regs.commands_written.get();
    assert_eq!(count, 8);
    assert!(matches!(
        driver.submit_pair_raw(first, second, &mut [0; 8]),
        Err(error::I3cHciError::RecoveryRequired)
    ));
    assert_eq!(regs.commands_written.get(), count);
}

#[test]
fn interrupted_ibi_payload_cannot_be_reinterpreted_as_status() {
    let mut words = vec![];
    segment(&mut words, 9, true, false, &[0xae, 1, 2, 3, 4, 5, 6, 7]);
    let regs = registers::I3cHciRegisters::new(words);
    regs.ibi_reads_until_error.set(Some(2)); // Status and first payload word.
    let mut driver = pio::I3cHciPio::new(&regs, |_| {});
    let mut payload = [0; 8];
    assert!(matches!(
        driver.poll_ibi(&mut payload),
        Err(error::I3cHciError::TransferStatus(_))
    ));
    assert!(matches!(
        driver.poll_ibi(&mut payload),
        Err(error::I3cHciError::RecoveryRequired)
    ));
    assert_eq!(
        driver.discard_partial_ibi(),
        Err(error::I3cHciError::RecoveryRequired)
    );
    assert!(!regs.empty()); // Uncertain tail remains untouched until reset.
}

#[test]
fn raw_segment_api_cannot_bypass_partial_or_faulted_ibi_ownership() {
    let mut words = vec![];
    segment(&mut words, 9, false, false, &[0xae]);
    segment(&mut words, 9, true, false, &[0x2b]);
    let regs = registers::I3cHciRegisters::new(words);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {});
    let mut payload = [0; 8];
    assert!(driver.poll_ibi(&mut payload).unwrap().is_none());
    assert_eq!(
        driver.next_ibi_status(&mut payload),
        Err(error::I3cHciError::Busy)
    );
    assert_eq!(driver.poll_ibi(&mut payload).unwrap().unwrap().1, 2);
    assert_eq!(&payload[..2], &[0xae, 0x2b]);

    let mut words = vec![];
    segment(&mut words, 9, true, false, &[1, 2, 3, 4, 5]);
    regs.append(words);
    regs.ibi_reads_until_error.set(Some(2));
    assert!(matches!(
        driver.next_ibi_status(&mut payload),
        Err(error::I3cHciError::TransferStatus(_))
    ));
    assert!(matches!(
        driver.poll_ibi(&mut payload),
        Err(error::I3cHciError::RecoveryRequired)
    ));
}

#[test]
fn stale_latched_response_ready_never_pops_empty_response_fifo() {
    let regs = registers::I3cHciRegisters::new(vec![]);
    regs.status.set(pio::STAT_CMD_QUEUE_READY);
    irq::inject(pio::STAT_RESP_READY, pio::STAT_RESP_READY);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {})
        .with_irq_events(0)
        .with_poll_budget(1);
    let command = cmd::HciCommand::V1(
        cmd::HciCommandV1::i3c_private_read(9, 1, 0, 0)
            .unwrap()
            .with_roc(),
    );
    assert!(matches!(
        driver.submit_raw(master::HciTransfer {
            command,
            tx: &[],
            rx: &mut [],
        }),
        Err(error::I3cHciError::Timeout)
    ));
}

#[test]
fn live_ibi_ready_does_not_hide_latched_fifo_error() {
    let mut words = vec![];
    segment(&mut words, 9, true, false, &[0xae, 0x2b]);
    let regs = registers::I3cHciRegisters::new(words);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {}).with_irq_events(0);
    irq::inject(pio::STAT_PERR_RX_UFLOW, pio::STAT_IBI_STATUS_THLD);
    assert!(matches!(driver.poll_ibi(&mut [0; 8]),
        Err(error::I3cHciError::TransferStatus(bits)) if bits == pio::STAT_PERR_RX_UFLOW));
    assert!(!regs.empty());
}

#[test]
fn irq_transfer_error_does_not_hide_terminal_daa_response() {
    use completion::Operation;
    let regs = registers::I3cHciRegisters::new(vec![]);
    regs.status.set(pio::STAT_CMD_QUEUE_READY);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {}).with_irq_events(0);
    let command = cmd::HciCommand::V1(cmd::HciCommandV1 {
        words: [0xc4090382, 0],
        tid: 0,
        kind: cmd::HciCommandKind::AddressAssignment,
        read: true,
        data_len: 0,
    });
    let mut rx = [];
    let mut operation = driver
        .begin_command(master::HciTransfer {
            command,
            tx: &[],
            rx: &mut rx,
        })
        .unwrap();
    assert!(matches!(
        operation.advance(),
        Ok(completion::Progress::Advanced)
    ));
    assert!(matches!(
        operation.advance(),
        Ok(completion::Progress::Advanced)
    ));
    regs.responses.borrow_mut().push_back(0x50000001);
    irq::inject(
        pio::STAT_RESP_READY | pio::STAT_TRANSFER_ERR,
        pio::STAT_RESP_READY,
    );
    match operation.advance().unwrap() {
        completion::Progress::Complete(result) => assert_eq!(result.response.raw, 0x50000001),
        _ => panic!("expected terminal DAA response"),
    }
}

#[test]
fn command_completion_restores_ibi_subscription_masked_by_isr() {
    let regs = registers::I3cHciRegisters::new(vec![]);
    regs.status.set(pio::STAT_CMD_QUEUE_READY);
    regs.responses.borrow_mut().push_back(0x01000000);
    let subscribed = pio::STAT_RESP_READY | pio::STAT_IBI_STATUS_THLD;
    irq::inject(pio::STAT_RESP_READY, subscribed);
    let mut driver = pio::I3cHciPio::new(&regs, |_| {}).with_irq_events(0);
    let command = cmd::HciCommand::V1(
        cmd::HciCommandV1::i3c_private_read(9, 1, 0, 0)
            .unwrap()
            .with_roc(),
    );
    driver
        .submit_raw(master::HciTransfer {
            command,
            tx: &[],
            rx: &mut [],
        })
        .unwrap();
    assert_eq!(regs.pio_intr_signal_enable() & subscribed, subscribed);
}

#[test]
fn raw_ibi_rearms_after_full_drain_even_with_small_output() {
    for capacity in [1, 2] {
        let mut words = vec![];
        segment(&mut words, 9, true, false, &[0xae, 0x2b]);
        let regs = registers::I3cHciRegisters::new(words);
        let mut driver = pio::I3cHciPio::new(&regs, |_| {}).with_irq_events(0);
        let subscribed = pio::STAT_RESP_READY | pio::STAT_IBI_STATUS_THLD;
        irq::inject(pio::STAT_IBI_STATUS_THLD, subscribed);
        let mut payload = [0; 2];
        let result = driver.next_ibi_status(&mut payload[..capacity]);
        if capacity == 1 {
            assert_eq!(result, Err(error::I3cHciError::NoSpace));
        } else {
            assert!(result.is_ok());
            assert_eq!(payload, [0xae, 0x2b]);
        }
        assert!(regs.empty());
        assert_eq!(regs.pio_intr_signal_enable() & subscribed, subscribed);
    }
}

// IRQ delivery still uses task-context polling in bare-metal tests. Exercise
// the same sequence with and without latch subscription, without a kernel wait.
#[test]
fn repeated_write_ibi_read_preserves_payloads_with_polling_or_irq_delivery() {
    for use_irq in [false, true] {
        let regs = registers::I3cHciRegisters::new(vec![]);
        regs.status
            .set(pio::STAT_CMD_QUEUE_READY | pio::STAT_TX_THLD);
        let driver = pio::I3cHciPio::new(&regs, |_| panic!("ready sequence must not wait"))
            .with_poll_budget(1);
        let mut driver = if use_irq {
            driver.with_irq_events(0)
        } else {
            driver
        };
        let subscriptions = pio::STAT_RESP_READY | pio::STAT_IBI_STATUS_THLD;
        let stale = pio::STAT_PERR_RESP_UFLOW | pio::STAT_RESP_READY;
        if !use_irq {
            // An unsubscribed engine must neither consume this stale latch
            // nor restore its signal mask. Only live hardware drives polling.
            irq::inject(stale, subscriptions);
        }

        for round in 0..6u8 {
            let write_tid = round * 2;
            let read_tid = write_tid + 1;
            let written = [0x11, round, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
            regs.responses
                .borrow_mut()
                .push_back(u32::from(write_tid) << 24);
            if use_irq {
                irq::inject(pio::STAT_RESP_READY, subscriptions);
                regs.write_pio_intr_signal_enable(0);
            }
            let command = cmd::HciCommand::V1(
                cmd::HciCommandV1::i3c_private_write_regular(9, write_tid, written.len(), 0)
                    .unwrap()
                    .with_roc()
                    .with_toc(),
            );
            let response = driver
                .submit(master::HciTransfer {
                    command,
                    tx: &written,
                    rx: &mut [],
                })
                .unwrap();
            assert_eq!(response.rx_len, 0);
            assert!(regs.responses.borrow().is_empty());
            assert_eq!(
                &regs.tx_words.borrow()[usize::from(round) * 2..],
                &[
                    pio::word_from_bytes(&written[..4]),
                    pio::word_from_bytes(&written[4..])
                ],
            );

            let mut words = vec![];
            segment(&mut words, 9, true, false, &[0xae, 0x2b]);
            regs.append(words);
            if use_irq {
                irq::inject(pio::STAT_IBI_STATUS_THLD, subscriptions);
                regs.write_pio_intr_signal_enable(0);
            }
            let mut notification = [0; 2];
            let (status, length) = driver.poll_ibi(&mut notification).unwrap().unwrap();
            assert_eq!(status.target_addr, 9);
            assert_eq!(length, 2);
            assert_eq!(notification, [0xae, 0x2b]);
            assert!(regs.empty());
            assert!(driver.poll_ibi(&mut notification).unwrap().is_none());

            let expected = [0xaa, round, 0xcc, 0xdd, 0xee, 0x12, 0x34, 0x56];
            regs.rx_words
                .borrow_mut()
                .extend(expected.chunks(4).map(pio::word_from_bytes));
            regs.responses
                .borrow_mut()
                .push_back((u32::from(read_tid) << 24) | 8);
            if use_irq {
                irq::inject(pio::STAT_RESP_READY, subscriptions);
                regs.write_pio_intr_signal_enable(0);
            }
            let command = cmd::HciCommand::V1(
                cmd::HciCommandV1::i3c_private_read(9, read_tid, expected.len(), 0)
                    .unwrap()
                    .with_roc()
                    .with_toc(),
            );
            let mut received = [0; 8];
            let response = driver
                .submit(master::HciTransfer {
                    command,
                    tx: &[],
                    rx: &mut received,
                })
                .unwrap();
            assert_eq!(response.rx_len, expected.len());
            assert_eq!(received, expected);
            assert!(regs.responses.borrow().is_empty());
            assert!(regs.rx_words.borrow().is_empty());
            assert_eq!(
                regs.pio_intr_signal_enable(),
                if use_irq {
                    subscriptions | pio::STAT_ALL_ERRORS
                } else {
                    0
                },
            );
        }
        assert_eq!(regs.tx_words_written.get(), 12);
        assert_eq!(regs.commands_written.get(), 24);
        if !use_irq {
            assert_eq!(irq::isr_events(0).unwrap().take_io_status(), stale);
        }
    }
}

#[test]
fn target_response_drains_short_rx_with_polling_or_irq_delivery() {
    const STAT_RX_THLD: u32 = 1 << 1;

    for use_irq in [false, true] {
        let regs = registers::I3cHciRegisters::new(vec![]);
        let driver = pio::I3cHciPio::new(&regs, |_| panic!("target poll must not wait"));
        let mut driver = if use_irq {
            driver.with_irq_events(0)
        } else {
            driver
        };
        // Completion authorizes the tail even when RX_THLD is never asserted.
        regs.responses.borrow_mut().push_back((1 << 27) | 2);
        regs.rx_words.borrow_mut().push_back(0x00002bae);
        if use_irq {
            irq::inject(pio::STAT_RESP_READY, pio::STAT_RESP_READY);
        }
        let response = driver.target_poll_response().unwrap().unwrap();
        assert!(response.target_received);
        assert_eq!(response.data_len, 2);
        assert_eq!(regs.pio_intr_status() & STAT_RX_THLD, 0);
        assert_eq!(
            driver.target_read_rx(&mut [0; 1], response.data_len),
            Err(error::I3cHciError::NoSpace)
        );
        assert!(regs.rx_words.borrow().is_empty());
        assert!(driver.target_poll_response().unwrap().is_none());

        // The oversized previous record must not pollute the following one.
        regs.responses.borrow_mut().push_back((1 << 27) | 2);
        regs.rx_words.borrow_mut().push_back(0x00002211);
        let response = driver.target_poll_response().unwrap().unwrap();
        let mut rx = [0; 2];
        assert_eq!(
            driver.target_read_rx(&mut rx, response.data_len).unwrap(),
            2
        );
        assert_eq!(rx, [0x11, 0x22]);
        assert!(regs.rx_words.borrow().is_empty());
    }
}

#[test]
fn target_response_ready_cannot_hide_live_or_latched_fifo_errors() {
    for use_irq in [false, true] {
        let regs = registers::I3cHciRegisters::new(vec![]);
        let driver = pio::I3cHciPio::new(&regs, |_| panic!("target poll must not wait"));
        let mut driver = if use_irq {
            driver.with_irq_events(0)
        } else {
            driver
        };
        regs.responses.borrow_mut().push_back((1 << 27) | 2);
        regs.rx_words.borrow_mut().push_back(0x00002bae);
        let error = pio::STAT_PERR_RX_UFLOW;
        if use_irq {
            irq::inject(error | pio::STAT_RESP_READY, pio::STAT_RESP_READY);
        } else {
            regs.status.set(error);
        }
        assert!(driver.target_poll_response().unwrap().is_none());
        assert!(regs.responses.borrow().is_empty());
        assert!(regs.rx_words.borrow().is_empty());
        assert!(driver.target_poll_response().unwrap().is_none());
        assert_eq!(
            driver.target_poll_response(),
            Err(error::I3cHciError::TargetTransfersCancelled {
                core_status: 0,
                pio_status: error,
            })
        );
        assert!(driver.target_poll_response().unwrap().is_none());
    }
}

#[test]
fn daa_core_irq_policy_is_restored_only_after_successful_resume() {
    use constants::*;
    use error::I3cHciError;
    for use_irq in [false, true] {
        // Success, stuck queue reset, and stuck resume.
        for failure in 0..3 {
            let regs = registers::I3cHciRegisters::new(vec![(true, 0x01011302)]);
            regs.hc
                .set(HC_CONTROL_BUS_ENABLE | HC_CONTROL_PIO_MODE | HC_CONTROL_RESUME);
            regs.core_status
                .set(INTR_HC_INTERNAL_ERR | INTR_HC_SEQ_CANCEL);
            regs.core_signals.set(MIPI_I3C_HCI_CORE_IRQS);
            regs.hold_reset.set(failure == 1);
            regs.hold_resume.set(failure == 2);
            let driver = pio::I3cHciPio::new(&regs, |_| {});
            let mut driver = if use_irq {
                irq::inject_core(INTR_HC_INTERNAL_ERR | INTR_HC_SEQ_CANCEL);
                irq::mask_core(INTR_HC_INTERNAL_ERR);
                regs.core_signals
                    .set(MIPI_I3C_HCI_CORE_IRQS & !INTR_HC_INTERNAL_ERR);
                driver.with_irq_events(0)
            } else {
                driver
            };
            if use_irq {
                irq::inject(pio::STAT_IBI_STATUS_THLD, pio::STAT_IBI_STATUS_THLD);
            }
            let result = driver.recover_after_daa_nack();
            if failure == 0 {
                assert_eq!(result, Ok(()));
                assert_eq!(regs.hc_control() & HC_CONTROL_RESUME, 0);
                assert_eq!(regs.core_signals.get(), MIPI_I3C_HCI_CORE_IRQS);
                assert_eq!(regs.core_status.get(), INTR_HC_SEQ_CANCEL);
                if use_irq {
                    assert_eq!(irq::pending_core(), INTR_HC_SEQ_CANCEL);
                }
            } else {
                assert_eq!(result, Err(I3cHciError::Timeout));
                assert_eq!(
                    driver.target_prepare_command(),
                    Err(I3cHciError::RecoveryRequired)
                );
                if use_irq {
                    assert_eq!(regs.core_signals.get() & INTR_HC_INTERNAL_ERR, 0);
                }
            }
            // DAA recovery neither consumes nor resets pending IBI data/policy.
            assert!(!regs.empty());
            if use_irq {
                let events = irq::isr_events(0).unwrap();
                assert_eq!(events.take_io_status(), pio::STAT_IBI_STATUS_THLD);
                events.rearm_io_signals(|saved| {
                    assert_eq!(saved, pio::STAT_IBI_STATUS_THLD);
                });
            }
        }
    }
}

#[test]
fn target_recovery_cancels_pending_ibi_and_read_with_polling_or_irq() {
    use constants::*;
    use error::I3cHciError;
    let policy = pio::STAT_RESP_READY | pio::STAT_ALL_ERRORS;
    for use_irq in [false, true] {
        let regs = registers::I3cHciRegisters::new(vec![]);
        regs.hc.set(HC_CONTROL_BUS_ENABLE | HC_CONTROL_PIO_MODE);
        regs.status
            .set(pio::STAT_CMD_QUEUE_READY | pio::STAT_TX_THLD);
        regs.core_signals
            .set(INTR_HC_INTERNAL_ERR | INTR_HC_SEQ_CANCEL);
        regs.write_pio_intr_signal_enable(policy);
        let driver =
            pio::I3cHciPio::new(&regs, |_| panic!("recovery must not wait")).with_poll_budget(4);
        let mut driver = if use_irq {
            driver.with_irq_events(0)
        } else {
            driver
        };
        driver.target_queue_ibi_payload(&[0xae, 0x2b]).unwrap();
        driver.target_queue_read_data(&[1, 2, 3, 4]).unwrap();
        driver.target_prepare_ibi().unwrap();
        regs.cap_ctrl
            .set(ASPEED_I3C_SLV_CAP_CTRL_IBI_WAIT | ASPEED_I3C_SLV_CAP_CTRL_IBI_REQ);
        regs.responses.borrow_mut().push_back(0x01000000);
        regs.rx_words.borrow_mut().push_back(0x11223344);
        regs.hc.set(regs.hc.get() | HC_CONTROL_RESUME);
        regs.hold_reset.set(true);
        if use_irq {
            irq::inject_core(INTR_HC_INTERNAL_ERR | INTR_HC_SEQ_CANCEL);
            irq::mask_core(INTR_HC_INTERNAL_ERR);
            regs.core_signals.set(INTR_HC_SEQ_CANCEL);
            irq::inject(pio::STAT_RESP_READY, policy);
            regs.write_pio_intr_signal_enable(0);
        } else {
            regs.core_status
                .set(INTR_HC_INTERNAL_ERR | INTR_HC_SEQ_CANCEL);
        }
        assert!(driver.target_poll_response().unwrap().is_none());
        assert!(regs.commands.borrow().is_empty());
        assert!(regs.tx_words.borrow().is_empty());
        assert!(regs.responses.borrow().is_empty());
        assert!(regs.rx_words.borrow().is_empty());
        assert_eq!(regs.cap_ctrl.get(), ASPEED_I3C_SLV_CAP_CTRL_IBI_WAIT);
        assert_eq!(regs.intr_signal_enable(), 0);
        assert_eq!(regs.pio_intr_signal_enable(), 0);
        assert_eq!(driver.target_prepare_ibi(), Err(I3cHciError::Busy));
        assert!(driver.target_poll_response().unwrap().is_none());
        assert!(
            !regs
                .actions
                .borrow()
                .iter()
                .any(|(action, _)| *action == "hc")
        );

        regs.reset.set(0);
        assert!(driver.target_poll_response().unwrap().is_none());
        // A fresh notification after RESUME must survive cancellation delivery.
        regs.responses.borrow_mut().push_back(0x048e0000);
        assert_eq!(
            driver.target_poll_response(),
            Err(I3cHciError::TargetTransfersCancelled {
                core_status: INTR_HC_INTERNAL_ERR,
                pio_status: 0,
            })
        );
        assert_eq!(regs.hc.get(), HC_CONTROL_BUS_ENABLE | HC_CONTROL_PIO_MODE);
        assert_eq!(
            regs.intr_signal_enable(),
            INTR_HC_INTERNAL_ERR | INTR_HC_SEQ_CANCEL
        );
        assert_eq!(regs.pio_intr_signal_enable(), policy);
        if use_irq {
            assert_eq!(irq::pending_core(), INTR_HC_SEQ_CANCEL);
            assert_eq!(irq::isr_events(0).unwrap().take_io_status(), 0);
        } else {
            assert_eq!(regs.core_status.get(), INTR_HC_SEQ_CANCEL);
        }
        assert_eq!(driver.target_prepare_ibi(), Err(I3cHciError::InvalidArgs));
        assert_eq!(
            driver.target_poll_response().unwrap().unwrap().raw,
            0x048e0000
        );
        assert!(driver.target_poll_response().unwrap().is_none());

        // Requeueing is explicit. No cancelled completion may satisfy this work.
        driver.target_queue_ibi_payload(&[0xae, 0x2b]).unwrap();
        driver.target_queue_read_data(&[0xaa, 0xee]).unwrap();
        driver.target_prepare_ibi().unwrap();
        regs.responses.borrow_mut().extend([0x01000000, 0x02000000]);
        assert_eq!(
            driver.target_poll_response().unwrap().unwrap().tid,
            cmd::TID_TARGET_IBI
        );
        assert_eq!(driver.target_prepare_ibi(), Err(I3cHciError::InvalidArgs));
        assert_eq!(
            driver.target_poll_response().unwrap().unwrap().tid,
            cmd::TID_TARGET_RD_DATA
        );
        assert!(driver.target_poll_response().unwrap().is_none());

        let actions = regs.actions.borrow();
        let reset = actions.iter().position(|(a, _)| *a == "reset").unwrap();
        let ack_core = actions.iter().position(|(a, _)| *a == "ack_core").unwrap();
        let ack_pio = actions.iter().position(|(a, _)| *a == "ack_pio").unwrap();
        let resume = actions.iter().position(|(a, _)| *a == "hc").unwrap();
        assert!(reset < ack_core && ack_core < resume && ack_pio < resume);
        assert_eq!(actions.iter().filter(|(a, _)| *a == "hc").count(), 1);
        assert!(
            actions[resume + 1..]
                .iter()
                .all(|(a, _)| *a != "ack_core" && *a != "ack_pio")
        );
    }
}

#[test]
fn target_halt_or_failed_response_recovers_without_a_core_interrupt() {
    use constants::*;
    for halted in [false, true] {
        let regs = registers::I3cHciRegisters::new(vec![]);
        regs.hc.set(
            HC_CONTROL_BUS_ENABLE
                | HC_CONTROL_PIO_MODE
                | if halted { HC_CONTROL_RESUME } else { 0 },
        );
        if !halted {
            regs.responses.borrow_mut().push_back(0xa1000000);
        }
        let mut driver = pio::I3cHciPio::new(&regs, |_| panic!("poll must not wait"));
        assert!(driver.target_poll_response().unwrap().is_none());
        assert!(driver.target_poll_response().unwrap().is_none());
        assert_eq!(
            driver.target_poll_response(),
            Err(error::I3cHciError::TargetTransfersCancelled {
                core_status: 0,
                pio_status: if halted { 0 } else { pio::STAT_TRANSFER_ERR },
            })
        );
        assert!(driver.target_poll_response().unwrap().is_none());
    }
}

#[test]
fn target_reset_or_resume_timeout_keeps_submissions_and_interrupts_blocked() {
    use constants::*;
    use error::I3cHciError;
    for reset_stuck in [false, true] {
        let regs = registers::I3cHciRegisters::new(vec![]);
        regs.hc
            .set(HC_CONTROL_BUS_ENABLE | HC_CONTROL_PIO_MODE | HC_CONTROL_RESUME);
        regs.hold_reset.set(reset_stuck);
        regs.hold_resume.set(!reset_stuck);
        let mut driver =
            pio::I3cHciPio::new(&regs, |_| panic!("poll must not wait")).with_poll_budget(2);
        assert!(driver.target_poll_response().unwrap().is_none());
        if !reset_stuck {
            assert!(driver.target_poll_response().unwrap().is_none());
        }
        assert!(driver.target_poll_response().unwrap().is_none());
        assert_eq!(driver.target_poll_response(), Err(I3cHciError::Timeout));
        assert_eq!(
            driver.target_prepare_command(),
            Err(I3cHciError::RecoveryRequired)
        );
        assert_eq!(
            driver.target_poll_response(),
            Err(I3cHciError::RecoveryRequired)
        );
        assert_eq!(regs.intr_signal_enable(), 0);
        assert_eq!(regs.pio_intr_signal_enable(), 0);
        if reset_stuck {
            assert!(!regs.actions.borrow().iter().any(|(a, _)| *a == "hc"));
        }
    }
}

#[test]
fn target_partial_tx_timeout_cancels_fifo_bytes_before_reuse() {
    let regs = registers::I3cHciRegisters::new(vec![]);
    regs.status.set(pio::STAT_TX_THLD); // TX accepts data, CMD never becomes ready.
    let mut driver = pio::I3cHciPio::new(&regs, |_| {}).with_poll_budget(2);
    assert_eq!(
        driver.target_queue_read_data(&[1, 2, 3]),
        Err(error::I3cHciError::Timeout)
    );
    assert_eq!(regs.tx_words_written.get(), 1);
    assert!(regs.tx_words.borrow().is_empty());
    assert_eq!(regs.commands_written.get(), 0);
    assert_eq!(
        driver.target_prepare_command(),
        Err(error::I3cHciError::Busy)
    );
    assert!(driver.target_poll_response().unwrap().is_none());
    assert!(matches!(
        driver.target_poll_response(),
        Err(error::I3cHciError::TargetTransfersCancelled { .. })
    ));
    assert_eq!(driver.target_prepare_command(), Ok(()));
}

#[test]
fn successful_target_discovery_does_not_reset_or_resume() {
    let regs = registers::I3cHciRegisters::new(vec![]);
    regs.responses
        .borrow_mut()
        .extend([0x0c060000, 0x0c070000, 0x048d0000, 0x048e0000]);
    let mut driver = pio::I3cHciPio::new(&regs, |_| panic!("poll must not wait"));
    for _ in 0..4 {
        assert!(driver.target_poll_response().unwrap().unwrap().success());
    }
    assert!(driver.target_poll_response().unwrap().is_none());
    assert!(
        regs.actions
            .borrow()
            .iter()
            .all(|(a, _)| *a != "reset" && *a != "hc")
    );
}

#[test]
fn blocking_target_poll_recovers_an_irq_latched_core_fault() {
    let regs = registers::I3cHciRegisters::new(vec![]);
    let waits = std::cell::Cell::new(0);
    let mut driver = pio::I3cHciPio::new(&regs, |_| waits.set(waits.get() + 1))
        .with_poll_budget(4)
        .with_irq_events(0);
    // Hardware no longer exposes either the core status or the suspended bit.
    irq::inject_core(constants::INTR_HC_INTERNAL_ERR);
    assert_eq!(
        driver.target_next_response(),
        Err(error::I3cHciError::TargetTransfersCancelled {
            core_status: constants::INTR_HC_INTERNAL_ERR,
            pio_status: 0,
        })
    );
    assert_eq!(waits.get(), 2);
    assert!(driver.target_poll_response().unwrap().is_none());
}

#[test]
fn fault_arriving_after_resume_is_not_cleared_by_old_recovery() {
    let regs = registers::I3cHciRegisters::new(vec![]);
    regs.core_status.set(constants::INTR_HC_INTERNAL_ERR);
    let mut driver = pio::I3cHciPio::new(&regs, |_| panic!("poll must not wait"));
    assert!(driver.target_poll_response().unwrap().is_none());
    assert!(driver.target_poll_response().unwrap().is_none()); // RESUME written
    // A new interrupt can be pending even before HC_CONTROL reflects a halt.
    regs.core_status.set(constants::INTR_HC_INTERNAL_ERR);
    assert!(matches!(
        driver.target_poll_response(),
        Err(error::I3cHciError::TargetTransfersCancelled { .. })
    ));
    assert_eq!(regs.core_status.get(), constants::INTR_HC_INTERNAL_ERR);
    assert!(driver.target_poll_response().unwrap().is_none());
    assert_eq!(
        regs.actions
            .borrow()
            .iter()
            .filter(|(action, _)| *action == "reset")
            .count(),
        2
    );
}

// Binary recording must not call the synchronous formatter from FIFO service.
std::thread_local! {
    static TARGET_TRACE: std::cell::RefCell<Vec<pio::PioTargetTrace>> =
        const { std::cell::RefCell::new(Vec::new()) };
}
fn capture_target_trace(record: pio::PioTargetTrace) {
    TARGET_TRACE.with(|trace| trace.borrow_mut().push(record));
}

#[test]
fn target_discovery_burst_drains_without_formatting_or_waiting() {
    TARGET_TRACE.with(|trace| trace.borrow_mut().clear());
    let regs = registers::I3cHciRegisters::new(vec![]);
    let responses = [0x0c010001, 0x0c060000, 0x0c070000, 0x048d0000];
    regs.responses.borrow_mut().extend(responses);
    regs.rx_words.borrow_mut().push_back(0x0b);
    let mut driver = pio::I3cHciPio::new(&regs, |_| panic!("must not wait"))
        .with_trace(|_| panic!("must not format the receive path"));
    driver.set_target_trace(capture_target_trace);
    let mut seen = Vec::new();
    let mut rx = [0; 8];
    while let Some(response) = driver.target_poll_response().unwrap() {
        let count = response.received_len();
        let len = driver.target_read_rx(&mut rx, count).unwrap();
        if count != 0 {
            assert_eq!(&rx[..len], &[0x0b]);
        }
        seen.push(response.raw);
    }
    assert_eq!(seen, responses);
    assert!(regs.responses.borrow().is_empty());
    assert!(regs.rx_words.borrow().is_empty());
    assert!(regs.actions.borrow().is_empty());
    TARGET_TRACE.with(|trace| {
        let trace = trace.borrow();
        let recorded: Vec<u32> = trace
            .iter()
            .filter_map(|event| match event {
                pio::PioTargetTrace::Response { raw, .. } => Some(*raw),
                _ => None,
            })
            .collect();
        assert_eq!(recorded, responses);
        assert!(matches!(
            trace[0],
            pio::PioTargetTrace::Response {
                raw: 0x0c010001,
                state: pio::PioTargetFifoState {
                    hc_control: 0,
                    core_status: 0,
                    pio_status: pio::STAT_RESP_READY,
                    queue_ptr0: 0,
                    queue_ptr1: 0,
                }
            }
        ));
        assert!(matches!(
            trace[1],
            pio::PioTargetTrace::RxDrained {
                response: Some(0x0c010001),
                requested: 1,
                copied: 1,
                first_word: 0x0b,
                ..
            }
        ));
    });
}

#[test]
fn target_fault_trace_preserves_raw_fifo_state_before_reset() {
    use constants::*;
    for use_irq in [false, true] {
        TARGET_TRACE.with(|trace| trace.borrow_mut().clear());
        let regs = registers::I3cHciRegisters::new(vec![]);
        let driver = pio::I3cHciPio::new(&regs, |_| panic!("must not wait"))
            .with_trace(|_| panic!("recovery must not format"));
        let mut driver = if use_irq {
            driver.with_irq_events(0)
        } else {
            driver
        };
        driver.set_target_trace(capture_target_trace);
        regs.responses.borrow_mut().push_back(0x0c010001);
        regs.rx_words.borrow_mut().push_back(0x0b);
        driver.target_poll_response().unwrap().unwrap();
        assert_eq!(driver.target_read_rx(&mut [0; 1], 1).unwrap(), 1);
        regs.responses.borrow_mut().push_back(0x0c060000);
        regs.rx_words.borrow_mut().push_back(0xfeedbeef);
        regs.queue_ptr0.set(0x00102091);
        regs.queue_ptr1.set(0x03020405);
        let hc = HC_CONTROL_BUS_ENABLE | HC_CONTROL_PIO_MODE | HC_CONTROL_RESUME;
        regs.hc.set(hc);
        let errors = pio::STAT_ERR_RX_DATA_FULL;
        let pio_raw = errors | pio::STAT_CMD_QUEUE_READY | pio::STAT_TX_THLD | pio::STAT_RESP_READY;
        regs.status.set(pio_raw & !pio::STAT_RESP_READY);
        let core_raw = if use_irq { 0 } else { INTR_HC_INTERNAL_ERR };
        regs.core_status.set(core_raw);
        if use_irq {
            irq::inject_core(INTR_HC_INTERNAL_ERR);
        }
        assert!(driver.target_poll_response().unwrap().is_none());
        assert_eq!(regs.queue_ptr0.get(), 0);
        assert_eq!(regs.queue_ptr1.get(), 0);
        assert!(regs.responses.borrow().is_empty());
        assert!(regs.rx_words.borrow().is_empty());
        TARGET_TRACE.with(|trace| {
            assert_eq!(
                trace
                    .borrow()
                    .iter()
                    .find(|event| matches!(event, pio::PioTargetTrace::Fault(_))),
                Some(&pio::PioTargetTrace::Fault(pio::PioTargetFaultSnapshot {
                    hc_control: hc,
                    core_status: core_raw,
                    core_errors: INTR_HC_INTERNAL_ERR,
                    pio_status: pio_raw,
                    pio_errors: errors,
                    queue_ptr0: 0x00102091,
                    queue_ptr1: 0x03020405,
                    last_response: Some(0x0c010001),
                }))
            );
        });
        TARGET_TRACE.with(|trace| {
            let trace = trace.borrow();
            assert!(matches!(
                trace.last(),
                Some(pio::PioTargetTrace::DiscardedResponse(0x0c060000))
            ));
            let fault = trace
                .iter()
                .position(|event| matches!(event, pio::PioTargetTrace::Fault(_)))
                .unwrap();
            let discarded = trace
                .iter()
                .position(|event| matches!(event, pio::PioTargetTrace::DiscardedResponse(_)))
                .unwrap();
            assert!(
                fault < discarded,
                "pointer snapshot must precede orphan pop"
            );
        });
        // Capture did not acknowledge faults; only the already-cancelled
        // response was popped, and its RX data was left for queue reset.
        assert!(
            !regs
                .actions
                .borrow()
                .iter()
                .any(|(action, _)| action.starts_with("ack"))
        );
    }
}

#[test]
fn target_fault_capture_drains_only_ready_response_entries_before_reset() {
    TARGET_TRACE.with(|trace| trace.borrow_mut().clear());
    let regs = registers::I3cHciRegisters::new(vec![]);
    regs.core_status.set(constants::INTR_HC_INTERNAL_ERR);
    regs.responses
        .borrow_mut()
        .extend([0x0c060000, 0x0c070000, 0x048d0000, 0x048e0000]);
    // There are deliberately no RX words: tracing discarded responses must
    // never consume payload or turn them into application completions.
    let mut driver = pio::I3cHciPio::new(&regs, |_| panic!("must not wait"));
    driver.set_target_trace(capture_target_trace);
    assert!(driver.target_poll_response().unwrap().is_none());
    assert!(regs.responses.borrow().is_empty());
    TARGET_TRACE.with(|trace| {
        let discarded: Vec<u32> = trace
            .borrow()
            .iter()
            .filter_map(|event| match event {
                pio::PioTargetTrace::DiscardedResponse(raw) => Some(*raw),
                _ => None,
            })
            .collect();
        assert_eq!(discarded, [0x0c060000, 0x0c070000, 0x048d0000, 0x048e0000]);
    });
}

#[test]
fn target_event_delivery_drains_payload_and_rearms_legacy_irq_on_no_space() {
    for use_irq in [false, true] {
        let regs = registers::I3cHciRegisters::new(vec![]);
        let driver = pio::I3cHciPio::new(&regs, |_| panic!("ready event must not wait"));
        let mut driver = if use_irq {
            driver.with_irq_events(0)
        } else {
            driver
        };
        regs.responses
            .borrow_mut()
            .extend([0x08000003, 0x048e0001, 0x08000002]);
        regs.rx_words.borrow_mut().extend([0xff332211, 0xffffbbaa]);
        if use_irq {
            irq::inject(pio::STAT_RESP_READY, pio::STAT_RESP_READY);
        }
        assert_eq!(
            driver.target_poll_event(&mut [0; 1]),
            Err(error::I3cHciError::NoSpace)
        );
        if use_irq {
            assert_ne!(regs.pio_intr_signal_enable() & pio::STAT_RESP_READY, 0);
        } else {
            assert_eq!(regs.pio_intr_signal_enable(), 0);
        }
        // GETBCR's length field is not RX data. The next private write retains
        // its bytes after the preceding clipped delivery.
        let mut rx = [0; 2];
        assert_eq!(driver.target_next_event(&mut rx).unwrap().ccc_hdr, 0x8e);
        assert_eq!(driver.target_next_event(&mut rx).unwrap().data_len, 2);
        assert_eq!(rx, [0xaa, 0xbb]);
        assert_eq!(driver.target_poll_event(&mut rx), Ok(None));
        assert!(regs.rx_words.borrow().is_empty());
    }
}
