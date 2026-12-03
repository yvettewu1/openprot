// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

//! CPU-only HyperRAM qualification through the board's uncached LSU window.
#![no_std]
#![no_main]

use core::{
    mem::MaybeUninit,
    ptr::{read_volatile, write_volatile},
};
use ssmcu_board::HyperRamBoard;
use target_common::{TargetInterface, declare_target};
use {codegen as _, entry as _, ssmcu_critical_section as _};

type Result<T> = core::result::Result<T, &'static str>;
const ROUNDS: u32 = 3;

pub struct Target;
impl TargetInterface for Target {
    const NAME: &'static str = "AST1040 SSMCU HyperRAM memory test";

    fn main() -> ! {
        match run() {
            Ok(()) => console_backend::print(format_args!("TEST_RESULT:PASS\n")),
            Err(error) => console_backend::print(format_args!(
                "[ERR] HyperRAM test failed: {}\nTEST_RESULT:FAIL\n",
                error
            )),
        }
        loop {
            core::hint::spin_loop();
        }
    }
}
declare_target!(Target);

fn run() -> Result<()> {
    let mut board = HyperRamBoard::take().ok_or("board already claimed")?;
    // Keep every fallible test operation inside this closure so cleanup always
    // runs, including after a partially completed mapping or initialization.
    let result = (|| {
        console_backend::print(format_args!(
            "[INF] HYPERRAM TEST: CPU-only; no I3C/DMA started\n[INF] HyperRAM setup starting\n"
        ));
        // SAFETY: this standalone SRAM image is the only HyperRAM/cache/LSU
        // owner. CM4 and all external RAM/DMA clients must remain inactive.
        let report = unsafe { board.prepare() }?;
        console_backend::print(format_args!(
            "[INF] HyperRAM {}: CPU={:08x} BUS={:08x} bytes={} LSU={:08x}\n",
            if report.reused {
                "reused"
            } else {
                "initialized"
            },
            report.cpu_base,
            report.bus_base,
            report.bytes,
            report.lsu_map,
        ));
        console_backend::print(format_args!(
            "[INF] HyperRAM setup PASS: CACHE={:08x}/{:08x} CTRL={:08x} PHY={:08x}/{:08x}\n",
            report.cache_regions, report.cache_global, report.control, report.phy0, report.phy1,
        ));
        board.with_memory(check_memory)?
    })();
    let cleanup = board.stop();
    if let Err(error) = cleanup {
        console_backend::print(format_args!("[ERR] HyperRAM cleanup failed: {}\n", error));
    } else {
        console_backend::print(format_args!(
            "[INF] HyperRAM cleanup PASS: LSU restored; cache bypass retained\n"
        ));
    }
    // Preserve the first failure; cleanup errors fail an otherwise successful test.
    result.and(cleanup)
}

#[derive(Clone, Copy)]
enum Pattern {
    Constant(u32),
    Address { seed: u32, invert: bool },
}
impl Pattern {
    fn word(self, index: usize) -> Result<u32> {
        match self {
            Self::Constant(value) => Ok(value),
            Self::Address { seed, invert } => {
                let offset = index
                    .checked_mul(4)
                    .and_then(|value| u32::try_from(value).ok())
                    .ok_or("pattern offset overflows")?;
                let value = offset ^ seed;
                Ok(if invert { !value } else { value })
            }
        }
    }
}

fn check_memory(words: &mut [MaybeUninit<u32>]) -> Result<()> {
    if words.is_empty() {
        return Err("empty HyperRAM test reservation");
    }
    for round in 0..ROUNDS {
        console_backend::print(format_args!(
            "[INF] ROUND {} HyperRAM word/address patterns\n",
            round
        ));
        let seed = 0x96a5_3c69 ^ round.wrapping_mul(0x9e37_79b9);
        for (name, pattern) in [
            ("zero", Pattern::Constant(0)),
            ("ones", Pattern::Constant(u32::MAX)),
            ("alternating-55", Pattern::Constant(0x5555_5555)),
            ("alternating-aa", Pattern::Constant(0xaaaa_aaaa)),
            (
                "address",
                Pattern::Address {
                    seed,
                    invert: false,
                },
            ),
            ("inverse-address", Pattern::Address { seed, invert: true }),
        ] {
            check_pattern(words, name, pattern)?;
        }

        console_backend::print(format_args!(
            "[INF] ROUND {} HyperRAM walking bits\n",
            round
        ));
        check_walking_bits(words)?;
        console_backend::print(format_args!("[INF] ROUND {} HyperRAM byte lanes\n", round));
        check_byte_lanes(words, round)?;
        console_backend::print(format_args!(
            "[INF] ROUND {} HyperRAM halfword lanes\n",
            round
        ));
        check_halfword_lanes(words, round)?;
        console_backend::print(format_args!("[INF] ROUND {} HyperRAM PASS\n", round));
    }
    // Leave the owned pool zeroed, checking the final contents before release.
    check_pattern(words, "final-zero", Pattern::Constant(0))
}

fn check_pattern(words: &mut [MaybeUninit<u32>], name: &str, pattern: Pattern) -> Result<()> {
    // Complete the write pass before the read pass to expose address aliasing.
    for (index, word) in words.iter_mut().enumerate() {
        let expected = pattern.word(index)?;
        // SAFETY: this exclusive aligned RAM slice is mapped and uncached by
        // the board; no DMA clients exist. Initialize each word before reading it.
        unsafe { write_volatile(word.as_mut_ptr(), expected) };
    }
    fence();
    for (index, word) in words.iter_mut().enumerate() {
        // SAFETY: every word was initialized by the preceding pass.
        let actual = unsafe { read_volatile(word.as_mut_ptr()) };
        verify(name, index, pattern.word(index)?, actual)?;
    }
    Ok(())
}

fn check_walking_bits(words: &mut [MaybeUninit<u32>]) -> Result<()> {
    let last = words
        .len()
        .checked_sub(1)
        .ok_or("empty HyperRAM test reservation")?;
    // Start, middle and end of the reservation exercise separated address ranges.
    for index in [0, words.len() / 2, last] {
        let word = words
            .get_mut(index)
            .ok_or("walking-bit offset outside reservation")?;
        for bit in 0..32 {
            for expected in [1u32 << bit, !(1u32 << bit)] {
                // SAFETY: exclusive aligned scratch word inside the board's pool.
                unsafe { write_volatile(word.as_mut_ptr(), expected) };
                fence();
                // SAFETY: the preceding volatile write initialized this word.
                let actual = unsafe { read_volatile(word.as_mut_ptr()) };
                verify("walking-bits", index, expected, actual)?;
            }
        }
    }
    Ok(())
}

fn check_byte_lanes(words: &mut [MaybeUninit<u32>], round: u32) -> Result<()> {
    for (index, word) in words.iter_mut().enumerate() {
        let mut expected = 0x3c5a_a5c3;
        let ptr = word.as_mut_ptr();
        // SAFETY: seed the complete exclusively borrowed word before lane writes.
        unsafe { write_volatile(ptr, expected) };
        for lane in 0usize..4 {
            let value = 0x10u8.wrapping_add(lane as u8).wrapping_add(round as u8);
            // SAFETY: byte offsets 0..4 remain inside this aligned u32 slot.
            unsafe { write_volatile(ptr.cast::<u8>().add(lane), value) };
            let shift = lane.saturating_mul(8);
            expected = (expected & !(0xff << shift)) | (u32::from(value) << shift);
            fence();
            // SAFETY: seed plus lane updates initialized all four bytes.
            let actual = unsafe { read_volatile(ptr) };
            verify("byte-lanes", index, expected, actual)?;
        }
    }
    Ok(())
}

fn check_halfword_lanes(words: &mut [MaybeUninit<u32>], round: u32) -> Result<()> {
    for (index, word) in words.iter_mut().enumerate() {
        let mut expected = 0x396c_c693;
        let ptr = word.as_mut_ptr();
        // SAFETY: initialize the entire exclusively borrowed word.
        unsafe { write_volatile(ptr, expected) };
        for lane in 0usize..2 {
            let value = 0xb710u16
                .wrapping_add(lane as u16)
                .wrapping_add(round as u16);
            // SAFETY: each u16 is aligned and fits inside the aligned u32 slot.
            unsafe { write_volatile(ptr.cast::<u16>().add(lane), value) };
            let shift = lane.saturating_mul(16);
            expected = (expected & !(0xffff << shift)) | (u32::from(value) << shift);
            fence();
            // SAFETY: the seed initialized both halfwords before modification.
            let actual = unsafe { read_volatile(ptr) };
            verify("halfword-lanes", index, expected, actual)?;
        }
    }
    Ok(())
}

fn verify(stage: &str, index: usize, expected: u32, actual: u32) -> Result<()> {
    if actual == expected {
        return Ok(());
    }
    let offset = index.checked_mul(4).ok_or("failure offset overflows")?;
    console_backend::print(format_args!(
        "[ERR] HyperRAM {} mismatch: offset={:08x} expected={:08x} actual={:08x}\n",
        stage, offset, expected, actual,
    ));
    Err("HyperRAM data mismatch")
}

fn fence() {
    // SAFETY: this image runs on VeeR; order uncached RAM accesses. This does not
    // enable caching or substitute for the board's cache bypass.
    unsafe { core::arch::asm!("fence iorw, iorw", options(nostack)) };
}
