// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

//! AST1040 HyperRAM controller initialization and memory qualification.
//!
//! The platform establishes an uncached CPU mapping, reserves scratch memory,
//! and stops all HyperRAM/DMA clients before calling this driver. This driver
//! owns controller timing, reset, PHY calibration and ECC setup only. It never
//! changes LSU windows, cache controls, HCI state or the DMA allocator.
//!
//! Cold initialization retains AES bypass and honors the OTP ECC strap. Warm
//! initialization preserves the existing clock, PHY, AES, ECC and protection.
//! Memory checking/clearing is restricted to the caller's exclusive scratch.
//! Reference: caliptra-mcu-sw 98d8659, AST1040 runtime HyperRAM driver.

use core::{
    mem::MaybeUninit,
    ptr::{read_volatile, write_volatile},
};

#[path = "hyperram/registers.rs"]
mod registers;

pub type Result<T> = core::result::Result<T, &'static str>;

const POLLS: u32 = 1_000_000;
const CAL_BYTES: usize = 64 * 1024;
const CAL_VALUES: usize = 64;
const CAL_MIN_WIDTH: usize = 3;
const CAL_CFG1_SEED: u8 = 0x0e;
const PHY_CAL_MASK: u32 = 0xff;

/// Controller-only status; CPU/bus addresses and cache policy belong to the BSP.
#[derive(Debug, Clone, Copy)]
pub struct InitReport {
    pub reused: bool,
    pub control: u32,
    pub phy0: u32,
    pub phy1: u32,
}

/// Single-hart singleton. Other cores must not initialize this controller.
/// Dropping it neither resets memory nor releases the claim.
pub struct HyperRam {
    regs: registers::Registers,
    attempted: bool,
}

impl HyperRam {
    pub fn take() -> Option<Self> {
        registers::Registers::take().map(|regs| Self {
            regs,
            attempted: false,
        })
    }

    /// Initialize once and qualify/zero the supplied internal HyperRAM region.
    /// Controller/PHY initialization serves all masters, not only SSMCU.
    /// A warm controller is reused; CPU address mapping/cache setup is separate.
    ///
    /// The BSP must supply at least 64 KiB of mapped, uncached HyperRAM and keep
    /// the mapping stable. All RAM clients must be quiescent, with no inherited
    /// dirty cache data. The exclusive borrow lasts through calibration and
    /// checking; neither this driver nor its report retains a buffer reference.
    /// On error, the BSP keeps clients stopped. No whole-RAM clear is performed.
    pub fn initialize(&mut self, memory: &mut [MaybeUninit<u32>]) -> Result<InitReport> {
        if self.attempted {
            return Err("HyperRAM initialization is single-use");
        }
        if memory.len() < CAL_BYTES / 4 {
            return Err("HyperRAM calibration scratch is smaller than 64 KiB");
        }
        self.attempted = true;
        let mut scratch = Scratch { words: memory };
        let reused = self.regs.initialized()?;
        if !reused {
            self.cold_init(&mut scratch)?;
        }
        let bytes = scratch.byte_len();
        if !scratch.memory_check(bytes) {
            return Err("HyperRAM reserved DMA memory check failed");
        }
        scratch.fill_zero(bytes);
        fence();
        Ok(InitReport {
            reused,
            control: self.regs.control(),
            phy0: self.regs.phy(0)?,
            phy1: self.regs.phy(1)?,
        })
    }

    fn cold_init(&self, scratch: &mut Scratch<'_>) -> Result<()> {
        if self.regs.active_features() {
            return Err("HyperRAM reset incomplete with active AES/ECC/protection");
        }
        self.regs.start_reset()?;
        let mut ready = false;
        for _ in 0..POLLS {
            if self.regs.reset_done() {
                ready = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !ready {
            return Err("HyperRAM reset timeout");
        }
        self.regs.configure_device();
        let original_phy = [self.regs.phy(0)?, self.regs.phy(1)?];
        if let Err(error) = self.calibrate(scratch) {
            self.regs.restore_phy(original_phy)?;
            return Err(error);
        }
        self.regs.enable_requested_ecc()
    }

    fn calibrate(&self, scratch: &mut Scratch<'_>) -> Result<()> {
        // The field is eight bits even though the sweep tests only 64 values.
        // Preserve an out-of-sweep preference; do not alias it to a valid tap.
        let preferred0 = (self.regs.phy(0)? & PHY_CAL_MASK) as u8;
        let mut preferred1 = (self.regs.phy(1)? & PHY_CAL_MASK) as u8;
        if !scratch.march_b_check(CAL_BYTES) {
            preferred1 = CAL_CFG1_SEED;
            self.regs.set_phy(1, preferred1)?;
        }
        let first = self.sweep(scratch, 0, preferred0)?;
        let second = self.sweep(scratch, 1, preferred1)?;
        let refined = self.sweep(scratch, 0, first)?;
        if first != refined {
            self.sweep(scratch, 1, second)?;
        }
        if !scratch.memory_check(CAL_BYTES) {
            return Err("HyperRAM PHY final memory check failed");
        }
        Ok(())
    }

    fn sweep(&self, scratch: &mut Scratch<'_>, index: usize, preferred: u8) -> Result<u8> {
        let mut pass = [false; CAL_VALUES];
        for (value, passed) in pass.iter_mut().enumerate() {
            // Match the reference: an unwritable tap is a failed candidate,
            // not an early exit that prevents testing later stable windows.
            *passed =
                self.regs.set_phy(index, value as u8).is_ok() && scratch.march_b_check(CAL_BYTES);
        }
        let selected = select_calibration(&pass, preferred)
            .ok_or("HyperRAM PHY has no stable calibration window")?;
        self.regs.set_phy(index, selected)?;
        Ok(selected)
    }
}

struct Scratch<'a> {
    words: &'a mut [MaybeUninit<u32>],
}
impl Scratch<'_> {
    fn byte_len(&self) -> usize {
        self.words.len().saturating_mul(core::mem::size_of::<u32>())
    }

    // The exclusive slice may initially contain uninitialized RAM. Every word
    // is seeded before a volatile read; no initialized Rust reference is formed.
    // Calibration and checking must finish before any DMA client starts.
    fn fill_zero(&mut self, bytes: usize) {
        let base = self.words.as_mut_ptr().cast::<u8>();
        for offset in (0..bytes.min(self.byte_len())).step_by(4) {
            // SAFETY: fixed aligned pool, checked bound; hardware owns no buffer.
            unsafe { write_volatile(base.add(offset).cast::<u32>(), 0) };
        }
        fence();
    }

    fn march_b_check(&mut self, bytes: usize) -> bool {
        let bytes = bytes.min(self.byte_len());
        self.fill_zero(bytes);
        let base = self.words.as_mut_ptr().cast::<u8>();
        // Match the reference's M1..M4 read/write sequence. Some phases
        // deliberately issue consecutive writes without intervening reads.
        // Extra readbacks/fences here would change the PHY qualification pattern.
        for (expected, writes, reverse) in [
            (
                0u32,
                &[(u32::MAX, true), (0, true), (u32::MAX, false)] as &[(u32, bool)],
                false,
            ),
            (u32::MAX, &[(0, false), (u32::MAX, false)], false),
            (u32::MAX, &[(0, false), (u32::MAX, false), (0, false)], true),
            (0, &[(u32::MAX, false), (0, false)], true),
        ] {
            for n in (0..bytes).step_by(4) {
                let offset = if reverse {
                    bytes.saturating_sub(4).saturating_sub(n)
                } else {
                    n
                };
                // SAFETY: aligned bounded offset into the exclusively owned pool.
                let ptr = unsafe { base.add(offset).cast::<u32>() };
                // SAFETY: seed writes above initialized this word.
                if unsafe { read_volatile(ptr) } != expected {
                    return false;
                }
                for &(value, check) in writes {
                    // SAFETY: same bounded scratch word; no DMA/user races.
                    unsafe { write_volatile(ptr, value) };
                    // SAFETY: same initialized scratch word; the reference reads
                    // back only the first two transitions in M1.
                    if check && unsafe { read_volatile(ptr) } != value {
                        return false;
                    }
                }
            }
        }
        fence();
        true
    }

    fn memory_check(&mut self, bytes: usize) -> bool {
        let bytes = bytes.min(self.byte_len());
        if !self.march_b_check(bytes) {
            return false;
        }
        let base = self.words.as_mut_ptr().cast::<u8>();
        // A separate final check catches address aliasing without changing
        // the reference March B pattern used to choose the PHY taps.
        for offset in (0..bytes).step_by(4) {
            // SAFETY: fixed aligned pool, bounded offset, no other owner.
            unsafe {
                write_volatile(
                    base.add(offset).cast::<u32>(),
                    (offset as u32) ^ 0x96a5_3c69,
                );
            }
        }
        fence();
        for offset in (0..bytes).step_by(4) {
            // SAFETY: verify the previously initialized, bounded scratch word.
            let word = unsafe { read_volatile(base.add(offset).cast::<u32>()) };
            if word != (offset as u32) ^ 0x96a5_3c69 {
                return false;
            }
        }
        true
    }
}

fn fence() {
    #[cfg(target_arch = "riscv32")]
    // SAFETY: order memory and MMIO; the BSP must separately establish cache bypass.
    unsafe {
        core::arch::asm!("fence iorw, iorw", options(nostack))
    };
    #[cfg(not(target_arch = "riscv32"))]
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

fn select_calibration(pass: &[bool; CAL_VALUES], preferred: u8) -> Option<u8> {
    let mut best: Option<(usize, usize, bool)> = None;
    let mut start = 0usize;
    for end in 0..=pass.len() {
        if pass.get(end).copied().unwrap_or(false) {
            continue;
        }
        let width = end.saturating_sub(start);
        let contains = start <= usize::from(preferred) && usize::from(preferred) < end;
        if width >= CAL_MIN_WIDTH
            && best.is_none_or(|(_, old_width, old_contains)| {
                width > old_width || (width == old_width && contains && !old_contains)
            })
        {
            best = Some((start, width, contains));
        }
        start = end.saturating_add(1);
    }
    best.and_then(|(start, width, _)| {
        u8::try_from(start.saturating_add(width.saturating_sub(1) / 2)).ok()
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_narrow_windows_and_keeps_the_preferred_equal_window() {
        let mut pass = [false; CAL_VALUES];
        for (i, value) in pass.iter_mut().enumerate() {
            *value = (2..4).contains(&i);
        }
        assert_eq!(select_calibration(&pass, 2), None);
        for (i, value) in pass.iter_mut().enumerate() {
            *value = (4..9).contains(&i) || (20..25).contains(&i);
        }
        assert_eq!(select_calibration(&pass, 22), Some(22));
        assert_eq!(select_calibration(&pass, 6), Some(6));
        // An eight-bit inherited value outside 0..64 cannot prefer either
        // window. In particular, 0x56 must not alias to tap 22 (0x16).
        assert_eq!(select_calibration(&pass, 0x56), Some(6));
    }

    #[test]
    fn handles_a_window_at_the_last_tap() {
        let mut pass = [false; CAL_VALUES];
        for (i, value) in pass.iter_mut().enumerate() {
            *value = i >= 60;
        }
        assert_eq!(select_calibration(&pass, 63), Some(61));
    }
}
