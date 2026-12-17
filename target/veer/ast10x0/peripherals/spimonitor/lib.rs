// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

//! AST1080 SSMCU SPI monitor channel 0 (Zephyr `spim1`, SPI0 CS0/CS1).
#![no_std]

mod registers;

use aspeed_spim_commands::{LOCKED, fixed_slot, table_value};
use registers::{
    CLEAR_FIFO, COMMAND_SLOTS, CONTROL_AND_LOG_LOCK, DEASSERT_CS_ON_RISING_EDGE,
    FIFO_AND_RESET_LOCK, FILTER_MODE, REGION_LOCK, REGION_SLOTS, RESET, SINGLE_PASSTHROUGH,
};

pub use registers::Channel0Registers;

const PAGE_MASK: u32 = 0xfff;
const VALID_REGION: u32 = 1;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error {
    EmptyAllowlist,
    UnsupportedOpcode(u8),
    TooManyCommands,
    InvalidWindow,
    InvalidRegion,
    TooManyRegions,
    OverlappingRegions,
    Locked,
    VerificationFailed,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Deny {
    Read,
    Write,
    ReadWrite,
}

impl Deny {
    const fn bits(self) -> u32 {
        match self {
            Self::Read => 1 << 2,
            Self::Write => 1 << 1,
            Self::ReadWrite => (1 << 2) | (1 << 1),
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Region {
    pub start: u32,
    pub length: u32,
    pub deny: Deny,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Violation {
    Command(u8),
    Write(u32),
    Read(u32),
    Unknown(u32),
}

impl Violation {
    fn decode(word: u32) -> Self {
        let address = (word & 0x000f_ffff) << 12;
        match word >> 30 {
            0 => Self::Command(word as u8),
            1 => Self::Write(address),
            2 => Self::Read(address),
            _ => Self::Unknown(word),
        }
    }
}

/// Program and enable the monitor once the board has set pin routing, pad
/// configuration, and both SPI decode windows. Keep the host idle until this
/// returns successfully. The delay callback takes microseconds.
pub fn configure_channel0(
    mut regs: Channel0Registers,
    allowlist: &[u8],
    regions: &[Region],
    mut delay_us: impl FnMut(u32),
) -> Result<ConfiguredMonitor, Error> {
    let commands = command_table(allowlist)?;
    validate_regions(regions)?;
    let [cs0, cs1] = regs.spi_windows();
    let cs0_end = cs0 >> 16;
    if cs0_end > (cs1 & 0xffff) {
        return Err(Error::InvalidWindow);
    }
    let windows = [monitor_window(cs0)?, monitor_window(cs1)?];

    if regs.lock_status() != 0
        || regs.control() & FIFO_AND_RESET_LOCK != 0
        || (0..COMMAND_SLOTS).any(|slot| regs.command(slot) & LOCKED != 0)
        || (0..REGION_SLOTS).any(|slot| regs.region(slot).1 & REGION_LOCK != 0)
    {
        return Err(Error::Locked);
    }

    regs.update_control(FILTER_MODE | SINGLE_PASSTHROUGH, RESET);
    delay_us(5);
    regs.update_control(RESET, DEASSERT_CS_ON_RISING_EDGE | CLEAR_FIFO);
    delay_us(100);
    regs.update_control(CLEAR_FIFO, 0);

    for (slot, window) in windows.into_iter().enumerate() {
        regs.write_window(slot, window);
        if regs.window(slot) != window {
            return Err(Error::VerificationFailed);
        }
    }

    for (slot, command) in commands.into_iter().enumerate() {
        regs.write_command(slot, command);
        if regs.command(slot) != command {
            return Err(Error::VerificationFailed);
        }
    }

    for slot in 0..REGION_SLOTS {
        let (start, length) = regions.get(slot).map_or((0, 0), |region| {
            (
                region.start | region.deny.bits() | VALID_REGION,
                region.length >> 12,
            )
        });
        regs.write_region(slot, start, length);
        if regs.region(slot) != (start, length) {
            return Err(Error::VerificationFailed);
        }
    }

    regs.update_control(SINGLE_PASSTHROUGH, FILTER_MODE);
    if regs.control() & (FILTER_MODE | SINGLE_PASSTHROUGH) != FILTER_MODE {
        return Err(Error::VerificationFailed);
    }
    Ok(ConfiguredMonitor { regs })
}

/// Enabled monitor whose policy can still be locked.
pub struct ConfiguredMonitor {
    regs: Channel0Registers,
}

impl ConfiguredMonitor {
    pub fn next_violation(&self) -> Option<Violation> {
        self.regs.pop_fifo().map(Violation::decode)
    }

    /// Lock command and range entries including unused slots. This is one-way
    /// until hardware reset. A readback failure may leave some locks applied.
    pub fn lock(mut self) -> Result<LockedMonitor, Error> {
        for slot in 0..COMMAND_SLOTS {
            let command = self.regs.command(slot);
            self.regs.write_command(slot, command | LOCKED);
        }
        for slot in 0..REGION_SLOTS {
            self.regs.lock_region(slot);
        }
        self.regs.update_control(0, FIFO_AND_RESET_LOCK);
        self.regs.lock_control_and_log();

        if self.regs.control() & FIFO_AND_RESET_LOCK != FIFO_AND_RESET_LOCK
            || self.regs.lock_status() & CONTROL_AND_LOG_LOCK != CONTROL_AND_LOG_LOCK
            || (0..COMMAND_SLOTS).any(|slot| self.regs.command(slot) & LOCKED == 0)
            || (0..REGION_SLOTS).any(|slot| self.regs.region(slot).1 & REGION_LOCK == 0)
        {
            return Err(Error::VerificationFailed);
        }
        Ok(LockedMonitor { regs: self.regs })
    }
}

/// Enabled monitor after policy lock readback.
pub struct LockedMonitor {
    regs: Channel0Registers,
}

impl LockedMonitor {
    pub fn next_violation(&self) -> Option<Violation> {
        self.regs.pop_fifo().map(Violation::decode)
    }
}

fn command_table(allowlist: &[u8]) -> Result<[u32; COMMAND_SLOTS], Error> {
    if allowlist.is_empty() {
        return Err(Error::EmptyAllowlist);
    }
    let general_limit = if allowlist.contains(&0xc5) { 31 } else { 32 };
    let mut general_slots = 2..general_limit;
    let mut table = [0; COMMAND_SLOTS];
    for &opcode in allowlist {
        let command = table_value(opcode, false).ok_or(Error::UnsupportedOpcode(opcode))?;
        let slot = fixed_slot(opcode)
            .or_else(|| general_slots.next())
            .ok_or(Error::TooManyCommands)?;
        *table.get_mut(slot).ok_or(Error::TooManyCommands)? = command;
    }
    Ok(table)
}

fn validate_regions(regions: &[Region]) -> Result<(), Error> {
    if regions.len() > REGION_SLOTS {
        return Err(Error::TooManyRegions);
    }
    for (index, region) in regions.iter().enumerate() {
        if (region.start | region.length) & PAGE_MASK != 0 || region.length == 0 {
            return Err(Error::InvalidRegion);
        }
        let end = region
            .start
            .checked_add(region.length)
            .ok_or(Error::InvalidRegion)?;
        for other in regions.iter().take(index) {
            let other_end = other
                .start
                .checked_add(other.length)
                .ok_or(Error::InvalidRegion)?;
            if region.start < other_end && other.start < end {
                return Err(Error::OverlappingRegions);
            }
        }
    }
    Ok(())
}

fn monitor_window(spi_window: u32) -> Result<u32, Error> {
    let start = spi_window & 0xffff;
    let end_exclusive = spi_window >> 16;
    if end_exclusive <= start {
        return Err(Error::InvalidWindow);
    }
    // SPI uses an exclusive upper bound. SPIPF uses an inclusive one.
    Ok(((end_exclusive - 1) << 16) | start)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn configures_channel_and_locks_all_slots() -> Result<(), Error> {
        let mut monitor = [0u32; 0x300 / 4];
        let mut spi = [0u32; 0x38 / 4];
        spi[0x30 / 4] = 0x0010_0000;
        spi[0x34 / 4] = 0x0020_0010;
        // SAFETY: These arrays simulate exclusively owned register blocks.
        let regs =
            unsafe { Channel0Registers::new(monitor.as_mut_ptr() as usize, spi.as_ptr() as usize) };
        let regions = [Region {
            start: 0x1000,
            length: 0x2000,
            deny: Deny::ReadWrite,
        }];
        let configured = configure_channel0(regs, &[0x03, 0xb7, 0xc5], &regions, |_| {})?;
        let locked = configured.lock()?;
        assert_eq!(locked.next_violation(), None);
        assert_eq!(monitor[0x20 / 4], 0x000f_0000);
        assert_eq!(monitor[0x24 / 4], 0x001f_0010);
        assert_eq!(monitor[0x80 / 4], 0x4000_00b7 | LOCKED);
        assert_eq!(monitor[0xfc / 4], 0x5100_00c5 | LOCKED);
        assert_eq!(monitor[0x100 / 4], 0x1007);
        assert_eq!(monitor[0x104 / 4], 2 | REGION_LOCK);
        assert_eq!(monitor[0x2fc / 4], REGION_LOCK);
        Ok(())
    }

    #[test]
    fn rejects_invalid_and_overlapping_regions() {
        let region = Region {
            start: 0,
            length: 0x2000,
            deny: Deny::Read,
        };
        assert_eq!(
            validate_regions(&[region, region]),
            Err(Error::OverlappingRegions)
        );
        assert_eq!(
            validate_regions(&[Region { start: 1, ..region }]),
            Err(Error::InvalidRegion),
        );
        assert_eq!(monitor_window(0), Err(Error::InvalidWindow));
        assert_eq!(command_table(&[0xff]), Err(Error::UnsupportedOpcode(0xff)));
    }

    #[test]
    fn decodes_fifo_entries() {
        assert_eq!(Violation::decode(3), Violation::Command(3));
        assert_eq!(Violation::decode(0x4000_0003), Violation::Write(0x3000));
        assert_eq!(Violation::decode(0x8000_0004), Violation::Read(0x4000));
    }
}
