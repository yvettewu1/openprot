// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

//! Blocking SPI NOR on AST1040/AST1080 SSMCU.
#![no_std]

mod registers;

pub use registers::SpiFlash;

#[derive(Clone, Copy, Eq, PartialEq)]
pub enum Controller {
    Spi0,
    Spi1,
}

/// The direct SPIM0 and SPIM1 pad routes each expose CS0 and CS1.
pub const MASTER_CHIP_SELECT_COUNT: u8 = 2;

impl Controller {
    const fn decode_window_count(self) -> u8 {
        match self {
            Self::Spi0 => 4,
            Self::Spi1 => 2,
        }
    }
}

#[derive(Debug)]
pub enum Error {
    InvalidChipSelect,
    AddressOutOfRange,
    DecodeWindowDisabled(u32),
    ControllerInReset(u32),
    DecodeOutsideAperture(u32),
    OverlappingDecodeWindow(u32),
    ActiveUserMode,
    NotMappedReadMode(u32),
    RegisterReadback {
        address: usize,
        mask: u32,
        expected: u32,
        observed: u32,
    },
    NoResponse([u8; 3]),
    InvalidPageRange,
    FlashBusy,
    WriteEnableRejected(u8),
    ProgramTimeout,
    ProgramNotAccepted(u8),
    InvalidDmaRange,
    DmaBusy(u32),
    DmaStaleCompletion(u32),
    DmaTimeout(u32),
    DmaStopFailed(u32),
}

/// NOR address format and its corresponding single-lane read/program opcodes.
#[derive(Clone, Copy)]
pub enum AddressMode {
    ThreeByte,
    FourByteOpcodes,
}

/// Flash routes exercised by the SSMCU DMA read test.
#[derive(Clone, Copy)]
pub enum DmaReadTarget {
    FmcCe0,
    Spi0(u8),
}

pub struct DmaReadReport {
    pub cpu_address: usize,
    pub flash_address: u32,
    pub status: u32,
}

/// Raw AST1080 bring-up registers. SPI write-lock words are ordered by
/// offsets 0x1f0, 0x1f4, 0x1f8 and 0x1fc within the selected SPI controller.
pub struct ControllerStatus {
    pub scu_reset: u32,
    pub scu_reset_events: u32,
    pub scu_reset_lock: u32,
    pub scu_cm4_control: u32,
    pub scu_clock_stop: u32,
    pub scu_analog_mux: u32,
    pub scu_spi_mode: u32,
    pub aperture_selector: u32,
    pub spi_config_address: usize,
    pub spi_config: u32,
    pub spi_command: u32,
    pub spi_soc_reset: bool,
    pub spi_cs0_control: u32,
    pub spi_decode_windows: [u32; 4],
    pub spi_write_locks: [u32; 4],
}

const MAPPED_SAMPLE_WORDS: usize = 32;

/// The first 128 bytes from a configured flash aperture.
pub struct MappedReadSample {
    pub address: usize,
    pub control: u32,
    pub words: [u32; MAPPED_SAMPLE_WORDS],
}

/// SPI004 readbacks from a diagnostic write and restore.
pub struct CeControlProbe {
    pub original: u32,
    pub written: u32,
    pub readback: u32,
    pub restored: u32,
    pub lock_status: u32,
    pub restore_matches: bool,
}

impl SpiFlash {
    /// Read the controller and SCU state without changing routing or locks.
    pub fn controller_status(&self, controller: Controller) -> ControllerStatus {
        registers::controller_status(controller)
    }

    /// Select the direct master pads, then enable writes and configure
    /// the decode window and read control for each chip select.
    pub fn initialize(&mut self, controller: Controller) -> Result<(), Error> {
        registers::initialize(controller)
    }

    /// Issue JEDEC Read ID in user mode using the shared AHBC aperture.
    pub fn read_jedec_id(
        &mut self,
        controller: Controller,
        chip_select: u8,
        delay_us: impl FnMut(u32),
    ) -> Result<[u8; 3], Error> {
        registers::read_jedec_id(controller, chip_select, delay_us)
    }

    /// Issue JEDEC Read ID on FMC CE0 using the inherited boot decode window.
    pub fn read_fmc_jedec_id(&mut self, delay_us: impl FnMut(u32)) -> Result<[u8; 3], Error> {
        registers::read_fmc_jedec_id(delay_us)
    }

    /// Sample the SPI flash aperture using the controller's configured read mode.
    pub fn sample_mapped_reads(
        &mut self,
        controller: Controller,
        chip_select: u8,
    ) -> Result<MappedReadSample, Error> {
        registers::sample_mapped_reads(controller, chip_select)
    }

    /// Sample the FMC CE0 aperture using the inherited boot read mode.
    pub fn sample_fmc_mapped_reads(&mut self) -> Result<MappedReadSample, Error> {
        registers::sample_fmc_mapped_reads()
    }

    /// Read the same flash range through the CPU aperture and the controller DMA.
    /// Returns only after DMA has been stopped (except on `DmaStopFailed`).
    ///
    /// # Safety
    ///
    /// `destination` must be the physical bus address of exclusive, DMA-accessible
    /// RAM for `size_of_val(reference)` bytes. It must not alias the reference
    /// buffer. The caller is responsible for cache coherency and must keep the
    /// buffer reserved if DMA cannot be stopped. The flash must support the
    /// selected address mode and the requested range.
    pub unsafe fn dma_read(
        &mut self,
        target: DmaReadTarget,
        mode: AddressMode,
        offset: usize,
        destination: u32,
        reference: &mut [u32],
        delay_us: impl FnMut(u32),
    ) -> Result<DmaReadReport, Error> {
        let len = core::mem::size_of_val(reference);
        if len == 0
            || len > 1 << 25
            || offset % 4 != 0
            || destination % 4 != 0
            || destination.checked_add((len - 1) as u32).is_none()
        {
            return Err(Error::InvalidDmaRange);
        }
        checked_end(offset, len, mode.address_limit())?;
        registers::dma_read(target, mode, offset, destination, reference, delay_us)
    }

    /// Read NOR contents with opcode 0x03 and a three-byte address. The flash
    /// must already be in three-byte SPI mode. The requested range must fit
    /// both the address format and the selected controller decode window.
    pub fn read_3byte(
        &mut self,
        controller: Controller,
        chip_select: u8,
        offset: usize,
        buffer: &mut [u8],
        delay_us: impl FnMut(u32),
    ) -> Result<(), Error> {
        self.read(
            controller,
            chip_select,
            AddressMode::ThreeByte,
            offset,
            buffer,
            delay_us,
        )
    }

    /// Read using the selected address format. For dedicated four-byte
    /// opcodes, the caller must verify flash support for 0x13.
    pub fn read(
        &mut self,
        controller: Controller,
        chip_select: u8,
        mode: AddressMode,
        offset: usize,
        buffer: &mut [u8],
        delay_us: impl FnMut(u32),
    ) -> Result<(), Error> {
        self.read_command(
            controller,
            chip_select,
            registers::ReadCommand::Data(mode),
            offset,
            buffer,
            delay_us,
        )
    }

    /// Read the JEDEC SFDP address space (opcode 0x5a).
    pub fn read_sfdp(
        &mut self,
        controller: Controller,
        chip_select: u8,
        offset: usize,
        buffer: &mut [u8],
        delay_us: impl FnMut(u32),
    ) -> Result<(), Error> {
        self.read_command(
            controller,
            chip_select,
            registers::ReadCommand::Sfdp,
            offset,
            buffer,
            delay_us,
        )
    }

    fn read_command(
        &mut self,
        controller: Controller,
        chip_select: u8,
        operation: registers::ReadCommand,
        offset: usize,
        buffer: &mut [u8],
        delay_us: impl FnMut(u32),
    ) -> Result<(), Error> {
        if chip_select >= MASTER_CHIP_SELECT_COUNT {
            return Err(Error::InvalidChipSelect);
        }
        let end = checked_end(offset, buffer.len(), operation.address_limit())?;
        if buffer.is_empty() {
            return Ok(());
        }
        registers::with_read_window(controller, chip_select, operation, end, delay_us, |base| {
            registers::read_bytes(base + offset, buffer)
        })
    }

    /// Program bytes within one NOR page. The caller supplies the discovered
    /// page size, checks the device supports the specified address mode, and
    /// owns the destination. Existing contents must permit one-to-zero
    /// programming. This operation does not erase or retry a failed write.
    pub fn program_page(
        &mut self,
        controller: Controller,
        chip_select: u8,
        mode: AddressMode,
        offset: usize,
        page_size: usize,
        data: &[u8],
        delay_us: impl FnMut(u32),
    ) -> Result<(), Error> {
        if chip_select >= MASTER_CHIP_SELECT_COUNT {
            return Err(Error::InvalidChipSelect);
        }
        if data.is_empty()
            || !page_size.is_power_of_two()
            || data.len() > page_size - (offset % page_size)
        {
            return Err(Error::InvalidPageRange);
        }
        checked_end(offset, data.len(), mode.address_limit())?;
        registers::program_page(controller, chip_select, mode, offset, data, delay_us)
    }
}

impl AddressMode {
    const fn address_limit(self) -> usize {
        match self {
            Self::ThreeByte => 0x0100_0000,
            Self::FourByteOpcodes => usize::MAX,
        }
    }
}

fn checked_end(offset: usize, len: usize, limit: usize) -> Result<usize, Error> {
    offset
        .checked_add(len)
        .filter(|&end| end <= limit)
        .ok_or(Error::AddressOutOfRange)
}
