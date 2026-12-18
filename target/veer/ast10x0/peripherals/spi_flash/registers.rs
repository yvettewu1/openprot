// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

//! FMC, SPI master, and shared AHBC aperture MMIO for AST1040/AST1080 SSMCU.

use ast1080_cptra_ss_pac as device;

use core::marker::PhantomData;

use crate::{
    AddressMode, CeControlProbe, Controller, ControllerStatus, DmaReadReport, DmaReadTarget, Error,
    MAPPED_SAMPLE_WORDS, MASTER_CHIP_SELECT_COUNT, MappedReadSample,
};

// SSMCU CPU data window for SPI0/SPI1. Controller registers use the fixed PAC bases.
const SSMCU_SPI_DATA_WINDOW_BASE: usize = 0x3000_0000;
const SSMCU_FMC_DATA_WINDOW_BASE: usize = 0x4000_0000;
const FMC_DATA_WINDOW_SIZE: usize = 0x1000_0000;
const SPI_SOC_RESET: usize = 0x1e8;
const SPI_SOC_RESET_PROTECT: usize = 0x1f4;
// Aspeed assigns each chip select a 16 MiB decode window.
const CS_DECODE_SIZE: usize = 0x0100_0000;
const SPI_DATA_WINDOW_SIZE: usize = 4 * CS_DECODE_SIZE;
const DECODE_BASE: usize = 0x30;
const INTERRUPT_STATUS: usize = 0x08;
const DMA_RAM_ADDRESS_HIGH: usize = 0x7c;
const DMA_CONTROL: usize = 0x80;
const DMA_FLASH_ADDRESS: usize = 0x84;
const DMA_RAM_ADDRESS: usize = 0x88;
const DMA_LENGTH: usize = 0x8c;
const DMA_ENABLE: u32 = 1;
const DMA_COMPLETE: u32 = 1 << 11;
const DMA_WAIT_LIMIT_US: u32 = 100_000;
const AHBC_SELECTOR: usize = 0x1000_008c;
const MUX_MODE: usize = 0xd0;
const SPI_MODE: usize = 0xd4;
const RESET_EVENTS: usize = 0x070;
const RESET_STATUS: usize = 0x200;
const RESET_LOCK: usize = 0x210;
const CLOCK_STOP_STATUS: usize = 0x240;
const SPI0_RESET: u32 = 1 << 14;
const SPI1_RESET: u32 = 1 << 15;
const USER_MODE: u32 = 3;
const CS_STOP: u32 = 1 << 2;
const CLOCK_DIVIDER_MASK: u32 = 0x0f00_0f00;
const NORMAL_READ: u32 = 1;
// Aspeed's SSMCU sets FAST_READ (0x0b), eight dummy clocks, and HCLK/16.
const INITIAL_FAST_READ_CONTROL: u32 = (0x0b << 16) | (1 << 6);
const STATUS_BUSY: u8 = 1;
const STATUS_WRITE_ENABLE: u8 = 1 << 1;
const SFDP_DUMMY_BYTE: u32 = 1 << 6;
const READ_ID: u8 = 0x9f;

/// Exclusive access to FMC and the SPI masters and their SSMCU flash apertures.
pub struct SpiFlash {
    _exclusive: PhantomData<*mut ()>,
}

impl SpiFlash {
    /// # Safety
    /// The caller must run on the AST1040/AST1080 SSMCU with the SPI and FMC
    /// MMIO and flash apertures mapped. It must own the controllers, pin groups,
    /// and AHBC selector for this handle's lifetime. No other agent may drive
    /// these buses or access their apertures concurrently. Code and data used
    /// during an FMC transaction must reside outside the FMC aperture.
    pub const unsafe fn new() -> Self {
        Self {
            _exclusive: PhantomData,
        }
    }

    /// Read the SCU reset event log and both raw SPI SoC reset registers.
    /// This can run before the test takes ownership of the SPI controllers.
    pub fn reset_snapshot() -> (u32, [u32; 2]) {
        let scu = device::Scu::ptr() as usize;
        let spi_reset = [Controller::Spi0, Controller::Spi1].map(|controller| {
            let (spi, _, _) = spi_mapping(controller);
            read32(spi + SPI_SOC_RESET)
        });
        (read32(scu + RESET_EVENTS), spi_reset)
    }

    /// Read SCU900 without touching the CM4 reset controls.
    pub fn cm4_control_status() -> u32 {
        read32(device::Scu::ptr() as usize + 0x900)
    }

    /// Toggle a writable SPI00C byte-enable bit without issuing a flash command.
    /// Return the original and toggled readbacks.
    pub fn probe_command_register(&mut self, controller: Controller) -> Result<(u32, u32), Error> {
        let (spi, _, reset_bit) = spi_mapping(controller);
        let reset_status = read32(device::Scu::ptr() as usize + RESET_STATUS);
        if reset_status & reset_bit != 0 {
            return Err(Error::ControllerInReset(reset_status));
        }

        with_aperture(controller, || {
            const DATA_BYTE_0_DISABLE: u32 = 1;
            let mut command = SavedRegister::new(spi + 0x0c);
            let original = command.original;
            let toggled = command.update(DATA_BYTE_0_DISABLE, original ^ DATA_BYTE_0_DISABLE)?;
            command.keep();
            Ok((original, toggled))
        })
    }

    /// Write all ones to SPI004, capture the raw readback, and restore it.
    /// This diagnostic issues no flash traffic.
    pub fn probe_ce_control(&mut self, controller: Controller) -> Result<CeControlProbe, Error> {
        let (spi, _, reset_bit) = spi_mapping(controller);
        let reset_status = read32(device::Scu::ptr() as usize + RESET_STATUS);
        if reset_status & reset_bit != 0 {
            return Err(Error::ControllerInReset(reset_status));
        }

        with_aperture(controller, || {
            const WRITABLE_FIELDS: u32 = 0x00ff_ffff;
            let address = spi + 0x04;
            let lock_status = read32(spi + 0x1fc);
            let original = read32(address);
            let written = u32::MAX;
            write32(address, written);
            let readback = read32(address);
            write32(address, original);
            let restored = read32(address);
            Ok(CeControlProbe {
                original,
                written,
                readback,
                restored,
                lock_status,
                restore_matches: (original ^ restored) & WRITABLE_FIELDS == 0,
            })
        })
    }
}
pub(crate) enum ReadCommand {
    Data(AddressMode),
    Sfdp,
}

impl ReadCommand {
    pub(crate) const fn address_limit(&self) -> usize {
        match self {
            Self::Data(mode) => mode.address_limit(),
            Self::Sfdp => 0x0100_0000,
        }
    }
}

fn spi_mapping(controller: Controller) -> (usize, u32, u32) {
    match controller {
        Controller::Spi0 => (device::Spi1::ptr() as usize, 0x04, SPI0_RESET),
        Controller::Spi1 => (device::Spi2::ptr() as usize, 0x06, SPI1_RESET),
    }
}

pub(crate) fn controller_status(controller: Controller) -> ControllerStatus {
    let (spi, _, _) = spi_mapping(controller);
    let scu = device::Scu::ptr() as usize;
    ControllerStatus {
        scu_reset: read32(scu + RESET_STATUS),
        scu_reset_events: read32(scu + RESET_EVENTS),
        scu_reset_lock: read32(scu + RESET_LOCK),
        scu_cm4_control: SpiFlash::cm4_control_status(),
        scu_clock_stop: read32(scu + CLOCK_STOP_STATUS),
        scu_analog_mux: read32(scu + MUX_MODE),
        scu_spi_mode: read32(scu + SPI_MODE),
        aperture_selector: read32(AHBC_SELECTOR),
        spi_config_address: spi,
        spi_config: read32(spi),
        spi_command: read32(spi + 0x0c),
        spi_soc_reset: read32(spi + SPI_SOC_RESET) & 1 != 0,
        spi_cs0_control: read32(spi + 0x10),
        spi_decode_windows: core::array::from_fn(|cs| {
            if cs < usize::from(controller.decode_window_count()) {
                read32(spi + DECODE_BASE + cs * 4)
            } else {
                0
            }
        }),
        spi_write_locks: [
            read32(spi + 0x1f0),
            read32(spi + SPI_SOC_RESET_PROTECT),
            read32(spi + 0x1f8),
            read32(spi + 0x1fc),
        ],
    }
}

pub(crate) fn initialize(controller: Controller) -> Result<(), Error> {
    let (spi, _, reset_bit) = spi_mapping(controller);
    let scu = device::Scu::ptr() as usize;
    let reset_status = read32(scu + RESET_STATUS);
    if reset_status & reset_bit != 0 {
        return Err(Error::ControllerInReset(reset_status));
    }

    let mut config = SavedRegister::new(spi);
    let mut registers: [_; MASTER_CHIP_SELECT_COUNT as usize] = core::array::from_fn(|cs| {
        (
            SavedRegister::new(spi + DECODE_BASE + cs * 4),
            SavedRegister::new(spi + 0x10 + cs * 4),
        )
    });
    for (_, control) in &registers {
        if control.original & (USER_MODE | CS_STOP) == USER_MODE {
            return Err(Error::ActiveUserMode);
        }
    }

    prepare_config_writes(spi)?;

    // Aspeed's SSMCU routes the direct SPIM pads before configuring either CS.
    let pinmux = match controller {
        Controller::Spi0 => [
            (0x450, 0x7700_0000, 0x1100_0000), // CLK and DQ0
            (0x454, 0x0000_0777, 0x0000_0111), // DQ1 through DQ3
            (0x45c, 0x7000_0000, 0x1000_0000), // CS0
            (0x460, 0x0000_0007, 0x0000_0001), // CS1
        ],
        Controller::Spi1 => [
            (0x448, 0x0000_7700, 0x0000_1100), // CLK and DQ0
            (0x448, 0x0777_0000, 0x0111_0000), // DQ1 through DQ3
            (0x45c, 0x0070_0000, 0x0010_0000), // CS0
            (0x45c, 0x0700_0000, 0x0100_0000), // CS1
        ],
    };
    let mut pads =
        pinmux.map(|(offset, mask, value)| (SavedRegister::new(scu + offset), mask, value));
    for (pad, mask, value) in &mut pads {
        pad.update(*mask, *value)?;
    }

    // Roll back our configuration if a register write fails its readback.
    for (cs, (decode, control)) in registers.iter_mut().enumerate() {
        with_aperture(controller, || {
            let write_enable = 1 << (16 + cs);
            config.update(write_enable, write_enable)?;

            let start = cs * CS_DECODE_SIZE;
            let end = start + CS_DECODE_SIZE;
            decode.update(u32::MAX, (end as u32) | ((start as u32) >> 16))?;
            control.update(u32::MAX, INITIAL_FAST_READ_CONTROL)?;
            Ok(())
        })?;
    }
    for (decode, control) in registers {
        decode.keep();
        control.keep();
    }
    config.keep();
    for (pad, _, _) in pads {
        pad.keep();
    }
    Ok(())
}

fn prepare_config_writes(spi: usize) -> Result<(), Error> {
    if read32(spi + SPI_SOC_RESET) & 1 != 0 {
        // WLOCK1 is write-once. Retain the configuration across the asserted
        // SoC reset so the SSMCU can update the covered registers on A0.
        let address = spi + SPI_SOC_RESET_PROTECT;
        if read32(address) == u32::MAX {
            return Ok(());
        }
        write32(address, u32::MAX);
        let observed = read32(address);
        if observed != u32::MAX {
            return Err(Error::RegisterReadback {
                address,
                mask: u32::MAX,
                expected: u32::MAX,
                observed,
            });
        }
    }
    Ok(())
}

pub(crate) fn with_read_window<T>(
    controller: Controller,
    cs: u8,
    operation: ReadCommand,
    required_window: usize,
    mut delay_us: impl FnMut(u32),
    read: impl FnOnce(usize) -> T,
) -> Result<T, Error> {
    with_window(
        controller,
        cs,
        required_window,
        &mut delay_us,
        |spi, control_address, flash, _| {
            with_read_control(spi, cs, control_address, operation, || Ok(read(flash)))
        },
    )
}

fn with_read_control<T>(
    spi: usize,
    cs: u8,
    control_address: usize,
    operation: ReadCommand,
    read: impl FnOnce() -> Result<T, Error>,
) -> Result<T, Error> {
    let (opcode, timing, four_byte) = match operation {
        ReadCommand::Data(AddressMode::ThreeByte) => (0x03, 0, false),
        ReadCommand::Data(AddressMode::FourByteOpcodes) => (0x13, 0, true),
        ReadCommand::Sfdp => (0x5a, SFDP_DUMMY_BYTE, false),
    };
    let mut address_mode = SavedRegister::new(spi + 0x04);
    let mask = (1 << cs) | (1 << (cs + 4));
    address_mode.update(mask, if four_byte { mask } else { 0 })?;
    let mut command = SavedRegister::new(spi + 0x0c);
    command.update(0xff, 0)?;
    let mut control = SavedRegister::new(control_address);
    // Zero encodes HCLK/16 for the clock divider.
    control.update(u32::MAX, (opcode << 16) | timing | NORMAL_READ)?;
    read()
}

pub(crate) fn dma_read(
    target: DmaReadTarget,
    mode: AddressMode,
    offset: usize,
    destination: u32,
    reference: &mut [u32],
    mut delay_us: impl FnMut(u32),
) -> Result<DmaReadReport, Error> {
    let (cs, aperture_base) = match target {
        DmaReadTarget::FmcCe0 => (0, SSMCU_FMC_DATA_WINDOW_BASE),
        DmaReadTarget::Spi0(cs) => (cs, SSMCU_SPI_DATA_WINDOW_BASE),
    };
    let len = core::mem::size_of_val(reference);
    let mut transfer = |spi, control_address, flash, delay: &mut dyn FnMut(u32)| {
        let control = read32(spi + DMA_CONTROL);
        if control & DMA_ENABLE != 0 {
            return Err(Error::DmaBusy(control));
        }
        let cpu_address = flash + offset;
        // SPI084 takes the address relative to this controller's aperture,
        // including the selected chip's decode offset.
        let flash_address = (cpu_address - aperture_base) as u32;
        with_read_control(spi, cs, control_address, ReadCommand::Data(mode), || {
            for (index, word) in reference.iter_mut().enumerate() {
                *word = read32(cpu_address + index * size_of::<u32>());
            }
            let status = transfer_dma(spi, flash_address, destination, len, delay)?;
            Ok(DmaReadReport {
                cpu_address,
                flash_address,
                status,
            })
        })
    };

    match target {
        DmaReadTarget::FmcCe0 => {
            let fmc = device::Spi::ptr() as usize;
            let start = decode_window_start(fmc, 0, 4, FMC_DATA_WINDOW_SIZE, offset + len)?;
            let control_address = fmc + 0x10;
            if read32(control_address) & (USER_MODE | CS_STOP) == USER_MODE {
                return Err(Error::ActiveUserMode);
            }
            transfer(fmc, control_address, aperture_base + start, &mut delay_us)
        }
        DmaReadTarget::Spi0(cs) => {
            with_window(Controller::Spi0, cs, offset + len, &mut delay_us, transfer)
        }
    }
}

fn transfer_dma(
    spi: usize,
    flash: u32,
    destination: u32,
    len: usize,
    delay_us: &mut dyn FnMut(u32),
) -> Result<u32, Error> {
    let control = spi + DMA_CONTROL;
    write32(control, 0);
    let status = read32(spi + INTERRUPT_STATUS);
    if status & DMA_COMPLETE != 0 {
        return Err(Error::DmaStaleCompletion(status));
    }
    let mut high = SavedRegister::new(spi + DMA_RAM_ADDRESS_HIGH);
    let mut source = SavedRegister::new(spi + DMA_FLASH_ADDRESS);
    let mut ram = SavedRegister::new(spi + DMA_RAM_ADDRESS);
    let mut length = SavedRegister::new(spi + DMA_LENGTH);
    high.update(0xff, 0)?;
    source.update(u32::MAX, flash)?;
    ram.update(u32::MAX, destination)?;
    length.update((1 << 25) - 1, (len - 1) as u32)?;

    // DMA_DIR_TX is clear for reads from flash to RAM.
    write32(control, DMA_ENABLE);
    let mut status = read32(spi + INTERRUPT_STATUS);
    for _ in 0..DMA_WAIT_LIMIT_US {
        if status & DMA_COMPLETE != 0 {
            break;
        }
        delay_us(1);
        status = read32(spi + INTERRUPT_STATUS);
    }
    write32(control, 0);
    let stopped = read32(control);
    if stopped & DMA_ENABLE != 0 {
        // Leave the DMA addresses alone if the engine is still enabled.
        high.keep();
        source.keep();
        ram.keep();
        length.keep();
        return Err(Error::DmaStopFailed(stopped));
    }
    if status & DMA_COMPLETE == 0 {
        return Err(Error::DmaTimeout(status));
    }
    fence_io();
    Ok(status)
}

fn with_window<T>(
    controller: Controller,
    cs: u8,
    required_window: usize,
    delay_us: &mut impl FnMut(u32),
    operation: impl FnOnce(usize, usize, usize, &mut dyn FnMut(u32)) -> Result<T, Error>,
) -> Result<T, Error> {
    if cs >= MASTER_CHIP_SELECT_COUNT {
        return Err(Error::InvalidChipSelect);
    }
    let (spi, _, reset_bit) = spi_mapping(controller);
    let reset_status = read32(device::Scu::ptr() as usize + RESET_STATUS);
    if reset_status & reset_bit != 0 {
        return Err(Error::ControllerInReset(reset_status));
    }

    let start = decode_window_start(
        spi,
        cs,
        controller.decode_window_count(),
        SPI_DATA_WINDOW_SIZE,
        required_window,
    )?;
    let control_address = spi + 0x10 + usize::from(cs) * 4;
    let original_control = read32(control_address);
    if original_control & USER_MODE == USER_MODE && original_control & CS_STOP == 0 {
        return Err(Error::ActiveUserMode);
    }
    // The CPU uses the selected chip's decode offset within the SSMCU aperture.
    let data_port = SSMCU_SPI_DATA_WINDOW_BASE + start;
    with_aperture(controller, || {
        operation(spi, control_address, data_port, delay_us)
    })
}

fn decode_window_start(
    spi: usize,
    cs: u8,
    decode_window_count: u8,
    aperture_size: usize,
    required_window: usize,
) -> Result<usize, Error> {
    let decode = read32(spi + DECODE_BASE + usize::from(cs) * 4);
    let [start, end] = decode_bounds(decode);
    if start >= end {
        return Err(Error::DecodeWindowDisabled(decode));
    }
    if end > aperture_size {
        return Err(Error::DecodeOutsideAperture(decode));
    }
    if required_window > end - start {
        return Err(Error::AddressOutOfRange);
    }
    let overlaps = (0..usize::from(decode_window_count))
        .filter(|&other| other != usize::from(cs))
        .any(|other| {
            let [other_start, other_end] = decode_bounds(read32(spi + DECODE_BASE + other * 4));
            other_start < other_end && start < other_end && other_start < end
        });
    if overlaps {
        return Err(Error::OverlappingDecodeWindow(decode));
    }

    Ok(start)
}

fn with_aperture<T>(
    controller: Controller,
    operation: impl FnOnce() -> Result<T, Error>,
) -> Result<T, Error> {
    let (_, aperture_selector, _) = spi_mapping(controller);
    let mut aperture = SavedRegister::new(AHBC_SELECTOR);
    aperture.update(0xff, aperture_selector)?;
    operation()
}

pub(crate) fn program_page(
    controller: Controller,
    cs: u8,
    address_mode: AddressMode,
    offset: usize,
    data: &[u8],
    mut delay_us: impl FnMut(u32),
) -> Result<(), Error> {
    // User-mode transactions stream bytes through the first address in the
    // selected aperture. The NOR address is sent explicitly on the wire.
    with_window(
        controller,
        cs,
        0,
        &mut delay_us,
        |spi, control_address, flash, delay| {
            let mut command = SavedRegister::new(spi + 0x0c);
            command.update(0xff, 0)?;
            let mut control = SavedRegister::new(control_address);

            if read_status(&mut control, flash)? & STATUS_BUSY != 0 {
                return Err(Error::FlashBusy);
            }
            user_transaction(&mut control, flash, &[0x06], &[], || {})?;
            let status = read_status(&mut control, flash)?;
            if status & (STATUS_BUSY | STATUS_WRITE_ENABLE) != STATUS_WRITE_ENABLE {
                return Err(Error::WriteEnableRejected(status));
            }

            let [a, b, c, d] = (offset as u32).to_be_bytes();
            let result = match address_mode {
                AddressMode::ThreeByte => {
                    user_transaction(&mut control, flash, &[0x02, b, c, d], data, || {})
                }
                AddressMode::FourByteOpcodes => {
                    user_transaction(&mut control, flash, &[0x12, a, b, c, d], data, || {})
                }
            };
            if let Err(error) = result {
                if read_status(&mut control, flash).is_ok_and(|status| {
                    status & (STATUS_BUSY | STATUS_WRITE_ENABLE) == STATUS_WRITE_ENABLE
                }) {
                    let _ = user_transaction(&mut control, flash, &[0x04], &[], || {});
                }
                return Err(error);
            }

            for _ in 0..1000 {
                delay(100);
                let status = read_status(&mut control, flash)?;
                if status & STATUS_BUSY == 0 {
                    if status & STATUS_WRITE_ENABLE != 0 {
                        user_transaction(&mut control, flash, &[0x04], &[], || {})?;
                        return Err(Error::ProgramNotAccepted(status));
                    }
                    return Ok(());
                }
            }
            Err(Error::ProgramTimeout)
        },
    )
}

fn read_status(control: &mut SavedRegister, flash: usize) -> Result<u8, Error> {
    user_transaction(control, flash, &[0x05], &[], || {
        let mut status = [0];
        read_bytes(flash, &mut status);
        status[0]
    })
}

fn user_transaction<T>(
    control: &mut SavedRegister,
    flash: usize,
    header: &[u8],
    payload: &[u8],
    read: impl FnOnce() -> T,
) -> Result<T, Error> {
    let active = (control.original & CLOCK_DIVIDER_MASK) | USER_MODE;
    let inactive = active | CS_STOP;
    control.update(u32::MAX, inactive)?;
    if let Err(error) = control.update(u32::MAX, active) {
        let _ = control.update(u32::MAX, inactive);
        return Err(error);
    }
    for &byte in header.iter().chain(payload) {
        // SAFETY: User mode is selected and the active aperture is owned.
        unsafe { core::ptr::with_exposed_provenance_mut::<u8>(flash).write_volatile(byte) };
        fence_io();
    }
    let result = read();
    control.update(u32::MAX, inactive)?;
    Ok(result)
}

pub(crate) fn read_jedec_id(
    controller: Controller,
    cs: u8,
    mut delay_us: impl FnMut(u32),
) -> Result<[u8; 3], Error> {
    with_window(
        controller,
        cs,
        0,
        &mut delay_us,
        |spi, control_address, data_port, delay| {
            read_id_at(spi, control_address, data_port, delay, |data_port| {
                if controller == Controller::Spi1 {
                    return read_id_word(data_port);
                }

                let mut id = [0; 3];
                for byte in &mut id {
                    // SAFETY: The selected aperture is an active SPI user-mode data port.
                    *byte = unsafe {
                        core::ptr::with_exposed_provenance::<u8>(data_port).read_volatile()
                    };
                    fence_io();
                }
                id
            })
        },
    )
}

pub(crate) fn read_fmc_jedec_id(mut delay_us: impl FnMut(u32)) -> Result<[u8; 3], Error> {
    let fmc = device::Spi::ptr() as usize;
    let start = decode_window_start(fmc, 0, 4, FMC_DATA_WINDOW_SIZE, 0)?;
    let control_address = fmc + 0x10;
    if read32(control_address) & (USER_MODE | CS_STOP) == USER_MODE {
        return Err(Error::ActiveUserMode);
    }

    // Keep FMC CE0's inherited decode and pinmux, and grant
    // only the controller-side write enable needed to send the JEDEC opcode.
    prepare_config_writes(fmc)?;
    let mut config = SavedRegister::new(fmc);
    const CE0_WE: u32 = 1 << 16;
    config.update(CE0_WE, CE0_WE)?;
    let result = read_id_at(
        fmc,
        control_address,
        SSMCU_FMC_DATA_WINDOW_BASE + start,
        &mut delay_us,
        read_id_word,
    );
    config.restore()?;
    result
}

const MAPPED_SAMPLE_SIZE: usize = MAPPED_SAMPLE_WORDS * size_of::<u32>();

pub(crate) fn sample_mapped_reads(
    controller: Controller,
    cs: u8,
) -> Result<MappedReadSample, Error> {
    with_window(
        controller,
        cs,
        MAPPED_SAMPLE_SIZE,
        &mut |_| {},
        |_, control_address, address, _| sample_aperture(control_address, address),
    )
}

pub(crate) fn sample_fmc_mapped_reads() -> Result<MappedReadSample, Error> {
    let fmc = device::Spi::ptr() as usize;
    let start = decode_window_start(fmc, 0, 4, FMC_DATA_WINDOW_SIZE, MAPPED_SAMPLE_SIZE)?;
    sample_aperture(fmc + 0x10, SSMCU_FMC_DATA_WINDOW_BASE + start)
}

fn sample_aperture(control_address: usize, address: usize) -> Result<MappedReadSample, Error> {
    let control = read32(control_address);
    // Mode 0 is AutoRead. Mode 1 is NormalRead.
    if control & USER_MODE > NORMAL_READ {
        return Err(Error::NotMappedReadMode(control));
    }
    let words = core::array::from_fn(|word| read32(address + word * size_of::<u32>()));
    fence_io();
    Ok(MappedReadSample {
        address,
        control,
        words,
    })
}

fn read_id_word(data_port: usize) -> [u8; 3] {
    // Aspeed's driver reads short responses with one 32-bit aperture load.
    let [manufacturer, memory_type, capacity, _] = read32(data_port).to_le_bytes();
    fence_io();
    [manufacturer, memory_type, capacity]
}

fn read_id_at(
    spi: usize,
    control_address: usize,
    data_port: usize,
    delay: &mut dyn FnMut(u32),
    read_response: impl FnOnce(usize) -> [u8; 3],
) -> Result<[u8; 3], Error> {
    let mut command = SavedRegister::new(spi + 0x0c);
    command.update(0xff, 0)?;
    let mut control = SavedRegister::new(control_address);
    let result = user_transaction(&mut control, data_port, &[READ_ID], &[], || {
        delay(2);
        read_response(data_port)
    });
    let control_restore = control.restore();
    let command_restore = command.restore();
    control_restore?;
    command_restore?;
    let id = result?;
    if id == [0xff; 3] || id == [0; 3] {
        return Err(Error::NoResponse(id));
    }
    Ok(id)
}

pub(crate) fn read_bytes(address: usize, buffer: &mut [u8]) {
    for (index, byte) in buffer.iter_mut().enumerate() {
        // SAFETY: The driver read back the active decode window and checked
        // the entire range before invoking this reader.
        *byte =
            unsafe { core::ptr::with_exposed_provenance::<u8>(address + index).read_volatile() };
    }
}

fn decode_bounds(window: u32) -> [usize; 2] {
    [
        ((window & 0xffff) as usize) << 16,
        ((window >> 16) as usize) << 16,
    ]
}

fn read32(address: usize) -> u32 {
    // SAFETY: Callers supply aligned SSMCU register or flash aperture addresses.
    unsafe { core::ptr::with_exposed_provenance::<u32>(address).read_volatile() }
}

fn write32(address: usize, value: u32) {
    // SAFETY: The SpiFlash handle owns the aligned register addresses it uses.
    unsafe { core::ptr::with_exposed_provenance_mut::<u32>(address).write_volatile(value) };
    fence_io();
}

fn fence_io() {
    // SAFETY: The I/O fence orders device accesses and uses no memory operands.
    unsafe { core::arch::asm!("fence iorw, iorw", options(nostack)) };
}

struct SavedRegister {
    address: usize,
    original: u32,
    changed_mask: u32,
}

impl SavedRegister {
    fn new(address: usize) -> Self {
        Self {
            address,
            original: read32(address),
            changed_mask: 0,
        }
    }

    fn keep(mut self) {
        self.changed_mask = 0;
    }

    fn restore(mut self) -> Result<(), Error> {
        self.update(self.changed_mask, self.original)?;
        self.keep();
        Ok(())
    }

    fn update(&mut self, mask: u32, value: u32) -> Result<u32, Error> {
        self.changed_mask |= mask;
        write32(
            self.address,
            (read32(self.address) & !mask) | (value & mask),
        );
        let observed = read32(self.address);
        if observed & mask == value & mask {
            Ok(observed)
        } else {
            Err(Error::RegisterReadback {
                address: self.address,
                mask,
                expected: value & mask,
                observed,
            })
        }
    }
}

impl Drop for SavedRegister {
    fn drop(&mut self) {
        if self.changed_mask != 0 {
            let current = read32(self.address);
            write32(
                self.address,
                (current & !self.changed_mask) | (self.original & self.changed_mask),
            );
        }
    }
}
