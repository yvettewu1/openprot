// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

use ast1080_spi_flash::{AddressMode, Controller, Error, SpiFlash};
use util_sfdp::{BasicFlashParams, ParameterHeader, SfdpHeader};

use crate::{board, print};

const FOUR_BYTE_INSTRUCTION_ID: (u8, u8) = (0x84, 0xff);
const FOUR_BYTE_READ: u32 = 1 << 0;
const FOUR_BYTE_PROGRAM: u32 = 1 << 6;
const BASIC_TABLE_BYTES: usize = 11 * 4;
const PATTERN: [u8; 16] = *b"OPENPROT-SPI-001";

pub struct Scratch {
    pub controller: Controller,
    pub chip_select: u8,
    pub expected_id: [u8; 3],
    pub offset: usize,
}

// Enable only for a known, disposable, erased flash location.
pub const SCRATCH: Option<Scratch> = None;

struct Geometry {
    mode: AddressMode,
    capacity: u64,
    page_size: usize,
    can_program: bool,
}

pub fn test_flash(flash: &mut SpiFlash, controller: Controller, cs: u8, id: [u8; 3]) {
    if let Err(error) = run(flash, controller, cs, id) {
        match error {
            TestError::Spi(error) => print(format_args!("  flash test failed: {error:?}\n")),
            TestError::InvalidSfdp => print(format_args!("  array test skipped: invalid SFDP\n")),
            TestError::AddressMode => print(format_args!(
                "  array test skipped: unsupported address format\n"
            )),
            TestError::WrongId => print(format_args!(
                "  program skipped: scratch JEDEC ID mismatch\n"
            )),
            TestError::ScratchRange => {
                print(format_args!("  program skipped: invalid scratch range\n"))
            }
            TestError::ScratchUsed => print(format_args!(
                "  program skipped: scratch bytes are in use\n"
            )),
            TestError::ProgramUnsupported => {
                print(format_args!("  program skipped: unsupported SFDP opcode\n"))
            }
            TestError::ReadMismatch => {
                print(format_args!("  array read failed: inconsistent bytes\n"))
            }
            TestError::ProgramMismatch => print(format_args!("  program readback mismatch\n")),
        }
    }
}

enum TestError {
    Spi(Error),
    InvalidSfdp,
    AddressMode,
    WrongId,
    ScratchRange,
    ScratchUsed,
    ProgramUnsupported,
    ReadMismatch,
    ProgramMismatch,
}

impl From<Error> for TestError {
    fn from(error: Error) -> Self {
        Self::Spi(error)
    }
}

fn run(flash: &mut SpiFlash, controller: Controller, cs: u8, id: [u8; 3]) -> Result<(), TestError> {
    let geometry = discover(flash, controller, cs)?;
    let mut first = [0; PATTERN.len()];
    let mut second = [0; PATTERN.len()];
    flash.read(
        controller,
        cs,
        geometry.mode,
        0,
        &mut first,
        board::delay_us,
    )?;
    flash.read(
        controller,
        cs,
        geometry.mode,
        0,
        &mut second,
        board::delay_us,
    )?;
    if first != second {
        return Err(TestError::ReadMismatch);
    }
    print(format_args!(
        "  SFDP and repeated 16-byte array read passed\n"
    ));

    let Some(scratch) = SCRATCH.filter(|s| s.controller == controller && s.chip_select == cs)
    else {
        return Ok(());
    };
    if scratch.expected_id != id {
        return Err(TestError::WrongId);
    }
    if !geometry.can_program {
        return Err(TestError::ProgramUnsupported);
    }
    let end = scratch
        .offset
        .checked_add(PATTERN.len())
        .ok_or(TestError::ScratchRange)?;
    if scratch.offset == 0
        || end as u64 > geometry.capacity
        || PATTERN.len() > geometry.page_size - scratch.offset % geometry.page_size
    {
        return Err(TestError::ScratchRange);
    }
    flash.read(
        controller,
        cs,
        geometry.mode,
        scratch.offset,
        &mut first,
        board::delay_us,
    )?;
    if first != [0xff; PATTERN.len()] {
        return Err(TestError::ScratchUsed);
    }
    flash.program_page(
        controller,
        cs,
        geometry.mode,
        scratch.offset,
        geometry.page_size,
        &PATTERN,
        board::delay_us,
    )?;
    flash.read(
        controller,
        cs,
        geometry.mode,
        scratch.offset,
        &mut second,
        board::delay_us,
    )?;
    if second != PATTERN {
        return Err(TestError::ProgramMismatch);
    }
    print(format_args!(
        "  program and readback passed at {:#010x}\n",
        scratch.offset
    ));
    Ok(())
}

fn discover(flash: &mut SpiFlash, controller: Controller, cs: u8) -> Result<Geometry, TestError> {
    let mut header = [0; 8];
    flash.read_sfdp(controller, cs, 0, &mut header, board::delay_us)?;
    let header = SfdpHeader::parse(&header).map_err(|_| TestError::InvalidSfdp)?;
    let mut basic = None;
    let mut four_byte = None;
    for index in 0..header.num_param_headers() {
        let mut bytes = [0; 8];
        flash.read_sfdp(controller, cs, 8 + index * 8, &mut bytes, board::delay_us)?;
        let entry = ParameterHeader::parse(&bytes).map_err(|_| TestError::InvalidSfdp)?;
        if entry.major != 1 {
            continue;
        }
        if entry.is_basic_flash() && usize::from(entry.dwords) * 4 >= BASIC_TABLE_BYTES {
            basic = Some(entry);
        }
        if (entry.id_lsb, entry.id_msb) == FOUR_BYTE_INSTRUCTION_ID && entry.dwords >= 2 {
            four_byte = Some(entry);
        }
    }
    let basic = basic.ok_or(TestError::InvalidSfdp)?;
    let mut bytes = [0; BASIC_TABLE_BYTES];
    flash.read_sfdp(
        controller,
        cs,
        basic.pointer as usize,
        &mut bytes,
        board::delay_us,
    )?;
    let params = BasicFlashParams::parse(&bytes).map_err(|_| TestError::InvalidSfdp)?;
    let capacity = params.density_bits().map_err(|_| TestError::InvalidSfdp)? / 8;
    let page_size = params.page_size() as usize;
    if capacity < PATTERN.len() as u64 || !page_size.is_power_of_two() {
        return Err(TestError::InvalidSfdp);
    }

    // BFPT DWORD 1 bits 18:17 encode the supported address byte counts.
    let address_bytes = (bytes[2] >> 1) & 3;
    let (mode, can_program) = match address_bytes {
        0 => (AddressMode::ThreeByte, true),
        1 | 2 => {
            let entry = four_byte.ok_or(TestError::AddressMode)?;
            let mut capabilities = [0; 4];
            flash.read_sfdp(
                controller,
                cs,
                entry.pointer as usize,
                &mut capabilities,
                board::delay_us,
            )?;
            let capabilities = u32::from_le_bytes(capabilities);
            if capabilities & FOUR_BYTE_READ == 0 {
                return Err(TestError::AddressMode);
            }
            (
                AddressMode::FourByteOpcodes,
                capabilities & FOUR_BYTE_PROGRAM != 0,
            )
        }
        _ => return Err(TestError::AddressMode),
    };
    Ok(Geometry {
        mode,
        capacity,
        page_size,
        can_program,
    })
}
