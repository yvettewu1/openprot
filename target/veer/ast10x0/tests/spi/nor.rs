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
const SPI0_WRITE_OFFSET: usize = 0x0010_0000;
// Generated once so the readback can be compared with the exact bytes sent.
const SPI0_WRITE_PAYLOADS: [[u8; 128]; 2] = [
    [
        0x38, 0x83, 0x59, 0x22, 0xe0, 0x63, 0xa9, 0x07, 0x23, 0x89, 0x65, 0x08, 0x4a, 0xd3, 0xce,
        0xf4, 0xf3, 0x3a, 0x0f, 0x45, 0xee, 0x73, 0x05, 0x92, 0xd2, 0x1e, 0x9f, 0x40, 0x00, 0xd0,
        0x43, 0xe5, 0x62, 0x97, 0xa6, 0xbc, 0x18, 0x05, 0xbe, 0x77, 0x01, 0xeb, 0x1b, 0x97, 0xf2,
        0x1c, 0x62, 0x67, 0xab, 0xe0, 0x11, 0x77, 0x4e, 0xed, 0xf4, 0x17, 0xd4, 0xd8, 0x0c, 0x9c,
        0x79, 0xcb, 0xc8, 0xd2, 0x3c, 0x42, 0x5c, 0xf6, 0xa8, 0x85, 0x51, 0x3b, 0xfa, 0xe8, 0x7f,
        0xc6, 0x95, 0xcc, 0x44, 0x2e, 0x62, 0x8e, 0xf6, 0xc4, 0xea, 0xec, 0xa9, 0xee, 0x5a, 0x30,
        0x6e, 0x28, 0x8b, 0x8a, 0x4a, 0x44, 0x0e, 0xb0, 0xae, 0x1e, 0x4b, 0xed, 0xa6, 0x3d, 0xd1,
        0x64, 0xa1, 0x0e, 0x33, 0x19, 0xf5, 0x82, 0x85, 0xd9, 0x08, 0x26, 0x00, 0x1b, 0xc5, 0xf3,
        0x9f, 0xcf, 0x58, 0x66, 0x69, 0xf8, 0x43, 0xe6,
    ],
    [
        0x92, 0x2c, 0x16, 0x10, 0x83, 0x18, 0x18, 0x9f, 0x05, 0x85, 0x9f, 0xac, 0xa6, 0xfb, 0xfb,
        0x3e, 0x71, 0x9d, 0x1b, 0x8e, 0xe9, 0x63, 0x5f, 0xb3, 0x2c, 0xd3, 0xc0, 0xe9, 0x14, 0xce,
        0xee, 0xc7, 0x3b, 0xfa, 0x92, 0x9f, 0x4e, 0x43, 0xb4, 0x5e, 0x3b, 0x82, 0x03, 0xf0, 0x37,
        0x52, 0x9f, 0x07, 0x94, 0xce, 0xf0, 0x39, 0x27, 0xad, 0xc6, 0x51, 0x90, 0x34, 0x28, 0xb1,
        0xe6, 0x51, 0x8e, 0xe3, 0x36, 0x5e, 0x3e, 0x41, 0xa5, 0xd9, 0xec, 0x28, 0xcf, 0x9a, 0x52,
        0x5b, 0xc5, 0x66, 0x74, 0x8f, 0x20, 0x02, 0xb1, 0xac, 0x14, 0x2b, 0x39, 0x64, 0x9c, 0x29,
        0x0b, 0xcf, 0xe9, 0xf5, 0xe2, 0xad, 0xb2, 0x5e, 0xdc, 0x3d, 0x3c, 0xb1, 0xe3, 0x5f, 0x5f,
        0xb9, 0x80, 0x60, 0x44, 0x1c, 0xde, 0xa5, 0x8d, 0x44, 0x0c, 0xc7, 0x7d, 0x1d, 0xf6, 0xd0,
        0x2f, 0x31, 0x91, 0x9a, 0x4e, 0x4c, 0xf2, 0xa3,
    ],
];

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
        report_error(error);
    }
}

pub fn test_spi0_write(flash: &mut SpiFlash, cs: u8) -> bool {
    match run_spi0_write(flash, cs) {
        Ok(()) => true,
        Err(error) => {
            report_error(error);
            false
        }
    }
}

fn run_spi0_write(flash: &mut SpiFlash, cs: u8) -> Result<(), TestError> {
    let controller = Controller::Spi0;
    let id = flash.read_jedec_id(controller, cs, board::delay_us)?;
    if flash.read_jedec_id(controller, cs, board::delay_us)? != id {
        return Err(TestError::JedecMismatch);
    }
    print(format_args!(
        "  JEDEC ID {id:02x?}, scratch offset {SPI0_WRITE_OFFSET:#010x}\n"
    ));
    let geometry = discover(flash, controller, cs)?;
    let payload = SPI0_WRITE_PAYLOADS
        .get(usize::from(cs))
        .ok_or(Error::InvalidChipSelect)?;
    program_scratch(flash, controller, cs, &geometry, SPI0_WRITE_OFFSET, payload)
}

fn report_error(error: TestError) {
    match error {
        TestError::Spi(error) => print(format_args!("  flash test failed: {error:?}\n")),
        TestError::InvalidSfdp => print(format_args!("  array test skipped: invalid SFDP\n")),
        TestError::AddressMode => print(format_args!(
            "  array test skipped: unsupported address format\n"
        )),
        TestError::JedecMismatch => {
            print(format_args!("  program skipped: inconsistent JEDEC ID\n"))
        }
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
        TestError::ReadMismatch => print(format_args!("  array read failed: inconsistent bytes\n")),
        TestError::ProgramMismatch => print(format_args!("  program readback mismatch\n")),
    }
}

enum TestError {
    Spi(Error),
    InvalidSfdp,
    AddressMode,
    WrongId,
    JedecMismatch,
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
    program_scratch(flash, controller, cs, &geometry, scratch.offset, &PATTERN)
}

fn program_scratch<const N: usize>(
    flash: &mut SpiFlash,
    controller: Controller,
    cs: u8,
    geometry: &Geometry,
    offset: usize,
    payload: &[u8; N],
) -> Result<(), TestError> {
    if !geometry.can_program {
        return Err(TestError::ProgramUnsupported);
    }
    let end = offset.checked_add(N).ok_or(TestError::ScratchRange)?;
    if offset == 0
        || end as u64 > geometry.capacity
        || N > geometry.page_size - offset % geometry.page_size
    {
        return Err(TestError::ScratchRange);
    }
    let mut readback = [0; N];
    flash.read(
        controller,
        cs,
        geometry.mode,
        offset,
        &mut readback,
        board::delay_us,
    )?;
    if readback != [0xff; N] {
        return Err(TestError::ScratchUsed);
    }
    if cfg!(feature = "spi_write") {
        print_spi0_words(cs, "write payload", offset, payload);
    }
    flash.program_page(
        controller,
        cs,
        geometry.mode,
        offset,
        geometry.page_size,
        payload,
        board::delay_us,
    )?;
    flash.read(
        controller,
        cs,
        geometry.mode,
        offset,
        &mut readback,
        board::delay_us,
    )?;
    if cfg!(feature = "spi_write") {
        print_spi0_words(cs, "readback", offset, &readback);
    }
    if let Some((index, (expected, actual))) = payload
        .iter()
        .zip(&readback)
        .enumerate()
        .find(|(_, (expected, actual))| expected != actual)
    {
        print(format_args!(
            "  flash offset {:#010x} expected {expected:02x}, read {actual:02x}\n",
            offset + index,
        ));
        return Err(TestError::ProgramMismatch);
    }
    print(format_args!(
        "  program and readback passed at {offset:#010x} ({N} bytes)\n"
    ));
    Ok(())
}

fn print_spi0_words(cs: u8, label: &str, offset: usize, bytes: &[u8]) {
    print(format_args!(
        "SPI0 CS{cs} {label} ({} bytes)\n",
        bytes.len()
    ));
    for (row, data) in bytes.chunks_exact(16).enumerate() {
        let [a, b, c, d] = core::array::from_fn(|word| {
            let start = word * 4;
            u32::from_le_bytes([
                data[start],
                data[start + 1],
                data[start + 2],
                data[start + 3],
            ])
        });
        let address = offset + row * 16;
        print(format_args!(
            "  {address:#010x}: {a:08x} {b:08x} {c:08x} {d:08x}\n"
        ));
    }
}

#[cfg(feature = "spi_dma_read")]
pub fn dma_read_mode(flash: &mut SpiFlash, cs: u8, end: usize) -> Option<AddressMode> {
    match discover(flash, Controller::Spi0, cs) {
        Ok(geometry) if end as u64 <= geometry.capacity => Some(geometry.mode),
        Ok(_) => {
            print(format_args!("  DMA read range exceeds flash capacity\n"));
            None
        }
        Err(error) => {
            report_error(error);
            None
        }
    }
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
