// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
//! Shared external MCTP transport checks for CM4 and SSMCU test images.
//! The selected HCI driver supplies the generic APIs; this crate owns no MMIO,
//! startup, memory, interrupts or session lifetime. It is not an MCTP stack.
#![no_std]

pub type Result<T> = core::result::Result<T, &'static str>;
pub type Log = for<'a> fn(&str, core::fmt::Arguments<'a>);
pub const ROUNDS: u8 = 6;
pub const RX_CAPACITY: usize = 128;

macro_rules! info {
    ($log:expr, $($arg:tt)*) => {
        $log("INF", format_args!($($arg)*))
    };
}
macro_rules! error {
    ($log:expr, $($arg:tt)*) => {
        $log("ERR", format_args!($($arg)*))
    };
}

pub mod controller;
pub mod target;

pub fn mode_name(io: i3c_hci::IoMode) -> &'static str {
    match io {
        i3c_hci::IoMode::Pio => "PIO",
        i3c_hci::IoMode::Dma => "DMA",
    }
}

/// CRC-8 polynomial 0x07, including the I3C address/direction byte.
fn crc8(address_byte: u8, data: &[u8]) -> u8 {
    let mut crc = 0u8;
    for byte in core::iter::once(address_byte).chain(data.iter().copied()) {
        crc ^= byte;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0x07
            } else {
                crc << 1
            };
        }
    }
    crc
}

pub fn ibi_payload(address: u8, mdb: u8) -> [u8; 2] {
    [mdb, crc8((address << 1) | 1, &[mdb])]
}
