// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

//! Loader-configured UART console through the SSMCU PAC boundary.

#[unsafe(no_mangle)]
pub fn console_backend_write_all(bytes: &[u8]) -> pw_status::Result<()> {
    if ssmcu_board::write_console(bytes) {
        Ok(())
    } else {
        Err(pw_status::Status::Unavailable)
    }
}

/// Standard Rust formatting for test diagnostics; never called from HCI service.
pub fn print(args: core::fmt::Arguments<'_>) {
    use core::fmt::Write as _;
    struct Writer;
    impl core::fmt::Write for Writer {
        fn write_str(&mut self, text: &str) -> core::fmt::Result {
            console_backend_write_all(text.as_bytes()).map_err(|_| core::fmt::Error)
        }
    }
    let _ = Writer.write_fmt(args);
}
