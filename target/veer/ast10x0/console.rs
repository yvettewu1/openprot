// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

//! HCI test formatting over the upstream VeeR console.

// Link the selected backend that provides console_backend_write_all.
use platform_console as _;

/// Standard Rust formatting for test diagnostics; never called from HCI service.
pub fn print(args: core::fmt::Arguments<'_>) {
    use core::fmt::Write as _;
    struct Writer(pw_console::Console);
    impl core::fmt::Write for Writer {
        fn write_str(&mut self, text: &str) -> core::fmt::Result {
            // Preserve the test console's CRLF output without reimplementing UART.
            for part in text.split_inclusive('\n') {
                if let Some(line) = part.strip_suffix('\n') {
                    self.0.write_str(line)?;
                    self.0.write_str("\r\n")?;
                } else {
                    self.0.write_str(part)?;
                }
            }
            Ok(())
        }
    }
    let _ = Writer(pw_console::Console::new()).write_fmt(args);
}
