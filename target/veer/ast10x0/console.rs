// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

//! HCI test formatting over the upstream VeeR console.

// Link the selected backend that provides console_backend_write_all.
use platform_console as _;

/// Standard Rust formatting for test diagnostics; never called from HCI service.
pub fn print(args: core::fmt::Arguments<'_>) {
    use core::fmt::Write as _;
    let _ = pw_console::Console::new().write_fmt(args);
}
