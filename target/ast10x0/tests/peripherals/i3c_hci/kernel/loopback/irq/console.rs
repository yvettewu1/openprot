// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

//! Use the same loader-configured UART12 console as the standalone tests.
#[unsafe(no_mangle)]
pub fn console_backend_write_all(bytes: &[u8]) -> pw_status::Result<()> {
    bare_metal::write_all(bytes);
    Ok(())
}
