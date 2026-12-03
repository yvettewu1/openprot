// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

//! SSMCU polling DMA controller / PIO target loopback, booted by Pigweed.
#![no_std]
#![no_main]

use aspeed_i3c_hci::IoMode;
use target_common::{TargetInterface, declare_target};
use {codegen as _, entry as _, ssmcu_critical_section as _};

pub struct Target;

impl TargetInterface for Target {
    const NAME: &'static str = "AST1040 SSMCU HCI polling DMA controller / PIO target loopback";

    fn main() -> ! {
        match ssmcu_hci_loopback::run(IoMode::Dma, IoMode::Pio) {
            Ok(()) => console_backend::print(format_args!("TEST_RESULT:PASS\n")),
            Err(error) => console_backend::print(format_args!(
                "[ERR] SSMCU dma_pio loopback failed: {}\nTEST_RESULT:FAIL\n",
                error
            )),
        }
        loop {
            core::hint::spin_loop();
        }
    }
}

declare_target!(Target);
