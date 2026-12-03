// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
//! One entry point for all four external MCTP images.
#![no_std]
#![no_main]

use aspeed_i3c_hci::IoMode;
use ssmcu_hci_mctp::Role;
use target_common::{TargetInterface, declare_target};
use {codegen as _, entry as _, ssmcu_critical_section as _};

pub struct Target;

impl TargetInterface for Target {
    const NAME: &'static str = match (cfg!(feature = "controller"), cfg!(feature = "dma")) {
        (true, true) => "AST1040 SSMCU external MCTP DMA controller",
        (true, false) => "AST1040 SSMCU external MCTP PIO controller",
        (false, true) => "AST1040 SSMCU external MCTP DMA target",
        (false, false) => "AST1040 SSMCU external MCTP PIO target",
    };

    fn main() -> ! {
        let role = if cfg!(feature = "controller") {
            Role::Controller
        } else {
            Role::Target
        };
        let io = if cfg!(feature = "dma") {
            IoMode::Dma
        } else {
            IoMode::Pio
        };
        match ssmcu_hci_mctp::run(role, io) {
            Ok(()) => console_backend::print(format_args!("TEST_RESULT:PASS\n")),
            Err(error) => console_backend::print(format_args!(
                "[ERR] SSMCU MCTP test failed: {}\nTEST_RESULT:FAIL\n",
                error
            )),
        }
        loop {
            core::hint::spin_loop();
        }
    }
}

declare_target!(Target);
