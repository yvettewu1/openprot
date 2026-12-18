// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]
#![no_main]

mod board;
#[cfg(feature = "spi_dma_read")]
mod critical_section;
#[cfg(feature = "spi_dma_read")]
mod dma;
mod nor;

use ast1080_spi_flash::{
    Controller, ControllerStatus, Error, MASTER_CHIP_SELECT_COUNT, MappedReadSample, SpiFlash,
};
use target_common::{TargetInterface, declare_target};
use {codegen as _, console_backend as _, entry as _};

// SCU900.CRESET is the read-only CM4 reset-hold readback.
const CM4_RESET_HOLD: u32 = 1 << 9;

struct Target;

impl TargetInterface for Target {
    const NAME: &'static str = if cfg!(feature = "spi_write") {
        "AST1040/AST1080 SSMCU SPI0 write test"
    } else if cfg!(feature = "spi_dma_read") {
        "AST1040/AST1080 SSMCU SPI DMA read test"
    } else {
        "AST1040/AST1080 SSMCU FMC and SPI flash test"
    };

    fn console_init() {
        let mci_reset_reason = board::mci_reset_reason();
        let (scu_reset_events, [spi0_reset, spi1_reset]) = SpiFlash::reset_snapshot();
        print(format_args!(
            "SSMCU early MCI_RESET_REASON={mci_reset_reason:#010x} SCU070={scu_reset_events:#010x}\n",
        ));
        print(format_args!(
            "SSMCU early SPI1E8 SPI0={spi0_reset:#010x} SPI1={spi1_reset:#010x}\n",
        ));
    }

    fn main() -> ! {
        board::stop_watchdog();
        let cm4_control = SpiFlash::cm4_control_status();
        if cm4_control & CM4_RESET_HOLD == 0 {
            print(format_args!(
                "SPI test skipped: CM4 reset hold not observed (SCU900={cm4_control:#010x})\n",
            ));
            loop {
                core::hint::spin_loop();
            }
        }
        // SAFETY: This standalone EVB image runs from SRAM and owns FMC,
        // the SPI masters, their pins, and the flash apertures.
        let mut flash = unsafe { SpiFlash::new() };
        #[cfg(feature = "spi_dma_read")]
        if cfg!(feature = "spi_dma_read") {
            dma::run(&mut flash);
            halt();
        }
        if cfg!(feature = "spi_write") {
            run_spi_write(&mut flash);
            halt();
        }
        if nor::SCRATCH.is_none() {
            print(format_args!("SPI write test disabled\n"));
        }
        print(format_args!("FMC CE0 "));
        report_mapped_reads(flash.sample_fmc_mapped_reads());
        probe_fmc(&mut flash);
        for controller in [Controller::Spi0, Controller::Spi1] {
            let bus = controller_index(controller);
            let status = flash.controller_status(controller);
            report_controller_status(&status, bus);
            let result = flash.initialize(controller);
            let readback = flash.controller_status(controller);
            let [cs0, cs1, ..] = readback.spi_decode_windows;
            print(format_args!(
                "SPI{bus} post-init SPI000={:#010x} SPI010={:#010x}\n",
                readback.spi_config, readback.spi_cs0_control,
            ));
            print(format_args!(
                "SPI{bus} post-init SPI030={cs0:#010x} SPI034={cs1:#010x}\n"
            ));
            print(format_args!(
                "SPI{bus} post-init SOC_RST={} SPI1F4={:#010x}\n",
                u8::from(readback.spi_soc_reset),
                readback.spi_write_locks[1],
            ));
            match result {
                Ok(()) => print(format_args!("SPI{bus} init passed\n")),
                Err(error) => {
                    let failed_spi000 = matches!(
                        &error,
                        Error::RegisterReadback { address, .. }
                            if *address == status.spi_config_address
                    );
                    print(format_args!("SPI{bus} init failed: "));
                    report_spi_error(error);
                    if failed_spi000 {
                        print(format_args!("SPI{bus} SPI00C write check: "));
                        match flash.probe_command_register(controller) {
                            Ok((original, toggled)) => print(format_args!(
                                "passed original={original:#010x} readback={toggled:#010x}\n",
                            )),
                            Err(error) => report_spi_error(error),
                        }
                        match flash.probe_ce_control(controller) {
                            Ok(probe) => {
                                print(format_args!(
                                    "SPI{bus} SPI004 original={:#010x} SPI1FC={:#010x}\n",
                                    probe.original, probe.lock_status,
                                ));
                                print(format_args!(
                                    "SPI{bus} SPI004 write={:#010x} readback={:#010x}\n",
                                    probe.written, probe.readback,
                                ));
                                print(format_args!(
                                    "SPI{bus} SPI004 restore write={:#010x} readback={:#010x} verified={}\n",
                                    probe.original, probe.restored, probe.restore_matches,
                                ));
                            }
                            Err(error) => {
                                print(format_args!("SPI{bus} SPI004 probe failed: "));
                                report_spi_error(error);
                            }
                        }
                    }
                    continue;
                }
            }

            if controller == Controller::Spi1 {
                print(format_args!(
                    "SPI1 JEDEC receive uses a 32-bit aperture read\n"
                ));
            }
            for cs in 0..MASTER_CHIP_SELECT_COUNT {
                print(format_args!("SPI{bus} CS{cs} "));
                report_mapped_reads(flash.sample_mapped_reads(controller, cs));
                print(format_args!("SPI{bus} CS{cs} "));
                match flash.read_jedec_id(controller, cs, board::delay_us) {
                    Ok(first) => report_repeat_read(&mut flash, controller, cs, first),
                    Err(Error::NoResponse(id)) => {
                        print(format_args!("no flash response ({id:02x?})\n"))
                    }
                    Err(error) => report_spi_error(error),
                }
            }
        }

        print(format_args!("SPI controller smoke test finished\n"));
        halt();
    }
}

fn halt() -> ! {
    loop {
        core::hint::spin_loop();
    }
}

fn run_spi_write(flash: &mut SpiFlash) {
    if let Err(error) = flash.initialize(Controller::Spi0) {
        print(format_args!("SPI0 init failed: "));
        report_spi_error(error);
        return;
    }

    let mut passed = 0;
    for cs in 0..MASTER_CHIP_SELECT_COUNT {
        print(format_args!("SPI0 CS{cs} program/readback test\n"));
        passed += u8::from(nor::test_spi0_write(flash, cs));
    }
    print(format_args!(
        "SPI0 program/readback passed on {passed}/{MASTER_CHIP_SELECT_COUNT} chip selects\n"
    ));
}

fn report_mapped_reads(result: Result<MappedReadSample, Error>) {
    match result {
        Ok(sample) => {
            print(format_args!(
                "MMIO read {:#010x} control={:#010x} (128 bytes)\n",
                sample.address, sample.control,
            ));
            for (line, words) in sample.words.chunks_exact(4).enumerate() {
                let address = sample.address + line * 16;
                print(format_args!(
                    "  {address:#010x}: {:08x} {:08x} {:08x} {:08x}\n",
                    words[0], words[1], words[2], words[3],
                ));
            }
        }
        Err(error) => {
            print(format_args!("MMIO read failed: "));
            report_spi_error(error);
        }
    }
}

fn probe_fmc(flash: &mut SpiFlash) {
    print(format_args!("FMC CE0 "));
    match flash.read_fmc_jedec_id(board::delay_us) {
        Ok(first) => match flash.read_fmc_jedec_id(board::delay_us) {
            Ok(second) if second == first => print(format_args!(
                "JEDEC ID {first:02x?} (stable, 32-bit aperture)\n"
            )),
            Ok(second) => print(format_args!(
                "JEDEC ID {first:02x?}, inconsistent repeat {second:02x?}\n"
            )),
            Err(error) => report_spi_error(error),
        },
        Err(error) => report_spi_error(error),
    }
}

fn report_controller_status(status: &ControllerStatus, bus: u8) {
    print(format_args!(
        "SPI{bus} SCU070={:#010x} SCU200={:#010x} SCU210={:#010x} SCU240={:#010x} SCU0D0={:#010x} \
         SCU0D4={:#010x} AHBC={:#010x} CM4 SCU900={:#010x}\n",
        status.scu_reset_events,
        status.scu_reset,
        status.scu_reset_lock,
        status.scu_clock_stop,
        status.scu_analog_mux,
        status.scu_spi_mode,
        status.aperture_selector,
        status.scu_cm4_control,
    ));
    let [srst, reset_protect, soc, effective] = status.spi_write_locks;
    print(format_args!(
        "SPI{bus} SPI000={:#010x} SPI00C={:#010x} SPI010={:#010x} SPI030={:#010x} \
         SPI1E8.SOC_RST={} SPI1F0={srst:#010x} SPI1F4={reset_protect:#010x} \
         SPI1F8={soc:#010x} SPI1FC={effective:#010x}\n",
        status.spi_config,
        status.spi_command,
        status.spi_cs0_control,
        status.spi_decode_windows[0],
        u8::from(status.spi_soc_reset),
    ));
}

fn report_spi_error(error: Error) {
    match error {
        Error::RegisterReadback {
            address,
            mask,
            expected,
            observed,
        } => print(format_args!(
            "register readback failed at {address:#010x} mask={mask:#010x} expected={expected:#010x} observed={observed:#010x}\n",
        )),
        error => print(format_args!("{error:?}\n")),
    }
}

fn report_repeat_read(flash: &mut SpiFlash, controller: Controller, cs: u8, first: [u8; 3]) {
    let [a, b, c] = first;
    match flash.read_jedec_id(controller, cs, board::delay_us) {
        Ok(second) if second == first => {
            print(format_args!("JEDEC ID {a:02x} {b:02x} {c:02x} (stable)\n"));
            nor::test_flash(flash, controller, cs, first);
        }
        Ok(second) => print(format_args!(
            "JEDEC ID {a:02x} {b:02x} {c:02x}, inconsistent repeat {second:02x?}\n"
        )),
        Err(error) => print(format_args!(
            "JEDEC ID {a:02x} {b:02x} {c:02x}, repeat failed: {error:?}\n"
        )),
    }
}

fn controller_index(controller: Controller) -> u8 {
    match controller {
        Controller::Spi0 => 0,
        Controller::Spi1 => 1,
    }
}

fn print(args: core::fmt::Arguments<'_>) {
    use core::fmt::Write as _;
    let _ = pw_console::Console::new().write_fmt(args);
}

declare_target!(Target);
