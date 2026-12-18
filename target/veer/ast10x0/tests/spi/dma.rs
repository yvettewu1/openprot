// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

use core::mem::MaybeUninit;

use ast1080_spi_flash::{AddressMode, Controller, DmaReadTarget, Error, SpiFlash};
use hyperram::HyperRam;

use crate::{board, nor, print, report_spi_error};

const CPU_POOL: usize = 0xc010_0000;
const BUS_POOL: u32 = 0xf010_0000;
const POOL_WORDS: usize = 128 * 1024 / size_of::<u32>();
const CACHE_REGIONS: usize = 0x1000_0140;
const CACHE_GLOBAL: usize = 0x1000_0144;
const LSU_MBUS_MAP: usize = 0x1000_0148;
const WORDS: usize = 32;
const SPI0_OFFSET: usize = 0x0010_0000;
const POISON: u32 = 0xa5a5_a5a5;

#[repr(C, align(64))]
struct HyperRamPool([MaybeUninit<u32>; POOL_WORDS]);

#[unsafe(link_section = ".spi_dma")]
static mut POOL: HyperRamPool = HyperRamPool([MaybeUninit::uninit(); POOL_WORDS]);

pub fn run(flash: &mut SpiFlash) {
    if let Err(error) = prepare_hyperram() {
        print(format_args!("HyperRAM setup failed: {error}\n"));
        return;
    }
    let mut passed = usize::from(probe_fmc(flash));
    match flash.initialize(Controller::Spi0) {
        Ok(()) => {
            for (cs, name) in [(0, "SPI0 CS0"), (1, "SPI0 CS1")] {
                print(format_args!("{name} SFDP discovery\n"));
                if let Some(mode) = nor::dma_read_mode(flash, cs, SPI0_OFFSET + WORDS * 4) {
                    passed += usize::from(probe(
                        flash,
                        name,
                        DmaReadTarget::Spi0(cs),
                        mode,
                        SPI0_OFFSET,
                    ));
                }
            }
        }
        Err(error) => {
            print(format_args!("SPI0 init failed: "));
            report_spi_error(error);
        }
    }
    print(format_args!("SPI DMA read finished, {passed}/3 passed\n"));
}

fn probe_fmc(flash: &mut SpiFlash) -> bool {
    // Boot flash on the AST1040 EVB uses a three-byte read command.
    match flash.read_fmc_jedec_id(board::delay_us) {
        Ok(id) => print(format_args!("FMC CS0 JEDEC ID {id:02x?}\n")),
        Err(error) => {
            print(format_args!("FMC CS0 JEDEC read failed: "));
            report_spi_error(error);
            return false;
        }
    }
    probe(
        flash,
        "FMC CS0",
        DmaReadTarget::FmcCe0,
        AddressMode::ThreeByte,
        0,
    )
}

fn probe(
    flash: &mut SpiFlash,
    name: &str,
    target: DmaReadTarget,
    mode: AddressMode,
    offset: usize,
) -> bool {
    print(format_args!("{name} DMA read offset={offset:#010x}\n"));
    let buffer = (&raw mut POOL).cast::<u32>();
    for index in 0..WORDS {
        // SAFETY: This is within the qualified pool, before the DMA starts.
        unsafe { buffer.add(index).write_volatile(POISON) };
    }
    // SAFETY: Order the fill before device MMIO starts the transfer.
    unsafe { core::arch::asm!("fence iorw, iorw", options(nostack)) };
    let mut reference = [0; WORDS];
    // SAFETY: The reserved, qualified HyperRAM window is uncached and owned
    // exclusively by this test. Its first 128 bytes are separate from reference.
    let result = unsafe {
        flash.dma_read(
            target,
            mode,
            offset,
            BUS_POOL,
            &mut reference,
            board::delay_us,
        )
    };
    let report = match result {
        Ok(report) => report,
        Err(error) => {
            let stop_failed = matches!(error, Error::DmaStopFailed(_) | Error::DmaBusy(_));
            print(format_args!("{name} DMA read failed: "));
            report_spi_error(error);
            if stop_failed {
                // Keep the mapped destination reserved until the board resets.
                crate::halt();
            }
            return false;
        }
    };
    let actual: [u32; WORDS] = core::array::from_fn(|index| {
        // SAFETY: The transfer has stopped and all words were initialized above.
        unsafe { buffer.add(index).read_volatile() }
    });
    print(format_args!(
        "{name} CPU aperture={:#010x} DMA source={:#010x} status={:#010x}\n",
        report.cpu_address, report.flash_address, report.status,
    ));
    print_words(name, "CPU", offset, &reference);
    print_words(name, "DMA", offset, &actual);
    if actual == [POISON; WORDS] {
        print(format_args!(
            "{name} DMA destination still contains the fill pattern\n"
        ));
        return false;
    }
    if let Some(index) = reference
        .iter()
        .zip(actual)
        .position(|(&cpu, dma)| cpu != dma)
    {
        let mismatch = offset + index * size_of::<u32>();
        print(format_args!(
            "{name} DMA read mismatch at flash offset {mismatch:#010x}\n"
        ));
        return false;
    }
    print(format_args!("{name} DMA read matched all 128 bytes\n"));
    true
}

fn print_words(name: &str, path: &str, offset: usize, words: &[u32; WORDS]) {
    print(format_args!("{name} {path} data\n"));
    for (row, words) in words.as_chunks::<4>().0.iter().enumerate() {
        let [a, b, c, d] = *words;
        let address = offset + row * 4 * size_of::<u32>();
        print(format_args!(
            "{address:08x}  {a:08x} {b:08x} {c:08x} {d:08x}\n"
        ));
    }
}

fn prepare_hyperram() -> Result<(), &'static str> {
    let pool = (&raw mut POOL).cast::<MaybeUninit<u32>>();
    if pool.addr() != CPU_POOL {
        return Err("DMA pool is outside its HyperRAM slot");
    }
    let mut ram = HyperRam::take().ok_or("HyperRAM already claimed")?;

    // The SSMCU boots in on-chip SRAM. As in veer-i3c-main, disable LSU cache
    // ranges and global caching before mapping the C window to SoC HyperRAM.
    write32(CACHE_REGIONS, read32(CACHE_REGIONS) & !0x0f);
    write32(CACHE_GLOBAL, read32(CACHE_GLOBAL) & !(1 | (1 << 2)));
    if read32(CACHE_REGIONS) & 0x0f != 0 || read32(CACHE_GLOBAL) & 1 != 0 {
        return Err("subsystem cache bypass readback failed");
    }
    write32(LSU_MBUS_MAP, read32(LSU_MBUS_MAP) & !0xff);
    if read32(LSU_MBUS_MAP) & 0xff != 0 {
        return Err("HyperRAM CPU mapping readback failed");
    }
    // SAFETY: The linker reserves the full section and the verified uncached
    // mapping and standalone image give this test exclusive use of the pool.
    let scratch = unsafe { core::slice::from_raw_parts_mut(pool, POOL_WORDS) };
    let report = ram.initialize(scratch)?;
    print(format_args!(
        "HyperRAM reused={} CPU={CPU_POOL:#010x} DMA={BUS_POOL:#010x} LSU={:#010x}\n",
        report.reused,
        read32(LSU_MBUS_MAP),
    ));
    Ok(())
}

fn read32(address: usize) -> u32 {
    // SAFETY: All addresses are aligned cache or mapping registers.
    unsafe { core::ptr::with_exposed_provenance::<u32>(address).read_volatile() }
}

fn write32(address: usize, value: u32) {
    // SAFETY: The test exclusively owns the cache and mapping registers.
    unsafe {
        core::ptr::with_exposed_provenance_mut::<u32>(address).write_volatile(value);
        core::arch::asm!("fence iorw, iorw", options(nostack));
    }
}
