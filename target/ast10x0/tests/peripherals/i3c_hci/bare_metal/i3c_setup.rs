// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

//! Shared AST1080 I3C reset and clock setup for bare-metal tests.

use core::hint::spin_loop;

const I3C_MASK: u32 = 0x00ff_0000;
const I3C_DMA_MASK: u32 = 0x8000_0000;

/// Stop I3C0-7 clocks, reset I3C0-7 and I3C DMA, then restart the clocks.
///
/// Call during test bring-up, before using any of these controllers or DMA.
/// The caller must own SCU access and ensure SCU writes are enabled.
/// Spin counts preserve the existing test sequence; they are not microseconds.
pub fn reset_and_enable_i3cs(scu: &ast1080_pac::scu::RegisterBlock) {
    // Stop all I3C clocks.
    scu.scu240().write(|w| unsafe { w.bits(I3C_MASK) });
    spin_sleep(100_000);

    // Assert and release I3C reset.
    scu.scu200().write(|w| unsafe { w.bits(I3C_MASK) });
    spin_sleep(1_000_000);
    scu.scu204().write(|w| unsafe { w.bits(I3C_MASK) });
    spin_sleep(1_000_000);

    // Assert and release I3C DMA reset.
    scu.scu220().write(|w| unsafe { w.bits(I3C_DMA_MASK) });
    spin_sleep(100_000);
    scu.scu224().write(|w| unsafe { w.bits(I3C_DMA_MASK) });
    spin_sleep(100_000);

    // Restart I3C clocks.
    scu.scu244().write(|w| unsafe { w.bits(I3C_MASK) });
    spin_sleep(100_000);
}

pub fn spin_sleep(iterations: u32) {
    for _ in 0..iterations {
        spin_loop();
    }
}

/// Display SCU state without changing pinmux or reset/clock registers.
pub fn show_scu(scu: &ast1080_pac::scu::RegisterBlock) {
    let mux = scu.scu400().read().bits();
    crate::info!(
        "SCU400=0x{:08x} I3C0 SCL={} SDA={}",
        mux,
        mux & 7,
        (mux >> 4) & 7
    );
    crate::info!(
        "SCU200(reset)=0x{:08x} SCU220(DMA reset)=0x{:08x} SCU240(clock stop)=0x{:08x}",
        scu.scu200().read().bits(),
        scu.scu220().read().bits(),
        scu.scu240().read().bits()
    );
}

pub fn show_sections(source: &str, sections: &ast10x0_i3c_hci::HciSections) {
    crate::info!(
        "{} DAT offset=0x{:04x} entries={} entry_bytes={}",
        source,
        sections.dat.offset,
        sections.dat.entries,
        sections.dat.entry_size
    );
    crate::info!(
        "{} DCT offset=0x{:04x} entries={} entry_bytes={}",
        source,
        sections.dct.offset,
        sections.dct.entries,
        sections.dct.entry_size
    );
    crate::info!(
        "{} RHS offset=0x{:04x} PIO offset=0x{:04x} EXT offset=0x{:04x}",
        source,
        sections.ring_headers_offset,
        sections.pio_offset,
        sections.ext_caps_offset
    );
}

/// Non-destructive register snapshot; never reads RX/response/IBI FIFO ports.
/// Caller must serialize access and enable the controller clocks first.
pub fn show_registers(
    regs: &ast10x0_i3c_hci::I3cHciRegisters,
    stage: &str,
) -> Result<(), ast10x0_i3c_hci::I3cHciError> {
    use ast10x0_i3c_hci::{discover_sections_from_regs, parse_hci_version};
    let version = regs.hci_version();
    let caps = regs.hc_capabilities();
    let dat = regs.dat_section();
    let dct = regs.dct_section();
    let rhs = regs.ring_headers_section();
    let pio = regs.pio_section();
    let ext = regs.ext_caps_section();
    crate::info!("--- HCI{} {} ---", regs.bus(), stage);
    crate::info!(
        "VERSION=0x{:08x} CAPABILITIES=0x{:08x} CMD_FORMAT={:?}",
        version,
        caps,
        ast10x0_i3c_hci::select_command_descriptor(caps)
    );
    crate::info!(
        "HC_CONTROL=0x{:08x} DEVICE_ADDR=0x{:08x} RESET=0x{:08x} PRESENT=0x{:08x}",
        regs.hc_control(),
        regs.controller_device_addr(),
        regs.reset_control(),
        regs.present_state()
    );
    crate::info!(
        "DAT_RAW=0x{:08x} DCT_RAW=0x{:08x} RHS_RAW=0x{:08x} PIO_RAW=0x{:08x} EXT_RAW=0x{:08x}",
        dat,
        dct,
        rhs,
        pio,
        ext
    );
    crate::info!(
        "HC_INTR_STATUS=0x{:08x} PIO_INTR_STATUS=0x{:08x} PIO_QUEUE_SIZE=0x{:08x}",
        regs.intr_status(),
        regs.pio_intr_status(),
        regs.pio_queue_size()
    );
    crate::info!(
        "ASPEED_CTRL=0x{:08x} ASPEED_STATUS=0x{:08x} INTR_SUMMARY=0x{:08x}",
        regs.aspeed_ctrl(),
        regs.aspeed_status(),
        regs.aspeed_intr_summary()
    );
    let sections =
        discover_sections_from_regs(parse_hci_version(version)?, dat, dct, rhs, pio, ext)?;
    show_sections("hardware", &sections);
    show_table(regs, "DCT", sections.dct, 16);
    Ok(())
}

fn show_table(
    regs: &ast10x0_i3c_hci::I3cHciRegisters,
    name: &str,
    section: ast10x0_i3c_hci::TableSection,
    expected_size: u8,
) {
    // Keep diagnostics within the 4 KiB controller window and reported table.
    let end =
        u32::from(section.offset) + u32::from(section.entries) * u32::from(section.entry_size);
    if section.offset == 0
        || section.offset % 4 != 0
        || section.entry_size != expected_size
        || end > 0x1000
    {
        crate::info!("{} contents skipped: absent or invalid table bounds", name);
        return;
    }
    let count = section.entries.min(16);
    crate::info!(
        "{} contents: first {} of {} entries",
        name,
        count,
        section.entries
    );
    for index in 0..count {
        let mut words = [0u32; 4];
        for word in 0..section.entry_size / 4 {
            let Some(value) =
                regs.table_word(section.offset, section.entry_size, index as u8, word)
            else {
                return;
            };
            words[word as usize] = value;
        }
        if expected_size == 8 {
            crate::info!(
                "DAT[{}] @+0x{:04x}: {:08x} {:08x}",
                index,
                u32::from(section.offset) + u32::from(index) * 8,
                words[0],
                words[1]
            );
        } else {
            let entry = ast10x0_i3c_hci::DctEntryV1::from_words(words);
            crate::info!(
                "DCT[{}] @+0x{:04x}: {:08x} {:08x} {:08x} {:08x} PID={:012x} BCR={:02x} DCR={:02x}",
                index,
                u32::from(section.offset) + u32::from(index) * 16,
                words[0],
                words[1],
                words[2],
                words[3],
                entry.pid,
                entry.bcr,
                entry.dcr
            );
        }
    }
}

/// Prepare clocks and display the initial state before any test transfers.
///
/// # Safety
/// Call once at startup with exclusive ownership of SCU, I3C0-7 and I3C DMA.
/// This resets all eight register instances; no transfer may be active on any of them.
pub unsafe fn prepare_and_show(buses: &[u8], hv: bool) {
    unsafe { prepare(buses, hv, true) };
}

/// Same board setup with startup register dumps suppressed.
///
/// # Safety
/// Same exclusive startup ownership requirements as prepare_and_show().
pub unsafe fn prepare_loopback(buses: &[u8], hv: bool) {
    unsafe { prepare(buses, hv, false) };
}

// AST1040: the loader has already made HyperRAM usable for this CM4 image.
// The LV cache policy below is separate from HyperRAM controller/PHY init.
unsafe fn prepare(buses: &[u8], hv: bool, verbose: bool) {
    let scu = unsafe { ast10x0_scu_pinctrl::ScuRegisters::new_global_unlocked() };
    // pin control
    if hv {
        crate::info!("I3C HV setup");
        scu.regs().scu400().write(|w| unsafe { w.bits(0x0) });
        scu.regs().scu408().write(|w| unsafe { w.bits(0x2222) });
    } else {
        crate::info!("I3C LV setup");
        // scu.apply_pinctrl_group(pinctrl::PINCTRL_I3C_HCI0);
        scu.regs().scu400().write(|w| unsafe { w.bits(0x11111111) });
        scu.regs().scu404().write(|w| unsafe { w.bits(0x11111111) });
        scu.regs().scu408().write(|w| unsafe { w.bits(0x11111111) });
        scu.regs().scu40c().write(|w| unsafe { w.bits(0x00001111) });

        scu.regs().scu420().write(|w| unsafe { w.bits(0x11110000) });
        scu.regs().scu424().write(|w| unsafe { w.bits(0x11111111) });
        scu.regs().scu428().write(|w| unsafe { w.bits(0x11111111) });
        scu.regs().scu42c().write(|w| unsafe { w.bits(0x00001111) });

        if verbose {
            crate::info!("disable dram cache");
        }
        scu.regs().scu910().write(|w| unsafe { w.bits(0x0) });
        scu.regs().scu918().write(|w| unsafe { w.bits(0x0) });
    }
    if verbose {
        crate::info!("Shared test-board LV/HV pinctrl applied");
        let scu400 = scu.regs().scu400().read().bits();
        let scu408 = scu.regs().scu408().read().bits();
        let scu420 = scu.regs().scu420().read().bits();
        crate::info!(
            "SCU400 [0x74C02400] = 0x{:08x}, I3C0 SCL mux={} SDA mux={}, SCU408 = 0x{:08x} , SCU420 = 0x{:08x}",
            scu400,
            scu400 & 0x7,
            (scu400 >> 4) & 0x7,
            scu408,
            scu420
        );
        crate::info!(
            "SCU900 = 0x{:08x}, SCU910 = 0x{:08x},SCU914 = 0x{:08x},SCU918 = 0x{:08x}",
            scu.regs().scu900().read().bits(),
            scu.regs().scu910().read().bits(),
            scu.regs().scu914().read().bits(),
            scu.regs().scu918().read().bits()
        );
    }
    reset_and_enable_i3cs(scu.regs());
    if verbose {
        show_scu(scu.regs());
        for &bus in buses {
            let Some(regs) = (unsafe { ast10x0_i3c_hci::I3cHciRegisters::new(bus) }) else {
                crate::error!("Invalid diagnostic HCI bus {}", bus);
                continue;
            };
            if let Err(error) = show_registers(&regs, "startup, before core init") {
                crate::error!("HCI{} startup decode error: {:?}", bus, error);
            }
        }
    }
}

pub fn display_pio_reg(hci: u32) {
    let start_addr = 0x74C20000 + (hci * 0x1000);

    for addr in (start_addr..=(start_addr + 0x4c)).step_by(4) {
        let value = unsafe { core::ptr::read_volatile(addr as *const u32) };

        crate::info!("Capability:0x00 [0x{:08x}] = 0x{:08x}", addr, value);
    }
    for addr in ((start_addr + 0xe0)..=(start_addr + 0xfc)).step_by(4) {
        let value = unsafe { core::ptr::read_volatile(addr as *const u32) };

        crate::info!("PIO [0x{:08x}] = 0x{:08x}", addr, value);
    } /*
    for addr in (0x74C20100usize..=0x74C20200).step_by(4) {
    let value = unsafe {
    core::ptr::read_volatile(addr as *const u32)
    };

    crate::info!("DAT [0x{:08x}] = 0x{:08x}", addr, value);
    }
    for addr in (0x74C20500usize..=0x74C20600).step_by(4) {
    let value = unsafe {
    core::ptr::read_volatile(addr as *const u32)
    };

    crate::info!("DCT [0x{:08x}] = 0x{:08x}", addr, value);
    }
    for addr in (0x74C20d00usize..=0x74C20e00).step_by(4) {
    let value = unsafe {
    core::ptr::read_volatile(addr as *const u32)
    };

    crate::info!("control [0x{:08x}] = 0x{:08x}", addr, value);
    }
    for addr in (0x74C20F00usize..=0x74C20ff0).step_by(4) {
    let value = unsafe {
    core::ptr::read_volatile(addr as *const u32)
    };

    crate::info!("ext cap [0x{:08x}] = 0x{:08x}", addr, value);
    }
     */
}
/// Select the dedicated board port, then apply this test's transport.
/// Extra enabled buses cannot change the test wiring.
pub fn test_bus(
    controller: bool,
    io: ast10x0_i3c_hci::IoMode,
) -> Result<(u8, ast10x0_i3c_hci::BusConfig), &'static str> {
    use ast10x0_i3c_hci::{
        BusRole,
        config::{CONTROLLER_BUS, TARGET_BUS, bus_config},
    };
    let bus = if controller {
        CONTROLLER_BUS
    } else {
        TARGET_BUS
    };
    let config = bus_config(bus).map_err(|_| "invalid or disabled dedicated board port")?;
    if matches!(config.role, BusRole::Controller { .. }) != controller {
        return Err("dedicated board port has the wrong role");
    }
    let config = config
        .with_io_mode(io)
        .map_err(|_| "requested transport lacks valid board resources")?;
    Ok((bus, config))
}

pub fn bus_interrupt(bus: u8) -> ast1080_pac::Interrupt {
    use ast1080_pac::Interrupt;
    match bus {
        0 => Interrupt::i3c,
        1 => Interrupt::i3c1,
        2 => Interrupt::i3c2,
        3 => Interrupt::i3c3,
        4 => Interrupt::i3c4,
        5 => Interrupt::i3c5,
        6 => Interrupt::i3c6,
        7 => Interrupt::i3c7,
        _ => unreachable!("validated board bus"),
    }
}

/// Failure-only, non-destructive loopback snapshots. Never read FIFO ports.
pub fn show_loopback_failure(regs: &ast10x0_i3c_hci::I3cHciRegisters, io: ast10x0_i3c_hci::IoMode) {
    crate::error!(
        "HCI{} state: HC={:08x} INTR={:08x} ASPEED={:08x} TARGET={:08x}",
        regs.bus(),
        regs.hc_control(),
        regs.intr_status(),
        regs.aspeed_status(),
        regs.aspeed_slave_status1()
    );
    match io {
        ast10x0_i3c_hci::IoMode::Dma => crate::error!(
            "HCI{} DMA: STATUS={:08x} INTR={:08x} OP1={:08x} OP2={:08x} CHUNK={:08x}",
            regs.bus(),
            regs.dma_ring_status(),
            regs.dma_ring_intr_status(),
            regs.dma_ring_operation1(),
            regs.dma_ring_operation2(),
            regs.dma_ring_chunk_control()
        ),
        ast10x0_i3c_hci::IoMode::Pio => crate::error!(
            "HCI{} PIO: STATUS={:08x} QUEUE_THLD={:08x}",
            regs.bus(),
            regs.pio_intr_status(),
            regs.pio_queue_thld_ctrl()
        ),
    }
}

// Test-owned queue sizing, independent of DMA payload buffers. These images
// run one target at a time; the driver rejects a second claim of this storage.
static TARGET_PIO_IRQ_QUEUE: ast10x0_i3c_hci::PioTargetIrqQueue<32, 1024> =
    ast10x0_i3c_hci::PioTargetIrqQueue::new();

/// Registered bus IRQ ownership. The image supplies either standalone vectors
/// or Pigweed-generated wrappers; all handlers call the same driver dispatcher.
/// Declare before the sessions and mask before explicit hardware shutdown.
pub(crate) struct HciIrq {
    bus: u8,
}
impl HciIrq {
    pub(crate) fn register<Y: FnMut(u32)>(
        core: &ast10x0_i3c_hci::I3cHciCore<Y>,
        waiter: Option<&'static dyn ast10x0_i3c_hci::CompletionWait>,
    ) -> Result<Self, &'static str> {
        let bus = core.regs().bus();
        cortex_m::peripheral::NVIC::mask(bus_interrupt(bus));
        let mut ctx = core.isr_ctx().map_err(|_| "ISR context failed")?;
        if let Some(waiter) = waiter {
            ctx = ctx.with_completion_waiter(waiter);
        }
        if !ast10x0_i3c_hci::register_i3c_hci_irq_handler(usize::from(bus), ctx) {
            return Err("ISR slot or completion waiter already occupied");
        }
        core.enable_irq_signals();
        Ok(Self { bus })
    }

    pub(crate) fn arm(&self) {
        cortex_m::peripheral::NVIC::unpend(bus_interrupt(self.bus));
        // SAFETY: the image owns this bus and provides the registered dispatch
        // vector. The session has attached its transport/IRQ storage first.
        unsafe {
            cortex_m::peripheral::NVIC::unmask(bus_interrupt(self.bus));
        }
    }

    pub(crate) fn mask(&self) {
        cortex_m::peripheral::NVIC::mask(bus_interrupt(self.bus));
    }
}
impl Drop for HciIrq {
    fn drop(&mut self) {
        self.mask();
        ast10x0_i3c_hci::unregister_i3c_hci_irq_handler(usize::from(self.bus));
        cortex_m::peripheral::NVIC::unpend(bus_interrupt(self.bus));
    }
}

/// Static response/RX storage attachment for PIO target IRQ draining.
pub(crate) struct TargetPioIrq {
    irq: HciIrq,
}
impl TargetPioIrq {
    pub(crate) fn register<Y: FnMut(u32)>(
        core: &ast10x0_i3c_hci::I3cHciCore<Y>,
    ) -> Result<Self, &'static str> {
        Self::register_with_waiter(core, None)
    }

    pub(crate) fn register_with_waiter<Y: FnMut(u32)>(
        core: &ast10x0_i3c_hci::I3cHciCore<Y>,
        waiter: Option<&'static dyn ast10x0_i3c_hci::CompletionWait>,
    ) -> Result<Self, &'static str> {
        if core.selected_io() != Some(ast10x0_i3c_hci::IoMode::Pio) {
            return Err("target IRQ draining requires PIO");
        }
        Ok(Self {
            irq: HciIrq::register(core, waiter)?,
        })
    }

    pub(crate) fn arm<Y: FnMut(u32)>(
        &self,
        target: &mut ast10x0_i3c_hci::I3cHciTarget<'_, Y>,
    ) -> Result<(), &'static str> {
        target
            .enable_pio_irq(&TARGET_PIO_IRQ_QUEUE)
            .map_err(|_| "target IRQ storage attachment failed")?;
        self.irq.arm();
        crate::info!(
            "HCI{} PIO target IRQ drain enabled: 32 responses, 1024 RX bytes",
            self.irq.bus
        );
        Ok(())
    }

    pub(crate) fn mask(&self) {
        self.irq.mask();
    }
}
