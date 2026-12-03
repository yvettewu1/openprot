// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

//! Board-owned DMA memory preparation. Only this module changes the SSMCU LSU
//! C-window/cache policy or publishes the reserved pool to HCI. HyperRAM
//! controller setup is delegated to the independent peripheral driver.

use ssmcu_dma_region::{BUS_BASE, CPU_BASE, SIZE};
use tock_registers::interfaces::{Readable, Writeable};
use tock_registers::register_structs;
use tock_registers::registers::ReadWrite;

type Result<T> = core::result::Result<T, &'static str>;

const SOC_BASE: usize = 0x1000_0000;
const _: () = assert!(CPU_BASE % 64 == 0 && SIZE % 64 == 0 && SIZE >= 64 * 1024);

// Missing PAC block: caliptra-mcu-sw 98d8659
// registers/generated-peripherals/src/aspeed_soc.rs.
register_structs! {
    Soc {
        (0x000 => _reserved0),
        (0x140 => cache_ctrl: ReadWrite<u32>),
        (0x144 => global_cache_ctrl: ReadWrite<u32>),
        (0x148 => lsu_mbus_map: ReadWrite<u32>),
        (0x14c => @END),
    }
}

/// Values printed once before ring initialization. No MMIO/PAC types escape.
#[derive(Debug, Clone, Copy)]
pub struct HyperRamReport {
    pub reused: bool,
    pub cpu_base: usize,
    pub bus_base: u32,
    pub bytes: usize,
    pub lsu_map: u32,
    pub cache_regions: u32,
    pub cache_global: u32,
    pub control: u32,
    pub phy0: u32,
    pub phy1: u32,
}

/// Constructed only by a single-use LoopbackBoard or HyperRamBoard token.
pub(super) struct DmaMemory {
    original_lsu: Option<u32>,
    controller: Option<aspeed_hyperram::HyperRam>,
    cpu_ready: bool,
}

impl DmaMemory {
    pub(super) const fn new() -> Self {
        Self {
            original_lsu: None,
            controller: None,
            cpu_ready: false,
        }
    }

    fn soc(&self) -> &Soc {
        // SAFETY: documented aligned SSMCU SoC block. The single-use board token
        // owns LSU/cache setup; register references stay private and are not stored.
        unsafe { &*(SOC_BASE as *const Soc) }
    }

    pub(super) fn prepare(&mut self) -> Result<HyperRamReport> {
        self.prepare_internal(true)
    }

    pub(super) fn prepare_cpu(&mut self) -> Result<HyperRamReport> {
        self.prepare_internal(false)
    }

    fn prepare_internal(&mut self, publish_dma: bool) -> Result<HyperRamReport> {
        self.cpu_ready = false;
        ssmcu_dma_region::revoke();
        if self.original_lsu.is_some() {
            return Err("HyperRAM preparation is single-use");
        }
        if !ssmcu_dma_region::validate_layout() {
            return Err("HyperRAM linker/configuration mismatch");
        }
        self.controller =
            Some(aspeed_hyperram::HyperRam::take().ok_or("HyperRAM controller already claimed")?);
        // The whole image executes in MCU SRAM. No client can use HyperRAM
        // while its cache policy or C-window is being changed.
        self.disable_cache()?;
        self.original_lsu = Some(self.soc().lsu_mbus_map.get());
        // Only the C-window selector changes; D/E/F windows are preserved.
        // AST1040: selector 0 reaches SoC HyperRAM at 0xf0000000.
        self.soc()
            .lsu_mbus_map
            .set(self.soc().lsu_mbus_map.get() & !0xff);
        fence();
        if self.soc().lsu_mbus_map.get() & 0xff != 0 {
            return Err("LSU HyperRAM mapping readback failed");
        }

        let controller = self
            .controller
            .as_mut()
            .ok_or("HyperRAM controller is not claimed")?;
        // SAFETY: validate_layout proved this aligned, reserved range matches
        // the linker. LSU/cache setup above established its CPU mapping. READY
        // is false and no HCI/DMA client or other core owns this pool. MaybeUninit
        // permits cold RAM; the driver seeds words before reading. The exclusive
        // borrow ends before readiness is published or descriptors are claimed.
        let scratch = unsafe {
            core::slice::from_raw_parts_mut(
                CPU_BASE as *mut core::mem::MaybeUninit<u32>,
                SIZE / core::mem::size_of::<u32>(),
            )
        };
        let status = controller.initialize(scratch)?;
        let report = HyperRamReport {
            reused: status.reused,
            cpu_base: CPU_BASE,
            bus_base: BUS_BASE,
            bytes: SIZE,
            lsu_map: self.soc().lsu_mbus_map.get(),
            cache_regions: self.soc().cache_ctrl.get(),
            cache_global: self.soc().global_cache_ctrl.get(),
            control: status.control,
            phy0: status.phy0,
            phy1: status.phy1,
        };
        if publish_dma {
            // SAFETY: owned pool has been initialized and checked through the
            // verified LSU window with cache bypass. Board stop resets DMA before
            // restoring the mapping; no other HyperRAM/cache user runs in this image.
            unsafe { ssmcu_dma_region::publish_ready() };
        } else {
            self.cpu_ready = true;
        }
        Ok(report)
    }

    pub(super) fn with_cpu_memory<R>(
        &mut self,
        test: impl FnOnce(&mut [core::mem::MaybeUninit<u32>]) -> R,
    ) -> Result<R> {
        if !self.cpu_ready {
            return Err("HyperRAM CPU test memory is not prepared");
        }
        // SAFETY: prepare_cpu established and checked this reserved, aligned
        // mapping without publishing DMA readiness. The unique board borrow
        // excludes another callback or finish while this slice exists.
        // No reference into the slice can be returned as the independent R.
        let words = unsafe {
            core::slice::from_raw_parts_mut(
                CPU_BASE as *mut core::mem::MaybeUninit<u32>,
                SIZE / core::mem::size_of::<u32>(),
            )
        };
        Ok(test(words))
    }

    fn disable_cache(&self) -> Result<()> {
        // CacheInv (bit 2) is an invalidate COMMAND, not a documented busy
        // flag. Do not poll it or replay a read-back 1 during this RMW.
        // Disable all four cache ranges and global caching, then verify bypass.
        // Never re-enable stale lines on exit. No write-back/flush semantics
        // are assumed; no live HyperRAM client or dirty data may be inherited.
        fence();
        self.soc()
            .cache_ctrl
            .set(self.soc().cache_ctrl.get() & !0x0f);
        self.soc()
            .global_cache_ctrl
            .set(self.soc().global_cache_ctrl.get() & !(1 | (1 << 2)));
        fence();
        if self.soc().cache_ctrl.get() & 0x0f != 0 || self.soc().global_cache_ctrl.get() & 1 != 0 {
            return Err("subsystem cache bypass readback failed");
        }
        Ok(())
    }

    /// Call after HCI/DMA reset, or for a CPU-only session that never enabled DMA.
    pub(super) fn finish(&mut self) -> Result<()> {
        self.cpu_ready = false;
        ssmcu_dma_region::revoke();
        fence();
        if let Some(original) = self.original_lsu {
            // We own the C selector only, preserving all D/E/F fields.
            let restored = (self.soc().lsu_mbus_map.get() & !0xff) | (original & 0xff);
            self.soc().lsu_mbus_map.set(restored);
            fence();
            if self.soc().lsu_mbus_map.get() & 0xff != original & 0xff {
                return Err("LSU mapping restoration readback failed");
            }
            self.original_lsu = None;
        }
        // Keep subsystem caching disabled. Re-enabling inherited cache lines
        // after DMA would expose stale data; this image halts after the test.
        Ok(())
    }
}

fn fence() {
    #[cfg(target_arch = "riscv32")]
    // SAFETY: order memory and MMIO; not a substitute for the cache bypass above.
    unsafe {
        core::arch::asm!("fence iorw, iorw", options(nostack))
    };
    #[cfg(not(target_arch = "riscv32"))]
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}
