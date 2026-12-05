// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

//! Platform-owned DMA memory preparation. Only this library changes the SSMCU LSU
//! C-window/cache policy or publishes the reserved pool to HCI. HyperRAM
//! controller setup is delegated to the independent peripheral driver.

use core::{cell::Cell, marker::PhantomData};
use critical_section::Mutex;
use openprot_hal_dma::{DmaBuffer, DmaMapper};
use ssmcu_dma_region::{BUS_BASE, CPU_BASE, SIZE};
use tock_registers::interfaces::{Readable, Writeable};
use tock_registers::register_structs;
use tock_registers::registers::ReadWrite;

pub type Result<T> = core::result::Result<T, &'static str>;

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

static CLAIMED: Mutex<Cell<bool>> = Mutex::new(Cell::new(false));

/// Single-use platform memory owner. Drop deliberately leaves mapping and cache
/// settings intact; explicit finish requires all memory/DMA clients stopped.
pub struct DmaMemory {
    preparation_started: bool,
    original_lsu: Option<u32>,
    controller: Option<aspeed_hyperram::HyperRam>,
    cpu_ready: bool,
    _not_send_sync: PhantomData<*const ()>,
}

impl DmaMemory {
    pub fn take() -> Option<Self> {
        critical_section::with(|cs| {
            if CLAIMED.borrow(cs).replace(true) {
                None
            } else {
                Some(Self::new())
            }
        })
    }

    const fn new() -> Self {
        Self {
            preparation_started: false,
            original_lsu: None,
            controller: None,
            cpu_ready: false,
            _not_send_sync: PhantomData,
        }
    }

    fn soc(&self) -> &Soc {
        // SAFETY: documented aligned SSMCU SoC block. The single-use board token
        // owns LSU/cache setup; register references stay private and are not stored.
        unsafe { &*(SOC_BASE as *const Soc) }
    }

    /// Prepare memory for DMA clients.
    ///
    /// # Safety
    /// The image runs in MCU SRAM and exclusively owns HyperRAM, LSU/cache
    /// policy and all external memory clients, with no inherited dirty data.
    /// Keep this ownership until finish; call finish even on preparation error.
    pub unsafe fn prepare(&mut self) -> Result<HyperRamReport> {
        self.prepare_internal(true)
    }

    /// Prepare CPU-only scratch memory without exposing it to DMA.
    ///
    /// # Safety
    /// Same exclusive memory/cache ownership as prepare; no DMA client may run.
    pub unsafe fn prepare_cpu(&mut self) -> Result<HyperRamReport> {
        self.prepare_internal(false)
    }

    fn prepare_internal(&mut self, publish_dma: bool) -> Result<HyperRamReport> {
        // Reject repeated preparation before changing readiness, including after
        // a partial failure or finish. Existing mapped users must not be revoked
        // by an unsuccessful attempt to prepare the same owner again.
        if self.preparation_started {
            return Err("HyperRAM preparation is single-use");
        }
        self.preparation_started = true;
        self.cpu_ready = false;
        ssmcu_dma_region::revoke();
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
        // HyperRAM controller/PHY setup is shared by all masters. The LSU/cache
        // setup above is SSMCU-specific; initialize() reuses a warm controller.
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

    pub fn with_cpu_memory<R>(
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

    /// Prevent new mappings while the board stops DMA clients.
    pub fn revoke(&self) {
        ssmcu_dma_region::revoke();
    }

    /// Supply the verified HCI address view. Other DMA initiators require their
    /// own platform mapping; this offset is not a universal peripheral address.
    pub fn hci(&self) -> HciDmaMapper<'_> {
        HciDmaMapper { memory: self }
    }

    /// Restore the CPU mapping while retaining cache bypass and the claim.
    ///
    /// # Safety
    /// All mapped-buffer users must have ended. Every DMA engine using this
    /// memory must be confirmed stopped/reset, including after failed shutdown.
    /// A CPU-only session may finish after its scratch callback returns.
    pub unsafe fn finish(&mut self) -> Result<()> {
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

/// HCI-specific mapping supplied to device-independent driver interfaces.
pub struct HciDmaMapper<'a> {
    memory: &'a DmaMemory,
}

// SAFETY: the single-use owner establishes and validates uncached HyperRAM
// before publishing readiness. Dropping it never invalidates the mapping;
// unsafe finish requires all clients ended and all DMA stopped/reset.
unsafe impl DmaMapper for HciDmaMapper<'_> {
    fn map(&self, cpu: *mut u8, len: usize) -> openprot_hal_dma::Result<DmaBuffer> {
        if self.memory.original_lsu.is_none() || !ssmcu_dma_region::is_ready() {
            return Err("HyperRAM DMA memory is not prepared");
        }
        if !ssmcu_dma_region::validate_layout() {
            return Err("HyperRAM linker/configuration mismatch");
        }
        let end = CPU_BASE
            .checked_add(SIZE)
            .ok_or("HyperRAM reservation overflows")?;
        let address = mapped_address(cpu as usize, len, CPU_BASE, end, BUS_BASE)?;
        DmaBuffer::from_mapping(cpu, address, len)
    }
}

fn mapped_address(
    start: usize,
    len: usize,
    region_start: usize,
    region_end: usize,
    bus_base: u32,
) -> Result<u32> {
    let size = region_end
        .checked_sub(region_start)
        .filter(|size| *size != 0)
        .ok_or("invalid DMA linker reservation")?;
    if region_start % 64 != 0 || bus_base % 64 != 0 {
        return Err("DMA memory window must be 64-byte aligned");
    }
    // Validate the full window, including its final byte, not only this buffer.
    let last = u32::try_from(size.saturating_sub(1))
        .map_err(|_| "DMA memory window exceeds 32-bit addressing")?;
    bus_base
        .checked_add(last)
        .ok_or("DMA bus window overflows")?;
    let end = start.checked_add(len).ok_or("DMA buffer range overflows")?;
    if start < region_start || start >= region_end || end > region_end {
        return Err("DMA allocation is outside reserved HyperRAM");
    }
    let offset = start
        .checked_sub(region_start)
        .and_then(|offset| u32::try_from(offset).ok())
        .ok_or("DMA buffer offset overflows")?;
    bus_base.checked_add(offset).ok_or("DMA address overflow")
}

#[cfg(test)]
mod address_tests {
    use super::{DmaMapper, DmaMemory, mapped_address};

    #[test]
    fn mapping_before_preparation_is_rejected_without_memory_access() {
        let memory = DmaMemory::new();
        assert!(
            memory
                .hci()
                .map(ssmcu_dma_region::CPU_BASE as *mut u8, 64)
                .is_err()
        );
    }

    #[test]
    fn repeated_preparation_leaves_existing_state_untouched() {
        let mut memory = DmaMemory::new();
        memory.preparation_started = true;
        memory.original_lsu = Some(0x1234_5678);
        memory.cpu_ready = true;
        // The repeat guard must return before readiness, cache or MMIO access.
        assert!(matches!(
            memory.prepare_internal(true),
            Err("HyperRAM preparation is single-use")
        ));
        assert_eq!(memory.original_lsu, Some(0x1234_5678));
        assert!(memory.cpu_ready);

        // Finishing clears original_lsu, but must not allow reinitialization.
        memory.original_lsu = None;
        memory.cpu_ready = false;
        assert!(matches!(
            memory.prepare_internal(false),
            Err("HyperRAM preparation is single-use")
        ));
        assert_eq!(memory.original_lsu, None);
        assert!(!memory.cpu_ready);
    }

    #[test]
    fn maps_only_complete_allocations_in_the_reserved_window() {
        // Synthetic addresses; this test does not assert an AST1040 bus map.
        assert_eq!(
            mapped_address(0x1000, 64, 0x1000, 0x2000, 0x8000),
            Ok(0x8000)
        );
        assert_eq!(
            mapped_address(0x1ffc, 4, 0x1000, 0x2000, 0x8000),
            Ok(0x8ffc)
        );
        assert!(mapped_address(0x0ffc, 4, 0x1000, 0x2000, 0x8000).is_err());
        assert!(mapped_address(0x1ffc, 5, 0x1000, 0x2000, 0x8000).is_err());
        assert!(mapped_address(0x2000, 0, 0x1000, 0x2000, 0x8000).is_err());
    }

    #[test]
    fn maps_cpu_hyperram_to_the_hci_dma_window() {
        let cpu = ssmcu_dma_region::CPU_BASE;
        let bus = ssmcu_dma_region::BUS_BASE;
        let end = cpu + ssmcu_dma_region::SIZE;
        assert_eq!(mapped_address(cpu, 64, cpu, end, bus), Ok(bus));
        assert_eq!(
            mapped_address(cpu + 0x400, 4, cpu, end, bus),
            Ok(bus + 0x400)
        );
        assert!(mapped_address(0x21c6_0000, 4, cpu, end, bus).is_err());
        assert!(mapped_address(bus as usize, 4, cpu, end, bus).is_err());
    }

    #[test]
    fn rejects_bad_windows_and_arithmetic_overflow() {
        assert!(mapped_address(0x1000, 4, 0x1000, 0x1000, 0x8000).is_err());
        assert!(mapped_address(0x1000, 4, 0x1000, 0x0800, 0x8000).is_err());
        assert!(mapped_address(0x1001, 4, 0x1001, 0x2000, 0x8000).is_err());
        assert!(mapped_address(0x1000, 4, 0x1000, 0x2000, 0x8001).is_err());
        assert!(mapped_address(0x1000, 4, 0x1000, 0x2000, 0xffff_ffc0).is_err());
        assert!(mapped_address(0x1000, usize::MAX, 0x1000, 0x2000, 0x8000).is_err());
    }
}
