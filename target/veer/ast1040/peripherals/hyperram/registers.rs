// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

//! Private HyperRAM register boundary. The SSMCU PAC lacks HYPERARB/HYPERCSR;
//! layouts follow caliptra-mcu-sw 98d8659 registers/generated-peripherals/src/
//! aspeed_hyperram.rs. SCU memory-clock and OTP accesses use the board PAC.
//! No LSU, cache, DMA allocator or kernel policy belongs in this boundary.

use core::{cell::Cell, marker::PhantomData};
use critical_section::Mutex;
use tock_registers::interfaces::{Readable, Writeable};
use tock_registers::register_structs;
use tock_registers::registers::{ReadOnly, ReadWrite};

use super::Result;

const ARB_BASE: usize = 0x34c1_c000;
const CSR_BASE: usize = 0x34c1_d000;
const RESET_DONE: u32 = 1;
const AES_ENABLE: u32 = (1 << 0) | (1 << 4);
const AES_BYPASS: u32 = (1 << 8) | (1 << 12);
const ECC_ENABLE: u32 = (1 << 16) | (1 << 20);
const PROTECTION_ENABLE: u32 = (1 << 24) | (1 << 28);
const ECC_RANGE: u32 = 0x0e00_0000; // Start 0, length 14 MiB, in 4 KiB units.

register_structs! {
    Csr {
        (0x000 => _reserved0),
        (0x008 => mm_reset: ReadWrite<u32>),
        (0x00c => mr_ctrl: ReadWrite<u32>),
        (0x010 => timing_pgsz: ReadWrite<u32>),
        (0x014 => dpd_cfg: ReadWrite<u32>),
        (0x018 => hs_cfg: ReadWrite<u32>),
        (0x01c => _reserved1c),
        (0x02c => dqstmo: ReadWrite<u32>),
        (0x030 => @END),
    },
    Arb {
        (0x000 => _reserved0),
        (0x004 => ctrl0: ReadWrite<u32>),
        (0x008 => ctrl1: ReadWrite<u32>),
        (0x00c => _reservedc),
        (0x05c => mr_ctrl: ReadWrite<u32>),
        (0x060 => _reserved60),
        (0x064 => phycfg: [ReadWrite<u32>; 2]),
        (0x06c => _reserved6c),
        (0x074 => eccaddr: ReadWrite<u32>),
        (0x078 => _reserved78),
        (0x244 => status0: ReadOnly<u32>),
        (0x248 => _reserved248),
        (0xff8 => hyperram_config0: ReadWrite<u32>),
        (0xffc => @END),
    }
}

static CLAIMED: Mutex<Cell<bool>> = Mutex::new(Cell::new(false));

/// The claim is never released: dropping a handle does not reset RAM used by
/// another peripheral. Platform teardown must first stop all memory clients.
pub(super) struct Registers {
    _not_send_sync: PhantomData<*const ()>,
}

impl Registers {
    pub(super) fn take() -> Option<Self> {
        critical_section::with(|cs| {
            if CLAIMED.borrow(cs).replace(true) {
                None
            } else {
                Some(Self {
                    _not_send_sync: PhantomData,
                })
            }
        })
    }

    fn arb(&self) -> &Arb {
        // SAFETY: documented aligned SSMCU HyperRAM arbiter base. This singleton
        // owns access; register references remain private and are not stored.
        unsafe { &*(ARB_BASE as *const Arb) }
    }

    fn csr(&self) -> &Csr {
        // SAFETY: documented aligned SSMCU HyperRAM controller base, owned by
        // this singleton. Register references remain private and are not stored.
        unsafe { &*(CSR_BASE as *const Csr) }
    }

    pub(super) fn status(&self) -> u32 {
        self.arb().status0.get()
    }

    pub(super) fn initialized(&self) -> Result<bool> {
        let status = self.status();
        if status == u32::MAX {
            return Err("HyperRAM status register is inaccessible");
        }
        Ok(status & RESET_DONE != 0)
    }

    pub(super) fn reset_done(&self) -> bool {
        self.status() & RESET_DONE != 0
    }

    pub(super) fn control(&self) -> u32 {
        self.arb().ctrl1.get()
    }

    pub(super) fn active_features(&self) -> bool {
        self.control() & (AES_ENABLE | ECC_ENABLE | PROTECTION_ENABLE) != 0
    }

    pub(super) fn start_reset(&self) -> Result<()> {
        // SAFETY: driver singleton owns memory clock setup. Use the PAC
        // for the supported SCU block and preserve unrelated clock selectors.
        let scu = unsafe { &*device::Scu::ptr() };
        // SAFETY: reference AST1040 MEMCLK_DIV=1 (250 MHz memory setting).
        scu.scu280()
            .modify(|_, w| unsafe { w.scumemclkdiv().bits(1) });
        if scu.scu280().read().scumemclkdiv().bits() != 1 {
            return Err("HyperRAM memory clock readback failed");
        }

        self.arb().ctrl0.set(self.arb().ctrl0.get() | 1);
        self.csr().dpd_cfg.set(0x0194_97c8);
        self.csr().hs_cfg.set(0x003f_1510);
        self.csr().timing_pgsz.set(0x0a97_e1f4);
        self.csr().mm_reset.set(0x0001_43e8);
        self.csr().dqstmo.set(0x0000_0026);
        super::fence();

        Ok(())
    }

    pub(super) fn configure_device(&self) {
        self.arb().hyperram_config0.set(0x0000_8f5f);
        self.csr().mr_ctrl.set(0);
        self.arb().mr_ctrl.set(0);
        // Standalone cold bring-up keeps reset-default AES bypass. It does
        // not provision keys or replace an already initialized secure setup.
        self.arb().ctrl1.set(self.arb().ctrl1.get() | AES_BYPASS);
    }

    pub(super) fn enable_requested_ecc(&self) -> Result<()> {
        // SAFETY: the driver owns memory setup; this reads only the SCU ECC
        // strap through the board PAC and retains no register reference.
        let scu = unsafe { &*device::Scu::ptr() };
        // Honor the hardware ECC strap. Unlike the reference runtime's
        // production initializer, only the caller's scratch is subsequently cleared.
        if scu.scu858().read().bits() & 1 != 0 {
            self.arb().eccaddr.set(ECC_RANGE);
            self.arb().ctrl1.set(self.arb().ctrl1.get() | ECC_ENABLE);
            super::fence();
            if self.arb().eccaddr.get() != ECC_RANGE
                || self.arb().ctrl1.get() & ECC_ENABLE != ECC_ENABLE
            {
                return Err("HyperRAM ECC configuration readback failed");
            }
        }
        Ok(())
    }

    pub(super) fn phy(&self, index: usize) -> Result<u32> {
        self.arb()
            .phycfg
            .get(index)
            .map(|register| register.get())
            .ok_or("invalid HyperRAM PHY index")
    }

    pub(super) fn set_phy(&self, index: usize, value: u8) -> Result<()> {
        let register = self
            .arb()
            .phycfg
            .get(index)
            .ok_or("invalid HyperRAM PHY index")?;
        register.set((register.get() & !super::PHY_CAL_MASK) | u32::from(value));
        super::fence();
        // At least the reference's 1 us settling time at a 400 MHz CPU.
        for _ in 0..1000 {
            core::hint::spin_loop();
        }
        if register.get() & super::PHY_CAL_MASK != u32::from(value) {
            return Err("HyperRAM PHY readback failed");
        }
        Ok(())
    }

    pub(super) fn restore_phy(&self, original_phy: [u32; 2]) -> Result<()> {
        for (register, original) in self.arb().phycfg.iter().zip(original_phy) {
            register.set(original);
        }
        super::fence();
        if self
            .arb()
            .phycfg
            .iter()
            .zip(original_phy)
            .any(|(r, value)| r.get() != value)
        {
            return Err("HyperRAM calibration failed; PHY restoration failed");
        }
        Ok(())
    }
}
