// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
//! DMA storage, hardware-stride validation and exclusive per-bus allocation.
use super::super::config::{
    BUSES, DMA_BUS_BASE, DMA_INSTANCE_COUNT, DMA_TOTAL_PAYLOAD_BYTES, dma_index, dma_payload_offset,
};
use super::super::cpu::AtomicU32;
use super::DmaError;
use super::{DmaResult, ENTRIES, IBI_CHUNK_POOL_SIZE, IBI_CHUNK_SIZE, IBI_STATUS_RING_ENTRIES};
use core::{cell::Cell, ptr::addr_of_mut, sync::atomic::Ordering};
// PAC exposes all three hardware structure-size fields as u8 byte counts.
// Reserve the entire representable range rounded to a DWORD. Slot indexing
// still uses the actual reported stride, never this static capacity.
const DESCRIPTOR_STRIDE_CAPACITY: usize = (u8::MAX as usize + 3) & !3;
pub(super) const COMMAND_STORAGE_BYTES: usize = ENTRIES * DESCRIPTOR_STRIDE_CAPACITY;
pub(super) const RESPONSE_STORAGE_BYTES: usize = ENTRIES * DESCRIPTOR_STRIDE_CAPACITY;
pub(super) const IBI_STATUS_STORAGE_BYTES: usize =
    IBI_STATUS_RING_ENTRIES * DESCRIPTOR_STRIDE_CAPACITY;
#[derive(Clone, Copy)]
pub(super) struct PayloadAllocation {
    pub(super) offset: usize,
    pub(super) len: usize,
}

/// First-fit allocation among the at most ENTRIES live command buffers.
pub(super) fn payload_offset(
    live: &[Option<PayloadAllocation>; ENTRIES],
    len: usize,
    capacity: usize,
) -> Option<usize> {
    let mut offset = 0usize;
    loop {
        let end = offset.checked_add(len)?;
        if end > capacity {
            return None;
        }
        let overlap = live
            .iter()
            .flatten()
            .find(|a| a.len != 0 && offset < a.offset + a.len && a.offset < end);
        match overlap {
            Some(a) => offset = a.offset + a.len,
            None => return Some(offset),
        }
    }
}

#[repr(C, align(64))]
pub(super) struct DescriptorMemory {
    pub(super) commands: [u32; COMMAND_STORAGE_BYTES / 4],
    pub(super) responses: [u32; RESPONSE_STORAGE_BYTES / 4],
    pub(super) ibi_status: [u32; IBI_STATUS_STORAGE_BYTES / 4],
}

impl DescriptorMemory {
    const fn empty() -> Self {
        Self {
            commands: [0; COMMAND_STORAGE_BYTES / 4],
            responses: [0; RESPONSE_STORAGE_BYTES / 4],
            ibi_status: [0; IBI_STATUS_STORAGE_BYTES / 4],
        }
    }
}

#[repr(C, align(64))]
pub(super) struct IbiDataMemory([u8; IBI_CHUNK_SIZE * IBI_CHUNK_POOL_SIZE]);

#[repr(C, align(64))]
struct PayloadMemory<const N: usize>([u8; N]);

// Reserve descriptor/IBI storage for enabled nodes with DMA reservations. Every bus
// receives a private pool segment and private descriptor ring regardless of role.
const _: () = assert!(
    DMA_INSTANCE_COUNT
        * (core::mem::size_of::<DescriptorMemory>() + core::mem::size_of::<IbiDataMemory>())
        + core::mem::size_of::<PayloadMemory<DMA_TOTAL_PAYLOAD_BYTES>>()
        <= ssmcu_dma_region::SIZE
);

#[unsafe(link_section = ".dma_nc")]
static mut DESCRIPTORS: [DescriptorMemory; DMA_INSTANCE_COUNT] =
    [const { DescriptorMemory::empty() }; DMA_INSTANCE_COUNT];
#[unsafe(link_section = ".dma_nc")]
static mut IBI_DATA: [IbiDataMemory; DMA_INSTANCE_COUNT] =
    [const { IbiDataMemory([0; IBI_CHUNK_SIZE * IBI_CHUNK_POOL_SIZE]) }; DMA_INSTANCE_COUNT];
#[unsafe(link_section = ".dma_nc")]
static mut PAYLOAD: PayloadMemory<DMA_TOTAL_PAYLOAD_BYTES> =
    PayloadMemory([0; DMA_TOTAL_PAYLOAD_BYTES]);

pub(super) fn validate_descriptor_stride(
    stride: usize,
    minimum: usize,
    entries: usize,
    capacity: usize,
) -> DmaResult<()> {
    if stride < minimum || stride % 4 != 0 {
        return Err(DmaError::Fault("invalid hardware DMA descriptor stride"));
    }
    let required = entries
        .checked_mul(stride)
        .ok_or(DmaError::Fault("DMA descriptor storage size overflow"))?;
    if required > capacity {
        return Err(DmaError::Fault(
            "hardware DMA descriptor stride exceeds backing storage",
        ));
    }
    Ok(())
}

pub(super) fn dma_address(ptr: *const u8, len: usize) -> DmaResult<u32> {
    if !ssmcu_dma_region::is_ready() {
        return Err(DmaError::Fault("HyperRAM DMA memory is not prepared"));
    }
    let bus_base = DMA_BUS_BASE.ok_or(DmaError::Fault(
        "SSMCU HCI DMA bus address is not configured",
    ))?;
    if !ssmcu_dma_region::validate_layout() || bus_base != ssmcu_dma_region::BUS_BASE {
        return Err(DmaError::Fault("HyperRAM linker/configuration mismatch"));
    }
    let region_start = ssmcu_dma_region::CPU_BASE;
    let region_end = region_start
        .checked_add(ssmcu_dma_region::SIZE)
        .ok_or(DmaError::Fault("HyperRAM reservation overflows"))?;
    mapped_address(ptr as usize, len, region_start, region_end, bus_base)
}

fn mapped_address(
    start: usize,
    len: usize,
    region_start: usize,
    region_end: usize,
    bus_base: u32,
) -> DmaResult<u32> {
    let size = region_end
        .checked_sub(region_start)
        .filter(|size| *size != 0)
        .ok_or(DmaError::Fault("invalid DMA linker reservation"))?;
    if region_start % 64 != 0 || bus_base % 64 != 0 {
        return Err(DmaError::Fault("DMA memory window must be 64-byte aligned"));
    }
    // Validate the full window, including its final byte, not only this buffer.
    let last = u32::try_from(size.saturating_sub(1))
        .map_err(|_| DmaError::Fault("DMA memory window exceeds 32-bit addressing"))?;
    bus_base
        .checked_add(last)
        .ok_or(DmaError::Fault("DMA bus window overflows"))?;
    let end = start
        .checked_add(len)
        .ok_or(DmaError::Fault("DMA buffer range overflows"))?;
    if start < region_start || start >= region_end || end > region_end {
        return Err(DmaError::Fault(
            "DMA allocation is outside reserved HyperRAM",
        ));
    }
    let offset = start
        .checked_sub(region_start)
        .and_then(|offset| u32::try_from(offset).ok())
        .ok_or(DmaError::Fault("DMA buffer offset overflows"))?;
    bus_base
        .checked_add(offset)
        .ok_or(DmaError::Fault("DMA address overflow"))
}

// A failed shutdown keeps the reservation: hardware may still access HyperRAM.
static CLAIMED: AtomicU32 = AtomicU32::new(0);
pub(super) struct DmaMemory {
    pub(super) descriptors: *mut DescriptorMemory,
    pub(super) ibi_data: *mut u8,
    pub(super) payload: *mut u8,
    pub(super) payload_capacity: usize,
    bit: u32,
    quiescent: Cell<bool>,
}
impl DmaMemory {
    pub(super) fn claim(bus: usize) -> DmaResult<Self> {
        // Reject before pointer construction or any ring/HyperRAM access.
        if !ssmcu_dma_region::is_ready() {
            return Err(DmaError::Fault("HyperRAM DMA memory is not prepared"));
        }
        let index = dma_index(bus).ok_or(DmaError::Fault(
            "bus has no DMA resources in board configuration",
        ))?;
        let bit = 1u32 << bus;
        if CLAIMED.fetch_or(bit, Ordering::AcqRel) & bit != 0 {
            return Err(DmaError::Fault("DMA bus resources already owned"));
        }
        Ok(Self {
            descriptors: unsafe {
                addr_of_mut!(DESCRIPTORS)
                    .cast::<DescriptorMemory>()
                    .add(index)
            },
            ibi_data: unsafe {
                addr_of_mut!(IBI_DATA)
                    .cast::<IbiDataMemory>()
                    .add(index)
                    .cast()
            },
            payload: unsafe {
                addr_of_mut!(PAYLOAD)
                    .cast::<u8>()
                    .add(dma_payload_offset(bus))
            },
            payload_capacity: BUSES[bus].dma_payload_bytes,
            bit,
            quiescent: Cell::new(true),
        })
    }
    pub(super) fn arm(&self) {
        self.quiescent.set(false);
    }
    pub(super) fn stopped(&self) {
        self.quiescent.set(true);
    }
}
impl Drop for DmaMemory {
    fn drop(&mut self) {
        if self.quiescent.get() {
            CLAIMED.fetch_and(!self.bit, Ordering::AcqRel);
        }
    }
}

#[cfg(test)]
mod address_tests {
    use super::mapped_address;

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
