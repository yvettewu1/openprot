// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
//! DMA storage, hardware-stride validation and exclusive per-bus allocation.
use super::super::config::{
    BUSES, DMA_INSTANCE_COUNT, DMA_TOTAL_PAYLOAD_BYTES, dma_index, dma_payload_offset,
};
use super::super::cpu::AtomicU32;
use super::DmaError;
use super::{DmaResult, ENTRIES, IBI_CHUNK_POOL_SIZE, IBI_CHUNK_SIZE, IBI_STATUS_RING_ENTRIES};
use core::{cell::Cell, ptr::addr_of_mut, sync::atomic::Ordering};
use openprot_hal_dma::{DmaBuffer, DmaMapper};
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

// The linker places static storage in the platform's DMA section. The mapper
// validates every allocation before use; HCI knows no CPU or device base address.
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

/// Validate that a provider describes exactly the driver-owned allocation.
fn map_buffer(mapper: &dyn DmaMapper, cpu: *mut u8, len: usize) -> DmaResult<DmaBuffer> {
    let buffer = mapper.map(cpu, len).map_err(DmaError::Fault)?;
    if buffer.cpu_ptr() != cpu || buffer.len() != len {
        return Err(DmaError::Fault(
            "DMA mapper returned a different allocation",
        ));
    }
    if cpu as usize % 64 != 0 || buffer.bus_address(0, len).map_err(DmaError::Fault)? % 64 != 0 {
        return Err(DmaError::Fault("DMA buffers must be 64-byte aligned"));
    }
    Ok(buffer)
}

// A failed shutdown keeps the reservation: hardware may still access memory.
static CLAIMED: AtomicU32 = AtomicU32::new(0);

struct DmaClaim {
    bit: u32,
    quiescent: Cell<bool>,
}

impl DmaClaim {
    fn take(bus: usize) -> DmaResult<Self> {
        let bit = 1u32
            .checked_shl(bus as u32)
            .ok_or(DmaError::Fault("invalid DMA bus"))?;
        if CLAIMED.fetch_or(bit, Ordering::AcqRel) & bit != 0 {
            return Err(DmaError::Fault("DMA bus resources already owned"));
        }
        Ok(Self {
            bit,
            quiescent: Cell::new(true),
        })
    }
}

impl Drop for DmaClaim {
    fn drop(&mut self) {
        if self.quiescent.get() {
            CLAIMED.fetch_and(!self.bit, Ordering::AcqRel);
        }
    }
}

pub(super) struct DmaMemory {
    pub(super) descriptors: DmaBuffer,
    pub(super) ibi_data: DmaBuffer,
    pub(super) payload: DmaBuffer,
    claim: DmaClaim,
}

impl DmaMemory {
    pub(super) fn claim(bus: usize, mapper: &dyn DmaMapper) -> DmaResult<Self> {
        let index = dma_index(bus).ok_or(DmaError::Fault(
            "bus has no DMA resources in board configuration",
        ))?;
        let payload_len = BUSES
            .get(bus)
            .ok_or(DmaError::Fault("invalid DMA bus"))?
            .dma_payload_bytes;
        // Acquire before mapping, and release on every partial mapping failure.
        let claim = DmaClaim::take(bus)?;
        // SAFETY: dma_index selects this bus's static descriptor slot. This only
        // forms a pointer; the mapper must validate readiness before any access.
        let descriptors = unsafe {
            addr_of_mut!(DESCRIPTORS)
                .cast::<DescriptorMemory>()
                .add(index)
                .cast()
        };
        // SAFETY: the same checked index selects this bus's disjoint IBI storage.
        let ibi_data = unsafe {
            addr_of_mut!(IBI_DATA)
                .cast::<IbiDataMemory>()
                .add(index)
                .cast()
        };
        // SAFETY: board configuration computes a bounded, disjoint payload
        // segment for this claimed bus. No memory is accessed here.
        let payload = unsafe {
            addr_of_mut!(PAYLOAD)
                .cast::<u8>()
                .add(dma_payload_offset(bus))
        };
        Ok(Self {
            descriptors: map_buffer(
                mapper,
                descriptors,
                core::mem::size_of::<DescriptorMemory>(),
            )?,
            ibi_data: map_buffer(mapper, ibi_data, core::mem::size_of::<IbiDataMemory>())?,
            payload: map_buffer(mapper, payload, payload_len)?,
            claim,
        })
    }

    pub(super) fn descriptor_ptr(&self) -> *mut DescriptorMemory {
        self.descriptors.cpu_ptr().cast()
    }

    pub(super) fn arm(&self) {
        self.claim.quiescent.set(false);
    }

    pub(super) fn stopped(&self) {
        self.claim.quiescent.set(true);
    }
}

#[cfg(test)]
mod ownership_tests {
    use super::*;

    struct RejectMapping;

    // SAFETY: always rejects without accessing memory or exposing a mapping.
    unsafe impl DmaMapper for RejectMapping {
        fn map(&self, _: *mut u8, _: usize) -> openprot_hal_dma::Result<DmaBuffer> {
            Err("memory is not prepared")
        }
    }

    #[test]
    fn partial_mapping_failure_releases_the_unarmed_claim() {
        const BUS: usize = 30; // disjoint from every configured HCI bus
        let fail = || -> DmaResult<()> {
            let _claim = DmaClaim::take(BUS)?;
            map_buffer(&RejectMapping, 0x1000 as *mut u8, 64)?;
            Ok(())
        };
        assert!(fail().is_err());
        let retry = DmaClaim::take(BUS).unwrap();
        assert!(DmaClaim::take(BUS).is_err());
        drop(retry);
        assert!(DmaClaim::take(BUS).is_ok());
    }

    #[test]
    fn failed_stop_keeps_claim_until_hardware_recovery() {
        const BUS: usize = 29;
        let claim = DmaClaim::take(BUS).unwrap();
        claim.quiescent.set(false);
        drop(claim);
        assert!(DmaClaim::take(BUS).is_err());
        // Test-only reset of the synthetic claim; no hardware ran.
        CLAIMED.fetch_and(!(1 << BUS), Ordering::AcqRel);
    }

    #[test]
    fn stopped_claim_can_be_reused() {
        const BUS: usize = 28;
        let claim = DmaClaim::take(BUS).unwrap();
        claim.quiescent.set(false);
        claim.quiescent.set(true);
        drop(claim);
        assert!(DmaClaim::take(BUS).is_ok());
    }
}
