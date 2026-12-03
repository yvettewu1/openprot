// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]

//! Device-independent views of platform-mapped DMA memory.
//!
//! A buffer is an address view, not an allocator or an ownership token. The
//! driver retains exclusive ownership of backing storage until DMA is stopped.
//! This contract requires uncached or coherent memory; streaming cache
//! maintenance needs a separate ownership/synchronization API.

pub type Result<T> = core::result::Result<T, &'static str>;

#[derive(Debug, Clone, Copy)]
pub struct DmaBuffer {
    cpu: *mut u8,
    bus: u32,
    len: usize,
}

impl DmaBuffer {
    /// Describe a contiguous mapping without accessing memory.
    /// Only a DmaMapper implementation establishes that it is usable by hardware.
    pub fn from_mapping(cpu: *mut u8, bus: u32, len: usize) -> Result<Self> {
        if cpu.is_null() || len == 0 {
            return Err("empty DMA mapping");
        }
        (cpu as usize)
            .checked_add(len)
            .ok_or("DMA CPU range overflows")?;
        let last = u32::try_from(len.saturating_sub(1))
            .map_err(|_| "DMA mapping exceeds 32-bit addressing")?;
        bus.checked_add(last).ok_or("DMA bus range overflows")?;
        Ok(Self { cpu, bus, len })
    }

    /// RAM pointer only; callers must obey the backing storage's ownership.
    pub const fn cpu_ptr(&self) -> *mut u8 {
        self.cpu
    }

    pub const fn len(&self) -> usize {
        self.len
    }

    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Address of a complete subrange in this device's view.
    pub fn bus_address(&self, offset: usize, len: usize) -> Result<u32> {
        let end = offset.checked_add(len).ok_or("DMA subrange overflows")?;
        if offset >= self.len || end > self.len {
            return Err("DMA subrange outside mapped buffer");
        }
        let offset = u32::try_from(offset).map_err(|_| "DMA offset exceeds 32 bits")?;
        self.bus.checked_add(offset).ok_or("DMA address overflows")
    }

    /// Validate a CPU subrange while preserving the allocation's pointer.
    pub fn address_of(&self, ptr: *const u8, len: usize) -> Result<u32> {
        let offset = (ptr as usize)
            .checked_sub(self.cpu as usize)
            .ok_or("DMA pointer before mapped buffer")?;
        self.bus_address(offset, len)
    }
}

/// Platform-selected address view for one DMA initiator.
///
/// # Safety
/// On success, map must return the requested CPU range, with a corresponding
/// contiguous device address for every byte. Memory must be initialized and
/// uncached/coherent. The mapping must remain valid even if this mapper is
/// dropped, until all users have stopped DMA and relinquished the storage.
/// It must reject unprepared, inaccessible or unsupported ranges. Mapping does
/// not grant ownership: callers separately own their static buffers and must
/// not share them with CPU/DMA users concurrently.
pub unsafe trait DmaMapper {
    fn map(&self, cpu: *mut u8, len: usize) -> Result<DmaBuffer>;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validates_the_entire_buffer_and_subrange() {
        let cpu = 0x1000 as *mut u8;
        let buffer = DmaBuffer::from_mapping(cpu, 0x8000, 64).unwrap();
        assert_eq!(buffer.cpu_ptr(), cpu);
        assert_eq!(buffer.bus_address(60, 4), Ok(0x803c));
        assert_eq!(buffer.address_of(0x103c as *const u8, 4), Ok(0x803c));
        assert!(buffer.address_of(0x0fff as *const u8, 1).is_err());
        assert!(buffer.bus_address(60, 5).is_err());
        assert!(buffer.bus_address(64, 0).is_err());
        assert!(buffer.bus_address(usize::MAX, 2).is_err());
        assert!(DmaBuffer::from_mapping(cpu, 0xffff_fff0, 64).is_err());
        assert!(DmaBuffer::from_mapping(usize::MAX as *mut u8, 0, 4).is_err());
        assert!(DmaBuffer::from_mapping(core::ptr::null_mut(), 0, 4).is_err());
        assert!(DmaBuffer::from_mapping(cpu, 0, 0).is_err());
    }
}
