// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0

//! Error types for the AST1080 MIPI I3C HCI driver.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum I3cHciError {
    /// DMA backend failure retained for application diagnostics.
    Dma(DmaError),
    InvalidBus,
    InvalidArgs,
    Timeout,
    /// Runtime wait cancelled or its IRQ registration was removed/replaced.
    Cancelled,
    Busy,
    /// Bus addresses or command ownership are uncertain; recover before submission.
    RecoveryRequired,
    /// PIO target recovery completed; every queued read/IBI and unread RX record
    /// was cancelled. Discard application-side expectations before submitting
    /// again. This is never a successful transfer completion.
    TargetTransfersCancelled {
        core_status: u32,
        pio_status: u32,
    },
    /// Static target IRQ response/payload storage overflowed. Recovery has
    /// cancelled pending operations and reset/resumed the hardware queues.
    TargetIrqOverflow,
    Unsupported,
    NoSpace,
    Transfer(u8),
    TransferStatus(u32),
}

pub type Result<T> = core::result::Result<T, I3cHciError>;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DmaError {
    Cancelled,
    Timeout(&'static str),
    Fault(&'static str),
}
impl DmaError {
    pub const fn message(self) -> &'static str {
        match self {
            Self::Cancelled => "DMA wait cancelled",
            Self::Timeout(message) | Self::Fault(message) => message,
        }
    }
}
impl core::fmt::Display for DmaError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(self.message())
    }
}
impl From<DmaError> for I3cHciError {
    fn from(error: DmaError) -> Self {
        match error {
            DmaError::Cancelled => Self::Cancelled,
            other => Self::Dma(other),
        }
    }
}
// Bare-metal diagnostic entry points return static messages.
impl From<DmaError> for &'static str {
    fn from(error: DmaError) -> Self {
        error.message()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn dma_timeout_conversion_retains_the_phase() {
        let error = DmaError::Timeout("DMA queue reset timeout");
        assert_eq!(I3cHciError::from(error), I3cHciError::Dma(error));
    }
}
