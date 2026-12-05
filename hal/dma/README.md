# DMA buffer mappings

This no_std contract separates a peripheral driver's buffers from platform
memory initialization and device address translation.

- DmaMapper validates an entire CPU allocation and returns its address view for
  one DMA initiator. Its unsafe implementation contract requires prepared,
  uncached/coherent memory and a mapping that outlives every DMA user, even when
  the temporary mapper handle is dropped.
- DmaBuffer describes a CPU pointer, a 32-bit device address and a byte length.
  Checked subranges prevent address overflow and crossing allocation bounds.
  It neither accesses memory nor owns it. Constructing a view alone does not
  establish a usable hardware mapping.
- The driver owns backing storage and serializes CPU/device access. It must
  retain the allocation after failed shutdown. A provider must not revoke the
  physical mapping while a user or DMA engine can still access it.

Streaming cached mappings are not supported by this contract. Such platforms
need explicit synchronization and ownership operations; a fence alone is not
cache maintenance. This interface contains no OS, PAC, CPU base address or
HyperRAM dependency.

The VeeR AST10x0 implementation is //target/veer/ast10x0:dma_memory. Its HCI mapper
is specific to HCI's address view; do not reuse it for another DMA initiator
without verifying that device's mapping.
