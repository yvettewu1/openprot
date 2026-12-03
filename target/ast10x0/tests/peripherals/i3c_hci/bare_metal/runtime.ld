/* Licensed under the Apache-2.0 license
 * SPDX-License-Identifier: Apache-2.0
 */
ENTRY(Reset)

/* AST1040 CM4 sees internal HyperRAM at zero; SRAM is a legacy region name.
 * The 128 KiB DMA pool is HyperRAM offset 0x000A0000, also its HCI DMA address.
 * The loader must make HyperRAM usable before loading/executing this image. */
MEMORY
{
    SRAM (rwx) : ORIGIN = 0x00000000, LENGTH = 640K
    DMA_NC (rw) : ORIGIN = 0x000A0000, LENGTH = 128K
}
__stack_top = ORIGIN(SRAM) + LENGTH(SRAM);

SECTIONS
{
    .vector_table ORIGIN(SRAM) :
    {
        KEEP(*(.vector_table))
    } > SRAM

    .text 0x00000800 :
    {
        KEEP(*(.text.Reset))
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(4);
    } > SRAM

    .ARM.exidx : { *(.ARM.exidx*) } > SRAM
    .data :
    {
        . = ALIGN(4);
        *(.data .data.*)
        . = ALIGN(4);
    } > SRAM
    /* The binary is loaded into CM4 HyperRAM: .data is already in place. */
    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        __bss_start = .;
        *(.bss .bss.* COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > SRAM

    /* Reserved CPU-address window, not inherently non-cacheable on G2.
     * NOLOAD memory is initialized explicitly before ring enable. */
    .dma_nc (NOLOAD) : ALIGN(64)
    {
        __dma_nc_start = .;
        KEEP(*(.dma_nc))
        . = ALIGN(64);
        __dma_nc_end = .;
    } > DMA_NC
    /DISCARD/ : { *(.eh_frame*) }
}
ASSERT(SIZEOF(.vector_table) <= 0x800, "Vector table overlaps code")
ASSERT(__bss_end <= __stack_top - 16384, "Reserve at least 16 KiB for the stack")
