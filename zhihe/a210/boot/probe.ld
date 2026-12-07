/* SPDX-License-Identifier: Apache-2.0 */

OUTPUT_ARCH(riscv)
ENTRY(_start)

PHDRS
{
    text PT_LOAD FLAGS(5);
    data PT_LOAD FLAGS(6);
}

SECTIONS
{
    . = 0x80200000;
    .text : { KEEP(*(.text.boot)) *(.text .text.*) } :text
    .rodata : { *(.rodata .rodata.* .srodata .srodata.*) } :text
    .data : { *(.data .data.* .sdata .sdata.*) } :data
    _image_size = . - _start;
    .bss (NOLOAD) : { *(.bss .bss.* .sbss .sbss.* COMMON) } :data

    /DISCARD/ : { *(.eh_frame .eh_frame.* .comment .note .note.*) }
}

ASSERT(_boot_entry - _start == 64, "invalid RISC-V Image header size")
ASSERT(SIZEOF(.bss) == 0, "boot probe requires an image with no BSS")
