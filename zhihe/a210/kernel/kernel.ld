/* SPDX-License-Identifier: Apache-2.0 */

OUTPUT_ARCH(riscv)
ENTRY(a210_image_entry)

PHDRS
{
    code PT_LOAD FLAGS(5);
    data PT_LOAD FLAGS(6);
}

SECTIONS
{
    . = 0x80200000;
    .text : {
        KEEP(*(.text.a210_image))
        KEEP(*(.init .init.*))
        *(.text .text.*)
    } :code
    _kernel_start = a210_image_entry;
    .rodata : { *(.rodata .rodata.* .srodata .srodata.*) } :code
    .ramdisk : ALIGN(4096) { KEEP(*(.a210_ramdisk)) } :code
    .data : ALIGN(4096) { *(.data .data.* .sdata .sdata.* .got .got.*) } :data
    .bss (NOLOAD) : ALIGN(16) {
        _bss_start = .;
        *(.bss .bss.* .sbss .sbss.* COMMON)
        . = ALIGN(8);
        _bss_end = .;
    } :data
    .stacks (NOLOAD) : ALIGN(16) {
        . += 0x2000; _svc_start_stack = .;
        . += 0x4000; _irq_stack = .;
        . += 0x4000; _svc_stack = .;
    } :data
    /* U-Boot may copy the full Image size advertised in the header. */
    .image_tail : { . = ALIGN(. + 1, 4096) - 1; BYTE(0); } :data
    _kernel_sp = _svc_stack;
    _kernel_end = .;
    a210_image_size = _kernel_end - a210_image_entry;

    /DISCARD/ : { *(.eh_frame .eh_frame.* .comment .note .note.*) }
}

ASSERT(a210_header_end - a210_image_entry == 64, "invalid RISC-V Image header size")
ASSERT(a210_image_entry == 0x80200000, "unexpected A210 load address")
ASSERT(SIZEOF(.ramdisk) > 0 && SIZEOF(.ramdisk) <= 0x2000000, "provide a rootfs of at most 32 MiB")
ASSERT(SIZEOF(.ramdisk) % 4096 == 0, "rootfs image size must be a multiple of 4096 bytes")
