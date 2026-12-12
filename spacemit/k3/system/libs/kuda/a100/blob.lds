/* A100 代码 blob:链接基址 0,text/rodata/data 连续,上传到内核代码窗。
   .bss 不进二进制(代码窗上传前由用户态清零)。入口 a100_dispatch 在偏移 0。 */
OUTPUT_ARCH(riscv)
ENTRY(a100_dispatch)
SECTIONS
{
    . = 0;
    .text : {
        KEEP(*(.text.dispatch))
        *(.text .text.*)
    }
    . = ALIGN(8);
    .rodata : { *(.rodata .rodata.*) }
    . = ALIGN(8);
    .data : {
        . = ALIGN(8);
        __relro_start = .;
        *(.data.rel.ro .data.rel.ro.*)
        . = ALIGN(8);
        __relro_end = .;
        *(.data .data.*)
    }
    . = ALIGN(8);
    .bss : { *(.bss .bss.*) *(COMMON) }
    /DISCARD/ : { *(.comment) *(.riscv.attributes) *(.eh_frame) *(.got*) *(.plt*) }
}