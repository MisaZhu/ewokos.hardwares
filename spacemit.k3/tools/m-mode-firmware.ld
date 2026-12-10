ENTRY(_start)

SECTIONS
{
  . = 0xffe00000;
  .text : {
    *(.text .text.*)
    *(.rodata .rodata.*)
  }
  .data : { *(.data .data.*) }
  .bss : { *(.bss .bss.*) }
  /DISCARD/ : { *(.comment) *(.eh_frame) }
}
