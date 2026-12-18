ENTRY(__entry)

base_address = 0x104000000;
start_address = 0x104000000;

PHDRS
{
  init   PT_LOAD FLAGS(5); /* read-only, executable*/
  text   PT_LOAD FLAGS(5); /* read-only, executable*/
}

SECTIONS
{
	/*bootloader will be compiled with phy address base at 0x8000*/
	.init start_address : AT(start_address) ALIGN(4096)
	{
	KEEP(*(.image_header))
	KEEP(*(.init .init.*))
		*/start*.o(.text .text.*)
		*/start*.o(.rodata .rodata.*)
		*/start*.o(.data .data.*)
		*/start*.o(.bss .bss.*)
	} : init
	. = . + 0x2000;
	_svc_start_stack = .;
	_init_end = ALIGN(4096);

	/*kernel will be compiled with virtual address base at 2GB*/
	PROVIDE(_kernel_start = _init_end);

	.text _init_end : AT(_init_end) ALIGN(4096)
	{
		KEEP(*(.text))
		*(.text)
	} : text
	. = ALIGN(4096);

	.data : { /** data segment */
		*(.data*)
		*(.got*)
		*(.got.plt*)
	}
	. = ALIGN(4096);
	_bss_start = .;
	/* objcopy -O binary stops at the last section with contents (.data) */
	__image_size = _bss_start - base_address;
	.bss : 
	{ 
		*(.bss*)
	}
	. = ALIGN(4096);
	_bss_end = .;

	. = . + 0x2000;
	_irq_stack = .;

	. = . + 0x2000;
	_abt_stack = .;

	. = . + 0x2000;
	_undef_stack = .;

	. = . + 0x2000;
	_svc_stack = .;
	PROVIDE(_kernel_sp = .);

	/*
	 * Shared static boot stack for secondary harts. Bring-up is
	 * serialized by the boot core's actived wait, so one 16K slot is
	 * enough; each AP switches to its runtime per-core SVC stack
	 * (kmalloc'd from the actual core count, published in
	 * _core_svc_stacks) via arch_ap_stack_handoff once the full kernel
	 * VM is active.
	 */
	. = . + 0x4000;
	_ap_boot_stack = .;

	. = ALIGN(4096);
	PROVIDE(_kernel_end = .);
}
