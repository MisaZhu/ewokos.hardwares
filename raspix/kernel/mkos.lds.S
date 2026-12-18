ENTRY(__entry)

/* base_address comes from config.mk (BASE_ADDRESS, per ARCH) via --defsym */

PHDRS
{
  init   PT_LOAD FLAGS(5); /* read-only, executable*/
  text   PT_LOAD FLAGS(5); /* read-only, executable*/
}

SECTIONS
{
	/*bootloader will be compiled with phy address base at 0x8000*/
	.init start_address : AT(start_address) ALIGN(page_align_size)
	{
    KEEP(*(.init .init.*))
		*/start*.o(.text .text.*)
		*/start*.o(.rodata .rodata.*)
		*/start*.o(.data .data.*)
		*/start*.o(.bss .bss.*)
	} : init
	. = . + 0x4000;
	_svc_start_stack = .;
	_init_end = ALIGN(page_align_size);

	/*kernel will be compiled with virtual address base at 2GB*/
	PROVIDE(_kernel_start = base_address + _init_end);

	.text base_address + _init_end : AT(_init_end) ALIGN(page_align_size)
	{
		KEEP(*(.text))
		*(.text)
	} : text
	. = ALIGN(page_align_size);

	.data : { /** data segment */
		*(.data*)
	}
	. = ALIGN(page_align_size);

	_bss_start = .;
	.bss : 
	{ 
		*(.bss*)
	}
	. = ALIGN(page_align_size);
	_bss_end = .;

	. = . + 0x4000;
	_irq_stack = .;

	. = . + 0x4000;
	_abt_stack = .;

	. = . + 0x4000;
	_undef_stack = .;

	. = . + 0x4000;
	_svc_stack = .;
	/*
	 * SMP (both aarch64 and arm v7): all APs enter on ONE shared static
	 * 16K entry stack (_ap_boot_stack); bring-up is serialized by the boot
	 * core's actived wait, and each AP hands off to a per-core SVC stack
	 * kmalloc'd at runtime for the ACTUAL core count (kernel.c
	 * _core_svc_stacks) once the full kernel VM is active.  Keep the slot
	 * INSIDE the image: AP bootstrap tables only map early kernel memory;
	 * past _kernel_end lie vsyscall/page-table memory.  arm v7 APs use the
	 * low init-section buffer (_svc_start_stack) only while the MMU is
	 * off, then switch to this shared slot; its banked IRQ/ABT/UND stacks
	 * stay static per-core.
	 */
	. = . + 0x4000;
	_ap_boot_stack = .;
	PROVIDE(_kernel_sp = .);

	. = ALIGN(page_align_size);
	PROVIDE(_kernel_end = .);
}
