ENTRY(__entry)

base_address = 0x80000000;
start_address = 0x8000; /*for real hardware*/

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
	PROVIDE(_kernel_start = base_address + _init_end);

	.text base_address + _init_end : AT(_init_end) ALIGN(4096)
	{
		KEEP(*(.text))
		*(.text)
	} : text
	. = ALIGN(4096);

	.data : { /** data segment */
		*(.data*)
	}
	. = ALIGN(4096);

	_bss_start = .;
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
	/*
	 * SMP: all APs enter on ONE shared static 16K entry stack
	 * (_ap_boot_stack); bring-up is serialized by the boot core's
	 * actived wait, and each AP hands off to a per-core SVC stack
	 * kmalloc'd at runtime for the ACTUAL core count (kernel.c
	 * _core_svc_stacks) once the full kernel VM is active.  Keep the
	 * slot INSIDE the image: AP bootstrap tables only map early
	 * kernel memory.
	 */
	. = . + 0x4000;
	_ap_boot_stack = .;
	PROVIDE(_kernel_sp = .);

	. = ALIGN(4096);
	PROVIDE(_kernel_end = .);
}
