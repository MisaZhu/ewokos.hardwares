/*
 * EwokOS AArch64 linker script for the Apple M4 family (Mac mini / MacBook
 * Pro, T8132).
 *
 * DRAM starts at 0x10001384000 (above 1TiB), shared by both SKUs:
 *   - .init is linked at its physical load address (0x10011384000) so the
 *     pre-MMU code works unchanged;
 *   - the rest of the kernel is linked in the high half at
 *     KERNEL_BASE + (physical - RAM_BASE), which is what V2P/P2V expect.
 *
 * The UEFI loader copies the raw binary to LOAD_ADDRESS, so the values here
 * must match kernel/config.mk and efi/main.c.
 */
ENTRY(__entry)

base_address = 0x4000000000;
PROVIDE(phys_base = 0x10001384000);

PHDRS
{
  init   PT_LOAD FLAGS(5); /* read-only, executable*/
  text   PT_LOAD FLAGS(5); /* read-only, executable*/
}

SECTIONS
{
	.init start_address : AT(start_address) ALIGN(page_align_size)
	{
    KEEP(*(.init .init.*))
		*/start*.o(.text .text.*)
		*/start*.o(.rodata .rodata.*)
		*/start*.o(.data .data.*)
		*/start*.o(.bss .bss.*)
		*(.bootvec)
	} : init
	. = . + 0x4000;
	_svc_start_stack = .;
	_init_end = ALIGN(page_align_size);

	/* Kernel proper: high-half VMA, physical LMA right after .init. */
	PROVIDE(_kernel_start = base_address + (_init_end - phys_base));

	.text base_address + (_init_end - phys_base) : AT(_init_end) ALIGN(page_align_size)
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

	. = . + 0x4000;
	_ap_boot_stack = .;
	PROVIDE(_kernel_sp = .);

	. = ALIGN(page_align_size);
	PROVIDE(_kernel_end = .);
}
