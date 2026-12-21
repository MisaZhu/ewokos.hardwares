/*
 * EwokOS AArch64 linker script for the MThreads MTT E300 (M1000).
 *
 * DRAM starts at 0x802000000 (device tree memory@802000000) and U-Boot
 * `booti` loads the image at kerneladdr 0x810200000:
 *   - .init is linked at its physical load address (0x810200000) so the
 *     pre-MMU code (adr/literal stack references) works unchanged;
 *   - the rest of the kernel is linked in the high half at
 *     KERNEL_BASE + (physical - RAM_BASE), which is what V2P/P2V expect.
 *
 * The ARM64 Image header has text_offset 0 and flags BIT(3), so U-Boot keeps
 * the image at kerneladdr instead of relocating it to DRAM base.
 */
ENTRY(__entry)

base_address = 0x4000000000;
/* Physical DRAM base; overridden by --defsym=phys_base=$(RAM_BASE). */
PROVIDE(phys_base = 0x802000000);

PHDRS
{
  init   PT_LOAD FLAGS(5); /* read-only, executable*/
  text   PT_LOAD FLAGS(5); /* read-only, executable*/
}

SECTIONS
{
	/* .init keeps the physical load address as its VMA: the pre-MMU entry
	 * code uses PC-relative addressing and must not see a high-half VMA. */
	.init start_address : AT(start_address) ALIGN(page_align_size)
	{
		/* Linux ARM64 Image header must be the first 64 bytes. */
		KEEP(*(.init.image_header))
		KEEP(*(.init .init.*))
		*/start*.o(.text .text.*)
		*/start*.o(.rodata .rodata.*)
		*/start*.o(.data .data.*)
		*/start*.o(.bss .bss.*)
		/* MTT E300 early console runs before the kernel VM is installed. */
		*(.text.mtt_e300_early .text.mtt_e300_early.*)
		/* late .init helpers that must not precede __entry */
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
	/* Shared static entry stack for APs; each AP hands off to its runtime
	 * per-core SVC stack in _slave_kernel_entry_c. */
	. = . + 0x4000;
	_ap_boot_stack = .;
	PROVIDE(_kernel_sp = .);

	. = ALIGN(page_align_size);
	PROVIDE(_kernel_end = .);

	/* Arm64 Linux Image effective size: physical extent from start_address
	 * through the end of the kernel plus stacks. */
	PROVIDE(__image_size = (_kernel_end - base_address + phys_base) - start_address);
}
