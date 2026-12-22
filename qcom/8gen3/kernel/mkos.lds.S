/*
 * EwokOS AArch64 linker script for machines with DRAM not based at 0.
 *
 * QCOM8GEN3 DRAM starts at 0x80000000, therefore:
 *   - .init is linked at its physical load address (0x80080000) so the
 *     pre-MMU code (adr/literal stack references) works unchanged;
 *   - the rest of the kernel is linked in the high half at
 *     KERNEL_BASE + (physical - RAM_BASE), which is what V2P/P2V expect.
 *
 * The UEFI stub copies the raw binary to LOAD_ADDRESS, so the value below
 * must match config.mk and ../efi/main.c.
 */
ENTRY(__entry)

base_address = 0x4000000000;
/* Physical DRAM base; overridden by --defsym=phys_base=$(RAM_BASE) for the
 * QEMU test variant (RAM_BASE=0x40000000). */
PROVIDE(phys_base = 0x80000000);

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
	/* __entry MUST be the first byte of the image: the UEFI loader jumps to
	 * the load address.  Pin boot.o's .init ahead of BSP .init helpers. */
	KEEP(*/boot.o(.init .init.*))
    KEEP(*(.init .init.*))
		*/start*.o(.text .text.*)
		*/start*.o(.rodata .rodata.*)
		*/start*.o(.data .data.*)
		*/start*.o(.bss .bss.*)
		/* QCOM8GEN3 UART bring-up runs before the MMU and must stay physical. */
		*(.text.qcom8gen3_early .text.qcom8gen3_early.*)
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
	/* All APs enter on ONE shared static 16K entry stack (_ap_boot_stack);
	 * bring-up is serialized by the boot core's actived wait, and each AP
	 * hands off to a per-core SVC stack kmalloc'd at runtime for the ACTUAL
	 * core count (kernel.c _core_svc_stacks) once the full kernel VM is
	 * active.  Keep the slot INSIDE the image: AP bootstrap tables only map
	 * early kernel memory; past _kernel_end lie vsyscall/page-table memory. */
	. = . + 0x4000;
	_ap_boot_stack = .;
	PROVIDE(_kernel_sp = .);

	. = ALIGN(page_align_size);
	PROVIDE(_kernel_end = .);
}
