/*
 * Arm64 Linux Image header (64 bytes) so U-Boot 2025.04 `booti` accepts the
 * EwokOS image on the MTT E300.
 *
 * flags BIT(3) tells U-Boot the image may live anywhere in physical memory
 * (it keeps the loaded address instead of moving the image to DRAM base), and
 * text_offset is 0, so `booti ${kerneladdr}` runs the kernel where TFTP put
 * it (0x810200000, matching config.mk LOAD_ADDRESS).  The page-size field is
 * 16KB to match the kernel granule.
 */
	.section ".init.image_header", "ax", %progbits
	.align 3
	.globl mtt_e300_image_header
mtt_e300_image_header:
	b	__entry			/* code0: jump over the 64-byte header */
	.word	0			/* code1 */
	.dword	0			/* text_offset */
	.dword	__image_size		/* image_size */
	.dword	0xC			/* flags: LE, 16KB pages, anywhere (BIT3) */
	.dword	0			/* res2 */
	.dword	0			/* res3 */
	.dword	0			/* res4 */
	.word	0x644d5241		/* magic "ARM\x64" */
	.word	0			/* res5 */
