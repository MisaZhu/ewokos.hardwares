/*
 * RISC-V Linux Image header (64 bytes) so U-Boot `booti` accepts the EwokOS
 * image on the real board.
 *
 * U-Boot relocates the image to gd->ram_base + text_offset and jumps to the
 * header itself, so code0 has to be a jump over the header. ram_base on K3 is
 * 0x102000000, so text_offset 0x2000000 lands the body on its link address
 * 0x104000000.
 */
	.section .image_header, "ax", @progbits
	.globl k3_image_header
k3_image_header:
	j	__entry			/* code0: jump over the 64-byte header */
	.word	0			/* code1 */
	.dword	0x2000000		/* text_offset */
	.dword	__image_size		/* image_size */
	.dword	0			/* flags: little endian */
	.word	0x00020000		/* header version 0.2 */
	.word	0			/* res1 */
	.dword	0			/* res2 */
	.dword	0x0000005643534952	/* magic "RISCV\0\0\0" */
	.word	0x05435352		/* magic2 "RSC\x05" */
	.word	0			/* res4 */
