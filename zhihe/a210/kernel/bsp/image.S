/* SPDX-License-Identifier: Apache-2.0 */

    .section .text.a210_image, "ax", @progbits
    .option push
    .option norvc
    .option norelax
    .globl a210_image_entry
    .globl a210_header_end
a210_image_entry:
    j a210_header_end
    .word 0
    .dword 0x200000
    .dword a210_image_size
    .dword 0
    .word 2
    .word 0
    .dword 0
    .dword 0x5643534952
    .word 0x05435352
    .word 0
a210_header_end:
    /* Boot one hart even if the firmware invokes the image on several. */
    csrw sie, zero
    lla t0, a210_boot_hart_claimed
    li t1, 1
    amoswap.w.aq t1, t1, (t0)
    beqz t1, __entry
1:
    wfi
    j 1b
    .option pop

    .section .data.a210_boot, "aw", @progbits
    .balign 4
a210_boot_hart_claimed:
    .word 0
