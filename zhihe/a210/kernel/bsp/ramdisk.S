/* SPDX-License-Identifier: Apache-2.0 */

    .section .a210_ramdisk, "a", @progbits
    .balign 4096
    .globl a210_ramdisk_start
    .globl a210_ramdisk_end
a210_ramdisk_start:
    .incbin A210_ROOTFS
a210_ramdisk_end:
