/* SPDX-License-Identifier: Apache-2.0 */

    .section .text.boot, "ax", @progbits
    .option push
    .option norvc
    .option norelax
    .globl _start
    .globl _boot_entry
_start:
    /* RISC-V Image header used by U-Boot booti. */
    j _boot_entry
    .word 0
    .dword 0x200000
    .dword _image_size
    .dword 0
    .word 2
    .word 0
    .dword 0
    .dword 0x5643534952
    .word 0x05435352
    .word 0
_boot_entry:
    csrw sie, zero
    lla sp, _stack_top
    lla t0, probe_trap
    csrw stvec, t0
    /* Preserve a0 (hart ID) and a1 (device tree) from the firmware. */
    call a210_boot_probe
halt:
    wfi
    j halt

    .balign 4
probe_trap:
    lla sp, _stack_top
    csrr a0, scause
    csrr a1, stval
    call a210_probe_trap
    j halt
    .option pop

    /* Keep the reserved stack inside the image when U-Boot relocates it. */
    .section .data.stack, "aw", @progbits
    .balign 16
    .space 4096
    .globl _stack_top
_stack_top:
