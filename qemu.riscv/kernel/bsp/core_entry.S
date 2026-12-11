/*
 * Secondary hart entry for QEMU virt rv64 SMP.
 *
 * SBI HSM HART_START lands here in S-mode with satp = 0 (bare physical
 * addressing), a0 = hartid, a1 = the opaque logical core id passed by
 * start_core(). The kernel image is identity-mapped, so code and data are
 * reachable at their link addresses before and after the satp switch.
 */
.section .text
.global _secondary_entry
_secondary_entry:
    csrw sie, zero
    csrw sip, zero
    mv gp, zero
    mv tp, a1

    /* Match boot.S: FP off (trap illegal kernel FP use), SUM on. */
    li t0, 0x6000
    csrc sstatus, t0
    li t0, 0x40000
    csrs sstatus, t0

    /* sp = top of _core_boot_stacks[core] (16KB per hart) */
    la t0, _core_boot_stacks
    slli t1, a1, 14
    add t0, t0, t1
    li t1, 0x4000
    add sp, t0, t1

    /* sscratch = top of _core_irq_stacks[core]; interrupt.S swaps it in
       as the kernel stack on every trap. */
    la t0, _core_irq_stacks
    slli t1, a1, 14
    add t0, t0, t1
    li t1, 0x4000
    add t0, t0, t1
    csrw sscratch, t0

    /* Switch to the full kernel VM prepared by start_core(). */
    la t0, _smp_satp_val
    ld t0, 0(t0)
    csrw satp, t0
    sfence.vma

    mv a0, a1
    call _slave_kernel_entry_c

    /* _slave_kernel_entry_c halts in wfi; park here if it ever returns. */
1:  wfi
    j 1b