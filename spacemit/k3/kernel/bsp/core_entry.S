.section .text

.global _secondary_entry
_secondary_entry:
    csrw    sie, zero
    /* Scheduler secondaries enter on the shared static boot stack: bring-up
       is serialized by the boot core's actived wait, and the handoff in
       _slave_kernel_entry_c switches to the kmalloc'd per-core SVC stack
       once the full kernel VM is active. */
    lla     sp, _ap_boot_stack
    slli    t1, a0, 14
    lla     t0, k3_irq_stacks
    add     t0, t0, t1
    li      t2, 16 * 1024
    add     t0, t0, t2
    csrw    sscratch, t0
#ifndef RISCV_FPU_RVV_CTX
    /* A100 AI harts (8-15, K3_X100_CORES) never enter the scheduler: they
       run concurrent mailbox workers, so give them a static per-slot stack
       (indexed by hart - 8) instead of the shared boot stack. */
    li      t0, 8
    blt     a0, t0, 1f
    sub     t1, a0, t0
    slli    t1, t1, 14
    lla     t0, k3_a100_stacks
    add     sp, t0, t1
    li      t2, 16 * 1024
    add     sp, sp, t2
1:
#endif
    call    k3_secondary_entry
2:
    wfi
    j       2b
