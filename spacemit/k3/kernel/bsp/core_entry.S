.section .text

.global _secondary_entry
_secondary_entry:
    csrw    sie, zero
    slli    t1, a0, 14
    lla     t0, k3_secondary_stacks
    add     sp, t0, t1
    li      t2, 16 * 1024
    add     sp, sp, t2
    lla     t0, k3_irq_stacks
    add     t0, t0, t1
    add     t0, t0, t2
    csrw    sscratch, t0
    call    k3_secondary_entry
1:
    wfi
    j       1b
