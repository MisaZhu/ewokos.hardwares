/*
 * EwokOS MTT E300 early vector helpers, kept in .init so they execute through
 * the physical load address before the kernel VM is installed.
 */

/* Install the kernel's real exception vector table after the boot MMU is on.
 * Uses an absolute literal pool: a C-level &symbol would emit a GOT load and
 * the GOT sits more than 4GB away from .init, outside ADRP's reach. */
    .section ".bootvec"
    .align 3
    .global mtt_e300_install_vectors
    .type mtt_e300_install_vectors, %function
mtt_e300_install_vectors:
    ldr x0, =interrupt_table_start
    msr vbar_el1, x0
    isb
    ret
    .size mtt_e300_install_vectors, . - mtt_e300_install_vectors

/*
 * Logical core id from MPIDR at entry (MMU off, physical .init alias).
 *
 * M1000 clusters: Aff0=0, Aff1=core 0..3, Aff2=cluster 0..1
 * (DT regs 0x000,0x100,0x200,0x300,0x10000,0x10100,0x10200,0x10300).
 * The generic Aff0|Aff1 merge drops Aff2 and collides across clusters, so
 * the logical id is (Aff2 << 2) | Aff1.  Cores outside MTT_E300_CORES park
 * here instead of entering the kernel with a bogus id.  Clobbers xd? only
 * x0-x4 are touched and x20 carries the result in boot.S.
 */
    .section ".init"
    .align 3
    .global mtt_e300_resolve_core_id
    .type mtt_e300_resolve_core_id, %function
mtt_e300_resolve_core_id:
    mrs x1, mpidr_el1
    ubfx x2, x1, #8, #8          /* Aff1 */
    ubfx x3, x1, #16, #8         /* Aff2 */
    lsl x3, x3, #2
    orr x0, x2, x3
    cmp x0, #12                  /* MTT_E300_CORES */
    b.hs 1f
    ret
1:
    wfi
    b 1b
    .size mtt_e300_resolve_core_id, . - mtt_e300_resolve_core_id

/*
 * Normal-text logical core id for __core_id (kernel/platform/aarch64
 * system.S branches here under MTT_E300_BOARD once the kernel VM is live).
 */
    .section ".text"
    .align 3
    .global mtt_e300_core_id
    .type mtt_e300_core_id, %function
mtt_e300_core_id:
    mrs x1, mpidr_el1
    ubfx x2, x1, #8, #8
    ubfx x3, x1, #16, #8
    lsl x3, x3, #2
    orr x0, x2, x3
    ret
    .size mtt_e300_core_id, . - mtt_e300_core_id
