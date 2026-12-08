/*
 * Install the kernel's real exception vector table after the boot MMU is on.
 *
 * This must live in .init and use a literal pool (absolute 64-bit address),
 * NOT a C-level &symbol: the C compiler emits a GOT load for the address and
 * the GOT sits more than 4GB away from .init, outside ADRP's reach.
 */
    .section ".bootvec"
    .align 3
    .global orin_install_vectors
    .type orin_install_vectors, %function
orin_install_vectors:
    ldr x0, =interrupt_table_start
    msr vbar_el1, x0
    isb
    ret
    .size orin_install_vectors, . - orin_install_vectors

/*
 * Tegra234 logical core id from MPIDR.  The generic boot.S merge
 * (Aff0 | Aff1) drops Aff2 (the cluster), so Orin NX cluster2 cores
 * (Aff2=2) merge to the same ids as cluster1 cores.  Orin NX has no
 * cluster0: logical id = (Aff2 - 1) * 4 + Aff1 for clusters 1..2, Aff0 == 0.
 * The MPIDR fields are decoded with immediates (not loaded from the BSP
 * table) so boot.S can call this at entry with the MMU off, before the
 * high-half is mapped.  Returns the logical id 0..ORIN_CORES-1 in x0;
 * ORIN_CORES for an unknown MPIDR (treated as a secondary).  Clobbers
 * x0-x2 only.
 */
    .section ".init"
    .align 3
    .global orin_resolve_core_id
    .type orin_resolve_core_id, %function
orin_resolve_core_id:
    mrs x1, mpidr_el1
    /* keep Aff0/Aff1/Aff2 (bits 23:0).  Aff2 is the cluster on Tegra234 and
     * MUST be kept: 0x10200 (cluster1) and 0x20200 (cluster2) share bits 15:0. */
    and x1, x1, #0xffffff
    mov x0, #8
    and x2, x1, #0xff
    cbnz x2, 9f
    ubfx x2, x1, #16, #8
    sub x2, x2, #1
    cmp x2, #1
    b.hi 9f
    ubfx x0, x1, #8, #8
    cmp x0, #3
    b.hi 8f
    add x0, x0, x2, lsl #2
    b 9f
8:
    mov x0, #8
    b 9f
9:
    ret
    .size orin_resolve_core_id, . - orin_resolve_core_id