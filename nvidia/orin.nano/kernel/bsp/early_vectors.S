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
 * Tegra234 logical core id from MPIDR, resolved against the core table the
 * loader extracted from the firmware DTB (/cpus/cpu@*, boot core first).
 * The generic boot.S merge (Aff0 | Aff1) drops Aff2 (the cluster), so it
 * collides on both Orin layouts (Nano 4+2 across clusters 0/1, NX 4+4 across
 * clusters 1/2) and cannot be used.
 *
 * The table is read straight from the bootinfo page at its physical address:
 * at entry the MMU is off, so no mapping is needed and no data has to be
 * reachable through the high-half.  Returns the logical id in x0.  A core
 * that is not in the table parks here instead of entering the kernel with a
 * bogus id (boot.S would index the per-core stack array with it).  When the
 * hand-off carries no table (old loader, DTB parse failure) the caller is the
 * only core the kernel will start, so 0 is the safe answer; orin_cores_init()
 * in gic_v3.c takes the same fallback.  Clobbers x0-x5.
 */
    .section ".init"
    .align 3
    .global orin_resolve_core_id
    .type orin_resolve_core_id, %function
orin_resolve_core_id:
    mrs x1, mpidr_el1
    /* keep Aff0/Aff1/Aff2 (bits 23:0).  Aff2 is the cluster on Tegra234 and
     * MUST be kept: 0x10200 (cluster1) and 0x200 (cluster0) share bits 15:0. */
    and x1, x1, #0xffffff

    ldr x2, =0x80070000            /* ORIN_BOOTINFO_PHYS */
    ldr w3, [x2, #0]               /* ORIN_BOOTINFO_OFF_MAGIC */
    mov w4, #0x4f45
    movk w4, #0x4e52, lsl #16      /* ORIN_BOOTINFO_MAGIC 0x4e524f45 */
    cmp w3, w4
    b.ne 1f
    ldr w3, [x2, #4]               /* ORIN_BOOTINFO_OFF_VERSION */
    cmp w3, #2                     /* v1 has no core table */
    b.lt 1f
    ldr w4, [x2, #680]             /* ORIN_BOOTINFO_OFF_CORE_COUNT */
    cbz w4, 1f
    cmp w4, #8                     /* ORIN_MAX_CORES */
    b.ls 2f
    mov w4, #8
2:
    add x2, x2, #688               /* ORIN_BOOTINFO_OFF_CORE_MPIDR */
    mov x0, #0
3:
    ldr x5, [x2, x0, lsl #3]
    cmp x5, x1
    b.eq 9f
    add x0, x0, #1
    cmp x0, x4
    b.lt 3b
4:
    wfi
    b 4b
1:
    mov x0, #0
9:
    ret
    .size orin_resolve_core_id, . - orin_resolve_core_id
/*
 * Common aarch64 boot hooks (weak defaults live in arch boot.S/system.S).
 * Entry/EL2 hooks run in the physical .init alias with MMU off; the
 * post-boot arch_core_id hook lives in normal .text.
 */
    .section ".init"
    .align 3
    .global arch_boot_entry
    .type arch_boot_entry, %function
arch_boot_entry:
    b orin_resolve_core_id
    .size arch_boot_entry, . - arch_boot_entry

    .section ".init"
    .align 3
    .global arch_el2_boot_init
    .type arch_el2_boot_init, %function
arch_el2_boot_init:
    mov x0, #0xD
    msr S3_4_C12_C9_5, x0        /* ICC_SRE_EL2: SRE|DIB|DFB */
    isb
    mov x0, #0
    msr CNTVOFF_EL2, x0
    isb
    ret
    .size arch_el2_boot_init, . - arch_el2_boot_init

    .section ".text"
    .align 3
    .global arch_core_id
    .type arch_core_id, %function
arch_core_id:
    b orin_core_id
    .size arch_core_id, . - arch_core_id
