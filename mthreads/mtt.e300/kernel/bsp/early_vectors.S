/*
 * EwokOS MTT E300 early vector hooks, kept in .init so they execute through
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
 * M1000 clusters: Aff0=0, Aff1=core 0..3, Aff2=cluster 0..2
 * (DT regs 0x000,0x100,0x200,0x300,0x10000,...,0x20000,...).
 * The generic Aff0|Aff1 merge drops Aff2 and collides across clusters, so
 * the logical id is (Aff2 << 2) | Aff1.  Cores outside MTT_E300_CORES park
 * here instead of entering the kernel with a bogus id.
 *
 * U-Boot `booti` passes x0 = physical DTB address on the boot core; PSCI
 * CPU_ON enters secondary cores with x0 = context id (0).  Save the boot arg
 * only on core 0 so APs cannot overwrite the DTB pointer.  Clobbers x0-x3, x9.
 */
    .section ".init"
    .align 3
    .global arch_boot_entry
    .type arch_boot_entry, %function
arch_boot_entry:
    mov x9, x0
    mrs x1, mpidr_el1
    ubfx x2, x1, #8, #8          /* Aff1 */
    ubfx x3, x1, #16, #8         /* Aff2 */
    lsl x3, x3, #2
    orr x0, x2, x3
    cmp x0, #12                  /* MTT_E300_CORES */
    b.hs 1f
    cbnz x0, 2f
    adrp x1, mtt_e300_boot_x0
    add x1, x1, :lo12:mtt_e300_boot_x0
    str x9, [x1]
2:
    ret
1:
    wfi
    b 1b
    .size arch_boot_entry, . - arch_boot_entry

/*
 * EL2-before-EL1 hook: enable GICv3 system-register access at EL2 and zero
 * the virtual-counter offset (U-Boot may leave CNTVOFF_EL2 non-zero, which
 * would desynchronise CNTVCT from the physical counter).
 */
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

/*
 * Normal-text logical core id for __core_id (kernel/platform/aarch64
 * system.S tail-branches to arch_core_id once the kernel VM is live).
 */
    .section ".text"
    .align 3
    .global arch_core_id
    .type arch_core_id, %function
arch_core_id:
    mrs x1, mpidr_el1
    ubfx x2, x1, #8, #8
    ubfx x3, x1, #16, #8
    lsl x3, x3, #2
    orr x0, x2, x3
    ret
    .size arch_core_id, . - arch_core_id
