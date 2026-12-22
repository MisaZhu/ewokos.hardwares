/*
 * Install the kernel's real exception vector table after the boot MMU is on.
 *
 * This must live in .init and use a literal pool (absolute 64-bit address),
 * NOT a C-level &symbol: the C compiler emits a GOT load for the address and
 * the GOT sits more than 4GB away from .init, outside ADRP's reach.
 */
    .section ".bootvec"
    .align 3
    .global qcom8gen3_install_vectors
    .type qcom8gen3_install_vectors, %function
qcom8gen3_install_vectors:
    ldr x0, =interrupt_table_start
    msr vbar_el1, x0
    isb
    ret
    .size qcom8gen3_install_vectors, . - qcom8gen3_install_vectors

/*
 * Primary-core pre-MMU hook (called by the common boot.S after its EL1 stack
 * is set): re-enable the QUP2/GENI UART and stop the watchdog before any
 * high-half C code runs.  Runs once on the boot core only.
 */
    .section ".init"
    .align 3
    .global arch_boot_primary_pre_mmu
    .type arch_boot_primary_pre_mmu, %function
arch_boot_primary_pre_mmu:
    sub sp, sp, #16
    str x30, [sp]
    bl qcom8gen3_early_watchdog_disable
    bl qcom8gen3_early_uart_init
    ldr x30, [sp]
    add sp, sp, #16
    ret
    .size arch_boot_primary_pre_mmu, . - arch_boot_primary_pre_mmu
