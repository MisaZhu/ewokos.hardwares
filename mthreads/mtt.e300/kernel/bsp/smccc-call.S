/*
 * SMCCC SMC call wrapper for AArch64 (PSCI CPU_ON on the M1000).
 *
 * arm_smccc_smc(w0..w7, struct arm_smccc_res *res)
 *
 * Makes an SMC #0 call with parameters in x0-x7.  The 9th argument (res) is
 * passed on the stack at [sp, #0] per AAPCS64; read it after the SMC returns.
 */
    .global arm_smccc_smc
    .type   arm_smccc_smc, %function

arm_smccc_smc:
    smc     #0
    ldr     x9, [sp]
    stp     x0, x1, [x9]
    stp     x2, x3, [x9, #16]
    ret
    .size arm_smccc_smc, . - arm_smccc_smc
