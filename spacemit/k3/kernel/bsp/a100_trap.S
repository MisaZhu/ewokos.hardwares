.section .text

/* A100 AI 域专用 trap 入口:不保存通用上下文( worker 无进程调度),
   只把 cause/epc/tval 交给 C 报告函数。sscratch 存 hartid(entry 设置),
   作为第 4 参定位本核 mailbox 槽。 */
.global k3_a100_trap_vector
k3_a100_trap_vector:
    csrr    a0, scause
    csrr    a1, sepc
    csrr    a2, stval
    csrr    a3, sscratch
    call    k3_a100_trap
1:
    wfi
    j       1b