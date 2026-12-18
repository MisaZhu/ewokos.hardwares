#include <csr.h>
#include <kernel/core.h>
#include <kernel/hw_info.h>
#include <kernel/smp/ipi.h>
#include <kernel/system.h>
#include <kprintf.h>
#include <mm/kalloc.h>
#include <mm/mmu.h>
#include <sbi.h>

#include "aia.h"
#include "k3_hart.h"
#include "fdt.h"

/* 真机调试:panic 后冷重启。默认的 SRST SHUTDOWN 会把 SoC 关断,
   复位脚再也拉不回来,每次异常都得手工断电。 */
unsigned long arch_panic_reset_type(void) {
    return SBI_SRST_RESET_TYPE_COLD_REBOOT;
}

extern void k3_uart_irq_enable(void);
extern void k3_uart_drain_rx(void);
extern void k3_uart_poll_rx(uint32_t ms);
extern void k3_early_puts(const char *s);
extern void k3_early_hex(uint64_t value);

extern void _secondary_entry(void);

extern uint8_t k3_irq_stacks[K3_HART_PHYS_MAX][K3_HART_STACK_SIZE];
#ifndef RISCV_FPU_RVV_CTX
extern uint8_t k3_a100_stacks[K3_A100_HARTS][K3_HART_STACK_SIZE];
#endif
extern volatile uint32_t k3_a100_ready_flags[K3_HART_MAX];
extern uint32_t k3_enabled_harts(void);

volatile uint32_t k3_core_ready_flags[K3_HART_MAX];
volatile uint32_t k3_ipi_counts[K3_HART_MAX];

uint32_t __core_id(void) {
    unsigned long sp;
    __asm__ volatile("mv %0, sp" : "=r"(sp));
    /* Scheduler cores run on the runtime per-core SVC stacks published by
       the boot core (core 0 keeps the static _svc_stack and falls through
       to 0); IRQ context runs on the static per-hart IRQ stacks. */
    for(uint32_t i = 1; i < CPU_MAX_CORES; i++) {
        unsigned long top = (unsigned long)_core_svc_stacks[i];
        if(top != 0 && sp >= top - CORE_SVC_STACK_SIZE && sp < top)
            return i;
    }
#ifndef RISCV_FPU_RVV_CTX
    /* A100 AI workers (hart 8-15) stay on their static per-slot stacks. */
    for(uint32_t i = 0; i < K3_A100_HARTS; i++) {
        unsigned long base = (unsigned long)k3_a100_stacks[i];
        if(sp >= base && sp < base + K3_HART_STACK_SIZE)
            return K3_X100_CORES + i;
    }
#endif
    for(uint32_t i = 1; i < K3_HART_PHYS_MAX; i++) {
        unsigned long base = (unsigned long)k3_irq_stacks[i];
        if(sp >= base && sp < base + K3_HART_STACK_SIZE)
            return i;
    }
    return 0;
}

/* SBI hart_start passes the logical core id as the entry argument, so it is
   authoritative here: the SP-based __core_id() still sees the shared boot
   stack at slave entry and would resolve every AP to core 0. */
uint32_t arch_slave_resolve_core(uint32_t boot_core_id, uint32_t detected_cid) {
    (void)detected_cid;
    return boot_core_id;
}

uint32_t core_hartid(uint32_t core) {
    return core;
}

uint32_t get_cpu_cores(void) {
    return _sys_info.cores;
}

void arch_proc_idle_init(proc_t* proc) {
    static const uint32_t idle_code[] = {0x0000006fU};
    ewokos_addr_t idle_va = SHM_BASE - PAGE_SIZE;
    char* page = kalloc_page();
    if(page == NULL)
        return;
    memcpy(page, idle_code, sizeof(idle_code));
    __asm__ volatile("fence.i" ::: "memory");
    if(map_page_ref(proc->space->vm, idle_va, V2P(page), AP_RW_R,
                    PTE_ATTR_WRBACK) != 0) {
        kfree_page(page);
        return;
    }
    proc->ctx.pc = idle_va;
    proc->ctx.lr = idle_va;
    flush_tlb();
}

void cpu_core_ready(uint32_t core_id) {
    k3_aia_core_init(core_id);
    csr_set(CSR_SIE, SIE_SSIE);
    k3_core_ready_flags[core_id] = 1;
    ipi_send(0);
}

void start_core(uint32_t core_id) {
    long err = sbi_hart_start(core_id, (unsigned long)&_secondary_entry, core_id);
    if(err != 0)
        printf("[K3] start core %u failed: %ld\n", core_id, err);
    else if(core_id > 1)
        ipi_send(core_id - 1);
}

void arch_smp_report(void) {
    uint32_t ready = 0, ipi = 0;
    for(uint32_t core = 1; core < _sys_info.cores && core < K3_HART_MAX; core++) {
        if(k3_core_ready_flags[core] != 0)
            ready++;
        if(k3_ipi_counts[core] != 0)
            ipi++;
    }
    /* 调试串口是 Pico 软 UART:输出量一大它的缓冲就会灌满,主循环卡住后
       主机→板子的输入也一起停,所以这里只打汇总。 */
    printf("[K3] smp: %u secondary cores ready, %u cores got IPI (ai_mask=0x%x)\n",
           ready, ipi, _sys_info.core_ai_mask);

    /* AIA MSI 地址与域使能是全部外设中断的公共前提,保留。
       UART0 RX 归用户态 k3_uartd 轮询:这里只做 UART 侧 IER.ERBFI + MCR.OUT2
       的硬件 setup(实测仅 UUE 时收到的字节不 latch 进 RBR),但不使能 AIA
       源 42——K3 APLIC level 源 MSI 在 claim 后不再重新触发,开中断反而只有
       首字节有效;不开源 42 即无中断风暴,k3_uartd 以 loop_step 轮询 LSR.DR。 */
    k3_uart_drain_rx();
    k3_aia_setup_msi_addr();
    k3_aia_enable_domain();
    k3_uart_irq_enable();

#ifndef RISCV_FPU_RVV_CTX
    /* A100 AI 域(hart 8-15):独立协处理 worker,不进通用调度。 */
    uint32_t harts = k3_enabled_harts();
    if(harts > K3_X100_CORES) {
        extern void k3_a100_mbox_nocache(void);
        k3_a100_mbox_nocache();
        uint32_t ready = 0;
        for(uint32_t hart = K3_X100_CORES; hart < harts; hart++) {
            long err = sbi_hart_start(hart, (unsigned long)&_secondary_entry,
                                      hart);
            if(err != 0) {
                printf("[K3] A100 hart %u start failed: %ld\n", hart, err);
                continue;
            }
            uint32_t wait = 0;
            while(k3_a100_ready_flags[hart] == 0 && wait < 100) {
                _delay_msec(10);
                wait++;
            }
            if(k3_a100_ready_flags[hart] != 0)
                ready++;
        }
        printf("[K3] A100: %u/%u AI cores ready\n",
               ready, harts - K3_X100_CORES);
    }
#endif
}
