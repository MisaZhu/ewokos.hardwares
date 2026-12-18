#include <mm/mmudef.h>
#include <mm/mmu_arch.h>
#include <csr.h>
#include <sbi.h>
#include <kernel/system.h>
#include <kstring.h>

#include "fdt.h"
#include "k3_hart.h"

__attribute__((section(".init"))) uint64_t k3_boot_hartid = 0;
__attribute__((section(".init"))) uint64_t k3_boot_fdt_paddr = 0;
__attribute__((section(".init"))) uint8_t k3_fdt_copy[K3_FDT_MAX_SIZE];
__attribute__((section(".init"))) int k3_fdt_ready = 0;

#define K3_EARLY_UART 0xd4017000ULL
#define K3_EARLY_UART_LSR (K3_EARLY_UART + (5 << 2))
#define K3_EARLY_UART_THR (K3_EARLY_UART + (0 << 2))

static void early_putc(char c) {
    volatile uint32_t *lsr = (volatile uint32_t *)(uintptr_t)K3_EARLY_UART_LSR;
    volatile uint32_t *thr = (volatile uint32_t *)(uintptr_t)K3_EARLY_UART_THR;
    uint32_t guard = 0;
    while((*lsr & 0x20) == 0) {
        /* UART 不再报 THRE 时不要静默死循环:冷重启,便于串口侧观察 */
        if(++guard >= 0x200000U) {
            sbi_srst_reset(SBI_SRST_RESET_TYPE_COLD_REBOOT,
                           SBI_SRST_RESET_REASON_SYS_FAILURE);
            while(1)
                ;
        }
    }
    *thr = (uint8_t)c;
    /* 与 uart_write 一致:给 Pico 软 UART 留 100us 间隔 */
    uint64_t t0 = csr_read(CSR_TIME);
    while(csr_read(CSR_TIME) - t0 < 2400ULL)
        ;
}

void k3_early_puts(const char *s) {
    static int flow_disabled = 0;
    if(!flow_disabled) {
        /* U-Boot 可能开了自动流控(AFE, MCR bit5);Pico 侧没有接 CTS,
           FIFO 一满就再也发不出去,表现为串口输出停在半行。 */
        volatile uint32_t *mcr =
            (volatile uint32_t *)(uintptr_t)(K3_EARLY_UART + (4 << 2));
        *mcr = *mcr & ~0x20U;
        flow_disabled = 1;
    }
    while(*s != 0)
        early_putc(*s++);
}

void k3_early_hex(uint64_t value) {
    static const char digits[] = "0123456789abcdef";
    char buf[17];
    for(int i = 15; i >= 0; i--) {
        buf[i] = digits[value & 0xf];
        value >>= 4;
    }
    buf[16] = 0;
    k3_early_puts(buf);
}

/* Per-hart IRQ stacks: trap entry swaps sp/sscratch before any C runs, so
   these must exist before the allocator is up. Sized by the PHYSICAL hart
   ceiling, not the K3_HART_MAX capacity ceiling. Scheduler SVC stacks are
   kmalloc'd at boot from the actual core count (see kernel.c). */
uint8_t k3_irq_stacks[K3_HART_PHYS_MAX][K3_HART_STACK_SIZE]
        __attribute__((aligned(16)));

#ifndef RISCV_FPU_RVV_CTX
/* A100 AI harts (8-15) run concurrent mailbox workers outside the general
   scheduler and never reach arch_ap_stack_handoff: static per-slot stacks. */
uint8_t k3_a100_stacks[K3_A100_HARTS][K3_HART_STACK_SIZE]
        __attribute__((aligned(16)));
#endif

static __attribute__((__aligned__(PAGE_DIR_SIZE)))
volatile page_dir_entry_t startup_page[K3_HART_PHYS_MAX][PAGE_DIR_NUM];

static void set_boot_pgt(uint32_t hart) {
    if(hart >= K3_HART_PHYS_MAX)
        hart = 0;
    for(uint32_t i = 0; i < PAGE_DIR_NUM; i++) {
        startup_page[hart][i].valid = 1;
        startup_page[hart][i].permission = 7;
        startup_page[hart][i].global = 1;
        startup_page[hart][i].access = 1;
        startup_page[hart][i].dirty = 1;
        startup_page[hart][i].ppn = ((uint64_t)i * 0x40000000ULL) >> 12;
    }
}

static uint32_t early_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}

static void copy_fdt(void) {
    if(k3_boot_fdt_paddr == 0)
        return;
    const uint8_t *fdt = (const uint8_t *)(uintptr_t)k3_boot_fdt_paddr;
    uint32_t total = early_be32(fdt + 4);
    if(early_be32(fdt) != 0xd00dfeedU || total < 40 || total > K3_FDT_MAX_SIZE)
        return;
    memcpy(k3_fdt_copy, fdt, total);
    k3_fdt_ready = 1;
}

static void load_boot_pgt(uint64_t page_tbl, uint32_t hart) {
    uint64_t satp = (page_tbl >> 12) | (8ULL << 60) |
                    ((uint64_t)(hart & 0xfU) << 44);
    csr_write(CSR_SATP, satp);
    asm volatile("sfence.vma");
}

static void trap_init(void) {
    csr_write(CSR_STVEC, (ewokos_addr_t)&interrupt_table_start);
}

void _boot_start(unsigned long hartid, unsigned long fdt_paddr) {
    k3_boot_hartid = hartid;
    k3_boot_fdt_paddr = fdt_paddr;
    /* The shared boot.S points sscratch at the generic _irq_stack; K3 traps
       run on the per-hart array instead. */
    csr_write(CSR_SSCRATCH,
              (unsigned long)k3_irq_stacks[0] + K3_HART_STACK_SIZE);
    k3_early_puts("[K3] early entry\n");

    /* 按 dtb 打开 UART0 的三路时钟(Linux drivers/clk/spacemit/ccu-k3.c):
       APBC_UART0_CLK_RST = 0xd4015000, bit0=uart0_bus_clk, bit1=uart0_clk(写 1 使能)
       MPMU_ACGR          = 0xd4051024, bit1=slow_uart(写 1 使能)
       必须在 MMU 打开之前做:内核只映射了 UART 那一页,访问 APBC/MPMU 会 data abort。 */
    {
        volatile uint32_t *apbc = (volatile uint32_t *)(uintptr_t)0xd4015000ULL;
        volatile uint32_t *mpmu = (volatile uint32_t *)(uintptr_t)0xd4051024ULL;
        *apbc = *apbc | 0x3U;   /* 不动 bit2(复位)与 bits[6:4](mux) */
        *mpmu = *mpmu | 0x2U;
    }
    copy_fdt();
    k3_early_puts(k3_fdt_ready ? "[K3] fdt copied\n" : "[K3] fdt missing\n");
    trap_init();
    set_boot_pgt((uint32_t)k3_boot_hartid);
    load_boot_pgt((uint64_t)(uintptr_t)startup_page[k3_boot_hartid],
                  (uint32_t)k3_boot_hartid);
    k3_early_puts("[K3] mmu on\n");
}

void k3_secondary_entry(uint32_t hart) {
    extern void _slave_kernel_entry_c(uint32_t boot_core_id);
    extern void k3_a100_entry(uint32_t hart);

    trap_init();
    set_boot_pgt(hart);
    load_boot_pgt((uint64_t)(uintptr_t)startup_page[hart], hart);
#ifndef RISCV_FPU_RVV_CTX
    /* hart 8-15 是 A100 AI 域:不进通用调度,直接跑协处理 worker。 */
    if(hart >= K3_X100_CORES) {
        k3_a100_entry(hart);
        while(1)
            wfi();
    }
#endif
    _slave_kernel_entry_c(hart);
    while(1)
        wfi();
}
