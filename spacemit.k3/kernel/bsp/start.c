#include <mm/mmudef.h>
#include <mm/mmu_arch.h>
#include <csr.h>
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
    while((*lsr & 0x20) == 0)
        ;
    *thr = (uint8_t)c;
}

void k3_early_puts(const char *s) {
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

uint8_t k3_secondary_stacks[K3_HART_MAX][K3_HART_STACK_SIZE]
        __attribute__((aligned(16)));
uint8_t k3_irq_stacks[K3_HART_MAX][K3_HART_STACK_SIZE]
        __attribute__((aligned(16)));

static __attribute__((__aligned__(PAGE_DIR_SIZE)))
volatile page_dir_entry_t startup_page[K3_HART_MAX][PAGE_DIR_NUM];

static void set_boot_pgt(uint32_t hart) {
    if(hart >= K3_HART_MAX)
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

    trap_init();
    set_boot_pgt(hart);
    load_boot_pgt((uint64_t)(uintptr_t)startup_page[hart], hart);
    _slave_kernel_entry_c(hart);
    while(1)
        wfi();
}
