#include <mm/mmu.h>
#include <mm/boot_pgt.h>
#include <stdint.h>
#include "hw_arch.h"

/*
 * MTT E300 early boot stage: build static page tables that map
 *   - the physical load window identity (the pre-MMU .init code runs there
 *     and keeps executing with the MMU on; also covers dtbaddr/initrdaddr),
 *   - the high-half kernel alias (KERNEL_BASE + (phys - RAM_BASE)),
 *   - the low 64MB MMIO window (UART7, GICv3, CRG, PWM, ...).
 *
 * The full kernel VM is built later by init_kernel_vm().
 */

/* Hidden visibility keeps -fPIC code accessing this as a PC-relative symbol
 * instead of through the high-half GOT (unreachable before the boot MMU). */
__attribute__((section(".init"), visibility("hidden"))) uint64_t mtt_e300_boot_x0 = 0;
__attribute__((section(".init"), visibility("hidden"))) static int mtt_e300_fdt_ready = 0;

/* Physical early console: U-Boot already configured uart7 (ns16550, 115200).
 * Writing it before the MMU is on gives a visible marker if the boot page
 * tables fail. */
#define EARLY_UART7_PHYS MTT_E300_UART7_PHYS
static void early_putc(char c) {
    volatile uint32_t* lsr = (volatile uint32_t*)(uintptr_t)(EARLY_UART7_PHYS + 0x14);
    volatile uint32_t* thr = (volatile uint32_t*)(uintptr_t)(EARLY_UART7_PHYS + 0x00);
    for (volatile uint32_t i = 0; i < 200000; i++) {
        if (*lsr & 0x20)
            break;
    }
    *thr = (uint32_t)(uint8_t)c;
}

static void early_puts(const char* s) {
    while (*s) {
        if (*s == '\n')
            early_putc('\r');
        early_putc(*s++);
    }
}

static void early_hex(uint64_t v) {
    static const char h[] = "0123456789abcdef";
    early_puts("0x");
    for (int i = 60; i >= 0; i -= 4)
        early_putc(h[(v >> i) & 0xF]);
}

/* Same marker channel once the boot MMU is on: the low physical UART
 * address is no longer mapped, only MMIO_BASE + UART7 offset. */
static void early_putc_va(char c) {
    volatile uint32_t* lsr = (volatile uint32_t*)(uintptr_t)
            (MMIO_BASE + MTT_E300_UART7_OFF + 0x14);
    volatile uint32_t* thr = (volatile uint32_t*)(uintptr_t)
            (MMIO_BASE + MTT_E300_UART7_OFF + 0x00);
    for (volatile uint32_t i = 0; i < 200000; i++) {
        if (*lsr & 0x20)
            break;
    }
    *thr = (uint32_t)(uint8_t)c;
}

static void early_puts_va(const char* s) {
    while (*s) {
        if (*s == '\n')
            early_putc_va('\r');
        early_putc_va(*s++);
    }
}

static uint32_t early_be32(const volatile uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}

static void copy_fdt_from(uint64_t paddr) {
    if (paddr == 0)
        return;
    const volatile uint8_t* fdt = (const volatile uint8_t*)(uintptr_t)paddr;
    if (early_be32(fdt) != 0xd00dfeedU)
        return;
    uint32_t total = early_be32(fdt + 4);
    if (total < 40 || total > MTT_E300_FDT_MAX_SIZE)
        return;
    volatile uint8_t* dst = (volatile uint8_t*)(uintptr_t)MTT_E300_FDT_STAGE_PHYS;
    for (uint32_t i = 0; i < total; i++)
        dst[i] = fdt[i];
    mtt_e300_fdt_ready = 1;
}

static void copy_fdt(void) {
    /* Clear the stage magic so a failed copy leaves an obviously invalid
     * FDT for the high-half parser. */
    *(volatile uint32_t*)(uintptr_t)MTT_E300_FDT_STAGE_PHYS = 0;
    /* U-Boot `booti` passes the (possibly relocated) DTB physical address
     * in x0, saved by boot.S.  Fall back to the configured dtbaddr. */
    copy_fdt_from(mtt_e300_boot_x0);
    if (!mtt_e300_fdt_ready)
        copy_fdt_from(MTT_E300_DTB_PHYS);
}

#define NUM_PAGE_DIRS PAGE_DIR_NUM

static __attribute__((__aligned__(PAGE_DIR_SIZE)))
page_dir_entry_t startup_page_dir[NUM_PAGE_DIRS] = { 0 };

#if defined(PAGE_SIZE_16K)
#define BOOT_PAGE_TABLE_COUNT 32
static __attribute__((__aligned__(PAGE_DIR_SIZE)))
page_table_entry_t startup_page_tables[BOOT_PAGE_TABLE_COUNT][PAGE_DIR_NUM] = { 0 };
static boot_pgt_ctx_t boot_pgt = {
    .page_dir = startup_page_dir,
    .page_table_count = BOOT_PAGE_TABLE_COUNT,
    .page_tables = startup_page_tables,
};
#elif defined(PAGE_SIZE_64K)
#define BOOT_PAGE_TABLE_COUNT 16
static __attribute__((__aligned__(PAGE_DIR_SIZE)))
page_table_entry_t startup_page_tables[BOOT_PAGE_TABLE_COUNT][PAGE_DIR_NUM] = { 0 };
static boot_pgt_ctx_t boot_pgt = {
    .page_dir = startup_page_dir,
    .page_table_count = BOOT_PAGE_TABLE_COUNT,
    .page_tables = startup_page_tables,
};
#else
#define BOOT_PAGE_TABLE_COUNT 32
static __attribute__((__aligned__(PAGE_DIR_SIZE)))
page_table_entry_t startup_page_table[BOOT_PAGE_TABLE_COUNT * PAGE_DIR_NUM] = { 0 };
static boot_pgt_ctx_t boot_pgt = {
    .page_dir = startup_page_dir,
    .page_table_count = BOOT_PAGE_TABLE_COUNT,
    .page_tables = startup_page_table,
};
#endif

static void boot_pgt_init(void) {
    boot_pgt_ctx_init(&boot_pgt);
}

static void set_boot_pgt(uint64_t virt, uint64_t phy, uint32_t len, int is_dev) {
    boot_pgt_map_range(&boot_pgt, virt, phy, len, is_dev);
}

extern void load_boot_pgt(uint64_t page_table);

void _boot_start(void) {
    copy_fdt();
    early_puts("[E300] x0=");
    early_hex(mtt_e300_boot_x0);
    early_puts(mtt_e300_fdt_ready ? " fdt ok\n" : " fdt missing\n");

    boot_pgt_init();

    /* identity window around the kernel: holds .init, DTB and initrd */
    set_boot_pgt(MTT_E300_EARLY_WIN_BASE, MTT_E300_EARLY_WIN_BASE,
            (uint32_t)MTT_E300_EARLY_WIN_SIZE, 0);

    /* high-half alias for the same window (V2P/P2V convention) */
    set_boot_pgt(KERNEL_BASE + MTT_E300_EARLY_WIN_VOFF, MTT_E300_EARLY_WIN_BASE,
            (uint32_t)MTT_E300_EARLY_WIN_SIZE, 0);

    /* low MMIO window: UART7, GICv3, CRG, PWM, ... */
    set_boot_pgt(MMIO_BASE, MTT_E300_MMIO_PHYS, (uint32_t)MTT_E300_MMIO_SIZE, 1);

    load_boot_pgt((uint64_t)startup_page_dir);
    mtt_e300_install_vectors();
    early_puts_va("[E300] mmu on\n");
}

/* PSCI secondaries reuse the immutable bootstrap table; rebuilding it would
 * race with another core executing through the same mappings. */
void _boot_start_secondary(void) {
    load_boot_pgt((uint64_t)startup_page_dir);
    mtt_e300_install_vectors();
}
