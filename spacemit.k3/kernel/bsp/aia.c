#include <csr.h>
#include <sbi.h>
#include <kprintf.h>
#include <kstring.h>
#include <mm/mmu.h>
#include <stdbool.h>

#include "aia.h"
#include "fdt.h"

extern void k3_uart_irq_enable(void);

#define CSR_SISELECT 0x150
#define CSR_SIREG 0x151
#define CSR_STOPEI 0x15c

#define IMSIC_EIDELIVERY 0x70
#define IMSIC_EITHRESHOLD 0x72
#define IMSIC_EIE0 0xc0
/* EIEx/EIPx 数组每个寄存器占 2 个 SISELECT 槽位(与 Linux 的
   BITS_PER_LONG / IMSIC_EIPx_BITS 一致),步进 1 会选到无效 selector,
   访问 SIREG 直接非法指令。 */
#define IMSIC_EIE_STRIDE 2
#define IMSIC_TOPEI_ID_SHIFT 16

#define APLIC_DOMAINCFG 0x0000
#define APLIC_DOMAINCFG_IE (1U << 8)
/* 真机 APLIC 带 msi-parent(MSI 投递),不置 DM 就没有中断送到 IMSIC */
#define APLIC_DOMAINCFG_DM (1U << 2)
#define APLIC_CLRIE_BASE 0x1f00
#define APLIC_SMSICFGADDR  0x1bc8
#define APLIC_SMSICFGADDRH 0x1bcc
#define APLIC_SOURCECFG 0x0004
#define APLIC_SOURCECFG_LEVEL_HIGH 6
#define APLIC_SETIENUM 0x1edc
#define APLIC_CLRIENUM 0x1fdc
#define APLIC_TARGET 0x3004
#define APLIC_TARGET_HART_SHIFT 18

static uint32_t g_enabled[(K3_AIA_MAX_SOURCE + 31) / 32];

extern void k3_early_puts(const char *s);
extern void k3_early_hex(uint64_t value);

/* Delivery must not start with leftovers from firmware: any IMSIC EIE bit
   left enabled by OpenSBI/U-Boot would fire an SEI the moment EIDELIVERY is
   set, before the kernel has an interrupt path. */
static void imsic_mask_all(void) {
    for(uint32_t index = 0; index < (K3_AIA_MAX_SOURCE + 63) / 64; index++) {
        csr_write(CSR_SISELECT, IMSIC_EIE0 + index * IMSIC_EIE_STRIDE);
        csr_write(CSR_SIREG, 0);
    }
}

static inline void aplic_write(uint32_t offset, uint32_t value) {
    put32(k3_aplic_base + offset, value);
}

static inline void imsic_write(uint32_t selector, uint64_t value) {
    csr_write(CSR_SISELECT, selector);
    csr_write(CSR_SIREG, value);
}

static void imsic_enable(uint32_t source, bool enable) {
    uint32_t index = source / 64;
    uint32_t bit = source % 64;
    uint64_t mask = 1ULL << bit;
    uint64_t value;

    csr_write(CSR_SISELECT, IMSIC_EIE0 + index * IMSIC_EIE_STRIDE);
    value = csr_read(CSR_SIREG);
    value = enable ? (value | mask) : (value & ~mask);
    csr_write(CSR_SIREG, value);
}

static bool external_enabled(void) {
    for(uint32_t i = 0; i < sizeof(g_enabled) / sizeof(g_enabled[0]); i++) {
        if(g_enabled[i] != 0)
            return true;
    }
    return false;
}

void k3_aia_core_init(uint32_t hart) {
    (void)hart;
    imsic_write(IMSIC_EITHRESHOLD, 0);
    imsic_write(IMSIC_EIDELIVERY, 1);
}

int32_t k3_aia_init(void) {
    if(k3_aplic_base == 0 || k3_imsic_base == 0)
        return -1;

    memset(g_enabled, 0, sizeof(g_enabled));
    imsic_mask_all();
    /* EIDELIVERY/EITHRESHOLD 也留到末尾:早期只做"屏蔽 + 清使能"这类纯关断操作 */
    for(uint32_t i = 0; i < K3_AIA_MAX_SOURCE; i += 32)
        put32(k3_aplic_base + APLIC_CLRIE_BASE + (i / 32) * 4, 0xffffffffU);
    /* 早期不开域:固件留下的 DOMAINCFG 已经是 DM=1/IE=0,保持不动。
       开域 + 开中断源统一放到内核初始化末尾(见 core.c 的 arch_smp_report)。 */
    /* 注意:这里只做域级初始化,不使能任何中断源,也不开 sie.SEIE。
       真机实测:在 irq_init 阶段使能中断源会让早期中断路径(此时还没有进程)
       收到外部中断后挂死;中断源留到内核初始化末尾再开(见 core.c 的 arch_smp_report)。 */
    csr_clear(CSR_SIE, SIE_SEIE | SIE_SSIE);
    printf("[K3] AIA ready aplic=0x%llx imsic=0x%llx\n",
           (unsigned long long)k3_aplic_base,
           (unsigned long long)k3_imsic_base);
    return 0;
}

/* 只配置中断源(sourcecfg/target/IMSIC EIE),不写 APLIC SETIENUM、不开 sie.SEIE。
   用于定位"开使能后内核停住"卡在哪一步。 */
int32_t k3_aia_configure_source(uint32_t source, uint32_t hart) {
    if(source == 0 || source >= K3_AIA_MAX_SOURCE ||
       k3_aplic_base == 0 || k3_imsic_base == 0)
        return -1;

    aplic_write(APLIC_SOURCECFG + (source - 1) * 4,
                APLIC_SOURCECFG_LEVEL_HIGH);
    aplic_write(APLIC_TARGET + (source - 1) * 4,
                ((hart & 0x3fffU) << APLIC_TARGET_HART_SHIFT) | source);
    imsic_enable(source, true);
    g_enabled[source / 32] |= 1U << (source % 32);

    return 0;
}

int32_t k3_aia_enable(uint32_t source, uint32_t hart) {
    if(k3_aia_configure_source(source, hart) != 0)
        return -1;
    aplic_write(APLIC_SETIENUM, source);
    csr_set(CSR_SIE, SIE_SEIE);
    return 0;
}


void k3_aia_disable(uint32_t source) {
    if(source == 0 || source >= K3_AIA_MAX_SOURCE)
        return;

    aplic_write(APLIC_CLRIENUM, source);
    imsic_enable(source, false);
    g_enabled[source / 32] &= ~(1U << (source % 32));
    if(!external_enabled())
        csr_clear(CSR_SIE, SIE_SEIE);
}

uint32_t k3_aia_claim(void) {
    uint64_t top = csr_swap(CSR_STOPEI, 0);
    uint32_t source = (uint32_t)(top >> IMSIC_TOPEI_ID_SHIFT) & 0x7ffU;
    if(source == 0 || source >= K3_AIA_MAX_SOURCE)
        return 0;
    return source;
}


void k3_aia_enable_domain(void) {
    k3_aia_core_init((uint32_t)k3_boot_hartid);
    aplic_write(APLIC_DOMAINCFG, APLIC_DOMAINCFG_IE | APLIC_DOMAINCFG_DM);
}

#define APLIC_MMSICFGADDR  0x1bc0
#define APLIC_MMSICFGADDRH 0x1bc4
#define APLIC_SMSICFGADDR  0x1bc8
#define APLIC_SMSICFGADDRH 0x1bcc


/* APLIC 的 MSI 目标地址与布局字段(按 Linux drivers/irqchip/irq-riscv-aplic-msi.c):
   lhxs = guest_index_bits, lhxw = hart_index_bits,
   hhxw = group_index_bits, hhxs = group_index_shift。
   K3 dtb: riscv,hart-index-bits=4, riscv,num-guest-ids=63(6 位),无 group。 */
void k3_aia_setup_msi_addr(void) {
    uint64_t base_ppn = k3_imsic_base >> 12;
    uint32_t lhxw = 4, lhxs = 6, hhxw = 0, hhxs = 0;
    uint32_t valh = (lhxw & 0xfU) << 12 | (hhxw & 0x7U) << 16 |
                    (lhxs & 0x7U) << 20 | (hhxs & 0x1fU) << 24;
    put32(k3_aplic_base + APLIC_SMSICFGADDR, (uint32_t)(base_ppn & 0xffffffffULL));
    put32(k3_aplic_base + APLIC_SMSICFGADDRH, valh);
    k3_early_puts("[K3] msiaddr set lo=");
    k3_early_hex((uint64_t)(uint32_t)(base_ppn & 0xffffffffULL));
    k3_early_puts(" hi=");
    k3_early_hex((uint64_t)valh);
    k3_early_puts("\n");
}
