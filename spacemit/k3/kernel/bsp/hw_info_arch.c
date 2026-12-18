#include <kernel/hw_info.h>
#include <kernel/kernel.h>
#include <mm/mmu.h>
#include <mm/mmu_arch.h>
#include <kstring.h>
#include <kprintf.h>
#include <stdbool.h>

#include "fdt.h"
#include "k3_hart.h"

#define K3_RAM_BASE 0x100000000ULL
#define K3_QEMU_RAM_SIZE 0x80000000ULL
#define K3_UART0 0xd4017000ULL
#define K3_EARLY_DMA_SIZE (8 * MB)

ewokos_addr_t _core_base_offset = 0;
ewokos_addr_t k3_aplic_base = 0;
ewokos_addr_t k3_imsic_base = 0;
ewokos_addr_t k3_sdhci_base = 0;
uint32_t k3_platform_timebase_hz = 24000000;
static struct k3_platform_info k3_platform;

uint32_t k3_enabled_harts(void) {
    return k3_platform.enabled_harts;
}

extern void interrupt_table_start(void);
extern void k3_early_puts(const char *s);

bool arch_proc_heap_shrink_enabled(void) {
    return false;
}

/* Shared user VMs need remote SFENCE.VMA before interior pages can be recycled. */
bool arch_proc_heap_release_enabled(void) {
    return false;
}

const char* arch_init_program(void) {
    return "/sbin/init";
}

void sys_info_init_arch(void) {
    /* 诊断:最早阶段 dump UART 寄存器,与 U-Boot 下 md.l 0xd4017000 8 对比 */
    {
        volatile uint32_t *u = (volatile uint32_t *)(uintptr_t)0xd4017000ULL;
        for(uint32_t i = 0; i < 8; i++) {
            k3_early_puts("[K3] uart reg ");
            k3_early_hex(i * 4);
            k3_early_puts("=");
            k3_early_hex((uint64_t)u[i]);
            k3_early_puts("\n");
        }
    }
    k3_early_puts("[K3] sys info enter\n");
    memset(&_sys_info, 0, sizeof(sys_info_t));
    memset(&k3_platform, 0, sizeof(k3_platform));
    _core_base_offset = 0x01000000;

    strcpy(_sys_info.machine, "spacemit-k3");
    strcpy(_sys_info.arch, "risc-v rv64");
    _sys_info.phy_offset = K3_RAM_BASE;
    _sys_info.vector_base = (ewokos_addr_t)(uintptr_t)&interrupt_table_start;
    _sys_info.cores = 1;

    if(k3_fdt_ready && k3_fdt_parse(k3_fdt_copy, &k3_platform) == 0) {
        /* Clamp to the PHYSICAL hart ceiling: the per-hart IRQ stacks and
           boot page tables are indexed by hart id and sized K3_HART_PHYS_MAX,
           not the K3_HART_MAX scheduler capacity ceiling. */
        if(k3_platform.enabled_harts > K3_HART_PHYS_MAX)
            k3_platform.enabled_harts = K3_HART_PHYS_MAX;
        _sys_info.total_phy_mem_size = k3_platform.ram_size;
        _sys_info.mmio.phy_base = k3_platform.uart_paddr;
#ifdef RISCV_FPU_RVV_CTX
        /* HMP 16-core SMP: harts 0..7 (X100, VLEN=256) run general tasks;
         * harts 8..15 (A100, VLEN=1024 + IME2 + Zvfh) join SMP reserved via
         * core_ai_mask for explicit SYS_BIND_CORE AI worker threads. */
        _sys_info.cores = k3_platform.enabled_harts;
        if(_sys_info.cores > K3_X100_CORES) {
            uint32_t all_mask = (_sys_info.cores >= 32) ? 0xffffffffU
                                : ((1U << _sys_info.cores) - 1U);
            _sys_info.core_ai_mask = all_mask & ~((1U << K3_X100_CORES) - 1U);
        }
#else
        /* 通用调度只跑 X100;A100(hart 8-15)是独立 AI 域,见 a100.c。 */
        _sys_info.cores = k3_platform.enabled_harts > K3_X100_CORES ?
                          K3_X100_CORES : k3_platform.enabled_harts;
#endif
    } else {
        k3_platform.ram_base = K3_RAM_BASE;
        k3_platform.ram_size = K3_QEMU_RAM_SIZE;
        k3_platform.timebase_hz = 24000000;
        k3_platform.uart_paddr = K3_UART0;
        k3_platform.enabled_harts = 1;
        strcpy(k3_platform.model, "qemu-fallback");
        _sys_info.total_phy_mem_size = k3_platform.ram_size;
        _sys_info.mmio.phy_base = k3_platform.uart_paddr;
    }

    k3_early_puts("[K3] fdt parsed\n");
    /* X100 (RVA23) implements Zicbom; QEMU does not.  Enable
     * the real cache maintenance hooks only on the physical SoC. */
    {
        extern int riscv_thead_cmo;
        const char* m = k3_platform.model;
        if(!strstr(m, "QEMU") && !strstr(m, "qemu"))
            riscv_thead_cmo = 1;
    }
    k3_platform.net.initrd_start = k3_platform.initrd_start;
    k3_platform.net.initrd_size =
        k3_platform.initrd_end > k3_platform.initrd_start ?
        k3_platform.initrd_end - k3_platform.initrd_start : 0;
    k3_platform.net.sdhci_paddr = k3_platform.sdhci_paddr;
    {
        extern uint64_t k3_a100_mbox_paddr(void);
        extern uint64_t k3_a100_code_paddr(void);
        k3_platform.net.a100_mbox_paddr = k3_a100_mbox_paddr();
        k3_platform.net.a100_code_paddr = k3_a100_code_paddr();
    }
    if(k3_platform.net.magic == K3_PLATFORM_DATA_MAGIC)
        memcpy(_sys_info.platform_data, &k3_platform.net,
               sizeof(k3_platform_data_t));
    k3_aplic_base = k3_platform.aplic_paddr;
    k3_imsic_base = k3_platform.imsic_paddr;
    k3_sdhci_base = k3_platform.sdhci_paddr;
    k3_platform_timebase_hz = (uint32_t)k3_platform.timebase_hz;
    _sys_info.mmio.size = 0x100;
    _sys_info.sys_dma.size = K3_EARLY_DMA_SIZE;

    uint64_t ram_end = k3_platform.ram_base + k3_platform.ram_size;
    uint64_t usable_top = ram_end;
    if(k3_platform.initrd_start > k3_platform.ram_base &&
       k3_platform.initrd_start < usable_top &&
       k3_platform.initrd_end > k3_platform.initrd_start)
        usable_top = k3_platform.initrd_start;
    if(usable_top < k3_platform.ram_base + K3_EARLY_DMA_SIZE)
        usable_top = k3_platform.ram_base + K3_EARLY_DMA_SIZE;

    _sys_info.total_usable_mem_size = usable_top - k3_platform.ram_base;
    /* 顶部留 8MB 让 kmalloc 虚拟窗口(P2V(allocable_top))落在 initrd 之下,
       避免与 initrd 恒等映射重叠。sys_dma 实际范围由 sys_info_config 的
       publish_sys_dma_range 从托管堆推导(contig_phy_range,kernel.conf)。 */
    _sys_info.allocable_phy_mem_top = usable_top - K3_EARLY_DMA_SIZE;
    _sys_info.sys_dma.phy_base = _sys_info.allocable_phy_mem_top;
    k3_early_puts("[K3] sys info done\n");
}

void arch_vm(page_dir_entry_t *vm) {
    map_pages(vm, k3_platform.uart_paddr, k3_platform.uart_paddr,
              k3_platform.uart_paddr + 0x100, AP_RW_D, PTE_ATTR_DEV);
    if(k3_platform.aplic_size != 0)
        map_pages(vm, k3_platform.aplic_paddr, k3_platform.aplic_paddr,
                  k3_platform.aplic_paddr + k3_platform.aplic_size,
                  AP_RW_D, PTE_ATTR_DEV);
    if(k3_platform.imsic_size != 0)
        map_pages(vm, k3_platform.imsic_paddr, k3_platform.imsic_paddr,
                  k3_platform.imsic_paddr + k3_platform.imsic_size,
                  AP_RW_D, PTE_ATTR_DEV);
    if(k3_platform.sdhci_size != 0)
        map_pages(vm, k3_platform.sdhci_paddr, k3_platform.sdhci_paddr,
                  k3_platform.sdhci_paddr + k3_platform.sdhci_size,
                  AP_RW_D, PTE_ATTR_DEV);
    if(k3_platform.initrd_end > k3_platform.initrd_start) {
        map_pages(vm, k3_platform.initrd_start, k3_platform.initrd_start,
                  k3_platform.initrd_end, AP_RW_D, PTE_ATTR_WRBACK);
    }
}

void kalloc_arch(void) {
    kalloc_append(P2V(_sys_info.allocable_phy_mem_base),
                  P2V(_sys_info.allocable_phy_mem_top));
}

int32_t check_mem_map_arch(ewokos_addr_t phy_base, uint32_t size) {
    if(phy_base >= _sys_info.mmio.phy_base &&
       phy_base + size <= _sys_info.mmio.phy_base + _sys_info.mmio.size)
        return 0;
    if(k3_platform.initrd_end > k3_platform.initrd_start &&
       phy_base >= k3_platform.initrd_start &&
       phy_base + size <= k3_platform.initrd_end)
        return 0;
    if(k3_platform.tcm_size != 0 &&
       phy_base >= k3_platform.tcm_paddr &&
       phy_base + size <= k3_platform.tcm_paddr + k3_platform.tcm_size)
        return 0;
    return -1;
}

int32_t mem_map_is_normal_ram_arch(ewokos_addr_t phy_base, uint32_t size) {
    ewokos_addr_t map_end = phy_base + size;
    if(map_end < phy_base)
        return 0;
    if(phy_base < _sys_info.allocable_phy_mem_base)
        return 0;
    if(map_end > _sys_info.allocable_phy_mem_top)
        return 0;
    return 1;
}

void arch_show_config(void) {
    printf("\n[K3] model=%s hart=%llu fdt=0x%llx\n",
           k3_platform.model, (unsigned long long)k3_boot_hartid,
           (unsigned long long)k3_boot_fdt_paddr);
    printf("[K3] ram base=0x%llx size=0x%llx timebase=%llu uart=0x%llx\n",
           (unsigned long long)k3_platform.ram_base,
           (unsigned long long)k3_platform.ram_size,
           (unsigned long long)k3_platform.timebase_hz,
           (unsigned long long)k3_platform.uart_paddr);
    printf("[K3] initrd=0x%llx..0x%llx cores=%u\n",
           (unsigned long long)k3_platform.initrd_start,
           (unsigned long long)k3_platform.initrd_end,
           k3_platform.enabled_harts);
    if(k3_platform.tcm_size != 0)
        printf("[K3] tcm=0x%llx size=0x%llx blk=0x%x\n",
               (unsigned long long)k3_platform.tcm_paddr,
               (unsigned long long)k3_platform.tcm_size,
               k3_platform.tcm_block_size);
}
