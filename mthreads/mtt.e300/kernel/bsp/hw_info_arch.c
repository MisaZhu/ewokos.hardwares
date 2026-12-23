#include <kernel/hw_info.h>
#include <kernel/kernel.h>
#include <kernel/system.h>
#include <mm/mmu.h>
#include <mm/kalloc.h>
#include <kstring.h>
#include <stdbool.h>
#include <stdint.h>
#include <kprintf.h>
#include "hw_arch.h"

uint64_t _core_base_offset = 0;

int mtt_e300_serial_on = 1;

uint64_t mtt_e300_ram_base = MTT_E300_RAM_BASE;
uint64_t mtt_e300_ram_size = MTT_E300_RAM_SIZE_DEFAULT;
uint64_t mtt_e300_initrd_base = 0;
uint64_t mtt_e300_initrd_size = 0;

static struct mtt_e300_platform_info _plat;

/* .init symbols carry the physical load address as their VMA; after the
 * kernel switches to its high-half VM they are only reachable through the
 * high-half alias of the early window. */
static inline uint64_t early_p2v(uint64_t phys) {
    return KERNEL_BASE + (phys - MTT_E300_RAM_BASE);
}

void arch_kernel_entry_early(void) {
}

void sys_info_init_arch(void) {
    memset(&_sys_info, 0, sizeof(sys_info_t));
    memset(&_plat, 0, sizeof(_plat));
    mtt_e300_ram_base = MTT_E300_RAM_BASE;
    mtt_e300_ram_size = MTT_E300_RAM_SIZE_DEFAULT;
    mtt_e300_initrd_base = 0;
    mtt_e300_initrd_size = 0;

    strcpy(_sys_info.machine, "mthreads-mtt-e300");
    {
        const void* fdt = (const void*)(uintptr_t)early_p2v(
                MTT_E300_FDT_STAGE_PHYS);
        if (mtt_e300_fdt_parse(fdt, &_plat) == 0) {
            /* Kernel P2V/V2P are anchored at MTT_E300_RAM_BASE (linker
             * phys_base); keep the RAM top the DTB reports even if its base
             * starts below that point. */
            if (_plat.ram_size != 0) {
                uint64_t top = _plat.ram_base + _plat.ram_size;
                if (top > _plat.ram_base && top > MTT_E300_RAM_BASE &&
                        top - MTT_E300_RAM_BASE >= 256ULL * MB)
                    mtt_e300_ram_size = top - MTT_E300_RAM_BASE;
            }
            if (_plat.model[0] != 0) {
                uint32_t i = 0;
                for (; i + 1 < sizeof(_sys_info.machine) && _plat.model[i]; i++)
                    _sys_info.machine[i] = _plat.model[i];
                _sys_info.machine[i] = 0;
            }
            if (_plat.initrd_end > _plat.initrd_start &&
                    _plat.initrd_start >= MTT_E300_RAM_BASE) {
                mtt_e300_initrd_base = _plat.initrd_start;
                mtt_e300_initrd_size = _plat.initrd_end - _plat.initrd_start;
            }
        }
    }
    strcpy(_sys_info.arch, "aarch64");

    _sys_info.phy_offset = mtt_e300_ram_base;

    uint64_t usable = mtt_e300_ram_size;
    if (usable > MAX_USABLE_MEM_SIZE)
        usable = MAX_USABLE_MEM_SIZE;
    _sys_info.total_phy_mem_size = mtt_e300_ram_size;
    _sys_info.total_usable_mem_size = usable;

    _sys_info.mmio.phy_base = MTT_E300_MMIO_PHYS;
    _sys_info.mmio.size = MTT_E300_MMIO_SIZE;
    if (_sys_info.mmio.size > MMIO_MAX_SIZE)
        _sys_info.mmio.size = MMIO_MAX_SIZE;

    _sys_info.allocable_phy_mem_top =
            ALIGN_DOWN(mtt_e300_ram_base + usable, PAGE_SIZE);
    _sys_info.sys_dma.size = 0;      /* generic sizing in sys_info_config() */

#ifdef KERNEL_SMP
    _sys_info.cores = MTT_E300_CORES;
#else
    _sys_info.cores = 1;
#endif

    _sys_info.vector_base = (ewokos_addr_t)&interrupt_table_start;

    /* Publish the U-Boot initrd hand-off (loaded via TFTP + booti) as the
     * boot RAM-disk rootfs for user space. */
    mtt_e300_platform_data_t pd;
    memset(&pd, 0, sizeof(pd));
    pd.rd.phy_base = mtt_e300_initrd_base;
    pd.rd.size = (uint32_t)mtt_e300_initrd_size;
    pd.rd.flags = mtt_e300_initrd_size != 0 ? MTT_E300_RD_FLAG_BOOT_ONLY : 0;
    pd.rd.boot_source = MTT_E300_BOOT_SOURCE_NET;
    memcpy(_sys_info.platform_data, &pd,
            sizeof(pd) < PLATFORM_DATA_SIZE ? sizeof(pd) : PLATFORM_DATA_SIZE);

    if (mtt_e300_initrd_size == 0)
        mtt_e300_dbg_puts("mtt-e300: no initrd in DTB /chosen\n");
}

/*
 * The low MMIO window (including GICv3 and UART7) is mapped by the generic
 * kernel VM through _sys_info.mmio.  The initrd must be mapped here too:
 * load_kernel_config() reads /etc/kernel.conf from it right after
 * init_kernel_vm(), long before the allocable direct map is installed.
 */
void arch_vm(page_dir_entry_t* vm) {
    if (mtt_e300_initrd_size != 0) {
        map_pages(vm, P2V(mtt_e300_initrd_base), mtt_e300_initrd_base,
                mtt_e300_initrd_base + mtt_e300_initrd_size,
                AP_RW_D, PTE_ATTR_WRBACK);
    }
}

int32_t arch_clone_proc_vm(page_dir_entry_t* vm, page_dir_entry_t* kernel_vm) {
    (void)vm;
    (void)kernel_vm;
    return 0;
}

void arch_kernel_core_range(ewokos_addr_t* base, ewokos_addr_t* top) {
    *base = MTT_E300_KERNEL_PHYS;
    *top = V2P(KMALLOC_BOOT_END);
}

typedef struct {
    ewokos_addr_t base;
    ewokos_addr_t top;
} e300_mem_range_t;

static uint32_t memory_exclusions(e300_mem_range_t* ex) {
    uint32_t n = 0;
#define ADD_EXCL(b, s) do { \
        uint64_t _b = (b); \
        uint64_t _s = (s); \
        if (_s != 0 && n < (MTT_E300_MAX_RESV + 8)) { \
            ex[n].base = ALIGN_DOWN(_b, PAGE_SIZE); \
            ex[n].top = (_b > UINT64_MAX - _s) ? UINT64_MAX : \
                    ALIGN_UP(_b + _s, PAGE_SIZE); \
            n++; \
        } \
    } while (0)

    /* Kernel boot filesystem (read-only RAM disk handed over by U-Boot). */
    if (mtt_e300_initrd_size)
        ADD_EXCL(mtt_e300_initrd_base, mtt_e300_initrd_size);
    /* DT no-map carve-outs (ISP/CSI/ICC/MCU/ADSP) and /memreserve/ entries. */
    for (uint32_t i = 0; i < _plat.resv_count && i < MTT_E300_MAX_RESV; i++)
        ADD_EXCL(_plat.resv[i].base, _plat.resv[i].size);
#undef ADD_EXCL
    return n;
}

void kalloc_arch(void) {
    e300_mem_range_t ex[MTT_E300_MAX_RESV + 8];
    uint32_t n = memory_exclusions(ex);
    ewokos_addr_t base = ALIGN_UP(_sys_info.allocable_phy_mem_base, PAGE_SIZE);
    ewokos_addr_t top = ALIGN_DOWN(_sys_info.allocable_phy_mem_top, PAGE_SIZE);
    if (top <= base)
        return;

    for (uint32_t i = 1; i < n; i++) {
        e300_mem_range_t key = ex[i];
        int32_t j = (int32_t)i - 1;
        while (j >= 0 && ex[j].base > key.base) {
            ex[j + 1] = ex[j];
            j--;
        }
        ex[j + 1] = key;
    }

    printf("[EXCL] base=0x%llx top=0x%llx n=%u\n",
            (unsigned long long)base, (unsigned long long)top, n);
    for (uint32_t i = 0; i < n; i++)
        printf("[EXCL%u] 0x%llx..0x%llx\n", i,
                (unsigned long long)ex[i].base,
                (unsigned long long)ex[i].top);
    ewokos_addr_t cur = base;
    for (uint32_t i = 0; i < n; i++) {
        if (ex[i].top <= cur || ex[i].base >= top)
            continue;
        if (ex[i].base > cur)
            kalloc_append(P2V(cur), P2V(ex[i].base));
        if (ex[i].top > cur)
            cur = ex[i].top;
    }
    if (cur < top)
        kalloc_append(P2V(cur), P2V(top));
}
