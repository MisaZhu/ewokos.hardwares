#include <kernel/hw_info.h>
#include <kernel/kernel.h>
#include <kernel/system.h>
#include <kernel/core.h>
#include <mm/mmu.h>
#include <mm/kalloc.h>
#include <kstring.h>
#include <kprintf.h>
#include <stdbool.h>
#include <stdint.h>
#include "hw_arch.h"

uint64_t _core_base_offset = 0;

int apple_m4_serial_on = 1;

uint64_t apple_m4_ramdisk_base = 0;
uint64_t apple_m4_ramdisk_size = 0;
uint32_t apple_m4_ramdisk_flags = 0;
uint64_t apple_m4_fb_base = 0;
uint64_t apple_m4_fb_size = 0;

static apple_m4_bootinfo_t _bi;
static int32_t _bi_valid = 0;
static uint64_t memory_ram_top(void);
static int32_t memory_map_valid(void);

void arch_kernel_entry_early(void) {}

apple_m4_bootinfo_t* apple_m4_bootinfo(void) {
    return (apple_m4_bootinfo_t*)(KERNEL_BASE +
            (APPLE_M4_BOOTINFO_PHYS - APPLE_M4_RAM_BASE));
}

static void bootinfo_load(void) {
    apple_m4_bootinfo_t* src = apple_m4_bootinfo();

    if (src->magic != APPLE_M4_BOOTINFO_MAGIC ||
            src->version != APPLE_M4_BOOTINFO_VERSION) {
        _bi_valid = 0;
        return;
    }
    memcpy(&_bi, src, sizeof(_bi));
    _bi_valid = 1;

    apple_m4_ramdisk_base = _bi.rd_base;
    apple_m4_ramdisk_size = _bi.rd_size;
    apple_m4_ramdisk_flags = _bi.rd_flags;
    apple_m4_fb_base = _bi.fb_addr;
    apple_m4_fb_size = (uint64_t)_bi.fb_pitch * _bi.fb_height;
    if (apple_m4_fb_size < APPLE_M4_FB_MIN_SIZE)
        apple_m4_fb_size = APPLE_M4_FB_MIN_SIZE;
    apple_m4_fb_size = (apple_m4_fb_size + PAGE_SIZE - 1) & ~(uint64_t)(PAGE_SIZE - 1);
    if (apple_m4_fb_size > APPLE_M4_FB_MAX_SIZE)
        apple_m4_fb_size = APPLE_M4_FB_MAX_SIZE;
}

void sys_info_init_arch(void) {
    memset(&_sys_info, 0, sizeof(sys_info_t));
    bootinfo_load();

    if (_bi_valid && _bi.model[0] != 0) {
        uint32_t i = 0;
        for (; i + 1 < sizeof(_sys_info.machine) && _bi.model[i]; i++)
            _sys_info.machine[i] = _bi.model[i];
        _sys_info.machine[i] = 0;
    } else {
#ifdef APPLE_M4_MACBOOKPRO
        strcpy(_sys_info.machine, "Apple MacBook Pro (M4, 2024)");
#else
        strcpy(_sys_info.machine, "Apple Mac mini (M4, 2024)");
#endif
    }
    strcpy(_sys_info.arch, "aarch64");

    _sys_info.phy_offset = APPLE_M4_RAM_BASE;

    uint64_t ram = _bi_valid && _bi.ram_size != 0 ? _bi.ram_size
                                                   : APPLE_M4_RAM_SIZE;
    if (ram < 256ULL * MB)
        ram = 256ULL * MB;

    _sys_info.total_phy_mem_size = ram;
    _sys_info.total_usable_mem_size = ram;
    if (_sys_info.total_usable_mem_size > MAX_USABLE_MEM_SIZE)
        _sys_info.total_usable_mem_size = MAX_USABLE_MEM_SIZE;

    _sys_info.mmio.phy_base = APPLE_M4_MMIO_PHY;
    _sys_info.mmio.size = APPLE_M4_MMIO_SIZE;
    if (_sys_info.mmio.size > MMIO_MAX_SIZE)
        _sys_info.mmio.size = MMIO_MAX_SIZE;

    _sys_info.allocable_phy_mem_top = memory_ram_top();
    _sys_info.sys_dma.size = 0;

#ifdef KERNEL_SMP
    _sys_info.cores = APPLE_M4_CORES;
    /* big.LITTLE: let the scheduler prefer the P-cores for new tasks;
       E-cores (logical 1..6) take over once every P-core has runnable work. */
    _sys_info.core_perf_mask = APPLE_M4_PERF_CORE_MASK;
#else
    _sys_info.cores = 1;
#endif

    _sys_info.vector_base = (ewokos_addr_t)&interrupt_table_start;

    apple_m4_platform_data_t pd;
    memset(&pd, 0, sizeof(pd));
    pd.fb.phy_base = apple_m4_fb_base;
    pd.fb.width = _bi_valid ? _bi.fb_width : APPLE_M4_FB_DEFAULT_W;
    pd.fb.height = _bi_valid ? _bi.fb_height : APPLE_M4_FB_DEFAULT_H;
    pd.fb.pitch = _bi_valid ? _bi.fb_pitch : APPLE_M4_FB_DEFAULT_PITCH;
    pd.fb.bpp = _bi_valid ? _bi.fb_bpp : 32;
    pd.fb.format = _bi_valid ? _bi.fb_format : 2;
    pd.fb.red_mask = _bi_valid ? _bi.fb_red_mask : 0;
    pd.fb.green_mask = _bi_valid ? _bi.fb_green_mask : 0;
    pd.fb.blue_mask = _bi_valid ? _bi.fb_blue_mask : 0;
    pd.fb.size = apple_m4_fb_size;
    pd.rd.phy_base = _bi.rd_base;
    pd.rd.size = (uint32_t)_bi.rd_size;
    pd.rd.flags = _bi.rd_flags;
    pd.rd.boot_source = _bi.boot_source;
    pd.eth_pci_bus = 0xff;
    pd.eth_pci_bus_end = 0xff;
    if (_bi_valid) {
        memcpy(pd.eth_mac, _bi.eth_mac, 6);
        memcpy(pd.wifi_mac, _bi.wifi_mac, 6);
        memcpy(pd.bt_mac, _bi.bt_mac, 6);
        pd.eth_pci_bus = _bi.eth_pci_bus;
        pd.eth_pci_bus_end = _bi.eth_pci_bus_end;
        pd.dtb_addr = _bi.dtb_addr;
        pd.dtb_size = (uint32_t)_bi.dtb_size;
    }
    memcpy(_sys_info.platform_data, &pd,
            sizeof(pd) < PLATFORM_DATA_SIZE ? sizeof(pd) : PLATFORM_DATA_SIZE);
}

volatile apple_m4_scratch_t* apple_m4_scratch(void) {
#ifndef APPLE_M4_QEMU_TEST
    return (volatile apple_m4_scratch_t*)(uintptr_t)
            (MMIO_BASE + APPLE_M4_SCRATCH_WIN_OFF);
#else
    return NULL;
#endif
}

void arch_vm(page_dir_entry_t* vm) {
    /* Scratch debug page (reset-persistent kernel breadcrumb). */
#ifndef APPLE_M4_QEMU_TEST
    map_pages_size(vm, MMIO_BASE + APPLE_M4_SCRATCH_WIN_OFF,
            APPLE_M4_SCRATCH_PHYS, (uint32_t)APPLE_M4_SCRATCH_SIZE,
            AP_RW_D, PTE_ATTR_DEV);
    /* m1n1's spin-table release words live in reserved memory outside the
     * allocable map; expose their pages non-cacheable for start_core(). */
    if (_bi_valid) {
        uint32_t n = _bi.cpu_count;
        if (n > APPLE_M4_MAX_CPUS)
            n = APPLE_M4_MAX_CPUS;
        for (uint32_t i = 0; i < n; i++) {
            uint64_t rel = _bi.cpu_release[i];
            if (!rel)
                continue;
            uint64_t page = rel & ~(uint64_t)(PAGE_SIZE - 1);
            (void)map_pages(vm, P2V(page), page, page + PAGE_SIZE,
                    AP_RW_D, PTE_ATTR_NOCACHE);
        }
    }
    {
        volatile apple_m4_scratch_t* s = apple_m4_scratch();
        int prev = s->smp_magic == APPLE_M4_SMP_SCRATCH_MAGIC;
        if (prev) {
            s->smp_prev_valid = 1;
            s->smp_prev_boot_stage = s->smp_boot_stage;
            for (uint32_t i = 0; i < APPLE_M4_MAX_CPUS; i++) {
                s->smp_prev_ap_stage[i] = s->smp_ap_stage[i];
                s->smp_prev_ap_active[i] = s->smp_ap_active[i];
                s->smp_prev_start_state[i] = s->smp_start_state[i];
                s->smp_prev_slot_before[i] = s->smp_slot_before[i];
                s->smp_prev_slot_after[i] = s->smp_slot_after[i];
            }
        } else {
            s->smp_prev_valid = 0;
        }
        s->smp_magic = APPLE_M4_SMP_SCRATCH_MAGIC;
        s->smp_cpu_count = _bi_valid ? _bi.cpu_count : 0;
        s->smp_boot_stage = 0;
        for (uint32_t i = 0; i < APPLE_M4_MAX_CPUS; i++) {
            s->smp_ap_stage[i] = 0;
            s->smp_ap_active[i] = 0;
            s->smp_start_state[i] = 0;
            s->smp_slot_before[i] = 0;
            s->smp_slot_after[i] = 0;
            s->smp_cpu_mpidr[i] = (_bi_valid && i < _bi.cpu_count) ?
                    _bi.cpu_mpidr[i] : 0;
            s->smp_cpu_release[i] = (_bi_valid && i < _bi.cpu_count) ?
                    _bi.cpu_release[i] : 0;
        }
        __asm__ volatile("dsb sy" ::: "memory");
    }
#endif
    /* Watchdog, UART and firmware framebuffer dedicated windows. */
#ifndef APPLE_M4_QEMU_TEST
    if (APPLE_M4_WDT_SIZE != 0)
        map_pages_size(vm, MMIO_BASE + APPLE_M4_WDT_WIN_OFF,
                APPLE_M4_WDT_PHYS, (uint32_t)APPLE_M4_WDT_SIZE,
                AP_RW_D, PTE_ATTR_DEV);
#endif
    map_pages_size(vm, MMIO_BASE + APPLE_M4_UART_WIN_OFF, APPLE_M4_UART_PHYS,
            (uint32_t)APPLE_M4_UART_SIZE, AP_RW_D, PTE_ATTR_DEV);
    if (apple_m4_fb_base != 0 && apple_m4_fb_size != 0) {
        map_pages_size(vm, MMIO_BASE + APPLE_M4_FB_WIN_OFF,
                apple_m4_fb_base, (uint32_t)apple_m4_fb_size,
                AP_RW_D, PTE_ATTR_NOCACHE);
    }

    if (apple_m4_ramdisk_size != 0) {
        map_pages(vm, P2V(apple_m4_ramdisk_base), apple_m4_ramdisk_base,
                apple_m4_ramdisk_base + apple_m4_ramdisk_size,
                AP_RW_D, PTE_ATTR_WRBACK);
    }

}

uint64_t apple_m4_cpu_release_addr(uint32_t core_id) {
    uint64_t mpidr = apple_m4_core_to_mpidr(core_id);
    if (!_bi_valid || mpidr == ~0ULL)
        return 0;
    uint32_t n = _bi.cpu_count;
    if (n > APPLE_M4_MAX_CPUS)
        n = APPLE_M4_MAX_CPUS;
    for (uint32_t i = 0; i < n; i++) {
        if (_bi.cpu_mpidr[i] == mpidr)
            return _bi.cpu_release[i];
    }
    return 0;
}

void arch_early_log_dump(void) {
#ifndef APPLE_M4_QEMU_TEST
    volatile apple_m4_scratch_t* s = apple_m4_scratch();
    s->smp_boot_stage = 1;
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

#ifndef APPLE_M4_QEMU_TEST
void arch_diag_stage(uint32_t stage) {
    volatile apple_m4_scratch_t* s = apple_m4_scratch();
    s->smp_boot_stage = stage;
    __asm__ volatile("dsb sy" ::: "memory");
}

void arch_smp_ap_stage(uint32_t cid, uint32_t st) {
    if (cid >= APPLE_M4_MAX_CPUS)
        return;
    volatile apple_m4_scratch_t* s = apple_m4_scratch();
    s->smp_ap_stage[cid] = st;
    __asm__ volatile("dsb sy" ::: "memory");
}

uint32_t arch_smp_ap_stage_get(uint32_t cid) {
    if (cid >= APPLE_M4_MAX_CPUS)
        return 0;
    volatile apple_m4_scratch_t* s = apple_m4_scratch();
    return s->smp_ap_stage[cid];
}

void arch_smp_report(void) {
    volatile apple_m4_scratch_t* s = apple_m4_scratch();
    for (uint32_t i = 0; i < APPLE_M4_MAX_CPUS; i++)
        s->smp_ap_active[i] = _cpu_cores[i].actived ? 1u : 0u;
    s->smp_boot_stage = 0x100u;
    __asm__ volatile("dsb sy" ::: "memory");
}
#endif

int32_t arch_clone_proc_vm(page_dir_entry_t* vm, page_dir_entry_t* kernel_vm) {
    (void)vm;
    (void)kernel_vm;
    return 0;
}

typedef struct {
    uint64_t base;
    uint64_t top;
} apple_m4_mem_range_t;

static uint32_t memory_exclusions(apple_m4_mem_range_t* ex) {
    uint32_t n = 0;
#define ADD_EXCL(b, s) do { \
        ewokos_addr_t _b = (b); \
        ewokos_addr_t _s = (s); \
        if (_s != 0 && n < (APPLE_M4_MAX_RESV + 8)) { \
            ex[n].base = _b; \
            ex[n].top = _s > UINT64_MAX - _b ? UINT64_MAX : _b + _s; \
            n++; \
        } \
    } while (0)

    if (apple_m4_ramdisk_size)
        ADD_EXCL(apple_m4_ramdisk_base, apple_m4_ramdisk_size);
    if (apple_m4_fb_size)
        ADD_EXCL(apple_m4_fb_base, apple_m4_fb_size);
    ADD_EXCL(APPLE_M4_BOOTINFO_PHYS, APPLE_M4_BOOTINFO_SIZE);
    ADD_EXCL(APPLE_M4_EFI_IO_PHYS, APPLE_M4_EFI_IO_SIZE);
#ifndef APPLE_M4_QEMU_TEST
    ADD_EXCL(APPLE_M4_SCRATCH_PHYS, PAGE_SIZE);
#endif
    ADD_EXCL(APPLE_M4_KERNEL_PHYS,
            V2P(KMALLOC_BOOT_END) > APPLE_M4_KERNEL_PHYS ?
            V2P(KMALLOC_BOOT_END) - APPLE_M4_KERNEL_PHYS : 0);
    if (_bi_valid && _bi.dtb_addr && _bi.dtb_size)
        ADD_EXCL(_bi.dtb_addr, _bi.dtb_size);
#ifdef APPLE_M4_MACBOOKPRO
#ifndef APPLE_M4_QEMU_TEST
    ADD_EXCL(APPLE_M4_FLASH_PHYS, APPLE_M4_FLASH_SIZE);
#endif
#endif
    if (_bi_valid) {
        for (uint32_t i = 0; i < _bi.resv_count && i < APPLE_M4_MAX_RESV; i++)
            ADD_EXCL(_bi.resv[i].base, _bi.resv[i].size);
    }
#undef ADD_EXCL
    return n;
}

static int32_t memory_map_valid(void) {
    uint64_t bytes = (uint64_t)_bi.memmap_count * _bi.memmap_dsize;
    uint64_t map_end = APPLE_M4_BOOTINFO_PHYS + APPLE_M4_BOOTINFO_SIZE -
            APPLE_M4_SCRATCH_SIZE;
    return _bi_valid && _bi.resv_count <= APPLE_M4_MAX_RESV &&
            _bi.memmap_count != 0 &&
            _bi.memmap_dsize >= sizeof(apple_m4_efi_memdesc_t) &&
            (_bi.memmap_dsize & 7) == 0 && (_bi.memmap_addr & 7) == 0 &&
            _bi.memmap_addr >= APPLE_M4_BOOTINFO_PHYS + 0x1000 &&
            _bi.memmap_addr < map_end &&
            bytes <= APPLE_M4_BOOTINFO_SIZE - 0x1000 - APPLE_M4_SCRATCH_SIZE &&
            bytes <= map_end - _bi.memmap_addr;
}

static int32_t usable_descriptor(uint32_t m, uint64_t* base, uint64_t* top) {
    const apple_m4_efi_memdesc_t* d = (const apple_m4_efi_memdesc_t*)P2V(
            _bi.memmap_addr + (uint64_t)m * _bi.memmap_dsize);
    if (!APPLE_M4_MEM_USABLE(d->type) || !d->pages ||
            d->pages > (UINT64_MAX - d->phys_start) / 4096ULL)
        return 0;
    *base = d->phys_start;
    *top = *base + d->pages * 4096ULL;
    return 1;
}

static uint64_t memory_ram_top(void) {
    uint64_t top = 0;
    if (memory_map_valid()) {
        for (uint32_t m = 0; m < _bi.memmap_count; m++) {
            const apple_m4_efi_memdesc_t* d =
                (const apple_m4_efi_memdesc_t*)P2V(
                    _bi.memmap_addr + (uint64_t)m * _bi.memmap_dsize);
            if (d->type == 11 || d->type == 12)
                continue;
            if (d->phys_start < APPLE_M4_RAM_BASE ||
                    d->phys_start >= (1ULL << 44) || !d->pages ||
                    d->pages > (UINT64_MAX - d->phys_start) / 4096ULL)
                continue;
            uint64_t end = d->phys_start + d->pages * 4096ULL;
            if (end > top)
                top = end;
        }
    }
    if (top <= _sys_info.phy_offset)
        top = _sys_info.phy_offset + _sys_info.total_usable_mem_size;
    return ALIGN_DOWN(top, PAGE_SIZE);
}

int32_t arch_map_allocable_pages(page_dir_entry_t* vm) {
    if (!memory_map_valid()) {
        return -1;
    }
#ifdef APPLE_M4_MACBOOKPRO
    /* The reclaimed prefix below the kernel core is already linearly mapped
       by set_kernel_vm() (KERNEL_BASE..kernel image end). Map only from the
       core top so this pass cannot overwrite special kernel-core PTEs such
       as the user-accessible vsyscall page. */
    ewokos_addr_t base = V2P(KMALLOC_BOOT_END);
#else
    ewokos_addr_t base = _sys_info.allocable_phy_mem_base;
#endif
    ewokos_addr_t top = _sys_info.allocable_phy_mem_top;
    for (uint32_t m = 0; m < _bi.memmap_count; m++) {
        uint64_t db, dt;
        if (!usable_descriptor(m, &db, &dt))
            continue;
        if (db < base)
            db = base;
        if (dt > top)
            dt = top;
        if (dt <= db)
            continue;
        if (map_pages(vm, P2V(db), db, dt, AP_RW_D, PTE_ATTR_WRBACK) != 0) {
            return -1;
        }
    }
    return 0;
}

void arch_kernel_core_range(ewokos_addr_t* base, ewokos_addr_t* top) {
    *base = APPLE_M4_BOOTINFO_PHYS;
    *top = V2P(KMALLOC_BOOT_END);
}

#ifdef APPLE_M4_MACBOOKPRO
/*
 * The fixed kernel load address sits 256 MiB above RAM_BASE, leaving the
 * prefix below the core as ordinary System RAM (Apple DT memory node starts
 * at RAM_BASE; UEFI marks only the flash/reserved holes non-usable). The weak
 * default starts the heap after KMALLOC_BOOT_END, which silently dropped
 * that prefix as a "hand-off gap" (255.9 MiB). Start at RAM_BASE and let
 * memory_exclusions() carve out the kernel core, bootinfo/EFI_IO, ramdisk,
 * firmware fb, DT/flash reservations and UEFI resv[] entries.
 */
ewokos_addr_t arch_allocable_phy_base(void) {
    return _sys_info.phy_offset;
}
#endif

ewokos_addr_t arch_allocable_pt_span(void) {
    return _sys_info.total_usable_mem_size;
}

void kalloc_arch(void) {
    apple_m4_mem_range_t ex[APPLE_M4_MAX_RESV + 8];
    uint32_t n = memory_exclusions(ex);
    ewokos_addr_t base = _sys_info.allocable_phy_mem_base;
    ewokos_addr_t top = _sys_info.allocable_phy_mem_top;
    if (top <= base)
        return;

    for (uint32_t i = 1; i < n; i++) {
        apple_m4_mem_range_t key = ex[i];
        int32_t j = (int32_t)i - 1;
        while (j >= 0 && ex[j].base > key.base) {
            ex[j + 1] = ex[j];
            j--;
        }
        ex[j + 1] = key;
    }

    int32_t map_valid = memory_map_valid();
    uint32_t ranges = map_valid ? _bi.memmap_count : 1;
    for (uint32_t m = 0; m < ranges; m++) {
        ewokos_addr_t range_base = base;
        ewokos_addr_t range_top = top;

        if (map_valid) {
            apple_m4_efi_memdesc_t* d = (apple_m4_efi_memdesc_t*)P2V(
                    _bi.memmap_addr + (uint64_t)m * _bi.memmap_dsize);
            if (!APPLE_M4_MEM_USABLE(d->type) || d->pages == 0)
                continue;
            if (d->pages > UINT64_MAX / 4096ULL)
                continue;
            range_base = d->phys_start;
            range_top = range_base + d->pages * 4096ULL;
            if (range_top < range_base)
                continue;
            if (range_base < base)
                range_base = base;
            if (range_top > top)
                range_top = top;
            if (range_top <= range_base)
                continue;
        }

        ewokos_addr_t cur = range_base;
        for (uint32_t i = 0; i < n; i++) {
            if (ex[i].top <= cur || ex[i].base >= range_top)
                continue;
            if (ex[i].base > cur)
                kalloc_append(P2V(cur), P2V(ex[i].base));
            if (ex[i].top > cur)
                cur = ex[i].top;
        }
        if (cur < range_top)
            kalloc_append(P2V(cur), P2V(range_top));
    }
}
