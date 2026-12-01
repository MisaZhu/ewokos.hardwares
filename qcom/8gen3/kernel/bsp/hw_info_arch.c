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
#include "memory_pool.h"
#include "qcom8gen3_platform.h"

uint64_t _core_base_offset = 0;
/* Kernel serial console decision, taken from the loader's serial probe
 * (bootinfo serial_flags bit0).  Set in bootinfo_load() before the first
 * kout; qcom8gen3_early_uart_init() reads the same bit straight from bootinfo. */
int qcom8gen3_serial_on = 0;

uint64_t qcom8gen3_ramdisk_base = 0;
uint64_t qcom8gen3_ramdisk_size = 0;
uint32_t qcom8gen3_ramdisk_flags = 0;
uint64_t qcom8gen3_fb_base = 0;
uint64_t qcom8gen3_fb_size = 0;

int32_t qcom8gen3_release_ramdisk(void) {
    uint64_t base = qcom8gen3_ramdisk_base;
    uint64_t size = qcom8gen3_ramdisk_size;
    uint64_t end;
    qcom8gen3_platform_data_t* pd;
    if (size == 0 || (qcom8gen3_ramdisk_flags & QCOM8GEN3_RD_FLAG_BOOT_ONLY) == 0)
        return -1;

    end = base + size;
    if (end < base)
        return -1;

    /* All user processes drop their short-lived bootfs aliases in read_fs().
     * Keep the physical pages reserved after hand-off.  init calls this from
     * a live SMP system, while the QCOM8GEN3 page allocator has no global lock;
     * appending this range to the free list here races concurrent kalloc_page
     * users and can corrupt the allocator immediately after the release log.
     * The range remains excluded by the UEFI reservation/ramdisk metadata,
     * so retaining these 16 MiB is safe and deterministic. */
    pd = (qcom8gen3_platform_data_t*)(void*)_sys_info.platform_data;
    qcom8gen3_ramdisk_base = 0;
    qcom8gen3_ramdisk_size = 0;
    qcom8gen3_ramdisk_flags = 0;
    pd->rd.phy_base = 0;
    pd->rd.size = 0;
    pd->rd.flags = 0;
    qcom8gen3_dbg_puts("qcom8gen3: initramfs aliases released (pages reserved)\n");
    return 0;
}

static qcom8gen3_bootinfo_t _bi;
static int32_t _bi_valid = 0;
static uint64_t memory_ram_top(void);

void arch_kernel_entry_early(void) {
}

qcom8gen3_bootinfo_t* qcom8gen3_bootinfo(void) {
    return (qcom8gen3_bootinfo_t*)(KERNEL_BASE +
            (QCOM8GEN3_BOOTINFO_PHYS - QCOM8GEN3_RAM_BASE));
}

static void bootinfo_load(void) {
    qcom8gen3_bootinfo_t* src = qcom8gen3_bootinfo();

    if (src->magic != QCOM8GEN3_BOOTINFO_MAGIC ||
            src->version != QCOM8GEN3_BOOTINFO_VERSION) {
        _bi_valid = 0;
        return;
    }
    memcpy(&_bi, src, sizeof(_bi));
    _bi_valid = 1;

    qcom8gen3_serial_on = (_bi.serial_flags & 1u) ? 1 : 0;
    qcom8gen3_ramdisk_base = _bi.rd_base;
    qcom8gen3_ramdisk_size = _bi.rd_size;
    qcom8gen3_ramdisk_flags = _bi.rd_flags;
    qcom8gen3_fb_base = _bi.fb_addr;
    qcom8gen3_fb_size = (uint64_t)_bi.fb_pitch * _bi.fb_height;
    /* SYS_MEM_MAP_NOCACHE maps whole pages; round up so the heap exclusion
     * covers the final partial page too. */
    qcom8gen3_fb_size = (qcom8gen3_fb_size + PAGE_SIZE - 1) & ~(uint64_t)(PAGE_SIZE - 1);

    if (qcom8gen3_fb_size > QCOM8GEN3_FB_MAX_SIZE)
        qcom8gen3_fb_size = QCOM8GEN3_FB_MAX_SIZE;
}

void sys_info_init_arch(void) {
    memset(&_sys_info, 0, sizeof(sys_info_t));
    bootinfo_load();

    /* Publish the real board model from the firmware DTB (handed over by the
     * loader) so sysinfo shows the actual device; fall back to the board
     * default when the firmware has no /model. */
    if (_bi_valid && _bi.model[0] != 0) {
        uint32_t i = 0;
        for (; i + 1 < sizeof(_sys_info.machine) && _bi.model[i]; i++)
            _sys_info.machine[i] = _bi.model[i];
        _sys_info.machine[i] = 0;
    } else {
        strcpy(_sys_info.machine, "radxa-dragon-qcom8gen3");
    }
    strcpy(_sys_info.arch, "aarch64");

    _sys_info.phy_offset = QCOM8GEN3_RAM_BASE;

    uint64_t ram = _bi_valid ? _bi.ram_size : (4ULL * GB);
    if (ram < 256ULL * MB)
        ram = 4ULL * GB;

    _sys_info.total_phy_mem_size = ram;
    _sys_info.total_usable_mem_size = ram;
    if (_sys_info.total_usable_mem_size > MAX_USABLE_MEM_SIZE)
        _sys_info.total_usable_mem_size = MAX_USABLE_MEM_SIZE;

    _sys_info.mmio.phy_base = QCOM8GEN3_MMIO_PHY;
    _sys_info.mmio.size = QCOM8GEN3_MMIO_SIZE;
    if (_sys_info.mmio.size > MMIO_MAX_SIZE)
        _sys_info.mmio.size = MMIO_MAX_SIZE;

    /* Real DRAM top from the UEFI map, no artificial cap: the banks are
       discontiguous (a 16GB physical hole sits between them on the 16GB
       board), so the direct-map span must reach the highest real DRAM
       address, not phy_offset + RAM size. Only UEFI-approved DRAM inside
       the span is mapped (arch_map_allocable_pages) and published
       (kalloc_arch); total_usable_mem_size above carries the real RAM. */
    _sys_info.allocable_phy_mem_top = memory_ram_top();
    _sys_info.sys_dma.size = 0;      /* generic sizing in sys_info_config() */

#ifdef KERNEL_SMP
    _sys_info.cores = QCOM8GEN3_CORES;
#else
    _sys_info.cores = 1;
#endif

    _sys_info.vector_base = (ewokos_addr_t)&interrupt_table_start;

    /* Publish the firmware hand-off to user space (GOP framebuffer and
     * RAM-disk rootfs). */
    qcom8gen3_platform_data_t pd;
    memset(&pd, 0, sizeof(pd));
    pd.fb.phy_base = _bi.fb_addr;
    pd.fb.width = _bi.fb_width;
    pd.fb.height = _bi.fb_height;
    pd.fb.pitch = _bi.fb_pitch;
    pd.fb.bpp = _bi.fb_bpp;
    pd.fb.format = _bi.fb_format;
    /* ABI v1: bootinfo _pad_fb carries the verified scanout rotation; pass it
     * through so bsp_fb/displayd can render rotated portrait panels. */
    pd.fb._pad = _bi._pad_fb;
    pd.rd.phy_base = _bi.rd_base;
    pd.rd.size = (uint32_t)_bi.rd_size;
    pd.rd.flags = _bi.rd_flags;
    pd.rd.boot_source = _bi.boot_source;
    memcpy(_sys_info.platform_data, &pd,
            sizeof(pd) < PLATFORM_DATA_SIZE ? sizeof(pd) : PLATFORM_DATA_SIZE);

    if (qcom8gen3_ramdisk_size == 0)
        qcom8gen3_dbg_puts("qcom8gen3: no firmware rootfs, trying physical SD\n");
}

/*
 * The kernel VM keeps the low MMIO window at MMIO_BASE; the GIC lives in a
 * separate 16MB window 64MB above it, and the RAM-disk rootfs (when the
 * firmware put it outside the allocable direct map) is mapped at P2V().
 */
void arch_vm(page_dir_entry_t* vm) {
    map_pages_size(vm, MMIO_BASE + QCOM8GEN3_GIC_WIN_OFF, QCOM8GEN3_GIC_WIN_PHY,
            (uint32_t)QCOM8GEN3_GIC_WIN_SIZE, AP_RW_D, PTE_ATTR_DEV);

#if defined(KERNEL_SMP) && !defined(QCOM8GEN3_QEMU_TEST)
    /* Identity-map the PSCI CPU_SUSPEND resume trampoline page (PA == VA).
     * PSCI returns with the MMU off at the trampoline PA; it re-enables the
     * MMU while still fetching at that address, so the page must be valid as
     * both PA and VA.  The trampoline is 64K-aligned and fits one page. */
    {
        extern char qcom8gen3_cpu_resume_asm[];
        ewokos_addr_t tramp_pa = V2P((ewokos_addr_t)qcom8gen3_cpu_resume_asm);
        map_pages_size(vm, tramp_pa, tramp_pa, PAGE_SIZE,
                AP_RW_D, PTE_ATTR_WRBACK);
    }
#endif

#ifndef QCOM8GEN3_QEMU_TEST
    map_pages_size(vm, MMIO_BASE + QCOM8GEN3_SDCC_WIN_OFF, QCOM8GEN3_SDCC_WIN_PHY,
            (uint32_t)QCOM8GEN3_SDCC_WIN_SIZE, AP_RW_D, PTE_ATTR_DEV);
    map_pages_size(vm, MMIO_BASE + QCOM8GEN3_TLMM_WIN_OFF, QCOM8GEN3_TLMM_WIN_PHY,
            (uint32_t)QCOM8GEN3_TLMM_WIN_SIZE, AP_RW_D, PTE_ATTR_DEV);
    map_pages_size(vm, MMIO_BASE + QCOM8GEN3_RSC_WIN_OFF, QCOM8GEN3_RSC_WIN_PHY,
            (uint32_t)QCOM8GEN3_RSC_WIN_SIZE, AP_RW_D, PTE_ATTR_DEV);
    map_pages_size(vm, MMIO_BASE + QCOM8GEN3_CMD_DB_WIN_OFF, QCOM8GEN3_CMD_DB_WIN_PHY,
            (uint32_t)QCOM8GEN3_CMD_DB_WIN_SIZE, AP_RW_D, PTE_ATTR_DEV);
    map_pages_size(vm, MMIO_BASE + QCOM8GEN3_APPS_SMMU_OFF, QCOM8GEN3_APPS_SMMU_PHY,
            (uint32_t)QCOM8GEN3_APPS_SMMU_SIZE, AP_RW_D, PTE_ATTR_DEV);

    /*
     * Adreno 690 GPU complex (see hw_arch.h for the full physical layout
     * and Linux DT provenance).  Mapped as device memory; user space maps the
     * same windows with SYS_MEM_MAP (which yields PTE_ATTR_DEV, see
     * adreno_reg.c) and drives GMU / CP / SMMU registers without going
     * through the kernel for every poke.  SYS_MEM_MAP_NOCACHE is NOT used
     * here: it gives Normal-NC, which permits store merging / speculative
     * reads and is reserved for real-DRAM regions (framebuffer, ramdisk).
     * The mapping is installed unconditionally: on a QCOM8GEN3 board the
     * Adreno blocks are always present at these addresses; the driver layer
     * is what decides whether to actually bring the GPU up.
     *
     * The zap page is the exception: it is DRAM-backed firmware content
     * staged for the GPU, not registers, so it gets Normal-NC.
     */
    map_pages_size(vm, MMIO_BASE + QCOM8GEN3_GPU_WIN_OFF, QCOM8GEN3_GPU_WIN_PHY,
            (uint32_t)QCOM8GEN3_GPU_WIN_SIZE, AP_RW_D, PTE_ATTR_DEV);
    map_pages_size(vm, MMIO_BASE + QCOM8GEN3_GPU_PDC_WIN_OFF, QCOM8GEN3_GPU_PDC_WIN_PHY,
            (uint32_t)QCOM8GEN3_GPU_PDC_WIN_SIZE, AP_RW_D, PTE_ATTR_DEV);
    map_pages_size(vm, MMIO_BASE + QCOM8GEN3_GPU_ZAP_WIN_OFF, QCOM8GEN3_GPU_ZAP_PHY,
            PAGE_SIZE, AP_RW_D, PTE_ATTR_NOCACHE);
#endif

    if (qcom8gen3_ramdisk_size == 0)
        return;

    /* Must be mapped here: init_kernel_vm() installs this VM and the very
     * next step (load_kernel_config) reads /etc/kernel.conf from the
     * RAM-disk rootfs, long before init_allocable_mem() maps the heap. */
    map_pages(vm, P2V(qcom8gen3_ramdisk_base), qcom8gen3_ramdisk_base,
            qcom8gen3_ramdisk_base + qcom8gen3_ramdisk_size,
            AP_RW_D, PTE_ATTR_WRBACK);
}

int32_t arch_clone_proc_vm(page_dir_entry_t* vm, page_dir_entry_t* kernel_vm) {
    (void)vm;
    (void)kernel_vm;
    return 0;
}

/* Pools and the page allocator share every firmware/device exclusion. */
static uint32_t memory_exclusions(qcom8gen3_mem_range_t* ex) {
    uint32_t n = 0;
#define ADD_EXCL(b, s) do { \
        ewokos_addr_t _b = (b); \
        ewokos_addr_t _s = (s); \
        if (_s != 0 && n < (QCOM8GEN3_MAX_RESV + 8)) { \
            ex[n].base = _b; \
            ex[n].top = _s > UINT64_MAX - _b ? UINT64_MAX : _b + _s; \
            n++; \
        } \
    } while (0)

    /* sys_dma is a DMA-reachable range over general RAM, not a carve-out:
       its pages stay in the heap (see arch_dma_range), so they are NOT
       excluded here. Only firmware regions are punched out of the
       allocator. */
    if (qcom8gen3_ramdisk_size)
        ADD_EXCL(qcom8gen3_ramdisk_base, qcom8gen3_ramdisk_size);
    if (qcom8gen3_fb_size)
        ADD_EXCL(qcom8gen3_fb_base, qcom8gen3_fb_size);
    /* Kernel core: the bootinfo hand-off page (the UEFI memmap lives there)
     * plus image + page-table pool + bootstrap carve-out. The heap starts
     * above it (weak arch_allocable_phy_base), so these sit below
     * allocable_phy_mem_base; kept as defensive exclusions. */
    ADD_EXCL(QCOM8GEN3_BOOTINFO_PHYS, QCOM8GEN3_BOOTINFO_SIZE);
    ADD_EXCL(QCOM8GEN3_KERNEL_PHYS,
            V2P(KMALLOC_BOOT_END) - QCOM8GEN3_KERNEL_PHYS);
#ifndef QCOM8GEN3_QEMU_TEST
    /* Reserve the entire CPU page; never allocate its adjacent 8KB. */
    ADD_EXCL(QCOM8GEN3_GPU_ZAP_PHY, ALIGN_UP(QCOM8GEN3_GPU_ZAP_SIZE, PAGE_SIZE));
#endif
    if (_bi_valid) {
        for (uint32_t i = 0; i < _bi.resv_count &&
                i < QCOM8GEN3_MAX_RESV; i++)
            ADD_EXCL(_bi.resv[i].base, _bi.resv[i].size);
    }

#undef ADD_EXCL
    return n;
}

static int32_t memory_map_valid(void) {
    uint64_t bytes = (uint64_t)_bi.memmap_count * _bi.memmap_dsize;
    return _bi_valid && _bi.resv_count <= QCOM8GEN3_MAX_RESV &&
            _bi.memmap_count != 0 &&
            _bi.memmap_dsize >= sizeof(qcom8gen3_efi_memdesc_t) &&
            (_bi.memmap_dsize & 7) == 0 && (_bi.memmap_addr & 7) == 0 &&
            _bi.memmap_addr >= QCOM8GEN3_BOOTINFO_PHYS + 0x1000 &&
            _bi.memmap_addr < QCOM8GEN3_BOOTINFO_PHYS + QCOM8GEN3_BOOTINFO_SIZE &&
            bytes <= QCOM8GEN3_BOOTINFO_SIZE - 0x1000 &&
            bytes <= QCOM8GEN3_BOOTINFO_PHYS + QCOM8GEN3_BOOTINFO_SIZE - _bi.memmap_addr;
}

static int32_t usable_descriptor(uint32_t m, uint64_t* base, uint64_t* top) {
    const qcom8gen3_efi_memdesc_t* d = (const qcom8gen3_efi_memdesc_t*)P2V(
            _bi.memmap_addr + (uint64_t)m * _bi.memmap_dsize);
    if (!QCOM8GEN3_MEM_USABLE(d->type) || !d->pages ||
            d->pages > (UINT64_MAX - d->phys_start) / 4096ULL)
        return 0;
    *base = d->phys_start;
    *top = *base + d->pages * 4096ULL;
    return 1;
}

/* Highest real DRAM address in the UEFI map (every type except MMIO is
 * backed by DRAM, including firmware-reserved carveouts). Falls back to
 * the contiguous phy_offset + usable layout when no map was handed over
 * (QEMU direct-boot test). */
static uint64_t memory_ram_top(void) {
    uint64_t top = 0;
    if (memory_map_valid()) {
        for (uint32_t m = 0; m < _bi.memmap_count; m++) {
            const qcom8gen3_efi_memdesc_t* d =
                    (const qcom8gen3_efi_memdesc_t*)P2V(
                            _bi.memmap_addr + (uint64_t)m * _bi.memmap_dsize);
            if (d->type == 11 || d->type == 12) /* EfiMemoryMappedIO* */
                continue;
            if (d->phys_start < QCOM8GEN3_RAM_BASE ||
                    d->phys_start >= (1ULL << 40) || !d->pages ||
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

#ifndef QCOM8GEN3_QEMU_TEST
/* Direct map over a discontiguous DRAM layout: the allocable span contains
 * a 16GB physical hole between the two RAM banks. Mapping the hole as
 * normal cacheable memory would let CPU speculation touch non-existent
 * DRAM (bus error / SError), so map ONLY the UEFI-approved DRAM runs inside
 * the span and leave the hole unmapped. kalloc_arch() publishes pages from
 * the same filtered map, and the all-busy occupancy bitmap keeps contiguous
 * scans away from the never-added regions. */
int32_t arch_map_allocable_pages(page_dir_entry_t* vm) {
    if (!memory_map_valid())
        return -1;
    ewokos_addr_t base = _sys_info.allocable_phy_mem_base;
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
        if (map_pages(vm, P2V(db), db, dt, AP_RW_D, PTE_ATTR_WRBACK) != 0)
            return -1;
    }
    return 0;
}
#endif

static uint64_t find_memory_pool(uint32_t size) {
    qcom8gen3_mem_range_t ex[QCOM8GEN3_MAX_RESV + 8];
    uint32_t n = memory_exclusions(ex);
    uint64_t best = 0;
    uint64_t limit = _sys_info.allocable_phy_mem_top;
    /* Keep the pool within the 32-bit physical reach of board devices. */
    if (limit > (1ULL << 32))
        limit = 1ULL << 32;
    for (uint32_t m = 0; m < _bi.memmap_count; m++) {
        uint64_t base, top;
        if (!usable_descriptor(m, &base, &top))
            continue;
        /* UEFI splits physically continuous RAM by allocation/type. Join
         * touching reclaimable descriptors before looking for a large pool;
         * descriptor order is not guaranteed. Never bridge a physical gap. */
        top = qcom8gen3_pool_extend(top, _bi.memmap_count, usable_descriptor);
        if (base < _sys_info.allocable_phy_mem_base)
            base = _sys_info.allocable_phy_mem_base;
        if (top > limit)
            top = limit;
        uint64_t found = qcom8gen3_pool_candidate(base, top, size, PAGE_SIZE, ex, n);
        if (found && (!best || found < best))
            best = found;
    }
    return best;
}

/*
 * Kernel-core physical range [bootinfo, bootstrap end): the bootinfo hand-off
 * page plus image + page-table pool + bootstrap carve-out. The general heap
 * starts right above it (weak arch_allocable_phy_base = V2P(KMALLOC_BOOT_END)).
 * This range drives the honest kernel-core footprint reported as
 * sys_state.kernel_ram and the allocable-RAM counter clip.
 *
 * The 256MB firmware hand-off gap below the kernel is deliberately NOT
 * reclaimed: the live UEFI map shows it holds DSP firmware carveouts
 * (ADSP/SLPI/CDSP) and reserved regions, not dead RAM - handing it to the
 * page allocator fails boot. It stays a reserved prefix below the heap.
 */
void arch_kernel_core_range(ewokos_addr_t* base, ewokos_addr_t* top) {
    *base = QCOM8GEN3_BOOTINFO_PHYS;
    *top = V2P(KMALLOC_BOOT_END);
}

/*
 * Page-table pool sizing basis: only UEFI-approved DRAM runs are direct-mapped
 * (arch_map_allocable_pages), never the 16GB physical hole between the two
 * banks, so the L3 pool scales with real usable RAM rather than the 32GB
 * address span (which would waste ~8MB of tables on the never-mapped hole).
 */
ewokos_addr_t arch_allocable_pt_span(void) {
    return _sys_info.total_usable_mem_size;
}

/*
 * DMA-reachable physical range: all of DRAM. The Adreno SMMU identity map
 * covers [0, 64GB) with 40-bit output addresses and every GPU address
 * register is written lo+hi, so shm segments (GPU buffers, CPU-blitted
 * display canvases) can live above 4GB. The 32-bit masters - SDCC ADMA,
 * XHCI without AC64, the WLAN arenas, NVMe PRP, the DSI TX buffer - all draw
 * from sys_dma instead, which arch_reserve_memory_pools() keeps below 4GB.
 * The floor stays at allocable_phy_mem_base (a constraint over the general
 * heap, never the kernel core); firmware regions inside the window are
 * already kept out of the heap by kalloc_arch().
 */
void arch_dma_range(ewokos_addr_t* base, ewokos_addr_t* top) {
    *base = _sys_info.allocable_phy_mem_base;
    *top = _sys_info.allocable_phy_mem_top;
}

int32_t arch_relocate_dma_high(void) {
    /* Draw shm runs from above 4GB so the low bank stays one contiguous
     * region for the 32-bit masters' sys_dma. */
    return 1;
}

int32_t arch_reserve_memory_pools(void) {
#ifdef QCOM8GEN3_QEMU_TEST
    /* The QEMU direct-boot test has no UEFI handoff. */
    if (!_bi_valid)
        return 0;
#endif
    if (!memory_map_valid()) {
        kout_str("qcom8gen3: invalid UEFI memory map; refusing unsafe memory pools\n");
        halt();
    }
    /* sys_dma is a DMA-reachable range over general RAM that dma_alloc draws
       from dynamically - its pages stay in the heap. The BSP-managed layout
       (allocable_phy_mem_top) was published in sys_info_init_arch.
       Publish it here rather than letting sys_info_config() derive it from
       arch_dma_range(): that range now spans all of DRAM for the GPU, while
       dma_alloc callers (SDCC, XHCI, WLAN, NVMe, DSI) need 32-bit reach. */
    ewokos_addr_t dbase = ALIGN_UP(_sys_info.allocable_phy_mem_base, PAGE_SIZE);
    ewokos_addr_t dtop = _sys_info.allocable_phy_mem_top;
    if(dtop > (1ULL << 32))
        dtop = 1ULL << 32;
    dtop = ALIGN_DOWN(dtop, PAGE_SIZE);
    if(dtop > dbase) {
        _sys_info.sys_dma.phy_base = dbase;
        _sys_info.sys_dma.size = dtop - dbase;
        _sys_info.sys_dma.v_base = DMA_V_BASE;
    }
    return 1;
}

/* Only reclaim UEFI-approved RAM, excluding firmware regions. */
void kalloc_arch(void) {
    qcom8gen3_mem_range_t ex[QCOM8GEN3_MAX_RESV + 8];
    uint32_t n = memory_exclusions(ex);
    ewokos_addr_t base = _sys_info.allocable_phy_mem_base;
    ewokos_addr_t top = _sys_info.allocable_phy_mem_top;
    if (top <= base)
        return;

    /* insertion sort by base */
    for (uint32_t i = 1; i < n; i++) {
        qcom8gen3_mem_range_t key = ex[i];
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
            qcom8gen3_efi_memdesc_t* d = (qcom8gen3_efi_memdesc_t*)P2V(
                    _bi.memmap_addr + (uint64_t)m * _bi.memmap_dsize);
            if (!QCOM8GEN3_MEM_USABLE(d->type) || d->pages == 0)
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
