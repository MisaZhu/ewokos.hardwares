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
/* Kernel serial console decision, taken from the loader's UARTC LSR probe
 * (bootinfo serial_flags bit0).  Set in bootinfo_load() before the first
 * kout so a board with no wired debug UART never drives a dead peripheral. */
int orin_serial_on = 0;

uint64_t orin_ramdisk_base = 0;
uint64_t orin_ramdisk_size = 0;
uint32_t orin_ramdisk_flags = 0;
uint64_t orin_fb_base = 0;
uint64_t orin_fb_size = 0;

static orin_bootinfo_t _bi;
static int32_t _bi_valid = 0;

void arch_kernel_entry_early(void) {
#ifdef ORIN_WATCHDOG_TEST
    /* TEST-only: arm the SBSA watchdog as early as possible (MMU is on, boot
     * tables map the WDT frames; bss is not cleared yet so use locals only).
     * Single-stage: WOR = cntfrq/2 * timeout, WS1 reset at `timeout`.  A hang
     * anywhere after this point resets the board.  Removable (WATCHDOG=1). */
    volatile uint32_t* ctrl =
            (volatile uint32_t*)(MMIO_BASE + ORIN_WDT_CTRL_WIN_OFF);
    uint64_t cntfrq, cntvct, wor, wcv;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(cntfrq));
    __asm__ volatile("mrs %0, cntvct_el0" : "=r"(cntvct));
    if (cntfrq == 0)
        cntfrq = 31250000ULL;
    wor = (cntfrq / 2ULL) * ORIN_WDT_BOOT_TIMEOUT;
    wcv = cntvct + wor;
    ctrl[ORIN_WDT_WOR / 4] = (uint32_t)wor;
    ctrl[(ORIN_WDT_WOR + 4) / 4] = (uint32_t)(wor >> 32);
    ctrl[ORIN_WDT_WCV / 4] = (uint32_t)wcv;
    ctrl[(ORIN_WDT_WCV + 4) / 4] = (uint32_t)(wcv >> 32);
    __asm__ volatile("dsb sy" ::: "memory");
    ctrl[ORIN_WDT_WCS / 4] = ORIN_WDT_WCS_EN;
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

orin_bootinfo_t* orin_bootinfo(void) {
    return (orin_bootinfo_t*)(KERNEL_BASE +
            (ORIN_BOOTINFO_PHYS - ORIN_RAM_BASE));
}

static void bootinfo_load(void) {
    orin_bootinfo_t* src = orin_bootinfo();

    /* A v1 hand-off (older loader) is still accepted: only v2 carries the
     * core table and board flags, and both readers fall back on their own. */
    if (src->magic != ORIN_BOOTINFO_MAGIC || src->version == 0 ||
            src->version > ORIN_BOOTINFO_VERSION) {
        _bi_valid = 0;
        /* Bring-up robustness: a broken hand-off is exactly when diagnostics
         * matter most.  UARTC is always wired on the Orin Nano devkit (J14),
         * and every dbg wait is bounded, so default the console ON instead of
         * going silent.  A valid bootinfo still honours the loader's probe. */
        orin_serial_on = 1;
        return;
    }
    memcpy(&_bi, src, sizeof(_bi));
    _bi_valid = 1;

    orin_serial_on = (_bi.serial_flags & 1u) ? 1 : 0;
    orin_ramdisk_base = _bi.rd_base;
    orin_ramdisk_size = _bi.rd_size;
    orin_ramdisk_flags = _bi.rd_flags;
    orin_fb_base = _bi.fb_addr;
    orin_fb_size = (uint64_t)_bi.fb_pitch * _bi.fb_height;
    /* SYS_MEM_MAP_NOCACHE maps whole pages; round up so the heap exclusion
     * covers the final partial page too. */
    orin_fb_size = (orin_fb_size + PAGE_SIZE - 1) & ~(uint64_t)(PAGE_SIZE - 1);
    if (orin_fb_size > ORIN_FB_MAX_SIZE)
        orin_fb_size = ORIN_FB_MAX_SIZE;
}

void sys_info_init_arch(void) {
    memset(&_sys_info, 0, sizeof(sys_info_t));
    bootinfo_load();

    /* Publish the real board model from the firmware DTB (handed over by the
     * loader); fall back to the board default when there is no /model. */
    if (_bi_valid && _bi.model[0] != 0) {
        uint32_t i = 0;
        for (; i + 1 < sizeof(_sys_info.machine) && _bi.model[i]; i++)
            _sys_info.machine[i] = _bi.model[i];
        _sys_info.machine[i] = 0;
    } else {
        strcpy(_sys_info.machine, "jetson-orin-nano");
    }
    strcpy(_sys_info.arch, "aarch64");

    _sys_info.phy_offset = ORIN_RAM_BASE;

    uint64_t ram = _bi_valid ? _bi.ram_size : (8ULL * GB);
    if (ram < 256ULL * MB)
        ram = 8ULL * GB;

    _sys_info.total_phy_mem_size = ram;
    _sys_info.total_usable_mem_size = ram;
    if (_sys_info.total_usable_mem_size > ORIN_USABLE_LIMIT)
        _sys_info.total_usable_mem_size = ORIN_USABLE_LIMIT;
    if (_sys_info.total_usable_mem_size > MAX_USABLE_MEM_SIZE)
        _sys_info.total_usable_mem_size = MAX_USABLE_MEM_SIZE;

    _sys_info.mmio.phy_base = ORIN_MMIO_PHY;
    _sys_info.mmio.size = ORIN_MMIO_SIZE;
    if (_sys_info.mmio.size > MMIO_MAX_SIZE)
        _sys_info.mmio.size = MMIO_MAX_SIZE;

    _sys_info.allocable_phy_mem_top = _sys_info.phy_offset +
            _sys_info.total_usable_mem_size;
    _sys_info.sys_dma.size = 0;      /* generic sizing in sys_info_config() */

#ifdef KERNEL_SMP
    _sys_info.cores = orin_core_count();
#else
    _sys_info.cores = 1;
#endif

    _sys_info.vector_base = (ewokos_addr_t)&interrupt_table_start;

    /* Publish the firmware hand-off to user space (GOP framebuffer and
     * RAM-disk rootfs) using the shared qcom8gen3_platform_data_t layout so the
     * common init/sdfsd/uartd consume it unchanged. */
    qcom8gen3_platform_data_t pd;
    memset(&pd, 0, sizeof(pd));
    pd.fb.phy_base = _bi.fb_addr;
    pd.fb.width = _bi.fb_width;
    pd.fb.height = _bi.fb_height;
    pd.fb.pitch = _bi.fb_pitch;
    pd.fb.bpp = _bi.fb_bpp;
    pd.fb.format = _bi.fb_format;
    /* qcom8gen3_platform_data_t is exactly PLATFORM_DATA_SIZE, so the board
     * flags ride in the fb info's spare word: bit0 tells user space that the
     * loader handed over the firmware scan-out and no DCE modeset may run. */
    pd.fb._pad = (_bi.version >= 2) ? _bi.board_flags : 0;
    pd.rd.phy_base = _bi.rd_base;
    pd.rd.size = (uint32_t)_bi.rd_size;
    pd.rd.flags = _bi.rd_flags;
    pd.rd.boot_source = _bi.boot_source;
    memcpy(_sys_info.platform_data, &pd,
            sizeof(pd) < PLATFORM_DATA_SIZE ? sizeof(pd) : PLATFORM_DATA_SIZE);

    /* Bring-up banner: the first hardware boot is debugged entirely over
     * UARTC, so dump the hand-off the kernel actually received. */
    orin_dbg_puts("orin: model=");
    orin_dbg_puts(_sys_info.machine);
    orin_dbg_puts(" cores=");
    orin_dbg_dec(_sys_info.cores);
    orin_dbg_puts(" ram=");
    orin_dbg_dec(_sys_info.total_usable_mem_size / MB);
    orin_dbg_puts("MB serial=");
    orin_dbg_dec(orin_serial_on);
    orin_dbg_puts("\n");
    if (_bi_valid) {
        orin_dbg_puts("orin: bootinfo rd=");
        orin_dbg_hex(_bi.rd_base);
        orin_dbg_puts("/");
        orin_dbg_dec(_bi.rd_size / KB);
        orin_dbg_puts("KB flags=");
        orin_dbg_hex(_bi.rd_flags);
        orin_dbg_puts(" resv=");
        orin_dbg_dec(_bi.resv_count);
        orin_dbg_puts(" fb=");
        orin_dbg_hex(_bi.fb_addr);
        orin_dbg_puts("\n");
    } else {
        orin_dbg_puts("orin: WARNING bootinfo invalid (magic/version)\n");
    }

    if (orin_ramdisk_size == 0)
        orin_dbg_puts("orin: no firmware ramdisk published\n");
}

/*
 * The kernel VM keeps the AON MMIO window at MMIO_BASE (installed by the
 * generic kernel map); the GIC lives in a dedicated window above it, and
 * the RAM-disk rootfs is mapped at P2V() so the boot reader and the early
 * kernel-config load can reach it before the heap direct map exists.
 */
void arch_vm(page_dir_entry_t* vm) {
    map_pages_size(vm, MMIO_BASE + ORIN_GIC_WIN_OFF, ORIN_GIC_WIN_PHY,
            (uint32_t)ORIN_GIC_WIN_SIZE, AP_RW_D, PTE_ATTR_DEV);

    if (orin_ramdisk_size == 0)
        return;

    /* Must be mapped here: init_kernel_vm() installs this VM and the very
     * next step (load_kernel_config) reads /etc/kernel/kernel.conf from the
     * RAM-disk rootfs, long before init_allocable_mem() maps the heap. */
    map_pages(vm, P2V(orin_ramdisk_base), orin_ramdisk_base,
            orin_ramdisk_base + orin_ramdisk_size,
            AP_RW_D, PTE_ATTR_WRBACK);
}

int32_t arch_clone_proc_vm(page_dir_entry_t* vm, page_dir_entry_t* kernel_vm) {
    (void)vm;
    (void)kernel_vm;
    return 0;
}

/* Kernel-core physical range: the 64KB bootinfo page just below the image
 * plus the image, vsyscall/page tables and kmalloc bootstrap carve-out
 * through KMALLOC_BOOT_END.  The kernel loads at ORIN_KERNEL_PHYS
 * (0x80080000, RAM base + 512KB) and the weak arch_allocable_phy_base()
 * default places the heap immediately above this range, so the old prefix
 * layout is preserved.  The low 0x80000000..0x80070000 gap below bootinfo is
 * intentionally not reclaimed, matching Linux's first-512KB reservation. */
void arch_kernel_core_range(ewokos_addr_t* base, ewokos_addr_t* top) {
    *base = ORIN_BOOTINFO_PHYS;
    *top = V2P(KMALLOC_BOOT_END);
}

/* The page allocator excludes every firmware/device reservation. DMA and SHM
   pages remain in the general heap and are claimed on demand. */
#define ORIN_MAX_EXCL (ORIN_MAX_RESV + 8)
static uint32_t memory_exclusions(orin_mem_range_t* ex) {
    uint32_t n = 0;
#define ADD_EXCL(b, s) do { \
        ewokos_addr_t _b = (b); \
        ewokos_addr_t _s = (s); \
        if (_s != 0 && n < ORIN_MAX_EXCL) { \
            ex[n].base = _b; \
            ex[n].top = _s > UINT64_MAX - _b ? UINT64_MAX : _b + _s; \
            n++; \
        } \
    } while (0)

    /* sys_dma is a DMA-reachable range over general RAM, not a carve-out:
       its pages stay in the heap (see arch_dma_range), so they are NOT
       excluded from the allocator. */
    {
        ewokos_addr_t cb, ct;
        arch_kernel_core_range(&cb, &ct);
        if (ct > cb)
            ADD_EXCL(cb, ct - cb);
    }
    if (orin_ramdisk_size)
        ADD_EXCL(orin_ramdisk_base, orin_ramdisk_size);
    if (orin_fb_size)
        ADD_EXCL(orin_fb_base, orin_fb_size);
    /* RISK / EXPERIMENTAL: the loader resv[] list is no longer punched out.
     * Its ranges (UEFI Reserved / RuntimeServices / ACPI NVS) are reclaimed
     * as allocatable by map_reclaim_type() below and were board-tested
     * readable/writable.  Roll back by re-adding the resv[] exclusions here
     * and removing the extra types in map_reclaim_type(). */
    /* Firmware carveout allocated by MB1/BCT.  The 0xbe000000 TZDRAM
     * carveout is a hole in the UEFI memory map (and must also stay out of
     * the direct map so CPU speculation cannot touch it); touching it trips
     * the T234 SNOC/firewall.  The 0x267400000..0x26b400000 MB1 CPUBL
     * carveout is reported usable by UEFI and board-tested readable/writable
     * after ExitBootServices, so it stays allocatable. */
    ADD_EXCL(0x0be000000ULL, 0x04000000ULL);
    /* Top-tail reclaim hardening: these MB1 CO blocks above 0x26b5a0000 are
     * SNOC-firewalled (first-page read probes faulted with Carveout
     * Uncorrectable); the remaining tail blocks stay allocatable. */
    static const orin_mem_range_t tail_protected[] = {
        {0x026b900000ULL, 0x026ba00000ULL}, /* CO:27 */
        {0x026bc00000ULL, 0x026bd00000ULL}, /* CO:08 */
        {0x026bd00000ULL, 0x026be00000ULL}, /* CO:05 */
        {0x026be00000ULL, 0x026c000000ULL}, /* CO:23 */
        {0x026c000000ULL, 0x026c100000ULL}, /* CO:01 */
        {0x026c180000ULL, 0x026c400000ULL}, /* CO:19 */
        {0x026c400000ULL, 0x026c800000ULL}, /* CO:33 */
        {0x026d000000ULL, 0x026d800000ULL}, /* CO:06 */
        {0x026d800000ULL, 0x026e000000ULL}, /* CO:03 */
        {0x026e000000ULL, 0x0270000000ULL}, /* CO:35 */
        {0x0270000000ULL, 0x0272000000ULL}, /* CO:24 */
        {0x0274000000ULL, 0x0276000000ULL}, /* CO:20 */
        {0x0276000000ULL, 0x0277000000ULL}, /* CO:22 */
        {0x0277000000ULL, 0x0277800000ULL}, /* CO:02 */
        {0x0277800000ULL, 0x0277c00000ULL}, /* CO:07 */
        {0x0277c00000ULL, 0x0277e00000ULL}, /* CO:17 */
    };
    for (uint32_t i = 0; i < sizeof(tail_protected) / sizeof(tail_protected[0]); i++)
        ADD_EXCL(tail_protected[i].base, tail_protected[i].top - tail_protected[i].base);

#undef ADD_EXCL
    return n;
}

static int32_t memory_map_valid(void) {
    uint64_t bytes = (uint64_t)_bi.memmap_count * _bi.memmap_dsize;
    return _bi_valid && _bi.resv_count <= ORIN_MAX_RESV &&
            _bi.memmap_count != 0 &&
            _bi.memmap_dsize >= sizeof(orin_efi_memdesc_t) &&
            (_bi.memmap_dsize & 7) == 0 && (_bi.memmap_addr & 7) == 0 &&
            _bi.memmap_addr >= ORIN_BOOTINFO_PHYS + 0x1000 &&
            _bi.memmap_addr < ORIN_BOOTINFO_PHYS + ORIN_BOOTINFO_SIZE &&
            bytes <= ORIN_BOOTINFO_SIZE - 0x1000 &&
            bytes <= ORIN_BOOTINFO_PHYS + ORIN_BOOTINFO_SIZE - _bi.memmap_addr;
}

static int32_t usable_descriptor(uint32_t m, uint64_t* base, uint64_t* top) {
    const orin_efi_memdesc_t* d = (const orin_efi_memdesc_t*)P2V(
            _bi.memmap_addr + (uint64_t)m * _bi.memmap_dsize);
    if (!ORIN_MEM_USABLE(d->type) || !d->pages ||
            d->pages > (UINT64_MAX - d->phys_start) / 4096ULL)
        return 0;
    *base = d->phys_start;
    *top = *base + d->pages * 4096ULL;
    return 1;
}

/*
 * DMA-reachable physical range. Board devices (xHCI, DCE) do 32-bit DMA, so
 * dynamic DMA buffers must land below 4GB. The floor stays at the kernel
 * core top (a constraint over the general heap, never the kernel core);
 * firmware regions inside that window are already kept out of the heap by
 * kalloc_arch(). GA10B client allocations instead claim high
 * physically-contiguous runs with SYS_ALLOC_PHY_CONTIG.
 */
void arch_dma_range(ewokos_addr_t* base, ewokos_addr_t* top) {
    *base = V2P(KMALLOC_BOOT_END);
    *top = _sys_info.allocable_phy_mem_top;
    if(*top > (1ULL << 32))
        *top = (1ULL << 32);
}

int32_t arch_reserve_memory_pools(void) {
    if (!memory_map_valid()) {
        kout_str("orin: invalid UEFI memory map; refusing unsafe memory layout\n");
        halt();
    }
    /* DMA, SHM and GA10B client storage all claim contiguous runs from the
       general heap on demand; no fixed GPU carve-out is reserved at boot. */
    return 1;
}

/* Visit every UEFI-usable RAM span inside the allocable window, with the
 * firmware exclusions punched out. Both the kernel direct map and the page
 * allocator must use exactly these ranges: mapping a firewalled carveout as
 * cacheable lets CPU speculation trip the T234 SNOC RAS firewall. */
typedef int32_t (*alloc_range_fn)(ewokos_addr_t base, ewokos_addr_t top, void* ctx);

/* Emit only whole CPU pages of usable RAM: UEFI descriptors and exclusion
 * edges are 4K-aligned while the kernel granule is 16K.  Rounding inward
 * keeps a 16K page that partly overlaps a reserved/firewalled carveout out
 * of both the direct map and the page allocator. */
static int32_t walk_emit(alloc_range_fn fn, ewokos_addr_t base,
        ewokos_addr_t top, void* ctx) {
    base = ALIGN_UP(base, PAGE_SIZE);
    top = ALIGN_DOWN(top, PAGE_SIZE);
    if (top <= base)
        return 0;
    return fn(base, top, ctx);
}

static int32_t walk_emit_interval(alloc_range_fn fn, ewokos_addr_t range_base,
        ewokos_addr_t range_top, const orin_mem_range_t* ex, uint32_t n,
        void* ctx) {
    ewokos_addr_t cur = range_base;
    for (uint32_t i = 0; i < n; i++) {
        if (ex[i].top <= cur || ex[i].base >= range_top)
            continue;
        if (ex[i].base > cur) {
            if (walk_emit(fn, cur, ex[i].base, ctx) != 0)
                return -1;
        }
        if (ex[i].top > cur)
            cur = ex[i].top;
    }
    if (cur < range_top) {
        if (walk_emit(fn, cur, range_top, ctx) != 0)
            return -1;
    }
    return 0;
}

/* UEFI splits physically contiguous usable RAM across allocation/type
 * descriptors (e.g. BootServicesCode + BootServicesData + Conventional).
 * Coalesce those adjacent spans BEFORE inward 16K alignment, otherwise every
 * 4K-aligned descriptor seam creates a spurious sub-page hole and breaks
 * large contiguous runs. */
#define ORIN_MAX_WALK_SEGS 512
static orin_mem_range_t _walk_segs[ORIN_MAX_WALK_SEGS];
/*
 * RISK / EXPERIMENTAL: manage the top 128MiB below the DRAM top
 * (0x278000000..0x280000000).  This range is NOT UEFI-declared usable memory:
 *   - 0x27c000000..0x280000000 (64MiB) is UEFI EfiReservedMemoryType (m161),
 *     MB1 CO:28 "CPUBL-params" — UEFI/Linux reserve it for firmware;
 *   - 0x278000000..0x27c000000 (64MiB) is undeclared by UEFI, spanning the
 *     tail of MB1 CO:15 (30MiB) and all of CO:39 (34MiB), purpose not named
 *     by firmware logs.
 * Board tests show CPU read/write works (no SNOC firewall) and EwokOS boots
 * and services stay up, but firmware may still expect these CO regions on
 * other paths (device engines, warm reset, SC7/resume).  If GPU/display/audio/
 * camera or power-state tests fail, first suspect and exclude this window
 * (e.g. reduce ORIN_TOP_TAIL_WINDOW or drop the synthetic tail segment).
 */
#define ORIN_TOP_TAIL_WINDOW (128ULL * 1024ULL * 1024ULL)

/* Highest end of a UEFI-usable descriptor clipped to [base, top).  Used to
 * locate the tail above the last UEFI usable span that the experimental top
 * reclaim adds to the allocator. */
static ewokos_addr_t map_usable_end(ewokos_addr_t base, ewokos_addr_t top) {
    if (!memory_map_valid())
        return 0;
    ewokos_addr_t best = 0;
    for (uint32_t m = 0; m < _bi.memmap_count; m++) {
        const orin_efi_memdesc_t* d = (const orin_efi_memdesc_t*)P2V(
                _bi.memmap_addr + (uint64_t)m * _bi.memmap_dsize);
        if (!ORIN_MEM_USABLE(d->type) || d->pages == 0)
            continue;
        if (d->pages > UINT64_MAX / 4096ULL)
            continue;
        ewokos_addr_t b = d->phys_start;
        ewokos_addr_t e = b + d->pages * 4096ULL;
        if (e < b)
            continue;
        if (b < base)
            b = base;
        if (e > top)
            e = top;
        if (e > b && e > best)
            best = e;
    }
    return best;
}

/*
 * RISK / EXPERIMENTAL: reclaim board-tested non-usable UEFI descriptors as
 * well as normal usable memory:
 *   type 0  EfiReservedMemoryType (m7 33.44MiB, CO:50 2MiB, small blocks)
 *   type 5/6 EfiRuntimeServicesCode/Data (31.25MiB)
 *   type 10 EfiACPIMemoryNVS (64KiB)
 * These regions are outside UEFI-declared usable memory and violate UEFI
 * ownership conventions (RuntimeServices/Reserved are supposed to be left
 * alone), but CPU read/write scans and sample write/restore tests passed
 * without SNOC on the board.  If firmware, device-engine or power-state
 * regressions appear, remove the extra types here and re-add resv[]
 * exclusions in memory_exclusions() to restore standard UEFI behavior.
 */
static int map_reclaim_type(uint32_t type) {
    return ORIN_MEM_USABLE(type) ||
            type == 0 ||   /* EfiReservedMemoryType */
            type == 5 ||   /* EfiRuntimeServicesCode */
            type == 6 ||   /* EfiRuntimeServicesData */
            type == 10;    /* EfiACPIMemoryNVS */
}

static int32_t walk_alloc_ranges(alloc_range_fn fn, void* ctx) {
    ewokos_addr_t base = _sys_info.allocable_phy_mem_base;
    ewokos_addr_t top = _sys_info.allocable_phy_mem_top;
    if (top <= base)
        return 0;
    ewokos_addr_t usable_top = map_usable_end(base, top);
    ewokos_addr_t tail_base = usable_top;
    if (top > ORIN_TOP_TAIL_WINDOW) {
        ewokos_addr_t win_base = top - ORIN_TOP_TAIL_WINDOW;
        if (win_base > tail_base)
            tail_base = win_base;
    }
    orin_mem_range_t ex[ORIN_MAX_EXCL];
    uint32_t n = memory_exclusions(ex);

    /* insertion sort by base */
    for (uint32_t i = 1; i < n; i++) {
        orin_mem_range_t key = ex[i];
        int32_t j = (int32_t)i - 1;
        while (j >= 0 && ex[j].base > key.base) {
            ex[j + 1] = ex[j];
            j--;
        }
        ex[j + 1] = key;
    }

    int32_t map_valid = memory_map_valid();
    uint32_t ranges = map_valid ? _bi.memmap_count : 1;
    uint32_t segs = 0;
    for (uint32_t m = 0; m < ranges; m++) {
        ewokos_addr_t range_base = base;
        ewokos_addr_t range_top = top;

        if (map_valid) {
            orin_efi_memdesc_t* d = (orin_efi_memdesc_t*)P2V(
                    _bi.memmap_addr + (uint64_t)m * _bi.memmap_dsize);
            if (!map_reclaim_type(d->type) || d->pages == 0)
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

        if (segs >= ORIN_MAX_WALK_SEGS) {
            if (walk_emit_interval(fn, range_base, range_top, ex, n, ctx) != 0)
                return -1;
            continue;
        }
        _walk_segs[segs].base = range_base;
        _walk_segs[segs].top = range_top;
        segs++;
    }

    /* RISK / EXPERIMENTAL: publish the top-window tail [tail_base, top) as
     * allocatable even though it is outside the UEFI usable map.  Firewalled
     * MB1 CO blocks are already excluded via tail_protected[], but the
     * remaining CPUBL-params Reserved range (CO:28) and unnamed CO:15/CO:39
     * memory are firmware-owned by convention; see ORIN_TOP_TAIL_WINDOW. */
    if (map_valid && tail_base >= base && tail_base < top) {
        if (segs >= ORIN_MAX_WALK_SEGS) {
            if (walk_emit_interval(fn, tail_base, top, ex, n, ctx) != 0)
                return -1;
        } else {
            _walk_segs[segs].base = tail_base;
            _walk_segs[segs].top = top;
            segs++;
        }
    }

    /* sort usable spans, then coalesce touching/overlapping ones */
    for (uint32_t i = 1; i < segs; i++) {
        orin_mem_range_t key = _walk_segs[i];
        int32_t j = (int32_t)i - 1;
        while (j >= 0 && _walk_segs[j].base > key.base) {
            _walk_segs[j + 1] = _walk_segs[j];
            j--;
        }
        _walk_segs[j + 1] = key;
    }
    uint32_t merged = 0;
    for (uint32_t i = 0; i < segs; i++) {
        orin_mem_range_t s = _walk_segs[i];
        if (merged > 0 && s.base <= _walk_segs[merged - 1].top) {
            if (s.top > _walk_segs[merged - 1].top)
                _walk_segs[merged - 1].top = s.top;
        } else {
            _walk_segs[merged++] = s;
        }
    }
    for (uint32_t i = 0; i < merged; i++) {
        if (walk_emit_interval(fn, _walk_segs[i].base, _walk_segs[i].top,
                ex, n, ctx) != 0)
            return -1;
    }
    return 0;
}

static int32_t map_alloc_range(ewokos_addr_t base, ewokos_addr_t top, void* ctx) {
    page_dir_entry_t* vm = (page_dir_entry_t*)ctx;
    if (base >= top)
        return 0;
    return map_pages(vm, P2V(base), base, top, AP_RW_D, PTE_ATTR_WRBACK);
}

int32_t arch_map_allocable_pages(page_dir_entry_t* vm) {
    return walk_alloc_ranges(map_alloc_range, vm);
}

/* Reclaim UEFI-approved RAM, excluding firmware regions. */
static int32_t append_alloc_range(ewokos_addr_t base, ewokos_addr_t top, void* ctx) {
    (void)ctx;
    if (base < top)
        kalloc_append(P2V(base), P2V(top));
    return 0;
}

void kalloc_arch(void) {
    (void)walk_alloc_ranges(append_alloc_range, 0);
}
