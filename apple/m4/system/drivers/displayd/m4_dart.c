/* SPDX-License-Identifier: MIT */
/* Compact Apple t8110 DART user-space support for the display driver.
 * Reuses the bootloader/iBoot populated page tables (keep_pts) and adds
 * runtime mappings for RTKit/AFK buffers and the scanout framebuffer.
 */
#include "dart.h"
#include "iova.h"
#include "m4_plat.h"
#include "utils.h"

#define DART_PAGE       0x4000ULL
#define DART_PTE_VALID  (1ULL << 0)
#define DART_PTE_OFFSET_SHIFT 14
#define DART_PTE_OFFSET_MASK  (((1ULL << 28) - 1ULL) << 10)
#define DART_TCR_OFF    0x1000u
#define DART_TTBR_OFF   0x1400u
#define DART_TLB_CMD    0x80u
#define DART_PROTECT    0x200u
#define DART_ENABLE_STREAMS 0xc00u
#define DART_TCR_TRANSLATE_ENABLE (1u << 0)
#define DART_TCR_FOUR_LEVEL (1u << 3)
#define DART_TLB_V2 (1u << 15)
#define DART_TLB_BUSY   (1u << 31)

#define MAX_L2_CACHE 128

struct dart_dev {
    volatile u32* regs;
    u64 regs_phys;
    u32 sid;
    bool locked;
    bool keep;
    bool four_level;
    u32 version;
    u64 vm_base;
    u64 dva_base;
    u64 l1_phys[1];
    u64* l1[1];
    u32 extra_sids[32];
    u32 n_extra_sids;
    struct {
        u64 phys;
        u64* va;
    } l2[MAX_L2_CACHE];
    u32 l2_count;
};

static u64 dart_pte_addr(u64 paddr) {
    return ((paddr >> DART_PTE_OFFSET_SHIFT) << 10) & DART_PTE_OFFSET_MASK;
}

static u64 dart_pte_to_phys(u64 pte) {
    return ((pte & DART_PTE_OFFSET_MASK) >> 10) << DART_PTE_OFFSET_SHIFT;
}

static void dart_tlb_flush_sid(dart_dev_t* d, u32 sid) {
    dma_wmb();
    u32 cmd = (1u << 8) | (sid & 0xffu);
    if (d->version >= 0x0202u)
        cmd |= DART_TLB_V2;
    write32((uintptr_t)(d->regs) + DART_TLB_CMD, cmd);
    u64 deadline = timeout_calculate(10000); /* 10ms */
    while ((read32((uintptr_t)(d->regs) + DART_TLB_CMD) & DART_TLB_BUSY) != 0) {
        if (timeout_expired(deadline)) {
            printf("displayd: dart TLB flush timeout sid=%u\n", sid);
            break;
        }
    }
}

static void dart_tlb_flush(dart_dev_t* d) {
    dart_tlb_flush_sid(d, d->sid);
    for (u32 i = 0; i < d->n_extra_sids; i++)
        dart_tlb_flush_sid(d, d->extra_sids[i]);
}

static u64* dart_l2_va(dart_dev_t* d, u64 phys) {
    for (u32 i = 0; i < d->l2_count; i++)
        if (d->l2[i].phys == phys)
            return d->l2[i].va;
    if (d->l2_count >= MAX_L2_CACHE)
        return NULL;
    u64* va = (u64*)m4_map_ram_nc(phys, DART_PAGE);
    if (!va)
        return NULL;
    d->l2[d->l2_count].phys = phys;
    d->l2[d->l2_count].va = va;
    d->l2_count++;
    return va;
}

static u64* dart_l1_get(dart_dev_t* d) {
    return d->l1[0];
}

static u64* dart_get_l2(dart_dev_t* d, u32 l1_idx, bool alloc) {
    u64* l1 = dart_l1_get(d);
    if (!l1)
        return NULL;
    u64 entry = l1[l1_idx];
    if (entry & DART_PTE_VALID)
        return dart_l2_va(d, dart_pte_to_phys(entry));
    if (!alloc)
        return NULL;
    u64 phys = 0;
    u64* va = (u64*)m4_dma_alloc((u32)DART_PAGE, &phys);
    if (!va)
        return NULL;
    l1[l1_idx] = dart_pte_addr(phys) | DART_PTE_VALID;
    dma_wmb();
    if (d->l2_count < MAX_L2_CACHE) {
        d->l2[d->l2_count].phys = phys;
        d->l2[d->l2_count].va = va;
        d->l2_count++;
    }
    return va;
}

static u64* dart_get_subtable(dart_dev_t* d, u64* parent, u32 idx, bool alloc) {
    if (!parent || !d)
        return NULL;
    u64 entry = parent[idx];
    if (entry & DART_PTE_VALID)
        return dart_l2_va(d, dart_pte_to_phys(entry));
    if (!alloc)
        return NULL;
    u64 phys = 0;
    u64* va = (u64*)m4_dma_alloc((u32)DART_PAGE, &phys);
    if (!va)
        return NULL;
    memset(va, 0, DART_PAGE);
    parent[idx] = dart_pte_addr(phys) | DART_PTE_VALID;
    dma_wmb();
    if (d->l2_count < MAX_L2_CACHE) {
        d->l2[d->l2_count].phys = phys;
        d->l2[d->l2_count].va = va;
        d->l2_count++;
    }
    return va;
}

dart_dev_t* dart_init_adt(const char* path, int instance, int device, bool keep_pts) {
    (void)instance;
    u64 base = 0;
    u32 size = 0;
    if (!path)
        return NULL;
    if (strstr(path, "dart-dcpext1")) {
        base = 0x48a340000ULL;
        size = 0x20000;
    } else if (strstr(path, "dart-dispext1")) {
        base = 0x48a300000ULL;
        size = 0xc000;
    } else if (strstr(path, "dart-dcpext0")) {
        base = 0x286340000ULL;
        size = 0x20000;
    } else if (strstr(path, "dart-aop")) {
        base = 0x390f00000ULL;
        size = 0x4000;
    } else if (strstr(path, "dart-apcie2")) {
        base = 0x492000000ULL;
        size = 0x20000;
    } else if (strstr(path, "dart-sio")) {
        base = 0x3ad060000ULL;
        size = 0xc000;
    } else if (strstr(path, "dart-acio0")) {
        base = 0x401a80000ULL;
        size = 0x4000;
    } else if (strstr(path, "dart-acio1")) {
        base = 0x409a80000ULL;
        size = 0x4000;
    } else if (strstr(path, "dart-acio3")) {
        base = 0x419a80000ULL;
        size = 0x4000;
    } else if (strstr(path, "dart-dispext0")) {
        base = 0x286300000ULL;
        size = 0xc000;
    } else if (strstr(path, "dart-dcp")) {
        base = 0x30a340000ULL;
        size = 0x20000;
    } else if (strstr(path, "dart-disp0")) {
        base = 0x30a300000ULL;
        size = 0xc000;
    } else if (strstr(path, "dart-mtp")) {
        base = 0x394800000ULL;
        size = 0xc000;
    } else {
        printf("displayd: unknown dart path %s\n", path);
        return NULL;
    }
    dart_dev_t* d = calloc(1, sizeof(*d));
    if (!d)
        return NULL;
    d->regs_phys = base;
    d->regs = (volatile u32*)m4_map_mmio(base, size);
    if (!d->regs) {
        free(d);
        return NULL;
    }
    d->sid = (u32)device;
    d->keep = keep_pts;
    d->locked = (read32((uintptr_t)d->regs + DART_PROTECT) & 1u) != 0;
    u32 params3 = read32((uintptr_t)d->regs + 0x08u);
    u32 va_width = (u32)FIELD_GET(GENMASK(21, 16), params3);
    d->version = params3 & 0xffffu;
    d->four_level = !d->locked && va_width > 36u;

    /* Ensure stream enabled. */
    u32 enable_idx = (d->sid >> 5) * 4u;
    u32 bit = 1u << (d->sid & 31u);
    write32((uintptr_t)d->regs + DART_ENABLE_STREAMS + enable_idx,
            read32((uintptr_t)d->regs + DART_ENABLE_STREAMS + enable_idx) | bit);

    u32 ttbr = read32((uintptr_t)d->regs + DART_TTBR_OFF + d->sid * 4u);
    if (ttbr & 1u) {
        d->l1_phys[0] = (((u64)(ttbr >> 2) & 0x0fffffffu) << 14);
        d->l1[0] = (u64*)m4_map_ram_nc(d->l1_phys[0], DART_PAGE);
    } else {
        u64 phys = 0;
        d->l1[0] = (u64*)m4_dma_alloc((u32)DART_PAGE, &phys);
        if (d->l1[0]) {
            d->l1_phys[0] = phys;
            write32((uintptr_t)d->regs + DART_TTBR_OFF + d->sid * 4u,
                    1u | (u32)((phys >> 14) << 2));
            u32 want_tcr = DART_TCR_TRANSLATE_ENABLE |
                    (d->four_level ? DART_TCR_FOUR_LEVEL : 0u);
            u32 tcr = read32((uintptr_t)d->regs + DART_TCR_OFF + d->sid * 4u);
            if (tcr != want_tcr)
                write32((uintptr_t)d->regs + DART_TCR_OFF + d->sid * 4u, want_tcr);
        }
    }
    if (!d->l1[0]) {
        free(d);
        return NULL;
    }

    d->vm_base = 0x10000000000ULL;
    if (d->locked) {
        d->dva_base = d->vm_base & ~GENMASK(35, 0);
        d->vm_base &= (1ULL << 36) - 1ULL;
    }
    printf("displayd: dart %s sid=%u locked=%d four=%d ver=%04x ttbr=%08x l1=0x%lx vm=0x%lx dva=0x%lx\n",
            path, d->sid, d->locked, d->four_level, d->version, ttbr,
            d->l1_phys[0], d->vm_base, d->dva_base);
    dart_tlb_flush(d);
    return d;
}

dart_dev_t* dart_init(uintptr_t base, u8 device, bool keep_pts, enum dart_type_t type) {
    (void)base; (void)device; (void)keep_pts; (void)type;
    return NULL;
}
void dart_lock_adt(const char* path, int instance) { (void)path; (void)instance; }
dart_dev_t* dart_init_fdt(void* dt, u32 phandle, int device, bool keep_pts) {
    (void)dt; (void)phandle; (void)device; (void)keep_pts;
    return NULL;
}
int dart_setup_pt_region(dart_dev_t* dart, const char* path, int device, u64 vm_base) {
    (void)device;
    if (!dart || !dart->l1[0])
        return -1;
    if (!path)
        return -1;
    /*
     * Reuse the live L1 table from firmware, but allocate any missing L2
     * tables through the normal DMA allocator.  The old firmware layout also
     * reserved fixed physical pt-region windows for these tables; those
     * windows are not exposed in the runtime DT and can move with firmware.
     */
    u64 vmstart = vm_base >> (14 + 11);
    for (u64 index = 0; index < 2; index++) {
        u32 idx = (u32)((vmstart + index) & 0x7ff);
        if (dart->l1[0][idx] & DART_PTE_VALID)
            continue;
        u64 phys = 0;
        u64* l2 = (u64*)m4_dma_alloc((u32)DART_PAGE, &phys);
        if (!l2) {
            printf("displayd: dart %s cannot allocate L2 table\n", path);
            return -1;
        }
        memset(l2, 0, DART_PAGE);
        dart->l1[0][idx] = dart_pte_addr(phys) | DART_PTE_VALID;
        printf("displayd: dart %s L1[%u] -> L2 0x%lx\n", path, idx, phys);
    }
    dma_wmb();
    dart_tlb_flush(dart);
    return 0;
}
int dart_walk_fdt_mappings(void* dt, u32 phandle, u32 sid, dart_walk_cb cb, void* cookie) {
    (void)dt; (void)phandle; (void)sid; (void)cb; (void)cookie;
    return -1;
}

u64 dart_vm_base(dart_dev_t* dart) {
    return dart ? dart->vm_base : 0;
}

u64 dart_dva_base(dart_dev_t* dart) {
    return dart ? dart->dva_base : 0;
}

int dart_add_stream(dart_dev_t* dart, u32 sid) {
    if (!dart || !dart->l1[0] || sid >= 32 || dart->n_extra_sids >= 32)
        return -1;
    u32 ttbr = 1u | (u32)((dart->l1_phys[0] >> 14) << 2);
    write32((uintptr_t)dart->regs + DART_TTBR_OFF + sid * 4u, ttbr);
    write32((uintptr_t)dart->regs + DART_TCR_OFF + sid * 4u,
            DART_TCR_TRANSLATE_ENABLE |
            (dart->four_level ? DART_TCR_FOUR_LEVEL : 0u));
    u32 idx = (sid >> 5) * 4u;
    u32 bit = 1u << (sid & 31u);
    write32((uintptr_t)dart->regs + DART_ENABLE_STREAMS + idx,
            read32((uintptr_t)dart->regs + DART_ENABLE_STREAMS + idx) | bit);
    dart->extra_sids[dart->n_extra_sids++] = sid;
    dart_tlb_flush_sid(dart, sid);
    printf("displayd: dart stream %u attached (ttbr=%08x)\n", sid, ttbr);
    return 0;
}

static void* dart_translate_internal(dart_dev_t* dart, uintptr_t iova, int silent) {
    if (!dart || !dart->l1[0])
        return NULL;
    if (dart->four_level) {
        u32 i1 = (u32)((iova >> 36) & 0x7ff);
        u32 i2 = (u32)((iova >> 25) & 0x7ff);
        u32 i3 = (u32)((iova >> 14) & 0x7ff);
        u64* t2 = dart_get_subtable(dart, dart->l1[0], i1, false);
        if (!t2) {
            if (!silent)
                printf("displayd: dart 4l1 miss iova=0x%lx idx=%u\n", (u64)iova, i1);
            return NULL;
        }
        u64* t3 = dart_get_subtable(dart, t2, i2, false);
        if (!t3) {
            if (!silent)
                printf("displayd: dart 4l2 miss iova=0x%lx idx=%u:%u\n", (u64)iova, i1, i2);
            return NULL;
        }
        u64 pte = t3[i3];
        if (!(pte & DART_PTE_VALID)) {
            if (!silent)
                printf("displayd: dart 4l3 miss iova=0x%lx idx=%u:%u:%u\n",
                        (u64)iova, i1, i2, i3);
            return NULL;
        }
        u64 paddr = dart_pte_to_phys(pte) + (iova & (DART_PAGE - 1));
        return (void*)(uintptr_t)paddr;
    }
    u32 l1_idx = (u32)((iova >> 25) & 0x7ff);
    u64 l1e = dart->l1[0][l1_idx];
    if (!(l1e & DART_PTE_VALID)) {
        if (!silent)
            printf("displayd: dart l1 miss iova=0x%lx idx=%u\n", (u64)iova, l1_idx);
        return NULL;
    }
    u64 l2_phys = dart_pte_to_phys(l1e);
    u64* l2 = dart_l2_va(dart, l2_phys);
    if (!l2) {
        if (!silent)
            printf("displayd: dart l2 map fail 0x%lx\n", l2_phys);
        return NULL;
    }
    u32 l2_idx = (u32)((iova >> 14) & 0x7ff);
    u64 pte = l2[l2_idx];
    if (!(pte & DART_PTE_VALID)) {
        if (!silent)
            printf("displayd: dart l2 miss iova=0x%lx idx=%u:%u\n", (u64)iova, l1_idx, l2_idx);
        return NULL;
    }
    u64 paddr = dart_pte_to_phys(pte) + (iova & (DART_PAGE - 1));
    return (void*)(uintptr_t)paddr;
}

void* dart_translate(dart_dev_t* dart, uintptr_t iova) {
    return dart_translate_internal(dart, iova, 0);
}
void* dart_translate_silent(dart_dev_t* dart, uintptr_t iova) {
    return dart_translate_internal(dart, iova, 1);
}

u64 dart_search(dart_dev_t* dart, void* paddr) {
    if (!dart || !dart->l1[0])
        return DART_PTR_ERR;
    u64 want = (u64)(uintptr_t)paddr;
    for (u32 l1_idx = 0; l1_idx < 0x800; l1_idx++) {
        u64 l1e = dart->l1[0][l1_idx];
        if (!(l1e & DART_PTE_VALID))
            continue;
        u64* l2 = dart_l2_va(dart, dart_pte_to_phys(l1e));
        if (!l2)
            continue;
        for (u32 l2_idx = 0; l2_idx < 0x800; l2_idx++) {
            u64 pte = l2[l2_idx];
            if (!(pte & DART_PTE_VALID))
                continue;
            if (dart_pte_to_phys(pte) == want)
                return dart->dva_base | ((u64)l1_idx << 25) | ((u64)l2_idx << 14);
        }
    }
    return DART_PTR_ERR;
}

u64 dart_find_iova(dart_dev_t* dart, s64 start, size_t len) {
    if (!dart || start < 0 || (len % DART_PAGE) || (start % DART_PAGE))
        return (u64)-1;
    u64 base = (u64)start;
    u64 end = (base & ~((1ULL << 36) - 1ULL)) + (1ULL << 36);
    for (u64 iova = base; iova + len <= end; iova += DART_PAGE) {
        size_t free_run = 0;
        while (free_run < len && dart_translate_internal(dart, iova + free_run, 1) == NULL)
            free_run += DART_PAGE;
        if (free_run >= len)
            return iova;
        iova += free_run;
    }
    return (u64)-1;
}

static int dart_map_page(dart_dev_t* dart, u64 iova, u64 paddr, u32 flags) {
    u64* leaf;
    u32 leaf_idx;
    if (dart->four_level) {
        u32 i1 = (u32)((iova >> 36) & 0x7ff);
        u32 i2 = (u32)((iova >> 25) & 0x7ff);
        u64* t2 = dart_get_subtable(dart, dart->l1[0], i1, true);
        if (!t2) {
            printf("displayd: dart alloc 4l1 failed for iova 0x%lx\n", iova);
            return -1;
        }
        leaf = dart_get_subtable(dart, t2, i2, true);
        leaf_idx = (u32)((iova >> 14) & 0x7ff);
        if (!leaf) {
            printf("displayd: dart alloc 4l2 failed for iova 0x%lx\n", iova);
            return -1;
        }
    } else {
        u32 l1_idx = (u32)((iova >> 25) & 0x7ff);
        leaf = dart_get_l2(dart, l1_idx, true);
        leaf_idx = (u32)((iova >> 14) & 0x7ff);
        if (!leaf) {
            printf("displayd: dart alloc l2 failed for iova 0x%lx\n", iova);
            return -1;
        }
    }
    if (leaf[leaf_idx] & DART_PTE_VALID) {
        printf("displayd: dart iova 0x%lx already mapped (pte=0x%lx)\n",
                iova, leaf[leaf_idx]);
        return -1;
    }
    leaf[leaf_idx] = dart_pte_addr(paddr) | (0xfffULL << 40) |
                 DART_PTE_VALID | (u64)flags;
    dma_wmb();
    return 0;
}

int dart_map_flags(dart_dev_t* dart, uintptr_t iova, void* bfr, size_t len, u32 flags) {
    u64 paddr = (u64)(uintptr_t)bfr;
    if (!dart || (len % DART_PAGE) || (paddr % DART_PAGE) || (iova % DART_PAGE))
        return -1;
    for (size_t off = 0; off < len; off += DART_PAGE) {
        if (dart_map_page(dart, iova + off, paddr + off, flags) != 0) {
            for (size_t u = 0; u < off; u += DART_PAGE)
                dart_unmap(dart, iova + u, DART_PAGE);
            return -1;
        }
    }
    dart_tlb_flush(dart);
    return 0;
}

int dart_map(dart_dev_t* dart, uintptr_t iova, void* bfr, size_t len) {
    return dart_map_flags(dart, iova, bfr, len, 0);
}

void dart_unmap(dart_dev_t* dart, uintptr_t iova, size_t len) {
    if (!dart || (len % DART_PAGE) || (iova % DART_PAGE))
        return;
    for (size_t off = 0; off < len; off += DART_PAGE) {
        u64 cur = iova + off;
        u64* leaf = NULL;
        u32 leaf_idx;
        if (dart->four_level) {
            u64* t2 = dart_get_subtable(dart, dart->l1[0],
                    (u32)((cur >> 36) & 0x7ff), false);
            if (t2)
                leaf = dart_get_subtable(dart, t2,
                        (u32)((cur >> 25) & 0x7ff), false);
            leaf_idx = (u32)((cur >> 14) & 0x7ff);
        } else {
            leaf = dart_get_l2(dart, (u32)((cur >> 25) & 0x7ff), false);
            leaf_idx = (u32)((cur >> 14) & 0x7ff);
        }
        if (leaf)
            leaf[leaf_idx] = 0;
    }
    dart_tlb_flush(dart);
}

void dart_free_l2(dart_dev_t* dart, uintptr_t iova) {
    (void)dart; (void)iova;
}

void dart_shutdown(dart_dev_t* dart) {
    (void)dart;
}
void dart_release_handle(dart_dev_t* dart) {
    (void)dart;
}
