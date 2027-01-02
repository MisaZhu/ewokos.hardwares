#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <ewoksys/syscall.h>
#include <ewoksys/klog.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/dma.h>
#include <apple_m4_platform.h>
#include <agx/agx.h>
#include "agx_boot_blobs.h"
#include "agx_shaders_gen.h"
#include "agx_fs_shaders_gen.h"
#include "agx_kllm_shaders_gen.h"

#define AGX_SHADER_TOTAL (AGX_SHADER_COUNT + AGX_FS_SHADER_COUNT + AGX_KLLM_SHADER_COUNT)

/* Dynamically registered compute shaders (agx_shader_register, kuda m4 BSP):
 * ids continue after the static tables. Descs point into g_code_cpu, so a
 * registered shader owns its code slots for the driver's lifetime. */
#define AGX_DYN_SHADER_MAX 64u
static agx_shader_desc_t g_dyn_shaders[AGX_DYN_SHADER_MAX];
static char g_dyn_names[AGX_DYN_SHADER_MAX][64];
static uint64_t g_dyn_hashes[AGX_DYN_SHADER_MAX];
static uint32_t g_dyn_count;

static const agx_shader_desc_t *agx_shader_desc(uint32_t id)
{
    if (id < AGX_SHADER_COUNT)
        return &agx_shaders[id];
    id -= AGX_SHADER_COUNT;
    if (id < AGX_FS_SHADER_COUNT)
        return &agx_fs_shaders[id];
    id -= AGX_FS_SHADER_COUNT;
    if (id < AGX_KLLM_SHADER_COUNT)
        return &agx_kllm_shaders[id];
    id -= AGX_KLLM_SHADER_COUNT;
    if (id < g_dyn_count)
        return &g_dyn_shaders[id];
    return NULL;
}

#define AGX_PAGE 0x4000ULL
#define AGX_PAGE_MASK (AGX_PAGE - 1)
#define FW_VA_BASE 0xfffffc2000000000ULL
#define AGX_PTE_ADDR_MASK 0x000003ffffffc000ULL

#define PTE_BRANCH 3ULL
#define PTE_FW_SHARED_RW 0x00c000000000044bULL
#define PTE_FW_SHARED_RO 0x008000000000044bULL
#define PTE_FW_PRIVATE_RW 0x00c0000000000443ULL
#define PTE_GPU_SHARED_RW 0x00c0000000000c8bULL
#define PTE_GPU_SHARED_RO_EXEC 0x0080000000000c8bULL
#define PTE_GPU_SHARED_RO_NX 0x00c0000000000ccbULL

#define CJ_Q_VA 0xfffffc20c0600000ULL
#define CJ_PTRS_VA 0xfffffc20c0604000ULL
#define CJ_RING_VA 0xfffffc20c0608000ULL
#define CJ_STAMP_VA 0xfffffc20c060c000ULL
#define CJ_JOBS_VA 0xfffffc20c0610000ULL
#define CJ_CTX_VA 0xfffffc20c0614000ULL
#define CJ_WORK_BASE 0xfffffc20c0618000ULL
#define CJ_WORK_VA (CJ_WORK_BASE + 0x8000ULL)
#define CJ_MICROSEQ_VA (CJ_WORK_VA + 0x1000ULL)
#define CJ_NOTIFIER_VA (CJ_WORK_BASE + 0xc000ULL)
#define CJ_PRIV_PAGE (CJ_WORK_BASE + 0x10000ULL)
#define CJ_SUPPORT_VA 0xfffffc20c062c000ULL
#define CJ_AUX_VA 0xfffffc20c0630000ULL
#define CJ_ALIAS_BASE 0x7000600000ULL
#define CJ_DATA_VA 0x200000000ULL
#define CJ_CDM_VA 0x200100000ULL
#define AGX_CODE_VA 0x10000000000ULL
/* 2 MiB: the static 3D/FS/kllm shaders occupy ~448 KiB and the batched kllm
 * launch window ~49 KiB, leaving ~1.5 MiB for dynamic registrations — the
 * full 57-kernel ops.m4 set costs ~806 KiB (a 1 MiB region filled up after
 * 12 llm kernels and declined q4k_gemvr8s1 with LAUNCH_OUT_OF_RESOURCES). */
#define AGX_CODE_SIZE 0x200000U
#define AGX_DST_VA 0x3000000000ULL
#define AGX_SRC_VA 0x3010000000ULL
#define AGX_TMP_VA 0x3020000000ULL
#define AGX_VOUT_VA 0x3030000000ULL
#define AGX_FB_VA 0x3038000000ULL
#define AGX_DEPTH_VA 0x3040000000ULL
#define AGX_POS_VA 0x3048000000ULL
#define AGX_ATTR2_VA 0x3050000000ULL
#define AGX_TEX_VA 0x3058000000ULL
#define AGX_UNIFORM_VA 0x3060000000ULL
#define AGX_UNIFORM_X_VA 0x3070000000ULL
#define AGX_UNIFORM_R_VA 0x3078000000ULL
#define AGX_UNIFORM_C_VA 0x3080000000ULL
#define AGX_GEAR_VA 0x3068000000ULL
#define AGX_PARAMS_VA 0x3008000000ULL
#define AGX_BUF_MAX_SIZE 0x4000000U
#define CJ_ASID 4U
#define CJ_OUTER_RING_VA (BUNDLE_ADDRESS + 0x19240ULL)
#define CJ_OUTER_PROD_OFF 0x50U
#define CJ_OUTER_CONS_OFF 0xa0U
#define FW_EVENT_STATE_VA 0xfffffc200003f1c0ULL
#define FW_EVENT_RING_VA 0xfffffc200003f440ULL
#define FW_EVENT_COUNT 256U
#define CJ_KERNEL_DIR_VA 0x10b0000000ULL
#define CJ_KERNEL_DIR_SIZE 0x400000U
#define CJ_KERNEL_TABLE_VA (CJ_KERNEL_DIR_VA + CJ_KERNEL_DIR_SIZE + 0x8000ULL)
#define CJ_KERNEL_STATE_VA (CJ_KERNEL_TABLE_VA + 0x10000ULL + 0x8000ULL)
#define CJ_KERNEL_BUF_VA (CJ_KERNEL_STATE_VA + 0x20000ULL)
#define CJ_SAVE_VA 0x10b24c0000ULL
#define CJ_SCRATCH_VA 0x10b24c4000ULL
#define CJ_MARKER_VA 0x10b24e4000ULL
#define CJ_TRAMP_VA 0x10b24e8000ULL

#define TTBS_PHYS 0x103fffb8000ULL
#define PAGETABLES_PHYS 0x103fff78000ULL
#define PAGETABLES_SIZE 0x40000U
#define L2_PHYS 0x103fff74000ULL
#define HANDOFF_PHYS 0x103fff70000ULL
#define TTBS_VA 0x58000000ULL
#define PAGETABLES_VA 0x58100000ULL
#define L2_VA 0x58200000ULL
#define HANDOFF_VA 0x58300000ULL

static uint64_t g_ttbs_phys = TTBS_PHYS;
static uint64_t g_pagetables_phys = PAGETABLES_PHYS;
static uint32_t g_pagetables_size = PAGETABLES_SIZE;
static uint64_t g_l2_phys = L2_PHYS;
static uint64_t g_handoff_phys = HANDOFF_PHYS;

#define ROOT_ADDRESS (FW_VA_BASE + 0x00100000ULL)
#define BUNDLE_ADDRESS (FW_VA_BASE + 0xc04d8000ULL)
#define EXTRA0_VA (FW_VA_BASE + 0x0003eb00ULL)
#define REGION_A_VA (FW_VA_BASE + 0x00108000ULL)
#define REGION_C_VA (FW_VA_BASE + 0x000f8000ULL)
#define STATUS_A_VA (FW_VA_BASE + 0x0003f180ULL)
#define STATUS_B_VA (FW_VA_BASE + 0x00030000ULL)
#define CONTROL_DATA_VA (FW_VA_BASE + 0xc0528000ULL)
#define CONTROL_AUX_VA (FW_VA_BASE + 0x00148000ULL)
#define OPERAND_TABLE_VA 0x7000408000ULL
#define COMPUTE_STATS_VA (FW_VA_BASE + 0xc5008000ULL)
#define BOOT_QUEUE 0xfffffc20c0004980ULL
#define BOOT_POINTERS 0xfffffc20000150c0ULL
#define BOOT_RING 0xfffffc20c00150c0ULL
#define BOOT_JOBS 0xfffffc2000000030ULL
#define BOOT_CONTEXT 0xfffffc20c0508080ULL
#define BOOT_BARRIER 0xfffffc20c0520080ULL
#define BOOT_STAMP 0xfffffc2000138000ULL
#define SGX_PHYS_BASE 0x300000000ULL
#define SGX_CHANNEL_CONS_BASE 0x00d64000U
#define SGX_CHANNEL_PROD_BASE 0x00d60000U
#define ASC_A2I_CONTROL 0x8110U
#define ASC_I2A_CONTROL 0x8114U
#define ASC_A2I_SEND0 0x8800U
#define ASC_A2I_SEND1 0x8808U
#define ASC_I2A_RECV0 0x8830U
#define ASC_I2A_RECV1 0x8838U
#define MBOX_FULL (1u << 16)
#define MBOX_EMPTY (1u << 17)

typedef struct { uint64_t phys; uint8_t* va; uint32_t size; } mem_region_t;
static mem_region_t g_resv[16];
static int g_nresv;
static mem_region_t g_blk[256];
static int g_nblk;
static uint64_t g_fw_root, g_ctx_low[2], g_ctx_high[2];

static const struct { uint64_t va; uint32_t size; } g_heaps[18] = {
    {0xfffffc20c0020000ULL, 0x8c000}, {0xfffffc20c00b0000ULL, 0xc0000},
    {0xfffffc20c0178000ULL, 0x94000}, {0xfffffc20c0210000ULL, 0x84000},
    {0xfffffc20c0298000ULL, 0xac000}, {0xfffffc20c0348000ULL, 0x4000},
    {0xfffffc20c0350000ULL, 0x4000},  {0xfffffc20c0358000ULL, 0x8000},
    {0xfffffc20c0368000ULL, 0x8000},  {0xfffffc20c0378000ULL, 0xc000},
    {0xfffffc20c0388000ULL, 0x34000}, {0xfffffc20c03c0000ULL, 0xc4000},
    {0xfffffc20c0488000ULL, 0x34000}, {0xfffffc20c04c0000ULL, 0x10000},
    {0xfffffc20c0510000ULL, 0x4000},  {0xfffffc20c0530000ULL, 0x4000},
    {0xfffffc20c05e8000ULL, 0x4000},  {0xfffffc20c05ec000ULL, 0x4000},
};
static const uint64_t g_shared_pages[13] = {
    0xfffffc2000110000ULL, 0xfffffc2000118000ULL, 0xfffffc2000120000ULL,
    0xfffffc2000128000ULL, 0xfffffc2000130000ULL, 0xfffffc2000150000ULL,
    0xfffffc2000140000ULL, 0xfffffc20001b0000ULL, 0xfffffc20001c0000ULL,
    0xfffffc20001c4000ULL, 0xfffffc20001c8000ULL, 0xfffffc20001cc000ULL,
    0xfffffc20c0524000ULL,
};
static const uint32_t g_work_states[12][2] = {
    {0x00, 0x00}, {0x40, 0x20}, {0x80, 0x40}, {0x10, 0x08},
    {0x50, 0x28}, {0x90, 0x48}, {0x20, 0x10}, {0x60, 0x30},
    {0xa0, 0x50}, {0x30, 0x18}, {0x70, 0x38}, {0xb0, 0x58},
};

static inline void dsb_sy(void) { __asm__ volatile("dsb sy" ::: "memory"); }
static inline uint32_t r32(uint64_t b, uint32_t o) {
    return *(volatile uint32_t*)(uintptr_t)(b + o);
}
static inline void w32(uint64_t b, uint32_t o, uint32_t v) {
    *(volatile uint32_t*)(uintptr_t)(b + o) = v;
    dsb_sy();
}
static inline uint64_t r64(uint64_t b, uint32_t o) {
    return *(volatile uint64_t*)(uintptr_t)(b + o);
}
static inline void w64(uint64_t b, uint32_t o, uint64_t v) {
    *(volatile uint64_t*)(uintptr_t)(b + o) = v;
    dsb_sy();
}
static inline void mput16(uint8_t* p, uint16_t v) { memcpy(p, &v, 2); }
static inline void mput32(uint8_t* p, uint32_t v) { memcpy(p, &v, 4); }
static inline void mput64(uint8_t* p, uint64_t v) { memcpy(p, &v, 8); }

static void agx_build_helper_table(uint8_t* image, unsigned base, unsigned slots) {
    static const uint8_t terminal[0x10] = {
        0xf7,0x03,0xaa,0x00,0x8f,0x02,0x54,0x01,
        0x06,0x00,0x06,0x00,0x06,0x00,0x06,0x00,
    };
    for (unsigned i = 0; i < slots; i++) {
        uint8_t* r = image + base + i * 0x10;
        memset(r, 0, 0x10);
        r[0] = 0x0f;
        r[2] = 0x54;
        r[3] = (uint8_t)((slots - i) * 0x10);
        r[10] = r[12] = r[14] = 0x06;
    }
    memcpy(image + base + slots * 0x10, terminal, sizeof(terminal));
    memcpy(image + base + (slots + 1) * 0x10, terminal, sizeof(terminal));
}

static void agx_build_sentinel_const(uint8_t* out, unsigned slots) {
    memset(out, 0, 0x40);
    mput32(out, 0x0e);
    for (unsigned i = 0; i < slots; i++)
        mput16(out + 4 + i * 2, 0x0006);
}

static void agx_build_shared_header(uint8_t* code) {
    mput32(code, 0x340);
    for (unsigned off = 0x40; off < 0x340; off += 2)
        mput16(code + off, 0x0006);
    agx_build_helper_table(code, 0x100, 10);
    agx_build_helper_table(code, 0x200, 10);
}

static void agx_build_entry_block(uint8_t* blk, uint32_t entry_off, uint32_t main_off) {
    memset(blk, 0, 0xc0);
    mput32(blk, 0xc0);
    agx_build_sentinel_const(blk + 0x40, 30);
    uint8_t* br = blk + 0x80;
    int64_t disp = (int64_t)main_off - (int64_t)entry_off;
    br[0] = 0x0f;
    br[1] = 0x00;
    br[2] = 0x54;
    for (unsigned i = 0; i < 6; i++)
        br[3 + i] = (uint8_t)((uint64_t)disp >> (8 * i));
    mput32(br + 10, 0x0e);
}

static uint8_t* map_res(uint64_t va, uint64_t phys, uint32_t size) {
    ewokos_addr_t r = syscall3(SYS_MEM_MAP_NOCACHE, (ewokos_addr_t)va,
            (ewokos_addr_t)phys, (ewokos_addr_t)size);
    if (r != (ewokos_addr_t)va) {
        klog("agx: map res 0x%llx failed\n", (unsigned long long)phys);
        return NULL;
    }
    g_resv[g_nresv].phys = phys;
    g_resv[g_nresv].va = (uint8_t*)(uintptr_t)va;
    g_resv[g_nresv].size = size;
    g_nresv++;
    return (uint8_t*)(uintptr_t)va;
}

static uint8_t* map_res_dev(uint64_t va, uint64_t phys, uint32_t size) {
    ewokos_addr_t r = syscall3(SYS_MEM_MAP, (ewokos_addr_t)va,
            (ewokos_addr_t)phys, (ewokos_addr_t)size);
    if (r != (ewokos_addr_t)va) {
        klog("agx: map res dev 0x%llx failed\n", (unsigned long long)phys);
        return NULL;
    }
    g_resv[g_nresv].phys = phys;
    g_resv[g_nresv].va = (uint8_t*)(uintptr_t)va;
    g_resv[g_nresv].size = size;
    g_nresv++;
    return (uint8_t*)(uintptr_t)va;
}

static uint8_t* phys_to_va(uint64_t pa) {
    for (int i = 0; i < g_nresv; i++)
        if (pa >= g_resv[i].phys && pa < g_resv[i].phys + g_resv[i].size)
            return g_resv[i].va + (pa - g_resv[i].phys);
    for (int i = 0; i < g_nblk; i++)
        if (pa >= g_blk[i].phys && pa < g_blk[i].phys + g_blk[i].size)
            return g_blk[i].va + (pa - g_blk[i].phys);
    return NULL;
}

static uint64_t agx_alloc(uint32_t size, uint8_t** va_out) {
    uint32_t sz = (uint32_t)((size + AGX_PAGE_MASK) & ~AGX_PAGE_MASK);
    ewokos_addr_t va = dma_alloc(sz);
    if (va == 0) {
        klog("agx: dma_alloc 0x%x failed\n", sz);
        return 0;
    }
    ewokos_addr_t pa = dma_phy_addr(va);
    if (pa == 0 || (pa & AGX_PAGE_MASK) || (pa & ~AGX_PTE_ADDR_MASK)) {
        klog("agx: bad dma pa 0x%llx size 0x%x\n", (unsigned long long)pa, sz);
        return 0;
    }
    memset((void*)(uintptr_t)va, 0, sz);
    dsb_sy();
    if (g_nblk >= (int)(sizeof(g_blk) / sizeof(g_blk[0]))) {
        klog("agx: too many dma blocks\n");
        return 0;
    }
    g_blk[g_nblk].phys = pa;
    g_blk[g_nblk].va = (uint8_t*)(uintptr_t)va;
    g_blk[g_nblk].size = sz;
    g_nblk++;
    if (va_out)
        *va_out = (uint8_t*)(uintptr_t)va;
    return pa;
}

static int agx_tlbi(void) {
    ewokos_addr_t r = syscall3(SYS_PLATFORM_CTL, 2, 0, 0);
    if (r != 0)
        klog("agx: tlbi syscall failed %lld\n", (long long)r);
    return r == 0 ? 0 : -1;
}

static int agx_tlbi_asid(uint32_t asid) {
    ewokos_addr_t r = syscall3(SYS_PLATFORM_CTL, 3, asid, 0);
    if (r != 0)
        klog("agx: tlbi asid failed %lld\n", (long long)r);
    return r == 0 ? 0 : -1;
}

static int uat_idx(uint64_t va, int fw, uint32_t* l0, uint32_t* l1, uint32_t* l2) {
    if (fw) {
        uint64_t low_mask = (1ULL << 42) - 1;
        uint64_t high_base = ~low_mask;
        if (va < high_base || (va & AGX_PAGE_MASK))
            return -1;
        va &= low_mask;
    } else if (va >= (1ULL << 42) || (va & AGX_PAGE_MASK)) {
        return -1;
    }
    *l0 = (uint32_t)((va >> 36) & 63);
    *l1 = (uint32_t)((va >> 25) & 2047);
    *l2 = (uint32_t)((va >> 14) & 2047);
    return 0;
}

static uint64_t rd64_pa(uint64_t pa) {
    uint8_t* p = phys_to_va(pa);
    return p ? *(volatile uint64_t*)p : 0;
}

static int wr64_pa(uint64_t pa, uint64_t v) {
    uint8_t* p = phys_to_va(pa);
    if (!p)
        return -1;
    *(volatile uint64_t*)p = v;
    return 0;
}

static uint64_t walk_or_alloc_l2(uint64_t root, uint32_t l0, uint32_t l1, uint32_t l2) {
    uint64_t l0s = root + (uint64_t)l0 * 8;
    uint64_t e0 = rd64_pa(l0s);
    uint64_t l1p;
    if ((e0 & PTE_BRANCH) == PTE_BRANCH) {
        l1p = e0 & AGX_PTE_ADDR_MASK;
    } else {
        l1p = agx_alloc(AGX_PAGE, NULL);
        if (!l1p || wr64_pa(l0s, l1p | PTE_BRANCH))
            return 0;
    }
    uint64_t l1s = l1p + (uint64_t)l1 * 8;
    uint64_t e1 = rd64_pa(l1s);
    uint64_t l2p;
    if ((e1 & PTE_BRANCH) == PTE_BRANCH) {
        l2p = e1 & AGX_PTE_ADDR_MASK;
    } else {
        l2p = agx_alloc(AGX_PAGE, NULL);
        if (!l2p || wr64_pa(l1s, l2p | PTE_BRANCH))
            return 0;
    }
    (void)l2;
    return l2p;
}

static int agx_translate(uint64_t root, int fw, uint64_t va, uint64_t* pa_out) {
    uint32_t l0, l1, l2;
    uint64_t page_va = va & ~AGX_PAGE_MASK;
    if (uat_idx(page_va, fw, &l0, &l1, &l2) != 0) {
        klog("agx: uat_idx fail va=0x%llx\n", (unsigned long long)va);
        return -1;
    }
    uint64_t l0s = root + (uint64_t)l0 * 8;
    uint64_t e0 = rd64_pa(l0s);
    if ((e0 & PTE_BRANCH) != PTE_BRANCH) {
        klog("agx: tr e0 fail va=0x%llx l0s=0x%llx e0=0x%llx\n",
                (unsigned long long)va, (unsigned long long)l0s, (unsigned long long)e0);
        return -1;
    }
    uint64_t l1s = (e0 & AGX_PTE_ADDR_MASK) + (uint64_t)l1 * 8;
    uint64_t e1 = rd64_pa(l1s);
    if ((e1 & PTE_BRANCH) != PTE_BRANCH) {
        klog("agx: tr e1 fail va=0x%llx l1s=0x%llx e1=0x%llx\n",
                (unsigned long long)va, (unsigned long long)l1s, (unsigned long long)e1);
        return -1;
    }
    uint64_t l2s = (e1 & AGX_PTE_ADDR_MASK) + (uint64_t)l2 * 8;
    uint64_t e2 = rd64_pa(l2s);
    if (!(e2 & 1)) {
        klog("agx: translate fail va=0x%llx l0s=0x%llx e0=0x%llx l1s=0x%llx e1=0x%llx l2s=0x%llx e2=0x%llx\n",
                (unsigned long long)va, (unsigned long long)l0s, (unsigned long long)e0,
                (unsigned long long)l1s, (unsigned long long)e1,
                (unsigned long long)l2s, (unsigned long long)e2);
        return -1;
    }
    *pa_out = (e2 & AGX_PTE_ADDR_MASK) | (va & AGX_PAGE_MASK);
    return 0;
}

static int map_range(uint64_t root, int fw, uint64_t va, uint64_t phys,
        uint64_t len, uint64_t flags, int overwrite) {
    if ((va & AGX_PAGE_MASK) || (phys & AGX_PAGE_MASK) || (len & AGX_PAGE_MASK))
        return -1;
    while (len > 0) {
        uint32_t l0, l1, l2;
        if (uat_idx(va, fw, &l0, &l1, &l2) != 0)
            return -1;
        uint64_t l2p = walk_or_alloc_l2(root, l0, l1, l2);
        if (!l2p)
            return -1;
        uint64_t slot = l2p + (uint64_t)l2 * 8;
        if (!overwrite && (rd64_pa(slot) & 1))
            return -1;
        if (wr64_pa(slot, (phys & AGX_PTE_ADDR_MASK) | flags))
            return -1;
        va += AGX_PAGE;
        phys += AGX_PAGE;
        len -= AGX_PAGE;
    }
    return 0;
}

static int map_fw_range(uint64_t va, uint64_t phys, uint64_t len, uint64_t flags, int overwrite) {
    return map_range(g_fw_root, 1, va, phys, len, flags, overwrite);
}
static int map_ctx_range(int slot, uint64_t va, uint64_t phys, uint64_t len, uint64_t flags, int overwrite) {
    return map_range(g_ctx_low[slot], 0, va, phys, len, flags, overwrite);
}

static int write_fw_bytes(uint64_t va, const void* src, uint32_t len) {
    const uint8_t* s = (const uint8_t*)src;
    uint32_t off = 0;
    while (off < len) {
        uint32_t chunk = (uint32_t)(AGX_PAGE - ((va + off) & AGX_PAGE_MASK));
        if (chunk > len - off)
            chunk = len - off;
        uint64_t pa;
        if (agx_translate(g_fw_root, 1, va + off, &pa) != 0)
            return -1;
        uint8_t* p = phys_to_va(pa);
        if (!p) {
            klog("agx: phys_to_va fail pa=0x%llx va=0x%llx\n",
                    (unsigned long long)pa, (unsigned long long)(va + off));
            return -1;
        }
        memcpy(p, s + off, chunk);
        off += chunk;
    }
    dsb_sy();
    return 0;
}

static int write_ctx_bytes(int slot, uint64_t va, const void* src, uint32_t len) {
    const uint8_t* s = (const uint8_t*)src;
    uint32_t off = 0;
    while (off < len) {
        uint32_t chunk = (uint32_t)(AGX_PAGE - ((va + off) & AGX_PAGE_MASK));
        if (chunk > len - off)
            chunk = len - off;
        uint64_t pa;
        if (agx_translate(g_ctx_low[slot], 0, va + off, &pa) != 0)
            return -1;
        uint8_t* p = phys_to_va(pa);
        if (!p) {
            klog("agx: phys_to_va fail pa=0x%llx va=0x%llx\n",
                    (unsigned long long)pa, (unsigned long long)(va + off));
            return -1;
        }
        memcpy(p, s + off, chunk);
        off += chunk;
    }
    dsb_sy();
    return 0;
}

static int write_fw_u32(uint64_t va, uint32_t v) {
    uint64_t pa;
    if (agx_translate(g_fw_root, 1, va, &pa) != 0)
        return -1;
    uint8_t* p = phys_to_va(pa);
    if (!p) {
        klog("agx: w32 phys_to_va fail pa=0x%llx va=0x%llx\n",
                (unsigned long long)pa, (unsigned long long)va);
        return -1;
    }
    *(volatile uint32_t*)p = v;
    dsb_sy();
    return 0;
}
static int write_fw_u64(uint64_t va, uint64_t v) {
    uint64_t pa;
    if (agx_translate(g_fw_root, 1, va, &pa) != 0)
        return -1;
    uint8_t* p = phys_to_va(pa);
    if (!p) return -1;
    *(volatile uint64_t*)p = v;
    dsb_sy();
    return 0;
}
static uint32_t read_fw_u32(uint64_t va) {
    uint64_t pa;
    if (agx_translate(g_fw_root, 1, va, &pa) != 0)
        return 0xffffffffu;
    uint8_t* p = phys_to_va(pa);
    return p ? *(volatile uint32_t*)p : 0xffffffffu;
}

static int alloc_and_map_fw(uint64_t va, uint32_t size, uint64_t flags) {
    uint8_t* v = NULL;
    uint64_t pa = agx_alloc(size, &v);
    if (!pa)
        return -1;
    if (map_fw_range(va, pa, (size + AGX_PAGE_MASK) & ~AGX_PAGE_MASK, flags, 0) != 0) {
        klog("agx: map fw 0x%llx size 0x%x failed\n", (unsigned long long)va, size);
        return -1;
    }
    return 0;
}

static int alloc_and_map_ctx(int slot, uint64_t va, uint32_t size, uint64_t flags) {
    uint8_t* v = NULL;
    uint64_t pa = agx_alloc(size, &v);
    if (!pa)
        return -1;
    if (map_ctx_range(slot, va, pa, (size + AGX_PAGE_MASK) & ~AGX_PAGE_MASK, flags, 0) != 0) {
        klog("agx: map ctx%d 0x%llx size 0x%x failed\n", slot,
                (unsigned long long)va, size);
        return -1;
    }
    return 0;
}

static int alias_fw_to_ctx(int slot, uint64_t low_va, uint64_t high_va,
        uint32_t len, uint64_t flags) {
    for (uint32_t off = 0; off < len; off += (uint32_t)AGX_PAGE) {
        uint64_t pa;
        if (agx_translate(g_fw_root, 1, high_va + off, &pa) != 0)
            return -1;
        if (map_ctx_range(slot, low_va + off, pa & ~AGX_PAGE_MASK, AGX_PAGE, flags, 1) != 0)
            return -1;
    }
    return 0;
}

static int publish_ctx(int slot, uint64_t high_root) {
    uint64_t at = g_ttbs_phys + (uint64_t)slot * 16;
    if (wr64_pa(at, 0) || wr64_pa(at + 8, 0))
        return -1;
    agx_tlbi();
    uint64_t tag = ((uint64_t)slot << 48) | 1;
    if (wr64_pa(at, (g_ctx_low[slot] & AGX_PTE_ADDR_MASK) | tag) ||
            wr64_pa(at + 8, (high_root & AGX_PTE_ADDR_MASK) | tag))
        return -1;
    agx_tlbi();
    return 0;
}

static int mbox_send(uint64_t asc, uint64_t msg0, uint32_t ep) {
    for (int i = 0; i < 200000; i++) {
        if (!(r32(asc, ASC_A2I_CONTROL) & MBOX_FULL))
            break;
        if (i == 199999) {
            klog("agx: mbox full\n");
            return -1;
        }
        usleep(1);
    }
    w64(asc, ASC_A2I_SEND0, msg0);
    w64(asc, ASC_A2I_SEND1, ep);
    return 0;
}

static void agx_mbox_service(uint64_t asc) {
    static int logged;
    for (int n = 0; n < 32; n++) {
        if (r32(asc, ASC_I2A_CONTROL) & MBOX_EMPTY)
            break;
        uint64_t m = r64(asc, ASC_I2A_RECV0);
        uint32_t ep = (uint32_t)r64(asc, ASC_I2A_RECV1);
        uint32_t type = (uint32_t)((m >> 52) & 0xff);
        if (ep == 0) {
            if (type != 7 && type != 0xb && type != 1 && type != 8 && logged < 8) {
                klog("agx: mgmt msg 0x%llx type=%u\n", (unsigned long long)m, type);
                logged++;
            }
        } else if (type == 1) {
            uint32_t pages = (uint32_t)((m >> 44) & 0xff);
            uint64_t iova = m & ((1ULL << 44) - 1);
            if (iova && ep != 1)
                klog("agx: buf req ep=0x%x pages=%u iova=0x%llx\n", ep, pages,
                        (unsigned long long)iova);
            if (iova) {
                if (ep == 1)
                    mbox_send(asc, m, ep);
            } else {
                uint64_t reply = (1ULL << 52) | ((uint64_t)pages << 44);
                mbox_send(asc, reply, ep);
            }
        } else if (ep == 0x20 && (type == 0x42 || type == 4)) {
            /* firmware notify */
        } else if (type == 8 || type == 0xc || (ep == 2 && type == 5)) {
            mbox_send(asc, m, ep);
        } else if (logged < 12) {
            klog("agx: app msg ep=0x%x type=%u msg=0x%llx\n", ep, type,
                    (unsigned long long)m);
            logged++;
        }
    }
}

static uint32_t opening_operand_page(uint32_t index) {
    return 0x7000420000U + (index / 512u) * 0x208000u + (index % 512u) * 0x1000u;
}

static uint32_t agx_fdt_be32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}

static uint64_t agx_fdt_be64(const uint8_t* p) {
    return ((uint64_t)agx_fdt_be32(p) << 32) | agx_fdt_be32(p + 4);
}

static void agx_load_uat_from_dt(void) {
    static int done;
    if (done)
        return;
    done = 1;
    const uint64_t BI_VA = 0x58400000ULL;
    const uint64_t DT_VA = 0x58500000ULL;
    ewokos_addr_t r = syscall3(SYS_MEM_MAP_NOCACHE, (ewokos_addr_t)BI_VA,
            (ewokos_addr_t)APPLE_M4_BOOTINFO_PHYS, 0x10000);
    if (r != (ewokos_addr_t)BI_VA)
        return;
    const apple_m4_bootinfo_t* bi = (const apple_m4_bootinfo_t*)(uintptr_t)BI_VA;
    if (bi->magic != APPLE_M4_BOOTINFO_MAGIC || !bi->dtb_addr || bi->dtb_size < 40)
        return;
    uint32_t map_size = ((uint32_t)bi->dtb_size + 0x3fffu) & ~0x3fffu;
    r = syscall3(SYS_MEM_MAP_NOCACHE, (ewokos_addr_t)DT_VA,
            (ewokos_addr_t)bi->dtb_addr, map_size);
    if (r != (ewokos_addr_t)DT_VA)
        return;
    const uint8_t* fdt = (const uint8_t*)(uintptr_t)DT_VA;
    if (agx_fdt_be32(fdt) != 0xd00dfeedu)
        return;
    uint32_t total = agx_fdt_be32(fdt + 4);
    uint32_t off_struct = agx_fdt_be32(fdt + 8);
    uint32_t off_strings = agx_fdt_be32(fdt + 12);
    uint32_t size_strings = agx_fdt_be32(fdt + 32);
    if (total > map_size || total < 40 || off_struct >= total ||
            off_strings > total || size_strings > total - off_strings)
        return;
    struct {
        const char* name;
        int have_reg;
        uint64_t base;
        uint64_t size;
    } stack[16];
    int depth = 0;
    const uint8_t* p = fdt + off_struct;
    const uint8_t* end = fdt + total;
    while (p + 4 <= end) {
        uint32_t tok = agx_fdt_be32(p);
        p += 4;
        if (tok == 1) {
            if (depth >= (int)(sizeof(stack) / sizeof(stack[0])))
                break;
            const char* name = (const char*)p;
            size_t nlen = 0;
            while (p + nlen < end && name[nlen])
                nlen++;
            if (p + nlen >= end)
                break;
            p += (nlen + 1 + 3) & ~3u;
            stack[depth].name = name;
            stack[depth].have_reg = 0;
            stack[depth].base = 0;
            stack[depth].size = 0;
            depth++;
        } else if (tok == 2) {
            if (depth > 0) {
                depth--;
                if (stack[depth].have_reg) {
                    if (!strncmp(stack[depth].name, "uat-ttbs", 8))
                        g_ttbs_phys = stack[depth].base;
                    else if (!strncmp(stack[depth].name, "uat-pagetables", 14)) {
                        g_pagetables_phys = stack[depth].base;
                        g_pagetables_size = (uint32_t)stack[depth].size;
                    } else if (!strncmp(stack[depth].name, "uat-l2", 6))
                        g_l2_phys = stack[depth].base;
                    else if (!strncmp(stack[depth].name, "uat-handoff", 11))
                        g_handoff_phys = stack[depth].base;
                }
            }
        } else if (tok == 3) {
            if (p + 8 > end)
                break;
            uint32_t plen = agx_fdt_be32(p);
            uint32_t nameoff = agx_fdt_be32(p + 4);
            p += 8;
            if (plen > (uint32_t)(end - p) || nameoff >= size_strings)
                break;
            const char* pname = (const char*)(fdt + off_strings + nameoff);
            if (depth > 0 && !strcmp(pname, "reg") && plen >= 16) {
                stack[depth - 1].have_reg = 1;
                stack[depth - 1].base = agx_fdt_be64(p);
                stack[depth - 1].size = agx_fdt_be64(p + 8);
            }
            p += (plen + 3) & ~3u;
        } else if (tok == 4) {
            continue;
        } else {
            break;
        }
    }
    klog("agx: uat handoff=0x%llx l2=0x%llx pt=0x%llx/%x ttbs=0x%llx\n",
            (unsigned long long)g_handoff_phys, (unsigned long long)g_l2_phys,
            (unsigned long long)g_pagetables_phys, g_pagetables_size,
            (unsigned long long)g_ttbs_phys);
}

static int agx_setup_memory(void) {
    agx_load_uat_from_dt();
    if (!map_res(TTBS_VA, g_ttbs_phys, 0x4000)) return -1;
    if (!map_res(PAGETABLES_VA, g_pagetables_phys, g_pagetables_size)) return -1;
    if (!map_res(L2_VA, g_l2_phys, 0x4000)) return -1;
    if (!map_res(HANDOFF_VA, g_handoff_phys, 0x4000)) return -1;
    g_fw_root = g_pagetables_phys;
    for (int i = 0; i < 2; i++) {
        g_ctx_low[i] = agx_alloc(AGX_PAGE, NULL);
        g_ctx_high[i] = agx_alloc(AGX_PAGE, NULL);
        if (!g_ctx_low[i] || !g_ctx_high[i]) return -1;
    }
    if (!agx_alloc(AGX_PAGE, NULL)) return -1;

    for (uint32_t i = 0; i < 64 * 16; i += 4)
        *(volatile uint32_t*)(uintptr_t)(TTBS_VA + i) = 0;
    dsb_sy();

    klog("agx: st basic\n");
    if (alloc_and_map_fw(ROOT_ADDRESS, 0x4000, PTE_FW_SHARED_RO) != 0) return -1;
    if (alloc_and_map_fw(BUNDLE_ADDRESS, 0x20000 + 0x4000, PTE_FW_PRIVATE_RW) != 0) return -1;
    if (alloc_and_map_fw(STATUS_B_VA, 0xc4000, PTE_FW_SHARED_RW) != 0) return -1;
    if (alloc_and_map_fw(REGION_A_VA, 0x4000, PTE_FW_SHARED_RO) != 0) return -1;
    if (alloc_and_map_fw(REGION_C_VA, 0x4000, PTE_FW_SHARED_RO) != 0) return -1;
    if (alloc_and_map_fw(0xfffffc20c0500000ULL, 0x4000, PTE_FW_PRIVATE_RW) != 0) return -1;

    klog("agx: st mmio\n");
    const uint8_t* m = agx_boot_mmio_maps;
    for (uint32_t off = 0; off < AGX_BOOT_MMIO_MAPS_SIZE; off += 32) {
        uint64_t va = *(const uint64_t*)(m + off);
        uint64_t pa = *(const uint64_t*)(m + off + 8);
        uint64_t sz = *(const uint64_t*)(m + off + 16);
        uint64_t flags = *(const uint64_t*)(m + off + 24);
        if (map_fw_range(va, pa, sz, flags, 1) != 0) {
            klog("agx: mmio map va=0x%llx pa=0x%llx sz=0x%llx failed\n",
                    (unsigned long long)va, (unsigned long long)pa,
                    (unsigned long long)sz);
            return -1;
        }
    }
    if (map_fw_range(0xfffffc2000020000ULL, SGX_PHYS_BASE + SGX_CHANNEL_PROD_BASE,
                AGX_PAGE, PTE_FW_SHARED_RO, 1) != 0) return -1;
    if (map_fw_range(0xfffffc2000028000ULL, SGX_PHYS_BASE + SGX_CHANNEL_CONS_BASE,
                AGX_PAGE, PTE_FW_SHARED_RW, 1) != 0) return -1;

    klog("agx: st heaps\n");
    for (int i = 0; i < 18; i++)
        if (alloc_and_map_fw(g_heaps[i].va, g_heaps[i].size, PTE_FW_PRIVATE_RW) != 0)
            return -1;
    for (int i = 0; i < 13; i++)
        if (alloc_and_map_fw(g_shared_pages[i], 0x4000, PTE_FW_SHARED_RW) != 0)
            return -1;
    klog("agx: st resume map\n");
    if (alloc_and_map_fw(0xfffffc20001b8000ULL, 0x4000, PTE_FW_SHARED_RO) != 0) return -1;
    if (alloc_and_map_fw(COMPUTE_STATS_VA, 0x4000, PTE_FW_PRIVATE_RW) != 0) return -1;
    write_fw_u32(0xfffffc20001b0000ULL, 1);
    for (int i = 0; i < 96; i++)
        if (write_fw_bytes(0xfffffc20001b8000ULL + (uint64_t)i * 64,
                    agx_boot_resume_entry, 64) != 0)
            return -1;

    klog("agx: st ctx0\n");
    static const struct { uint64_t va; uint32_t size; } ctx0_alias[4] = {
        {0x7000000000ULL, 0x8c000}, {0x7000090000ULL, 0xc0000},
        {0x7000158000ULL, 0x94000}, {0x70001f0000ULL, 0x84000},
    };
    for (int i = 0; i < 4; i++)
        if (alloc_and_map_ctx(0, ctx0_alias[i].va, ctx0_alias[i].size,
                    PTE_GPU_SHARED_RO_EXEC) != 0)
            return -1;
    if (alias_fw_to_ctx(0, 0x7000278000ULL, 0xfffffc2000128000ULL, 0x4000,
                PTE_GPU_SHARED_RW) != 0) return -1;
    if (alias_fw_to_ctx(0, 0x7000280000ULL, 0xfffffc2000130000ULL, 0x4000,
                PTE_GPU_SHARED_RW) != 0) return -1;

    static const struct { uint64_t va; uint32_t size; uint64_t flags; } open_pages[11] = {
        {0xfffffc20c0000000ULL, 0x8000, PTE_FW_PRIVATE_RW},
        {0xfffffc2000010000ULL, 0x8000, PTE_FW_SHARED_RW},
        {0xfffffc20c0010000ULL, 0x8000, PTE_FW_PRIVATE_RW},
        {0xfffffc2000000000ULL, 0x4000, PTE_FW_SHARED_RW},
        {0xfffffc20c0508000ULL, 0x4000, PTE_FW_SHARED_RW},
        {0xfffffc20c0520000ULL, 0x4000, PTE_FW_PRIVATE_RW},
        {BOOT_STAMP, 0x4000, PTE_FW_SHARED_RW},
        {CONTROL_DATA_VA, 0x4000, PTE_FW_PRIVATE_RW},
        {CONTROL_AUX_VA, 0x4000, PTE_FW_SHARED_RW},
        {0xfffffc2181000000ULL, 0x4000, PTE_FW_SHARED_RW},
        {0xfffffc2181008000ULL, 0x4000, PTE_FW_SHARED_RW},
    };
    for (int i = 0; i < 11; i++)
        if (alloc_and_map_fw(open_pages[i].va, open_pages[i].size,
                    open_pages[i].flags) != 0)
            return -1;

    klog("agx: st blobs\n");
    if (write_fw_bytes(ROOT_ADDRESS, agx_boot_root, 0xc8) != 0) return -1;
    if (write_fw_bytes(BUNDLE_ADDRESS, agx_boot_bundle, 0x20000) != 0) return -1;
    if (write_fw_bytes(EXTRA0_VA, agx_boot_extra0, 0x680) != 0) return -1;
    if (write_fw_bytes(REGION_C_VA, agx_boot_region_c, 0x4000) != 0) return -1;
    if (write_fw_bytes(STATUS_A_VA, agx_boot_status_ctrl, 8) != 0) return -1;
    if (write_fw_bytes(STATUS_B_VA, agx_boot_status_ctrl, 8) != 0) return -1;

    if (write_fw_bytes(BOOT_POINTERS, agx_boot_pointers, 0x60) != 0) return -1;
    if (write_fw_bytes(BOOT_JOBS, agx_boot_jobs, 0x18) != 0) return -1;
    if (write_fw_bytes(BOOT_CONTEXT, agx_boot_context, 0x40) != 0) return -1;
    if (write_fw_bytes(BOOT_QUEUE, agx_boot_queue, 0xb0) != 0) return -1;
    if (write_fw_bytes(BOOT_BARRIER, agx_boot_barrier, 0x40) != 0) return -1;
    if (write_fw_u64(BOOT_RING, BOOT_BARRIER) != 0) return -1;
    if (write_fw_u64(BOOT_RING + 8, BOOT_BARRIER) != 0) return -1;
    if (write_fw_bytes(CONTROL_DATA_VA, agx_boot_opening_flist, 0x80) != 0) return -1;

    klog("agx: st ctx1\n");
    if (alloc_and_map_ctx(1, 0x7000000000ULL, 0x400000, PTE_GPU_SHARED_RW) != 0) return -1;
    if (alloc_and_map_ctx(1, OPERAND_TABLE_VA, 0x10000, PTE_GPU_SHARED_RW) != 0) return -1;
    for (int b = 0; b < 20; b++)
        if (alloc_and_map_ctx(1, opening_operand_page((uint32_t)(b * 512)),
                    0x200000, PTE_GPU_SHARED_RW) != 0)
            return -1;
    for (uint32_t first = 0; first < 20 * 512; first += 32) {
        uint64_t dir_page[32];
        for (uint32_t i = 0; i < 32; i++)
            dir_page[i] = opening_operand_page(first + i);
        if (write_ctx_bytes(1, 0x7000000000ULL + (uint64_t)first * 8,
                    dir_page, sizeof(dir_page)) != 0)
            return -1;
    }

    klog("agx: st publish\n");
    if (publish_ctx(0, g_fw_root) != 0) return -1;
    if (publish_ctx(1, g_ctx_high[1]) != 0) return -1;
    klog("agx: memory/uat ready blocks=%d\n", g_nblk);
    return 0;
}

static int wait_status(uint64_t asc, int (*cond)(void), const char* name, int ms) {
    int loops = ms;
    for (int i = 0; i < loops; i++) {
        agx_mbox_service(asc);
        if (cond())
            return 0;
        usleep(1000);
    }
    klog("agx: timeout waiting %s\n", name);
    return -1;
}

static int cond_init_ready(void) { return read_fw_u32(STATUS_A_VA + 0x14) == 1; }
static int cond_ctrl_ready(void) {
    return 0; /* filled by wait loop specially */
}
static int cond_opening_ctrl(void) {
    return read_fw_u32(CONTROL_DATA_VA + 0x48) == 20 * 8;
}
static int cond_barrier_done(void) {
    return read_fw_u32(BOOT_POINTERS + 0x30) == 2;
}

static uint64_t g_user_root, g_user_upper;
static uint64_t g_asc_reg, g_sgx_reg;
static int g_agx_ready;
static int g_agx_wedged;
static uint32_t g_job_count;
static uint32_t g_head;
static uint32_t g_epoch;
static uint8_t* g_code_cpu;
static uint8_t* g_data_cpu;
static uint8_t* g_cdm_cpu;
static uint8_t* g_params_cpu;
static uint8_t* g_save_cpu;
static uint8_t* g_marker_cpu;
/* A slot's fixed shader VA was remapped every time a different client
 * buffer occupied it (front buffer, compositor canvas, scan-out), and a 5K
 * buffer is 2700 16K pages of software UAT writes plus a TLBI each time.
 * Keep several VA windows per slot so the live canvases settle into
 * persistent mappings; the compute launch blob's root-word literals are
 * patched per dispatch to the selected windows. */
#define AGX_ALIAS_BASE 0x4000000000ULL
#define AGX_ALIAS_VARIANTS 16
#define AGX_ALIAS_WINDOW 0x4000000ULL
struct agx_buf_variant {
    uint64_t va;
    uint64_t phys;
    uint32_t pages;
    uint32_t stamp;
    int valid;
};
static struct agx_buf_variant g_buf_var[AGX_BUF_SLOTS][AGX_ALIAS_VARIANTS];
static int g_buf_active[AGX_BUF_SLOTS];
static uint32_t g_buf_stamp;
static volatile uint32_t* g_stamp_reg;
static uint8_t g_work_buf[AGX_CJOB_WORK_SIZE];
static uint8_t g_ms_buf[AGX_CJOB_MICROSEQ_SIZE];
/* Cached CPU aliases for the fixed firmware command pages.  Every dispatch
 * updates the same handful of addresses; translating each one through the
 * software UAT walk on every write (and fencing after every field) was pure
 * per-job CPU overhead. */
static uint8_t *g_fw_work_p, *g_fw_ms_p, *g_fw_notif_p, *g_fw_priv_p;
static uint8_t *g_fw_stamp_p, *g_fw_ptrs_p, *g_fw_ring_p, *g_fw_aux_p;
static uint8_t *g_fw_outer_p, *g_fw_ev_state_p, *g_fw_ev_ring_p;
static int g_fw_cache_ok;

static void fw_w32(uint8_t* p, uint32_t off, uint32_t v)
{
    *(volatile uint32_t*)(void*)(p + off) = v;
}

static void fw_w64(uint8_t* p, uint32_t off, uint64_t v)
{
    *(volatile uint64_t*)(void*)(p + off) = v;
}

static int fw_cache_targets(void)
{
    static const uint64_t vas[] = {
        CJ_WORK_VA, CJ_MICROSEQ_VA, CJ_NOTIFIER_VA, CJ_PRIV_PAGE,
        CJ_STAMP_VA, CJ_PTRS_VA, CJ_RING_VA, CJ_AUX_VA, CJ_OUTER_RING_VA,
        FW_EVENT_STATE_VA, FW_EVENT_RING_VA
    };
    uint8_t** ptrs[] = {
        &g_fw_work_p, &g_fw_ms_p, &g_fw_notif_p, &g_fw_priv_p,
        &g_fw_stamp_p, &g_fw_ptrs_p, &g_fw_ring_p, &g_fw_aux_p, &g_fw_outer_p,
        &g_fw_ev_state_p, &g_fw_ev_ring_p
    };
    for (unsigned i = 0; i < sizeof(vas) / sizeof(vas[0]); i++) {
        uint64_t pa = 0;
        if (agx_translate(g_fw_root, 1, vas[i], &pa) != 0)
            return -1;
        uint8_t* v = phys_to_va(pa);
        if (!v)
            return -1;
        *ptrs[i] = v;
    }
    g_fw_cache_ok = 1;
    return 0;
}

/* Firmware completion/status events are posted into a 256-entry ring in shared
   firmware memory. The driver must advance the read cursor or the ring fills
   and firmware stops consuming further Works. */
static void agx_drain_fw_events(int verbose) {
    static int unknown_logged;
    int cached = (g_fw_cache_ok && g_fw_ev_state_p && g_fw_ev_ring_p);
    uint32_t cur = cached ? *(volatile uint32_t*)(g_fw_ev_state_p) :
        read_fw_u32(FW_EVENT_STATE_VA);
    uint32_t end = cached ? *(volatile uint32_t*)(g_fw_ev_state_p + 0x20U) :
        read_fw_u32(FW_EVENT_STATE_VA + 0x20U);
    if (cur >= FW_EVENT_COUNT || end >= FW_EVENT_COUNT) {
        klog("agx: fw event cursors invalid cur=%u end=%u\n", cur, end);
        return;
    }
    int drained = 0;
    while (cur != end && drained < (int)FW_EVENT_COUNT) {
        uint32_t kind = cached ?
            *(volatile uint32_t*)(g_fw_ev_ring_p + (uint64_t)cur * 0x48U) :
            read_fw_u32(FW_EVENT_RING_VA + (uint64_t)cur * 0x48U);
        if (verbose)
            klog("agx: fw event[%u] kind=%u\n", cur, kind);
        if (kind == 0 || kind == 4) {
            klog("agx: fw %s event kind=%u cur=%u\n",
                    kind == 0 ? "fault" : "timeout", kind, cur);
            /* mirror to /dev/log: UART klog is unreadable over ssh */
            slog("agx: fw %s event kind=%u cur=%u\n",
                    kind == 0 ? "fault" : "timeout", kind, cur);
        }
        else if (kind != 1 && kind != 13 && kind != 6 && kind != 7 &&
                unknown_logged < 8) {
            klog("agx: fw event kind=%u cur=%u\n", kind, cur);
            unknown_logged++;
        }
        cur = (cur + 1u) & (FW_EVENT_COUNT - 1u);
        if(cached)
            *(volatile uint32_t*)(g_fw_ev_state_p) = cur;
        else if (write_fw_u32(FW_EVENT_STATE_VA, cur) != 0)
            return;
        drained++;
    }
    if (drained > 0)
        dsb_sy();
}

static int map_user_range(uint64_t va, uint64_t phys, uint64_t len, uint64_t flags) {
    return map_range(g_user_root, 0, va, phys, len, flags, 0);
}

static uint8_t* alloc_user_region(uint64_t va, uint32_t size, uint64_t flags) {
    uint32_t aligned = (uint32_t)((size + AGX_PAGE_MASK) & ~AGX_PAGE_MASK);
    uint8_t* v = NULL;
    uint64_t pa = agx_alloc(aligned, &v);
    if (!pa)
        return NULL;
    if (map_user_range(va, pa, aligned, flags) != 0) {
        klog("agx: user map va=0x%llx size=0x%x failed\n",
                (unsigned long long)va, aligned);
        return NULL;
    }
    return v;
}

static int publish_user_ctx(uint32_t asid) {
    uint64_t at = g_ttbs_phys + (uint64_t)asid * 16;
    if (wr64_pa(at, 0) || wr64_pa(at + 8, 0))
        return -1;
    agx_tlbi();
    uint64_t tag = ((uint64_t)asid << 48) | 1;
    if (wr64_pa(at, (g_user_root & AGX_PTE_ADDR_MASK) | tag) ||
            wr64_pa(at + 8, (g_user_upper & AGX_PTE_ADDR_MASK) | tag))
        return -1;
    agx_tlbi_asid(asid);
    dsb_sy();
    return 0;
}

static int agx_setup_compute_vm(void) {
    g_user_root = agx_alloc(AGX_PAGE, NULL);
    g_user_upper = agx_alloc(AGX_PAGE, NULL);
    if (!g_user_root || !g_user_upper)
        return -1;

    uint8_t* dir = alloc_user_region(CJ_KERNEL_DIR_VA, CJ_KERNEL_DIR_SIZE,
            PTE_GPU_SHARED_RW);
    if (!dir)
        return -1;
    for (uint32_t off = 0; off < CJ_KERNEL_DIR_SIZE; off += 8) {
        uint32_t idx = (off % 0x10000U) / 8U;
        uint32_t buf = idx / 512U;
        uint32_t pg = idx % 512U;
        *(uint64_t*)(dir + off) =
            CJ_KERNEL_BUF_VA + (uint64_t)buf * 0x208000ULL + (uint64_t)pg * 0x1000ULL;
    }
    dsb_sy();

    uint8_t* tbl = alloc_user_region(CJ_KERNEL_TABLE_VA, 0x10000U, PTE_GPU_SHARED_RW);
    if (!tbl)
        return -1;
    for (uint32_t i = 0; i < 16; i++)
        *(uint64_t*)(tbl + i * 0x40U) =
            (CJ_KERNEL_BUF_VA + (uint64_t)i * 0x208000ULL) | (1ULL << 61);
    dsb_sy();

    if (!alloc_user_region(CJ_KERNEL_STATE_VA, 0x18000U, PTE_GPU_SHARED_RW))
        return -1;
    for (uint32_t i = 0; i < 16; i++)
        if (!alloc_user_region(CJ_KERNEL_BUF_VA + (uint64_t)i * 0x208000ULL,
                    0x200000U, PTE_GPU_SHARED_RW))
            return -1;

    g_save_cpu = alloc_user_region(CJ_SAVE_VA, 0x4000U, PTE_GPU_SHARED_RW);
    g_marker_cpu = alloc_user_region(CJ_MARKER_VA, 0x4000U, PTE_GPU_SHARED_RW);
    if (!g_save_cpu || !g_marker_cpu ||
            !alloc_user_region(CJ_SCRATCH_VA, 0x20000U, PTE_GPU_SHARED_RW))
        return -1;
    uint8_t* tramp = alloc_user_region(CJ_TRAMP_VA, 0x4000U, PTE_GPU_SHARED_RW);
    if (!tramp)
        return -1;
    memcpy(tramp, agx_cjob_trampoline, AGX_CJOB_TRAMPOLINE_SIZE);
    dsb_sy();

    g_cdm_cpu = alloc_user_region(CJ_CDM_VA, 0x4000U, PTE_GPU_SHARED_RW);
    if (!g_cdm_cpu)
        return -1;
    g_params_cpu = alloc_user_region(AGX_PARAMS_VA, 0x10000U, PTE_GPU_SHARED_RW);
    if (!g_params_cpu)
        return -1;
    g_data_cpu = alloc_user_region(CJ_DATA_VA, 0x4000U, PTE_GPU_SHARED_RW);
    if (!g_data_cpu)
        return -1;
    g_code_cpu = alloc_user_region(AGX_CODE_VA, AGX_CODE_SIZE, PTE_GPU_SHARED_RW);
    if (!g_code_cpu)
        return -1;

    memset(g_cdm_cpu, 0, 0x4000U);
    memset(g_params_cpu, 0, 0x10000U);
    memset(g_data_cpu, 0, 0x4000U);
    memset(g_code_cpu, 0, AGX_CODE_SIZE);
    agx_build_shared_header(g_code_cpu);
    for (unsigned i = 0; i < AGX_SHADER_TOTAL; i++) {
        const agx_shader_desc_t* sd = agx_shader_desc(i);
        if (sd->entry_offset < 0x80U || sd->entry_offset > AGX_CODE_SIZE ||
                sd->main_offset > AGX_CODE_SIZE ||
                sd->main_size > AGX_CODE_SIZE - sd->main_offset ||
                sd->launch_offset > AGX_CODE_SIZE ||
                sd->launch_size > AGX_CODE_SIZE - sd->launch_offset) {
            klog("agx: shader %s out of range\n", sd->name);
            return -1;
        }
        agx_build_entry_block(g_code_cpu + sd->entry_offset - 0x80U,
                sd->entry_offset, sd->main_offset);
        memcpy(g_code_cpu + sd->main_offset, sd->main, sd->main_size);
        memcpy(g_code_cpu + sd->launch_offset, sd->launch, sd->launch_size);
    }
    dsb_sy();

    for (uint32_t i = 0; i < 3; i++) {
        uint64_t pa;
        if (agx_translate(g_fw_root, 1, CJ_WORK_BASE + (uint64_t)i * AGX_PAGE, &pa) != 0)
            return -1;
        if (map_user_range(CJ_ALIAS_BASE + (uint64_t)i * AGX_PAGE, pa & ~AGX_PAGE_MASK,
                    AGX_PAGE, PTE_GPU_SHARED_RO_NX) != 0)
            return -1;
    }
    if (alias_fw_to_ctx(0, CJ_ALIAS_BASE, CJ_WORK_BASE, 3 * AGX_PAGE,
                PTE_GPU_SHARED_RO_EXEC) != 0)
        return -1;
    agx_tlbi();
    dsb_sy();
    if (publish_user_ctx(CJ_ASID) != 0)
        return -1;
    klog("agx: compute vm asid=%u shaders=%u code=%p\n",
            CJ_ASID, (unsigned)AGX_SHADER_TOTAL, g_code_cpu);
    return 0;
}

/* ---- GPU physical hardware / RTKit boot ------------------------------ */
#define AGX_PMGR_VA 0x56000000ULL
#define AGX_ASC_VA 0x54800000ULL
#define AGX_SGX_VA 0x53000000ULL
#define AGX_HANDOFF_VA 0x57200000ULL
#define AGX_TTBS_BOOT_VA 0x57300000ULL
#define AGX_SGX_POWER_ENABLE_0 0x01000104u
#define AGX_SGX_POWER_ENABLE_1 0x01000108u
#define AGX_SGX_SKSM_GATE 0x00d06030u
#define AGX_ASC_CPU_CONTROL 0x44u
#define AGX_ASC_CPU_RUN (1u << 4)
#define AGX_RTKIT_EP_MGMT 0u
#define AGX_RTKIT_EP_FIRMWARE 0x20u
#define AGX_RTKIT_EP_DOORBELL 0x21u
#define AGX_MGMT_TYPE(v) ((v) & 0xffULL)
#define AGX_RTKIT_HELLO 1u
#define AGX_RTKIT_HELLO_ACK 2u
#define AGX_RTKIT_IOP_PWR 6u
#define AGX_RTKIT_IOP_PWR_ACK 7u
#define AGX_RTKIT_EPMAP 8u
#define AGX_RTKIT_AP_PWR 0xbu
#define AGX_RTKIT_AP_PWR_ACK 0xbu
#define AGX_RTKIT_START_EP 5u
#define AGX_RTKIT_BUF_REQ 1u
#define AGX_RTKIT_POWER_ON 0x20u
#define AGX_RTKIT_POWER_INIT 0x220u
#define AGX_PMGR_PS_TARGET 0xfu
#define AGX_PMGR_AUTO_ENABLE (1u << 28)
#define AGX_PMGR_WAS_PWRGATED (1u << 8)
#define AGX_PMGR_WAS_CLKGATED (1u << 9)

static int agx_gfx_power_on(uint64_t pmgr) {
    uint32_t addr = APPLE_M4_GPU_PMGR_GFX_OFF;
    uint32_t before = r32(pmgr, addr);
    if (((before >> 4) & 0xf) == 0xf)
        return 0;
    uint32_t v = before & ~(AGX_PMGR_AUTO_ENABLE | AGX_PMGR_WAS_PWRGATED |
            AGX_PMGR_WAS_CLKGATED | AGX_PMGR_PS_TARGET);
    v |= AGX_PMGR_PS_TARGET;
    w32(pmgr, addr, v);
    for (int i = 0; i < 1000; i++) {
        uint32_t now = r32(pmgr, addr);
        if (((now >> 4) & 0xf) == 0xf) {
            klog("agx: gfx power on 0x%08x -> 0x%08x\n", before, now);
            return 0;
        }
        usleep(10);
    }
    klog("agx: gfx power on timeout 0x%08x -> 0x%08x\n", before, r32(pmgr, addr));
    return -1;
}

static int agx_mbox_recv(uint64_t asc, uint64_t* msg0, uint32_t* ep) {
    if (r32(asc, ASC_I2A_CONTROL) & MBOX_EMPTY)
        return 0;
    *msg0 = r64(asc, ASC_I2A_RECV0);
    *ep = (uint32_t)r64(asc, ASC_I2A_RECV1);
    return 1;
}

static int agx_rtkit_handle_sys(uint64_t asc, uint64_t msg0, uint32_t ep,
        int* crashlog_done) {
    uint32_t type = (uint32_t)AGX_MGMT_TYPE(msg0 >> 52);
    if (ep == AGX_RTKIT_EP_MGMT) {
        if (type == AGX_RTKIT_HELLO) {
            uint32_t minv = (uint32_t)(msg0 & 0xffff);
            uint32_t maxv = (uint32_t)((msg0 >> 16) & 0xffff);
            uint32_t ver = maxv < 12 ? maxv : 12;
            klog("agx: rtkit HELLO min=%u max=%u -> ver=%u\n", minv, maxv, ver);
            uint64_t ack = ((uint64_t)AGX_RTKIT_HELLO_ACK << 52) |
                    ((uint64_t)ver << 16) | ver;
            mbox_send(asc, ack, AGX_RTKIT_EP_MGMT);
            return 1;
        }
        return 0;
    }
    if (type == AGX_RTKIT_BUF_REQ) {
        uint32_t pages = (uint32_t)((msg0 >> 44) & 0xff);
        uint64_t iova = msg0 & ((1ULL << 44) - 1);
        if (iova) {
            if (ep == 1) {
                mbox_send(asc, msg0, ep);
                if (crashlog_done)
                    *crashlog_done = 1;
            }
        } else {
            uint64_t reply = ((uint64_t)AGX_RTKIT_BUF_REQ << 52) |
                    ((uint64_t)pages << 44);
            mbox_send(asc, reply, ep);
        }
        return 0;
    }
    if (type == 8 || type == 0xc || (ep == 2 && type == 5)) {
        mbox_send(asc, msg0, ep);
        return 1;
    }
    return 0;
}

static void agx_rtkit_start_ep(uint64_t asc, uint8_t target) {
    uint64_t sm = ((uint64_t)AGX_RTKIT_START_EP << 52) |
            (1ULL << 1) | ((uint64_t)target << 32);
    mbox_send(asc, sm, AGX_RTKIT_EP_MGMT);
}

static int agx_rtkit_boot(uint64_t asc) {
    uint32_t a2i = r32(asc, ASC_A2I_CONTROL);
    uint32_t i2a = r32(asc, ASC_I2A_CONTROL);
    uint32_t ctrl = r32(asc, AGX_ASC_CPU_CONTROL);
    klog("agx: ASC pre ctrl=0x%08x a2i=0x%08x i2a=0x%08x\n", ctrl, a2i, i2a);
    w32(asc, ASC_I2A_CONTROL, MBOX_EMPTY | 1u);
    w32(asc, AGX_ASC_CPU_CONTROL, ctrl | AGX_ASC_CPU_RUN);
    if (mbox_send(asc, ((uint64_t)AGX_RTKIT_IOP_PWR << 52) | AGX_RTKIT_POWER_INIT,
                AGX_RTKIT_EP_MGMT) < 0)
        return -1;
    klog("agx: IOP sent a2i=0x%08x\n", r32(asc, ASC_A2I_CONTROL));

    uint32_t iop_power = 0, ap_power = 0;
    int seen_hello = 0, crashlog_done = 0, ep1_started = 0;
    int sys_started = 0, app_started = 0, ep_done = 0;
    uint64_t epmask = 0;
    int msgs = 0;
    for (int i = 0; i < 30000; i++) {
        for (int n = 0; n < 16; n++) {
            uint64_t m = 0; uint32_t ep = 0;
            if (!agx_mbox_recv(asc, &m, &ep))
                break;
            if (msgs < 16)
                klog("agx: rx msg=0x%llx ep=0x%x ctl=0x%08x\n",
                        (unsigned long long)m, ep,
                        r32(asc, ASC_I2A_CONTROL));
            msgs++;
            uint32_t type = (uint32_t)AGX_MGMT_TYPE(m >> 52);
            if (ep == AGX_RTKIT_EP_MGMT && type == AGX_RTKIT_HELLO) {
                seen_hello = 1;
                agx_rtkit_handle_sys(asc, m, ep, &crashlog_done);
                continue;
            }
            if (ep == AGX_RTKIT_EP_MGMT && type == AGX_RTKIT_EPMAP) {
                uint32_t base = (uint32_t)((m >> 32) & 7);
                uint32_t bitmap = (uint32_t)(m & 0xffffffff);
                int last = (int)((m >> 51) & 1);
                for (int bit = 0; bit < 32; bit++) {
                    if (!(bitmap & (1u << bit)))
                        continue;
                    uint32_t epx = base * 32 + bit;
                    epmask |= (1ULL << epx);
                    if (epx == 1 && !ep1_started) {
                        ep1_started = 1;
                        agx_rtkit_start_ep(asc, 1);
                    }
                }
                uint64_t reply = ((uint64_t)AGX_RTKIT_EPMAP << 52) |
                        ((uint64_t)base << 32) |
                        (last ? (1ULL << 51) : 1ULL);
                mbox_send(asc, reply, AGX_RTKIT_EP_MGMT);
                if (last && !sys_started) {
                    sys_started = 1;
                    static const uint8_t syseps[] = {2, 3, 4, 7, 8};
                    for (unsigned k = 0; k < sizeof(syseps); k++)
                        if (epmask & (1ULL << syseps[k]))
                            agx_rtkit_start_ep(asc, syseps[k]);
                }
                continue;
            }
            if (ep == AGX_RTKIT_EP_MGMT && type == AGX_RTKIT_IOP_PWR_ACK)
                iop_power = (uint32_t)(m & 0xffff);
            if (ep == AGX_RTKIT_EP_MGMT && type == AGX_RTKIT_AP_PWR_ACK)
                ap_power = (uint32_t)(m & 0xffff);
            if (ep == AGX_RTKIT_EP_MGMT && type == 0xc)
                continue;
            if (ep != AGX_RTKIT_EP_MGMT)
                agx_rtkit_handle_sys(asc, m, ep, &crashlog_done);
            else if (type != AGX_RTKIT_IOP_PWR_ACK && type != AGX_RTKIT_AP_PWR_ACK)
                agx_rtkit_handle_sys(asc, m, ep, &crashlog_done);
            if (iop_power == AGX_RTKIT_POWER_ON && crashlog_done && !app_started) {
                app_started = 1;
                agx_rtkit_start_ep(asc, AGX_RTKIT_EP_FIRMWARE);
                agx_rtkit_start_ep(asc, AGX_RTKIT_EP_DOORBELL);
                uint64_t ap = ((uint64_t)AGX_RTKIT_AP_PWR << 52) | AGX_RTKIT_POWER_ON;
                mbox_send(asc, ap, AGX_RTKIT_EP_MGMT);
            }
            if (ap_power == AGX_RTKIT_POWER_ON) {
                ep_done = 1;
                break;
            }
        }
        if (ep_done)
            break;
        if (msgs > 64)
            break;
        usleep(100);
    }
    klog("agx: rtkit boot hello=%d iop=%x ap=%x crash=%d msgs=%d\n",
            seen_hello, iop_power, ap_power, crashlog_done, msgs);
    return (seen_hello && iop_power == AGX_RTKIT_POWER_ON &&
            ap_power == AGX_RTKIT_POWER_ON) ? 0 : -1;
}

static int agx_hw_boot(void) {
    uint8_t* pmgr = map_res_dev(AGX_PMGR_VA, APPLE_M4_GPU_PMGR_PHYS,
            APPLE_M4_GPU_PMGR_SIZE);
    if (!pmgr || agx_gfx_power_on((uint64_t)(uintptr_t)pmgr) != 0) {
        klog("agx: pmgr power-on failed\n");
        return -1;
    }
    uint8_t* asc = map_res_dev(AGX_ASC_VA, APPLE_M4_GPU_ASC_PHYS,
            APPLE_M4_GPU_ASC_SIZE);
    uint8_t* sgx = map_res_dev(AGX_SGX_VA, APPLE_M4_GPU_SGX_PHYS,
            APPLE_M4_GPU_SGX_SIZE);
    if (!asc || !sgx) {
        klog("agx: asc/sgx map failed\n");
        return -1;
    }
    uint64_t asc_base = (uint64_t)(uintptr_t)asc;
    uint64_t sgx_base = (uint64_t)(uintptr_t)sgx;
    uint32_t p0 = r32(sgx_base, AGX_SGX_POWER_ENABLE_0);
    uint32_t p1 = r32(sgx_base, AGX_SGX_POWER_ENABLE_1);
    w32(sgx_base, AGX_SGX_POWER_ENABLE_0, p0 | 1u);
    w32(sgx_base, AGX_SGX_POWER_ENABLE_1, p1 | 1u);
    w32(sgx_base, AGX_SGX_SKSM_GATE, 6u);
    klog("agx: sgx pwr0=0x%08x pwr1=0x%08x sksm=0x%08x\n",
            r32(sgx_base, AGX_SGX_POWER_ENABLE_0),
            r32(sgx_base, AGX_SGX_POWER_ENABLE_1),
            r32(sgx_base, AGX_SGX_SKSM_GATE));

    klog("agx: sgx id=0x%08x feat0=0x%08x counts1=0x%08x counts2=0x%08x\n",
            r32(sgx_base, 0x00d04000), r32(sgx_base, 0x00d04008),
            r32(sgx_base, 0x00d04010), r32(sgx_base, 0x00d04014));
    uint8_t* ho = map_res_dev(AGX_HANDOFF_VA, g_handoff_phys,
            APPLE_M4_GPU_UAT_PAGE_SIZE);
    if (!ho)
        return -1;
    w32((uint64_t)(uintptr_t)ho, 0, 2u);
    w32((uint64_t)(uintptr_t)ho, 4, 0x4b1du);
    w32((uint64_t)(uintptr_t)ho, 0x18, 0xffffffffu);
    w32((uint64_t)(uintptr_t)ho, 0x640, 0);
    w32((uint64_t)(uintptr_t)ho, 0x644, 0);
    klog("agx: handoff magic=%08x:%08x sentinel=%08x\n",
            r32((uint64_t)(uintptr_t)ho, 4), r32((uint64_t)(uintptr_t)ho, 0),
            r32((uint64_t)(uintptr_t)ho, 0x18));

    uint8_t* tt = map_res_dev(AGX_TTBS_BOOT_VA, g_ttbs_phys,
            APPLE_M4_GPU_UAT_PAGE_SIZE);
    if (!tt)
        return -1;
    for (uint32_t i = 0; i < 1024; i += 4)
        w32((uint64_t)(uintptr_t)tt, i, 0);
    klog("agx: ttbs cleared\n");

    if (agx_rtkit_boot(asc_base) != 0) {
        klog("agx: rtkit boot failed\n");
        return -1;
    }
    g_asc_reg = asc_base;
    g_sgx_reg = sgx_base;
    return 0;
}

/* ---- Compute queue bring-up and dispatch ----------------------------- */
static int agx_compute_bringup(uint64_t asc, uint64_t sgx) {
    (void)asc; (void)sgx;
    if (alloc_and_map_fw(CJ_Q_VA, AGX_PAGE, PTE_FW_PRIVATE_RW) != 0 ||
            alloc_and_map_fw(CJ_PTRS_VA, AGX_PAGE, PTE_FW_SHARED_RW) != 0 ||
            alloc_and_map_fw(CJ_RING_VA, AGX_PAGE, PTE_FW_SHARED_RW) != 0 ||
            alloc_and_map_fw(CJ_STAMP_VA, AGX_PAGE, PTE_FW_SHARED_RW) != 0 ||
            alloc_and_map_fw(CJ_JOBS_VA, AGX_PAGE, PTE_FW_PRIVATE_RW) != 0 ||
            alloc_and_map_fw(CJ_CTX_VA, AGX_PAGE, PTE_FW_PRIVATE_RW) != 0 ||
            alloc_and_map_fw(CJ_WORK_BASE, 3 * AGX_PAGE, PTE_FW_PRIVATE_RW) != 0 ||
            alloc_and_map_fw(CJ_WORK_BASE + 3 * AGX_PAGE, AGX_PAGE, PTE_FW_SHARED_RW) != 0 ||
            alloc_and_map_fw(CJ_WORK_BASE + 4 * AGX_PAGE, AGX_PAGE, PTE_FW_PRIVATE_RW) != 0 ||
            alloc_and_map_fw(CJ_SUPPORT_VA, AGX_PAGE, PTE_FW_SHARED_RW) != 0 ||
            alloc_and_map_fw(CJ_AUX_VA, AGX_PAGE, PTE_FW_SHARED_RW) != 0) {
        klog("agx: compute fw map failed\n");
        return -1;
    }
    if (write_fw_bytes(CJ_Q_VA, agx_cjob_queue, AGX_CJOB_QUEUE_SIZE) != 0 ||
            write_fw_bytes(CJ_PTRS_VA, agx_cjob_pointers, AGX_CJOB_POINTERS_SIZE) != 0 ||
            write_fw_bytes(CJ_JOBS_VA, agx_cjob_jobs, AGX_CJOB_JOBS_SIZE) != 0 ||
            write_fw_bytes(CJ_CTX_VA, agx_cjob_context, AGX_CJOB_CONTEXT_SIZE) != 0 ||
            write_fw_bytes(CJ_WORK_VA, agx_cjob_work, AGX_CJOB_WORK_SIZE) != 0 ||
            write_fw_bytes(CJ_MICROSEQ_VA, agx_cjob_microseq, AGX_CJOB_MICROSEQ_SIZE) != 0 ||
            write_fw_bytes(CJ_NOTIFIER_VA, agx_cjob_notifier, AGX_CJOB_NOTIFIER_SIZE) != 0 ||
            write_fw_u64(CJ_PRIV_PAGE + 0x100U, 1) != 0 ||
            write_fw_u64(CJ_PRIV_PAGE + 0x200U, 0) != 0 ||
            write_fw_u64(CJ_PRIV_PAGE + 0x208U, 0) != 0 ||
            write_fw_bytes(CJ_SUPPORT_VA, agx_cjob_support, AGX_CJOB_SUPPORT_SIZE) != 0 ||
            write_fw_u32(CJ_AUX_VA, 0) != 0) {
        klog("agx: compute blob write failed\n");
        return -1;
    }
    return 0;
}

static uint64_t agx_buf_slot_va(int slot) {
    if (slot == AGX_BUF_DST)
        return AGX_DST_VA;
    if (slot == AGX_BUF_SRC)
        return AGX_SRC_VA;
    if (slot == AGX_BUF_TMP)
        return AGX_TMP_VA;
    if (slot == AGX_BUF_VOUT)
        return AGX_VOUT_VA;
    if (slot == AGX_BUF_FB)
        return AGX_FB_VA;
    if (slot == AGX_BUF_DEPTH)
        return AGX_DEPTH_VA;
    if (slot == AGX_BUF_POS)
        return AGX_POS_VA;
    if (slot == AGX_BUF_ATTR2)
        return AGX_ATTR2_VA;
    if (slot == AGX_BUF_TEX)
        return AGX_TEX_VA;
    if (slot == AGX_BUF_UNIFORM)
        return AGX_UNIFORM_VA;
    if (slot == AGX_BUF_GEAR)
        return AGX_GEAR_VA;
    if (slot == AGX_BUF_UNIFORM_X)
        return AGX_UNIFORM_X_VA;
    if (slot == AGX_BUF_UNIFORM_R)
        return AGX_UNIFORM_R_VA;
    if (slot == AGX_BUF_UNIFORM_C)
        return AGX_UNIFORM_C_VA;
    return 0;
}

static int unmap_user_range(uint64_t va, uint64_t len) {
    while (len > 0) {
        uint32_t l0, l1, l2;
        if (uat_idx(va, 0, &l0, &l1, &l2) != 0)
            return -1;
        uint64_t e0 = rd64_pa(g_user_root + (uint64_t)l0 * 8);
        if ((e0 & PTE_BRANCH) != PTE_BRANCH) {
            va += AGX_PAGE; len -= AGX_PAGE; continue;
        }
        uint64_t e1 = rd64_pa((e0 & AGX_PTE_ADDR_MASK) + (uint64_t)l1 * 8);
        if ((e1 & PTE_BRANCH) != PTE_BRANCH) {
            va += AGX_PAGE; len -= AGX_PAGE; continue;
        }
        uint64_t slot = (e1 & AGX_PTE_ADDR_MASK) + (uint64_t)l2 * 8;
        if (wr64_pa(slot, 0) != 0)
            return -1;
        va += AGX_PAGE; len -= AGX_PAGE;
    }
    return 0;
}

static uint64_t agx_buf_variant_va(int slot, int v) {
    if (v == 0)
        return agx_buf_slot_va(slot);
    return AGX_ALIAS_BASE +
        ((uint64_t)slot * AGX_ALIAS_VARIANTS + (uint64_t)v) * AGX_ALIAS_WINDOW;
}

static int agx_alias_slot_for_va(uint64_t va) {
    if (va == AGX_DST_VA) return AGX_BUF_DST;
    if (va == AGX_SRC_VA) return AGX_BUF_SRC;
    if (va == AGX_TMP_VA) return AGX_BUF_TMP;
    return -1;
}

static uint64_t agx_resolve_resource_va(uint64_t va) {
    int slot = agx_alias_slot_for_va(va);
    if (slot >= 0) {
        int v = g_buf_active[slot];
        if (v >= 0 && v < AGX_ALIAS_VARIANTS && g_buf_var[slot][v].valid)
            return g_buf_var[slot][v].va;
    }
    return va;
}

int agx_buf_map(int slot, uint64_t phy, uint32_t bytes, int writable) {
    (void)writable;
    if (!g_agx_ready || slot < 0 || slot >= AGX_BUF_SLOTS)
        return AGX_ERR_FAILED;
    if (phy == 0 || bytes == 0 || (phy & 3u) != 0)
        return AGX_ERR_FAILED;
    uint64_t delta = phy & AGX_PAGE_MASK;
    uint64_t len = delta + (uint64_t)bytes;
    if (len > AGX_BUF_MAX_SIZE)
        return AGX_ERR_FAILED;
    uint64_t phys_aligned = phy & ~AGX_PAGE_MASK;
    uint32_t pages = (uint32_t)((len + AGX_PAGE_MASK) / AGX_PAGE);
    struct agx_buf_variant* vars = g_buf_var[slot];
    /* Only the 2D role slots have their resource literals patched per
       dispatch; 3D slots keep the single fixed-VA mapping (their launch
       blobs still reference the descriptor's original addresses). */
    int variants = (agx_alias_slot_for_va(agx_buf_slot_va(slot)) >= 0) ?
            AGX_ALIAS_VARIANTS : 1;
    int phys_v = -1;
    for (int v = 0; v < variants; v++) {
        if (!vars[v].valid || vars[v].phys != phys_aligned)
            continue;
        if (pages <= vars[v].pages) {
            vars[v].stamp = ++g_buf_stamp;
            g_buf_active[slot] = v;
            return (int)(delta / 4u);
        }
        phys_v = v;
    }
    int pick = phys_v;
    if (pick < 0) {
        for (int v = 0; v < variants; v++) {
            if (!vars[v].valid) { pick = v; break; }
        }
    }
    if (pick < 0) {
        pick = 0;
        for (int v = 1; v < variants; v++) {
            if (vars[v].stamp < vars[pick].stamp)
                pick = v;
        }
    }
    uint64_t va = agx_buf_variant_va(slot, pick);
    if (vars[pick].valid) {
        unmap_user_range(va, (uint64_t)vars[pick].pages * AGX_PAGE);
        vars[pick].valid = 0;
    }
    if (map_range(g_user_root, 0, va, phys_aligned,
                (uint64_t)pages * AGX_PAGE, PTE_GPU_SHARED_RW, 1) != 0)
        return AGX_ERR_FAILED;
    agx_tlbi_asid(CJ_ASID);
    dsb_sy();
    vars[pick].va = va;
    vars[pick].phys = phys_aligned;
    vars[pick].pages = pages;
    vars[pick].stamp = ++g_buf_stamp;
    vars[pick].valid = 1;
    g_buf_active[slot] = pick;
    return (int)(delta / 4u);
}

void agx_buf_unmap(int slot) {
    if (slot < 0 || slot >= AGX_BUF_SLOTS)
        return;
    int any = 0;
    for (int v = 0; v < AGX_ALIAS_VARIANTS; v++) {
        struct agx_buf_variant* m = &g_buf_var[slot][v];
        if (!m->valid)
            continue;
        unmap_user_range(m->va, (uint64_t)m->pages * AGX_PAGE);
        m->valid = 0;
        m->pages = 0;
        m->phys = 0;
        any = 1;
    }
    g_buf_active[slot] = -1;
    if (any) {
        agx_tlbi_asid(CJ_ASID);
        dsb_sy();
    }
}

/* Compute launches materialize their root words as literal32 instructions
 * in the launch program (agx_apple9_launch.c), so the runtime resource table
 * in g_data_cpu is not consulted for them. Patch the literal that feeds the
 * resource's pending GPR: launch blob layout is 16 bytes of table-pointer
 * literals, then one 8-byte literal per root word. */
static void agx_encode_literal32(uint8_t* out, unsigned dst, uint32_t value) {
    out[0] = (uint8_t)(((dst & 0xf) << 4) | 0x0c);
    out[1] = (uint8_t)(0x80 | (value & 0x7f));
    out[2] = (uint8_t)((((dst >> 4) & 3) << 6) |
            (((dst >> 6) & 1) << 3) | 0x02);
    out[3] = (uint8_t)((value >> 24) & 0xfe);
    out[4] = (uint8_t)((value >> 6) & 0x1e);
    out[5] = (uint8_t)((value >> 9) & 0x0c);
    out[6] = (uint8_t)((value >> 13) & 0xff);
    out[7] = (uint8_t)((value >> 21) & 0x0f);
}

static void agx_patch_launch_resources(const agx_shader_desc_t* sd) {
    if (!g_code_cpu || sd == NULL || sd->resource_count > 8 ||
            sd->launch_offset + 16u + 8u * (2u + 2u * sd->resource_count) >
            AGX_CODE_SIZE)
        return;
    uint8_t* lp = g_code_cpu + sd->launch_offset;
    for (unsigned i = 0; i < sd->resource_count; i++) {
        uint64_t orig = sd->resource_va[i];
        if (agx_alias_slot_for_va(orig) < 0)
            continue;
        uint64_t va = agx_resolve_resource_va(orig);
        unsigned low_w = 2u + 2u * i;
        agx_encode_literal32(lp + 16u + 8u * low_w,
                18u + low_w, (uint32_t)va);
        agx_encode_literal32(lp + 16u + 8u * (low_w + 1u),
                18u + low_w + 1u, (uint32_t)(va >> 32));
    }
}

static int agx_dispatch_jobs(const struct agx_job* jobs, uint32_t count,
        const void* params, uint32_t params_size) {
    if (!g_agx_ready || g_agx_wedged)
        return g_agx_wedged ? AGX_ERR_TIMEOUT : AGX_ERR_FAILED;
    if (!jobs || count == 0 || count > 3 || params_size > 0x4000U)
        return AGX_ERR_FAILED;
    uint32_t tgs[3][3];
    uint32_t lcs[3][3];
    uint32_t goffs[3];
    const agx_shader_desc_t* sds[3];
    for (uint32_t j = 0; j < count; j++) {
        int id = jobs[j].shader_id;
        if (id < 0 || id >= (int)(AGX_SHADER_TOTAL + g_dyn_count))
            return AGX_ERR_FAILED;
        if (jobs[j].gx == 0 || jobs[j].gy == 0 || jobs[j].gz == 0)
            return AGX_ERR_FAILED;
        const agx_shader_desc_t* sd = agx_shader_desc((uint32_t)id);
        uint32_t lx = sd->local[0], ly = sd->local[1], lz = sd->local[2];
        if (jobs[j].lx && jobs[j].ly && jobs[j].lz) {
            lx = jobs[j].lx; ly = jobs[j].ly; lz = jobs[j].lz;
        }
        if (!lx || !ly || !lz || lx * ly * lz > 1024u)
            return AGX_ERR_FAILED;
        for (uint32_t k = 0; k < j; k++)
            if (goffs[k] == sd->geom_off)
                return AGX_ERR_FAILED;
        sds[j] = sd;
        goffs[j] = sd->geom_off;
        lcs[j][0] = lx; lcs[j][1] = ly; lcs[j][2] = lz;
        tgs[j][0] = ((jobs[j].gx + lx - 1u) / lx) * lx;
        tgs[j][1] = ((jobs[j].gy + ly - 1u) / ly) * ly;
        tgs[j][2] = ((jobs[j].gz + lz - 1u) / lz) * lz;
    }
    uint32_t seq = g_job_count + 1u;
    uint32_t stamp = 0x100u * seq;
    uint32_t identity = 0x220u + seq;

    agx_drain_fw_events(0);

    if (params_size)
        memcpy(g_params_cpu, params, params_size);

    memcpy(g_work_buf, agx_cjob_work, sizeof(g_work_buf));
    mput32(g_work_buf + 0x004U, seq);
    mput32(g_work_buf + 0x810U, stamp);
    mput32(g_work_buf + 0x820U, identity);
    mput32(g_work_buf + 0x828U, seq - 1u);

    memcpy(g_ms_buf, agx_cjob_microseq, sizeof(g_ms_buf));
    mput32(g_ms_buf + 0x034U, seq);
    mput32(g_ms_buf + 0x050U, identity);
    mput32(g_ms_buf + 0x1b0U, seq);
    mput32(g_ms_buf + 0x200U, identity);
    mput32(g_ms_buf + 0x250U, identity);
    mput32(g_ms_buf + 0x27cU, identity);
    mput32(g_ms_buf + 0x28cU, stamp);

    if (!g_fw_cache_ok && fw_cache_targets() != 0) {
        g_agx_wedged = 1;
        return AGX_ERR_FAILED;
    }
    memcpy(g_fw_work_p, g_work_buf, sizeof(g_work_buf));
    memcpy(g_fw_ms_p, g_ms_buf, sizeof(g_ms_buf));
    fw_w32(g_fw_notif_p, 0x08U, seq);
    fw_w32(g_fw_notif_p, 0x0cU, 0);
    fw_w32(g_fw_priv_p, 0x100U, 1);
    fw_w32(g_fw_stamp_p, 0x80U, stamp - 0x100u);
    fw_w32(g_fw_aux_p, 0, seq);
    if (g_save_cpu)
        memset(g_save_cpu, 0, 0x4000U);
    if (g_marker_cpu)
        memset(g_marker_cpu, 0, 0x4000U);
    fw_w32(g_fw_priv_p, 0x200U, 0);
    fw_w32(g_fw_priv_p, 0x208U, 0);

    for (uint32_t j = 0; j < count; j++)
        agx_patch_launch_resources(sds[j]);

    memset(g_data_cpu, 0, 0x100U);
    mput64(g_data_cpu, CJ_DATA_VA + sds[0]->geom_off);
    for (unsigned i = 0; i < sds[0]->resource_count && i < 8; i++)
        mput64(g_data_cpu + (1 + i) * 8,
                agx_resolve_resource_va(sds[0]->resource_va[i]));
    for (uint32_t j = 0; j < count; j++) {
        uint8_t* gd = g_data_cpu + goffs[j];
        mput32(gd + 0x0U, tgs[j][0] / lcs[j][0]);
        mput32(gd + 0x4U, tgs[j][1] / lcs[j][1]);
        mput32(gd + 0x8U, tgs[j][2] / lcs[j][2]);
    }

    memset(g_cdm_cpu, 0, 0x100U);
    uint32_t coff = 0;
    for (uint32_t j = 0; j < count; j++) {
        uint8_t* rec = g_cdm_cpu + coff;
        uint64_t launch_va = (1ULL << 40) + sds[j]->launch_offset;
        uint64_t shader = ((launch_va >> 6) & 0xffffffffULL) |
                          ((0x40000000ULL | (launch_va >> 40)) << 32);
        mput32(rec + 0x00U, 0x00880000u);
        mput32(rec + 0x04U, 0x01000040u);
        mput64(rec + 0x08U, shader);
        mput32(rec + 0x10U, tgs[j][0]);
        mput32(rec + 0x14U, tgs[j][1]);
        mput32(rec + 0x18U, tgs[j][2]);
        mput32(rec + 0x1cU, lcs[j][0]);
        mput32(rec + 0x20U, lcs[j][1]);
        mput32(rec + 0x24U, lcs[j][2]);
        mput32(rec + 0x28U, (j + 1u < count) ? 0x60000160u : 0x600fffffu);
        coff += 0x2cU;
    }
    mput32(g_cdm_cpu + coff, 0x40000000u);
    mput32(g_cdm_cpu + coff + 4u, 0);
    /* Publish all work/microseq/notifier/data/cdm state before the ring
     * entries that reference it become visible to the firmware. */
    dsb_sy();

    uint32_t first = g_head;
    uint32_t new_head = (first + 1u) % 0x500u;
    uint32_t epoch = g_epoch;
    uint32_t slot = epoch & 0xffu;
    fw_w32(g_fw_ptrs_p, 0x40U, new_head);
    fw_w64(g_fw_ring_p, first * 8u, CJ_WORK_VA);
    uint8_t outer[24];
    memset(outer, 0, sizeof(outer));
    mput64(outer + 0, seq);
    mput64(outer + 8, CJ_Q_VA);
    mput32(outer + 16, 2);
    mput32(outer + 20, new_head | (0x22u << 16) |
            ((seq == 1u) ? (1u << 24) : 0u));
    memcpy(g_fw_outer_p + (uint64_t)slot * 0x18u, outer, sizeof(outer));
    dsb_sy();
    g_head = new_head;
    g_epoch = (epoch + 1u) & 0xffu;
    g_job_count = seq;

    w32(g_sgx_reg, SGX_CHANNEL_PROD_BASE + CJ_OUTER_PROD_OFF, g_epoch);
    if (mbox_send(g_asc_reg, 0x008300000000000aULL, 0x21) != 0) {
        g_agx_wedged = 1;
        return AGX_ERR_FAILED;
    }

    if (!g_stamp_reg)
        g_stamp_reg = (volatile uint32_t*)(void*)(g_fw_stamp_p + 0x80U);
    int done = 0;
    uint32_t cur = 0;
    /* EwokOS usleep(<=200us) is a fine-counter busy spin; spinning for the
     * whole firmware wait kept one g2dd core at ~90% during desktop
     * compositing.  Cover the normal ~340us single-dispatch latency with a
     * bounded 640us spin, then park on scheduler ticks so long raster jobs
     * (5K scanout copies, HUD) do not burn a core while the GPU runs. */
    for (int i = 0; i < 60000; i++) {
        if (i == 0 || (i & 3) == 0) {
            agx_mbox_service(g_asc_reg);
            agx_drain_fw_events(0);
        }
        cur = g_stamp_reg ? *g_stamp_reg : read_fw_u32(CJ_STAMP_VA + 0x80U);
        if ((uint32_t)(cur - stamp) < 0x80000000u) {
            done = 1;
            break;
        }
        /* Park until the next scheduler tick instead of busy-spinning on the
         * completion stamp. The M4 tick runs at 8192Hz, so a 1us request
         * costs zero CPU and wakes within ~122us; keeping the old 640us
         * usleep(10) spin burned ~40% of a core at compositor frame rates. */
        syscall1(SYS_USLEEP, 1);
    }
    if (!done) {
        klog("agx: dispatch timeout shader=%s target=0x%x cur=0x%x\n",
                sds[0]->name, stamp, cur);
        klog("agx: state fwstamp=0x%x ptrs=%u/%u/%u notif=%u/%u/%u cons=%u done=%u prod=%u ev=%u/%u mbox a2i=0x%x i2a=0x%x\n",
                read_fw_u32(CJ_STAMP_VA),
                read_fw_u32(CJ_PTRS_VA),
                read_fw_u32(CJ_PTRS_VA + 0x30U),
                read_fw_u32(CJ_PTRS_VA + 0x40U),
                read_fw_u32(CJ_NOTIFIER_VA + 0x08U),
                read_fw_u32(CJ_NOTIFIER_VA + 0x0cU),
                read_fw_u32(CJ_NOTIFIER_VA + 0x94U),
                r32(g_sgx_reg, SGX_CHANNEL_CONS_BASE + CJ_OUTER_CONS_OFF),
                r32(g_sgx_reg, SGX_CHANNEL_CONS_BASE + CJ_OUTER_CONS_OFF + 8U),
                r32(g_sgx_reg, SGX_CHANNEL_PROD_BASE + CJ_OUTER_PROD_OFF),
                read_fw_u32(FW_EVENT_STATE_VA),
                read_fw_u32(FW_EVENT_STATE_VA + 0x20U),
                r32(g_asc_reg, ASC_A2I_CONTROL), r32(g_asc_reg, ASC_I2A_CONTROL));
        g_agx_wedged = 1;
        return AGX_ERR_TIMEOUT;
    }
    return AGX_OK;
}


/* ---- Batched kllm dispatches (many launches in one firmware Work) ------- */
/* the window sits at the top of the code region (0xdb00 below its end), so
 * dynamic registrations first-fit the whole span below it */
#define AGX_KLLM_DYN_LAUNCH_BASE (AGX_CODE_SIZE - 0xdb00u)
#define AGX_KLLM_DYN_LAUNCH_STRIDE 0x100u
#define AGX_KLLM_MAX_JOBS 195u
#define AGX_KLLM_GEOM_BASE 0x100u
#define AGX_KLLM_GEOM_STRIDE 0x20u
#define AGX_KLLM_PARAM_PAGE 0x10000u
static int g_kllm_tlb_dirty;

/* A compute launch blob ends in an optional relative branch to the shader
 * preamble (10 bytes) followed by the 4-byte STOP. Relocate that branch when
 * the blob is copied to a different code offset. */
static void agx_relocate_launch_branch(uint8_t* lp, uint32_t size, int64_t delta) {
    if (!lp || size < 14u)
        return;
    uint8_t* br = lp + size - 14u;
    if (br[0] != 0x0fu || br[2] != 0x54u)
        return;
    int64_t disp = 0;
    for (unsigned i = 0; i < 6; i++)
        disp |= (int64_t)br[3 + i] << (8 * i);
    if (disp & (1LL << 47))
        disp -= (1LL << 48);
    disp -= delta;
    for (unsigned i = 0; i < 6; i++)
        br[3 + i] = (uint8_t)((uint64_t)disp >> (8 * i));
}

/* ---- Dynamic compute shader registration (kuda m4 BSP) ---------------- */

/* 64B-granularity occupancy of the code region, built lazily from the shared
 * header, every static desc (entry block + main + launch) and the kllm
 * dynamic launch window; dynamic allocations mark it as they go. */
static uint8_t g_code_used[AGX_CODE_SIZE / 64u];
static int g_code_occ_built;

static void agx_code_mark(uint32_t off, uint32_t size) {
    uint32_t first = off / 64u;
    uint32_t last = (off + size + 63u) / 64u;
    for (uint32_t u = first; u < last && u < AGX_CODE_SIZE / 64u; u++)
        g_code_used[u] = 1;
}

/* rollback of a mark applied to a run agx_code_find reported free */
static void agx_code_unmark(uint32_t off, uint32_t size) {
    uint32_t first = off / 64u;
    uint32_t last = (off + size + 63u) / 64u;
    for (uint32_t u = first; u < last && u < AGX_CODE_SIZE / 64u; u++)
        g_code_used[u] = 0;
}

static void agx_code_occ_build(void) {
    if (g_code_occ_built)
        return;
    agx_code_mark(0, 0x340u);   /* shared header + helper tables */
    for (unsigned i = 0; i < AGX_SHADER_TOTAL; i++) {
        const agx_shader_desc_t* sd = agx_shader_desc(i);
        agx_code_mark(sd->entry_offset - 0x80u, 0xc0u);
        agx_code_mark(sd->main_offset, sd->main_size);
        agx_code_mark(sd->launch_offset, sd->launch_size);
    }
    agx_code_mark(AGX_KLLM_DYN_LAUNCH_BASE,
            AGX_KLLM_MAX_JOBS * AGX_KLLM_DYN_LAUNCH_STRIDE);
    g_code_occ_built = 1;
}

/* Entry blocks live in [0x340, 0x7f80) because the launch entry word encodes
 * the entry offset as 9 bits of 64B units (entry < 0x8000). Dynamic mains
 * and launches must not first-fit there: small kernels did, fragmenting the
 * 0xc0 entry slots and hitting "full" at dyn=18 (vk_g3d + llm + suite). */
#define AGX_CODE_ENTRY_HI 0x7f80u
#define AGX_CODE_BODY_LO 0x8000u

/* first-fit run of n free 64B units inside [lo, hi); returns the byte offset
 * or UINT32_MAX. Marks nothing: the caller commits after all slots fit. */
static uint32_t agx_code_find(uint32_t lo, uint32_t hi, uint32_t n) {
    uint32_t run = 0, start = lo / 64u;
    for (uint32_t u = lo / 64u; u < hi / 64u; u++) {
        if (g_code_used[u]) {
            run = 0;
            start = u + 1u;
            continue;
        }
        if (++run == n)
            return start * 64u;
    }
    return UINT32_MAX;
}

/* Content hash for registration dedup: same FNV idiom as the bsp bench
 * cache (bsp_m4_kllm.c). g2dd outlives its clients and has no unregister
 * verb, so without dedup repeated test processes burn all 64 dyn slots
 * (and code region bytes) on identical kernels. */
static uint64_t agx_dyn_hash_bytes(uint64_t h, const uint8_t *p, uint32_t n) {
    for (uint32_t i = 0; i < n; i++) {
        h ^= (uint64_t)p[i];
        h *= 0x100000001b3ULL;
    }
    return h;
}

static uint64_t agx_dyn_hash(const struct agx_compute_shader *cs) {
    const char *name = cs->name ? cs->name : "dyn";
    uint64_t h = 0xcbf29ce484222325ULL;
    h = agx_dyn_hash_bytes(h, (const uint8_t *)name, (uint32_t)strlen(name));
    h = agx_dyn_hash_bytes(h, cs->main, cs->main_size);
    h = agx_dyn_hash_bytes(h, cs->launch, cs->launch_size);
    uint8_t abi[19];
    memcpy(abi, &cs->code_entry, 4);
    memcpy(abi + 4, cs->local, 6);
    abi[10] = cs->resource_count;
    memcpy(abi + 11, cs->resource_binding, 8);
    h = agx_dyn_hash_bytes(h, abi, sizeof(abi));
    return h ? h : 1;
}

int agx_shader_register(const struct agx_compute_shader *cs) {
    const char *name = (cs && cs->name) ? cs->name : "?";
    if (!g_agx_ready || g_agx_wedged || !g_code_cpu) {
        slog("agx: shader register %s: driver not ready (ready=%d wedged=%d)\n",
                name, g_agx_ready, g_agx_wedged);
        return AGX_ERR_FAILED;
    }
    if (!cs || !cs->main || !cs->main_size || !cs->launch ||
            cs->launch_size == 0 ||
            cs->launch_size > AGX_KLLM_DYN_LAUNCH_STRIDE ||
            cs->resource_count > 7u) {
        slog("agx: shader register %s: bad blob (launch=%u rc=%u)\n",
                name, cs ? cs->launch_size : 0, cs ? cs->resource_count : 0);
        return AGX_ERR_FAILED;
    }
    uint32_t lx = cs->local[0], ly = cs->local[1], lz = cs->local[2];
    if (!lx || !ly || !lz || lx * ly * lz > 1024u) {
        slog("agx: shader register %s: bad local %ux%ux%u\n",
                name, lx, ly, lz);
        return AGX_ERR_FAILED;
    }
    for (unsigned i = 0; i < cs->resource_count; i++)
        if (cs->resource_binding[i] > 7u) {
            slog("agx: shader register %s: bad binding %u at %u\n",
                    name, cs->resource_binding[i], i);
            return AGX_ERR_FAILED;
        }
    /* the launch must be the m4_blob branch form: the entry word sits at
     * body+8 (body = end of the (4+2N)*8 literal region), zero placeholder,
     * and the blob ends in a 10B relative branch (0f 00 54 + 48-bit disp)
     * followed by STOP. The branch is the control transfer into the shader;
     * a branchless launch STOPs and the job never retires (device-verified). */
    uint32_t body = (4u + 2u * cs->resource_count) * 8u;
    if (body + 28u + (2u * cs->resource_count + 2u) * 4u + 14u !=
            cs->launch_size ||
            cs->launch[body + 8u] != 0x77u || cs->launch[body + 9u] != 0x01u ||
            cs->launch[body + 15u] != 0x02u) {
        slog("agx: shader register %s: bad launch form (size=%u body=%u)\n",
                name, cs->launch_size, body);
        return AGX_ERR_FAILED;
    }
    const uint8_t* cbr = cs->launch + cs->launch_size - 14u;
    if (cbr[0] != 0x0fu || cbr[2] != 0x54u) {
        slog("agx: shader register %s: launch missing trailing branch\n", name);
        return AGX_ERR_FAILED;
    }

    /* dedup after validation so a malformed blob can never hit the cache */
    uint64_t hash = agx_dyn_hash(cs);
    for (uint32_t i = 0; i < g_dyn_count; i++) {
        if (g_dyn_hashes[i] == hash) {
            slog("agx: shader %s dedup id=%u\n",
                    name, (unsigned)(AGX_SHADER_TOTAL + i));
            return (int)(AGX_SHADER_TOTAL + i);
        }
    }
    if (g_dyn_count >= AGX_DYN_SHADER_MAX) {
        slog("agx: shader register %s: dyn table full (%u)\n",
                name, g_dyn_count);
        return AGX_ERR_FAILED;
    }

    /* entry block: 0xc0 bytes, the branch point (entry = blk+0x80) must fit
     * the launch entry word's 9-bit 64B-unit field (entry < 0x8000). Mains
     * and launches allocate from AGX_CODE_BODY_LO, above the entry table.
     * Slots are found and marked one at a time so they cannot overlap; a
     * failed search rolls the earlier marks back. */
    agx_code_occ_build();
    uint32_t blk = agx_code_find(0x340u, AGX_CODE_ENTRY_HI, 3u);
    if (blk == UINT32_MAX) {
        slog("agx: shader register %s: entry table full (dyn=%u)\n",
                cs->name ? cs->name : "?", g_dyn_count);
        return AGX_ERR_FAILED;
    }
    agx_code_mark(blk, 0xc0u);
    uint32_t main_off = agx_code_find(AGX_CODE_BODY_LO, AGX_CODE_SIZE,
            (cs->main_size + 63u) / 64u);
    if (main_off == UINT32_MAX) {
        agx_code_unmark(blk, 0xc0u);
        slog("agx: shader register %s: code space full (main=%u dyn=%u)\n",
                cs->name ? cs->name : "?", cs->main_size, g_dyn_count);
        return AGX_ERR_FAILED;
    }
    agx_code_mark(main_off, cs->main_size);
    uint32_t launch_off = agx_code_find(AGX_CODE_BODY_LO, AGX_CODE_SIZE,
            (cs->launch_size + 63u) / 64u);
    if (launch_off == UINT32_MAX) {
        agx_code_unmark(blk, 0xc0u);
        agx_code_unmark(main_off, cs->main_size);
        slog("agx: shader register %s: code space full (launch=%u dyn=%u)\n",
                cs->name ? cs->name : "?", cs->launch_size, g_dyn_count);
        return AGX_ERR_FAILED;
    }
    agx_code_mark(launch_off, cs->launch_size);
    uint32_t entry = blk + 0x80u;

    agx_build_entry_block(g_code_cpu + blk, entry, main_off);
    memcpy(g_code_cpu + main_off, cs->main, cs->main_size);
    uint8_t* lp = g_code_cpu + launch_off;
    memcpy(lp, cs->launch, cs->launch_size);
    uint32_t u = entry >> 6;
    lp[body + 10u] = (uint8_t)(0x2au | ((u & 1u) << 7));
    lp[body + 11u] = (uint8_t)(u >> 1);
    /* point the trailing branch at the main's per-threadgroup preamble
     * (main_off + code_entry; code_entry is the preamble offset the packer
     * appended after the per-thread main, or a reference main's own preamble).
     * disp is relative to the branch instruction address;
     * agx_relocate_launch_branch keeps it correct when the blob is copied to
     * the dynamic launch window per dispatch. */
    int64_t bdisp = (int64_t)main_off + (int64_t)cs->code_entry -
        ((int64_t)launch_off + (int64_t)cs->launch_size - 14);
    uint8_t* lbr = lp + cs->launch_size - 14u;
    for (unsigned i = 0; i < 6; i++)
        lbr[3 + i] = (uint8_t)((uint64_t)bdisp >> (8 * i));
    dsb_sy();

    agx_shader_desc_t* sd = &g_dyn_shaders[g_dyn_count];
    memset(sd, 0, sizeof(*sd));
    strncpy(g_dyn_names[g_dyn_count], cs->name ? cs->name : "dyn",
            sizeof(g_dyn_names[0]) - 1u);
    g_dyn_names[g_dyn_count][sizeof(g_dyn_names[0]) - 1u] = '\0';
    sd->name = g_dyn_names[g_dyn_count];
    sd->main = g_code_cpu + main_off;
    sd->main_size = cs->main_size;
    sd->launch = lp;
    sd->launch_size = cs->launch_size;
    sd->entry_offset = entry;
    sd->main_offset = main_off;
    sd->launch_offset = launch_off;
    sd->geom_off = 0xc0u;   /* kllm dispatches carry per-job geometry */
    sd->local[0] = (uint16_t)lx;
    sd->local[1] = (uint16_t)ly;
    sd->local[2] = (uint16_t)lz;
    sd->resource_count = cs->resource_count;
    memcpy(sd->resource_binding, cs->resource_binding,
            cs->resource_count);
    int id = (int)(AGX_SHADER_TOTAL + g_dyn_count);
    g_dyn_hashes[g_dyn_count] = hash;
    g_dyn_count++;
    slog("agx: shader %s registered id=%d entry=0x%x main=0x%x(%u) launch=0x%x(%u)\n",
            sd->name, id, entry, main_off, cs->main_size,
            launch_off, cs->launch_size);
    return id;
}

int agx_shader_register_reference(uint32_t static_id) {
    if (static_id >= AGX_SHADER_TOTAL)
        return AGX_ERR_FAILED;
    const agx_shader_desc_t* sd = agx_shader_desc(static_id);
    /* recover the per-thread code entry (preamble size) from the reference
     * launch's baked trailing branch: target = branch_addr + disp */
    uint32_t code_entry = 0;
    if (sd->launch_size >= 14u) {
        const uint8_t* br = sd->launch + sd->launch_size - 14u;
        if (br[0] == 0x0fu && br[2] == 0x54u) {
            int64_t disp = 0;
            for (unsigned i = 0; i < 6; i++)
                disp |= (int64_t)br[3 + i] << (8 * i);
            if (disp & (1LL << 47))
                disp -= (1LL << 48);
            int64_t target = (int64_t)sd->launch_offset +
                (int64_t)(sd->launch_size - 14u) + disp;
            int64_t ce = target - (int64_t)sd->main_offset;
            if (ce >= 0 && ce < (int64_t)sd->main_size)
                code_entry = (uint32_t)ce;
        }
    }
    struct agx_compute_shader cs;
    memset(&cs, 0, sizeof(cs));
    cs.name = sd->name;
    cs.main = sd->main;
    cs.main_size = sd->main_size;
    cs.launch = sd->launch;
    cs.launch_size = sd->launch_size;
    cs.local[0] = sd->local[0];
    cs.local[1] = sd->local[1];
    cs.local[2] = sd->local[2];
    cs.resource_count = sd->resource_count;
    memcpy(cs.resource_binding, sd->resource_binding, sd->resource_count);
    cs.code_entry = code_entry;
    return agx_shader_register(&cs);
}

int agx_kllm_map(uint64_t va, uint64_t phy, uint32_t bytes) {
    if (!g_agx_ready || bytes == 0 || (va & AGX_PAGE_MASK) ||
            (phy & AGX_PAGE_MASK) || va >= (1ULL << 42))
        return AGX_ERR_FAILED;
    if ((va & AGX_PTE_ADDR_MASK) != va || (phy & ~AGX_PTE_ADDR_MASK))
        return AGX_ERR_FAILED;
    uint64_t len = ((uint64_t)bytes + AGX_PAGE_MASK) & ~AGX_PAGE_MASK;
    if (map_range(g_user_root, 0, va, phy, len, PTE_GPU_SHARED_RW, 1) != 0)
        return AGX_ERR_FAILED;
    g_kllm_tlb_dirty = 1;
    return AGX_OK;
}

void agx_kllm_flush(void) {
    if (!g_kllm_tlb_dirty)
        return;
    agx_tlbi_asid(CJ_ASID);
    dsb_sy();
    g_kllm_tlb_dirty = 0;
}

int agx_dispatch_kllm(const struct agx_kjob* jobs, uint32_t count) {
    if (!g_agx_ready || g_agx_wedged)
        return g_agx_wedged ? AGX_ERR_TIMEOUT : AGX_ERR_FAILED;
    if (!jobs || count == 0 || count > AGX_KLLM_MAX_JOBS)
        return AGX_ERR_FAILED;
    if (g_kllm_tlb_dirty)
        agx_kllm_flush();

    static uint32_t tgs[AGX_KLLM_MAX_JOBS][3];
    static uint32_t lcs[AGX_KLLM_MAX_JOBS][3];
    static uint32_t goffs[AGX_KLLM_MAX_JOBS];
    static uint32_t loffs[AGX_KLLM_MAX_JOBS];
    static const agx_shader_desc_t* sds[AGX_KLLM_MAX_JOBS];
    uint32_t param_off = 0;
    for (uint32_t j = 0; j < count; j++) {
        int id = jobs[j].shader_id;
        if (id < 0 || id >= (int)(AGX_SHADER_TOTAL + g_dyn_count))
            return AGX_ERR_FAILED;
        if (jobs[j].gx == 0 || jobs[j].gy == 0 || jobs[j].gz == 0)
            return AGX_ERR_FAILED;
        const agx_shader_desc_t* sd = agx_shader_desc((uint32_t)id);
        uint32_t lx = sd->local[0], ly = sd->local[1], lz = sd->local[2];
        if (!lx || !ly || !lz || lx * ly * lz > 1024u)
            return AGX_ERR_FAILED;
        uint32_t poff = param_off;
        uint32_t psz = jobs[j].params_size;
        if (psz > 256u || psz > AGX_KLLM_PARAM_PAGE - poff)
            return AGX_ERR_FAILED;
        if (psz && !jobs[j].params)
            return AGX_ERR_FAILED;
        if (psz)
            memcpy(g_params_cpu + poff, jobs[j].params, psz);
        param_off = (poff + psz + 255u) & ~255u;
        uint32_t join_size = sd->launch_size;
        uint32_t loff = AGX_KLLM_DYN_LAUNCH_BASE + j * AGX_KLLM_DYN_LAUNCH_STRIDE;
        if ((loff & 63u) || loff + join_size > AGX_CODE_SIZE)
            return AGX_ERR_FAILED;
        uint32_t goff = AGX_KLLM_GEOM_BASE + j * AGX_KLLM_GEOM_STRIDE;
        goffs[j] = goff;
        loffs[j] = loff;
        sds[j] = sd;
        lcs[j][0] = lx; lcs[j][1] = ly; lcs[j][2] = lz;
        tgs[j][0] = jobs[j].gx * lx;
        tgs[j][1] = jobs[j].gy * ly;
        tgs[j][2] = jobs[j].gz * lz;
        uint8_t* lp = g_code_cpu + loff;
        memcpy(lp, sd->launch, join_size);
        agx_relocate_launch_branch(lp, join_size,
                (int64_t)loff - (int64_t)sd->launch_offset);
        uint64_t gva = CJ_DATA_VA + goff;
        agx_encode_literal32(lp + 16u, 18u, (uint32_t)gva);
        agx_encode_literal32(lp + 24u, 19u, (uint32_t)(gva >> 32));
        for (unsigned i = 0; i < sd->resource_count && i < 8; i++) {
            unsigned b = sd->resource_binding[i];
            uint64_t va = b == 3u ? (AGX_PARAMS_VA + poff) : jobs[j].res_va[b];
            if (!va)
                return AGX_ERR_FAILED;
            unsigned low_w = 2u + 2u * i;
            agx_encode_literal32(lp + 16u + 8u * low_w, 18u + low_w,
                    (uint32_t)va);
            agx_encode_literal32(lp + 16u + 8u * (low_w + 1u),
                    18u + low_w + 1u, (uint32_t)(va >> 32));
        }
    }
    (void)agx_patch_launch_resources;

    uint32_t seq = g_job_count + 1u;
    uint32_t stamp = 0x100u * seq;
    uint32_t identity = 0x220u + seq;
    agx_drain_fw_events(0);

    memcpy(g_work_buf, agx_cjob_work, sizeof(g_work_buf));
    mput32(g_work_buf + 0x004U, seq);
    mput32(g_work_buf + 0x810U, stamp);
    mput32(g_work_buf + 0x820U, identity);
    mput32(g_work_buf + 0x828U, seq - 1u);
    memcpy(g_ms_buf, agx_cjob_microseq, sizeof(g_ms_buf));
    mput32(g_ms_buf + 0x034U, seq);
    mput32(g_ms_buf + 0x050U, identity);
    mput32(g_ms_buf + 0x1b0U, seq);
    mput32(g_ms_buf + 0x200U, identity);
    mput32(g_ms_buf + 0x250U, identity);
    mput32(g_ms_buf + 0x27cU, identity);
    mput32(g_ms_buf + 0x28cU, stamp);

    if (!g_fw_cache_ok && fw_cache_targets() != 0) {
        g_agx_wedged = 1;
        return AGX_ERR_FAILED;
    }
    memcpy(g_fw_work_p, g_work_buf, sizeof(g_work_buf));
    memcpy(g_fw_ms_p, g_ms_buf, sizeof(g_ms_buf));
    fw_w32(g_fw_notif_p, 0x08U, seq);
    fw_w32(g_fw_notif_p, 0x0cU, 0);
    fw_w32(g_fw_priv_p, 0x100U, 1);
    fw_w32(g_fw_stamp_p, 0x80U, stamp - 0x100u);
    fw_w32(g_fw_aux_p, 0, seq);
    if (g_save_cpu)
        memset(g_save_cpu, 0, 0x4000U);
    if (g_marker_cpu)
        memset(g_marker_cpu, 0, 0x4000U);
    fw_w32(g_fw_priv_p, 0x200U, 0);
    fw_w32(g_fw_priv_p, 0x208U, 0);

    /* Header table (unused by literal-root compute launches) plus per-job
     * geometry words: group counts for x/y/z. */
    memset(g_cdm_cpu, 0, (size_t)count * 0x2cU + 16u);
    memset(g_data_cpu, 0, 0x100U);
    mput64(g_data_cpu, CJ_DATA_VA + goffs[0]);
    for (unsigned i = 0; i < sds[0]->resource_count && i < 8; i++) {
        unsigned b = sds[0]->resource_binding[i];
        uint64_t va = b == 3u ? (AGX_PARAMS_VA) : jobs[0].res_va[b];
        mput64(g_data_cpu + (1 + i) * 8, va);
    }
    for (uint32_t j = 0; j < count; j++) {
        uint8_t* gd = g_data_cpu + goffs[j];
        mput32(gd + 0x0U, jobs[j].gx);
        mput32(gd + 0x4U, jobs[j].gy);
        mput32(gd + 0x8U, jobs[j].gz);
        uint8_t* rec = g_cdm_cpu + (size_t)j * 0x2cU;
        uint64_t launch_va = (1ULL << 40) + loffs[j];
        uint64_t shader = ((launch_va >> 6) & 0xffffffffULL) |
                          ((0x40000000ULL | (launch_va >> 40)) << 32);
        mput32(rec + 0x00U, 0x00880000u);
        mput32(rec + 0x04U, 0x01000040u);
        mput64(rec + 0x08U, shader);
        mput32(rec + 0x10U, tgs[j][0]);
        mput32(rec + 0x14U, tgs[j][1]);
        mput32(rec + 0x18U, tgs[j][2]);
        mput32(rec + 0x1cU, lcs[j][0]);
        mput32(rec + 0x20U, lcs[j][1]);
        mput32(rec + 0x24U, lcs[j][2]);
        mput32(rec + 0x28U, (j + 1u < count) ? 0x60000160u : 0x600fffffu);
    }
    mput32(g_cdm_cpu + (size_t)count * 0x2cU, 0x40000000u);
    mput32(g_cdm_cpu + (size_t)count * 0x2cU + 4u, 0);
    dsb_sy();

    uint32_t first = g_head;
    uint32_t new_head = (first + 1u) % 0x500u;
    uint32_t epoch = g_epoch;
    uint32_t slot = epoch & 0xffu;
    fw_w32(g_fw_ptrs_p, 0x40U, new_head);
    fw_w64(g_fw_ring_p, first * 8u, CJ_WORK_VA);
    uint8_t outer[24];
    memset(outer, 0, sizeof(outer));
    mput64(outer + 0, seq);
    mput64(outer + 8, CJ_Q_VA);
    mput32(outer + 16, 2);
    mput32(outer + 20, new_head | (0x22u << 16) |
            ((seq == 1u) ? (1u << 24) : 0u));
    memcpy(g_fw_outer_p + (uint64_t)slot * 0x18u, outer, sizeof(outer));
    dsb_sy();
    g_head = new_head;
    g_epoch = (epoch + 1u) & 0xffu;
    g_job_count = seq;

    w32(g_sgx_reg, SGX_CHANNEL_PROD_BASE + CJ_OUTER_PROD_OFF, g_epoch);
    if (mbox_send(g_asc_reg, 0x008300000000000aULL, 0x21) != 0) {
        g_agx_wedged = 1;
        return AGX_ERR_FAILED;
    }
    if (!g_stamp_reg)
        g_stamp_reg = (volatile uint32_t*)(void*)(g_fw_stamp_p + 0x80U);
    int done = 0;
    uint32_t cur = 0;
    /* Park on scheduler ticks between stamp polls: the M4 tick runs at
     * 8192Hz, so a 1us request costs zero CPU and wakes within ~122us.
     * Busy-spinning the whole firmware wait burned a core (device-verified:
     * a spin-first window never caught completion, the wait is real GPU
     * work plus the fixed per-Work firmware latency). */
    for (int i = 0; i < 60000; i++) {
        if (i == 0 || (i & 3) == 0) {
            agx_mbox_service(g_asc_reg);
            agx_drain_fw_events(0);
        }
        cur = g_stamp_reg ? *g_stamp_reg : read_fw_u32(CJ_STAMP_VA + 0x80U);
        if ((uint32_t)(cur - stamp) < 0x80000000u) {
            done = 1;
            break;
        }
        syscall1(SYS_USLEEP, 1);
    }
    if (!done) {
        klog("agx: dispatch timeout shader=%s target=0x%x cur=0x%x\n",
                sds[0]->name, stamp, cur);
        klog("agx: state fwstamp=0x%x ptrs=%u/%u/%u notif=%u/%u/%u cons=%u done=%u prod=%u ev=%u/%u mbox a2i=0x%x i2a=0x%x\n",
                read_fw_u32(CJ_STAMP_VA),
                read_fw_u32(CJ_PTRS_VA),
                read_fw_u32(CJ_PTRS_VA + 0x30U),
                read_fw_u32(CJ_PTRS_VA + 0x40U),
                read_fw_u32(CJ_NOTIFIER_VA + 0x08U),
                read_fw_u32(CJ_NOTIFIER_VA + 0x0cU),
                read_fw_u32(CJ_NOTIFIER_VA + 0x94U),
                r32(g_sgx_reg, SGX_CHANNEL_CONS_BASE + CJ_OUTER_CONS_OFF),
                r32(g_sgx_reg, SGX_CHANNEL_CONS_BASE + CJ_OUTER_CONS_OFF + 8U),
                r32(g_sgx_reg, SGX_CHANNEL_PROD_BASE + CJ_OUTER_PROD_OFF),
                read_fw_u32(FW_EVENT_STATE_VA),
                read_fw_u32(FW_EVENT_STATE_VA + 0x20U),
                r32(g_asc_reg, ASC_A2I_CONTROL), r32(g_asc_reg, ASC_I2A_CONTROL));
        /* mirror to /dev/log: UART klog is unreadable over ssh */
        slog("agx: kllm timeout shader=%s target=0x%x cur=0x%x fwstamp=0x%x "
                "cons=%u done=%u prod=%u ev=%u/%u\n",
                sds[0]->name, stamp, cur, read_fw_u32(CJ_STAMP_VA),
                r32(g_sgx_reg, SGX_CHANNEL_CONS_BASE + CJ_OUTER_CONS_OFF),
                r32(g_sgx_reg, SGX_CHANNEL_CONS_BASE + CJ_OUTER_CONS_OFF + 8U),
                r32(g_sgx_reg, SGX_CHANNEL_PROD_BASE + CJ_OUTER_PROD_OFF),
                read_fw_u32(FW_EVENT_STATE_VA),
                read_fw_u32(FW_EVENT_STATE_VA + 0x20U));
        g_agx_wedged = 1;
        return AGX_ERR_TIMEOUT;
    }
    return AGX_OK;
}

int agx_dispatch(int shader_id, const void* params, uint32_t params_size,
        uint32_t gx, uint32_t gy, uint32_t gz) {
    struct agx_job job;
    job.shader_id = shader_id;
    job.gx = gx; job.gy = gy; job.gz = gz;
    job.lx = job.ly = job.lz = 0;
    return agx_dispatch_jobs(&job, 1, params, params_size);
}

int agx_dispatch_batch(const struct agx_job* jobs, uint32_t count) {
    return agx_dispatch_jobs(jobs, count, NULL, 0);
}

int agx_ready(void) {
    return g_agx_ready && !g_agx_wedged;
}

uint32_t agx_fw_bundle_read32(uint32_t offset) {
    if (!g_agx_ready || offset > 0x20000u - 4u)
        return 0xffffffffu;
    return read_fw_u32(BUNDLE_ADDRESS + offset);
}

uint32_t agx_sgx_read32(uint32_t offset) {
    if (!g_sgx_reg || offset > APPLE_M4_GPU_SGX_SIZE - 4u)
        return 0xffffffffu;
    return r32(g_sgx_reg, offset);
}

int agx_upload_initdata(uint64_t asc, uint64_t sgx) {
    if (agx_setup_memory() != 0) {
        klog("agx: memory setup failed\n");
        return -1;
    }
    for (int i = 0; i < 12; i++) {
        uint32_t cons = SGX_CHANNEL_CONS_BASE + g_work_states[i][0];
        uint32_t prod = SGX_CHANNEL_PROD_BASE + g_work_states[i][1];
        w32(sgx, cons, 0);
        w32(sgx, cons + 8, 0);
        w32(sgx, prod, 0);
    }
    w32(sgx, SGX_CHANNEL_CONS_BASE + 0xc0, 0);
    w32(sgx, SGX_CHANNEL_CONS_BASE + 0xc8, 0);
    w32(sgx, SGX_CHANNEL_PROD_BASE + 0x60, 1);

    uint64_t publish = (0x81ULL << 48) | (ROOT_ADDRESS & ((1ULL << 44) - 1));
    klog("agx: publish initdata va=0x%llx msg=0x%llx\n",
            (unsigned long long)ROOT_ADDRESS, (unsigned long long)publish);
    if (mbox_send(asc, publish, 0x20) != 0)
        return -1;
    if (wait_status(asc, cond_init_ready, "initdata ready", 10000) != 0)
        return -1;
    klog("agx: initdata ack ready\n");

    if (write_fw_bytes(BUNDLE_ADDRESS + 0x1df40ULL, agx_boot_opening_control, 0x80) != 0)
        return -1;
    w32(sgx, SGX_CHANNEL_PROD_BASE + 0x60, 3);

    if (write_fw_u64(0xfffffc2000034f88ULL, 0xfffffc2181000000ULL) != 0 ||
            write_fw_u64(0xfffffc2000034f90ULL, 0xfffffc2181008000ULL) != 0 ||
            write_fw_u32(0xfffffc2000034fd4ULL, 1) != 0)
        return -1;
    agx_tlbi();
    dsb_sy();
    usleep(100000);
    if (mbox_send(asc, (0x84ULL << 48) | 0x11, 0x21) != 0)
        return -1;
    int ctrl_ok = 0;
    for (int i = 0; i < 10000; i++) {
        agx_mbox_service(asc);
        if (r32(sgx, SGX_CHANNEL_CONS_BASE + 0xc0) == 3 &&
                r32(sgx, SGX_CHANNEL_CONS_BASE + 0xc8) == 3 &&
                r32(sgx, SGX_CHANNEL_PROD_BASE + 0x60) == 3 &&
                read_fw_u32(0xfffffc200003f19cULL) == 1) {
            ctrl_ok = 1;
            break;
        }
        usleep(1000);
    }
    if (!ctrl_ok) {
        klog("agx: opening control timeout cursors %u/%u/%u stat=%u\n",
                r32(sgx, SGX_CHANNEL_CONS_BASE + 0xc0),
                r32(sgx, SGX_CHANNEL_CONS_BASE + 0xc8),
                r32(sgx, SGX_CHANNEL_PROD_BASE + 0x60),
                read_fw_u32(0xfffffc200003f19cULL));
        return -1;
    }
    klog("agx: opening control accepted\n");

    write_fw_u32(0xfffffc200003f190ULL, 0);
    write_fw_u32(0xfffffc200003f198ULL, 0);
    if (write_fw_bytes(BUNDLE_ADDRESS + 0x16240ULL, agx_boot_ring_slot, 0x18) != 0)
        return -1;
    w32(sgx, SGX_CHANNEL_PROD_BASE + 0x20, 1);
    if (wait_status(asc, cond_opening_ctrl, "opening flist", 10000) != 0)
        return -1;
    klog("agx: opening flist committed\n");
    if (mbox_send(asc, 0x0083000000000001ULL, 0x21) != 0)
        return -1;
    int bar_ok = 0;
    for (int i = 0; i < 10000; i++) {
        agx_mbox_service(asc);
        if (r32(sgx, SGX_CHANNEL_CONS_BASE + 0x40) == 1 &&
                r32(sgx, SGX_CHANNEL_CONS_BASE + 0x48) == 1 &&
                read_fw_u32(BOOT_POINTERS + 0x30) == 2) {
            bar_ok = 1;
            break;
        }
        usleep(1000);
    }
    if (!bar_ok) {
        klog("agx: opening barrier timeout cons=%u/%u ptr=%u\n",
                r32(sgx, SGX_CHANNEL_CONS_BASE + 0x40),
                r32(sgx, SGX_CHANNEL_CONS_BASE + 0x48),
                read_fw_u32(BOOT_POINTERS + 0x30));
        return -1;
    }
    klog("agx: microsequence firmware live\n");
    return 0;
}

int agx_init(void) {
    if (g_agx_ready)
        return 0;
    if (g_agx_wedged)
        return -1;
    if (agx_hw_boot() != 0)
        return -1;
    if (agx_upload_initdata(g_asc_reg, g_sgx_reg) != 0)
        return -1;
    if (agx_compute_bringup(g_asc_reg, g_sgx_reg) != 0)
        return -1;
    if (agx_setup_compute_vm() != 0)
        return -1;
    agx_drain_fw_events(0);
    g_agx_ready = 1;
    klog("agx: ready shaders=%u\n", (unsigned)AGX_SHADER_TOTAL);
    return 0;
}
