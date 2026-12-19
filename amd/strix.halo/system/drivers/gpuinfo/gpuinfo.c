#include <bsp/bsp_amdgpu.h>
#include <sysinfo.h>
#include <x86_platform.h>
#include <ewoksys/syscall.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>

#include <sys/shm.h>
#include <ewoksys/shm.h>

#include "fill_u32_gfx1151.h"
#include "add3_gfx1151.h"

static uint16_t rd16(const uint8_t* p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t rd32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint32_t table_word(const uint8_t* t, uint32_t size, uint32_t off) {
    return off + 4 <= size ? rd32(t + off) : 0xffffffffu;
}

static void dump_gc_info(const void* data, uint32_t size) {
    const uint8_t* t = NULL;
    uint32_t ts = 0;
    if(bsp_amdgpu_discovery_table(data, size, 0x4347u, &t, &ts) != 0) {
        printf("gpuinfo: GC info table missing\n");
        return;
    }
    uint16_t vmaj = rd16(t + 4);
    uint16_t vmin = rd16(t + 6);
    uint32_t tlen = rd32(t + 8);
    printf("gpuinfo: GC info v%u.%u len=%u", (unsigned)vmaj, (unsigned)vmin,
            (unsigned)tlen);
    if(vmaj == 1) {
        printf(" se=%u wgp0/sa=%u wgp1/sa=%u rb/se=%u gl2c=%u gprs=%u "
               "wave=%u max_waves/simd=%u scratch/cu=%u lds=%u "
               "sc/se=%u sa/se=%u gl2a=%u gl2c/gpu=%u\n",
                (unsigned)table_word(t, ts, 12),
                (unsigned)table_word(t, ts, 16),
                (unsigned)table_word(t, ts, 20),
                (unsigned)table_word(t, ts, 24),
                (unsigned)table_word(t, ts, 28),
                (unsigned)table_word(t, ts, 32),
                (unsigned)table_word(t, ts, 56),
                (unsigned)table_word(t, ts, 60),
                (unsigned)table_word(t, ts, 64),
                (unsigned)table_word(t, ts, 68),
                (unsigned)table_word(t, ts, 72),
                (unsigned)table_word(t, ts, 76),
                (unsigned)table_word(t, ts, 84),
                (unsigned)table_word(t, ts, 132));
    } else if(vmaj == 2) {
        printf(" se=%u cu/sh=%u sh/se=%u rb/se=%u tccs=%u gprs=%u "
               "wave=%u max_waves/simd=%u scratch/cu=%u lds=%u sc/se=%u\n",
                (unsigned)table_word(t, ts, 12),
                (unsigned)table_word(t, ts, 16),
                (unsigned)table_word(t, ts, 20),
                (unsigned)table_word(t, ts, 24),
                (unsigned)table_word(t, ts, 28),
                (unsigned)table_word(t, ts, 32),
                (unsigned)table_word(t, ts, 56),
                (unsigned)table_word(t, ts, 60),
                (unsigned)table_word(t, ts, 64),
                (unsigned)table_word(t, ts, 68),
                (unsigned)table_word(t, ts, 72));
    } else {
        printf("\n");
    }
}

static void dump_ip_regs(const void* data, uint32_t size) {
    bsp_amdgpu_ip_t gc, mp0, mp1, mmhub;
    int have_gc = bsp_amdgpu_discovery_ip(data, size, 0, 11, 0, &gc) == 0;
    int have_mp0 = bsp_amdgpu_discovery_ip(data, size, 0, 255, 0, &mp0) == 0;
    int have_mp1 = bsp_amdgpu_discovery_ip(data, size, 0, 1, 0, &mp1) == 0;
    int have_mmhub = bsp_amdgpu_discovery_ip(data, size, 0, 34, 0, &mmhub) == 0;

    printf("gpuinfo: BAR5=%llx BAR2=%llx BAR0=%llx VRAM=%u MB "
           "ip-discovery=%08x\n",
            (unsigned long long)bsp_amdgpu_regbar_base(),
            (unsigned long long)bsp_amdgpu_doorbell_base(),
            (unsigned long long)bsp_amdgpu_fb_aperture_base(),
            (unsigned)bsp_amdgpu_vram_mb(),
            (unsigned)bsp_amdgpu_rreg(0x16a00));

    if(have_gc && gc.base_count > 0) {
        uint32_t b0 = bsp_amdgpu_ip_reg_base(&gc, 0);
        uint32_t b1 = gc.base_count > 1 ?
                bsp_amdgpu_ip_reg_base(&gc, 1) : UINT32_MAX;
        printf("gpuinfo: GC regs grbm_status=%08x grbm_status2=%08x\n",
                (unsigned)bsp_amdgpu_rreg(b0 + 0x0da4u),
                (unsigned)bsp_amdgpu_rreg(b0 + 0x0da2u));
        printf("gpuinfo: SDMA0 status=%08x status1=%08x ucode_cksum=%08x "
               "cntl=%08x int_status=%08x\n",
                (unsigned)bsp_amdgpu_rreg(b0 + 0x0025u),
                (unsigned)bsp_amdgpu_rreg(b0 + 0x0026u),
                (unsigned)bsp_amdgpu_rreg(b0 + 0x0029u),
                (unsigned)bsp_amdgpu_rreg(b0 + 0x001cu),
                (unsigned)bsp_amdgpu_rreg(b0 + 0x0070u));
        printf("gpuinfo: SDMA0 q0 rb_cntl=%08x rb_base=%08x/%08x "
               "rptr=%08x/%08x wptr=%08x/%08x\n",
                (unsigned)bsp_amdgpu_rreg(b0 + 0x0080u),
                (unsigned)bsp_amdgpu_rreg(b0 + 0x0081u),
                (unsigned)bsp_amdgpu_rreg(b0 + 0x0082u),
                (unsigned)bsp_amdgpu_rreg(b0 + 0x0083u),
                (unsigned)bsp_amdgpu_rreg(b0 + 0x0084u),
                (unsigned)bsp_amdgpu_rreg(b0 + 0x0085u),
                (unsigned)bsp_amdgpu_rreg(b0 + 0x0086u));
        if(b1 != UINT32_MAX) {
            printf("gpuinfo: CP/RLC me_cntl=%08x mec_cntl=%08x rlc_cntl=%08x "
                   "bootload=%08x gpm0=%08x\n",
                    (unsigned)bsp_amdgpu_rreg(b1 + 0x0803u),
                    (unsigned)bsp_amdgpu_rreg(b1 + 0x0802u),
                    (unsigned)bsp_amdgpu_rreg(b1 + 0x4c00u),
                    (unsigned)bsp_amdgpu_rreg(b1 + 0x4e82u),
                    (unsigned)bsp_amdgpu_rreg(b1 + 0x4c63u));
            printf("gpuinfo: IMU scratch0=%08x scratch10=%08x core_ctrl=%08x "
                   "core_status=%08x reset_ctrl=%08x\n",
                    (unsigned)bsp_amdgpu_rreg(b1 + 0x4068u),
                    (unsigned)bsp_amdgpu_rreg(b1 + 0x4072u),
                    (unsigned)bsp_amdgpu_rreg(b1 + 0x40b6u),
                    (unsigned)bsp_amdgpu_rreg(b1 + 0x40b7u),
                    (unsigned)bsp_amdgpu_rreg(b1 + 0x40bcu));
            printf("gpuinfo: IMU iram_addr=%08x dram_addr=%08x "
                   "access0=%08x access1=%08x\n",
                    (unsigned)bsp_amdgpu_rreg(b1 + 0x5f90u),
                    (unsigned)bsp_amdgpu_rreg(b1 + 0x40fcu),
                    (unsigned)bsp_amdgpu_rreg(b1 + 0x4040u),
                    (unsigned)bsp_amdgpu_rreg(b1 + 0x4041u));
        }
        printf("gpuinfo: GC VM fb_loc=%08x/%08x aperture=%08x/%08x\n",
                (unsigned)bsp_amdgpu_rreg(b0 + 0x167cu),
                (unsigned)bsp_amdgpu_rreg(b0 + 0x167du),
                (unsigned)bsp_amdgpu_rreg(b0 + 0x1681u),
                (unsigned)bsp_amdgpu_rreg(b0 + 0x1682u));
    }
    if(have_mmhub && mmhub.base_count > 1) {
        uint32_t b1 = bsp_amdgpu_ip_reg_base(&mmhub, 1);
        printf("gpuinfo: MMHUB VB fb_loc=%08x/%08x aperture=%08x/%08x "
               "fb_offset=%08x\n",
                (unsigned)bsp_amdgpu_rreg(b1 + 0x09ecu),
                (unsigned)bsp_amdgpu_rreg(b1 + 0x09edu),
                (unsigned)bsp_amdgpu_rreg(b1 + 0x09f1u),
                (unsigned)bsp_amdgpu_rreg(b1 + 0x09f2u),
                (unsigned)bsp_amdgpu_rreg(b1 + 0x09d7u));
    }
    if(have_mp0 && mp0.base_count > 0) {
        uint32_t b = bsp_amdgpu_ip_reg_base(&mp0, 0);
        printf("gpuinfo: MP0 c2pmsg33=%08x c2pmsg35=%08x c2pmsg36=%08x "
               "c2pmsg58=%08x c2pmsg81=%08x\n",
                (unsigned)bsp_amdgpu_rreg(b + 0x0061u),
                (unsigned)bsp_amdgpu_rreg(b + 0x0063u),
                (unsigned)bsp_amdgpu_rreg(b + 0x0064u),
                (unsigned)bsp_amdgpu_rreg(b + 0x007au),
                (unsigned)bsp_amdgpu_rreg(b + 0x0091u));
    }
    if(have_mp1 && mp1.base_count > 0) {
        uint32_t b = bsp_amdgpu_ip_reg_base(&mp1, 0);
        printf("gpuinfo: MP1 c2pmsg33=%08x c2pmsg35=%08x c2pmsg36=%08x "
               "c2pmsg58=%08x c2pmsg66=%08x c2pmsg81=%08x "
               "c2pmsg82=%08x c2pmsg90=%08x\n",
                (unsigned)bsp_amdgpu_rreg(b + 0x0261u),
                (unsigned)bsp_amdgpu_rreg(b + 0x0263u),
                (unsigned)bsp_amdgpu_rreg(b + 0x0264u),
                (unsigned)bsp_amdgpu_rreg(b + 0x027au),
                (unsigned)bsp_amdgpu_rreg(b + 0x0282u),
                (unsigned)bsp_amdgpu_rreg(b + 0x0291u),
                (unsigned)bsp_amdgpu_rreg(b + 0x0292u),
                (unsigned)bsp_amdgpu_rreg(b + 0x029au));
    }
}

#define VRAM_PROBE_VA    0x8201000000ULL
#define VRAM_PROBE_OFF   0x1E000000ULL

static void vram_probe(void) {
    sys_info_t si;
    syscall2(SYS_GET_SYS_INFO, (ewokos_addr_t)&si, sizeof(si));
    const x86_platform_data_t *pd = x86_platform_data_of(si);
    printf("gpuinfo: fb=%llx %ux%u bpp=%u pitch=%u\n",
            (unsigned long long)pd->fb.phy_base, (unsigned)pd->fb.width,
            (unsigned)pd->fb.height, (unsigned)pd->fb.bpp,
            (unsigned)pd->fb.pitch);
    uint64_t phy = bsp_amdgpu_fb_aperture_base() + VRAM_PROBE_OFF;
    if (syscall3(SYS_MEM_MAP_NOCACHE, VRAM_PROBE_VA,
            (ewokos_addr_t)phy, 4096) != VRAM_PROBE_VA) {
        printf("gpuinfo: VRAM map at %llx failed\n", (unsigned long long)phy);
        return;
    }
    volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)VRAM_PROBE_VA;
    uint32_t old = p[0];
    p[0] = 0x5aa5c33c;
    __sync_synchronize();
    uint32_t got = p[0];
    p[0] = old;
    __sync_synchronize();
    uint32_t restored = p[0];
    printf("gpuinfo: VRAM probe off=%llx mc=%llx old=%08x read=%08x "
           "restored=%08x\n",
            (unsigned long long)VRAM_PROBE_OFF,
            (unsigned long long)(0x8000000000ULL + VRAM_PROBE_OFF),
            (unsigned)old, (unsigned)got, (unsigned)restored);
    syscall2(SYS_MEM_UNMAP, VRAM_PROBE_VA, 4096);
}

#define PSP_VRAM_BASE    0x8201000000ULL
#define PSP_VRAM_OFF     0x1E000000ULL
#define PSP_RING_OFF     0x000000ULL
#define PSP_CMD_OFF      0x001000ULL
#define PSP_FENCE_OFF    0x002000ULL
#define PSP_FWPRI_OFF    0x100000ULL
#define PSP_VRAM_SIZE    0x01000000ULL
#define PSP_GPU_BASE     0x8000000000ULL
#define PSP_RING_SIZE    0x1000U
#define PSP_MBOX_READY   0x80000000U
#define PSP_MBOX_MASK    0x8000ffffU

static volatile uint8_t *_psp_vram;
static uint32_t _psp_mp0;

static uint32_t psp_reg(uint32_t off) {
    return bsp_amdgpu_rreg(_psp_mp0 + off);
}
static void psp_wreg(uint32_t off, uint32_t v) {
    bsp_amdgpu_wreg(_psp_mp0 + off, v);
}
static uint32_t psp_get32(const volatile uint8_t *p, uint32_t off) {
    return p[off] | ((uint32_t)p[off + 1] << 8) |
           ((uint32_t)p[off + 2] << 16) | ((uint32_t)p[off + 3] << 24);
}
static void psp_put32(volatile uint8_t *p, uint32_t off, uint32_t v) {
    p[off] = (uint8_t)v;
    p[off + 1] = (uint8_t)(v >> 8);
    p[off + 2] = (uint8_t)(v >> 16);
    p[off + 3] = (uint8_t)(v >> 24);
}

static int psp_wait_mbox(uint32_t off, uint32_t mask, uint32_t want,
        int timeout_ms) {
    for(int i = 0; i < timeout_ms; i++) {
        uint32_t v = psp_reg(off);
        if((v & mask) == want)
            return 0;
        usleep(1000);
    }
    return -1;
}

#define GCVM_GART_OFF    0x400000ULL
#define GCVM_DUMMY_OFF   0x500000ULL
#define GCVM_GART_SIZE   0x00100000U
#define GCVM_GART_START  0x7fff00000000ULL
#define GCVM_GART_END    0x7fff1fffffffULL
#define GCVM_PTE_FLAGS   (1ULL | (1ULL << 2) | (1ULL << 4) | (1ULL << 5) | \
                          (1ULL << 6) | (3ULL << 48))

static int gmc_gart_prepare(const void *data, uint32_t size,
        uint32_t *out_mmhub1, uint64_t *out_fb_base, uint64_t *out_fb_end,
        uint64_t *out_gart_pa, uint64_t *out_dummy_pa) {
    bsp_amdgpu_ip_t mmhub;
    if(bsp_amdgpu_discovery_ip(data, size, 0, 34, 0, &mmhub) != 0 ||
            mmhub.base_count < 2) {
        printf("gpuinfo: MMHUB block missing\n");
        return -1;
    }
    uint32_t mmhub1 = bsp_amdgpu_ip_reg_base(&mmhub, 1);
    uint64_t fb_base = (uint64_t)(bsp_amdgpu_rreg(mmhub1 + 0x9ecu) & 0xffffffu) << 24;
    uint64_t vram_bytes = (uint64_t)bsp_amdgpu_vram_mb() << 20;
    uint64_t fb_end = fb_base + vram_bytes - 1;
    if(vram_bytes == 0) {
        uint32_t top = bsp_amdgpu_rreg(mmhub1 + 0x9edu) & 0xffffffu;
        fb_end = ((uint64_t)top << 24) + (1ULL << 24) - 1;
    }
    uint64_t vram_off = (uint64_t)(bsp_amdgpu_rreg(mmhub1 + 0x9d7u) & 0xffffffu) << 24;
    uint64_t gart_mc = PSP_GPU_BASE + PSP_VRAM_OFF + GCVM_GART_OFF;
    uint64_t dummy_mc = PSP_GPU_BASE + PSP_VRAM_OFF + GCVM_DUMMY_OFF;
    uint64_t gart_pa = gart_mc - fb_base + vram_off;
    uint64_t dummy_pa = dummy_mc - fb_base + vram_off;
    volatile uint64_t *gart = (volatile uint64_t *)(_psp_vram + GCVM_GART_OFF);
    for(uint32_t i = 0; i < GCVM_GART_SIZE / 8; i++)
        gart[i] = (dummy_pa & ~0xfffULL) | GCVM_PTE_FLAGS;
    volatile uint8_t *dummy = _psp_vram + GCVM_DUMMY_OFF;
    for(uint32_t i = 0; i < 4096; i++)
        dummy[i] = 0;
    __sync_synchronize();
    *out_mmhub1 = mmhub1;
    *out_fb_base = fb_base;
    *out_fb_end = fb_end;
    *out_gart_pa = gart_pa;
    *out_dummy_pa = dummy_pa;
    return 0;
}

/* Mirrors Linux mmhub_v3_3_gart_enable (gmc_v11_0_gart_enable), which runs
 * before PSP hw_init so the PSP SOS can translate its ring MC address. */
static int mmhub_init(const void *data, uint32_t size) {
    uint32_t mmhub1;
    uint64_t fb_base, fb_end, gart_pa, dummy_pa;
    if(gmc_gart_prepare(data, size, &mmhub1, &fb_base, &fb_end,
            &gart_pa, &dummy_pa) != 0)
        return -1;
    uint32_t b = mmhub1;
    uint64_t gart_start = GCVM_GART_START;
    uint64_t gart_end = GCVM_GART_END;
    uint64_t pdb = gart_pa | 1ULL;
    uint64_t agp_start = 0xffffffffffffULL;
    uint64_t agp_end = 0;
    printf("gpuinfo: MMHUB fb=%llx/%llx gart=%llx/%llx pa=%llx dummy_pa=%llx\n",
            (unsigned long long)fb_base, (unsigned long long)fb_end,
            (unsigned long long)gart_start, (unsigned long long)gart_end,
            (unsigned long long)gart_pa, (unsigned long long)dummy_pa);

    bsp_amdgpu_wreg(b + 0x8abu, (uint32_t)pdb);
    bsp_amdgpu_wreg(b + 0x8acu, (uint32_t)(pdb >> 32));
    bsp_amdgpu_wreg(b + 0x8cbu, (uint32_t)(gart_start >> 12));
    bsp_amdgpu_wreg(b + 0x8ccu, (uint32_t)(gart_start >> 44));
    bsp_amdgpu_wreg(b + 0x8ebu, (uint32_t)(gart_end >> 12));
    bsp_amdgpu_wreg(b + 0x8ecu, (uint32_t)(gart_end >> 44));

    bsp_amdgpu_wreg(b + 0x9f0u, 0);
    bsp_amdgpu_wreg(b + 0x9efu, (uint32_t)(agp_start >> 24));
    bsp_amdgpu_wreg(b + 0x9eeu, (uint32_t)(agp_end >> 24));
    uint64_t ap_low = fb_base < agp_start ? fb_base : agp_start;
    uint64_t ap_high = fb_end > agp_end ? fb_end : agp_end;
    bsp_amdgpu_wreg(b + 0x9f1u, (uint32_t)(ap_low >> 18));
    bsp_amdgpu_wreg(b + 0x9f2u, (uint32_t)(ap_high >> 18));
    uint64_t ppn = dummy_pa >> 12;
    bsp_amdgpu_wreg(b + 0x9d8u, (uint32_t)ppn);
    bsp_amdgpu_wreg(b + 0x9d9u, (uint32_t)(ppn >> 32));
    bsp_amdgpu_wreg(b + 0x80fu, (uint32_t)ppn);
    bsp_amdgpu_wreg(b + 0x810u, (uint32_t)(ppn >> 32));
    bsp_amdgpu_wreg(b + 0x809u, bsp_amdgpu_rreg(b + 0x809u) | (1u << 18));

    uint32_t tmp = bsp_amdgpu_rreg(b + 0x9f3u);
    tmp &= ~0x3fffu;
    tmp |= 0x1u | (3u << 3) | (1u << 6) | (3u << 11);
    bsp_amdgpu_wreg(b + 0x9f3u, tmp);

    tmp = bsp_amdgpu_rreg(b + 0x800u);
    tmp &= ~(0x03e00000u | 0x00180000u | (1u << 18) | (1u << 11) |
            (1u << 8) | (1u << 1) | 1u);
    tmp |= 1u | (1u << 11) | (1u << 19);
    bsp_amdgpu_wreg(b + 0x800u, tmp);
    tmp = bsp_amdgpu_rreg(b + 0x801u);
    tmp |= 3u;
    bsp_amdgpu_wreg(b + 0x801u, tmp);
    tmp = (0x80100007u & ~0x3fu & ~0x000f8000u) | 9u | (6u << 15);
    bsp_amdgpu_wreg(b + 0x802u, tmp);
    bsp_amdgpu_wreg(b + 0x818u, 0x00000001u);
    bsp_amdgpu_wreg(b + 0x81eu, 0x00003fe0u);

    tmp = bsp_amdgpu_rreg(b + 0x840u);
    tmp = (tmp & ~0x87u) | 1u;
    bsp_amdgpu_wreg(b + 0x840u, tmp);

    bsp_amdgpu_wreg(b + 0x812u, 0xffffffffu);
    bsp_amdgpu_wreg(b + 0x813u, 0xfu);
    bsp_amdgpu_wreg(b + 0x814u, 0);
    bsp_amdgpu_wreg(b + 0x815u, 0);
    bsp_amdgpu_wreg(b + 0x816u, 0);
    bsp_amdgpu_wreg(b + 0x817u, 0);

    for(uint32_t i = 0; i < 15; i++) {
        tmp = bsp_amdgpu_rreg(b + 0x841u + i);
        tmp &= ~0x007fffffu;
        tmp |= 1u | (3u << 1) | 0x00555400u;
        bsp_amdgpu_wreg(b + 0x841u + i, tmp);
        bsp_amdgpu_wreg(b + 0x8cdu + i * 2u, 0);
        bsp_amdgpu_wreg(b + 0x8ceu + i * 2u, 0);
        bsp_amdgpu_wreg(b + 0x8edu + i * 2u, 0xffffffffu);
        bsp_amdgpu_wreg(b + 0x8eeu + i * 2u, 0xfu);
    }

    for(uint32_t i = 0; i < 18; i++) {
        bsp_amdgpu_wreg(b + 0x887u + i * 2u, 0xffffffffu);
        bsp_amdgpu_wreg(b + 0x888u + i * 2u, 0x1fu);
    }

    uint64_t saw_pdb = gart_pa >> 12;
    bsp_amdgpu_wreg(b + 0x70au, (uint32_t)saw_pdb);
    bsp_amdgpu_wreg(b + 0x70bu, (uint32_t)(saw_pdb >> 32));
    bsp_amdgpu_wreg(b + 0x70cu, (uint32_t)(gart_start >> 12));
    bsp_amdgpu_wreg(b + 0x70du, (uint32_t)(gart_start >> 44));
    bsp_amdgpu_wreg(b + 0x70eu, (uint32_t)(gart_end >> 12));
    bsp_amdgpu_wreg(b + 0x70fu, (uint32_t)(gart_end >> 44));
    tmp = bsp_amdgpu_rreg(b + 0x708u);
    tmp = (tmp & ~0x7u) | 1u;
    bsp_amdgpu_wreg(b + 0x708u, tmp);
    bsp_amdgpu_wreg(b + 0x710u, 0xfffeu);
    tmp = bsp_amdgpu_rreg(b + 0x707u);
    tmp |= (1u << 8) | (1u << 11);
    bsp_amdgpu_wreg(b + 0x707u, tmp);

    bsp_amdgpu_wreg(b + 0xa4u, 0);
    bsp_amdgpu_wreg(b + 0x163u, 3);

    tmp = bsp_amdgpu_rreg(b + 0x808u);
    tmp |= 0x00001ffcu;
    bsp_amdgpu_wreg(b + 0x808u, tmp);

    uint32_t sem = b + 0x851u + 17u;
    uint32_t req = b + 0x863u + 17u;
    uint32_t ack = b + 0x875u + 17u;
    int sem_ok = 0, ack_ok = 0;
    for(int i = 0; i < 100000; i++) {
        if(bsp_amdgpu_rreg(sem) & 1u) {
            sem_ok = 1;
            break;
        }
    }
    bsp_amdgpu_wreg(req, 0x00f90001u);
    for(int i = 0; i < 100000; i++) {
        if(bsp_amdgpu_rreg(ack) & 1u) {
            ack_ok = 1;
            break;
        }
    }
    bsp_amdgpu_wreg(sem, 0);
    printf("gpuinfo: MMHUB init ctx0=%08x l1tlb=%08x l2=%08x sem=%d ack=%d\n",
            (unsigned)bsp_amdgpu_rreg(b + 0x840u),
            (unsigned)bsp_amdgpu_rreg(b + 0x9f3u),
            (unsigned)bsp_amdgpu_rreg(b + 0x800u), sem_ok, ack_ok);
    (void)req;
    return 0;
}

static int psp_map(const void *data, uint32_t size) {
    bsp_amdgpu_ip_t mp0;
    if(bsp_amdgpu_discovery_ip(data, size, 0, 255, 0, &mp0) != 0 ||
            mp0.base_count == 0) {
        printf("gpuinfo: MP0 block missing\n");
        return -1;
    }
    _psp_mp0 = bsp_amdgpu_ip_reg_base(&mp0, 0);
    uint64_t phy = bsp_amdgpu_fb_aperture_base() + PSP_VRAM_OFF;
    if(syscall3(SYS_MEM_MAP_NOCACHE, PSP_VRAM_BASE,
            (ewokos_addr_t)phy, PSP_VRAM_SIZE) != PSP_VRAM_BASE) {
        printf("gpuinfo: PSP VRAM map failed\n");
        return -1;
    }
    _psp_vram = (volatile uint8_t *)(uintptr_t)PSP_VRAM_BASE;
    if(mmhub_init(data, size) != 0) {
        printf("gpuinfo: MMHUB init failed\n");
        return -1;
    }
    return 0;
}

static int psp_ring_create(void) {
    volatile uint8_t *ring = _psp_vram + PSP_RING_OFF;
    for(uint32_t i = 0; i < PSP_RING_SIZE; i++)
        ring[i] = 0;
    if(psp_wait_mbox(0x80u, PSP_MBOX_MASK, PSP_MBOX_READY, 2000) != 0) {
        printf("gpuinfo: PSP TOS not ready c2pmsg64=%08x\n",
                (unsigned)psp_reg(0x80u));
        return -1;
    }
    uint64_t mc = PSP_GPU_BASE + PSP_VRAM_OFF + PSP_RING_OFF;
    psp_wreg(0x85u, (uint32_t)mc);
    psp_wreg(0x86u, (uint32_t)(mc >> 32));
    psp_wreg(0x87u, PSP_RING_SIZE);
    __sync_synchronize();
    psp_wreg(0x80u, 0x00020000u);
    __sync_synchronize();
    if(psp_wait_mbox(0x80u, PSP_MBOX_MASK, PSP_MBOX_READY, 5000) != 0) {
        printf("gpuinfo: PSP ring create timeout c2pmsg64=%08x\n",
                (unsigned)psp_reg(0x80u));
        return -1;
    }
    printf("gpuinfo: PSP ring created mc=%llx c2pmsg64=%08x wptr=%08x\n",
            (unsigned long long)mc, (unsigned)psp_reg(0x80u),
            (unsigned)psp_reg(0x83u));
    return 0;
}

static int psp_ring_submit(uint32_t fence_value) {
    volatile uint8_t *ring = _psp_vram + PSP_RING_OFF;
    uint32_t wptr = psp_reg(0x83u);
    uint32_t ring_dw = PSP_RING_SIZE / 4;
    uint32_t frame_pos;
    if((wptr % ring_dw) == 0)
        frame_pos = 0;
    else
        frame_pos = (wptr / (64u / 4u)) * 64u;
    if(frame_pos + 64u > PSP_RING_SIZE)
        return -1;
    uint64_t cmd_mc = PSP_GPU_BASE + PSP_VRAM_OFF + PSP_CMD_OFF;
    uint64_t fence_mc = PSP_GPU_BASE + PSP_VRAM_OFF + PSP_FENCE_OFF;
    volatile uint8_t *frame = ring + frame_pos;
    for(uint32_t i = 0; i < 64; i++)
        frame[i] = 0;
    psp_put32(frame, 0, (uint32_t)cmd_mc);
    psp_put32(frame, 4, (uint32_t)(cmd_mc >> 32));
    psp_put32(frame, 8, 1024);
    psp_put32(frame, 12, (uint32_t)fence_mc);
    psp_put32(frame, 16, (uint32_t)(fence_mc >> 32));
    psp_put32(frame, 20, fence_value);
    __sync_synchronize();
    wptr = (wptr + 64u / 4u) % ring_dw;
    psp_wreg(0x83u, wptr);
    __sync_synchronize();
    return 0;
}

static int psp_wait_fence(uint32_t fence_value, int timeout_ms) {
    volatile uint8_t *fence = _psp_vram + PSP_FENCE_OFF;
    for(int i = 0; i < timeout_ms; i++) {
        if(psp_get32(fence, 0) == fence_value)
            return 0;
        usleep(1000);
    }
    return -1;
}

static int psp_read_file(const char *path, volatile uint8_t *dst,
        uint32_t capacity, uint32_t *out_size) {
    FILE *f = fopen(path, "rb");
    if(!f)
        return -1;
    uint32_t n = 0;
    while(n + 4 <= capacity) {
        uint8_t tmp[4];
        size_t got = fread(tmp, 1, 4, f);
        if(got == 0)
            break;
        if(got != 4) {
            fclose(f);
            return -1;
        }
        dst[n] = tmp[0];
        dst[n + 1] = tmp[1];
        dst[n + 2] = tmp[2];
        dst[n + 3] = tmp[3];
        n += 4;
    }
    fclose(f);
    if(n == 0)
        return -1;
    *out_size = n;
    return 0;
}

static int psp_copy_file_range(const char *path, uint32_t offset, uint32_t len,
        volatile uint8_t *dst) {
    FILE *f = fopen(path, "rb");
    if(!f)
        return -1;
    uint8_t buf[256];
    uint32_t skip = offset;
    while(skip > 0) {
        size_t want = skip < sizeof(buf) ? skip : sizeof(buf);
        size_t got = fread(buf, 1, want, f);
        if(got != want) {
            fclose(f);
            return -1;
        }
        skip -= (uint32_t)want;
    }
    uint32_t done = 0;
    while(done < len) {
        uint32_t want = len - done < sizeof(buf) ? len - done : sizeof(buf);
        size_t got = fread(buf, 1, want, f);
        if(got != want) {
            fclose(f);
            return -1;
        }
        for(uint32_t i = 0; i < want; i++)
            dst[done + i] = buf[i];
        done += want;
    }
    fclose(f);
    return 0;
}

static int psp_submit_simple(uint32_t cmd_id, const uint8_t *payload,
        uint32_t payload_len, const char *what, uint32_t *resp_status) {
    volatile uint8_t *cmd = _psp_vram + PSP_CMD_OFF;
    volatile uint8_t *fence = _psp_vram + PSP_FENCE_OFF;
    for(uint32_t i = 0; i < 1024; i++)
        cmd[i] = 0;
    for(uint32_t i = 0; i < 16; i++)
        fence[i] = 0;
    psp_put32(cmd, 0, 1024);
    psp_put32(cmd, 4, 1);
    psp_put32(cmd, 8, cmd_id);
    for(uint32_t i = 0; i < payload_len; i++)
        cmd[28 + i] = payload[i];
    __sync_synchronize();
    if(psp_ring_submit(1) != 0)
        return -1;
    int ret = psp_wait_fence(1, 5000);
    uint32_t status = psp_get32(cmd, 864);
    printf("gpuinfo: PSP %s fence=%d wait=%d status=%08x wptr=%08x\n",
            what, (int)psp_get32(fence, 0), ret,
            (unsigned)status, (unsigned)psp_reg(0x83u));
    if(resp_status)
        *resp_status = status;
    if(ret != 0 || status != 0)
        return -1;
    return 0;
}

struct fw_piece {
    const char *file;
    uint32_t offset;
    uint32_t size;
    uint32_t type;
    const char *name;
};

static int psp_load_ip_fw(const struct fw_piece *p) {
    volatile uint8_t *fw = _psp_vram + PSP_FWPRI_OFF;
    char path[160];
    snprintf(path, sizeof(path), "/usr/lib/firmware/amdgpu/%s", p->file);
    if(psp_copy_file_range(path, p->offset, p->size, fw) != 0) {
        printf("gpuinfo: cannot read %s off=%x size=%x\n",
                path, (unsigned)p->offset, (unsigned)p->size);
        return -1;
    }
    __sync_synchronize();
    uint64_t mc = PSP_GPU_BASE + PSP_VRAM_OFF + PSP_FWPRI_OFF;
    uint8_t payload[16];
    for(uint32_t i = 0; i < 4; i++) {
        payload[i] = (uint8_t)(mc >> (i * 8));
        payload[4 + i] = (uint8_t)(mc >> (32 + i * 8));
        payload[8 + i] = (uint8_t)(p->size >> (i * 8));
        payload[12 + i] = (uint8_t)(p->type >> (i * 8));
    }
    char what[96];
    snprintf(what, sizeof(what), "%s(type=%u,size=%u)",
            p->name, (unsigned)p->type, (unsigned)p->size);
    return psp_submit_simple(0x06u, payload, sizeof(payload), what, NULL);
}

static void psp_load_firmware(const void *data, uint32_t size) {
    (void)data;
    (void)size;
    static const struct fw_piece pieces[] = {
        {"sdma_6_1_1.bin", 0x100, 0x4400, 71, "SDMA_TH0"},
        {"sdma_6_1_1.bin", 0x4500, 0x4200, 72, "SDMA_TH1"},
        {"gc_11_5_1_pfp.bin", 0x100, 0x40400, 2, "CP_PFP"},
        {"gc_11_5_1_me.bin", 0x100, 0x40400, 1, "CP_ME"},
        {"gc_11_5_1_mec.bin", 0x100, 0x41300, 4, "CP_MEC"},
        {"gc_11_5_1_mes_2.bin", 0x100, 0x1eca0, 33, "CP_MES"},
        {"gc_11_5_1_mes_2.bin", 0x1eda0, 0x20000, 34, "MES_STACK"},
        {"gc_11_5_1_mes1.bin", 0x100, 0x1a1f0, 81, "CP_MES_KIQ"},
        {"gc_11_5_1_mes1.bin", 0x1a2f0, 0x20000, 82, "MES_KIQ_STACK"},
        {"gc_11_5_1_imu.bin", 0x100, 0x10200, 68, "IMU_I"},
        {"gc_11_5_1_imu.bin", 0x10300, 0x10200, 69, "IMU_D"},
        {"gc_11_5_1_rlc.bin", 0x6300, 0xa00, 20, "RLC_GPM_MEM"},
        {"gc_11_5_1_rlc.bin", 0x6d00, 0x6210, 21, "RLC_SRM_MEM"},
        {"gc_11_5_1_rlc.bin", 0xcf10, 0x10200, 26, "RLC_IRAM"},
        {"gc_11_5_1_rlc.bin", 0x1d110, 0x8200, 48, "RLC_DRAM_BOOT"},
        {"gc_11_5_1_rlc.bin", 0x25310, 0x2200, 25, "RLC_P"},
        {"gc_11_5_1_rlc.bin", 0x100, 0x6200, 8, "RLC_G"},
    };
    for(uint32_t i = 0; i < sizeof(pieces) / sizeof(pieces[0]); i++) {
        if(psp_load_ip_fw(&pieces[i]) != 0) {
            printf("gpuinfo: firmware load stopped at %s\n", pieces[i].name);
            return;
        }
    }
    uint32_t status = 0;
    if(psp_submit_simple(0x21u, NULL, 0, "AUTOLOAD_RLC", &status) != 0)
        printf("gpuinfo: AUTOLOAD_RLC failed status=%08x\n", (unsigned)status);
    else
        printf("gpuinfo: AUTOLOAD_RLC ok\n");
}

static int gfxhub_init(const void *data, uint32_t size) {
    bsp_amdgpu_ip_t gc;
    if(bsp_amdgpu_discovery_ip(data, size, 0, 11, 0, &gc) != 0 ||
            gc.base_count < 1)
        return -1;
    uint32_t gc0 = bsp_amdgpu_ip_reg_base(&gc, 0);
    uint32_t mmhub1;
    uint64_t fb_base, fb_end, gart_pa, dummy_pa;
    if(gmc_gart_prepare(data, size, &mmhub1, &fb_base, &fb_end,
            &gart_pa, &dummy_pa) != 0)
        return -1;
    uint64_t gart_start = GCVM_GART_START;
    uint64_t gart_end = GCVM_GART_END;

    printf("gpuinfo: GFXHUB fb=%llx/%llx gart=%llx/%llx pa=%llx dummy_pa=%llx\n",
            (unsigned long long)fb_base, (unsigned long long)fb_end,
            (unsigned long long)gart_start, (unsigned long long)gart_end,
            (unsigned long long)gart_pa, (unsigned long long)dummy_pa);

    uint64_t pdb = gart_pa | 1ULL;
    bsp_amdgpu_wreg(gc0 + 0x16f7u, (uint32_t)pdb);
    bsp_amdgpu_wreg(gc0 + 0x16f8u, (uint32_t)(pdb >> 32));
    bsp_amdgpu_wreg(gc0 + 0x1717u, (uint32_t)(gart_start >> 12));
    bsp_amdgpu_wreg(gc0 + 0x1718u, (uint32_t)(gart_start >> 44));
    bsp_amdgpu_wreg(gc0 + 0x1737u, (uint32_t)(gart_end >> 12));
    bsp_amdgpu_wreg(gc0 + 0x1738u, (uint32_t)(gart_end >> 44));

    bsp_amdgpu_wreg(gc0 + 0x1680u, 0);
    bsp_amdgpu_wreg(gc0 + 0x167fu, 0xffffffu);
    bsp_amdgpu_wreg(gc0 + 0x167eu, 0);
    uint64_t agp_start = 0xffffffffffffULL;
    uint64_t agp_end = 0;
    uint64_t ap_low = fb_base < agp_start ? fb_base : agp_start;
    uint64_t ap_high = fb_end > agp_end ? fb_end : agp_end;
    bsp_amdgpu_wreg(gc0 + 0x1681u, (uint32_t)(ap_low >> 18));
    bsp_amdgpu_wreg(gc0 + 0x1682u, (uint32_t)(ap_high >> 18));
    uint64_t ppn = dummy_pa >> 12;
    bsp_amdgpu_wreg(gc0 + 0x15a8u, (uint32_t)ppn);
    bsp_amdgpu_wreg(gc0 + 0x15a9u, (uint32_t)(ppn >> 32));
    bsp_amdgpu_wreg(gc0 + 0x15cfu, (uint32_t)ppn);
    bsp_amdgpu_wreg(gc0 + 0x15d0u, (uint32_t)(ppn >> 32));
    bsp_amdgpu_wreg(gc0 + 0x15c9u, bsp_amdgpu_rreg(gc0 + 0x15c9u) | 0x00040000u);

    uint32_t tmp = bsp_amdgpu_rreg(gc0 + 0x15c0u);
    tmp = (tmp & ~0x3e00000u) | (1u << 19);
    tmp |= (1u << 11);
    tmp &= ~((1u << 1) | (1u << 8) | (1u << 18));
    tmp |= 1u;
    bsp_amdgpu_wreg(gc0 + 0x15c0u, tmp);
    tmp = bsp_amdgpu_rreg(gc0 + 0x15c1u);
    tmp |= 3u;
    bsp_amdgpu_wreg(gc0 + 0x15c1u, tmp);
    tmp = (0x80100007u & ~0x3fu & ~0x000f8000u) | 9u | (6u << 15);
    bsp_amdgpu_wreg(gc0 + 0x15c2u, tmp);
    bsp_amdgpu_wreg(gc0 + 0x15d8u, 0x00000001u);
    bsp_amdgpu_wreg(gc0 + 0x15deu, 0x00003fe0u);

    tmp = bsp_amdgpu_rreg(gc0 + 0x1683u);
    tmp |= 1u;
    tmp = (tmp & ~0x18u) | (3u << 3);
    tmp &= ~0x20u;
    tmp |= 0x40u;
    tmp &= ~0x780u;
    tmp = (tmp & ~0x3800u) | (3u << 11);
    bsp_amdgpu_wreg(gc0 + 0x1683u, tmp);

    tmp = bsp_amdgpu_rreg(gc0 + 0x168cu);
    tmp = (tmp & ~0x86u) | 1u;
    bsp_amdgpu_wreg(gc0 + 0x168cu, tmp);

    bsp_amdgpu_wreg(gc0 + 0x15d2u, 0xffffffffu);
    bsp_amdgpu_wreg(gc0 + 0x15d3u, 0xfu);
    bsp_amdgpu_wreg(gc0 + 0x15d4u, 0);
    bsp_amdgpu_wreg(gc0 + 0x15d5u, 0);
    bsp_amdgpu_wreg(gc0 + 0x15d6u, 0);
    bsp_amdgpu_wreg(gc0 + 0x15d7u, 0);

    for(uint32_t i = 0; i < 15; i++) {
        tmp = bsp_amdgpu_rreg(gc0 + 0x168du + i);
        tmp &= ~0x007fffffu;
        tmp |= 1u | (3u << 1) | 0x00555400u;
        bsp_amdgpu_wreg(gc0 + 0x168du + i, tmp);
        bsp_amdgpu_wreg(gc0 + 0x1719u + i * 2u, 0);
        bsp_amdgpu_wreg(gc0 + 0x171au + i * 2u, 0);
        bsp_amdgpu_wreg(gc0 + 0x1739u + i * 2u, 0xffffffffu);
        bsp_amdgpu_wreg(gc0 + 0x173au + i * 2u, 0xfu);
    }

    for(uint32_t i = 0; i < 18; i++) {
        bsp_amdgpu_wreg(gc0 + 0x16d3u + i * 2u, 0xffffffffu);
        bsp_amdgpu_wreg(gc0 + 0x16d4u + i * 2u, 0x1fu);
    }
    tmp = bsp_amdgpu_rreg(gc0 + 0x1e1fu);
    tmp |= 0x8000u;
    bsp_amdgpu_wreg(gc0 + 0x1e1fu, tmp);
    tmp = bsp_amdgpu_rreg(gc0 + 0x15c8u);
    tmp |= 0x00001ffcu;
    tmp &= ~0xc0000000u;
    bsp_amdgpu_wreg(gc0 + 0x15c8u, tmp);

    printf("gpuinfo: GFXHUB regs c0base=%08x/%08x start=%08x/%08x "
           "end=%08x/%08x gcfb=%08x/%08x off=%08x\n",
            (unsigned)bsp_amdgpu_rreg(gc0 + 0x16f7u),
            (unsigned)bsp_amdgpu_rreg(gc0 + 0x16f8u),
            (unsigned)bsp_amdgpu_rreg(gc0 + 0x1717u),
            (unsigned)bsp_amdgpu_rreg(gc0 + 0x1718u),
            (unsigned)bsp_amdgpu_rreg(gc0 + 0x1737u),
            (unsigned)bsp_amdgpu_rreg(gc0 + 0x1738u),
            (unsigned)bsp_amdgpu_rreg(gc0 + 0x167cu),
            (unsigned)bsp_amdgpu_rreg(gc0 + 0x167du),
            (unsigned)bsp_amdgpu_rreg(gc0 + 0x15a7u));
    uint32_t inv_req = 1u | 0x00f80000u;
    bsp_amdgpu_wreg(gc0 + 0x16c0u, inv_req);
    int acked = 0;
    for(int i = 0; i < 100000; i++) {
        if(bsp_amdgpu_rreg(gc0 + 0x16d2u) & 1u) {
            acked = 1;
            break;
        }
    }
    printf("gpuinfo: GFXHUB ctx0_cntl=%08x l1tlb=%08x l2=%08x flush_ack=%d\n",
            (unsigned)bsp_amdgpu_rreg(gc0 + 0x168cu),
            (unsigned)bsp_amdgpu_rreg(gc0 + 0x1683u),
            (unsigned)bsp_amdgpu_rreg(gc0 + 0x15c0u), acked);
    return 0;
}

#define SDMA_RING_OFF    0x200000ULL
#define SDMA_RPTR_OFF    0x201000ULL
#define SDMA_WPTR_OFF    0x201100ULL
#define SDMA_SRC_OFF     0x300000ULL
#define SDMA_DST_OFF     0x380000ULL
#define SDMA_FENCE_OFF   0x3fc000ULL
#define SDMA_RING_SIZE   0x1000U

static void sdma_reg_write(uint32_t gc0, uint32_t gc1, uint32_t off,
        int base_idx, uint32_t val) {
    bsp_amdgpu_wreg((base_idx ? gc1 : gc0) + off, val);
}
static uint32_t sdma_reg_read(uint32_t gc0, uint32_t gc1, uint32_t off,
        int base_idx) {
    return bsp_amdgpu_rreg((base_idx ? gc1 : gc0) + off);
}

static void sdma_wptr(uint32_t gc0, uint32_t gc1, uint32_t dwords) {
    sdma_reg_write(gc0, gc1, 0x85u, 0, dwords * 4u);
    sdma_reg_write(gc0, gc1, 0x86u, 0, 0);
    __sync_synchronize();
}

static int sdma_wait_fence(volatile uint32_t *fence, uint32_t value,
        int timeout_ms) {
    for(int i = 0; i < timeout_ms; i++) {
        if(*fence == value)
            return 1;
        usleep(1000);
    }
    return 0;
}

static uint32_t sdma_emit_copy(volatile uint32_t *q, uint32_t pos,
        uint64_t src, uint64_t dst, uint32_t bytes) {
    q[pos + 0] = 1u;
    q[pos + 1] = bytes - 1;
    q[pos + 2] = 0;
    q[pos + 3] = (uint32_t)src;
    q[pos + 4] = (uint32_t)(src >> 32);
    q[pos + 5] = (uint32_t)dst;
    q[pos + 6] = (uint32_t)(dst >> 32);
    return pos + 7;
}

static uint32_t sdma_emit_fill(volatile uint32_t *q, uint32_t pos,
        uint64_t dst, uint32_t fill, uint32_t bytes) {
    q[pos + 0] = 11u | (2u << 30);
    q[pos + 1] = (uint32_t)dst;
    q[pos + 2] = (uint32_t)(dst >> 32);
    q[pos + 3] = fill;
    q[pos + 4] = bytes - 1;
    return pos + 5;
}

static uint32_t sdma_emit_fence(volatile uint32_t *q, uint32_t pos,
        uint64_t addr, uint32_t value) {
    q[pos + 0] = 5u | (3u << 16);
    q[pos + 1] = (uint32_t)addr;
    q[pos + 2] = (uint32_t)(addr >> 32);
    q[pos + 3] = value;
    return pos + 4;
}

static uint32_t sdma_emit_poll(volatile uint32_t *q, uint32_t pos,
        uint64_t addr, uint32_t value, uint32_t mask,
        uint32_t retry, uint32_t interval) {
    q[pos + 0] = 8u | (3u << 28) | (1u << 31);
    q[pos + 1] = (uint32_t)addr;
    q[pos + 2] = (uint32_t)(addr >> 32);
    q[pos + 3] = value;
    q[pos + 4] = mask;
    q[pos + 5] = (retry << 16) | interval;
    return pos + 6;
}

static void sdma_copy_test(const void *data, uint32_t size) {
    (void)data; (void)size;
    if(gfxhub_init(data, size) != 0) {
        printf("gpuinfo: GFXHUB init failed\n");
        return;
    }
    bsp_amdgpu_ip_t gc;
    if(bsp_amdgpu_discovery_ip(data, size, 0, 11, 0, &gc) != 0 ||
            gc.base_count < 2) {
        printf("gpuinfo: GC base1 missing for SDMA\n");
        return;
    }
    uint32_t gc0 = bsp_amdgpu_ip_reg_base(&gc, 0);
    uint32_t gc1 = bsp_amdgpu_ip_reg_base(&gc, 1);
    volatile uint8_t *base = _psp_vram;
    volatile uint32_t *ring = (volatile uint32_t *)(base + SDMA_RING_OFF);
    volatile uint32_t *src = (volatile uint32_t *)(base + SDMA_SRC_OFF);
    volatile uint32_t *dst = (volatile uint32_t *)(base + SDMA_DST_OFF);
    volatile uint32_t *fence = (volatile uint32_t *)(base + SDMA_FENCE_OFF);
    uint64_t ring_mc = PSP_GPU_BASE + PSP_VRAM_OFF + SDMA_RING_OFF;
    uint64_t rptr_mc = PSP_GPU_BASE + PSP_VRAM_OFF + SDMA_RPTR_OFF;
    uint64_t wptr_mc = PSP_GPU_BASE + PSP_VRAM_OFF + SDMA_WPTR_OFF;
    uint64_t src_mc = PSP_GPU_BASE + PSP_VRAM_OFF + SDMA_SRC_OFF;
    uint64_t dst_mc = PSP_GPU_BASE + PSP_VRAM_OFF + SDMA_DST_OFF;
    uint64_t fence_mc = PSP_GPU_BASE + PSP_VRAM_OFF + SDMA_FENCE_OFF;
    for(uint32_t i = 0; i < SDMA_RING_SIZE / 4; i++)
        ring[i] = 0;
    *fence = 0;
    *(volatile uint32_t *)(base + SDMA_RPTR_OFF) = 0;
    *(volatile uint32_t *)(base + SDMA_WPTR_OFF) = 0;
    __sync_synchronize();
    printf("gpuinfo: SDMA regs before status=%08x cntl=%08x f32=%08x\n",
            (unsigned)sdma_reg_read(gc0, gc1, 0x25u, 0),
            (unsigned)sdma_reg_read(gc0, gc1, 0x1cu, 0),
            (unsigned)sdma_reg_read(gc0, gc1, 0x589au, 1));

    sdma_reg_write(gc0, gc1, 0x22u, 0, 0);
    uint32_t rb = (10u << 1) | (1u << 23) | (4u << 16);
    sdma_reg_write(gc0, gc1, 0x80u, 0, rb);
    sdma_reg_write(gc0, gc1, 0x83u, 0, 0);
    sdma_reg_write(gc0, gc1, 0x84u, 0, 0);
    sdma_reg_write(gc0, gc1, 0x85u, 0, 0);
    sdma_reg_write(gc0, gc1, 0x86u, 0, 0);
    sdma_reg_write(gc0, gc1, 0xb3u, 0, (uint32_t)wptr_mc);
    sdma_reg_write(gc0, gc1, 0xb2u, 0, (uint32_t)(wptr_mc >> 32));
    sdma_reg_write(gc0, gc1, 0x89u, 0, (uint32_t)rptr_mc & ~3u);
    sdma_reg_write(gc0, gc1, 0x88u, 0, (uint32_t)(rptr_mc >> 32));
    rb |= (1u << 12) | (1u << 11);
    sdma_reg_write(gc0, gc1, 0x80u, 0, rb);
    sdma_reg_write(gc0, gc1, 0x81u, 0, (uint32_t)(ring_mc >> 8));
    sdma_reg_write(gc0, gc1, 0x82u, 0, (uint32_t)(ring_mc >> 40));
    sdma_reg_write(gc0, gc1, 0xb5u, 0, 1);
    sdma_reg_write(gc0, gc1, 0x85u, 0, 0);
    sdma_reg_write(gc0, gc1, 0x86u, 0, 0);
    sdma_reg_write(gc0, gc1, 0x92u, 0, 0);
    sdma_reg_write(gc0, gc1, 0xabu, 0, 0);
    sdma_reg_write(gc0, gc1, 0xb5u, 0, 0);

    uint32_t utcl1 = sdma_reg_read(gc0, gc1, 0x3cu, 0);
    utcl1 &= ~(0x1fu | 0x600u);
    utcl1 |= 9u | (3u << 9);
    sdma_reg_write(gc0, gc1, 0x3cu, 0, utcl1);
    uint32_t page = sdma_reg_read(gc0, gc1, 0x3fu, 0);
    uint32_t page_orig = page;
    page &= 0xff0fffu;
    page |= (2u << 12) | (3u << 14) | (1u << 24);
    sdma_reg_write(gc0, gc1, 0x3fu, 0, page);
    printf("gpuinfo: SDMA utcl1 page orig=%08x new=%08x cntl=%08x\n",
            (unsigned)page_orig, (unsigned)page, (unsigned)utcl1);

    uint32_t cntl = sdma_reg_read(gc0, gc1, 0x1cu, 0);
    cntl |= (1u << 28);
    sdma_reg_write(gc0, gc1, 0x1cu, 0, cntl);
    uint32_t f32 = sdma_reg_read(gc0, gc1, 0x589au, 1);
    f32 &= ~(1u | (1u << 13));
    sdma_reg_write(gc0, gc1, 0x589au, 1, f32);
    sdma_reg_write(gc0, gc1, 0x80u, 0, rb | 1u);
    uint32_t ib = sdma_reg_read(gc0, gc1, 0x8au, 0);
    ib |= 1u;
    sdma_reg_write(gc0, gc1, 0x8au, 0, ib);
    __sync_synchronize();

    uint32_t pos = 0;
    int copy_ok = 1, fill_ok = 1;
    static const uint32_t sizes[3] = { 4096u, 65536u, 262144u };
    for(uint32_t t = 0; t < 3; t++) {
        uint32_t bytes = sizes[t];
        uint32_t words = bytes / 4;
        for(uint32_t i = 0; i < words; i++) {
            src[i] = 0xa5000000u | (t << 24) | i;
            dst[i] = 0xdeadbeefu;
        }
        __sync_synchronize();
        uint32_t fv = 0x100u + t * 2u;
        *fence = 0;
        pos = sdma_emit_copy(ring, pos, src_mc, dst_mc, bytes);
        pos = sdma_emit_fence(ring, pos, fence_mc, fv);
        __sync_synchronize();
        sdma_wptr(gc0, gc1, pos);
        int done = sdma_wait_fence(fence, fv, 2000);
        int match = done;
        if(match) {
            for(uint32_t i = 0; i < words; i++) {
                if(dst[i] != src[i]) {
                    match = 0;
                    printf("gpuinfo: SDMA copy mismatch size=%u word=%u "
                           "src=%08x dst=%08x\n",
                            (unsigned)bytes, (unsigned)i,
                            (unsigned)src[i], (unsigned)dst[i]);
                    break;
                }
            }
        }
        copy_ok &= done && match;
        printf("gpuinfo: SDMA copy size=%u done=%d match=%d fence=%08x "
               "rptr=%08x wptr=%08x\n",
                (unsigned)bytes, done, match, (unsigned)*fence,
                (unsigned)sdma_reg_read(gc0, gc1, 0x83u, 0),
                (unsigned)sdma_reg_read(gc0, gc1, 0x85u, 0));
        if(!done)
            break;

        uint32_t fill = 0x5a000000u | (t << 16) | 0x1234u;
        for(uint32_t i = 0; i < words; i++)
            dst[i] = 0xdeadbeefu;
        __sync_synchronize();
        fv = 0x200u + t * 2u;
        *fence = 0;
        pos = sdma_emit_fill(ring, pos, dst_mc, fill, bytes);
        pos = sdma_emit_fence(ring, pos, fence_mc, fv);
        __sync_synchronize();
        sdma_wptr(gc0, gc1, pos);
        done = sdma_wait_fence(fence, fv, 2000);
        match = done;
        if(match) {
            for(uint32_t i = 0; i < words; i++) {
                if(dst[i] != fill) {
                    match = 0;
                    printf("gpuinfo: SDMA fill mismatch size=%u word=%u "
                           "got=%08x want=%08x\n",
                            (unsigned)bytes, (unsigned)i,
                            (unsigned)dst[i], (unsigned)fill);
                    break;
                }
            }
        }
        fill_ok &= done && match;
        printf("gpuinfo: SDMA fill size=%u done=%d match=%d fence=%08x "
               "rptr=%08x wptr=%08x\n",
                (unsigned)bytes, done, match, (unsigned)*fence,
                (unsigned)sdma_reg_read(gc0, gc1, 0x83u, 0),
                (unsigned)sdma_reg_read(gc0, gc1, 0x85u, 0));
        if(!done)
            break;
    }
    printf("gpuinfo: SDMA multi done copy_ok=%d fill_ok=%d\n", copy_ok, fill_ok);

    if(!copy_ok || !fill_ok) {
        sdma_reg_write(gc0, gc1, 0x80u, 0, rb & ~1u);
        sdma_reg_write(gc0, gc1, 0x8au, 0, ib & ~1u);
        f32 |= 1u | (1u << 13);
        sdma_reg_write(gc0, gc1, 0x589au, 1, f32);
        __sync_synchronize();
        printf("gpuinfo: SDMA stopped after failure status=%08x f32=%08x\n",
                (unsigned)sdma_reg_read(gc0, gc1, 0x25u, 0),
                (unsigned)sdma_reg_read(gc0, gc1, 0x589au, 1));
        return;
    }

    *fence = 0x11111111u;
    __sync_synchronize();
    pos = sdma_emit_poll(ring, pos, fence_mc, 0xdeadbeefu, 0xffffffffu,
            0xfffu, 0xffffu);
    __sync_synchronize();
    sdma_wptr(gc0, gc1, pos);
    usleep(20000);
    printf("gpuinfo: SDMA poll waiting timed_out=1 fence=%08x "
           "rptr=%08x wptr=%08x status=%08x\n",
            (unsigned)*fence,
            (unsigned)sdma_reg_read(gc0, gc1, 0x83u, 0),
            (unsigned)sdma_reg_read(gc0, gc1, 0x85u, 0),
            (unsigned)sdma_reg_read(gc0, gc1, 0x25u, 0));
    sdma_reg_write(gc0, gc1, 0x80u, 0, rb & ~1u);
    sdma_reg_write(gc0, gc1, 0x8au, 0, ib & ~1u);
    f32 |= 1u | (1u << 13);
    sdma_reg_write(gc0, gc1, 0x589au, 1, f32);
    __sync_synchronize();
    usleep(1000);
    uint32_t rb_after = sdma_reg_read(gc0, gc1, 0x80u, 0);
    uint32_t ib_after = sdma_reg_read(gc0, gc1, 0x8au, 0);
    uint32_t f32_after = sdma_reg_read(gc0, gc1, 0x589au, 1);
    int stopped = ((rb_after & 1u) == 0) && ((ib_after & 1u) == 0) &&
                  ((f32_after & 1u) != 0);
    printf("gpuinfo: SDMA timeout-stop stopped=%d rb=%08x ib=%08x "
           "f32=%08x status=%08x rptr=%08x wptr=%08x\n",
            stopped, (unsigned)rb_after, (unsigned)ib_after,
            (unsigned)f32_after,
            (unsigned)sdma_reg_read(gc0, gc1, 0x25u, 0),
            (unsigned)sdma_reg_read(gc0, gc1, 0x83u, 0),
            (unsigned)sdma_reg_read(gc0, gc1, 0x85u, 0));
}

#define COMP_KIQ_RING_OFF    0x600000ULL
#define COMP_KIQ_MQD_OFF     0x610000ULL
#define COMP_KIQ_EOP_OFF     0x611000ULL
#define COMP_KIQ_RPTR_OFF    0x612000ULL
#define COMP_KIQ_WPTR_OFF    0x612100ULL
#define COMP_RING_OFF        0x620000ULL
#define COMP_MQD_OFF         0x630000ULL
#define COMP_EOP_OFF         0x631000ULL
#define COMP_RPTR_OFF        0x632000ULL
#define COMP_WPTR_OFF        0x632100ULL
#define COMP_FENCE_OFF       0x633000ULL
#define MES_RING_OFF         0x640000ULL
#define MES_MQD_OFF          0x650000ULL
#define MES_EOP_OFF          0x651000ULL
#define MES_RPTR_OFF         0x652000ULL
#define MES_WPTR_OFF         0x652100ULL
#define MES_CTX_OFF          0x653000ULL
#define MES_STATUS_OFF       0x653100ULL
#define MES_APIFENCE_OFF     0x653200ULL
#define MES_RES1_OFF         0x660000ULL
#define RLC_CSB_OFF          0x670000ULL
#define MES_QSTATUS_OFF      0x653300ULL
#define MES_WB_WPTR          0x000u
#define MES_WB_RPTR          0x040u
#define MES_WB_EOP           0x200u
#define MES_WB_FENCE         0xa00u
#define MES_WB_SCHCTX        0xa40u
#define MES_WB_QSTATFENCE    0xa80u
#define MES_WB_APIFENCE      0xac0u
#define MES_WB_QSTATUS       0xb00u
#define MES_WB_GARTTEST      0xc00u
#define COMP_SHADER_OFF      0x6a0000ULL
#define COMP_KARG_OFF        0x6a1000ULL
#define COMP_OUT_OFF         0x6b0000ULL
#define CP_RING_SIZE         0x4000U
#define MES_RING_SIZE        0x8000U
#define MES_EOP_SIZE         2048U
#define MES_DOORBELL_0       0x00Bu
#define MES_DOORBELL_1       0x00Cu
#define MEC_DOORBELL_0       0x003u

static uint32_t field_set(uint32_t orig, uint32_t mask, uint32_t shift,
        uint32_t val) {
    return (orig & ~mask) | (mask & (val << shift));
}

static uint32_t order_base_2(uint32_t n) {
    uint32_t r = 0, v = 1;
    while(v < n) {
        v <<= 1;
        r++;
    }
    return r;
}

static uint64_t comp_mc(uint32_t off) {
    return PSP_GPU_BASE + PSP_VRAM_OFF + off;
}

static void gc_grbm_select(uint32_t gc1, uint32_t me, uint32_t pipe,
        uint32_t queue, uint32_t vmid) {
    uint32_t v = (pipe & 3u) | ((me & 3u) << 2) | ((vmid & 0xfu) << 4) |
                 ((queue & 7u) << 8);
    bsp_amdgpu_wreg(gc1 + 0x0900u, v);
    __sync_synchronize();
}

#define MQD_CP_MQD_BASE_ADDR_LO     0x80u
#define MQD_CP_MQD_BASE_ADDR_HI     0x81u
#define MQD_CP_HQD_ACTIVE           0x82u
#define MQD_CP_HQD_VMID             0x83u
#define MQD_CP_HQD_PERSISTENT_STATE 0x84u
#define MQD_CP_HQD_PIPE_PRIORITY    0x85u
#define MQD_CP_HQD_QUEUE_PRIORITY   0x86u
#define MQD_CP_HQD_QUANTUM          0x87u
#define MQD_CP_HQD_PQ_BASE_LO       0x88u
#define MQD_CP_HQD_PQ_BASE_HI       0x89u
#define MQD_CP_HQD_PQ_RPTR          0x8au
#define MQD_CP_HQD_PQ_RPTR_REPORT_ADDR_LO 0x8bu
#define MQD_CP_HQD_PQ_RPTR_REPORT_ADDR_HI 0x8cu
#define MQD_CP_HQD_PQ_WPTR_POLL_ADDR_LO   0x8du
#define MQD_CP_HQD_PQ_WPTR_POLL_ADDR_HI   0x8eu
#define MQD_CP_HQD_PQ_DOORBELL_CONTROL    0x8fu
#define MQD_CP_HQD_PQ_CONTROL       0x91u
#define MQD_CP_HQD_IB_CONTROL       0x95u
#define MQD_CP_HQD_IQ_TIMER         0x96u
#define MQD_CP_MQD_CONTROL          0xa2u
#define MQD_CP_HQD_EOP_BASE_ADDR_LO 0xa5u
#define MQD_CP_HQD_EOP_BASE_ADDR_HI 0xa6u
#define MQD_CP_HQD_EOP_CONTROL      0xa7u

static void compute_mqd_init(volatile uint32_t *mqd, uint64_t mqd_mc,
        uint64_t ring_mc, uint64_t rptr_mc, uint64_t wptr_mc,
        uint64_t eop_mc, uint32_t queue_size, uint32_t doorbell_index,
        int is_kiq) {
    for(uint32_t i = 0; i < 512; i++)
        mqd[i] = 0;
    mqd[0] = 0xC0310800u;
    mqd[11] = 1;
    mqd[23] = 0xffffffffu;
    mqd[24] = 0xffffffffu;
    mqd[26] = 0xffffffffu;
    mqd[27] = 0xffffffffu;
    mqd[32] = 7;
    uint64_t eop_addr = eop_mc >> 8;
    mqd[MQD_CP_HQD_EOP_BASE_ADDR_LO] = (uint32_t)eop_addr;
    mqd[MQD_CP_HQD_EOP_BASE_ADDR_HI] = (uint32_t)(eop_addr >> 32);
    uint32_t eopc = 0x6u;
    eopc = field_set(eopc, 0x3fu, 0, order_base_2(MES_EOP_SIZE / 4u) - 1u);
    mqd[MQD_CP_HQD_EOP_CONTROL] = eopc;
    mqd[MQD_CP_MQD_BASE_ADDR_LO] = (uint32_t)(mqd_mc & ~3ULL);
    mqd[MQD_CP_MQD_BASE_ADDR_HI] = (uint32_t)(mqd_mc >> 32);
    mqd[MQD_CP_MQD_CONTROL] = 0x100u;
    uint64_t hqd_addr = ring_mc >> 8;
    mqd[MQD_CP_HQD_PQ_BASE_LO] = (uint32_t)hqd_addr;
    mqd[MQD_CP_HQD_PQ_BASE_HI] = (uint32_t)(hqd_addr >> 32);
    mqd[MQD_CP_HQD_PQ_RPTR_REPORT_ADDR_LO] = (uint32_t)(rptr_mc & ~3ULL);
    mqd[MQD_CP_HQD_PQ_RPTR_REPORT_ADDR_HI] =
            (uint32_t)((rptr_mc >> 32) & 0xffffu);
    mqd[MQD_CP_HQD_PQ_WPTR_POLL_ADDR_LO] = (uint32_t)(wptr_mc & 0xfffffff8ULL);
    mqd[MQD_CP_HQD_PQ_WPTR_POLL_ADDR_HI] =
            (uint32_t)((wptr_mc >> 32) & 0xffffu);
    uint32_t pqc = 0x00308509u;
    pqc = field_set(pqc, 0x3fu, 0, order_base_2(queue_size / 4u) - 1u);
    uint32_t rbs = order_base_2(4096u / 4u) - 1u;
    if(is_kiq)
        rbs <<= 8;
    pqc = field_set(pqc, 0x3f00u, 8, rbs);
    pqc = field_set(pqc, 0x10000000u, 28, 1);
    pqc = field_set(pqc, 0x20000000u, 29, is_kiq ? 0u : 1u);
    pqc = field_set(pqc, 0x40000000u, 30, 1);
    pqc = field_set(pqc, 0x80000000u, 31, 1);
    if(is_kiq)
        pqc = field_set(pqc, 0x08000000u, 27, 1);
    mqd[MQD_CP_HQD_PQ_CONTROL] = pqc;
    uint32_t dbc = 0;
    dbc = field_set(dbc, 0x0ffffffcu, 2, doorbell_index);
    dbc |= (1u << 30);
    mqd[MQD_CP_HQD_PQ_DOORBELL_CONTROL] = dbc;
    mqd[MQD_CP_HQD_ACTIVE] = is_kiq ? 1u : 0u;
    mqd[MQD_CP_HQD_VMID] = 0;
    uint32_t persist = 0x0be05501u;
    persist = field_set(persist, 0x3ff00u, 8, 0x55);
    mqd[MQD_CP_HQD_PERSISTENT_STATE] = persist;
    mqd[MQD_CP_HQD_IB_CONTROL] = 0x00300000u;
    mqd[MQD_CP_HQD_IQ_TIMER] = 0;
    mqd[MQD_CP_HQD_QUANTUM] = 0;
    mqd[MQD_CP_HQD_PIPE_PRIORITY] = is_kiq ? 0u : 2u;
    mqd[MQD_CP_HQD_QUEUE_PRIORITY] = is_kiq ? 0u : 15u;
    __sync_synchronize();
}

static int mes_enable(uint32_t gc0, uint32_t gc1) {
    (void)gc0;
    static const char *paths[2] = {
        "/usr/lib/firmware/amdgpu/gc_11_5_1_mes_2.bin",
        "/usr/lib/firmware/amdgpu/gc_11_5_1_mes1.bin"
    };
    uint64_t starts[2] = {0, 0};
    volatile uint8_t hdr[0x48];
    for(uint32_t p = 0; p < 2; p++) {
        for(uint32_t i = 0; i < sizeof(hdr); i++)
            hdr[i] = 0;
        if(psp_copy_file_range(paths[p], 0, sizeof(hdr), hdr) != 0) {
            printf("gpuinfo: COMP cannot read %s\n", paths[p]);
            return -1;
        }
        starts[p] = (uint64_t)psp_get32(hdr, 0x38) |
                    ((uint64_t)psp_get32(hdr, 0x3c) << 32);
    }
    uint32_t cntl = bsp_amdgpu_rreg(gc1 + 0x2807u);
    cntl |= (1u << 16) | (1u << 17);
    bsp_amdgpu_wreg(gc1 + 0x2807u, cntl);
    __sync_synchronize();
    usleep(1000);
    for(uint32_t p = 0; p < 2; p++) {
        gc_grbm_select(gc1, 3, p, 0, 0);
        uint64_t addr = starts[p] >> 2;
        bsp_amdgpu_wreg(gc1 + 0x2800u, (uint32_t)addr);
        bsp_amdgpu_wreg(gc1 + 0x289du, (uint32_t)(addr >> 32));
        __sync_synchronize();
    }
    gc_grbm_select(gc1, 0, 0, 0, 0);
    bsp_amdgpu_wreg(gc1 + 0x2807u, (1u << 26) | (1u << 27));
    __sync_synchronize();
    usleep(1000);
    uint32_t ver[2] = {0, 0};
    uint32_t pc[2] = {0, 0};
    for(uint32_t p = 0; p < 2; p++) {
        gc_grbm_select(gc1, 3, p, 0, 0);
        ver[p] = bsp_amdgpu_rreg(gc1 + 0x2849u);
        pc[p] = bsp_amdgpu_rreg(gc1 + 0x2800u);
    }
    gc_grbm_select(gc1, 0, 0, 0, 0);
    uint32_t mec = bsp_amdgpu_rreg(gc1 + 0x0802u);
    printf("gpuinfo: COMP mes_enable cntl=%08x gp3=%08x/%08x "
           "mec_cntl=%08x start=%llx pc=%08x/%08x\n",
            (unsigned)bsp_amdgpu_rreg(gc1 + 0x2807u),
            (unsigned)ver[0], (unsigned)ver[1],
            (unsigned)bsp_amdgpu_rreg(gc1 + 0x0802u),
            (unsigned long long)starts[0],
            (unsigned)pc[0], (unsigned)pc[1]);
    return (ver[0] != 0 || ver[1] != 0) ? 0 : -1;
}

static void kiq_program_hqd(uint32_t gc0, uint32_t gc1,
        volatile uint32_t *mqd, uint64_t mqd_mc, uint64_t ring_mc,
        uint64_t rptr_mc, uint64_t wptr_mc, uint64_t eop_mc,
        uint32_t queue_size, uint32_t doorbell_index) {
    compute_mqd_init(mqd, mqd_mc, ring_mc, rptr_mc, wptr_mc, eop_mc,
            queue_size, doorbell_index, 1);
    gc_grbm_select(gc1, 3, 1, 0, 0);
    uint32_t v = bsp_amdgpu_rreg(gc0 + 0x1facu);
    v = field_set(v, 0xfu, 0, 0);
    bsp_amdgpu_wreg(gc0 + 0x1facu, v);
    v = bsp_amdgpu_rreg(gc0 + 0x1fb8u);
    v = field_set(v, 0x40000000u, 30, 0);
    bsp_amdgpu_wreg(gc0 + 0x1fb8u, v);
    bsp_amdgpu_wreg(gc0 + 0x1fa9u, mqd[MQD_CP_MQD_BASE_ADDR_LO]);
    bsp_amdgpu_wreg(gc0 + 0x1faau, mqd[MQD_CP_MQD_BASE_ADDR_HI]);
    bsp_amdgpu_wreg(gc0 + 0x1fcbu, 0);
    bsp_amdgpu_wreg(gc0 + 0x1fceu, mqd[MQD_CP_HQD_EOP_BASE_ADDR_LO]);
    bsp_amdgpu_wreg(gc0 + 0x1fcfu, mqd[MQD_CP_HQD_EOP_BASE_ADDR_HI]);
    bsp_amdgpu_wreg(gc0 + 0x1fd0u, mqd[MQD_CP_HQD_EOP_CONTROL]);
    bsp_amdgpu_wreg(gc0 + 0x1fb1u, mqd[MQD_CP_HQD_PQ_BASE_LO]);
    bsp_amdgpu_wreg(gc0 + 0x1fb2u, mqd[MQD_CP_HQD_PQ_BASE_HI]);
    bsp_amdgpu_wreg(gc0 + 0x1fb4u, mqd[MQD_CP_HQD_PQ_RPTR_REPORT_ADDR_LO]);
    bsp_amdgpu_wreg(gc0 + 0x1fb5u, mqd[MQD_CP_HQD_PQ_RPTR_REPORT_ADDR_HI]);
    bsp_amdgpu_wreg(gc0 + 0x1fbau, mqd[MQD_CP_HQD_PQ_CONTROL]);
    bsp_amdgpu_wreg(gc0 + 0x1fb6u, mqd[MQD_CP_HQD_PQ_WPTR_POLL_ADDR_LO]);
    bsp_amdgpu_wreg(gc0 + 0x1fb7u, mqd[MQD_CP_HQD_PQ_WPTR_POLL_ADDR_HI]);
    bsp_amdgpu_wreg(gc0 + 0x1fb8u, mqd[MQD_CP_HQD_PQ_DOORBELL_CONTROL]);
    bsp_amdgpu_wreg(gc0 + 0x1fadu, mqd[MQD_CP_HQD_PERSISTENT_STATE]);
    bsp_amdgpu_wreg(gc0 + 0x1fb3u, 0);
    bsp_amdgpu_wreg(gc0 + 0x1fdfu, 0);
    bsp_amdgpu_wreg(gc0 + 0x1fe0u, 0);
    bsp_amdgpu_wreg(gc0 + 0x1fabu, mqd[MQD_CP_HQD_ACTIVE]);
    uint32_t pqstat = bsp_amdgpu_rreg(gc0 + 0x1e58u);
    pqstat |= (1u << 1);
    bsp_amdgpu_wreg(gc0 + 0x1e58u, pqstat);
    uint32_t poll = bsp_amdgpu_rreg(gc0 + 0x1e23u);
    poll &= ~0x80000000u;
    bsp_amdgpu_wreg(gc0 + 0x1e23u, poll);
    gc_grbm_select(gc1, 0, 0, 0, 0);
    __sync_synchronize();
}

static void cp_wptr_write(uint32_t gc0, uint32_t gc1, uint32_t me,
        uint32_t pipe, uint32_t queue, uint32_t vmid, uint32_t wptr) {
    gc_grbm_select(gc1, me, pipe, queue, vmid);
    bsp_amdgpu_wreg(gc0 + 0x1fdfu, wptr);
    bsp_amdgpu_wreg(gc0 + 0x1fe0u, 0);
    (void)bsp_amdgpu_rreg(gc0 + 0x1fdfu);
    __sync_synchronize();
    gc_grbm_select(gc1, 0, 0, 0, 0);
    __sync_synchronize();
}

static uint32_t comp_emit_sh_regs(volatile uint32_t *ring, uint32_t pos,
        uint32_t gc0, uint32_t reg, const uint32_t *vals, uint32_t n) {
    ring[pos++] = 0xC0000000u | (0x76u << 8) | (n << 16);
    ring[pos++] = gc0 + reg - 0x2c00u;
    for(uint32_t i = 0; i < n; i++)
        ring[pos++] = vals[i];
    return pos;
}

static uint32_t comp_emit_sh1(volatile uint32_t *ring, uint32_t pos,
        uint32_t gc0, uint32_t reg, uint32_t val) {
    uint32_t v[1] = { val };
    return comp_emit_sh_regs(ring, pos, gc0, reg, v, 1);
}

static uint32_t comp_emit_shader_state(volatile uint32_t *ring, uint32_t pos,
        uint32_t gc0, uint64_t shader_mc, uint64_t karg_mc,
        uint32_t rsrc1, uint32_t rsrc2, uint32_t rsrc3) {
    uint64_t src = shader_mc >> 8;
    uint32_t pgm[2] = { (uint32_t)src, (uint32_t)(src >> 32) };
    pos = comp_emit_sh_regs(ring, pos, gc0, 0x1bacu, pgm, 2);
    uint32_t rsrc[2] = { rsrc1, rsrc2 };
    pos = comp_emit_sh_regs(ring, pos, gc0, 0x1bb2u, rsrc, 2);
    pos = comp_emit_sh1(ring, pos, gc0, 0x1bc8u, rsrc3);
    pos = comp_emit_sh1(ring, pos, gc0, 0x1bb5u, 0); /* RESOURCE_LIMITS */
    pos = comp_emit_sh1(ring, pos, gc0, 0x1bb4u, 0); /* VMID */
    uint32_t start[3] = { 0, 0, 0 };
    pos = comp_emit_sh_regs(ring, pos, gc0, 0x1ba4u, start, 3);
    uint32_t nt[3] = { 64, 1, 1 };
    pos = comp_emit_sh_regs(ring, pos, gc0, 0x1ba7u, nt, 3);
    uint32_t se[5] = { 0xffffffffu, 0xffffffffu, 0, 0xffffffffu,
                       0xffffffffu };
    pos = comp_emit_sh_regs(ring, pos, gc0, 0x1bb6u, se, 5);
    uint32_t ud[2] = { (uint32_t)karg_mc, (uint32_t)(karg_mc >> 32) };
    return comp_emit_sh_regs(ring, pos, gc0, 0x1be0u, ud, 2);
}

static uint32_t comp_emit_dispatch(volatile uint32_t *ring, uint32_t pos,
        uint32_t groups_x) {
    ring[pos++] = 0xC0031502u; /* DISPATCH_DIRECT, shader type = compute */
    ring[pos++] = groups_x;
    ring[pos++] = 1;
    ring[pos++] = 1;
    ring[pos++] = 0x0000A045u; /* COMPUTE_SHADER_EN | FORCE_START_AT_000 |
                                * ORDER_MODE | TUNNEL_ENABLE | CS_W32_EN */
    return pos;
}

static uint32_t comp_emit_cache_flush(volatile uint32_t *ring, uint32_t pos) {
    /* ACQUIRE_MEM: invalidate L1/L2 and write back dirty GPU cache lines. */
    ring[pos++] = 0xC0000000u | (0x58u << 8) | (6u << 16);
    ring[pos++] = 0;
    ring[pos++] = 0xffffffffu;
    ring[pos++] = 0x00ffffffu;
    ring[pos++] = 0;
    ring[pos++] = 0;
    ring[pos++] = 0x0000000Au;
    ring[pos++] = 0x0000C3B1u;
    return pos;
}

static uint32_t comp_emit_release_fence(volatile uint32_t *ring, uint32_t pos,
        uint64_t fence_mc, uint32_t value) {
    ring[pos++] = 0xC0000000u | (0x49u << 8) | (6u << 16);
    ring[pos++] = 0x2fu | (6u << 8); /* CS_DONE, index 6 (GFX11 no GCR) */
    ring[pos++] = (1u << 29) | (3u << 24); /* DATA_SEL=1, INT_SEL=3, DST_SEL=MC */
    ring[pos++] = (uint32_t)fence_mc;
    ring[pos++] = (uint32_t)(fence_mc >> 32);
    ring[pos++] = value;
    ring[pos++] = 0;
    ring[pos++] = 0;
    return pos;
}

static int gfx_wake(const void *data, uint32_t size) {
    bsp_amdgpu_ip_t mp1, gc;
    if(bsp_amdgpu_discovery_ip(data, size, 0, 1, 0, &mp1) != 0 ||
            mp1.base_count == 0 ||
            bsp_amdgpu_discovery_ip(data, size, 0, 11, 0, &gc) != 0 ||
            gc.base_count < 2) {
        printf("gpuinfo: COMP SMU wake discovery failed\n");
        return -1;
    }
    uint32_t mp1b = bsp_amdgpu_ip_reg_base(&mp1, 0);
    uint32_t gc1 = bsp_amdgpu_ip_reg_base(&gc, 1);
    uint32_t reset = bsp_amdgpu_rreg(gc1 + 0x40bcu);
    if((reset & 0x1fu) == 0x1fu) {
        return 0;
    }
    uint32_t resp[2] = {0, 0};
    static const uint32_t msgs[2] = { 0x1Au, 0x16u };
    static const uint32_t args[2] = { 0u, 1u };
    for(uint32_t i = 0; i < 2; i++) {
        bsp_amdgpu_wreg(mp1b + 0x029au, 0);
        __sync_synchronize();
        bsp_amdgpu_wreg(mp1b + 0x0292u, args[i]);
        bsp_amdgpu_wreg(mp1b + 0x0282u, msgs[i]);
        __sync_synchronize();
        for(int t = 0; t < 2000; t++) {
            resp[i] = bsp_amdgpu_rreg(mp1b + 0x029au);
            if(resp[i] != 0)
                break;
            usleep(1000);
        }
    }
    int awake = 0;
    for(int i = 0; i < 2000; i++) {
        reset = bsp_amdgpu_rreg(gc1 + 0x40bcu);
        if((reset & 0x1fu) == 0x1fu) {
            awake = 1;
            break;
        }
        usleep(1000);
    }
    printf("gpuinfo: COMP wake disallow=%08x enable_imu=%08x "
           "reset_ctrl=%08x awake=%d\n",
            (unsigned)resp[0], (unsigned)resp[1],
            (unsigned)reset, awake);
    return (resp[0] != 0 && resp[1] != 0 && awake) ? 0 : -1;
}

#define GCVM_PTE_SYS_FLAGS (GCVM_PTE_FLAGS | (1ULL << 1))
static uint32_t _gart_next_page = 0x100u;

static uint64_t gart_map_phys(uint32_t gc0, uint64_t phy, uint32_t bytes) {
    volatile uint64_t *gart = (volatile uint64_t *)
            (_psp_vram + GCVM_GART_OFF);
    uint32_t pages = (bytes + 4095u) >> 12;
    uint32_t total = GCVM_GART_SIZE / 8u;
    if(pages == 0 || pages > total - _gart_next_page)
        return 0;
    uint32_t slot = _gart_next_page;
    _gart_next_page += pages;
    uint64_t base_phy = phy & ~0xfffULL;
    for(uint32_t i = 0; i < pages; i++) {
        gart[slot + i] = (base_phy + (uint64_t)i * 4096ULL) |
                GCVM_PTE_SYS_FLAGS;
    }
    __sync_synchronize();
    uint32_t inv_req = 1u | 0x00f80000u;
    bsp_amdgpu_wreg(gc0 + 0x16c0u, inv_req);
    for(int i = 0; i < 100000; i++) {
        if(bsp_amdgpu_rreg(gc0 + 0x16d2u) & 1u)
            break;
    }
    __sync_synchronize();
    return GCVM_GART_START + (uint64_t)slot * 4096ULL;
}

static int shm_alloc_phys(uint32_t bytes, int *id, void **va,
        uint64_t *phy) {
    static uint32_t seq = 0;
    for(int attempt = 0; attempt < 16; attempt++) {
        uint32_t key = 0x47545000u ^ ((uint32_t)getpid() << 8) ^
                ((seq++) & 0xffu) ^ ((uint32_t)attempt << 20);
        int sid = shmget((key_t)key, (int)bytes,
                0666 | IPC_CREAT | IPC_EXCL | SHM_NOCACHE);
        if(sid <= 0)
            continue;
        void *p = shmat(sid, NULL, 0);
        if(p == NULL || p == (void *)-1) {
            shmctl(sid, IPC_RMID, NULL);
            continue;
        }
        ewokos_addr_t pa = shm_phy_addr(sid, (ewokos_addr_t)p);
        if(pa == 0) {
            shmdt(p);
            shmctl(sid, IPC_RMID, NULL);
            continue;
        }
        *id = sid;
        *va = p;
        *phy = (uint64_t)pa;
        return 0;
    }
    return -1;
}

static void put64_dw(volatile uint32_t *p, uint32_t idx, uint64_t v) {
    p[idx] = (uint32_t)v;
    p[idx + 1u] = (uint32_t)(v >> 32);
}

static volatile uint8_t *_mes_wb_va;
static uint64_t _mes_wb_gva;
static uint32_t _mes_query_seq = 0;

static int mes_submit(volatile uint8_t *base, uint32_t gc0, uint32_t gc1,
        uint32_t *mes_wptr, const volatile uint32_t *pkt) {
    volatile uint32_t *ring = (volatile uint32_t *)(base + MES_RING_OFF);
    volatile uint64_t *api_fence =
            (volatile uint64_t *)(_mes_wb_va + MES_WB_APIFENCE);
    volatile uint64_t *qstatus =
            (volatile uint64_t *)(_mes_wb_va + MES_WB_QSTATUS);
    *api_fence = 0;
    *qstatus = 0;
    __sync_synchronize();
    for(uint32_t i = 0; i < 64u; i++) {
        uint32_t pos = (*mes_wptr + i) & ((MES_RING_SIZE / 4u) - 1u);
        ring[pos] = pkt[i];
    }
    uint32_t qpkt[64];
    for(uint32_t i = 0; i < 64u; i++)
        qpkt[i] = 0;
    uint64_t seq = (uint64_t)(++_mes_query_seq);
    qpkt[0] = 0x000400b1u; /* QUERY_SCHEDULER_STATUS */
    put64_dw(qpkt, 2, _mes_wb_gva + MES_WB_QSTATUS);
    put64_dw(qpkt, 4, seq);
    for(uint32_t i = 0; i < 64u; i++) {
        uint32_t pos = (*mes_wptr + 64u + i) & ((MES_RING_SIZE / 4u) - 1u);
        ring[pos] = qpkt[i];
    }
    *mes_wptr = (*mes_wptr + 128u) & ((MES_RING_SIZE / 4u) - 1u);
    __sync_synchronize();
    *(volatile uint64_t *)(base + MES_WPTR_OFF) = (uint64_t)*mes_wptr;
    __sync_synchronize();
    cp_wptr_write(gc0, gc1, 3, 0, 0, 0, *mes_wptr);
    for(int i = 0; i < 2200; i++) {
        if(*api_fence != 0 && *qstatus == seq)
            return 1;
        usleep(1000);
    }
    return 0;
}

static const uint32_t rlc_csb_words[240] = { 0xc0004a00u, 0x20000000u, 0xc0012800u, 0x80000000u, 0x80000000u, 0xc0d76900u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x40004000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00150055u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x80000000u, 0x40004000u, 0x0000ffffu, 0x00000000u, 0x40004000u, 0x00000000u, 0x40004000u, 0x00000000u, 0x40004000u, 0x00000000u, 0x40004000u, 0xaa99aaaau, 0x00000000u, 0xffffffffu, 0xffffffffu, 0x80000000u, 0x40004000u, 0x00000000u, 0x00000000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x00000000u, 0x00000000u, 0xc1106900u, 0x000000d8u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u };

static void gc_early_init(uint32_t gc0, uint32_t gc1) {
    uint32_t gb = bsp_amdgpu_rreg(gc0 + 0x13deu);
    uint32_t maxctx = bsp_amdgpu_rreg(gc0 + 0x1e4eu);
    uint32_t devid = bsp_amdgpu_rreg(gc0 + 0x1debu);
    gc_grbm_select(gc1, 0, 0, 0, 0);
    uint32_t shmem0 = bsp_amdgpu_rreg(gc1 + 0x09e4u);
    printf("gpuinfo: GC early gb=%08x maxctx=%08x devid=%08x shmem0=%08x\n",
            (unsigned)gb, (unsigned)maxctx, (unsigned)devid,
            (unsigned)shmem0);
    bsp_amdgpu_wreg(gc0 + 0x13deu, 0x00000343u);
    bsp_amdgpu_wreg(gc0 + 0x1e4eu, 7u);
    bsp_amdgpu_wreg(gc0 + 0x1debu, 1u);
    for(uint32_t vmid = 0; vmid < 16u; vmid++) {
        gc_grbm_select(gc1, 0, 0, 0, vmid);
        bsp_amdgpu_wreg(gc1 + 0x09e4u, 0x0000c00cu);
        if(vmid != 0)
            bsp_amdgpu_wreg(gc1 + 0x09e3u, 0x00010002u);
    }
    gc_grbm_select(gc1, 0, 0, 0, 0);
    for(uint32_t vmid = 1; vmid < 16u; vmid++) {
        bsp_amdgpu_wreg(gc0 + 0x20a0u + vmid * 2u, 0);
        bsp_amdgpu_wreg(gc0 + 0x20a1u + vmid * 2u, 0);
        bsp_amdgpu_wreg(gc0 + 0x20c0u + vmid, 0);
        bsp_amdgpu_wreg(gc0 + 0x20d0u + vmid, 0);
    }
    __sync_synchronize();
    printf("gpuinfo: GC early set gb=%08x maxctx=%08x devid=%08x\n",
            (unsigned)bsp_amdgpu_rreg(gc0 + 0x13deu),
            (unsigned)bsp_amdgpu_rreg(gc0 + 0x1e4eu),
            (unsigned)bsp_amdgpu_rreg(gc0 + 0x1debu));
}

static void rlc_init_level(uint32_t gc0, uint32_t gc1) {
    (void)gc0;
    volatile uint32_t *csb = (volatile uint32_t *)(_psp_vram + RLC_CSB_OFF);
    for(uint32_t i = 0; i < 240u; i++)
        csb[i] = rlc_csb_words[i];
    __sync_synchronize();
    uint64_t csb_mc = comp_mc(RLC_CSB_OFF);
    bsp_amdgpu_wreg(gc1 + 0x987u, (uint32_t)csb_mc);
    bsp_amdgpu_wreg(gc1 + 0x988u, (uint32_t)(csb_mc >> 32));
    bsp_amdgpu_wreg(gc1 + 0x989u, 0x3c0u);
    uint32_t srm = bsp_amdgpu_rreg(gc1 + 0x4c80u);
    srm |= 3u;
    bsp_amdgpu_wreg(gc1 + 0x4c80u, srm);
    uint32_t cntl = bsp_amdgpu_rreg(gc1 + 0x4c00u);
    cntl |= 1u;
    bsp_amdgpu_wreg(gc1 + 0x4c00u, cntl);
    __sync_synchronize();
    usleep(100);
    printf("gpuinfo: RLC init cntl=%08x srm=%08x csib=%08x/%08x len=%08x pg=%08x mgcg=%08x cgcg=%08x\n",
            (unsigned)bsp_amdgpu_rreg(gc1 + 0x4c00u),
            (unsigned)bsp_amdgpu_rreg(gc1 + 0x4c80u),
            (unsigned)bsp_amdgpu_rreg(gc1 + 0x987u),
            (unsigned)bsp_amdgpu_rreg(gc1 + 0x988u),
            (unsigned)bsp_amdgpu_rreg(gc1 + 0x989u),
            (unsigned)bsp_amdgpu_rreg(gc1 + 0x4c43u),
            (unsigned)bsp_amdgpu_rreg(gc1 + 0x4c1au),
            (unsigned)bsp_amdgpu_rreg(gc1 + 0x4c49u));
}

static void compute_test(const void *data, uint32_t size) {
    if(gfxhub_init(data, size) != 0) {
        printf("gpuinfo: COMP GFXHUB init failed\n");
        return;
    }
    bsp_amdgpu_ip_t gc;
    if(bsp_amdgpu_discovery_ip(data, size, 0, 11, 0, &gc) != 0 ||
            gc.base_count < 2) {
        printf("gpuinfo: COMP GC base1 missing\n");
        return;
    }
    uint32_t gc0 = bsp_amdgpu_ip_reg_base(&gc, 0);
    uint32_t gc1 = bsp_amdgpu_ip_reg_base(&gc, 1);
    gc_early_init(gc0, gc1);
    rlc_init_level(gc0, gc1);
    if(mes_enable(gc0, gc1) != 0) {
        printf("gpuinfo: COMP MES enable failed\n");
        return;
    }
    uint32_t sched = bsp_amdgpu_rreg(gc1 + 0x098au);
    sched &= 0xffffff00u;
    sched |= (3u << 5) | (1u << 3) | 0u;
    bsp_amdgpu_wreg(gc1 + 0x098au, sched);
    __sync_synchronize();
    bsp_amdgpu_wreg(gc1 + 0x098au, sched | 0x80u);
    bsp_amdgpu_wreg(gc0 + 0x1dfau, (0x8bu * 2u) << 2);
    bsp_amdgpu_wreg(gc0 + 0x1dfbu, (0xffu * 2u) << 2);
    bsp_amdgpu_wreg(gc0 + 0x1dfcu, (0x0u * 2u) << 2);
    bsp_amdgpu_wreg(gc0 + 0x1dfdu, (0x8au * 2u) << 2);
    __sync_synchronize();

    volatile uint8_t *base = _psp_vram;
    volatile uint32_t *kiq_ring = (volatile uint32_t *)(base + COMP_KIQ_RING_OFF);
    volatile uint32_t *kiq_mqd = (volatile uint32_t *)(base + COMP_KIQ_MQD_OFF);
    uint32_t kiq_db = (uint32_t)MES_DOORBELL_1 * 2u;
    for(uint32_t i = 0; i < CP_RING_SIZE / 4u; i++)
        kiq_ring[i] = 0;
    for(uint32_t i = 0; i < 0x1000 / 4u; i++)
        kiq_mqd[i] = 0;
    *(volatile uint32_t *)(base + COMP_KIQ_RPTR_OFF) = 0;
    *(volatile uint32_t *)(base + COMP_KIQ_WPTR_OFF) = 0;
    for(uint32_t i = 0; i < MES_EOP_SIZE / 4u; i++)
        ((volatile uint32_t *)(base + COMP_KIQ_EOP_OFF))[i] = 0;
    __sync_synchronize();
    kiq_program_hqd(gc0, gc1, kiq_mqd,
            comp_mc(COMP_KIQ_MQD_OFF), comp_mc(COMP_KIQ_RING_OFF),
            comp_mc(COMP_KIQ_RPTR_OFF), comp_mc(COMP_KIQ_WPTR_OFF),
            comp_mc(COMP_KIQ_EOP_OFF), CP_RING_SIZE, kiq_db);

    uint32_t scratch = gc1 + 0x2040u;
    bsp_amdgpu_wreg(scratch, 0xCAFEDEADu);
    __sync_synchronize();
    kiq_ring[0] = 0xC0033700u;
    kiq_ring[1] = 0x00010000u;
    kiq_ring[2] = scratch;
    kiq_ring[3] = 0;
    kiq_ring[4] = 0xDEADBEEFu;
    __sync_synchronize();
    cp_wptr_write(gc0, gc1, 3, 1, 0, 0, 5);
    int kiq_ok = 0;
    for(int i = 0; i < 2000; i++) {
        if(bsp_amdgpu_rreg(scratch) == 0xDEADBEEFu) {
            kiq_ok = 1;
            break;
        }
        usleep(1000);
    }
    gc_grbm_select(gc1, 3, 1, 0, 0);
    uint32_t kiq_rptr = bsp_amdgpu_rreg(gc0 + 0x1fb3u);
    uint32_t kiq_wptr = bsp_amdgpu_rreg(gc0 + 0x1fdfu);
    gc_grbm_select(gc1, 0, 0, 0, 0);
    printf("gpuinfo: COMP kiq_test ok=%d scratch=%08x rptr=%08x wptr=%08x "
           "sched=%08x\n",
            kiq_ok, (unsigned)bsp_amdgpu_rreg(scratch),
            (unsigned)kiq_rptr, (unsigned)kiq_wptr,
            (unsigned)bsp_amdgpu_rreg(gc1 + 0x098au));
    if(!kiq_ok)
        return;

    int wb_sid = -1;
    void *wb_va = NULL;
    uint64_t wb_phy = 0;
    if(shm_alloc_phys(4096, &wb_sid, &wb_va, &wb_phy) != 0) {
        printf("gpuinfo: COMP wb shm failed\n");
        return;
    }
    uint64_t wb_gva = gart_map_phys(gc0, wb_phy, 4096);
    if(wb_gva == 0) {
        printf("gpuinfo: COMP wb gart map failed\n");
        return;
    }
    for(uint32_t i = 0; i < 4096u; i++)
        ((volatile uint8_t *)wb_va)[i] = 0;
    _mes_wb_va = (volatile uint8_t *)wb_va;
    _mes_wb_gva = wb_gva;
    __sync_synchronize();
    uint32_t kiq_p = 5;
    int comp_ring_sid = -1;
    void *comp_ring_va = NULL;
    uint64_t comp_ring_phy = 0;
    if(shm_alloc_phys(0x2000, &comp_ring_sid, &comp_ring_va,
            &comp_ring_phy) != 0) {
        printf("gpuinfo: COMP ring shm failed\n");
        return;
    }
    uint64_t comp_ring_gva = gart_map_phys(gc0, comp_ring_phy, 0x2000);
    if(comp_ring_gva == 0) {
        printf("gpuinfo: COMP ring gart map failed\n");
        return;
    }
    volatile uint32_t *comp_ring = (volatile uint32_t *)comp_ring_va;

    printf("gpuinfo: wb page phy=%llx gva=%llx ring_gva=%llx\n",
            (unsigned long long)wb_phy, (unsigned long long)wb_gva,
            (unsigned long long)comp_ring_gva);

    /* Map and start the MES scheduler ring (me=3, pipe=0), then configure
     * MES hardware resources before any legacy queue can be scheduled. */
    volatile uint32_t *mes_ring = (volatile uint32_t *)(base + MES_RING_OFF);
    volatile uint32_t *mes_mqd = (volatile uint32_t *)(base + MES_MQD_OFF);
    uint64_t mes_ring_mc = comp_mc(MES_RING_OFF);
    uint64_t mes_mqd_mc = comp_mc(MES_MQD_OFF);
    uint64_t mes_rptr_mc = comp_mc(MES_RPTR_OFF);
    uint64_t mes_wptr_mc = comp_mc(MES_WPTR_OFF);
    uint64_t mes_eop_mc = comp_mc(MES_EOP_OFF);
    uint32_t mes_db = (uint32_t)MES_DOORBELL_0 * 2u;
    for(uint32_t i = 0; i < MES_RING_SIZE / 4u; i++)
        mes_ring[i] = 0;
    for(uint32_t i = 0; i < 0x1000 / 4u; i++)
        mes_mqd[i] = 0;
    for(uint32_t i = 0; i < MES_EOP_SIZE / 4u; i++)
        ((volatile uint32_t *)(base + MES_EOP_OFF))[i] = 0;
    *(volatile uint32_t *)(base + MES_RPTR_OFF) = 0;
    *(volatile uint64_t *)(base + MES_WPTR_OFF) = 0;
    for(uint32_t i = 0; i < 0x1000 / 4u; i++) {
        ((volatile uint32_t *)(base + MES_CTX_OFF))[i] = 0;
        ((volatile uint32_t *)(base + MES_STATUS_OFF))[i] = 0;
    }
    __sync_synchronize();
    compute_mqd_init(mes_mqd, mes_mqd_mc, mes_ring_mc, mes_rptr_mc,
            mes_wptr_mc, mes_eop_mc, MES_RING_SIZE, mes_db, 1);
    kiq_ring[kiq_p++] = 0xC005A200u; /* MAP_QUEUES MES scheduler */
    kiq_ring[kiq_p++] = 0x34080000u; /* me=2, eng_sel=5, num_q=1 */
    kiq_ring[kiq_p++] = (mes_db << 2);
    kiq_ring[kiq_p++] = (uint32_t)mes_mqd_mc;
    kiq_ring[kiq_p++] = (uint32_t)(mes_mqd_mc >> 32);
    kiq_ring[kiq_p++] = (uint32_t)mes_wptr_mc;
    kiq_ring[kiq_p++] = (uint32_t)(mes_wptr_mc >> 32);
    kiq_ring[kiq_p++] = 0xC0033700u;
    kiq_ring[kiq_p++] = 0x00010000u;
    kiq_ring[kiq_p++] = scratch;
    kiq_ring[kiq_p++] = 0;
    kiq_ring[kiq_p++] = 0x4D455300u;
    bsp_amdgpu_wreg(scratch, 0xCAFEDEADu);
    __sync_synchronize();
    cp_wptr_write(gc0, gc1, 3, 1, 0, 0, kiq_p);
    int mes_map_ok = 0;
    for(int i = 0; i < 2000; i++) {
        if(bsp_amdgpu_rreg(scratch) == 0x4D455300u) {
            mes_map_ok = 1;
            break;
        }
        usleep(1000);
    }
    gc_grbm_select(gc1, 3, 0, 0, 0);
    uint32_t mes_active = bsp_amdgpu_rreg(gc0 + 0x1fabu);
    uint32_t mes_mqd_reg = bsp_amdgpu_rreg(gc0 + 0x1fa9u);
    gc_grbm_select(gc1, 0, 0, 0, 0);
    printf("gpuinfo: MES map ok=%d active=%08x mqd=%08x ring=%08x db=%x\n",
            mes_map_ok, (unsigned)mes_active, (unsigned)mes_mqd_reg,
            (unsigned)*(volatile uint32_t *)(base + MES_RPTR_OFF),
            (unsigned)mes_db);
    if(!mes_map_ok || !(mes_active & 1u))
        return;

    uint32_t mes_pkt[64];
    for(uint32_t i = 0; i < 64u; i++)
        mes_pkt[i] = 0;
    mes_pkt[0] = 0x00040001u; /* type=1, SET_HW_RSRC, dwsize=64 */
    mes_pkt[1] = 0x0000ff00u; /* vmid_mask_mmhub */
    mes_pkt[2] = 0x0000ff00u; /* vmid_mask_gfxhub */
    mes_pkt[3] = 0x1000u; /* gds_size */
    mes_pkt[4] = 0; /* paging_vmid */
    for(uint32_t i = 0; i < 4u; i++)
        mes_pkt[5u + i] = 0xcu; /* compute_hqd_mask[0..3] */
    mes_pkt[13] = 0x00000002u; /* gfx_hqd_mask[0] */
    mes_pkt[15] = 0xfcu; /* sdma_hqd_mask[0] */
    for(uint32_t i = 0; i < 5u; i++)
        mes_pkt[17u + i] = 0x800u + i * 2u; /* MES doorbell page */
    put64_dw(mes_pkt, 22, wb_gva + MES_WB_SCHCTX);
    put64_dw(mes_pkt, 24, wb_gva + MES_WB_QSTATFENCE);
    bsp_amdgpu_ip_t mmhub_ip, oss_ip;
    int have_mmhub_ip = bsp_amdgpu_discovery_ip(data, size, 0, 34, 0,
            &mmhub_ip) == 0;
    int have_oss_ip = bsp_amdgpu_discovery_ip(data, size, 0, 40, 0,
            &oss_ip) == 0;
    uint32_t gc_bases[5] = {0, 0, 0, 0, 0};
    uint32_t mm_bases[5] = {0, 0, 0, 0, 0};
    uint32_t oss_bases[5] = {0, 0, 0, 0, 0};
    for(uint32_t i = 0; i < 5u; i++) {
        if(i < gc.base_count)
            gc_bases[i] = bsp_amdgpu_ip_reg_base(&gc, i);
        if(have_mmhub_ip && i < mmhub_ip.base_count)
            mm_bases[i] = bsp_amdgpu_ip_reg_base(&mmhub_ip, i);
        if(have_oss_ip && i < oss_ip.base_count)
            oss_bases[i] = bsp_amdgpu_ip_reg_base(&oss_ip, i);
        mes_pkt[26u + i] = gc_bases[i];
        mes_pkt[34u + i] = mm_bases[i];
        mes_pkt[42u + i] = oss_bases[i];
    }
    put64_dw(mes_pkt, 50, wb_gva + MES_WB_APIFENCE);
    put64_dw(mes_pkt, 52, 1u);
    mes_pkt[54] = 0x447u; /* disable_reset|vmid_compute|no_log|quantum|reg_poll */
    mes_pkt[55] = 50u; /* oversubscription_timer */
    uint32_t mes_wptr = 0;
    int mes_rsrc_ok = mes_submit(base, gc0, gc1, &mes_wptr, mes_pkt);
    gc_grbm_select(gc1, 3, 0, 0, 0);
    uint32_t mes_rptr1 = bsp_amdgpu_rreg(gc0 + 0x1fb3u);
    uint32_t mes_wptr1 = bsp_amdgpu_rreg(gc0 + 0x1fdfu);
    uint32_t mes_act1 = bsp_amdgpu_rreg(gc0 + 0x1fabu);
    gc_grbm_select(gc1, 0, 0, 0, 0);
    printf("gpuinfo: MES set_hw_rsrc ok=%d fence=%llx rptr=%08x wptr=%08x "
           "act=%08x bases=%08x/%x/%x oss=%x\n",
            mes_rsrc_ok,
            (unsigned long long)*(volatile uint64_t *)((volatile uint8_t *)wb_va + MES_WB_APIFENCE),
            (unsigned)mes_rptr1, (unsigned)mes_wptr1, (unsigned)mes_act1,
            (unsigned)gc_bases[0], (unsigned)mm_bases[0],
            (unsigned)mm_bases[1], (unsigned)oss_bases[0]);
    if(!mes_rsrc_ok)
        return;

    for(uint32_t i = 0; i < 0x1000 / 4u; i++)
        ((volatile uint32_t *)(base + MES_RES1_OFF))[i] = 0;
    for(uint32_t i = 0; i < 64u; i++)
        mes_pkt[i] = 0;
    mes_pkt[0] = 0x00040131u; /* type=1, SET_HW_RSRC_1, dwsize=64 */
    put64_dw(mes_pkt, 1, wb_gva + MES_WB_APIFENCE);
    put64_dw(mes_pkt, 3, 1u);
    mes_pkt[7] = 1u; /* enable_mes_info_ctx */
    put64_dw(mes_pkt, 13, comp_mc(MES_RES1_OFF));
    __sync_synchronize();
    int mes_rsrc1_ok = mes_submit(base, gc0, gc1, &mes_wptr, mes_pkt);
    gc_grbm_select(gc1, 3, 0, 0, 0);
    uint32_t mes_rptr1b = bsp_amdgpu_rreg(gc0 + 0x1fb3u);
    uint32_t mes_wptr1b = bsp_amdgpu_rreg(gc0 + 0x1fdfu);
    gc_grbm_select(gc1, 0, 0, 0, 0);
    printf("gpuinfo: MES set_hw_rsrc_1 ok=%d fence=%llx rptr=%08x wptr=%08x\n",
            mes_rsrc1_ok,
            (unsigned long long)*(volatile uint64_t *)((volatile uint8_t *)wb_va + MES_WB_APIFENCE),
            (unsigned)mes_rptr1b, (unsigned)mes_wptr1b);
    if(!mes_rsrc1_ok)
        return;

    for(uint32_t i = 0; i < 64u; i++)
        mes_pkt[i] = 0;
    mes_pkt[0] = 0x000400b1u; /* QUERY_SCHEDULER_STATUS */
    put64_dw(mes_pkt, 2, wb_gva + MES_WB_APIFENCE);
    put64_dw(mes_pkt, 4, 1u);
    int mes_query_ok = mes_submit(base, gc0, gc1, &mes_wptr, mes_pkt);
    printf("gpuinfo: MES query_status ok=%d\n", mes_query_ok);
    if(!mes_query_ok)
        return;

    for(uint32_t i = 0; i < 64u; i++)
        mes_pkt[i] = 0;
    mes_pkt[0] = 0x000400e1u; /* MISC */
    mes_pkt[1] = 8u; /* MESAPI_MISC__CHANGE_CONFIG */
    put64_dw(mes_pkt, 2, wb_gva + MES_WB_APIFENCE);
    put64_dw(mes_pkt, 4, 1u);
    int mes_cfg_ok = mes_submit(base, gc0, gc1, &mes_wptr, mes_pkt);
    printf("gpuinfo: MES change_config ok=%d\n", mes_cfg_ok);
    if(!mes_cfg_ok)
        return;
    gc_grbm_select(gc1, 3, 0, 0, 0);
    printf("gpuinfo: MES gp0=%08x gp1=%08x gp2=%08x gp3=%08x pc=%08x\n",
            (unsigned)bsp_amdgpu_rreg(gc1 + 0x2843u),
            (unsigned)bsp_amdgpu_rreg(gc1 + 0x2845u),
            (unsigned)bsp_amdgpu_rreg(gc1 + 0x2847u),
            (unsigned)bsp_amdgpu_rreg(gc1 + 0x2849u),
            (unsigned)bsp_amdgpu_rreg(gc1 + 0x2813u));
    gc_grbm_select(gc1, 0, 0, 0, 0);

    uint32_t mec_cntl = bsp_amdgpu_rreg(gc1 + 0x0802u);
    mec_cntl &= ~(1u << 30);
    bsp_amdgpu_wreg(gc1 + 0x0802u, mec_cntl);
    __sync_synchronize();
    usleep(1000);


    uint64_t comp_rptr_gva = wb_gva + MES_WB_RPTR;
    uint64_t comp_wptr_gva = wb_gva + MES_WB_WPTR;
    uint64_t comp_eop_gva = wb_gva + MES_WB_EOP;
    uint64_t comp_fence_gva = wb_gva + MES_WB_FENCE;
    uint64_t comp_fence_mc = comp_fence_gva;
    volatile uint32_t *comp_fence = (volatile uint32_t *)
            ((volatile uint8_t *)wb_va + MES_WB_FENCE);
    volatile uint32_t *comp_rptr = (volatile uint32_t *)
            ((volatile uint8_t *)wb_va + MES_WB_RPTR);
    uint32_t comp_db = (uint32_t)MEC_DOORBELL_0 * 2u;
    for(uint32_t i = 0; i < 0x2000 / 4u; i++)
        comp_ring[i] = 0;
    *(volatile uint64_t *)((volatile uint8_t *)wb_va + MES_WB_WPTR) = 0;
    *(volatile uint32_t *)((volatile uint8_t *)wb_va + MES_WB_RPTR) = 0;
    *(volatile uint32_t *)((volatile uint8_t *)wb_va + MES_WB_FENCE) = 0;
    for(uint32_t i = 0; i < MES_EOP_SIZE / 4u; i++)
        ((volatile uint32_t *)((volatile uint8_t *)wb_va + MES_WB_EOP))[i] = 0;
    __sync_synchronize();
    gc_grbm_select(gc1, 1, 0, 0, 0);
    if(bsp_amdgpu_rreg(gc0 + 0x1fabu) & 1u) {
        bsp_amdgpu_wreg(gc0 + 0x1fc1u, 1);
        for(int i = 0; i < 10000; i++) {
            if(!(bsp_amdgpu_rreg(gc0 + 0x1fabu) & 1u))
                break;
            usleep(10);
        }
        bsp_amdgpu_wreg(gc0 + 0x1fc1u, 0);
    }
    bsp_amdgpu_wreg(gc0 + 0x1fabu, 0);
    bsp_amdgpu_wreg(gc0 + 0x1fdfu, 0);
    bsp_amdgpu_wreg(gc0 + 0x1fe0u, 0);
    bsp_amdgpu_wreg(gc0 + 0x1fb3u, 0);
    uint32_t cq_poll = bsp_amdgpu_rreg(gc0 + 0x1e23u);
    cq_poll &= ~0x80000000u;
    bsp_amdgpu_wreg(gc0 + 0x1e23u, cq_poll);
    gc_grbm_select(gc1, 0, 0, 0, 0);
    __sync_synchronize();
    uint64_t cleaner_mc = comp_mc(MES_RES1_OFF) >> 8;
    int setres_ok = 0;
    uint32_t p = kiq_p;
    for(int attempt = 0; attempt < 4 && !setres_ok; attempt++) {
        p = kiq_p;
        kiq_ring[p++] = 0xC006A000u; /* SET_RESOURCES */
        kiq_ring[p++] = 0x000A0000u;
        kiq_ring[p++] = 0xffffffffu;
        kiq_ring[p++] = 0xffffffffu;
        kiq_ring[p++] = (uint32_t)cleaner_mc;
        kiq_ring[p++] = (uint32_t)(cleaner_mc >> 32);
        kiq_ring[p++] = 0;
        kiq_ring[p++] = 0;
        kiq_ring[p++] = 0xC0033700u; /* KIQ scratch fence */
        kiq_ring[p++] = 0x00010000u;
        kiq_ring[p++] = scratch;
        kiq_ring[p++] = 0;
        kiq_ring[p++] = 0x5E750001u;
        kiq_p = p;
        __sync_synchronize();
        *(volatile uint64_t *)(base + COMP_KIQ_WPTR_OFF) = (uint64_t)p;
        bsp_amdgpu_wreg(scratch, 0xCAFEDEADu);
        __sync_synchronize();
        cp_wptr_write(gc0, gc1, 3, 1, 0, 0, p);
        for(int i = 0; i < 2000; i++) {
            if(bsp_amdgpu_rreg(scratch) == 0x5E750001u) {
                setres_ok = 1;
                break;
            }
            usleep(1000);
        }
    }
    printf("gpuinfo: COMP set_resources attempts_end p=%u ok=%d\n",
            (unsigned)p, setres_ok);
    gc_grbm_select(gc1, 3, 1, 0, 0);
    uint32_t krptr = bsp_amdgpu_rreg(gc0 + 0x1fb3u);
    uint32_t kwptr = bsp_amdgpu_rreg(gc0 + 0x1fdfu);
    uint32_t kact = bsp_amdgpu_rreg(gc0 + 0x1fabu);
    uint32_t kpqc = bsp_amdgpu_rreg(gc0 + 0x1fbau);
    gc_grbm_select(gc1, 0, 0, 0, 0);
    printf("gpuinfo: COMP set_resources ok=%d scratch=%08x "
           "kiq rptr=%08x wptr=%08x act=%08x pqc=%08x "
           "kiqw=%08x/%08x/%08x/%08x/%08x\n",
            setres_ok, (unsigned)bsp_amdgpu_rreg(scratch),
            (unsigned)krptr, (unsigned)kwptr, (unsigned)kact,
            (unsigned)kpqc,
            (unsigned)kiq_ring[25], (unsigned)kiq_ring[26],
            (unsigned)kiq_ring[27], (unsigned)kiq_ring[28],
            (unsigned)kiq_ring[29]);

    int comp_mqd_sid = -1;
    void *comp_mqd_va = NULL;
    uint64_t comp_mqd_phy = 0;
    if(shm_alloc_phys(4096, &comp_mqd_sid, &comp_mqd_va, &comp_mqd_phy) != 0) {
        printf("gpuinfo: COMP mqd shm failed\n");
        return;
    }
    volatile uint32_t *comp_mqd = (volatile uint32_t *)comp_mqd_va;
    uint64_t comp_mqd_mc = gart_map_phys(gc0, comp_mqd_phy, 4096);
    if(comp_mqd_mc == 0) {
        printf("gpuinfo: COMP mqd gart map failed\n");
        return;
    }
    printf("gpuinfo: comp mqd_gva=%llx\n", (unsigned long long)comp_mqd_mc);
    for(uint32_t i = 0; i < 0x1000 / 4u; i++)
        comp_mqd[i] = 0;
    compute_mqd_init(comp_mqd, comp_mqd_mc, comp_ring_gva, comp_rptr_gva,
            comp_wptr_gva, comp_eop_gva, 0x2000u, comp_db, 0);
    printf("gpuinfo: COMP mqd dump:");
    for(uint32_t i = 0; i < 192u; i++) {
        if(comp_mqd[i])
            printf(" %03x=%08x", (unsigned)i, (unsigned)comp_mqd[i]);
    }
    printf("\n");

    for(uint32_t i = 0; i < 64u; i++)
        mes_pkt[i] = 0;
    mes_pkt[0] = 0x00040021u; /* type=1, ADD_QUEUE, dwsize=64 */
    mes_pkt[18] = comp_db; /* doorbell_offset */
    put64_dw(mes_pkt, 19, comp_mqd_mc);
    put64_dw(mes_pkt, 21, comp_wptr_gva);
    mes_pkt[27] = 1u; /* MES_QUEUE_TYPE_COMPUTE */
    mes_pkt[36] = 0x2000u; /* map_legacy_kq */
    put64_dw(mes_pkt, 37, wb_gva + MES_WB_APIFENCE);
    put64_dw(mes_pkt, 39, 1u);
    mes_pkt[48] = 0u; /* pipe_id */
    mes_pkt[49] = 0u; /* queue_id */
    gc_grbm_select(gc1, 3, 0, 0, 0);
    uint32_t mes_pc_before = bsp_amdgpu_rreg(gc1 + 0x2813u);
    gc_grbm_select(gc1, 0, 0, 0, 0);
    int map_ok = mes_submit(base, gc0, gc1, &mes_wptr, mes_pkt);
    gc_grbm_select(gc1, 1, 0, 0, 0);
    uint32_t c_active = bsp_amdgpu_rreg(gc0 + 0x1fabu);
    uint32_t c_rptr = bsp_amdgpu_rreg(gc0 + 0x1fb3u);
    uint32_t c_wptr = bsp_amdgpu_rreg(gc0 + 0x1fdfu);
    uint32_t c_qc = bsp_amdgpu_rreg(gc0 + 0x1fbau);
    uint32_t c_dbc = bsp_amdgpu_rreg(gc0 + 0x1fb8u);
    uint32_t c_base = bsp_amdgpu_rreg(gc0 + 0x1fb1u);
    uint32_t c_mqd = bsp_amdgpu_rreg(gc0 + 0x1fa9u);
    gc_grbm_select(gc1, 3, 0, 0, 0);
    uint32_t mes_rptr2 = bsp_amdgpu_rreg(gc0 + 0x1fb3u);
    uint32_t mes_wptr2 = bsp_amdgpu_rreg(gc0 + 0x1fdfu);
    uint32_t mes_act2 = bsp_amdgpu_rreg(gc0 + 0x1fabu);
    gc_grbm_select(gc1, 0, 0, 0, 0);
    printf("gpuinfo: COMP map_queues ok=%d fence=%llx active=%08x "
           "rptr=%08x wptr=%08x pqc=%08x dbc=%08x base=%08x mqd=%08x "
           "rptr_mem=%08x wptr_reg=%08x mesr=%08x mesw=%08x mesa=%08x\n",
            map_ok,
            (unsigned long long)*(volatile uint64_t *)((volatile uint8_t *)wb_va + MES_WB_APIFENCE),
            (unsigned)c_active, (unsigned)c_rptr, (unsigned)c_wptr,
            (unsigned)c_qc, (unsigned)c_dbc,
            (unsigned)c_base, (unsigned)c_mqd,
            (unsigned)*comp_rptr,
            (unsigned)kiq_rptr, (unsigned)mes_rptr2, (unsigned)mes_wptr2,
            (unsigned)mes_act2);
    if(!map_ok) {
        gc_grbm_select(gc1, 3, 0, 0, 0);
        uint32_t mes_pc = bsp_amdgpu_rreg(gc1 + 0x2813u);
        uint32_t mes_cntl2 = bsp_amdgpu_rreg(gc1 + 0x2807u);
        uint32_t mes_gp3 = bsp_amdgpu_rreg(gc1 + 0x2849u);
        uint32_t mcause_lo = bsp_amdgpu_rreg(gc1 + 0x281au);
        uint32_t mcause_hi = bsp_amdgpu_rreg(gc1 + 0x281bu);
        uint32_t mbaddr_lo = bsp_amdgpu_rreg(gc1 + 0x281cu);
        uint32_t mbaddr_hi = bsp_amdgpu_rreg(gc1 + 0x281du);
        uint32_t mepc_lo = bsp_amdgpu_rreg(gc1 + 0x2818u);
        uint32_t mepc_hi = bsp_amdgpu_rreg(gc1 + 0x2819u);
        uint32_t mstatus_lo = bsp_amdgpu_rreg(gc1 + 0x2816u);
        uint32_t mstatus_hi = bsp_amdgpu_rreg(gc1 + 0x2817u);
        uint32_t mtvec_lo = bsp_amdgpu_rreg(gc1 + 0x2801u);
        uint32_t mtvec_hi = bsp_amdgpu_rreg(gc1 + 0x2802u);
        uint32_t mscratch_lo = bsp_amdgpu_rreg(gc1 + 0x2815u);
        uint32_t mie_lo = bsp_amdgpu_rreg(gc1 + 0x280eu);
        uint32_t mip_lo = bsp_amdgpu_rreg(gc1 + 0x281eu);
        uint32_t mtimecmp_lo = bsp_amdgpu_rreg(gc1 + 0x2838u);
        uint32_t mtimecmp_hi = bsp_amdgpu_rreg(gc1 + 0x2839u);
        uint32_t mtime_lo = bsp_amdgpu_rreg(gc1 + 0x2828u);
        uint32_t mtime_hi = bsp_amdgpu_rreg(gc1 + 0x2829u);
        gc_grbm_select(gc1, 0, 0, 0, 0);
        uint32_t pcs[8];
        for(int pi = 0; pi < 8; pi++) {
            gc_grbm_select(gc1, 3, 0, 0, 0);
            pcs[pi] = bsp_amdgpu_rreg(gc1 + 0x2813u);
            gc_grbm_select(gc1, 0, 0, 0, 0);
            usleep(200);
        }
        printf("gpuinfo: MES fail qfence=%llx pc=%08x/%08x cntl=%08x gp3=%08x\n",
                (unsigned long long)*(volatile uint64_t *)((volatile uint8_t *)wb_va + MES_WB_QSTATUS),
                (unsigned)mes_pc_before, (unsigned)mes_pc,
                (unsigned)mes_cntl2, (unsigned)mes_gp3);
        printf("gpuinfo: MES pcs=%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x\n",
                (unsigned)pcs[0], (unsigned)pcs[1], (unsigned)pcs[2],
                (unsigned)pcs[3], (unsigned)pcs[4], (unsigned)pcs[5],
                (unsigned)pcs[6], (unsigned)pcs[7]);
        printf("gpuinfo: MES trap mcause=%08x/%08x mepc=%08x/%08x "
               "mbad=%08x/%08x mstatus=%08x/%08x mtvec=%08x/%08x "
               "mscratch=%08x\n",
                (unsigned)mcause_lo, (unsigned)mcause_hi,
                (unsigned)mepc_lo, (unsigned)mepc_hi,
                (unsigned)mbaddr_lo, (unsigned)mbaddr_hi,
                (unsigned)mstatus_lo, (unsigned)mstatus_hi,
                (unsigned)mtvec_lo, (unsigned)mtvec_hi,
                (unsigned)mscratch_lo);
        printf("gpuinfo: MES irq mie=%08x mip=%08x mtimecmp=%08x/%08x "
               "mtime=%08x/%08x\n",
                (unsigned)mie_lo, (unsigned)mip_lo,
                (unsigned)mtimecmp_lo, (unsigned)mtimecmp_hi,
                (unsigned)mtime_lo, (unsigned)mtime_hi);
        for(uint32_t i = 0; i < 64u; i++)
            mes_pkt[i] = 0;
        mes_pkt[0] = 0x000400e1u;
        mes_pkt[1] = 8u;
        put64_dw(mes_pkt, 2, wb_gva + MES_WB_APIFENCE);
        put64_dw(mes_pkt, 4, 1u);
        int alive_ok = mes_submit(base, gc0, gc1, &mes_wptr, mes_pkt);
        gc_grbm_select(gc1, 3, 0, 0, 0);
        uint32_t mes_rptr3 = bsp_amdgpu_rreg(gc0 + 0x1fb3u);
        uint32_t mes_wptr3 = bsp_amdgpu_rreg(gc0 + 0x1fdfu);
        gc_grbm_select(gc1, 0, 0, 0, 0);
        printf("gpuinfo: MES alive after fail=%d mesr=%08x mesw=%08x\n",
                alive_ok, (unsigned)mes_rptr3, (unsigned)mes_wptr3);
        return;
    }
    if(!map_ok || !(c_active & 1u))
        return;

    comp_ring[0] = 0xC0033700u; /* WRITE_DATA DST_SEL=5 MEMORY */
    comp_ring[1] = 0x00100500u; /* WR_CONFIRM */
    comp_ring[2] = (uint32_t)comp_fence_mc;
    comp_ring[3] = (uint32_t)(comp_fence_mc >> 32);
    comp_ring[4] = 0x1234ABCDu;
    __sync_synchronize();
    int fence_ok = 0;
    for(int attempt = 0; attempt < 5 && !fence_ok; attempt++) {
        *(volatile uint64_t *)((volatile uint8_t *)wb_va + MES_WB_WPTR) = 5u;
        __sync_synchronize();
        cp_wptr_write(gc0, gc1, 1, 0, 0, 0, 5);
        gc_grbm_select(gc1, 1, 0, 0, 0);
        uint32_t w_lo = bsp_amdgpu_rreg(gc0 + 0x1fdfu);
        uint32_t w_hi = bsp_amdgpu_rreg(gc0 + 0x1fe0u);
        uint32_t r_lo = bsp_amdgpu_rreg(gc0 + 0x1fb3u);
        uint32_t act = bsp_amdgpu_rreg(gc0 + 0x1fabu);
        uint32_t pqs = bsp_amdgpu_rreg(gc0 + 0x1e58u);
        uint32_t pol = bsp_amdgpu_rreg(gc0 + 0x1e23u);
        gc_grbm_select(gc1, 0, 0, 0, 0);
        printf("gpuinfo: COMP cw try=%d act=%08x wptr=%08x/%08x "
               "rptr=%08x pqstat=%08x poll=%08x fence=%08x\n",
                attempt, (unsigned)act, (unsigned)w_lo, (unsigned)w_hi,
                (unsigned)r_lo, (unsigned)pqs, (unsigned)pol,
                (unsigned)*comp_fence);
        for(int i = 0; i < 400; i++) {
            if(*comp_fence == 0x1234ABCDu) {
                fence_ok = 1;
                break;
            }
            usleep(1000);
        }
        if(!fence_ok)
            usleep(10000);
    }
    gc_grbm_select(gc1, 1, 0, 0, 0);
    uint32_t c2_active = bsp_amdgpu_rreg(gc0 + 0x1fabu);
    uint32_t c2_rptr = bsp_amdgpu_rreg(gc0 + 0x1fb3u);
    uint32_t c2_wptr = bsp_amdgpu_rreg(gc0 + 0x1fdfu);
    uint32_t c2_deq = bsp_amdgpu_rreg(gc0 + 0x1fc1u);
    uint32_t c2_ib = bsp_amdgpu_rreg(gc0 + 0x1fbeu);
    gc_grbm_select(gc1, 0, 0, 0, 0);
    printf("gpuinfo: COMP compute_write ok=%d fence=%08x active=%08x "
           "rptr=%08x wptr=%08x deq=%08x ib=%08x rptr_mem=%08x "
           "cpstat=%08x\n",
            fence_ok,
            (unsigned)*comp_fence,
            (unsigned)c2_active, (unsigned)c2_rptr, (unsigned)c2_wptr,
            (unsigned)c2_deq, (unsigned)c2_ib,
            (unsigned)*comp_rptr,
            (unsigned)bsp_amdgpu_rreg(gc0 + 0x0f40u));
    if(!fence_ok)
        return;

    uint32_t me_cntl = bsp_amdgpu_rreg(gc1 + 0x0803u);
    me_cntl &= ~((1u << 26) | (1u << 28));
    bsp_amdgpu_wreg(gc1 + 0x0803u, me_cntl);
    __sync_synchronize();

    volatile uint32_t *shader = (volatile uint32_t *)(base + COMP_SHADER_OFF);
    uint32_t code_words = sizeof(gfx1151_fill_u32_code) / sizeof(uint32_t);
    for(uint32_t i = 0; i < code_words; i++)
        shader[i] = gfx1151_fill_u32_code[i];
    for(uint32_t i = code_words; i < 64; i++)
        shader[i] = 0xBF9F0000u; /* s_code_end padding */
    __sync_synchronize();
    gc_grbm_select(gc1, 0, 0, 0, 0);
    bsp_amdgpu_wreg(gc1 + 0x09e4u, 0x0000C00Cu); /* SH_MEM_CONFIG VMID0 */
    gc_grbm_select(gc1, 0, 0, 0, 0);
    __sync_synchronize();

    static const uint32_t sizes[3] = { 4096u, 65536u, 262144u };
    uint64_t shader_mc = comp_mc(COMP_SHADER_OFF);
    uint64_t karg_mc = comp_mc(COMP_KARG_OFF);
    uint64_t out_mc = comp_mc(COMP_OUT_OFF);
    volatile uint32_t *karg = (volatile uint32_t *)(base + COMP_KARG_OFF);
    volatile uint32_t *out = (volatile uint32_t *)(base + COMP_OUT_OFF);
    uint32_t qpos = 5;
    int all_ok = 1;
    for(uint32_t t = 0; t < 3; t++) {
        uint32_t bytes = sizes[t];
        uint32_t words = bytes / 4u;
        uint32_t seed = 0x5eed0000u + t;
        for(uint32_t i = 0; i < words; i++)
            out[i] = 0xdeadbeefu;
        karg[0] = (uint32_t)out_mc;
        karg[1] = (uint32_t)(out_mc >> 32);
        karg[2] = words;
        karg[3] = seed;
        __sync_synchronize();
        *comp_fence = 0;
        __sync_synchronize();
        qpos = comp_emit_cache_flush(comp_ring, qpos);
        qpos = comp_emit_shader_state(comp_ring, qpos, gc0, shader_mc, karg_mc,
                GFX1151_FILL_U32_PGM_RSRC1, GFX1151_FILL_U32_PGM_RSRC2,
                GFX1151_FILL_U32_PGM_RSRC3);
        uint32_t groups = (words + 63u) / 64u;
        qpos = comp_emit_dispatch(comp_ring, qpos, groups);
        uint32_t fv = 0x55AA0000u + t;
        qpos = comp_emit_cache_flush(comp_ring, qpos);
        qpos = comp_emit_release_fence(comp_ring, qpos, comp_fence_mc, fv);
        __sync_synchronize();
        cp_wptr_write(gc0, gc1, 1, 0, 0, 0, qpos);
        int done = 0;
        for(int i = 0; i < 5000; i++) {
            if(*comp_fence == fv) {
                done = 1;
                break;
            }
            usleep(1000);
        }
        int match = done;
        if(match) {
            for(uint32_t i = 0; i < words; i++) {
                uint32_t want = seed ^ (i * 2654435761u);
                if(out[i] != want) {
                    match = 0;
                    printf("gpuinfo: COMP dispatch mismatch size=%u word=%u "
                           "got=%08x want=%08x\n",
                            (unsigned)bytes, (unsigned)i,
                            (unsigned)out[i], (unsigned)want);
                    break;
                }
            }
        }
        printf("gpuinfo: COMP dispatch size=%u groups=%u done=%d match=%d "
               "fence=%08x rptr_mem=%08x wptr=%u\n",
                (unsigned)bytes, (unsigned)groups, done, match,
                (unsigned)*comp_fence,
                (unsigned)*comp_rptr,
                (unsigned)qpos);
        all_ok &= done && match;
        if(!done)
            break;
    }
    printf("gpuinfo: COMP dispatch multi all_ok=%d\n", all_ok);

    /* Zero-copy GART test: shm buffers mapped into the GPU GART window. */
    enum { GART_N = 1024 };
    int sid[3] = {0, 0, 0};
    void *sva[3] = {NULL, NULL, NULL};
    uint64_t sphy[3] = {0, 0, 0};
    uint64_t sgva[3] = {0, 0, 0};
    uint32_t *sp[3] = {NULL, NULL, NULL};
    int gart_ok = 1;
    for(int k = 0; k < 3; k++) {
        if(shm_alloc_phys(4096, &sid[k], &sva[k], &sphy[k]) != 0) {
            printf("gpuinfo: COMP gart shm alloc %d failed\n", k);
            gart_ok = 0;
            break;
        }
        sp[k] = (uint32_t *)sva[k];
        sgva[k] = gart_map_phys(gc0, sphy[k], 4096);
        if(sgva[k] == 0) {
            printf("gpuinfo: COMP gart map %d failed phy=%llx\n", k,
                    (unsigned long long)sphy[k]);
            gart_ok = 0;
            break;
        }
    }
    if(gart_ok) {
        for(uint32_t i = 0; i < GART_N; i++) {
            sp[0][i] = i * 3u + 1u;
            sp[1][i] = i * 5u + 7u;
            sp[2][i] = 0;
        }
        __sync_synchronize();
        shader = (volatile uint32_t *)(base + COMP_SHADER_OFF);
        uint32_t add_words = sizeof(gfx1151_add3_code) /
                sizeof(uint32_t);
        for(uint32_t i = 0; i < add_words; i++)
            shader[i] = gfx1151_add3_code[i];
        for(uint32_t i = add_words; i < 64; i++)
            shader[i] = 0xBF9F0000u;
        karg = (volatile uint32_t *)(base + COMP_KARG_OFF);
        for(uint32_t i = 0; i < 8; i++)
            karg[i] = 0;
        karg[0] = (uint32_t)sgva[0];
        karg[1] = (uint32_t)(sgva[0] >> 32);
        karg[2] = (uint32_t)sgva[1];
        karg[3] = (uint32_t)(sgva[1] >> 32);
        karg[4] = (uint32_t)sgva[2];
        karg[5] = (uint32_t)(sgva[2] >> 32);
        karg[6] = GART_N;
        *comp_fence = 0;
        __sync_synchronize();
        qpos = comp_emit_cache_flush(comp_ring, qpos);
        qpos = comp_emit_shader_state(comp_ring, qpos, gc0, shader_mc,
                karg_mc, GFX1151_ADD3_PGM_RSRC1, GFX1151_ADD3_PGM_RSRC2,
                GFX1151_ADD3_PGM_RSRC3);
        qpos = comp_emit_dispatch(comp_ring, qpos, GART_N / 64u);
        qpos = comp_emit_cache_flush(comp_ring, qpos);
        qpos = comp_emit_release_fence(comp_ring, qpos, comp_fence_mc,
                0x55AA9999u);
        __sync_synchronize();
        cp_wptr_write(gc0, gc1, 1, 0, 0, 0, qpos);
        int gdone = 0;
        for(int i = 0; i < 5000; i++) {
            if(*comp_fence == 0x55AA9999u) {
                gdone = 1;
                break;
            }
            usleep(1000);
        }
        int gmatch = gdone;
        if(gmatch) {
            for(uint32_t i = 0; i < GART_N; i++) {
                uint32_t want = (i * 3u + 1u) + (i * 5u + 7u);
                if(sp[2][i] != want) {
                    gmatch = 0;
                    printf("gpuinfo: COMP gart mismatch word=%u "
                           "got=%08x want=%08x\n",
                            (unsigned)i, (unsigned)sp[2][i],
                            (unsigned)want);
                    break;
                }
            }
        }
        printf("gpuinfo: COMP gart shm phy=%llx/%llx/%llx "
               "gva=%llx/%llx/%llx done=%d match=%d fence=%08x\n",
                (unsigned long long)sphy[0],
                (unsigned long long)sphy[1],
                (unsigned long long)sphy[2],
                (unsigned long long)sgva[0],
                (unsigned long long)sgva[1],
                (unsigned long long)sgva[2],
                gdone, gmatch, (unsigned)*comp_fence);
    }
    for(int k = 0; k < 3; k++) {
        if(sva[k] != NULL)
            shmdt(sva[k]);
        if(sid[k] > 0)
            shmctl(sid[k], IPC_RMID, NULL);
    }
}

static int psp_read_mmhub(const void *data, uint32_t size, uint64_t *fb_base,
        uint64_t *fb_top, uint64_t *fb_offset) {
    bsp_amdgpu_ip_t mmhub;
    if(bsp_amdgpu_discovery_ip(data, size, 0, 34, 0, &mmhub) != 0 ||
            mmhub.base_count < 2)
        return -1;
    uint32_t b = bsp_amdgpu_ip_reg_base(&mmhub, 1);
    *fb_base = (uint64_t)(bsp_amdgpu_rreg(b + 0x9ecu) & 0x00ffffffu) << 24;
    *fb_top = (uint64_t)(bsp_amdgpu_rreg(b + 0x9edu) & 0x00ffffffu) << 24;
    *fb_offset = (uint64_t)(bsp_amdgpu_rreg(b + 0x9d7u) & 0x00ffffffu) << 24;
    printf("gpuinfo: MMHUB fb_base=%llx fb_top=%llx fb_offset=%llx\n",
            (unsigned long long)*fb_base, (unsigned long long)*fb_top,
            (unsigned long long)*fb_offset);
    return 0;
}

static int psp_load_toc_cmd(const void *data, uint32_t data_size, int do_tmr,
        const char *path) {
    (void)data_size;
    volatile uint8_t *fw = _psp_vram + PSP_FWPRI_OFF;
    uint32_t fw_size = 0;
    if(psp_read_file(path, fw, 1024 * 1024, &fw_size) != 0) {
        printf("gpuinfo: cannot read %s\n", path);
        return -1;
    }
    __sync_synchronize();
    uint32_t total = psp_get32(fw, 0);
    uint32_t payload_off = psp_get32(fw, 24);
    uint32_t payload_size = psp_get32(fw, 20);
    if(total > 1024 * 1024 || payload_off > total ||
            payload_size > total - payload_off) {
        printf("gpuinfo: bad toc header total=%u off=%u size=%u\n",
                (unsigned)total, (unsigned)payload_off,
                (unsigned)payload_size);
        return -1;
    }
    for(uint32_t i = 0; i < payload_size; i++)
        fw[i] = fw[payload_off + i];
    __sync_synchronize();
    volatile uint8_t *cmd = _psp_vram + PSP_CMD_OFF;
    volatile uint8_t *fence = _psp_vram + PSP_FENCE_OFF;
    for(uint32_t i = 0; i < 1024; i++)
        cmd[i] = 0;
    for(uint32_t i = 0; i < 16; i++)
        fence[i] = 0;
    uint64_t mc = PSP_GPU_BASE + PSP_VRAM_OFF + PSP_FWPRI_OFF;
    psp_put32(cmd, 0, 1024);
    psp_put32(cmd, 4, 1);
    psp_put32(cmd, 8, 0x20u);
    psp_put32(cmd, 28, (uint32_t)mc);
    psp_put32(cmd, 32, (uint32_t)(mc >> 32));
    psp_put32(cmd, 36, payload_size);
    __sync_synchronize();
    if(psp_ring_submit(1) != 0) {
        printf("gpuinfo: PSP toc submit failed\n");
        return -1;
    }
    int ret = psp_wait_fence(1, 5000);
    printf("gpuinfo: PSP toc payload=%u mc=%llx fence=%d wait=%d "
           "resp_status=%08x fw_addr=%08x/%08x tmr_size=%08x wptr=%08x\n",
            (unsigned)payload_size, (unsigned long long)mc,
            (unsigned)psp_get32(fence, 0), ret,
            (unsigned)psp_get32(cmd, 864),
            (unsigned)psp_get32(cmd, 872), (unsigned)psp_get32(cmd, 876),
            (unsigned)psp_get32(cmd, 880), (unsigned)psp_reg(0x83u));
    if(ret != 0 || psp_get32(cmd, 864) != 0)
        return -1;
    uint32_t tmr_size = psp_get32(cmd, 880);
    if(tmr_size == 0 || tmr_size > 0x0e000000u)
        return -1;
    uint64_t fb_base = 0, fb_top = 0, fb_offset = 0;
    if(psp_read_mmhub(data, data_size, &fb_base, &fb_top, &fb_offset) != 0)
        return -1;
    uint64_t tmr_mc = 0x8010000000ULL;
    uint64_t tmr_pa = 0;
    if(tmr_mc >= fb_base)
        tmr_pa = tmr_mc - fb_base + fb_offset;
    printf("gpuinfo: PSP tmr_plan mc=%llx pa=%llx size=%08x "
           "vram_start=%llx vram_base_offset=%llx\n",
            (unsigned long long)tmr_mc, (unsigned long long)tmr_pa,
            (unsigned)tmr_size, (unsigned long long)fb_base,
            (unsigned long long)fb_offset);
    if(!do_tmr)
        return 0;
    if(tmr_pa == 0 || (tmr_pa & 4095u) != 0 || tmr_pa >= 0x6000000000ULL) {
        printf("gpuinfo: refusing SETUP_TMR with suspicious pa=%llx\n",
                (unsigned long long)tmr_pa);
        return -1;
    }
    for(uint32_t i = 0; i < 1024; i++)
        cmd[i] = 0;
    for(uint32_t i = 0; i < 16; i++)
        fence[i] = 0;
    psp_put32(cmd, 0, 1024);
    psp_put32(cmd, 4, 1);
    psp_put32(cmd, 8, 0x05u); /* GFX_CMD_ID_SETUP_TMR */
    psp_put32(cmd, 28, (uint32_t)tmr_mc);
    psp_put32(cmd, 32, (uint32_t)(tmr_mc >> 32));
    psp_put32(cmd, 36, tmr_size);
    psp_put32(cmd, 40, 2); /* virt_phy_addr = 1 */
    psp_put32(cmd, 44, (uint32_t)tmr_pa);
    psp_put32(cmd, 48, (uint32_t)(tmr_pa >> 32));
    __sync_synchronize();
    if(psp_ring_submit(1) != 0)
        return -1;
    ret = psp_wait_fence(1, 5000);
    printf("gpuinfo: PSP setup_tmr mc=%llx pa=%llx size=%08x fence=%d "
           "wait=%d resp_status=%08x wptr=%08x\n",
            (unsigned long long)tmr_mc, (unsigned long long)tmr_pa,
            (unsigned)tmr_size, (unsigned)psp_get32(fence, 0), ret,
            (unsigned)psp_get32(cmd, 864), (unsigned)psp_reg(0x83u));
    return ret;
}

static void psp_ringtest(const void *data, uint32_t size, int do_toc,
        int do_tmr, int do_fw_load, int do_sdma_test, int do_compute_test,
        const char *toc_path) {
    if(psp_map(data, size) != 0)
        return;
    printf("gpuinfo: MP0 base=%08x c2pmsg64=%08x 67=%08x 69=%08x 70=%08x "
           "71=%08x 81=%08x\n", (unsigned)_psp_mp0,
            (unsigned)psp_reg(0x80u), (unsigned)psp_reg(0x83u),
            (unsigned)psp_reg(0x85u), (unsigned)psp_reg(0x86u),
            (unsigned)psp_reg(0x87u), (unsigned)psp_reg(0x91u));
    if(do_compute_test) {
        bsp_amdgpu_ip_t gc;
        uint32_t gc1 = 0;
        if(bsp_amdgpu_discovery_ip(data, size, 0, 11, 0, &gc) != 0 ||
                gc.base_count < 2) {
            printf("gpuinfo: COMP GC base missing\n");
            return;
        }
        gc1 = bsp_amdgpu_ip_reg_base(&gc, 1);
        if(!(bsp_amdgpu_rreg(gc1 + 0x4e7eu) & 0x80000000u)) {
            printf("gpuinfo: COMP cold bring-up needed\n");
            if(psp_ring_create() != 0 ||
                    psp_load_toc_cmd(data, size, 1, toc_path) != 0) {
                printf("gpuinfo: COMP PSP bring-up failed\n");
                return;
            }
            psp_load_firmware(data, size);
        }
        if(gfx_wake(data, size) != 0) {
            printf("gpuinfo: COMP GFX wake failed\n");
            return;
        }
        int booted = 0;
        for(int i = 0; i < 5000; i++) {
            if(bsp_amdgpu_rreg(gc1 + 0x4e7eu) & 0x80000000u) {
                booted = 1;
                break;
            }
            usleep(1000);
        }
        if(!booted) {
            printf("gpuinfo: COMP RLC bootload incomplete=%08x\n",
                    (unsigned)bsp_amdgpu_rreg(gc1 + 0x4e7eu));
            return;
        }
        compute_test(data, size);
        return;
    }
    if(do_sdma_test) {
        sdma_copy_test(data, size);
        return;
    }
    if(do_fw_load) {
        psp_load_firmware(data, size);
        return;
    }
    if(do_toc) {
        psp_load_toc_cmd(data, size, do_tmr, toc_path);
        return;
    }
    if(psp_ring_create() != 0)
        return;
    volatile uint8_t *cmd = _psp_vram + PSP_CMD_OFF;
    volatile uint8_t *fence = _psp_vram + PSP_FENCE_OFF;
    for(uint32_t i = 0; i < 1024; i++)
        cmd[i] = 0;
    for(uint32_t i = 0; i < PSP_RING_SIZE; i++)
        fence[i] = 0;
    psp_put32(cmd, 0, 1024);
    psp_put32(cmd, 4, 1);
    psp_put32(cmd, 8, 0x22u);
    psp_put32(cmd, 28 + 4, 2); /* BOOTCFG_CMD_GET */
    __sync_synchronize();
    if(psp_ring_submit(1) != 0) {
        printf("gpuinfo: PSP frame submit failed\n");
        return;
    }
    int ret = psp_wait_fence(1, 5000);
    printf("gpuinfo: PSP bootcfg fence=%08x wait=%d wptr=%08x "
           "resp_status=%08x bootcfg=%08x c2pmsg64=%08x 67=%08x\n",
            (unsigned)psp_get32(fence, 0), ret, (unsigned)psp_reg(0x83u),
            (unsigned)psp_get32(cmd, 864), (unsigned)psp_get32(cmd, 928),
            (unsigned)psp_reg(0x80u), (unsigned)psp_reg(0x83u));
}


static void dmub_dump_regs(uint32_t db, const char *tag) {
    uint32_t cntl = bsp_amdgpu_rreg(db + 0x01f6u);
    uint32_t cntl2 = bsp_amdgpu_rreg(db + 0x0200u);
    uint32_t pipe = bsp_amdgpu_rreg(db + 0x00cau);
    uint32_t s0 = bsp_amdgpu_rreg(db + 0x01e3u);
    uint32_t s1 = bsp_amdgpu_rreg(db + 0x01e4u);
    uint32_t s7 = bsp_amdgpu_rreg(db + 0x01eau);
    uint32_t s14 = bsp_amdgpu_rreg(db + 0x01f1u);
    uint32_t s15 = bsp_amdgpu_rreg(db + 0x01f2u);
    uint32_t s17 = bsp_amdgpu_rreg(db + 0x01f4u);
    uint32_t gi1 = bsp_amdgpu_rreg(db + 0x01f8u);
    uint32_t go = bsp_amdgpu_rreg(db + 0x01f9u);
    uint32_t inb1b = bsp_amdgpu_rreg(db + 0x01d4u);
    uint32_t inb1s = bsp_amdgpu_rreg(db + 0x01d5u);
    uint32_t inb1w = bsp_amdgpu_rreg(db + 0x01d6u);
    uint32_t inb1r = bsp_amdgpu_rreg(db + 0x01d7u);
    uint32_t outb1b = bsp_amdgpu_rreg(db + 0x01dcu);
    uint32_t outb1s = bsp_amdgpu_rreg(db + 0x01ddu);
    uint32_t outb1w = bsp_amdgpu_rreg(db + 0x01deu);
    uint32_t outb1r = bsp_amdgpu_rreg(db + 0x01dfu);
    uint32_t cw0o = bsp_amdgpu_rreg(db + 0x01b5u);
    uint32_t cw0oh = bsp_amdgpu_rreg(db + 0x01b6u);
    uint32_t cw0b = bsp_amdgpu_rreg(db + 0x01a5u);
    uint32_t cw0t = bsp_amdgpu_rreg(db + 0x01adu);
    printf("gpuinfo: DMCUB %s cntl=%08x cntl2=%08x pipe=%08x "
           "s0=%08x s1=%08x s7=%08x s14=%08x s15=%08x s17=%08x "
           "gi1=%08x go=%08x\n",
            tag, (unsigned)cntl, (unsigned)cntl2, (unsigned)pipe,
            (unsigned)s0, (unsigned)s1, (unsigned)s7, (unsigned)s14,
            (unsigned)s15, (unsigned)s17, (unsigned)gi1, (unsigned)go);
    printf("gpuinfo: DMCUB %s in1 base=%08x size=%u wptr=%u rptr=%u "
           "out1 base=%08x size=%u wptr=%u rptr=%u "
           "cw0 off=%08x/%08x base=%08x top=%08x\n",
            tag, (unsigned)inb1b, (unsigned)inb1s, (unsigned)inb1w,
            (unsigned)inb1r, (unsigned)outb1b, (unsigned)outb1s,
            (unsigned)outb1w, (unsigned)outb1r, (unsigned)cw0o,
            (unsigned)cw0oh, (unsigned)cw0b, (unsigned)cw0t);
}

static int psp_map_vram_only(const void *data, uint32_t size) {
    bsp_amdgpu_ip_t mp0;
    if(bsp_amdgpu_discovery_ip(data, size, 0, 255, 0, &mp0) != 0 ||
            mp0.base_count == 0)
        return -1;
    _psp_mp0 = bsp_amdgpu_ip_reg_base(&mp0, 0);
    uint64_t phy = bsp_amdgpu_fb_aperture_base() + PSP_VRAM_OFF;
    if(syscall3(SYS_MEM_MAP_NOCACHE, PSP_VRAM_BASE,
            (ewokos_addr_t)phy, PSP_VRAM_SIZE) != PSP_VRAM_BASE)
        return -1;
    _psp_vram = (volatile uint8_t *)(uintptr_t)PSP_VRAM_BASE;
    return 0;
}

#define DMUB_VRAM_OFF 0x00800000ULL
#define DMUB_WINDOW_NUM 12u

static uint32_t dmub_align_up(uint32_t v, uint32_t a) {
    return (v + a - 1u) / a * a;
}

static void dmub_dcn35_reset(uint32_t db) {
    uint32_t cntl2 = bsp_amdgpu_rreg(db + 0x0200u);
    uint32_t cntl = bsp_amdgpu_rreg(db + 0x01f6u);
    uint32_t in_reset = cntl2 & 1u;
    uint32_t enabled = cntl & (1u << 16);
    if(!in_reset && enabled) {
        const uint32_t cmd = (1u << 28) | (2u << 16);
        bsp_amdgpu_wreg(db + 0x01f8u, cmd);
        __sync_synchronize();
        for(uint32_t i = 0; i < 100000u; i++) {
            if(bsp_amdgpu_rreg(db + 0x01f8u) == (2u << 16))
                break;
            usleep(1);
        }
        for(uint32_t i = 0; i < 100000u; i++) {
            if(bsp_amdgpu_rreg(db + 0x01eau) == 0xDEADDEADu)
                break;
            usleep(1);
        }
        for(uint32_t i = 0; i < 100000u; i++) {
            if(bsp_amdgpu_rreg(db + 0x01f6u) & (1u << 20))
                break;
            usleep(1);
        }
    }
    if(enabled) {
        bsp_amdgpu_wreg(db + 0x0200u, cntl2 | 1u);
        usleep(1);
        bsp_amdgpu_wreg(db + 0x01f6u, cntl & ~(1u << 16));
    }
    bsp_amdgpu_wreg(db + 0x01d7u, 0);
    bsp_amdgpu_wreg(db + 0x01d6u, 0);
    bsp_amdgpu_wreg(db + 0x01dfu, 0);
    bsp_amdgpu_wreg(db + 0x01deu, 0);
    bsp_amdgpu_wreg(db + 0x01dbu, 0);
    bsp_amdgpu_wreg(db + 0x01dau, 0);
    bsp_amdgpu_wreg(db + 0x01e3u, 0);
    bsp_amdgpu_wreg(db + 0x01f8u, 0);
    __sync_synchronize();
}

static uint64_t dmub_translate_mc(uint32_t db, uint64_t mc) {
    (void)db;
    return mc;
}

static void dmub_set_window(uint32_t db, uint32_t off_reg_lo,
        uint32_t off_reg_hi, uint32_t base_reg, uint32_t top_reg,
        uint32_t dmub_base, uint32_t dmub_top, uint64_t off) {
    bsp_amdgpu_wreg(db + off_reg_lo, (uint32_t)off);
    bsp_amdgpu_wreg(db + off_reg_hi, (uint32_t)(off >> 32));
    bsp_amdgpu_wreg(db + base_reg, dmub_base);
    bsp_amdgpu_wreg(db + top_reg, 0x80000000u | (dmub_top & 0x1fffffffu));
}

static void dmub_dump_diag(uint32_t db, const char *tag) {
    char line[256];
    int n = snprintf(line, sizeof(line), "gpuinfo: DMCUB %s scratch2..13=", tag);
    for(uint32_t i = 2; i <= 13 && n < (int)sizeof(line) - 12; i++)
        n += snprintf(line + n, sizeof(line) - (size_t)n, "%08x%c",
                (unsigned)bsp_amdgpu_rreg(db + 0x01e3u + i),
                i == 13 ? ' ' : ',');
    n += snprintf(line + n, sizeof(line) - (size_t)n, "s16=%08x\n",
            (unsigned)bsp_amdgpu_rreg(db + 0x01f3u));
    printf("%s", line);
    printf("gpuinfo: DMCUB %s fault_inst=%08x fault_data=%08x fault_undef=%08x "
           "sec_cntl=%08x intr_st=%08x intr_type=%08x intr_en=%08x "
           "timer=%08x mmhubrst=%08x clk=%08x\n",
            tag,
            (unsigned)bsp_amdgpu_rreg(db + 0x01ccu),
            (unsigned)bsp_amdgpu_rreg(db + 0x01cdu),
            (unsigned)bsp_amdgpu_rreg(db + 0x01fau),
            (unsigned)bsp_amdgpu_rreg(db + 0x01ceu),
            (unsigned)bsp_amdgpu_rreg(db + 0x01c7u),
            (unsigned)bsp_amdgpu_rreg(db + 0x01c8u),
            (unsigned)bsp_amdgpu_rreg(db + 0x01c5u),
            (unsigned)bsp_amdgpu_rreg(db + 0x01fdu),
            (unsigned)bsp_amdgpu_rreg(db + 0x0341u),
            (unsigned)bsp_amdgpu_rreg(db + 0x00cbu));
    printf("gpuinfo: DMCUB %s win cw0=%08x/%08x/%08x cw1=%08x/%08x/%08x "
           "cw3=%08x/%08x/%08x cw4=%08x/%08x/%08x cw5=%08x/%08x/%08x "
           "cw6=%08x/%08x/%08x r5=%08x/%08x r6=%08x/%08x\n",
            tag,
            (unsigned)bsp_amdgpu_rreg(db + 0x01a5u),
            (unsigned)bsp_amdgpu_rreg(db + 0x01adu),
            (unsigned)bsp_amdgpu_rreg(db + 0x01b5u),
            (unsigned)bsp_amdgpu_rreg(db + 0x01a6u),
            (unsigned)bsp_amdgpu_rreg(db + 0x01aeu),
            (unsigned)bsp_amdgpu_rreg(db + 0x01b7u),
            (unsigned)bsp_amdgpu_rreg(db + 0x01a8u),
            (unsigned)bsp_amdgpu_rreg(db + 0x01b0u),
            (unsigned)bsp_amdgpu_rreg(db + 0x01bbu),
            (unsigned)bsp_amdgpu_rreg(db + 0x01a9u),
            (unsigned)bsp_amdgpu_rreg(db + 0x01b1u),
            (unsigned)bsp_amdgpu_rreg(db + 0x01bdu),
            (unsigned)bsp_amdgpu_rreg(db + 0x01aau),
            (unsigned)bsp_amdgpu_rreg(db + 0x01b2u),
            (unsigned)bsp_amdgpu_rreg(db + 0x01bfu),
            (unsigned)bsp_amdgpu_rreg(db + 0x01abu),
            (unsigned)bsp_amdgpu_rreg(db + 0x01b3u),
            (unsigned)bsp_amdgpu_rreg(db + 0x01c1u),
            (unsigned)bsp_amdgpu_rreg(db + 0x0198u),
            (unsigned)bsp_amdgpu_rreg(db + 0x01a2u),
            (unsigned)bsp_amdgpu_rreg(db + 0x019au),
            (unsigned)bsp_amdgpu_rreg(db + 0x01a3u));
}

static int dmub_mbx_cmd(uint32_t db, volatile uint8_t *mb, uint32_t *wptr,
        const uint32_t cmd[16], uint32_t out[16], int want_reply,
        int timeout_ms) {
    uint32_t w = *wptr;
    if(w >= 8192u)
        w = 0;
    volatile uint32_t *slot = (volatile uint32_t *)(uintptr_t)(mb + w);
    for(uint32_t i = 0; i < 16u; i++)
        slot[i] = cmd[i];
    __sync_synchronize();
    for(uint32_t i = 0; i < 16u; i++)
        (void)slot[i];
    w += 64u;
    if(w >= 8192u)
        w = 0;
    bsp_amdgpu_wreg(db + 0x01d6u, w);
    __sync_synchronize();
    *wptr = w;
    uint32_t got = 0;
    int ok = 0;
    for(int i = 0; i < timeout_ms; i++) {
        got = bsp_amdgpu_rreg(db + 0x01d7u);
        if(got == w) {
            ok = 1;
            break;
        }
        usleep(1000);
    }
    if(!ok) {
        printf("gpuinfo: DMUB mbx timeout wptr=%u rptr=%u\n",
                (unsigned)w, (unsigned)got);
        return -1;
    }
    if(want_reply && out) {
        uint32_t off = w == 0 ? 8192u - 64u : w - 64u;
        volatile uint32_t *rsp = (volatile uint32_t *)(uintptr_t)(mb + off);
        for(uint32_t i = 0; i < 16u; i++)
            out[i] = rsp[i];
    }
    return 0;
}

static int dmub_dcn35_init(uint32_t db, uint32_t inst_size, uint32_t bss_size,
        uint32_t trace_size, uint32_t fw_state_size, uint32_t shared_size) {
    uint32_t sizes[DMUB_WINDOW_NUM] = {
        inst_size, 0xA0000u, bss_size, 17408u, 16384u, trace_size,
        fw_state_size, 1024u, 4096u, shared_size, 65536u, 4096u
    };
    uint32_t base[DMUB_WINDOW_NUM], top[DMUB_WINDOW_NUM];
    uint32_t cur = 0;
    for(uint32_t i = 0; i < DMUB_WINDOW_NUM; i++) {
        base[i] = dmub_align_up(cur, 256);
        top[i] = base[i] + dmub_align_up(sizes[i], 64);
        cur = top[i];
    }
    if(cur > PSP_VRAM_SIZE - (uint32_t)DMUB_VRAM_OFF) {
        printf("gpuinfo: DMUB memory overflow size=%u\n", (unsigned)cur);
        return -1;
    }
    volatile uint8_t *mem = _psp_vram + DMUB_VRAM_OFF;
    for(uint32_t i = 0; i < cur; i++)
        mem[i] = 0;
    __sync_synchronize();
    {
        const char *vpath = "/usr/lib/firmware/amdgpu/vbios.bin";
        FILE *vf = fopen(vpath, "rb");
        uint32_t vgot = 0;
        if(vf) {
            vgot = (uint32_t)fread((void *)(uintptr_t)(mem + base[3]), 1,
                    sizes[3], vf);
            fclose(vf);
        }
        printf("gpuinfo: DMUB vbios copy=%u/%u\n",
                (unsigned)vgot, (unsigned)sizes[3]);
        if(vgot != sizes[3])
            return -1;
    }
    __sync_synchronize();

    dmub_dcn35_reset(db);

    uint64_t off3 = dmub_translate_mc(db, PSP_GPU_BASE + PSP_VRAM_OFF +
            DMUB_VRAM_OFF + base[3]);
    uint64_t off4 = dmub_translate_mc(db, PSP_GPU_BASE + PSP_VRAM_OFF +
            DMUB_VRAM_OFF + base[4]);
    uint64_t off5 = dmub_translate_mc(db, PSP_GPU_BASE + PSP_VRAM_OFF +
            DMUB_VRAM_OFF + base[5]);
    uint64_t off6 = dmub_translate_mc(db, PSP_GPU_BASE + PSP_VRAM_OFF +
            DMUB_VRAM_OFF + base[6]);
    uint64_t off9 = dmub_translate_mc(db, PSP_GPU_BASE + PSP_VRAM_OFF +
            DMUB_VRAM_OFF + base[9]);

    dmub_set_window(db, 0x01bbu, 0x01bcu, 0x01a8u, 0x01b0u,
            0x63000000u, 0x63000000u + top[3] - base[3], off3);
    dmub_set_window(db, 0x01bdu, 0x01beu, 0x01a9u, 0x01b1u,
            0x64000000u, 0x64000000u + top[4] - base[4], off4);
    dmub_set_window(db, 0x01bfu, 0x01c0u, 0x01aau, 0x01b2u,
            0x65000000u, 0x65000000u + top[5] - base[5], off5);
    bsp_amdgpu_wreg(db + 0x0198u, (uint32_t)off5);
    bsp_amdgpu_wreg(db + 0x0199u, (uint32_t)(off5 >> 32));
    bsp_amdgpu_wreg(db + 0x01a2u, 0x80000000u |
            (((top[5] - base[5]) - 1u) & 0x1fffffffu));
    dmub_set_window(db, 0x01c1u, 0x01c2u, 0x01abu, 0x01b3u,
            0x66000000u, 0x66000000u + top[6] - base[6], off6);
    bsp_amdgpu_wreg(db + 0x019au, (uint32_t)off9);
    bsp_amdgpu_wreg(db + 0x019bu, (uint32_t)(off9 >> 32));
    bsp_amdgpu_wreg(db + 0x01a3u, 0x80000000u |
            (((top[9] - base[9]) - 1u) & 0x1fffffffu));

    bsp_amdgpu_wreg(db + 0x01d4u, 0x64000000u);
    bsp_amdgpu_wreg(db + 0x01d5u, 8192u);
    bsp_amdgpu_wreg(db + 0x01dcu, 0x64002000u);
    bsp_amdgpu_wreg(db + 0x01ddu, 8192u);
    bsp_amdgpu_wreg(db + 0x01d8u, 0xA0000010u);
    bsp_amdgpu_wreg(db + 0x01d9u, top[5] - base[5] - 16u);

    /* DCN35 boot options match Linux: preserve bootcrc/DPIA/ONO bits from
     * pre-OS, enable sequential ONO, lower HBR3 PHY SSC and disable DPIA
     * BW allocation. */
    uint32_t boot = bsp_amdgpu_rreg(db + 0x01f1u);
    boot = (boot & 0x70000080u) | ((boot & 0x80u) << 2) |
            (boot & 0x00800000u) | (1u << 25) | (1u << 27);
    bsp_amdgpu_wreg(db + 0x01f1u, boot);

    uint32_t psp_ver = _psp_mp0 ? bsp_amdgpu_rreg(_psp_mp0 + 0x007au) : 0;
    uint32_t clk = bsp_amdgpu_rreg(db + 0x00cbu);
    clk |= (1u << 29) | (1u << 30) | (1u << 31);
    bsp_amdgpu_wreg(db + 0x00cbu, clk);
    (void)psp_ver;
    bsp_amdgpu_wreg(db + 0x01f2u, 0);
    printf("gpuinfo: DMUB psp_version=%08x scratch14=%08x\n",
            (unsigned)psp_ver, (unsigned)boot);
    uint32_t cntl = bsp_amdgpu_rreg(db + 0x01f6u);
    cntl |= (1u << 16) | (1u << 19);
    bsp_amdgpu_wreg(db + 0x01f6u, cntl);
    uint32_t rst = bsp_amdgpu_rreg(db + 0x0341u);
    rst &= ~(1u << 8);
    bsp_amdgpu_wreg(db + 0x0341u, rst);
    uint32_t cntl2 = bsp_amdgpu_rreg(db + 0x0200u);
    cntl2 &= ~1u;
    bsp_amdgpu_wreg(db + 0x0200u, cntl2);
    __sync_synchronize();

    int booted = 0;
    for(int i = 0; i < 1000; i++) {
        uint32_t s0 = bsp_amdgpu_rreg(db + 0x01e3u);
        uint32_t c = bsp_amdgpu_rreg(db + 0x01f6u);
        if((s0 & 3u) == 3u && (c & (1u << 16))) {
            booted = 1;
            break;
        }
        usleep(1000);
    }
    uint32_t s0 = bsp_amdgpu_rreg(db + 0x01e3u);
    uint32_t s1 = bsp_amdgpu_rreg(db + 0x01e4u);
    uint32_t s7 = bsp_amdgpu_rreg(db + 0x01eau);
    uint32_t gpint = bsp_amdgpu_rreg(db + 0x01f8u);
    uint32_t cnt = bsp_amdgpu_rreg(db + 0x01f6u);
    uint32_t c2 = bsp_amdgpu_rreg(db + 0x0200u);
    printf("gpuinfo: DMUB init booted=%d s0=%08x s1=%08x s7=%08x "
           "cntl=%08x cntl2=%08x gpint=%08x layout=%u\n",
            booted, (unsigned)s0, (unsigned)s1, (unsigned)s7,
            (unsigned)cnt, (unsigned)c2, (unsigned)gpint, (unsigned)cur);
    printf("gpuinfo: DMUB windows off3=%llx off4=%llx off5=%llx off6=%llx "
           "off9=%llx size=[%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u]\n",
            (unsigned long long)off3, (unsigned long long)off4,
            (unsigned long long)off5, (unsigned long long)off6,
            (unsigned long long)off9,
            (unsigned)(top[0]-base[0]), (unsigned)(top[1]-base[1]),
            (unsigned)(top[2]-base[2]), (unsigned)(top[3]-base[3]),
            (unsigned)(top[4]-base[4]), (unsigned)(top[5]-base[5]),
            (unsigned)(top[6]-base[6]), (unsigned)(top[7]-base[7]),
            (unsigned)(top[8]-base[8]), (unsigned)(top[9]-base[9]),
            (unsigned)(top[10]-base[10]), (unsigned)(top[11]-base[11]));
    if(booted) {
        /* GET_FW_VERSION via GPINT to prove the mailbox/firmware is alive. */
        uint32_t cmd = (1u << 28) | (1u << 16);
        bsp_amdgpu_wreg(db + 0x01f8u, cmd);
        __sync_synchronize();
        int ack = 0;
        for(int i = 0; i < 100000; i++) {
            if(bsp_amdgpu_rreg(db + 0x01f8u) == (1u << 16)) {
                ack = 1;
                break;
            }
            usleep(1);
        }
        uint32_t ver = 0;
        int resp = 0;
        if(ack) {
            for(int i = 0; i < 100000; i++) {
                ver = bsp_amdgpu_rreg(db + 0x01eau);
                if(ver != 0 && ver != 0xDEADDEADu) {
                    resp = 1;
                    break;
                }
                usleep(1);
            }
        }
        printf("gpuinfo: DMUB gpint version ack=%d resp=%d s7=%08x\n",
                ack, resp, (unsigned)ver);
    }
    dmub_dump_diag(db, "after-init");
    {
        volatile uint32_t *tr = (volatile uint32_t *)(uintptr_t)
                (mem + base[5]);
        printf("gpuinfo: DMUB trace0..15=");
        for(uint32_t i = 0; i < 16; i++)
            printf("%s%08x", i ? "," : "", (unsigned)tr[i]);
        printf("\n");
    }
    if(booted) {
        volatile uint8_t *mb = mem + base[4];
        uint32_t wptr = 0;
        uint32_t cmd[16], rsp[16];
        for(uint32_t i = 0; i < 16u; i++) {
            cmd[i] = 0;
            rsp[i] = 0;
        }
        cmd[0] = 6u | (1u << 16) | (14u << 24);
        int rc = dmub_mbx_cmd(db, mb, &wptr, cmd, rsp, 1, 300);
        printf("gpuinfo: DMUB mbx caps rc=%d hdr=%08x rsp=%08x/%08x/%08x/%08x/%08x\n",
                rc, (unsigned)rsp[0], (unsigned)rsp[1], (unsigned)rsp[2],
                (unsigned)rsp[3], (unsigned)rsp[4], (unsigned)rsp[5]);
        if(rc == 0) {
            for(uint32_t t = 0; t < 2u; t++) {
                for(uint32_t inst = 0; inst < 5u; inst++) {
                    for(uint32_t i = 0; i < 16u; i++) {
                        cmd[i] = 0;
                        rsp[i] = 0;
                    }
                    cmd[0] = 82u | (12u << 24);
                    cmd[1] = inst;
                    cmd[2] = t; /* AUX_CHANNEL_LEGACY_DDC=0, DPIA=1 */
                    rc = dmub_mbx_cmd(db, mb, &wptr, cmd, rsp, 1, 300);
                    printf("gpuinfo: DMUB mbx hpd ch=%u inst=%u rc=%d hdr=%08x "
                           "inst=%u result=%u ch_type=%u status=%u\n",
                            (unsigned)t, (unsigned)inst, rc,
                            (unsigned)rsp[0], (unsigned)(rsp[1] & 0xffu),
                            (unsigned)((rsp[1] >> 8) & 0xffu),
                            (unsigned)rsp[2], (unsigned)rsp[3]);
                    if(rc != 0)
                        break;
                }
            }
        }
    }
    return booted ? 0 : -1;
}

static void probe_dmub_fw(const void *data, uint32_t size, int do_load) {
    const char *path = "/usr/lib/firmware/amdgpu/dcn_3_5_1_dmcub.bin";
    if(do_load) {
        if(psp_map_vram_only(data, size) != 0) {
            printf("gpuinfo: DMUB VRAM map failed\n");
            return;
        }
        bsp_amdgpu_ip_t gc;
        if(bsp_amdgpu_discovery_ip(data, size, 0, 11, 0, &gc) != 0 ||
                gc.base_count < 2) {
            printf("gpuinfo: DMUB GC block missing\n");
            return;
        }
        uint32_t gc1 = bsp_amdgpu_ip_reg_base(&gc, 1);
        if(!(bsp_amdgpu_rreg(gc1 + 0x4e7eu) & 0x80000000u)) {
            printf("gpuinfo: DMUB load refused: GFX not booted bootload=%08x\n",
                    (unsigned)bsp_amdgpu_rreg(gc1 + 0x4e7eu));
            return;
        }
    }
    uint8_t *buf = (uint8_t *)malloc(1024 * 1024);
    if(!buf) {
        printf("gpuinfo: DMUB alloc failed\n");
        return;
    }
    FILE *f = fopen(path, "rb");
    uint32_t got = 0;
    if(f) {
        got = (uint32_t)fread(buf, 1, 1024 * 1024, f);
        fclose(f);
    }
    if(!f || got < 0x28) {
        printf("gpuinfo: DMUB cannot read %s got=%u\n", path, (unsigned)got);
        free(buf);
        return;
    }
    uint32_t total = rd32(buf + (0));
    uint32_t hdr_size = rd32(buf + (4));
    uint32_t ucode_ver = rd32(buf + (0x10));
    uint32_t ucode_size = rd32(buf + (0x14));
    uint32_t array_off = rd32(buf + (0x18));
    uint32_t inst_bytes = rd32(buf + (0x20));
    uint32_t bss_bytes = rd32(buf + (0x24));
    printf("gpuinfo: DMUB fw file=%u total=%u hdr=%u ver=%08x ucode_size=%u "
           "array_off=%x inst=%u bss=%u\n",
            (unsigned)got, (unsigned)total, (unsigned)hdr_size,
            (unsigned)ucode_ver, (unsigned)ucode_size, (unsigned)array_off,
            (unsigned)inst_bytes, (unsigned)bss_bytes);
    uint32_t meta_found = 0;
    uint32_t meta_fw_region = 65536u;
    uint32_t meta_trace = 65536u;
    uint32_t meta_shared = 1024u;
    if(array_off <= got && inst_bytes <= got - array_off &&
            inst_bytes > 0x100) {
        uint32_t blob_off = array_off + 0x100u;
        uint32_t blob_len = inst_bytes - 0x100u;
        if(blob_len > 0x100u + 64u) {
            uint32_t limit = blob_len - 0x100u;
            for(uint32_t i = 0; i < 16u && !meta_found; i++) {
                if(limit < 64u + i)
                    break;
                uint32_t o = limit - 64u - i;
                if(blob_off + o + 64u <= got &&
                        rd32(buf + (blob_off + o)) == 0x444d5542u) {
                    meta_found = 1;
                    uint32_t m = blob_off + o;
                    meta_fw_region = rd32(buf + (m + 4));
                    meta_trace = rd32(buf + (m + 8));
                    meta_shared = rd32(buf + (m + 20));
                    printf("gpuinfo: DMUB meta off=%x fw_region=%u "
                           "trace=%u fw_ver=%08x dal=%u shared=%u "
                           "features=%u feat_bits=%08x\n",
                            (unsigned)o,
                            (unsigned)meta_fw_region,
                            (unsigned)meta_trace,
                            (unsigned)rd32(buf + (m + 12)),
                            (unsigned)buf[m + 16],
                            (unsigned)meta_shared,
                            (unsigned)((uint32_t)buf[m + 24] |
                                ((uint32_t)buf[m + 25] << 8)),
                            (unsigned)rd32(buf + (m + 28)));
                }
            }
        }
    }
    if(!meta_found)
        printf("gpuinfo: DMUB meta not found\n");
    if(do_load) {
        struct fw_piece piece = { "dcn_3_5_1_dmcub.bin", array_off,
                inst_bytes, 51, "DMUB" };
        int ret = psp_load_ip_fw(&piece);
        printf("gpuinfo: DMUB PSP load ret=%d inst=%u type=51\n",
                ret, (unsigned)inst_bytes);
        bsp_amdgpu_ip_t dce;
        if(bsp_amdgpu_discovery_ip(data, size, 0, 271, 0, &dce) == 0 &&
                dce.base_count >= 3) {
            uint32_t db = bsp_amdgpu_ip_reg_base(&dce, 2);
            dmub_dump_regs(db, "after-load");
            if(ret == 0) {
                uint32_t shared = meta_shared > 1536u ? meta_shared : 1536u;
                dmub_dcn35_init(db, inst_bytes - 0x100u, bss_bytes,
                        meta_trace, meta_fw_region, shared);
                dmub_dump_regs(db, "after-init");
            }
        }
    }
    free(buf);
}

static int dc_i2c_read_edid(uint32_t db, uint32_t line, uint8_t *buf,
        uint32_t len, uint32_t base) {
    uint32_t speed = db + 0x1ea2u + line * 2u;
    uint32_t setup = speed + 1u;
    uint32_t ctrl = db + 0x1e98u;
    uint32_t arb = db + 0x1e99u;
    uint32_t swst = db + 0x1e9bu;
    uint32_t t0 = db + 0x1eaeu;
    uint32_t t1 = db + 0x1eafu;
    uint32_t data = db + 0x1eb2u;
    uint32_t v = bsp_amdgpu_rreg(arb);
    uint32_t st = (v >> 2) & 3u;
    if(st == 2u) {
        printf("gpuinfo: DDC%u busy by hw arb=%08x\n", (unsigned)line,
                (unsigned)v);
        return -1;
    }
    bsp_amdgpu_wreg(ctrl, (line << 8) | (1u << 3));
    bsp_amdgpu_wreg(setup, 0x03000048u);
    bsp_amdgpu_wreg(speed, 0x00780202u);
    if(st != 1u) {
        bsp_amdgpu_wreg(arb, v | (1u << 20));
        for(int i = 0; i < 100; i++) {
            v = bsp_amdgpu_rreg(arb);
            if(((v >> 2) & 3u) == 1u)
                break;
            usleep(1000);
        }
        if(((v >> 2) & 3u) != 1u) {
            printf("gpuinfo: DDC%u acquire failed arb=%08x\n",
                    (unsigned)line, (unsigned)v);
            return -1;
        }
    }
    int rc = 0;
    uint32_t off = 0;
    while(off < len) {
        uint32_t slice = len - off;
        if(slice > 16)
            slice = 16;
        bsp_amdgpu_wreg(t0, 0x00011100u);
        bsp_amdgpu_wreg(t1, (slice << 16) | 0x00003101u);
        bsp_amdgpu_wreg(data, 0x8000a000u);
        bsp_amdgpu_wreg(data, ((base + off) & 0xffu) << 8);
        bsp_amdgpu_wreg(data, 0x0000a100u);
        bsp_amdgpu_wreg(ctrl, (line << 8) | (1u << 3));
        bsp_amdgpu_wreg(ctrl, (1u << 20) | (line << 8) | 1u);
        int done = 0;
        uint32_t stv = 0;
        for(int i = 0; i < 200; i++) {
            stv = bsp_amdgpu_rreg(swst);
            if((stv & 3u) != 1u) {
                done = 1;
                break;
            }
            usleep(1000);
        }
        int ok = done && !(stv & ((1u << 8) | (1u << 5) | (1u << 4))) &&
                (stv & (1u << 2));
        if(!ok) {
            printf("gpuinfo: DDC%u read off=%u failed swst=%08x done=%d\n",
                    (unsigned)line, (unsigned)off, (unsigned)stv, done);
            rc = -1;
            break;
        }
        bsp_amdgpu_wreg(data, 0x80030001u);
        for(uint32_t i = 0; i < slice; i++) {
            uint32_t d = bsp_amdgpu_rreg(data);
            buf[off + i] = (uint8_t)((d >> 8) & 0xffu);
        }
        off += slice;
    }
    bsp_amdgpu_wreg(ctrl, (line << 8) | (1u << 3));
    bsp_amdgpu_wreg(arb, bsp_amdgpu_rreg(arb) | (1u << 21));
    return rc;
}

static void edid_print_dtd(const char *tag, const uint8_t *edid,
        uint32_t o) {
    uint32_t pclk10 = edid[o] | ((uint32_t)edid[o + 1] << 8);
    if(!pclk10)
        return;
    uint32_t ha = edid[o + 2] | (((uint32_t)edid[o + 4] & 0xf0u) << 4);
    uint32_t hb = edid[o + 3] | (((uint32_t)edid[o + 4] & 0x0fu) << 8);
    uint32_t va = edid[o + 5] | (((uint32_t)edid[o + 7] & 0xf0u) << 4);
    uint32_t vb = edid[o + 6] | (((uint32_t)edid[o + 7] & 0x0fu) << 8);
    uint32_t hso = edid[o + 8] | (((uint32_t)edid[o + 11] & 0xc0u) << 2);
    uint32_t hsw = edid[o + 9] | (((uint32_t)edid[o + 11] & 0x30u) << 4);
    uint32_t vso = ((uint32_t)(edid[o + 10] >> 4)) |
            (((uint32_t)edid[o + 11] & 0x0cu) << 2);
    uint32_t vsw = (edid[o + 10] & 0x0fu) |
            (((uint32_t)edid[o + 11] & 0x03u) << 4);
    uint32_t ht = ha + hb, vt = va + vb;
    uint64_t mhz = ht && vt ? ((uint64_t)pclk10 * 10000000ULL) /
            ((uint64_t)ht * vt) : 0;
    printf("gpuinfo: DCN %s@%u pclk=%u0kHz %ux%u@%u.%03u "
           "htot=%u vtot=%u por=%u/%u sync=%u/%u\n",
            tag, (unsigned)o, (unsigned)pclk10, (unsigned)ha,
            (unsigned)va, (unsigned)(mhz / 1000u),
            (unsigned)(mhz % 1000u), (unsigned)ht, (unsigned)vt,
            (unsigned)hso, (unsigned)vso, (unsigned)hsw, (unsigned)vsw);
}

static void dcn_otg0_timing_apply(uint32_t db, const uint8_t *dtd) {
    uint32_t pclk10 = dtd[0] | ((uint32_t)dtd[1] << 8);
    if(!pclk10)
        return;
    uint32_t ha = dtd[2] | (((uint32_t)dtd[4] & 0xf0u) << 4);
    uint32_t hb = dtd[3] | (((uint32_t)dtd[4] & 0x0fu) << 8);
    uint32_t va = dtd[5] | (((uint32_t)dtd[7] & 0xf0u) << 4);
    uint32_t vb = dtd[6] | (((uint32_t)dtd[7] & 0x0fu) << 8);
    uint32_t hfp = dtd[8] | (((uint32_t)dtd[11] & 0xc0u) << 2);
    uint32_t hsw = dtd[9] | (((uint32_t)dtd[11] & 0x30u) << 4);
    uint32_t vfp = ((uint32_t)(dtd[10] >> 4)) |
            (((uint32_t)dtd[11] & 0x0cu) << 2);
    uint32_t vsw = (dtd[10] & 0x0fu) |
            (((uint32_t)dtd[11] & 0x03u) << 4);
    uint32_t ht = ha + hb, vt = va + vb;
    uint32_t hstart = ht - hfp, hend = hstart - ha;
    uint32_t vstart = vt - vfp, vend = vstart - va;
    uint32_t hpol = (dtd[17] & 0x02u) ? 0u : 1u;
    uint32_t vpol = (dtd[17] & 0x04u) ? 0u : 1u;
    uint32_t r_ht = db + 0x1b2au, r_hb = db + 0x1b2bu;
    uint32_t r_hs = db + 0x1b2cu, r_hc = db + 0x1b2du;
    uint32_t r_vt = db + 0x1b2fu, r_vb = db + 0x1b38u;
    uint32_t r_vs = db + 0x1b39u, r_vc = db + 0x1b3au;
    uint32_t c_ht = bsp_amdgpu_rreg(r_ht), c_hb = bsp_amdgpu_rreg(r_hb);
    uint32_t c_hs = bsp_amdgpu_rreg(r_hs), c_hc = bsp_amdgpu_rreg(r_hc);
    uint32_t c_vt = bsp_amdgpu_rreg(r_vt), c_vb = bsp_amdgpu_rreg(r_vb);
    uint32_t c_vs = bsp_amdgpu_rreg(r_vs), c_vc = bsp_amdgpu_rreg(r_vc);
    int match = ((c_ht & 0x7fffu) == ht - 1u) &&
            ((c_hb & 0x7fffu) == hstart) &&
            (((c_hb >> 16) & 0x7fffu) == hend) &&
            (((c_hs >> 16) & 0x7fffu) == hsw) &&
            ((c_hc & 1u) == hpol) &&
            ((c_vt & 0x7fffu) == vt - 1u) &&
            ((c_vb & 0x7fffu) == vstart) &&
            (((c_vb >> 16) & 0x7fffu) == vend) &&
            (((c_vs >> 16) & 0x7fffu) == vsw) &&
            ((c_vc & 1u) == vpol);
    printf("gpuinfo: DCN OTG0 timing edid_ht=%u vt=%u hblank=%u/%u "
           "vblank=%u/%u hsw=%u vsw=%u pol=%u/%u match=%d\n",
            (unsigned)ht, (unsigned)vt, (unsigned)hstart, (unsigned)hend,
            (unsigned)vstart, (unsigned)vend, (unsigned)hsw, (unsigned)vsw,
            (unsigned)hpol, (unsigned)vpol, match);
    printf("gpuinfo: DCN OTG0 raw ht=%08x hb=%08x hs=%08x hc=%08x "
           "vt=%08x vb=%08x vs=%08x vc=%08x\n",
            (unsigned)c_ht, (unsigned)c_hb, (unsigned)c_hs, (unsigned)c_hc,
            (unsigned)c_vt, (unsigned)c_vb, (unsigned)c_vs, (unsigned)c_vc);
    bsp_amdgpu_wreg(r_ht, (c_ht & ~0x7fffu) | ((ht - 1u) & 0x7fffu));
    bsp_amdgpu_wreg(r_hb, (c_hb & ~0x7fff7fffu) |
            (hstart & 0x7fffu) | ((hend & 0x7fffu) << 16));
    bsp_amdgpu_wreg(r_hs, (c_hs & ~0x7fff7fffu) | ((hsw & 0x7fffu) << 16));
    bsp_amdgpu_wreg(r_hc, (c_hc & ~1u) | hpol);
    bsp_amdgpu_wreg(r_vt, (c_vt & ~0x7fffu) | ((vt - 1u) & 0x7fffu));
    bsp_amdgpu_wreg(r_vb, (c_vb & ~0x7fff7fffu) |
            (vstart & 0x7fffu) | ((vend & 0x7fffu) << 16));
    bsp_amdgpu_wreg(r_vs, (c_vs & ~0x7fff7fffu) | ((vsw & 0x7fffu) << 16));
    bsp_amdgpu_wreg(r_vc, (c_vc & ~1u) | vpol);
    __sync_synchronize();
    uint32_t f0 = bsp_amdgpu_rreg(db + 0x1b4du) & 0xffffffu;
    for(int i = 0; i < 20; i++)
        usleep(1000);
    uint32_t f1 = bsp_amdgpu_rreg(db + 0x1b4du) & 0xffffffu;
    uint32_t a_ht = bsp_amdgpu_rreg(r_ht), a_hb = bsp_amdgpu_rreg(r_hb);
    uint32_t a_vt = bsp_amdgpu_rreg(r_vt), a_vb = bsp_amdgpu_rreg(r_vb);
    int ok = ((a_ht & 0x7fffu) == ht - 1u) &&
            ((a_hb & 0x7fffu) == hstart) &&
            (((a_hb >> 16) & 0x7fffu) == hend) &&
            ((a_vt & 0x7fffu) == vt - 1u) &&
            ((a_vb & 0x7fffu) == vstart) &&
            (((a_vb >> 16) & 0x7fffu) == vend);
    printf("gpuinfo: DCN OTG0 timing wrote ok=%d ht=%08x hb=%08x "
           "vt=%08x vb=%08x frame=%u->%u\n",
            ok, (unsigned)a_ht, (unsigned)a_hb, (unsigned)a_vt,
            (unsigned)a_vb, (unsigned)f0, (unsigned)f1);
}

struct dcn_otg_timing_t {
    uint32_t ht, hb, hs, hc, vt, vb, vs, vc;
};

static int dcn_otg_timing_calc(const uint8_t *dtd, struct dcn_otg_timing_t *t) {
    uint32_t pclk10 = dtd[0] | ((uint32_t)dtd[1] << 8);
    if(!pclk10)
        return -1;
    uint32_t ha = dtd[2] | (((uint32_t)dtd[4] & 0xf0u) << 4);
    uint32_t hb = dtd[3] | (((uint32_t)dtd[4] & 0x0fu) << 8);
    uint32_t va = dtd[5] | (((uint32_t)dtd[7] & 0xf0u) << 4);
    uint32_t vb = dtd[6] | (((uint32_t)dtd[7] & 0x0fu) << 8);
    uint32_t hfp = dtd[8] | (((uint32_t)dtd[11] & 0xc0u) << 2);
    uint32_t hsw = dtd[9] | (((uint32_t)dtd[11] & 0x30u) << 4);
    uint32_t vfp = ((uint32_t)(dtd[10] >> 4)) |
            (((uint32_t)dtd[11] & 0x0cu) << 2);
    uint32_t vsw = (dtd[10] & 0x0fu) |
            (((uint32_t)dtd[11] & 0x03u) << 4);
    uint32_t ht = ha + hb, vt = va + vb;
    if(ht <= hfp + ha || vt <= vfp + va)
        return -1;
    uint32_t hstart = ht - hfp, hend = hstart - ha;
    uint32_t vstart = vt - vfp, vend = vstart - va;
    t->ht = ht - 1u;
    t->hb = (hstart & 0x7fffu) | ((hend & 0x7fffu) << 16);
    t->hs = (hsw & 0x7fffu) << 16;
    t->hc = (dtd[17] & 0x02u) ? 0u : 1u;
    t->vt = vt - 1u;
    t->vb = (vstart & 0x7fffu) | ((vend & 0x7fffu) << 16);
    t->vs = (vsw & 0x7fffu) << 16;
    t->vc = (dtd[17] & 0x04u) ? 0u : 1u;
    return 0;
}

static void dcn_otg0_read_timing(uint32_t db, uint32_t raw[8]) {
    static const uint32_t offs[8] = {
        0x1b2au, 0x1b2bu, 0x1b2cu, 0x1b2du,
        0x1b2fu, 0x1b38u, 0x1b39u, 0x1b3au
    };
    for(int i = 0; i < 8; i++)
        raw[i] = bsp_amdgpu_rreg(db + offs[i]);
}

static void dcn_otg0_write_timing(uint32_t db, const struct dcn_otg_timing_t *t) {
    uint32_t r[8];
    dcn_otg0_read_timing(db, r);
    bsp_amdgpu_wreg(db + 0x1b2au, (r[0] & ~0x7fffu) | (t->ht & 0x7fffu));
    bsp_amdgpu_wreg(db + 0x1b2bu, (r[1] & ~0x7fff7fffu) | t->hb);
    bsp_amdgpu_wreg(db + 0x1b2cu, (r[2] & ~0x7fff7fffu) | t->hs);
    bsp_amdgpu_wreg(db + 0x1b2du, (r[3] & ~1u) | t->hc);
    bsp_amdgpu_wreg(db + 0x1b2fu, (r[4] & ~0x7fffu) | (t->vt & 0x7fffu));
    bsp_amdgpu_wreg(db + 0x1b38u, (r[5] & ~0x7fff7fffu) | t->vb);
    bsp_amdgpu_wreg(db + 0x1b39u, (r[6] & ~0x7fff7fffu) | t->vs);
    bsp_amdgpu_wreg(db + 0x1b3au, (r[7] & ~1u) | t->vc);
    __sync_synchronize();
}

static int dcn_otg0_verify_timing(uint32_t db, const struct dcn_otg_timing_t *t) {
    uint32_t r[8];
    dcn_otg0_read_timing(db, r);
    return ((r[0] & 0x7fffu) == (t->ht & 0x7fffu)) &&
            ((r[1] & 0x7fff7fffu) == t->hb) &&
            ((r[2] & 0x7fff7fffu) == t->hs) &&
            ((r[3] & 1u) == t->hc) &&
            ((r[4] & 0x7fffu) == (t->vt & 0x7fffu)) &&
            ((r[5] & 0x7fff7fffu) == t->vb) &&
            ((r[6] & 0x7fff7fffu) == t->vs) &&
            ((r[7] & 1u) == t->vc);
}

static void dcn_otg0_timing_switch(uint32_t db, const uint8_t *cur_dtd,
        const uint8_t *alt_dtd) {
    struct dcn_otg_timing_t cur, alt;
    if(!alt_dtd || dcn_otg_timing_calc(cur_dtd, &cur) != 0 ||
            dcn_otg_timing_calc(alt_dtd, &alt) != 0)
        return;
    uint32_t save[8];
    dcn_otg0_read_timing(db, save);
    uint32_t f0 = bsp_amdgpu_rreg(db + 0x1b4du) & 0xffffffu;
    dcn_otg0_write_timing(db, &alt);
    int alt_ok = dcn_otg0_verify_timing(db, &alt);
    for(int i = 0; i < 20; i++)
        usleep(1000);
    uint32_t f1 = bsp_amdgpu_rreg(db + 0x1b4du) & 0xffffffu;
    printf("gpuinfo: DCN OTG0 switch alt ok=%d ht=%08x vt=%08x frame=%u->%u\n",
            alt_ok, (unsigned)alt.ht, (unsigned)alt.vt,
            (unsigned)f0, (unsigned)f1);
    static const uint32_t offs[8] = {
        0x1b2au, 0x1b2bu, 0x1b2cu, 0x1b2du,
        0x1b2fu, 0x1b38u, 0x1b39u, 0x1b3au
    };
    for(int i = 0; i < 8; i++)
        bsp_amdgpu_wreg(db + offs[i], save[i]);
    __sync_synchronize();
    int cur_ok = dcn_otg0_verify_timing(db, &cur);
    for(int i = 0; i < 20; i++)
        usleep(1000);
    uint32_t f2 = bsp_amdgpu_rreg(db + 0x1b4du) & 0xffffffu;
    printf("gpuinfo: DCN OTG0 restore cur ok=%d ht=%08x vt=%08x frame=%u->%u\n",
            cur_ok, (unsigned)cur.ht, (unsigned)cur.vt,
            (unsigned)f1, (unsigned)f2);
}

static void dcn_otg0_crtc_disable(uint32_t db, uint32_t *s_src, uint32_t *s_mem,
        uint32_t *s_vtg, uint32_t *s_ctl) {
    uint32_t r_vtg = db + 0x0537u, r_src = db + 0x1acbu;
    uint32_t r_mem = db + 0x1ad0u, r_ctl = db + 0x1b43u, r_clk = db + 0x1b84u;
    *s_vtg = bsp_amdgpu_rreg(r_vtg);
    *s_src = bsp_amdgpu_rreg(r_src);
    *s_mem = bsp_amdgpu_rreg(r_mem);
    *s_ctl = bsp_amdgpu_rreg(r_ctl);
    uint32_t src = *s_src & ~(3u | 0xffff0000u);
    src |= 0xf0000000u | 0x0f000000u | 0x00f00000u | 0x000f0000u;
    bsp_amdgpu_wreg(r_src, src);
    bsp_amdgpu_wreg(r_mem, *s_mem & ~0xffffu);
    bsp_amdgpu_wreg(r_ctl, *s_ctl & ~1u);
    bsp_amdgpu_wreg(r_vtg, *s_vtg & ~0x80000000u);
    for(int i = 0; i < 100; i++) {
        if(!(bsp_amdgpu_rreg(r_clk) & 0x00010000u) &&
                !(bsp_amdgpu_rreg(r_ctl) & 0x00010000u))
            break;
        usleep(1000);
    }
}

static void dcn_otg0_crtc_enable(uint32_t db, uint32_t s_src, uint32_t s_mem,
        uint32_t s_vtg, uint32_t s_ctl) {
    uint32_t r_vtg = db + 0x0537u, r_src = db + 0x1acbu;
    uint32_t r_mem = db + 0x1ad0u, r_ctl = db + 0x1b43u;
    uint32_t src = s_src & ~0x000f0000u;
    bsp_amdgpu_wreg(r_src, src);
    bsp_amdgpu_wreg(r_mem, s_mem);
    bsp_amdgpu_wreg(r_vtg, s_vtg | 0x80000000u);
    uint32_t ctl = s_ctl;
    ctl &= ~0x300u;
    ctl |= 0x200u | 1u;
    bsp_amdgpu_wreg(r_ctl, ctl);
    for(int i = 0; i < 100; i++) {
        if(bsp_amdgpu_rreg(r_ctl) & 0x00010000u)
            break;
        usleep(1000);
    }
}

static void dcn_otg0_modeset_test(uint32_t db, const uint8_t *cur_dtd,
        const uint8_t *alt_dtd) {
    struct dcn_otg_timing_t cur, alt;
    if(!alt_dtd || dcn_otg_timing_calc(cur_dtd, &cur) != 0 ||
            dcn_otg_timing_calc(alt_dtd, &alt) != 0)
        return;
    uint32_t save_timing[8];
    dcn_otg0_read_timing(db, save_timing);
    uint32_t s_src, s_mem, s_vtg, s_ctl;
    uint32_t r_vtg = db + 0x0537u, r_src = db + 0x1acbu;
    uint32_t r_mem = db + 0x1ad0u, r_ctl = db + 0x1b43u, r_fc = db + 0x1b4du;
    uint32_t r_vp_start = db + 0x05e9u, r_vp_dim = db + 0x05eau;
    uint32_t old_vp_start = bsp_amdgpu_rreg(r_vp_start);
    uint32_t old_vp_dim = bsp_amdgpu_rreg(r_vp_dim);
    uint32_t alt_ha = alt_dtd[2] | (((uint32_t)alt_dtd[4] & 0xf0u) << 4);
    uint32_t alt_va = alt_dtd[5] | (((uint32_t)alt_dtd[7] & 0xf0u) << 4);
    uint32_t alt_vp_dim = (alt_ha & 0x3fffu) | ((alt_va & 0x3fffu) << 16);
    dcn_otg0_crtc_disable(db, &s_src, &s_mem, &s_vtg, &s_ctl);
    bsp_amdgpu_wreg(r_vp_start, 0);
    bsp_amdgpu_wreg(r_vp_dim, alt_vp_dim);
    dcn_otg0_write_timing(db, &alt);
    int alt_ok = dcn_otg0_verify_timing(db, &alt) &&
            bsp_amdgpu_rreg(r_vp_dim) == alt_vp_dim;
    dcn_otg0_crtc_enable(db, s_src, s_mem, s_vtg, s_ctl);
    uint32_t a0 = bsp_amdgpu_rreg(r_fc) & 0xffffffu;
    for(int i = 0; i < 20; i++)
        usleep(1000);
    uint32_t a1 = bsp_amdgpu_rreg(r_fc) & 0xffffffu;
    int a_run = (a0 != a1);
    dcn_otg0_crtc_disable(db, &s_src, &s_mem, &s_vtg, &s_ctl);
    static const uint32_t offs[8] = {
        0x1b2au, 0x1b2bu, 0x1b2cu, 0x1b2du,
        0x1b2fu, 0x1b38u, 0x1b39u, 0x1b3au
    };
    for(int i = 0; i < 8; i++)
        bsp_amdgpu_wreg(db + offs[i], save_timing[i]);
    bsp_amdgpu_wreg(r_vp_start, old_vp_start);
    bsp_amdgpu_wreg(r_vp_dim, old_vp_dim);
    int cur_ok = dcn_otg0_verify_timing(db, &cur) &&
            bsp_amdgpu_rreg(r_vp_dim) == old_vp_dim;
    dcn_otg0_crtc_enable(db, s_src, s_mem, s_vtg, s_ctl);
    __sync_synchronize();
    uint32_t r0 = bsp_amdgpu_rreg(r_fc) & 0xffffffu;
    for(int i = 0; i < 20; i++)
        usleep(1000);
    uint32_t r1 = bsp_amdgpu_rreg(r_fc) & 0xffffffu;
    int r_run = (r0 != r1);
    printf("gpuinfo: DCN OTG0 modeset alt_timing=%d frame=%u->%u/%d "
           "vp=%08x->%08x restore_timing=%d frame=%u->%u/%d vp=%08x "
           "ctl=%08x vtg=%08x src=%08x\n",
            alt_ok, (unsigned)a0, (unsigned)a1, a_run,
            (unsigned)alt_vp_dim, (unsigned)bsp_amdgpu_rreg(r_vp_dim),
            cur_ok, (unsigned)r0, (unsigned)r1, r_run,
            (unsigned)bsp_amdgpu_rreg(r_vp_dim),
            (unsigned)bsp_amdgpu_rreg(r_ctl),
            (unsigned)bsp_amdgpu_rreg(r_vtg),
            (unsigned)bsp_amdgpu_rreg(r_src));
    bsp_amdgpu_wreg(r_src, s_src);
    bsp_amdgpu_wreg(r_mem, s_mem);
    bsp_amdgpu_wreg(r_vtg, s_vtg);
    bsp_amdgpu_wreg(r_ctl, s_ctl);
}

static void dcn_otg0_dpms_test(uint32_t db) {
    uint32_t r_vtg = db + 0x0537u;
    uint32_t r_src = db + 0x1acbu;
    uint32_t r_mem = db + 0x1ad0u;
    uint32_t r_ctl = db + 0x1b43u;
    uint32_t r_clk = db + 0x1b84u;
    uint32_t r_fc = db + 0x1b4du;
    uint32_t s_vtg = bsp_amdgpu_rreg(r_vtg);
    uint32_t s_src = bsp_amdgpu_rreg(r_src);
    uint32_t s_mem = bsp_amdgpu_rreg(r_mem);
    uint32_t s_ctl = bsp_amdgpu_rreg(r_ctl);
    uint32_t src = s_src;
    src &= ~0x00000003u;
    src &= ~0xffff0000u;
    src |= 0xf0000000u | 0x0f000000u | 0x00f00000u | 0x000f0000u;
    bsp_amdgpu_wreg(r_src, src);
    bsp_amdgpu_wreg(r_mem, s_mem & ~0xffffu);
    bsp_amdgpu_wreg(r_ctl, s_ctl & ~1u);
    bsp_amdgpu_wreg(r_vtg, s_vtg & ~0x80000000u);
    int stop = 0;
    for(int i = 0; i < 100; i++) {
        uint32_t clk = bsp_amdgpu_rreg(r_clk);
        uint32_t ctl = bsp_amdgpu_rreg(r_ctl);
        if(!(clk & 0x00010000u) && !(ctl & 0x00010000u)) {
            stop = 1;
            break;
        }
        usleep(1000);
    }
    __sync_synchronize();
    uint32_t f1 = bsp_amdgpu_rreg(r_fc) & 0xffffffu;
    for(int i = 0; i < 10; i++)
        usleep(1000);
    uint32_t f2 = bsp_amdgpu_rreg(r_fc) & 0xffffffu;
    int disabled = (f1 == f2);
    src = s_src;
    src &= ~0x000f0000u;
    src |= 0x0u;
    bsp_amdgpu_wreg(r_src, src);
    bsp_amdgpu_wreg(r_mem, s_mem);
    bsp_amdgpu_wreg(r_vtg, s_vtg | 0x80000000u);
    uint32_t ctl = s_ctl;
    ctl &= ~0x300u;
    ctl |= 0x200u;
    ctl |= 1u;
    bsp_amdgpu_wreg(r_ctl, ctl);
    int run = 0;
    for(int i = 0; i < 100; i++) {
        ctl = bsp_amdgpu_rreg(r_ctl);
        if(ctl & 0x00010000u) {
            run = 1;
            break;
        }
        usleep(1000);
    }
    uint32_t f3 = bsp_amdgpu_rreg(r_fc) & 0xffffffu;
    for(int i = 0; i < 20; i++)
        usleep(1000);
    uint32_t f4 = bsp_amdgpu_rreg(r_fc) & 0xffffffu;
    int resumed = (f3 != f4);
    printf("gpuinfo: DCN OTG0 dpms stop=%d frame_stop=%u->%u/%d resume=%d "
           "frame_run=%u->%u/%d ctl=%08x vtg=%08x src=%08x\n",
            stop, (unsigned)f1, (unsigned)f2, disabled,
            run, (unsigned)f3, (unsigned)f4, resumed,
            (unsigned)bsp_amdgpu_rreg(r_ctl),
            (unsigned)bsp_amdgpu_rreg(r_vtg),
            (unsigned)bsp_amdgpu_rreg(r_src));
    bsp_amdgpu_wreg(r_src, s_src);
    bsp_amdgpu_wreg(r_mem, s_mem);
    bsp_amdgpu_wreg(r_vtg, s_vtg);
    bsp_amdgpu_wreg(r_ctl, s_ctl);
}

static void probe_dcn(const void *data, uint32_t size) {
    bsp_amdgpu_ip_t dce;
    if(bsp_amdgpu_discovery_ip(data, size, 0, 271, 0, &dce) != 0 ||
            dce.base_count < 4) {
        printf("gpuinfo: DCN block missing\n");
        return;
    }
    printf("gpuinfo: DCN %u.%u.%u var=%u bases=",
            (unsigned)dce.major, (unsigned)dce.minor,
            (unsigned)dce.revision, (unsigned)dce.variant);
    for(uint32_t i = 0; i < dce.base_count; i++)
        printf(" %08x", (unsigned)bsp_amdgpu_ip_reg_base(&dce, i));
    printf("\n");
    uint32_t db = bsp_amdgpu_ip_reg_base(&dce, 2);
    uint32_t fb_base = bsp_amdgpu_rreg(db + 0x0475u);
    uint32_t fb_top = bsp_amdgpu_rreg(db + 0x0476u);
    uint32_t fb_off = bsp_amdgpu_rreg(db + 0x0477u);
    printf("gpuinfo: DCN fb_loc base=%08x top=%08x offset=%08x\n",
            (unsigned)fb_base, (unsigned)fb_top, (unsigned)fb_off);
    for(uint32_t i = 0; i < 4; i++) {
        uint32_t o = db + 0x1b2au + i * 0x80u;
        uint32_t ht = bsp_amdgpu_rreg(o + 0x00u);
        uint32_t hb = bsp_amdgpu_rreg(o + 0x01u);
        uint32_t hs = bsp_amdgpu_rreg(o + 0x02u);
        uint32_t vt = bsp_amdgpu_rreg(o + 0x05u);
        uint32_t vb = bsp_amdgpu_rreg(o + 0x0eu);
        uint32_t vs = bsp_amdgpu_rreg(o + 0x0fu);
        uint32_t ctl = bsp_amdgpu_rreg(o + 0x19u);
        uint32_t st = bsp_amdgpu_rreg(o + 0x1fu);
        uint32_t pos = bsp_amdgpu_rreg(o + 0x20u);
        uint32_t fc = bsp_amdgpu_rreg(o + 0x23u);
        uint32_t htotal = (ht & 0x7fffu) + 1u;
        uint32_t vtotal = (vt & 0x7fffu) + 1u;
        uint32_t hbstart = hb & 0x7fffu;
        uint32_t hbend = (hb >> 16) & 0x7fffu;
        uint32_t vbstart = vb & 0x7fffu;
        uint32_t vbend = (vb >> 16) & 0x7fffu;
        uint32_t hactive = hbstart - hbend;
        uint32_t vactive = vbstart - vbend;
        uint32_t hs_w = (hs >> 16) & 0x7fffu;
        uint32_t vs_w = (vs >> 16) & 0x7fffu;
        printf("gpuinfo: DCN OTG%u mode=%ux%u total=%ux%u "
               "sync=%ux%u en=%u/%u status=%08x frame=%u pos=%08x\n",
                (unsigned)i, (unsigned)hactive, (unsigned)vactive,
                (unsigned)htotal, (unsigned)vtotal,
                (unsigned)hs_w, (unsigned)vs_w,
                (unsigned)(ctl & 1u), (unsigned)((ctl >> 16) & 1u),
                (unsigned)st, (unsigned)(fc & 0xffffffu),
                (unsigned)pos);
    }
    for(uint32_t i = 0; i < 4; i++) {
        uint32_t o = 0x124u * i;
        uint32_t dig = bsp_amdgpu_rreg(db + 0x2093u + o);
        uint32_t hctl = bsp_amdgpu_rreg(db + 0x209eu + o);
        uint32_t hst = bsp_amdgpu_rreg(db + 0x209fu + o);
        uint32_t be = bsp_amdgpu_rreg(db + 0x20bcu + o);
        uint32_t lnk = bsp_amdgpu_rreg(db + 0x211eu + o);
        uint32_t cfg = bsp_amdgpu_rreg(db + 0x2121u + o);
        printf("gpuinfo: DCN DIG%u fe=%08x src=%u hdmi=%08x/%08x "
               "be=%08x hpd=%u fesrc=%u DP%u link=%08x train=%u status=%u "
               "cfg=%08x lanes=%u\n",
                (unsigned)i, (unsigned)dig, (unsigned)(dig & 7u),
                (unsigned)hctl, (unsigned)hst, (unsigned)be,
                (unsigned)((be >> 28) & 7u), (unsigned)((be >> 8) & 0x7fu),
                (unsigned)i, (unsigned)lnk,
                (unsigned)((lnk >> 4) & 1u),
                (unsigned)((lnk >> 8) & 1u),
                (unsigned)cfg, (unsigned)(cfg & 3u));
    }
    for(uint32_t i = 0; i < 5; i++) {
        uint32_t st = bsp_amdgpu_rreg(db + 0x1f14u + i * 8u);
        uint32_t hc = bsp_amdgpu_rreg(db + 0x1f16u + i * 8u);
        printf("gpuinfo: DCN HPD%u status=%08x sense=%u control=%08x\n",
                (unsigned)i, (unsigned)st,
                (unsigned)((st >> 1) & 1u), (unsigned)hc);
    }
    {
        uint32_t b = bsp_amdgpu_rreg(db + 0x28d4u);
        uint32_t a = bsp_amdgpu_rreg(db + 0x28d5u);
        uint32_t e = bsp_amdgpu_rreg(db + 0x28d6u);
        uint32_t y = bsp_amdgpu_rreg(db + 0x28d7u);
        printf("gpuinfo: DCN DDC2 gpio mask=%08x a=%08x en=%08x y=%08x\n",
                (unsigned)b, (unsigned)a, (unsigned)e, (unsigned)y);
        uint8_t edid[256];
        for(uint32_t i = 0; i < sizeof(edid); i++)
            edid[i] = 0xee;
        int rc = dc_i2c_read_edid(db, 1, edid, 128, 0);
        uint32_t sum = 0;
        for(uint32_t i = 0; i < 128; i++)
            sum += edid[i];
        printf("gpuinfo: DCN DDC2 EDID0 rc=%d sum=%u hdr=", rc,
                (unsigned)(sum & 0xffu));
        for(uint32_t i = 0; i < 16; i++)
            printf("%02x", (unsigned)edid[i]);
        printf("\n");
        if(rc == 0) {
            unsigned m = ((unsigned)edid[8] << 8) | edid[9];
            char mfg[4] = { (char)(((m >> 10) & 0x1f) + 'A' - 1),
                    (char)(((m >> 5) & 0x1f) + 'A' - 1),
                    (char)((m & 0x1f) + 'A' - 1), 0 };
            printf("gpuinfo: DCN EDID mfg=%s product=%04x ver=%u.%u "
                   "ext=%u size=%ux%ucm\n", mfg,
                    (unsigned)(edid[10] | (edid[11] << 8)),
                    (unsigned)edid[18], (unsigned)edid[19],
                    (unsigned)edid[126], (unsigned)edid[21],
                    (unsigned)edid[22]);
            for(uint32_t o = 54; o + 18 <= 126; o += 18)
                edid_print_dtd("EDID DTD", edid, o);
            const uint8_t *alt_dtd = NULL;
            if(edid[126]) {
                int rc2 = dc_i2c_read_edid(db, 1, edid + 128, 128, 128);
                uint32_t sum2 = 0;
                for(uint32_t i = 128; i < 256; i++)
                    sum2 += edid[i];
                uint8_t *cta = edid + 128;
                printf("gpuinfo: DCN DDC2 EDID1 rc=%d tag=%02x rev=%u "
                       "doff=%u sum=%u\n", rc2, (unsigned)cta[0],
                        (unsigned)cta[1], (unsigned)cta[2],
                        (unsigned)(sum2 & 0xffu));
                uint32_t doff = cta[2];
                if(rc2 == 0 && cta[0] == 0x02 && doff > 4 && doff <= 127) {
                    uint32_t p = 4;
                    while(p + 1 < doff) {
                        uint32_t tag = cta[p] >> 5;
                        uint32_t len = cta[p] & 0x1fu;
                        const uint8_t *pl = cta + p + 1;
                        if(p + 1 + len > doff)
                            break;
                        if(tag == 2 && len) {
                            printf("gpuinfo: DCN CTA VIC=");
                            for(uint32_t j = 0; j < len; j++)
                                printf("%u%c", (unsigned)(pl[j] & 0x7fu),
                                        j + 1 < len ? ',' : '\n');
                        }
                        if(tag == 3 && len >= 5 && pl[0] == 0x03 &&
                                pl[1] == 0x0c && pl[2] == 0x00) {
                            printf("gpuinfo: DCN CTA HDMI phys=%u.%u.%u.%u\n",
                                    (unsigned)(pl[3] >> 4),
                                    (unsigned)(pl[3] & 0x0fu),
                                    (unsigned)(pl[4] >> 4),
                                    (unsigned)(pl[4] & 0x0fu));
                        }
                        p += 1 + len;
                    }
                    for(uint32_t o = doff; o + 18 <= 127; o += 18) {
                        edid_print_dtd("CTA DTD", edid + 128, o);
                        if(!alt_dtd && (edid[128 + o] || edid[128 + o + 1]))
                            alt_dtd = edid + 128 + o;
                    }
                }
            }
            dcn_otg0_timing_apply(db, edid + 54);
            dcn_otg0_timing_switch(db, edid + 54, alt_dtd);
            dcn_otg0_dpms_test(db);
            dcn_otg0_modeset_test(db, edid + 54, alt_dtd);
        }
    }
    dmub_dump_regs(db, "probe");
}

static void probe_gc_scratch(const void* data, uint32_t size) {
    bsp_amdgpu_ip_t gc;
    if(bsp_amdgpu_discovery_ip(data, size, 0, 11, 0, &gc) != 0 ||
            gc.base_count < 2) {
        printf("gpuinfo: GC base1 missing\n");
        return;
    }
    uint32_t reg = bsp_amdgpu_ip_reg_base(&gc, 1) + 0x4068u;
    uint32_t old = bsp_amdgpu_rreg(reg);
    bsp_amdgpu_wreg(reg, 0xa5a55a5au);
    __sync_synchronize();
    uint32_t got = bsp_amdgpu_rreg(reg);
    bsp_amdgpu_wreg(reg, old);
    __sync_synchronize();
    uint32_t restored = bsp_amdgpu_rreg(reg);
    printf("gpuinfo: GC scratch probe reg=%08x old=%08x wrote=a5a55a5a "
           "read=%08x restored=%08x\n",
            (unsigned)reg, (unsigned)old, (unsigned)got, (unsigned)restored);
}

static void smu_mailbox_query(const void* data, uint32_t size, int do_send,
        uint32_t req_msg, uint32_t req_arg) {
    bsp_amdgpu_ip_t mp1;
    if(bsp_amdgpu_discovery_ip(data, size, 0, 1, 0, &mp1) != 0 ||
            mp1.base_count == 0) {
        printf("gpuinfo: SMU MP1 block missing\n");
        return;
    }
    uint32_t b = bsp_amdgpu_ip_reg_base(&mp1, 0);
    uint32_t msg = b + 0x0282u;
    uint32_t arg = b + 0x0292u;
    uint32_t resp = b + 0x029au;
    printf("gpuinfo: SMU mailbox msg=%08x arg=%08x resp=%08x\n",
            (unsigned)bsp_amdgpu_rreg(msg),
            (unsigned)bsp_amdgpu_rreg(arg),
            (unsigned)bsp_amdgpu_rreg(resp));
    if(!do_send)
        return;
    bsp_amdgpu_wreg(resp, 0);
    bsp_amdgpu_wreg(arg, req_arg);
    bsp_amdgpu_wreg(msg, req_msg);
    uint32_t v = 0;
    int tries = 0;
    for(; tries < 2000; tries++) {
        v = bsp_amdgpu_rreg(resp);
        if(v != 0)
            break;
        usleep(1000);
    }
    printf("gpuinfo: SMU msg=%08x arg=%08x resp=%08x out=%08x tries=%d\n",
            (unsigned)req_msg, (unsigned)req_arg, (unsigned)v,
            (unsigned)bsp_amdgpu_rreg(arg), tries);
}

int main(int argc, char **argv) {
    static const struct { uint16_t id; const char *name; } blocks[] = {
        {11, "GC"}, {42, "SDMA0"}, {43, "SDMA1"}, {68, "SDMA2"}, {69, "SDMA3"},
        {34, "MMHUB"}, {35, "ATHUB"}, {108, "NBIF"}, {255, "MP0"}, {1, "MP1"}
    };
    int debug = 0;
    int scratch_probe = 0;
    int do_vram_probe = 0;
    int do_ringtest = 0;
    int do_toc = 0;
    int do_tmr = 0;
    int do_fw_load = 0;
    int do_sdma_test = 0;
    int do_compute_test = 0;
    int do_dcn_probe = 0;
    int do_dmub_load = 0;
    const char *toc_path = "/usr/lib/firmware/amdgpu/psp_14_0_1_toc.bin";
    int raw_write = 0;
    int raw_read = 0;
    uint32_t raw_reg = 0;
    uint32_t raw_val = 0;
    int smu_send = 0;
    uint32_t smu_msg = 0x2;
    uint32_t smu_arg = 0;
    const char* save_path = NULL;
    for(int i = 1; i < argc; i++) {
        if(strcmp(argv[i], "-d") == 0)
            debug = 1;
        else if(strcmp(argv[i], "-p") == 0)
            scratch_probe = 1;
        else if(strcmp(argv[i], "-v") == 0)
            do_vram_probe = 1;
        else if(strcmp(argv[i], "-P") == 0)
            do_ringtest = 1;
        else if(strcmp(argv[i], "-T") == 0) {
            do_ringtest = 1;
            do_toc = 1;
            if(i + 1 < argc && argv[i + 1][0] != '-')
                toc_path = argv[++i];
        }
        else if(strcmp(argv[i], "-S") == 0) {
            do_ringtest = 1;
            do_toc = 1;
            do_tmr = 1;
            if(i + 1 < argc && argv[i + 1][0] != '-')
                toc_path = argv[++i];
        }
        else if(strcmp(argv[i], "-F") == 0) {
            do_ringtest = 1;
            do_fw_load = 1;
        }
        else if(strcmp(argv[i], "-D") == 0) {
            do_ringtest = 1;
            do_sdma_test = 1;
        }
        else if(strcmp(argv[i], "-C") == 0) {
            do_ringtest = 1;
            do_compute_test = 1;
        }
        else if(strcmp(argv[i], "-L") == 0)
            do_dcn_probe = 1;
        else if(strcmp(argv[i], "-M") == 0)
            do_dmub_load = 1;
        else if(strcmp(argv[i], "-w") == 0 && i + 2 < argc) {
            raw_reg = (uint32_t)strtoul(argv[++i], NULL, 0);
            raw_val = (uint32_t)strtoul(argv[++i], NULL, 0);
            raw_write = 1;
        }
        else if(strcmp(argv[i], "-r") == 0 && i + 1 < argc) {
            raw_reg = (uint32_t)strtoul(argv[++i], NULL, 0);
            raw_read = 1;
        }
        else if(strcmp(argv[i], "-s") == 0)
            smu_send = 1;
        else if(strcmp(argv[i], "-m") == 0 && i + 1 < argc) {
            smu_msg = (uint32_t)strtoul(argv[++i], NULL, 0);
            smu_send = 1;
        }
        else if(strcmp(argv[i], "-a") == 0 && i + 1 < argc)
            smu_arg = (uint32_t)strtoul(argv[++i], NULL, 0);
        else if(save_path == NULL)
            save_path = argv[i];
    }

    if (bsp_amdgpu_init() != 0) {
        fprintf(stderr, "gpuinfo: GPU probe failed\n");
        return 1;
    }
    void *data = malloc(BSP_AMDGPU_DISCOVERY_MAX_SIZE);
    if (!data)
        return 1;
    int32_t size = bsp_amdgpu_read_discovery(data, BSP_AMDGPU_DISCOVERY_MAX_SIZE);
    if (size < 0) {
        fprintf(stderr, "gpuinfo: discovery read/validation failed\n");
        free(data);
        return 1;
    }
    printf("gpuinfo: validated %u discovery bytes; no acceleration initialized\n", (unsigned)size);
    for (uint32_t b = 0; b < sizeof(blocks) / sizeof(blocks[0]); b++) {
        for (uint8_t instance = 0; instance < 8; instance++) {
            bsp_amdgpu_ip_t ip;
            int32_t ret = bsp_amdgpu_discovery_ip(data, (uint32_t)size, 0,
                    blocks[b].id, instance, &ip);
            if (ret == -2)
                continue;
            if (ret != 0) {
                free(data);
                return 1;
            }
            printf("%s[%u] %u.%u.%u variant=%u subrev=%u bases=",
                    blocks[b].name, (unsigned)ip.instance, (unsigned)ip.major,
                    (unsigned)ip.minor, (unsigned)ip.revision,
                    (unsigned)ip.variant, (unsigned)ip.sub_revision);
            for (uint32_t j = 0; j < ip.base_count; j++)
                printf(" %08x", (unsigned)bsp_amdgpu_ip_reg_base(&ip, j));
            printf("\n");
        }
    }
    if(raw_write) {
        bsp_amdgpu_wreg(raw_reg, raw_val);
        __sync_synchronize();
        printf("gpuinfo: W[%08x]=%08x -> R=%08x\n",
                (unsigned)raw_reg, (unsigned)raw_val,
                (unsigned)bsp_amdgpu_rreg(raw_reg));
    }
    if(raw_read)
        printf("gpuinfo: R[%08x]=%08x\n", (unsigned)raw_reg,
                (unsigned)bsp_amdgpu_rreg(raw_reg));
    if(scratch_probe)
        probe_gc_scratch(data, (uint32_t)size);
    if(do_vram_probe)
        vram_probe();
    if(do_dcn_probe)
        probe_dcn(data, (uint32_t)size);
    if(do_dmub_load)
        probe_dmub_fw(data, (uint32_t)size, 1);
    if(do_ringtest)
        psp_ringtest(data, (uint32_t)size, do_toc, do_tmr, do_fw_load,
                do_sdma_test, do_compute_test, toc_path);
    if(debug) {
        dump_gc_info(data, (uint32_t)size);
        dump_ip_regs(data, (uint32_t)size);
        smu_mailbox_query(data, (uint32_t)size, smu_send, smu_msg, smu_arg);
    }
    int result = 0;
    if (save_path != NULL) {
        FILE *file = fopen(save_path, "wb");
        if (!file) {
            result = 1;
        } else {
            if (fwrite(data, 1, (size_t)size, file) != (size_t)size)
                result = 1;
            if (fclose(file) != 0)
                result = 1;
        }
        if (result)
            fprintf(stderr, "gpuinfo: cannot save discovery\n");
    }
    free(data);
    return result;
}
