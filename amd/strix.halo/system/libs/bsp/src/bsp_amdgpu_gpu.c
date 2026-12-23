#include <bsp/bsp_amdgpu_gpu.h>
#include <bsp/bsp_amdgpu.h>
#include <ewoksys/syscall.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <fcntl.h>
#include <unistd.h>
#include <stdlib.h>
#include <sys/shm.h>
#include <ewoksys/shm.h>
#include <time.h>
#include "copy_rect_gfx1151.h"

/* Embedded gfx1151 clear kernel (clang -x cl -mcpu=gfx1151 -O2):
 * __kernel void fill32(__global uint *out, uint n, uint value) {
 *   uint i = workgroup_id_x * 64 + workitem_id_x;
 *   if (i < n) out[i] = value;
 * }
 * ABI: 25 dwords entry, wave32, local size 64, kernarg {u64 out; u32 n; u32 value}. */
static const uint32_t _fill32_code[] = {
    0xf4040100u, 0xf8000008u, 0xd6460000u, 0x04010c02u, 0xbe82007eu, 0xbf89fc07u,
    0xbf870001u, 0x7d980004u, 0xbfa5000fu, 0xf4040000u, 0xf8000000u, 0xca100080u,
    0x01020005u, 0xbf8700a1u, 0xd73c0000u, 0x02020082u, 0xbf89fc07u, 0xd7006a00u,
    0x02020000u, 0xbf870001u, 0xd5207c01u, 0x01aa0201u, 0xdc6a0000u, 0x007c0200u,
    0xbfb00000u
};
#define FILL32_RSRC1 0xe0af0000u
#define FILL32_RSRC2 0x00000084u
#define FILL32_RSRC3 0x00000010u
static const uint32_t _add3_code[] = {
    0xf40000c0u, 0xf8000018u, 0xd6460000u, 0x04010c02u, 0xbe82007eu, 0xbf89fc07u,
    0xbf870001u, 0x7d980003u, 0xbfa5001fu, 0xf4080100u, 0xf8000000u, 0x7e020280u,
    0xf4040000u, 0xf8000010u, 0xbf8700a1u, 0xd73c0000u, 0x02020082u, 0xbf89fc07u,
    0xd7006a02u, 0x02020004u, 0xbf8700a1u, 0xd5207c03u, 0x01aa0205u, 0xd7006a04u,
    0x02020006u, 0xd5207c05u, 0x01aa0207u, 0xdc520000u, 0x027c0002u, 0xdc520000u,
    0x037c0004u, 0xd7006a00u, 0x02020000u, 0xbf870001u, 0xd5207c01u, 0x01aa0201u,
    0xbf8903f7u, 0x4a040503u, 0xdc6a0000u, 0x007c0200u, 0xbfb00000u
};
#define ADD3_RSRC1 0xe0af0000u
#define ADD3_RSRC2 0x00000084u
#define ADD3_RSRC3 0x00000020u

#define GPU_VRAM_VA       0x8201000000ULL
#define PSP_VRAM_OFF      0x1E000000ULL
#define PSP_RING_OFF      0x000000ULL
#define PSP_CMD_OFF       0x001000ULL
#define PSP_FENCE_OFF     0x002000ULL
#define PSP_FWPRI_OFF     0x100000ULL
#define PSP_VRAM_SIZE     0x01000000ULL
#define PSP_GPU_BASE      0x8000000000ULL
#define PSP_RING_SIZE     0x1000U
#define PSP_MBOX_READY    0x80000000U
#define PSP_MBOX_MASK     0x8000ffffU

#define GCVM_GART_OFF     0x400000ULL
/* The dummy PTE target must not sit inside the enlarged GART table or the
 * dynamic shader window (0x700000..0x900000). */
#define GCVM_DUMMY_OFF    0x900000ULL
/* 2 MiB of 8-byte PTEs = 1 GiB of GART VA.  The 512 MiB default forced the
 * 0.74 GiB model to remap weights every token. */
#define GCVM_GART_SIZE    0x00200000U
#define GCVM_GART_START   0x7fff00000000ULL
#define GCVM_GART_END     0x7fff3fffffffULL
#define GCVM_PTE_FLAGS    (1ULL | (1ULL << 2) | (1ULL << 4) | (1ULL << 5) | \
                           (1ULL << 6) | (3ULL << 48))
#define GCVM_PTE_SYS_FLAGS (GCVM_PTE_FLAGS | (1ULL << 1))
#define GCVM_PTE_VRAM_FLAGS (1ULL | (1ULL << 4) | (1ULL << 5) | \
                           (1ULL << 6) | (3ULL << 48))
/* GPUVM PTE fragment field: page granularity is 4 KiB << frag. */
#define GCVM_PTE_FRAG(x) (((uint64_t)(x) & 0x1fULL) << 7)

#define COMP_KIQ_RING_OFF 0x600000ULL
#define COMP_KIQ_MQD_OFF  0x610000ULL
#define COMP_KIQ_EOP_OFF  0x611000ULL
#define COMP_KIQ_RPTR_OFF 0x612000ULL
#define COMP_KIQ_WPTR_OFF 0x612100ULL
#define COMP_RING_OFF     0x620000ULL
#define COMP_MQD_OFF      0x630000ULL
#define COMP_EOP_OFF      0x631000ULL
#define COMP_RPTR_OFF     0x632000ULL
#define COMP_WPTR_OFF     0x632100ULL
#define COMP_FENCE_OFF    0x633000ULL
#define MES_RING_OFF      0x640000ULL
#define MES_MQD_OFF       0x650000ULL
#define MES_EOP_OFF       0x651000ULL
#define MES_RPTR_OFF      0x652000ULL
#define MES_WPTR_OFF      0x652100ULL
#define MES_CTX_OFF       0x653000ULL
#define MES_STATUS_OFF    0x653100ULL
#define MES_APIFENCE_OFF  0x653200ULL
#define MES_RES1_OFF      0x660000ULL
#define MES_QSTATUS_OFF   0x653300ULL
#define RLC_CSB_OFF       0x670000ULL
#define MES_WB_WPTR       0x000u
#define MES_WB_RPTR       0x040u
#define MES_WB_EOP        0x200u
#define MES_WB_FENCE      0xa00u
#define MES_WB_SCHCTX     0xa40u
#define MES_WB_QSTATFENCE 0xa80u
#define MES_WB_APIFENCE   0xac0u
#define MES_WB_QSTATUS    0xb00u
#define COMP_SHADER_OFF   0x6a0000ULL
#define COMP_ADD3_OFF     0x6a0400ULL
#define COMP_COPY_OFF     0x6a0800ULL
#define COMP_KARG_OFF     0x6a1000ULL
/* Every dispatch gets its own kernarg slot: a staged dispatch is written
 * while the previous kernel may still be reading its own arguments.  64 slots
 * of 512 bytes fit between the single-slot area and the dynamic shader
 * window. */
#define KARG_SLOT_BYTES   512u
#define KARG_SLOT_MAX     256u
#define DYN_SHADER_OFF    0x700000ULL
#define DYN_SHADER_SLOT   0x40000ULL
#define DYN_SHADER_SLOTS  8u
#define CP_RING_SIZE      0x8000U
#define MES_RING_SIZE     0x8000U
#define MES_EOP_SIZE      2048U
#define MES_DOORBELL_0    0x00Bu
#define MES_DOORBELL_1    0x00Cu
#define MEC_DOORBELL_0    0x003u

#define MQD_CP_MQD_BASE_ADDR_LO 0x80u
#define MQD_CP_MQD_BASE_ADDR_HI 0x81u
#define MQD_CP_HQD_ACTIVE 0x82u
#define MQD_CP_HQD_VMID 0x83u
#define MQD_CP_HQD_PERSISTENT_STATE 0x84u
#define MQD_CP_HQD_PIPE_PRIORITY 0x85u
#define MQD_CP_HQD_QUEUE_PRIORITY 0x86u
#define MQD_CP_HQD_QUANTUM 0x87u
#define MQD_CP_HQD_PQ_BASE_LO 0x88u
#define MQD_CP_HQD_PQ_BASE_HI 0x89u
#define MQD_CP_HQD_PQ_RPTR 0x8au
#define MQD_CP_HQD_PQ_RPTR_REPORT_ADDR_LO 0x8bu
#define MQD_CP_HQD_PQ_RPTR_REPORT_ADDR_HI 0x8cu
#define MQD_CP_HQD_PQ_WPTR_POLL_ADDR_LO 0x8du
#define MQD_CP_HQD_PQ_WPTR_POLL_ADDR_HI 0x8eu
#define MQD_CP_HQD_PQ_DOORBELL_CONTROL 0x8fu
#define MQD_CP_HQD_PQ_CONTROL 0x91u
#define MQD_CP_HQD_IB_CONTROL 0x95u
#define MQD_CP_HQD_IQ_TIMER 0x96u
#define MQD_CP_MQD_CONTROL 0xa2u
#define MQD_CP_HQD_EOP_BASE_ADDR_LO 0xa5u
#define MQD_CP_HQD_EOP_BASE_ADDR_HI 0xa6u
#define MQD_CP_HQD_EOP_CONTROL 0xa7u

static volatile uint8_t *_vram;
static uint32_t _mp0;
static uint32_t _gc0, _gc1;
static int _state;
static uint64_t _shader_mc, _add3_shader_mc, _copy_shader_mc, _karg_mc, _fence_mc;
static uint32_t _ring_wptr;
static uint32_t _fence_seq;
static uint64_t _fb_mc_base, _vram_pa_off;
static uint8_t _disc[64 * 1024];
static volatile uint8_t *_wb_va;
static uint64_t _wb_gva;
static volatile uint32_t *_comp_ring;
static uint32_t _mes_query_seq;
static int _wb_sid, _comp_ring_sid, _comp_mqd_sid;
static const uint32_t *_dyn_src;
static uint32_t _dyn_words, _dyn_slot, _dyn_next_slot;
static uint32_t _dyn_rsrc1, _dyn_rsrc2, _dyn_rsrc3;
static uint64_t _dyn_shader_mc;
/* Persistent per-kernel code cache: alternating kernels in one token made
 * the old single-entry cache copy every dispatch's machine code into VRAM.
 * The whole gfx1151 image is ~200 KiB, so one immutable slot per kernel
 * fits in the 2 MiB dynamic-shader window. */
#define DYN_CODE_MAX 80u
#define DYN_CODE_WORDS (DYN_SHADER_SLOT * DYN_SHADER_SLOTS / 4u)
struct dyn_code_entry { const uint32_t *src; uint32_t words; uint64_t mc; };
static struct dyn_code_entry _dyn_code[DYN_CODE_MAX];
static uint32_t _dyn_code_n;
static uint32_t _dyn_code_used; /* bytes */
static volatile int _init_lock;
static volatile int _gpu_lock;

/* The LLM image has ~150 distinct tensors.  A 64-entry cache thrashed the
 * PTE cache on every layer, so size it for the whole model plus scratch. */
#define GART_CACHE_MAX 512u
#define GART_HINT_BUCKETS 1024u
#define GART_FIRST_PAGE 0x100u
struct gart_entry {
    uint64_t phy;
    uint32_t pages;
    uint32_t slot;
    uint64_t gva;
    uint64_t lru;
    uint32_t pin;
    uint8_t vram;
    uint8_t frag;
    uint8_t used;
};
static struct gart_entry _gart_cache[GART_CACHE_MAX];
static uint32_t _gart_map_hint[GART_HINT_BUCKETS];
static uint32_t _gart_unmap_hint[GART_HINT_BUCKETS];
static inline uint32_t gart_hint_slot(uint64_t key) {
    key ^= key >> 33;
    key *= 0xff51afd7ed558ccdULL;
    key ^= key >> 33;
    return (uint32_t)key & (GART_HINT_BUCKETS - 1u);
}
static uint8_t _gart_bits[((GCVM_GART_SIZE / 8u) + 7u) / 8u];
static uint64_t _gart_lru_seq;

static uint32_t psp_reg(uint32_t off) {
    return bsp_amdgpu_rreg(_mp0 + off);
}
static void psp_wreg(uint32_t off, uint32_t v) {
    bsp_amdgpu_wreg(_mp0 + off, v);
}
static uint32_t get32(const volatile uint8_t *p, uint32_t off) {
    return p[off] | ((uint32_t)p[off + 1] << 8) |
           ((uint32_t)p[off + 2] << 16) | ((uint32_t)p[off + 3] << 24);
}
static void put32(volatile uint8_t *p, uint32_t off, uint32_t v) {
    p[off] = (uint8_t)v;
    p[off + 1] = (uint8_t)(v >> 8);
    p[off + 2] = (uint8_t)(v >> 16);
    p[off + 3] = (uint8_t)(v >> 24);
}
static int wait_mbox(uint32_t off, uint32_t mask, uint32_t want,
        int timeout_ms) {
    for(int i = 0; i < timeout_ms; i++) {
        if((psp_reg(off) & mask) == want)
            return 0;
        usleep(1000);
    }
    return -1;
}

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
static void gc_grbm_select(uint32_t me, uint32_t pipe, uint32_t queue,
        uint32_t vmid) {
    uint32_t v = (pipe & 3u) | ((me & 3u) << 2) | ((vmid & 0xfu) << 4) |
                 ((queue & 7u) << 8);
    bsp_amdgpu_wreg(_gc1 + 0x0900u, v);
    __sync_synchronize();
}

static void vram_write_buf(volatile uint8_t *dst, const uint8_t *src,
        uint32_t len) {
    uint32_t i = 0;
    while(i + 4 <= len) {
        uint32_t v;
        memcpy(&v, src + i, 4);
        *(volatile uint32_t *)(dst + i) = v;
        i += 4;
    }
    while(i < len) {
        dst[i] = src[i];
        i++;
    }
}

static int read_into_vram(const char *path, uint32_t offset, uint32_t len,
        volatile uint8_t *dst, uint32_t capacity, uint32_t *out_total) {
    int fd = open(path, O_RDONLY);
    if(fd < 0)
        return -1;
    if(offset > 0) {
        if(lseek(fd, (off_t)offset, SEEK_SET) != (off_t)offset) {
            /* fallback skip for a stream without seek */
            uint8_t skipbuf[1024];
            uint32_t left = offset;
            while(left > 0) {
                uint32_t want = left < sizeof(skipbuf) ? left : sizeof(skipbuf);
                if(read(fd, skipbuf, want) != (int32_t)want) {
                    close(fd);
                    return -1;
                }
                left -= want;
            }
        }
    }
    uint8_t *buf = (uint8_t *)malloc(65536);
    if(buf == NULL) {
        close(fd);
        return -1;
    }
    uint32_t maxlen = (out_total != NULL && len == 0) ? capacity : len;
    uint32_t done = 0;
    while(done < maxlen) {
        uint32_t want = maxlen - done;
        if(want > 65536)
            want = 65536;
        ssize_t got = read(fd, buf, want);
        if(got <= 0)
            break;
        vram_write_buf(dst + done, buf, (uint32_t)got);
        done += (uint32_t)got;
    }
    free(buf);
    close(fd);
    if(done == 0)
        return -1;
    if(out_total != NULL)
        *out_total = done;
    return (len != 0 && done != len) ? -1 : 0;
}

static int read_file_toc(const char *path, volatile uint8_t *dst,
        uint32_t capacity, uint32_t *out_size) {
    return read_into_vram(path, 0, 0, dst, capacity, out_size);
}

static int copy_file_range(const char *path, uint32_t offset, uint32_t len,
        volatile uint8_t *dst) {
    return read_into_vram(path, offset, len, dst, len, NULL);
}

static int gmc_gart_prepare(const void *data, uint32_t size,
        uint32_t *out_mmhub1, uint64_t *out_fb_base, uint64_t *out_fb_end,
        uint64_t *out_gart_pa, uint64_t *out_dummy_pa) {
    bsp_amdgpu_ip_t mmhub;
    if(bsp_amdgpu_discovery_ip(data, size, 0, 34, 0, &mmhub) != 0 ||
            mmhub.base_count < 2)
        return -1;
    uint32_t mmhub1 = bsp_amdgpu_ip_reg_base(&mmhub, 1);
    uint64_t fb_base = (uint64_t)(bsp_amdgpu_rreg(mmhub1 + 0x9ecu) &
            0xffffffu) << 24;
    uint64_t vram_bytes = (uint64_t)bsp_amdgpu_vram_mb() << 20;
    uint64_t fb_end = fb_base + vram_bytes - 1;
    if(vram_bytes == 0) {
        uint32_t top = bsp_amdgpu_rreg(mmhub1 + 0x9edu) & 0xffffffu;
        fb_end = ((uint64_t)top << 24) + (1ULL << 24) - 1;
    }
    uint64_t vram_off = (uint64_t)(bsp_amdgpu_rreg(mmhub1 + 0x9d7u) &
            0xffffffu) << 24;
    uint64_t gart_mc = PSP_GPU_BASE + PSP_VRAM_OFF + GCVM_GART_OFF;
    uint64_t dummy_mc = PSP_GPU_BASE + PSP_VRAM_OFF + GCVM_DUMMY_OFF;
    uint64_t gart_pa = gart_mc - fb_base + vram_off;
    uint64_t dummy_pa = dummy_mc - fb_base + vram_off;
    volatile uint64_t *gart = (volatile uint64_t *)
            (_vram + GCVM_GART_OFF);
    for(uint32_t i = 0; i < GCVM_GART_SIZE / 8; i++)
        gart[i] = (dummy_pa & ~0xfffULL) | GCVM_PTE_FLAGS;
    volatile uint8_t *dummy = _vram + GCVM_DUMMY_OFF;
    for(uint32_t i = 0; i < 4096; i++)
        dummy[i] = 0;
    __sync_synchronize();
    _fb_mc_base = fb_base;
    _vram_pa_off = vram_off;
    *out_mmhub1 = mmhub1;
    *out_fb_base = fb_base;
    *out_fb_end = fb_end;
    *out_gart_pa = gart_pa;
    *out_dummy_pa = dummy_pa;
    return 0;
}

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
    (void)sem_ok;
    (void)ack_ok;
    return 0;
}

static int psp_ring_create(void) {
    volatile uint8_t *ring = _vram + PSP_RING_OFF;
    for(uint32_t i = 0; i < PSP_RING_SIZE; i++)
        ring[i] = 0;
    if(wait_mbox(0x80u, PSP_MBOX_MASK, PSP_MBOX_READY, 2000) != 0)
        return -1;
    uint64_t mc = PSP_GPU_BASE + PSP_VRAM_OFF + PSP_RING_OFF;
    psp_wreg(0x85u, (uint32_t)mc);
    psp_wreg(0x86u, (uint32_t)(mc >> 32));
    psp_wreg(0x87u, PSP_RING_SIZE);
    __sync_synchronize();
    psp_wreg(0x80u, 0x00020000u);
    __sync_synchronize();
    return wait_mbox(0x80u, PSP_MBOX_MASK, PSP_MBOX_READY, 5000);
}

static int psp_ring_submit(uint32_t fence_value) {
    volatile uint8_t *ring = _vram + PSP_RING_OFF;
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
    put32(frame, 0, (uint32_t)cmd_mc);
    put32(frame, 4, (uint32_t)(cmd_mc >> 32));
    put32(frame, 8, 1024);
    put32(frame, 12, (uint32_t)fence_mc);
    put32(frame, 16, (uint32_t)(fence_mc >> 32));
    put32(frame, 20, fence_value);
    __sync_synchronize();
    wptr = (wptr + 64u / 4u) % ring_dw;
    psp_wreg(0x83u, wptr);
    __sync_synchronize();
    return 0;
}

static int psp_wait_fence(uint32_t fence_value, int timeout_ms) {
    volatile uint8_t *fence = _vram + PSP_FENCE_OFF;
    for(int i = 0; i < timeout_ms; i++) {
        if(get32(fence, 0) == fence_value)
            return 0;
        usleep(1000);
    }
    return -1;
}

static int psp_submit_simple(uint32_t cmd_id, const uint8_t *payload,
        uint32_t payload_len, uint32_t *resp_status) {
    volatile uint8_t *cmd = _vram + PSP_CMD_OFF;
    volatile uint8_t *fence = _vram + PSP_FENCE_OFF;
    for(uint32_t i = 0; i < 1024; i++)
        cmd[i] = 0;
    for(uint32_t i = 0; i < 16; i++)
        fence[i] = 0;
    put32(cmd, 0, 1024);
    put32(cmd, 4, 1);
    put32(cmd, 8, cmd_id);
    for(uint32_t i = 0; i < payload_len; i++)
        cmd[28 + i] = payload[i];
    __sync_synchronize();
    if(psp_ring_submit(1) != 0)
        return -1;
    int ret = psp_wait_fence(1, 5000);
    uint32_t status = get32(cmd, 864);
    if(resp_status)
        *resp_status = status;
    return (ret == 0 && status == 0) ? 0 : -1;
}

struct fw_piece {
    const char *file;
    uint32_t offset;
    uint32_t size;
    uint32_t type;
};

static int psp_load_ip_fw(const struct fw_piece *p) {
    volatile uint8_t *fw = _vram + PSP_FWPRI_OFF;
    char path[160];
    snprintf(path, sizeof(path), "/usr/lib/firmware/amdgpu/%s", p->file);
    if(copy_file_range(path, p->offset, p->size, fw) != 0)
        return -1;
    __sync_synchronize();
    uint64_t mc = PSP_GPU_BASE + PSP_VRAM_OFF + PSP_FWPRI_OFF;
    uint8_t payload[16];
    for(uint32_t i = 0; i < 4; i++) {
        payload[i] = (uint8_t)(mc >> (i * 8));
        payload[4 + i] = (uint8_t)(mc >> (32 + i * 8));
        payload[8 + i] = (uint8_t)(p->size >> (i * 8));
        payload[12 + i] = (uint8_t)(p->type >> (i * 8));
    }
    return psp_submit_simple(0x06u, payload, sizeof(payload), NULL);
}

static int psp_load_firmware(const void *data, uint32_t size) {
    (void)data;
    (void)size;
    static const struct fw_piece pieces[] = {
        {"sdma_6_1_1.bin", 0x100, 0x4400, 71},
        {"sdma_6_1_1.bin", 0x4500, 0x4200, 72},
        {"gc_11_5_1_pfp.bin", 0x100, 0x40400, 2},
        {"gc_11_5_1_me.bin", 0x100, 0x40400, 1},
        {"gc_11_5_1_mec.bin", 0x100, 0x41300, 4},
        {"gc_11_5_1_mes_2.bin", 0x100, 0x1eca0, 33},
        {"gc_11_5_1_mes_2.bin", 0x1eda0, 0x20000, 34},
        {"gc_11_5_1_mes1.bin", 0x100, 0x1a1f0, 81},
        {"gc_11_5_1_mes1.bin", 0x1a2f0, 0x20000, 82},
        {"gc_11_5_1_imu.bin", 0x100, 0x10200, 68},
        {"gc_11_5_1_imu.bin", 0x10300, 0x10200, 69},
        {"gc_11_5_1_rlc.bin", 0x6300, 0xa00, 20},
        {"gc_11_5_1_rlc.bin", 0x6d00, 0x6210, 21},
        {"gc_11_5_1_rlc.bin", 0xcf10, 0x10200, 26},
        {"gc_11_5_1_rlc.bin", 0x1d110, 0x8200, 48},
        {"gc_11_5_1_rlc.bin", 0x25310, 0x2200, 25},
        {"gc_11_5_1_rlc.bin", 0x100, 0x6200, 8},
    };
    for(uint32_t i = 0; i < sizeof(pieces) / sizeof(pieces[0]); i++) {
        if(psp_load_ip_fw(&pieces[i]) != 0)
            return -1;
    }
    uint32_t status = 0;
    if(psp_submit_simple(0x21u, NULL, 0, &status) != 0)
        return -1;
    return 0;
}

static int psp_load_toc_cmd(const void *data, uint32_t dsize) {
    volatile uint8_t *fw = _vram + PSP_FWPRI_OFF;
    uint32_t fw_size = 0;
    const char *path = "/usr/lib/firmware/amdgpu/psp_14_0_1_toc.bin";
    if(read_file_toc(path, fw, 1024 * 1024, &fw_size) != 0)
        return -1;
    __sync_synchronize();
    uint32_t total = get32(fw, 0);
    uint32_t payload_off = get32(fw, 24);
    uint32_t payload_size = get32(fw, 20);
    if(total > 1024 * 1024 || payload_off > total ||
            payload_size > total - payload_off)
        return -1;
    for(uint32_t i = 0; i < payload_size; i++)
        fw[i] = fw[payload_off + i];
    __sync_synchronize();
    volatile uint8_t *cmd = _vram + PSP_CMD_OFF;
    volatile uint8_t *fence = _vram + PSP_FENCE_OFF;
    for(uint32_t i = 0; i < 1024; i++)
        cmd[i] = 0;
    for(uint32_t i = 0; i < 16; i++)
        fence[i] = 0;
    uint64_t mc = PSP_GPU_BASE + PSP_VRAM_OFF + PSP_FWPRI_OFF;
    put32(cmd, 0, 1024);
    put32(cmd, 4, 1);
    put32(cmd, 8, 0x20u);
    put32(cmd, 28, (uint32_t)mc);
    put32(cmd, 32, (uint32_t)(mc >> 32));
    put32(cmd, 36, payload_size);
    __sync_synchronize();
    if(psp_ring_submit(1) != 0)
        return -1;
    int ret = psp_wait_fence(1, 5000);
    if(ret != 0 || get32(cmd, 864) != 0)
        return -1;
    uint32_t tmr_size = get32(cmd, 880);
    if(tmr_size == 0 || tmr_size > 0x0e000000u)
        return -1;
    bsp_amdgpu_ip_t mmhub;
    if(bsp_amdgpu_discovery_ip(data, dsize, 0, 34, 0, &mmhub) != 0 ||
            mmhub.base_count < 2)
        return -1;
    uint32_t mb = bsp_amdgpu_ip_reg_base(&mmhub, 1);
    uint64_t fb_base = (uint64_t)(bsp_amdgpu_rreg(mb + 0x9ecu) &
            0xffffffu) << 24;
    uint64_t fb_offset = (uint64_t)(bsp_amdgpu_rreg(mb + 0x9d7u) &
            0xffffffu) << 24;
    uint64_t tmr_mc = 0x8010000000ULL;
    uint64_t tmr_pa = (tmr_mc >= fb_base) ? tmr_mc - fb_base + fb_offset : 0;
    if(tmr_pa == 0 || (tmr_pa & 4095u) != 0)
        return -1;
    for(uint32_t i = 0; i < 1024; i++)
        cmd[i] = 0;
    for(uint32_t i = 0; i < 16; i++)
        fence[i] = 0;
    put32(cmd, 0, 1024);
    put32(cmd, 4, 1);
    put32(cmd, 8, 0x05u);
    put32(cmd, 28, (uint32_t)tmr_mc);
    put32(cmd, 32, (uint32_t)(tmr_mc >> 32));
    put32(cmd, 36, tmr_size);
    put32(cmd, 40, 2);
    put32(cmd, 44, (uint32_t)tmr_pa);
    put32(cmd, 48, (uint32_t)(tmr_pa >> 32));
    __sync_synchronize();
    if(psp_ring_submit(1) != 0)
        return -1;
    ret = psp_wait_fence(1, 5000);
    return (ret == 0 && get32(cmd, 864) == 0) ? 0 : -1;
}

static uint32_t smu_cmd(uint32_t mp1b, uint32_t msg, uint32_t arg) {
    bsp_amdgpu_wreg(mp1b + 0x029au, 0);
    __sync_synchronize();
    bsp_amdgpu_wreg(mp1b + 0x0292u, arg);
    bsp_amdgpu_wreg(mp1b + 0x0282u, msg);
    __sync_synchronize();
    uint32_t resp = 0;
    for(int t = 0; t < 2000; t++) {
        resp = bsp_amdgpu_rreg(mp1b + 0x029au);
        if(resp != 0)
            break;
        usleep(10);
    }
    return resp;
}

static int gfx_wake(const void *data, uint32_t size) {
    bsp_amdgpu_ip_t mp1, gc;
    if(bsp_amdgpu_discovery_ip(data, size, 0, 1, 0, &mp1) != 0 ||
            mp1.base_count == 0 ||
            bsp_amdgpu_discovery_ip(data, size, 0, 11, 0, &gc) != 0 ||
            gc.base_count < 2)
        return -1;
    uint32_t mp1b = bsp_amdgpu_ip_reg_base(&mp1, 0);
    uint32_t gc1 = bsp_amdgpu_ip_reg_base(&gc, 1);
    uint32_t reset = bsp_amdgpu_rreg(gc1 + 0x40bcu);
    if((reset & 0x1fu) == 0x1fu)
        return 0;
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
    return (resp[0] != 0 && resp[1] != 0 && awake) ? 0 : -1;
}

static int gfxhub_init(const void *data, uint32_t size) {
    uint32_t mmhub1;
    uint64_t fb_base, fb_end, gart_pa, dummy_pa;
    if(gmc_gart_prepare(data, size, &mmhub1, &fb_base, &fb_end,
            &gart_pa, &dummy_pa) != 0)
        return -1;
    uint64_t gart_start = GCVM_GART_START;
    uint64_t gart_end = GCVM_GART_END;
    uint64_t pdb = gart_pa | 1ULL;
    bsp_amdgpu_wreg(_gc0 + 0x16f7u, (uint32_t)pdb);
    bsp_amdgpu_wreg(_gc0 + 0x16f8u, (uint32_t)(pdb >> 32));
    bsp_amdgpu_wreg(_gc0 + 0x1717u, (uint32_t)(gart_start >> 12));
    bsp_amdgpu_wreg(_gc0 + 0x1718u, (uint32_t)(gart_start >> 44));
    bsp_amdgpu_wreg(_gc0 + 0x1737u, (uint32_t)(gart_end >> 12));
    bsp_amdgpu_wreg(_gc0 + 0x1738u, (uint32_t)(gart_end >> 44));
    bsp_amdgpu_wreg(_gc0 + 0x1680u, 0);
    bsp_amdgpu_wreg(_gc0 + 0x167fu, 0xffffffu);
    bsp_amdgpu_wreg(_gc0 + 0x167eu, 0);
    uint64_t agp_start = 0xffffffffffffULL;
    uint64_t agp_end = 0;
    uint64_t ap_low = fb_base < agp_start ? fb_base : agp_start;
    uint64_t ap_high = fb_end > agp_end ? fb_end : agp_end;
    bsp_amdgpu_wreg(_gc0 + 0x1681u, (uint32_t)(ap_low >> 18));
    bsp_amdgpu_wreg(_gc0 + 0x1682u, (uint32_t)(ap_high >> 18));
    uint64_t ppn = dummy_pa >> 12;
    bsp_amdgpu_wreg(_gc0 + 0x15a8u, (uint32_t)ppn);
    bsp_amdgpu_wreg(_gc0 + 0x15a9u, (uint32_t)(ppn >> 32));
    bsp_amdgpu_wreg(_gc0 + 0x15cfu, (uint32_t)ppn);
    bsp_amdgpu_wreg(_gc0 + 0x15d0u, (uint32_t)(ppn >> 32));
    bsp_amdgpu_wreg(_gc0 + 0x15c9u, bsp_amdgpu_rreg(_gc0 + 0x15c9u) |
            0x00040000u);
    uint32_t tmp = bsp_amdgpu_rreg(_gc0 + 0x15c0u);
    tmp = (tmp & ~0x3e00000u) | (1u << 19);
    tmp |= (1u << 11);
    tmp &= ~((1u << 1) | (1u << 8) | (1u << 18));
    tmp |= 1u;
    bsp_amdgpu_wreg(_gc0 + 0x15c0u, tmp);
    tmp = bsp_amdgpu_rreg(_gc0 + 0x15c1u);
    tmp |= 3u;
    bsp_amdgpu_wreg(_gc0 + 0x15c1u, tmp);
    tmp = (0x80100007u & ~0x3fu & ~0x000f8000u) | 9u | (6u << 15);
    bsp_amdgpu_wreg(_gc0 + 0x15c2u, tmp);
    bsp_amdgpu_wreg(_gc0 + 0x15d8u, 0x00000001u);
    bsp_amdgpu_wreg(_gc0 + 0x15deu, 0x00003fe0u);
    tmp = bsp_amdgpu_rreg(_gc0 + 0x1683u);
    tmp |= 1u;
    tmp = (tmp & ~0x18u) | (3u << 3);
    tmp &= ~0x20u;
    tmp |= 0x40u;
    tmp &= ~0x780u;
    tmp = (tmp & ~0x3800u) | (3u << 11);
    bsp_amdgpu_wreg(_gc0 + 0x1683u, tmp);
    tmp = bsp_amdgpu_rreg(_gc0 + 0x168cu);
    tmp = (tmp & ~0x86u) | 1u;
    bsp_amdgpu_wreg(_gc0 + 0x168cu, tmp);
    bsp_amdgpu_wreg(_gc0 + 0x15d2u, 0xffffffffu);
    bsp_amdgpu_wreg(_gc0 + 0x15d3u, 0xfu);
    bsp_amdgpu_wreg(_gc0 + 0x15d4u, 0);
    bsp_amdgpu_wreg(_gc0 + 0x15d5u, 0);
    bsp_amdgpu_wreg(_gc0 + 0x15d6u, 0);
    bsp_amdgpu_wreg(_gc0 + 0x15d7u, 0);
    for(uint32_t i = 0; i < 15; i++) {
        tmp = bsp_amdgpu_rreg(_gc0 + 0x168du + i);
        tmp &= ~0x007fffffu;
        tmp |= 1u | (3u << 1) | 0x00555400u;
        bsp_amdgpu_wreg(_gc0 + 0x168du + i, tmp);
        bsp_amdgpu_wreg(_gc0 + 0x1719u + i * 2u, 0);
        bsp_amdgpu_wreg(_gc0 + 0x171au + i * 2u, 0);
        bsp_amdgpu_wreg(_gc0 + 0x1739u + i * 2u, 0xffffffffu);
        bsp_amdgpu_wreg(_gc0 + 0x173au + i * 2u, 0xfu);
    }
    for(uint32_t i = 0; i < 18; i++) {
        bsp_amdgpu_wreg(_gc0 + 0x16d3u + i * 2u, 0xffffffffu);
        bsp_amdgpu_wreg(_gc0 + 0x16d4u + i * 2u, 0x1fu);
    }
    tmp = bsp_amdgpu_rreg(_gc0 + 0x1e1fu);
    tmp |= 0x8000u;
    bsp_amdgpu_wreg(_gc0 + 0x1e1fu, tmp);
    tmp = bsp_amdgpu_rreg(_gc0 + 0x15c8u);
    tmp |= 0x00001ffcu;
    tmp &= ~0xc0000000u;
    bsp_amdgpu_wreg(_gc0 + 0x15c8u, tmp);
    uint32_t inv_req = 1u | 0x00f80000u;
    bsp_amdgpu_wreg(_gc0 + 0x16c0u, inv_req);
    for(int i = 0; i < 100000; i++) {
        if(bsp_amdgpu_rreg(_gc0 + 0x16d2u) & 1u)
            break;
    }
    return 0;
}

static int mes_enable(void) {
    static const char *paths[2] = {
        "/usr/lib/firmware/amdgpu/gc_11_5_1_mes_2.bin",
        "/usr/lib/firmware/amdgpu/gc_11_5_1_mes1.bin"
    };
    uint64_t starts[2] = {0, 0};
    volatile uint8_t hdr[0x48];
    for(uint32_t p = 0; p < 2; p++) {
        for(uint32_t i = 0; i < sizeof(hdr); i++)
            hdr[i] = 0;
        if(copy_file_range(paths[p], 0, sizeof(hdr), hdr) != 0)
            return -1;
        starts[p] = (uint64_t)get32(hdr, 0x38) |
                    ((uint64_t)get32(hdr, 0x3c) << 32);
    }
    uint32_t cntl = bsp_amdgpu_rreg(_gc1 + 0x2807u);
    cntl |= (1u << 16) | (1u << 17);
    bsp_amdgpu_wreg(_gc1 + 0x2807u, cntl);
    __sync_synchronize();
    usleep(1000);
    for(uint32_t p = 0; p < 2; p++) {
        gc_grbm_select(3, p, 0, 0);
        uint64_t addr = starts[p] >> 2;
        bsp_amdgpu_wreg(_gc1 + 0x2800u, (uint32_t)addr);
        bsp_amdgpu_wreg(_gc1 + 0x289du, (uint32_t)(addr >> 32));
        __sync_synchronize();
    }
    gc_grbm_select(0, 0, 0, 0);
    bsp_amdgpu_wreg(_gc1 + 0x2807u, (1u << 26) | (1u << 27));
    __sync_synchronize();
    usleep(1000);
    uint32_t ver[2] = {0, 0};
    for(uint32_t p = 0; p < 2; p++) {
        gc_grbm_select(3, p, 0, 0);
        ver[p] = bsp_amdgpu_rreg(_gc1 + 0x2849u);
    }
    gc_grbm_select(0, 0, 0, 0);
    printf("amdgpu-runtime: mes gp3=%08x/%08x mec=%08x "
           "start=%llx/%llx cntl=%08x\n",
            (unsigned)ver[0], (unsigned)ver[1],
            (unsigned)bsp_amdgpu_rreg(_gc1 + 0x0802u),
            (unsigned long long)starts[0],
            (unsigned long long)starts[1],
            (unsigned)bsp_amdgpu_rreg(_gc1 + 0x2807u));
    return (ver[0] != 0 || ver[1] != 0) ? 0 : -1;
}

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
    eopc = field_set(eopc, 0x3fu, 0,
            order_base_2(MES_EOP_SIZE / 4u) - 1u);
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
    mqd[MQD_CP_HQD_PQ_WPTR_POLL_ADDR_LO] =
            (uint32_t)(wptr_mc & 0xfffffff8ULL);
    mqd[MQD_CP_HQD_PQ_WPTR_POLL_ADDR_HI] =
            (uint32_t)((wptr_mc >> 32) & 0xffffu);
    uint32_t pqc = 0x00308509u;
    pqc = field_set(pqc, 0x3fu, 0,
            order_base_2(queue_size / 4u) - 1u);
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

static void kiq_program_hqd(volatile uint32_t *mqd, uint64_t mqd_mc,
        uint64_t ring_mc, uint64_t rptr_mc, uint64_t wptr_mc,
        uint64_t eop_mc, uint32_t queue_size, uint32_t doorbell_index) {
    compute_mqd_init(mqd, mqd_mc, ring_mc, rptr_mc, wptr_mc, eop_mc,
            queue_size, doorbell_index, 1);
    gc_grbm_select(3, 1, 0, 0);
    uint32_t v = bsp_amdgpu_rreg(_gc0 + 0x1facu);
    v = field_set(v, 0xfu, 0, 0);
    bsp_amdgpu_wreg(_gc0 + 0x1facu, v);
    v = bsp_amdgpu_rreg(_gc0 + 0x1fb8u);
    v = field_set(v, 0x40000000u, 30, 0);
    bsp_amdgpu_wreg(_gc0 + 0x1fb8u, v);
    bsp_amdgpu_wreg(_gc0 + 0x1fa9u, mqd[MQD_CP_MQD_BASE_ADDR_LO]);
    bsp_amdgpu_wreg(_gc0 + 0x1faau, mqd[MQD_CP_MQD_BASE_ADDR_HI]);
    bsp_amdgpu_wreg(_gc0 + 0x1fcbu, 0);
    bsp_amdgpu_wreg(_gc0 + 0x1fceu, mqd[MQD_CP_HQD_EOP_BASE_ADDR_LO]);
    bsp_amdgpu_wreg(_gc0 + 0x1fcfu, mqd[MQD_CP_HQD_EOP_BASE_ADDR_HI]);
    bsp_amdgpu_wreg(_gc0 + 0x1fd0u, mqd[MQD_CP_HQD_EOP_CONTROL]);
    bsp_amdgpu_wreg(_gc0 + 0x1fb1u, mqd[MQD_CP_HQD_PQ_BASE_LO]);
    bsp_amdgpu_wreg(_gc0 + 0x1fb2u, mqd[MQD_CP_HQD_PQ_BASE_HI]);
    bsp_amdgpu_wreg(_gc0 + 0x1fb4u,
            mqd[MQD_CP_HQD_PQ_RPTR_REPORT_ADDR_LO]);
    bsp_amdgpu_wreg(_gc0 + 0x1fb5u,
            mqd[MQD_CP_HQD_PQ_RPTR_REPORT_ADDR_HI]);
    bsp_amdgpu_wreg(_gc0 + 0x1fbau, mqd[MQD_CP_HQD_PQ_CONTROL]);
    bsp_amdgpu_wreg(_gc0 + 0x1fb6u,
            mqd[MQD_CP_HQD_PQ_WPTR_POLL_ADDR_LO]);
    bsp_amdgpu_wreg(_gc0 + 0x1fb7u,
            mqd[MQD_CP_HQD_PQ_WPTR_POLL_ADDR_HI]);
    bsp_amdgpu_wreg(_gc0 + 0x1fb8u,
            mqd[MQD_CP_HQD_PQ_DOORBELL_CONTROL]);
    bsp_amdgpu_wreg(_gc0 + 0x1fadu, mqd[MQD_CP_HQD_PERSISTENT_STATE]);
    bsp_amdgpu_wreg(_gc0 + 0x1fb3u, 0);
    bsp_amdgpu_wreg(_gc0 + 0x1fdfu, 0);
    bsp_amdgpu_wreg(_gc0 + 0x1fe0u, 0);
    bsp_amdgpu_wreg(_gc0 + 0x1fabu, mqd[MQD_CP_HQD_ACTIVE]);
    uint32_t pqstat = bsp_amdgpu_rreg(_gc0 + 0x1e58u);
    pqstat |= (1u << 1);
    bsp_amdgpu_wreg(_gc0 + 0x1e58u, pqstat);
    uint32_t poll = bsp_amdgpu_rreg(_gc0 + 0x1e23u);
    poll &= ~0x80000000u;
    bsp_amdgpu_wreg(_gc0 + 0x1e23u, poll);
    gc_grbm_select(0, 0, 0, 0);
    __sync_synchronize();
}

static void cp_wptr_write(uint32_t me, uint32_t pipe, uint32_t wptr) {
    gc_grbm_select(me, pipe, 0, 0);
    bsp_amdgpu_wreg(_gc0 + 0x1fdfu, wptr);
    bsp_amdgpu_wreg(_gc0 + 0x1fe0u, 0);
    /* readback forces posted WPTR write completion before deselect */
    (void)bsp_amdgpu_rreg(_gc0 + 0x1fdfu);
    __sync_synchronize();
    gc_grbm_select(0, 0, 0, 0);
    __sync_synchronize();
}

static void cp_wptr_write_fast(uint32_t wptr) {
    gc_grbm_select(1, 0, 0, 0);
    bsp_amdgpu_wreg(_gc0 + 0x1fdfu, wptr);
    bsp_amdgpu_wreg(_gc0 + 0x1fe0u, 0);
    __sync_synchronize();
}

static uint32_t emit_sh_regs(volatile uint32_t *ring, uint32_t pos,
        uint32_t reg, const uint32_t *vals, uint32_t n) {
    ring[pos++] = 0xC0000000u | (0x76u << 8) | (n << 16);
    ring[pos++] = _gc0 + reg - 0x2c00u;
    for(uint32_t i = 0; i < n; i++)
        ring[pos++] = vals[i];
    return pos;
}
static uint32_t emit_sh1(volatile uint32_t *ring, uint32_t pos,
        uint32_t reg, uint32_t val) {
    return emit_sh_regs(ring, pos, reg, &val, 1);
}
static uint32_t emit_cache_flush(volatile uint32_t *ring, uint32_t pos) {
    ring[pos++] = 0xC0000000u | (0x58u << 8) | (6u << 16);
    ring[pos++] = 0;
    ring[pos++] = 0xffffffffu;
    ring[pos++] = 0x00ffffffu;
    ring[pos++] = 0;
    ring[pos++] = 0;
    ring[pos++] = 0x0000000Au;
    ring[pos++] = 0x000003A1u;
    return pos;
}
static int sh_eq(const uint32_t *a, const uint32_t *b, int n) {
    for (int i = 0; i < n; i++) if (a[i] != b[i]) return 0;
    return 1;
}
static uint32_t emit_compute_state_l(volatile uint32_t *ring, uint32_t pos,
        uint64_t shader_mc, uint32_t rsrc1, uint32_t rsrc2, uint32_t rsrc3,
        uint64_t karg_mc, uint32_t lx, uint32_t ly, uint32_t lz) {
    static uint32_t c_pgm[2], c_rsrc[2], c_rsrc3, c_nt[3], c_ud[2];
    static int have_pgm, have_rsrc, have_rsrc3, have_const, have_nt, have_ud;
    uint64_t src = shader_mc >> 8;
    uint32_t pgm[2] = { (uint32_t)src, (uint32_t)(src >> 32) };
    if (!have_pgm || !sh_eq(pgm, c_pgm, 2)) {
        pos = emit_sh_regs(ring, pos, 0x1bacu, pgm, 2);
        c_pgm[0] = pgm[0]; c_pgm[1] = pgm[1]; have_pgm = 1;
    }
    uint32_t rsrc[2] = { rsrc1, rsrc2 };
    if (!have_rsrc || !sh_eq(rsrc, c_rsrc, 2)) {
        pos = emit_sh_regs(ring, pos, 0x1bb2u, rsrc, 2);
        c_rsrc[0] = rsrc[0]; c_rsrc[1] = rsrc[1]; have_rsrc = 1;
    }
    if (!have_rsrc3 || c_rsrc3 != rsrc3) {
        pos = emit_sh1(ring, pos, 0x1bc8u, rsrc3);
        c_rsrc3 = rsrc3; have_rsrc3 = 1;
    }
    if (!have_const) {
        pos = emit_sh1(ring, pos, 0x1bb5u, 0);
        pos = emit_sh1(ring, pos, 0x1bb4u, 0);
        uint32_t start[3] = { 0, 0, 0 };
        pos = emit_sh_regs(ring, pos, 0x1ba4u, start, 3);
        uint32_t se[5] = { 0xffffffffu, 0xffffffffu, 0, 0xffffffffu,
                           0xffffffffu };
        pos = emit_sh_regs(ring, pos, 0x1bb6u, se, 5);
        have_const = 1;
    }
    uint32_t nt[3] = { lx, ly, lz };
    if (!have_nt || !sh_eq(nt, c_nt, 3)) {
        pos = emit_sh_regs(ring, pos, 0x1ba7u, nt, 3);
        c_nt[0] = nt[0]; c_nt[1] = nt[1]; c_nt[2] = nt[2]; have_nt = 1;
    }
    uint32_t ud[2] = { (uint32_t)karg_mc, (uint32_t)(karg_mc >> 32) };
    if (!have_ud || !sh_eq(ud, c_ud, 2)) {
        pos = emit_sh_regs(ring, pos, 0x1be0u, ud, 2);
        c_ud[0] = ud[0]; c_ud[1] = ud[1]; have_ud = 1;
    }
    return pos;
}
static uint32_t emit_compute_state(volatile uint32_t *ring, uint32_t pos,
        uint64_t shader_mc, uint32_t rsrc1, uint32_t rsrc2, uint32_t rsrc3) {
    return emit_compute_state_l(ring, pos, shader_mc, rsrc1, rsrc2, rsrc3,
            _karg_mc, 64, 1, 1);
}
static uint32_t emit_fill_state(volatile uint32_t *ring, uint32_t pos) {
    return emit_compute_state(ring, pos, _shader_mc,
            FILL32_RSRC1, FILL32_RSRC2, FILL32_RSRC3);
}
static uint32_t emit_add3_state(volatile uint32_t *ring, uint32_t pos) {
    return emit_compute_state(ring, pos, _add3_shader_mc,
            ADD3_RSRC1, ADD3_RSRC2, ADD3_RSRC3);
}
static uint32_t emit_copy_rect_state(volatile uint32_t *ring, uint32_t pos) {
    return emit_compute_state(ring, pos, _copy_shader_mc,
            COPY_RECT_RSRC1, COPY_RECT_RSRC2, COPY_RECT_RSRC3);
}
static uint32_t emit_dispatch(volatile uint32_t *ring, uint32_t pos,
        uint32_t groups) {
    ring[pos++] = 0xC0031502u;
    ring[pos++] = groups;
    ring[pos++] = 1;
    ring[pos++] = 1;
    ring[pos++] = 0x0000A045u;
    return pos;
}
static uint32_t emit_dispatch_xy(volatile uint32_t *ring, uint32_t pos,
        uint32_t groups_x, uint32_t groups_y) {
    ring[pos++] = 0xC0031502u;
    ring[pos++] = groups_x;
    ring[pos++] = groups_y;
    ring[pos++] = 1;
    ring[pos++] = 0x0000A045u;
    return pos;
}
static uint32_t emit_dispatch_xyz(volatile uint32_t *ring, uint32_t pos,
        uint32_t groups_x, uint32_t groups_y, uint32_t groups_z) {
    ring[pos++] = 0xC0031502u;
    ring[pos++] = groups_x;
    ring[pos++] = groups_y;
    ring[pos++] = groups_z;
    ring[pos++] = 0x0000A045u;
    return pos;
}
static uint32_t emit_wait_fence(volatile uint32_t *ring, uint32_t pos,
        uint32_t value) {
    (void)value;
    /* CS_PARTIAL_FLUSH joins the preceding compute dispatch at the CP
     * without a host-visible fence round trip. */
    ring[pos++] = 0xC0004600u;
    ring[pos++] = 0x80000407u;
    return pos;
}
static uint32_t emit_release_fence(volatile uint32_t *ring, uint32_t pos,
        uint32_t value) {
    ring[pos++] = 0xC0000000u | (0x49u << 8) | (6u << 16);
    ring[pos++] = 0x2fu | (6u << 8);
    ring[pos++] = (1u << 29) | (3u << 24);
    ring[pos++] = (uint32_t)_fence_mc;
    ring[pos++] = (uint32_t)(_fence_mc >> 32);
    ring[pos++] = value;
    ring[pos++] = 0;
    ring[pos++] = 0;
    return pos;
}

static bool gart_is_vram(uint64_t phy) {
    uint64_t fb_base = bsp_amdgpu_fb_aperture_base();
    uint64_t vram_bytes = (uint64_t)bsp_amdgpu_vram_mb() << 20;
    if(fb_base != 0 && phy >= fb_base &&
            (vram_bytes == 0 || phy - fb_base < vram_bytes))
        return true;
    if(_fb_mc_base != 0 && phy >= _fb_mc_base &&
            (vram_bytes == 0 || phy - _fb_mc_base < vram_bytes))
        return true;
    return false;
}

/* A VRAM range can arrive either as a BAR0 CPU physical address (UEFI GOP
 * framebuffer, fbinfo->phy_base) or as a GPU MC address. Translate both to
 * the system-physical address the GART PTE expects. The two addresses only
 * coincide when firmware places BAR0 at the VRAM GPU MC base; on large-RAM
 * configs BIOS relocates BAR0, so subtracting GPU base from a BAR address
 * yields a bogus PTE target and hangs GPU work. */
static uint64_t gart_vram_page_base(uint64_t base) {
    uint64_t fb_base = bsp_amdgpu_fb_aperture_base();
    uint64_t vram_bytes = (uint64_t)bsp_amdgpu_vram_mb() << 20;
    if(fb_base != 0 && base >= fb_base &&
            (vram_bytes == 0 || base - fb_base < vram_bytes))
        return _vram_pa_off + (base - fb_base);
    if(_fb_mc_base != 0 && base >= _fb_mc_base)
        return _vram_pa_off + (base - _fb_mc_base);
    return base;
}

static inline int gart_bit_get(uint32_t p) {
    return (_gart_bits[p >> 3] >> (p & 7u)) & 1u;
}
static inline void gart_bit_set(uint32_t p) {
    _gart_bits[p >> 3] |= (uint8_t)(1u << (p & 7u));
}
static inline void gart_bit_clr(uint32_t p) {
    _gart_bits[p >> 3] &= (uint8_t)~(1u << (p & 7u));
}
static uint32_t gart_fragment(void) {
    static int frag = -1;
    if(frag < 0) {
        const char *e = getenv("GART_FRAG");
        /* 64 KiB fragments keep the 0.74 GiB model inside the L1 TLB;
         * GART_FRAG=0 restores the 4 KiB mapping for comparison. */
        frag = e ? atoi(e) : 4;
        if(frag < 0 || frag > 9)
            frag = 4;
    }
    return (uint32_t)frag;
}

static int gart_alloc_pages(uint32_t pages, uint32_t align_pages,
        uint32_t* out_slot) {
    uint32_t total = GCVM_GART_SIZE / 8u;
    for(uint32_t i = GART_FIRST_PAGE; i < total; i++) {
        if(align_pages > 1u)
            i = (i + align_pages - 1u) & ~(align_pages - 1u);
        if(i >= total || pages > total - i)
            break;
        uint32_t j = 0;
        while(j < pages && !gart_bit_get(i + j))
            j++;
        if(j == pages) {
            for(uint32_t k = 0; k < pages; k++)
                gart_bit_set(i + k);
            *out_slot = i;
            return 0;
        }
        i += j;
    }
    return -1;
}
static void gart_free_entry(struct gart_entry* e) {
    for(uint32_t j = 0; j < e->pages; j++)
        gart_bit_clr(e->slot + j);
    e->used = 0;
    e->pin = 0;
}
static struct gart_entry* gart_evict_one(void) {
    struct gart_entry* best = NULL;
    for(uint32_t i = 0; i < GART_CACHE_MAX; i++) {
        struct gart_entry* e = &_gart_cache[i];
        if(!e->used || e->pin != 0)
            continue;
        if(best == NULL || e->lru < best->lru)
            best = e;
    }
    if(best != NULL)
        gart_free_entry(best);
    return best;
}
static uint64_t gart_map_phys_flags(uint64_t phy, uint32_t bytes, bool vram) {
    uint32_t frag = gart_fragment();
    uint32_t frag_pages = 1u << frag;
    uint64_t frag_mask = (uint64_t)frag_pages * 4096ULL - 1ULL;
    uint64_t base = phy & ~0xfffULL;
    uint32_t pages = ((phy & 0xfffULL) + bytes + 4095u) >> 12;
    if(frag != 0) {
        base = phy & ~frag_mask;
        uint64_t end = (phy + bytes + frag_mask) & ~frag_mask;
        pages = (uint32_t)((end - base) >> 12);
    }
    if(pages == 0)
        return 0;
    uint64_t map_key = base | (uint64_t)(vram ? 1u : 0u) |
            ((uint64_t)frag << 1);
    uint32_t map_bucket = gart_hint_slot(map_key);
    uint32_t hint = _gart_map_hint[map_bucket];
    if(hint != 0) {
        uint32_t i = hint - 1u;
        if(i < GART_CACHE_MAX) {
            struct gart_entry* e = &_gart_cache[i];
            if(e->used && e->phy == base && e->vram == (uint8_t)vram &&
                    e->frag == (uint8_t)frag && e->pages >= pages) {
                e->lru = ++_gart_lru_seq;
                e->pin++;
                return e->gva + (phy - base);
            }
        }
    }
    for(uint32_t i = 0; i < GART_CACHE_MAX; i++) {
        struct gart_entry* e = &_gart_cache[i];
        if(e->used && e->phy == base && e->vram == (uint8_t)vram &&
                e->frag == (uint8_t)frag && e->pages >= pages) {
            _gart_map_hint[map_bucket] = i + 1u;
            e->lru = ++_gart_lru_seq;
            e->pin++;
            return e->gva + (phy - base);
        }
    }
    struct gart_entry* ent = NULL;
    for(uint32_t i = 0; i < GART_CACHE_MAX; i++) {
        if(!_gart_cache[i].used) {
            ent = &_gart_cache[i];
            break;
        }
    }
    if(ent == NULL) {
        ent = gart_evict_one();
        if(ent == NULL)
            return 0;
    }
    uint32_t slot = 0;
    while(gart_alloc_pages(pages, frag_pages, &slot) != 0) {
        if(gart_evict_one() == NULL)
            return 0;
    }
    uint64_t gva = GCVM_GART_START + (uint64_t)slot * 4096ULL;
    ent->phy = base;
    ent->pages = pages;
    ent->slot = slot;
    ent->gva = gva;
    ent->lru = ++_gart_lru_seq;
    ent->pin = 1;
    ent->vram = (uint8_t)vram;
    ent->frag = (uint8_t)frag;
    ent->used = 1;
    uint32_t ent_idx = (uint32_t)(ent - _gart_cache);
    _gart_map_hint[map_bucket] = ent_idx + 1u;
    _gart_unmap_hint[gart_hint_slot(gva)] = ent_idx + 1u;
    volatile uint64_t *gart = (volatile uint64_t *)
            (_vram + GCVM_GART_OFF);
    uint64_t flags = vram ? GCVM_PTE_VRAM_FLAGS : GCVM_PTE_SYS_FLAGS;
    if(frag != 0)
        flags |= GCVM_PTE_FRAG(frag);
    uint64_t page_base = vram ? gart_vram_page_base(base) : base;
    for(uint32_t i = 0; i < pages; i++)
        gart[slot + i] = (page_base + (uint64_t)i * 4096ULL) | flags;
    __sync_synchronize();
    uint32_t inv_req = 1u | 0x00f80000u;
    bsp_amdgpu_wreg(_gc0 + 0x16c0u, inv_req);
    for(int i = 0; i < 100000; i++) {
        if(bsp_amdgpu_rreg(_gc0 + 0x16d2u) & 1u)
            break;
    }
    return gva + (phy - base);
}
static void gart_unmap_phys(uint64_t gva) {
    if(gva == 0)
        return;
    uint32_t bucket = gart_hint_slot(gva);
    uint32_t hint = _gart_unmap_hint[bucket];
    if(hint != 0) {
        uint32_t i = hint - 1u;
        if(i < GART_CACHE_MAX) {
            struct gart_entry* e = &_gart_cache[i];
            if(e->used && gva >= e->gva &&
                    gva < e->gva + (uint64_t)e->pages * 4096ULL) {
                if(e->pin > 0)
                    e->pin--;
                return;
            }
        }
    }
    for(uint32_t i = 0; i < GART_CACHE_MAX; i++) {
        struct gart_entry* e = &_gart_cache[i];
        if(!e->used)
            continue;
        if(gva >= e->gva && gva < e->gva + (uint64_t)e->pages * 4096ULL) {
            _gart_unmap_hint[bucket] = i + 1u;
            if(e->pin > 0)
                e->pin--;
            return;
        }
    }
}
static uint64_t gart_map_phys(uint64_t phy, uint32_t bytes) {
    return gart_map_phys_flags(phy, bytes, gart_is_vram(phy));
}

static const uint32_t rlc_csb_words[240] = { 0xc0004a00u, 0x20000000u, 0xc0012800u, 0x80000000u, 0x80000000u, 0xc0d76900u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x40004000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00150055u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x80000000u, 0x40004000u, 0x0000ffffu, 0x00000000u, 0x40004000u, 0x00000000u, 0x40004000u, 0x00000000u, 0x40004000u, 0x00000000u, 0x40004000u, 0xaa99aaaau, 0x00000000u, 0xffffffffu, 0xffffffffu, 0x80000000u, 0x40004000u, 0x00000000u, 0x00000000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x80000000u, 0x40004000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x00000000u, 0x00000000u, 0x00000000u, 0xc1106900u, 0x000000d8u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u };


static void put64_dw(volatile uint32_t *p, uint32_t idx, uint64_t v) {
    p[idx] = (uint32_t)v;
    p[idx + 1u] = (uint32_t)(v >> 32);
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

static int mes_submit(uint32_t *mes_wptr, const volatile uint32_t *pkt) {
    volatile uint32_t *ring =
            (volatile uint32_t *)(_vram + MES_RING_OFF);
    volatile uint64_t *api_fence =
            (volatile uint64_t *)(_wb_va + MES_WB_APIFENCE);
    volatile uint64_t *qstatus =
            (volatile uint64_t *)(_wb_va + MES_WB_QSTATUS);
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
    put64_dw(qpkt, 2, _wb_gva + MES_WB_QSTATUS);
    put64_dw(qpkt, 4, seq);
    for(uint32_t i = 0; i < 64u; i++) {
        uint32_t pos = (*mes_wptr + 64u + i) &
                ((MES_RING_SIZE / 4u) - 1u);
        ring[pos] = qpkt[i];
    }
    *mes_wptr = (*mes_wptr + 128u) & ((MES_RING_SIZE / 4u) - 1u);
    __sync_synchronize();
    *(volatile uint64_t *)(_vram + MES_WPTR_OFF) = (uint64_t)*mes_wptr;
    __sync_synchronize();
    cp_wptr_write(3, 0, *mes_wptr);
    for(int i = 0; i < 2200; i++) {
        if(*api_fence != 0 && *qstatus == seq)
            return 1;
        usleep(1000);
    }
    return 0;
}

static void gc_early_init(void) {
    volatile uint8_t *base = _vram;
    bsp_amdgpu_wreg(_gc0 + 0x13deu, 0x00000343u);
    bsp_amdgpu_wreg(_gc0 + 0x1e4eu, 7u);
    bsp_amdgpu_wreg(_gc0 + 0x1debu, 1u);
    for(uint32_t vmid = 0; vmid < 16u; vmid++) {
        gc_grbm_select(0, 0, 0, vmid);
        bsp_amdgpu_wreg(_gc1 + 0x09e4u, 0x0000c00cu);
        if(vmid != 0)
            bsp_amdgpu_wreg(_gc1 + 0x09e3u, 0x00010002u);
    }
    gc_grbm_select(0, 0, 0, 0);
    for(uint32_t vmid = 1; vmid < 16u; vmid++) {
        bsp_amdgpu_wreg(_gc0 + 0x20a0u + vmid * 2u, 0);
        bsp_amdgpu_wreg(_gc0 + 0x20a1u + vmid * 2u, 0);
        bsp_amdgpu_wreg(_gc0 + 0x20c0u + vmid, 0);
        bsp_amdgpu_wreg(_gc0 + 0x20d0u + vmid, 0);
    }
    (void)base;
    __sync_synchronize();
}

static void rlc_init_level(void) {
    volatile uint8_t *base = _vram;
    volatile uint32_t *csb = (volatile uint32_t *)(base + RLC_CSB_OFF);
    for(uint32_t i = 0; i < 240u; i++)
        csb[i] = rlc_csb_words[i];
    __sync_synchronize();
    uint64_t csb_mc = comp_mc(RLC_CSB_OFF);
    bsp_amdgpu_wreg(_gc1 + 0x987u, (uint32_t)csb_mc);
    bsp_amdgpu_wreg(_gc1 + 0x988u, (uint32_t)(csb_mc >> 32));
    bsp_amdgpu_wreg(_gc1 + 0x989u, 0x3c0u);
    uint32_t srm = bsp_amdgpu_rreg(_gc1 + 0x4c80u);
    srm |= 3u;
    bsp_amdgpu_wreg(_gc1 + 0x4c80u, srm);
    uint32_t cntl = bsp_amdgpu_rreg(_gc1 + 0x4c00u);
    cntl |= 1u;
    bsp_amdgpu_wreg(_gc1 + 0x4c00u, cntl);
    __sync_synchronize();
    usleep(100);
}

static int setup_queues(const void *data, uint32_t size) {
    volatile uint8_t *base = _vram;
    volatile uint32_t *kiq_ring =
            (volatile uint32_t *)(base + COMP_KIQ_RING_OFF);
    volatile uint32_t *kiq_mqd =
            (volatile uint32_t *)(base + COMP_KIQ_MQD_OFF);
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
    kiq_program_hqd(kiq_mqd, comp_mc(COMP_KIQ_MQD_OFF),
            comp_mc(COMP_KIQ_RING_OFF), comp_mc(COMP_KIQ_RPTR_OFF),
            comp_mc(COMP_KIQ_WPTR_OFF), comp_mc(COMP_KIQ_EOP_OFF),
            CP_RING_SIZE, kiq_db);

    uint32_t scratch = _gc1 + 0x2040u;
    bsp_amdgpu_wreg(scratch, 0xCAFEDEADu);
    __sync_synchronize();
    kiq_ring[0] = 0xC0033700u;
    kiq_ring[1] = 0x00010000u;
    kiq_ring[2] = scratch;
    kiq_ring[3] = 0;
    kiq_ring[4] = 0xDEADBEEFu;
    __sync_synchronize();
    cp_wptr_write(3, 1, 5);
    int kiq_ok = 0;
    for(int i = 0; i < 2000; i++) {
        if(bsp_amdgpu_rreg(scratch) == 0xDEADBEEFu) {
            kiq_ok = 1;
            break;
        }
        if((i % 50) == 49)
            cp_wptr_write(3, 1, 5);
        usleep(1000);
    }
    if(!kiq_ok) {
        printf("amdgpu-runtime: kiq timeout scratch=%08x\n",
                (unsigned)bsp_amdgpu_rreg(scratch));
        return -1;
    }

    void *wb_va_raw = NULL;
    uint64_t wb_phy = 0;
    if(shm_alloc_phys(4096, &_wb_sid, &wb_va_raw, &wb_phy) != 0) {
        printf("amdgpu-runtime: wb shm failed\n");
        return -1;
    }
    _wb_va = (volatile uint8_t *)wb_va_raw;
    _wb_gva = gart_map_phys(wb_phy, 4096);
    if(_wb_gva == 0) {
        printf("amdgpu-runtime: wb gart map failed\n");
        return -1;
    }
    for(uint32_t i = 0; i < 4096u; i++)
        _wb_va[i] = 0;

    void *ring_va_raw = NULL;
    uint64_t ring_phy = 0;
    if(shm_alloc_phys(CP_RING_SIZE, &_comp_ring_sid, &ring_va_raw,
            &ring_phy) != 0) {
        printf("amdgpu-runtime: comp ring shm failed\n");
        return -1;
    }
    _comp_ring = (volatile uint32_t *)ring_va_raw;
    uint64_t comp_ring_gva = gart_map_phys(ring_phy, CP_RING_SIZE);
    if(comp_ring_gva == 0) {
        printf("amdgpu-runtime: comp ring gart map failed\n");
        return -1;
    }
    for(uint32_t i = 0; i < CP_RING_SIZE / 4u; i++)
        _comp_ring[i] = 0;
    uint32_t kiq_p = 5;

    volatile uint32_t *mes_ring =
            (volatile uint32_t *)(base + MES_RING_OFF);
    volatile uint32_t *mes_mqd =
            (volatile uint32_t *)(base + MES_MQD_OFF);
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
    cp_wptr_write(3, 1, kiq_p);
    int mes_map_ok = 0;
    for(int i = 0; i < 2000; i++) {
        if(bsp_amdgpu_rreg(scratch) == 0x4D455300u) {
            mes_map_ok = 1;
            break;
        }
        usleep(1000);
    }
    if(!mes_map_ok) {
        printf("amdgpu-runtime: MES scheduler map failed\n");
        return -1;
    }

    uint32_t mes_wptr = 0;
    uint32_t mes_pkt[64];
    for(uint32_t i = 0; i < 64u; i++)
        mes_pkt[i] = 0;
    mes_pkt[0] = 0x00040001u; /* SET_HW_RSRC */
    mes_pkt[1] = 0x0000ff00u;
    mes_pkt[2] = 0x0000ff00u;
    mes_pkt[3] = 0x1000u;
    mes_pkt[4] = 0;
    for(uint32_t i = 0; i < 4u; i++)
        mes_pkt[5u + i] = 0xcu;
    mes_pkt[13] = 0x00000002u;
    mes_pkt[15] = 0xfcu;
    for(uint32_t i = 0; i < 5u; i++)
        mes_pkt[17u + i] = 0x800u + i * 2u;
    put64_dw(mes_pkt, 22, _wb_gva + MES_WB_SCHCTX);
    put64_dw(mes_pkt, 24, _wb_gva + MES_WB_QSTATFENCE);
    bsp_amdgpu_ip_t gc_ip, mmhub_ip, oss_ip;
    int have_gc = bsp_amdgpu_discovery_ip(data, size, 0, 11, 0,
            &gc_ip) == 0;
    int have_mmhub = bsp_amdgpu_discovery_ip(data, size, 0, 34, 0,
            &mmhub_ip) == 0;
    int have_oss = bsp_amdgpu_discovery_ip(data, size, 0, 40, 0,
            &oss_ip) == 0;
    for(uint32_t i = 0; i < 5u; i++) {
        uint32_t gb = 0, mb = 0, ob = 0;
        if(have_gc && i < gc_ip.base_count)
            gb = bsp_amdgpu_ip_reg_base(&gc_ip, i);
        if(have_mmhub && i < mmhub_ip.base_count)
            mb = bsp_amdgpu_ip_reg_base(&mmhub_ip, i);
        if(have_oss && i < oss_ip.base_count)
            ob = bsp_amdgpu_ip_reg_base(&oss_ip, i);
        mes_pkt[26u + i] = gb;
        mes_pkt[34u + i] = mb;
        mes_pkt[42u + i] = ob;
    }
    put64_dw(mes_pkt, 50, _wb_gva + MES_WB_APIFENCE);
    put64_dw(mes_pkt, 52, 1u);
    mes_pkt[54] = 0x447u;
    mes_pkt[55] = 50u;
    if(!mes_submit(&mes_wptr, mes_pkt)) {
        printf("amdgpu-runtime: MES set_hw_rsrc failed\n");
        return -1;
    }

    for(uint32_t i = 0; i < 0x1000 / 4u; i++)
        ((volatile uint32_t *)(base + MES_RES1_OFF))[i] = 0;
    for(uint32_t i = 0; i < 64u; i++)
        mes_pkt[i] = 0;
    mes_pkt[0] = 0x00040131u; /* SET_HW_RSRC_1 */
    put64_dw(mes_pkt, 1, _wb_gva + MES_WB_APIFENCE);
    put64_dw(mes_pkt, 3, 1u);
    mes_pkt[7] = 1u;
    put64_dw(mes_pkt, 13, comp_mc(MES_RES1_OFF));
    if(!mes_submit(&mes_wptr, mes_pkt)) {
        printf("amdgpu-runtime: MES set_hw_rsrc_1 failed\n");
        return -1;
    }

    for(uint32_t i = 0; i < 64u; i++)
        mes_pkt[i] = 0;
    mes_pkt[0] = 0x000400b1u;
    put64_dw(mes_pkt, 2, _wb_gva + MES_WB_APIFENCE);
    put64_dw(mes_pkt, 4, 1u);
    if(!mes_submit(&mes_wptr, mes_pkt)) {
        printf("amdgpu-runtime: MES query_status failed\n");
        return -1;
    }

    for(uint32_t i = 0; i < 64u; i++)
        mes_pkt[i] = 0;
    mes_pkt[0] = 0x000400e1u;
    mes_pkt[1] = 8u;
    put64_dw(mes_pkt, 2, _wb_gva + MES_WB_APIFENCE);
    put64_dw(mes_pkt, 4, 1u);
    if(!mes_submit(&mes_wptr, mes_pkt)) {
        printf("amdgpu-runtime: MES change_config failed\n");
        return -1;
    }

    uint32_t mec_cntl = bsp_amdgpu_rreg(_gc1 + 0x0802u);
    mec_cntl &= ~(1u << 30);
    bsp_amdgpu_wreg(_gc1 + 0x0802u, mec_cntl);
    __sync_synchronize();
    usleep(1000);

    uint64_t comp_rptr_gva = _wb_gva + MES_WB_RPTR;
    uint64_t comp_wptr_gva = _wb_gva + MES_WB_WPTR;
    uint64_t comp_eop_gva = _wb_gva + MES_WB_EOP;
    uint64_t comp_fence_gva = _wb_gva + MES_WB_FENCE;
    uint64_t comp_fence_mc = comp_fence_gva;
    volatile uint32_t *comp_fence =
            (volatile uint32_t *)(_wb_va + MES_WB_FENCE);
    uint32_t comp_db = (uint32_t)MEC_DOORBELL_0 * 2u;
    for(uint32_t i = 0; i < CP_RING_SIZE / 4u; i++)
        _comp_ring[i] = 0;
    *(volatile uint64_t *)(_wb_va + MES_WB_WPTR) = 0;
    *(volatile uint32_t *)(_wb_va + MES_WB_RPTR) = 0;
    *(volatile uint32_t *)(_wb_va + MES_WB_FENCE) = 0;
    for(uint32_t i = 0; i < MES_EOP_SIZE / 4u; i++)
        ((volatile uint32_t *)(_wb_va + MES_WB_EOP))[i] = 0;
    __sync_synchronize();
    gc_grbm_select(1, 0, 0, 0);
    if(bsp_amdgpu_rreg(_gc0 + 0x1fabu) & 1u) {
        bsp_amdgpu_wreg(_gc0 + 0x1fc1u, 1);
        for(int i = 0; i < 10000; i++) {
            if(!(bsp_amdgpu_rreg(_gc0 + 0x1fabu) & 1u))
                break;
            usleep(10);
        }
        bsp_amdgpu_wreg(_gc0 + 0x1fc1u, 0);
    }
    bsp_amdgpu_wreg(_gc0 + 0x1fabu, 0);
    bsp_amdgpu_wreg(_gc0 + 0x1fdfu, 0);
    bsp_amdgpu_wreg(_gc0 + 0x1fe0u, 0);
    bsp_amdgpu_wreg(_gc0 + 0x1fb3u, 0);
    uint32_t cq_poll = bsp_amdgpu_rreg(_gc0 + 0x1e23u);
    cq_poll &= ~0x80000000u;
    bsp_amdgpu_wreg(_gc0 + 0x1e23u, cq_poll);
    gc_grbm_select(0, 0, 0, 0);
    __sync_synchronize();

    uint64_t cleaner_mc = comp_mc(MES_RES1_OFF) >> 8;
    int setres_ok = 0;
    uint32_t p = kiq_p;
    /* Known firmware quirk: the KIQ SET_RESOURCES scratch fence may stay 0,
     * while the following MES legacy ADD_QUEUE + dispatch work correctly.
     * Keep a short retry for hardware that does reply, but do not stall g2dd
     * startup for 8s (4 x 2s) on the common no-reply path. */
    for(int attempt = 0; attempt < 2 && !setres_ok; attempt++) {
        p = kiq_p;
        kiq_ring[p++] = 0xC006A000u;
        kiq_ring[p++] = 0x000A0000u;
        kiq_ring[p++] = 0xffffffffu;
        kiq_ring[p++] = 0xffffffffu;
        kiq_ring[p++] = (uint32_t)cleaner_mc;
        kiq_ring[p++] = (uint32_t)(cleaner_mc >> 32);
        kiq_ring[p++] = 0;
        kiq_ring[p++] = 0;
        kiq_ring[p++] = 0xC0033700u;
        kiq_ring[p++] = 0x00010000u;
        kiq_ring[p++] = scratch;
        kiq_ring[p++] = 0;
        kiq_ring[p++] = 0x5E750001u;
        kiq_p = p;
        __sync_synchronize();
        *(volatile uint64_t *)(base + COMP_KIQ_WPTR_OFF) = (uint64_t)p;
        bsp_amdgpu_wreg(scratch, 0xCAFEDEADu);
        __sync_synchronize();
        cp_wptr_write(3, 1, p);
        for(int i = 0; i < 100; i++) {
            if(bsp_amdgpu_rreg(scratch) == 0x5E750001u) {
                setres_ok = 1;
                break;
            }
            usleep(1000);
        }
    }
    printf("amdgpu-runtime: set_resources ok=%d p=%u\n",
            setres_ok, (unsigned)p);

    void *mqd_va_raw = NULL;
    uint64_t mqd_phy = 0;
    if(shm_alloc_phys(4096, &_comp_mqd_sid, &mqd_va_raw, &mqd_phy) != 0) {
        printf("amdgpu-runtime: mqd shm failed\n");
        return -1;
    }
    volatile uint32_t *comp_mqd = (volatile uint32_t *)mqd_va_raw;
    uint64_t comp_mqd_mc = gart_map_phys(mqd_phy, 4096);
    if(comp_mqd_mc == 0) {
        printf("amdgpu-runtime: mqd gart map failed\n");
        return -1;
    }
    for(uint32_t i = 0; i < 0x1000 / 4u; i++)
        comp_mqd[i] = 0;
    compute_mqd_init(comp_mqd, comp_mqd_mc, comp_ring_gva, comp_rptr_gva,
            comp_wptr_gva, comp_eop_gva, CP_RING_SIZE, comp_db, 0);

    for(uint32_t i = 0; i < 64u; i++)
        mes_pkt[i] = 0;
    mes_pkt[0] = 0x00040021u; /* ADD_QUEUE */
    mes_pkt[18] = comp_db;
    put64_dw(mes_pkt, 19, comp_mqd_mc);
    put64_dw(mes_pkt, 21, comp_wptr_gva);
    mes_pkt[27] = 1u;
    mes_pkt[36] = 0x2000u;
    put64_dw(mes_pkt, 37, _wb_gva + MES_WB_APIFENCE);
    put64_dw(mes_pkt, 39, 1u);
    mes_pkt[48] = 0u;
    mes_pkt[49] = 0u;
    int map_ok = mes_submit(&mes_wptr, mes_pkt);
    gc_grbm_select(1, 0, 0, 0);
    uint32_t c_active = bsp_amdgpu_rreg(_gc0 + 0x1fabu);
    gc_grbm_select(0, 0, 0, 0);
    if(!map_ok || !(c_active & 1u)) {
        printf("amdgpu-runtime: ADD_QUEUE failed map=%d active=%08x\n",
                map_ok, (unsigned)c_active);
        return -1;
    }

    _comp_ring[0] = 0xC0033700u;
    _comp_ring[1] = 0x00100500u;
    _comp_ring[2] = (uint32_t)comp_fence_mc;
    _comp_ring[3] = (uint32_t)(comp_fence_mc >> 32);
    _comp_ring[4] = 0x1234ABCDu;
    __sync_synchronize();
    int fence_ok = 0;
    for(int attempt = 0; attempt < 5 && !fence_ok; attempt++) {
        cp_wptr_write(1, 0, 5);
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
    if(!fence_ok) {
        printf("amdgpu-runtime: compute write timeout fence=%08x\n",
                (unsigned)*comp_fence);
        return -1;
    }

    volatile uint32_t *shader =
            (volatile uint32_t *)(base + COMP_SHADER_OFF);
    uint32_t code_words = sizeof(_fill32_code) / sizeof(uint32_t);
    for(uint32_t i = 0; i < code_words; i++)
        shader[i] = _fill32_code[i];
    for(uint32_t i = code_words; i < 64; i++)
        shader[i] = 0xBF9F0000u;
    volatile uint32_t *a3 = (volatile uint32_t *)(base + COMP_ADD3_OFF);
    uint32_t a3_words = sizeof(_add3_code) / sizeof(uint32_t);
    for(uint32_t i = 0; i < a3_words; i++)
        a3[i] = _add3_code[i];
    for(uint32_t i = a3_words; i < 64; i++)
        a3[i] = 0xBF9F0000u;
    volatile uint32_t *cr = (volatile uint32_t *)(base + COMP_COPY_OFF);
    uint32_t cr_words = sizeof(_copy_rect_code) / sizeof(uint32_t);
    for(uint32_t i = 0; i < cr_words; i++)
        cr[i] = _copy_rect_code[i];
    for(uint32_t i = cr_words; i < 128; i++)
        cr[i] = 0xBF9F0000u;
    __sync_synchronize();
    uint32_t me_cntl = bsp_amdgpu_rreg(_gc1 + 0x0803u);
    me_cntl &= ~((1u << 26) | (1u << 28));
    bsp_amdgpu_wreg(_gc1 + 0x0803u, me_cntl);
    gc_grbm_select(0, 0, 0, 0);
    bsp_amdgpu_wreg(_gc1 + 0x09e4u, 0x0000C00Cu);
    gc_grbm_select(0, 0, 0, 0);
    __sync_synchronize();
    _shader_mc = comp_mc(COMP_SHADER_OFF);
    _add3_shader_mc = comp_mc(COMP_ADD3_OFF);
    _copy_shader_mc = comp_mc(COMP_COPY_OFF);
    _karg_mc = comp_mc(COMP_KARG_OFF);
    _fence_mc = comp_fence_mc;
    _ring_wptr = 5;
    _fence_seq = 0x55aa0000u;
    printf("amdgpu-runtime: queues ready active=%08x ring=%llx mqd=%llx\n",
            (unsigned)c_active, (unsigned long long)comp_ring_gva,
            (unsigned long long)comp_mqd_mc);
    return 0;
}

static int32_t gpu_init_body(void);

int32_t bsp_amdgpu_gpu_init(void) {
    if(_state == 1)
        return 0;
    while(__sync_lock_test_and_set(&_init_lock, 1))
        usleep(1000);
    if(_state != 0) {
        int32_t r = _state == 1 ? 0 : -1;
        __sync_lock_release(&_init_lock);
        return r;
    }
    _state = -1;
    int32_t r = gpu_init_body();
    if(r == 0)
        _state = 1;
    __sync_lock_release(&_init_lock);
    return r;
}

static int32_t gpu_init_body(void) {
    if(bsp_amdgpu_init() != 0) {
        printf("amdgpu-runtime: bsp_amdgpu_init failed\n");
        return -1;
    }
    int32_t dsize = bsp_amdgpu_read_discovery(_disc, sizeof(_disc));
    if(dsize <= 0) {
        printf("amdgpu-runtime: discovery failed\n");
        return -1;
    }
    bsp_amdgpu_ip_t mp0, gc;
    if(bsp_amdgpu_discovery_ip(_disc, (uint32_t)dsize, 0, 255, 0, &mp0) != 0
            || mp0.base_count == 0 ||
            bsp_amdgpu_discovery_ip(_disc, (uint32_t)dsize, 0, 11, 0,
                &gc) != 0 || gc.base_count < 2) {
        printf("amdgpu-runtime: IP discovery failed\n");
        return -1;
    }
    _mp0 = bsp_amdgpu_ip_reg_base(&mp0, 0);
    _gc0 = bsp_amdgpu_ip_reg_base(&gc, 0);
    _gc1 = bsp_amdgpu_ip_reg_base(&gc, 1);
    uint64_t phy = bsp_amdgpu_fb_aperture_base() + PSP_VRAM_OFF;
    if(syscall3(SYS_MEM_MAP_NOCACHE, GPU_VRAM_VA,
            (ewokos_addr_t)phy, PSP_VRAM_SIZE) != GPU_VRAM_VA) {
        printf("amdgpu-runtime: VRAM map failed\n");
        return -1;
    }
    _vram = (volatile uint8_t *)(uintptr_t)GPU_VRAM_VA;
    if(mmhub_init(_disc, (uint32_t)dsize) != 0) {
        printf("amdgpu-runtime: MMHUB init failed\n");
        return -1;
    }
    uint32_t preboot = bsp_amdgpu_rreg(_gc1 + 0x4e7eu);
    printf("amdgpu-runtime: bootload=%08x reset=%08x\n",
            (unsigned)preboot,
            (unsigned)bsp_amdgpu_rreg(_gc1 + 0x40bcu));
    if(!(preboot & 0x80000000u)) {
        printf("amdgpu-runtime: cold PSP bring-up\n");
        if(psp_ring_create() != 0 ||
                psp_load_toc_cmd(_disc, (uint32_t)dsize) != 0 ||
                psp_load_firmware(_disc, (uint32_t)dsize) != 0) {
            printf("amdgpu-runtime: PSP bring-up failed\n");
            return -1;
        }
    }
    if(gfx_wake(_disc, (uint32_t)dsize) != 0) {
        printf("amdgpu-runtime: SMU wake failed\n");
        return -1;
    }
    int booted = 0;
    for(int i = 0; i < 5000; i++) {
        if(bsp_amdgpu_rreg(_gc1 + 0x4e7eu) & 0x80000000u) {
            booted = 1;
            break;
        }
        usleep(1000);
    }
    if(!booted || gfxhub_init(_disc, (uint32_t)dsize) != 0) {
        printf("amdgpu-runtime: GFXHUB failed\n");
        return -1;
    }
    gc_early_init();
    rlc_init_level();
    if(mes_enable() != 0) {
        printf("amdgpu-runtime: MES enable failed\n");
        return -1;
    }
    uint32_t sched = bsp_amdgpu_rreg(_gc1 + 0x098au);
    sched &= 0xffffff00u;
    sched |= (3u << 5) | (1u << 3) | 0u;
    bsp_amdgpu_wreg(_gc1 + 0x098au, sched | 0x80u);
    bsp_amdgpu_wreg(_gc0 + 0x1dfau, (0x8bu * 2u) << 2);
    bsp_amdgpu_wreg(_gc0 + 0x1dfbu, (0xffu * 2u) << 2);
    bsp_amdgpu_wreg(_gc0 + 0x1dfcu, (0x0u * 2u) << 2);
    bsp_amdgpu_wreg(_gc0 + 0x1dfdu, (0x8au * 2u) << 2);
    __sync_synchronize();
    usleep(10000);
    if(setup_queues(_disc, (uint32_t)dsize) != 0) {
        printf("amdgpu-runtime: queue setup failed\n");
        return -1;
    }
    {
        bsp_amdgpu_ip_t mp1;
        if(bsp_amdgpu_discovery_ip(_disc, (uint32_t)dsize, 0, 1, 0, &mp1) == 0
                && mp1.base_count > 0) {
            uint32_t mp1b = bsp_amdgpu_ip_reg_base(&mp1, 0);
            uint32_t q = smu_cmd(mp1b, 0x17u, 0u);
            printf("amdgpu-runtime: gfxclk query=%u r292=%x r296=%x r29a=%x r29e=%x\n",
                   (unsigned)q,
                   (unsigned)bsp_amdgpu_rreg(mp1b + 0x0292u),
                   (unsigned)bsp_amdgpu_rreg(mp1b + 0x0296u),
                   (unsigned)bsp_amdgpu_rreg(mp1b + 0x029au),
                   (unsigned)bsp_amdgpu_rreg(mp1b + 0x029eu));
            const char *cf = getenv("KUDA_GFXCLK_MIN");
            if(cf && cf[0]) {
                uint32_t mhz = (uint32_t)atoi(cf);
                if(mhz > 0) {
                    uint32_t r = smu_cmd(mp1b, 0x1Cu, mhz);
                    printf("amdgpu-runtime: set gfxclk min=%u resp=%u r292=%x r296=%x\n",
                           (unsigned)mhz, (unsigned)r,
                           (unsigned)bsp_amdgpu_rreg(mp1b + 0x0292u),
                           (unsigned)bsp_amdgpu_rreg(mp1b + 0x0296u));
                }
            }
        }
    }
    return 0;
}

static void gpu_submit_lock(void) {
    while(__sync_lock_test_and_set(&_gpu_lock, 1)) {
        for(int i = 0; i < 256; i++) {
#if defined(__x86_64__)
            __asm__ __volatile__("pause");
#endif
        }
        syscall0(SYS_YIELD);
    }
}
static void gpu_submit_unlock(void) {
    __sync_lock_release(&_gpu_lock);
}
static int wait_fence(volatile uint32_t *fence, uint32_t fv, int timeout_ms) {
    /* first spin in short precise bursts (usleep<=200 busy-spins on x86),
       then fall back to tick-parked sleeps for long GPU stalls */
    /* most dispatches complete well below 1 ms; a 50 us poll interval put
     * a fixed quarter-decile delay on every launch.  Spin on pause first,
     * then use 10 us sleeps so short kernels are not rounded to 50 us. */
    for(uint32_t i = 0; i < 200000u; i++) {
        if(*fence == fv)
            return 0;
#if defined(__x86_64__)
        __asm__ __volatile__("pause");
#endif
    }
    for(int i = 0; i < timeout_ms * 100; i++) {
        if(*fence == fv)
            return 0;
        usleep(10);
    }
    for(int i = 0; i < timeout_ms; i++) {
        if(*fence == fv)
            return 0;
        usleep(1000);
    }
    return *fence == fv ? 0 : -3;
}

/* Monotonic fence wait: later releases may overwrite the same word before a
 * caller reaps an older token, so equality is not enough. */
static int wait_fence_ge(volatile uint32_t *fence, uint32_t fv, int timeout_ms) {
    for(uint32_t i = 0; i < 200000u; i++) {
        if((int32_t)(*fence - fv) >= 0)
            return 0;
#if defined(__x86_64__)
        __asm__ __volatile__("pause");
#endif
    }
    for(int i = 0; i < timeout_ms * 100; i++) {
        if((int32_t)(*fence - fv) >= 0)
            return 0;
        usleep(10);
    }
    return (int32_t)(*fence - fv) >= 0 ? 0 : -3;
}

static int32_t fill_phys_impl(uint64_t phys, uint32_t bytes,
        uint32_t value) {
    if(phys == 0 || bytes < 4)
        return -1;
    uint32_t words = bytes / 4u;
    uint64_t gva = gart_map_phys(phys, bytes);
    if(gva == 0)
        return -2;
    volatile uint32_t *ring = _comp_ring;
    volatile uint32_t *karg =
            (volatile uint32_t *)(_vram + COMP_KARG_OFF);
    volatile uint32_t *fence =
            (volatile uint32_t *)(_wb_va + MES_WB_FENCE);
    karg[0] = (uint32_t)gva;
    karg[1] = (uint32_t)(gva >> 32);
    karg[2] = words;
    karg[3] = value;
    *fence = 0;
    __sync_synchronize();
    const uint32_t ring_words = CP_RING_SIZE / 4u;
    uint32_t abs_start = _ring_wptr;
    uint32_t off = abs_start & (ring_words - 1u);
    if(off + 80u > ring_words) {
        uint32_t pad = ring_words - off;
        if(pad == 1u) {
            ring[off] = 0xFFFF1000u;
        } else {
            ring[off] = 0xC0000000u | (0x10u << 8) | ((pad - 2u) << 16);
            for(uint32_t i = 1; i < pad; i++)
                ring[off + i] = 0;
        }
        abs_start += pad;
        off = 0;
    }
    uint32_t pos = off;
    pos = emit_cache_flush(ring, pos);
    pos = emit_fill_state(ring, pos);
    uint32_t groups = (words + 63u) / 64u;
    pos = emit_dispatch(ring, pos, groups);
    uint32_t fv = ++_fence_seq;
    if(fv == 0)
        fv = ++_fence_seq;
    pos = emit_wait_fence(ring, pos, fv);
    pos = emit_cache_flush(ring, pos);
    pos = emit_release_fence(ring, pos, fv);
    __sync_synchronize();
    _ring_wptr = abs_start + (pos - off);
    cp_wptr_write_fast(_ring_wptr);
    int32_t wrc = wait_fence(fence, fv, 5000);
    gc_grbm_select(0, 0, 0, 0);
    if(wrc == 0) {
        gart_unmap_phys(gva);
        return 0;
    }
    gart_unmap_phys(gva);
    return -3;
}

int32_t bsp_amdgpu_gpu_fill_phys(uint64_t phys, uint32_t bytes,
        uint32_t value) {
    if(bsp_amdgpu_gpu_init() != 0)
        return -1;
    gpu_submit_lock();
    int32_t r = fill_phys_impl(phys, bytes, value);
    gpu_submit_unlock();
    return r;
}

/* Upper bound of CP words one dispatch needs (state + dispatch + flushes +
 * end-of-pipeline event), and of the release-fence tail that closes a
 * submission. */
#define LAUNCH_WORDS_MAX  80u
#define SUBMIT_TAIL_WORDS 32u

static int32_t add3_phys_impl(uint64_t a_phys, uint64_t b_phys,
        uint64_t c_phys, uint32_t bytes) {
    if(!a_phys || !b_phys || !c_phys || bytes < 4)
        return -1;
    uint32_t words = bytes / 4u;
    uint64_t ga = gart_map_phys(a_phys, bytes);
    uint64_t gb = gart_map_phys(b_phys, bytes);
    uint64_t gc = gart_map_phys(c_phys, bytes);
    if(!ga || !gb || !gc) {
        gart_unmap_phys(ga);
        gart_unmap_phys(gb);
        gart_unmap_phys(gc);
        return -2;
    }
    volatile uint32_t *ring = _comp_ring;
    volatile uint32_t *karg =
            (volatile uint32_t *)(_vram + COMP_KARG_OFF);
    volatile uint32_t *fence =
            (volatile uint32_t *)(_wb_va + MES_WB_FENCE);
    karg[0] = (uint32_t)ga;
    karg[1] = (uint32_t)(ga >> 32);
    karg[2] = (uint32_t)gb;
    karg[3] = (uint32_t)(gb >> 32);
    karg[4] = (uint32_t)gc;
    karg[5] = (uint32_t)(gc >> 32);
    karg[6] = words;
    karg[7] = 0;
    *fence = 0;
    __sync_synchronize();
    const uint32_t ring_words = CP_RING_SIZE / 4u;
    uint32_t abs_start = _ring_wptr;
    uint32_t off = abs_start & (ring_words - 1u);
    if(off + 80u > ring_words) {
        uint32_t pad = ring_words - off;
        if(pad == 1u) {
            ring[off] = 0xFFFF1000u;
        } else {
            ring[off] = 0xC0000000u | (0x10u << 8) | ((pad - 2u) << 16);
            for(uint32_t i = 1; i < pad; i++)
                ring[off + i] = 0;
        }
        abs_start += pad;
        off = 0;
    }
    uint32_t pos = off;
    pos = emit_cache_flush(ring, pos);
    pos = emit_add3_state(ring, pos);
    uint32_t groups = (words + 63u) / 64u;
    pos = emit_dispatch(ring, pos, groups);
    uint32_t fv = ++_fence_seq;
    if(fv == 0)
        fv = ++_fence_seq;
    pos = emit_wait_fence(ring, pos, fv);
    pos = emit_cache_flush(ring, pos);
    pos = emit_release_fence(ring, pos, fv);
    __sync_synchronize();
    _ring_wptr = abs_start + (pos - off);
    cp_wptr_write_fast(_ring_wptr);
    int32_t wrc = wait_fence(fence, fv, 5000);
    gc_grbm_select(0, 0, 0, 0);
    if(wrc == 0) {
        gart_unmap_phys(ga);
        gart_unmap_phys(gb);
        gart_unmap_phys(gc);
        return 0;
    }
    gart_unmap_phys(ga);
    gart_unmap_phys(gb);
    gart_unmap_phys(gc);
    return -3;
}

int32_t bsp_amdgpu_gpu_add3_phys(uint64_t a_phys, uint64_t b_phys,
        uint64_t c_phys, uint32_t bytes) {
    if(bsp_amdgpu_gpu_init() != 0)
        return -1;
    gpu_submit_lock();
    int32_t r = add3_phys_impl(a_phys, b_phys, c_phys, bytes);
    gpu_submit_unlock();
    return r;
}

static uint64_t resolve_shader_mc(const uint32_t* code, uint32_t code_words);

static int32_t copy_rect_phys_impl(uint64_t src_phys, uint32_t src_pitch,
        uint64_t dst_phys, uint32_t dst_pitch,
        uint32_t sx, uint32_t sy, uint32_t dx, uint32_t dy,
        uint32_t w, uint32_t h) {
    if(src_phys == 0 || dst_phys == 0 || w == 0 || h == 0)
        return -1;
    if((src_pitch & 3u) != 0 || (dst_pitch & 3u) != 0)
        return -1;
    uint32_t spitch = src_pitch / 4u;
    uint32_t dpitch = dst_pitch / 4u;
    if(sx > spitch || w > spitch - sx || dx > dpitch || w > dpitch - dx)
        return -1;
    if((uint64_t)(sy + h) * src_pitch > 0xffffffffULL ||
            (uint64_t)(dy + h) * dst_pitch > 0xffffffffULL)
        return -1;
    uint64_t sgva = gart_map_phys(src_phys,
            (uint32_t)((uint64_t)(sy + h) * src_pitch));
    uint64_t dgva = gart_map_phys(dst_phys,
            (uint32_t)((uint64_t)(dy + h) * dst_pitch));
    if(!sgva || !dgva) {
        gart_unmap_phys(sgva);
        gart_unmap_phys(dgva);
        return -2;
    }
    volatile uint32_t *ring = _comp_ring;
    volatile uint32_t *karg =
            (volatile uint32_t *)(_vram + COMP_KARG_OFF);
    volatile uint32_t *fence =
            (volatile uint32_t *)(_wb_va + MES_WB_FENCE);
    karg[0] = (uint32_t)sgva;
    karg[1] = (uint32_t)(sgva >> 32);
    karg[2] = (uint32_t)dgva;
    karg[3] = (uint32_t)(dgva >> 32);
    karg[4] = sx;
    karg[5] = sy;
    karg[6] = dx;
    karg[7] = dy;
    karg[8] = w;
    karg[9] = h;
    karg[10] = spitch;
    karg[11] = dpitch;
    *fence = 0;
    __sync_synchronize();
    const uint32_t ring_words = CP_RING_SIZE / 4u;
    uint32_t abs_start = _ring_wptr;
    uint32_t off = abs_start & (ring_words - 1u);
    if(off + 100u > ring_words) {
        uint32_t pad = ring_words - off;
        if(pad == 1u) {
            ring[off] = 0xFFFF1000u;
        } else {
            ring[off] = 0xC0000000u | (0x10u << 8) | ((pad - 2u) << 16);
            for(uint32_t i = 1; i < pad; i++)
                ring[off + i] = 0;
        }
        abs_start += pad;
        off = 0;
    }
    int use_vec = ((sx & 3u) == 0 && (dx & 3u) == 0 && (w & 3u) == 0 &&
            (src_pitch & 15u) == 0 && (dst_pitch & 15u) == 0 && w >= 4u);
    uint64_t shader_mc = _copy_shader_mc;
    uint32_t rsrc1 = COPY_RECT_RSRC1, rsrc2 = COPY_RECT_RSRC2,
             rsrc3 = COPY_RECT_RSRC3;
    if(use_vec) {
        uint64_t vm = resolve_shader_mc(_copy_rect_vec_code,
                (uint32_t)(sizeof(_copy_rect_vec_code) / sizeof(uint32_t)));
        if(vm != 0) {
            shader_mc = vm;
            rsrc1 = COPY_RECT_VEC_RSRC1;
            rsrc2 = COPY_RECT_VEC_RSRC2;
            rsrc3 = COPY_RECT_VEC_RSRC3;
        }
        else
            use_vec = 0;
    }
    uint32_t pos = off;
    pos = emit_cache_flush(ring, pos);
    pos = emit_compute_state_l(ring, pos, shader_mc, rsrc1, rsrc2, rsrc3,
            _karg_mc, 64, 1, 1);
    uint32_t gx = use_vec ? (w + 255u) / 256u : (w + 63u) / 64u;
    pos = emit_dispatch_xy(ring, pos, gx, h);
    uint32_t fv = ++_fence_seq;
    if(fv == 0)
        fv = ++_fence_seq;
    pos = emit_wait_fence(ring, pos, fv);
    pos = emit_cache_flush(ring, pos);
    pos = emit_release_fence(ring, pos, fv);
    __sync_synchronize();
    _ring_wptr = abs_start + (pos - off);
    cp_wptr_write_fast(_ring_wptr);
    int32_t wrc = wait_fence(fence, fv, 5000);
    gc_grbm_select(0, 0, 0, 0);
    if(wrc == 0) {
        gart_unmap_phys(sgva);
        gart_unmap_phys(dgva);
        return 0;
    }
    gart_unmap_phys(sgva);
    gart_unmap_phys(dgva);
    return -3;
}

int32_t bsp_amdgpu_gpu_copy_rect_phys(uint64_t src_phys, uint32_t src_pitch,
        uint64_t dst_phys, uint32_t dst_pitch,
        uint32_t sx, uint32_t sy, uint32_t dx, uint32_t dy,
        uint32_t w, uint32_t h) {
    if(bsp_amdgpu_gpu_init() != 0)
        return -1;
    gpu_submit_lock();
    int32_t r = copy_rect_phys_impl(src_phys, src_pitch, dst_phys, dst_pitch,
            sx, sy, dx, dy, w, h);
    gpu_submit_unlock();
    return r;
}

uint64_t bsp_amdgpu_gpu_map_phys(uint64_t phys, uint32_t bytes) {
    if(bsp_amdgpu_gpu_init() != 0)
        return 0;
    if(phys == 0 || bytes == 0)
        return 0;
    gpu_submit_lock();
    uint64_t r = gart_map_phys(phys, bytes);
    gpu_submit_unlock();
    return r;
}

void bsp_amdgpu_gpu_unmap_phys(uint64_t gva) {
    if(gva == 0)
        return;
    gpu_submit_lock();
    gart_unmap_phys(gva);
    gpu_submit_unlock();
}

/* Resolve a kernel's machine code to its resident VRAM address, copying it
 * into the dynamic shader window on first use.  Returns 0 when the window is
 * full. */
static uint64_t resolve_shader_mc(const uint32_t* code, uint32_t code_words) {
    for(uint32_t i = 0; i < _dyn_code_n; i++) {
        if(_dyn_code[i].src == code && _dyn_code[i].words == code_words)
            return _dyn_code[i].mc;
    }
    uint32_t bytes = code_words * 4u;
    uint32_t off = (_dyn_code_used + 255u) & ~255u;
    if(_dyn_code_n >= DYN_CODE_MAX ||
            (uint64_t)off + bytes > (uint64_t)DYN_CODE_WORDS * 4u)
        return 0;
    volatile uint32_t *dst =
            (volatile uint32_t *)(_vram + DYN_SHADER_OFF + off);
    for(uint32_t i = 0; i < code_words; i++)
        dst[i] = code[i];
    __sync_synchronize();
    _dyn_code[_dyn_code_n].src = code;
    _dyn_code[_dyn_code_n].words = code_words;
    _dyn_code[_dyn_code_n].mc = comp_mc(DYN_SHADER_OFF + off);
    _dyn_code_n++;
    _dyn_code_used = off + bytes;
    return _dyn_code[_dyn_code_n - 1].mc;
}

/* Copy a kernarg payload into one of the karg slots. */
static void write_karg_slot(uint32_t slot, const void* karg,
        uint32_t karg_bytes) {
    volatile uint64_t *kb = (volatile uint64_t *)
            (_vram + COMP_KARG_OFF + (uint64_t)slot * KARG_SLOT_BYTES);
    uint32_t kq = (karg_bytes + 7u) / 8u;
    const uint8_t *ks = (const uint8_t *)karg;
    for(uint32_t i = 0; i < kq; i++) {
        uint64_t v = 0;
        uint32_t n = karg_bytes - i * 8u;
        if(n > 8u) n = 8u;
        for(uint32_t j = 0; j < n; j++)
            v |= (uint64_t)ks[i * 8u + j] << (8u * j);
        kb[i] = v;
    }
}

static int32_t launch_impl(const uint32_t* code, uint32_t code_words,
        uint32_t rsrc1, uint32_t rsrc2, uint32_t rsrc3,
        uint32_t local_x, uint32_t local_y, uint32_t local_z,
        uint32_t groups_x, uint32_t groups_y, uint32_t groups_z,
        const void* karg, uint32_t karg_bytes) {
    if(local_x == 0 || local_y == 0 || local_z == 0)
        return -1;
    if(code == NULL || code_words == 0 ||
            (uint64_t)code_words * 4ULL > DYN_SHADER_SLOT)
        return -1;
    if(groups_x == 0 || groups_y == 0 || groups_z == 0)
        return -1;
    if(karg_bytes > 512u || (karg_bytes != 0 && karg == NULL))
        return -1;
    uint64_t shader_mc = resolve_shader_mc(code, code_words);
    if(shader_mc == 0)
        return -1;
    write_karg_slot(0, karg, karg_bytes);
    volatile uint32_t *ring = _comp_ring;
    volatile uint32_t *fence =
            (volatile uint32_t *)(_wb_va + MES_WB_FENCE);
    /* The fence is monotonic: keep the last released value instead of
     * clearing it, so a later wait can never observe a stale zero. */
    const uint32_t ring_words = CP_RING_SIZE / 4u;
    uint32_t abs_start = _ring_wptr;
    uint32_t off = abs_start & (ring_words - 1u);
    if(off + 100u > ring_words) {
        uint32_t pad = ring_words - off;
        if(pad == 1u) {
            ring[off] = 0xFFFF1000u;
        } else {
            ring[off] = 0xC0000000u | (0x10u << 8) | ((pad - 2u) << 16);
            for(uint32_t i = 1; i < pad; i++)
                ring[off + i] = 0;
        }
        abs_start += pad;
        off = 0;
    }
    uint32_t pos = off;
    pos = emit_cache_flush(ring, pos);
    pos = emit_compute_state_l(ring, pos, shader_mc,
            rsrc1, rsrc2, rsrc3, _karg_mc, local_x, local_y, local_z);
    pos = emit_dispatch_xyz(ring, pos, groups_x, groups_y, groups_z);
    uint32_t fv = ++_fence_seq;
    if(fv == 0)
        fv = ++_fence_seq;
    pos = emit_wait_fence(ring, pos, fv);
    pos = emit_cache_flush(ring, pos);
    pos = emit_release_fence(ring, pos, fv);
    __sync_synchronize();
    _ring_wptr = abs_start + (pos - off);
    cp_wptr_write_fast(_ring_wptr);
    int32_t wrc = wait_fence_ge(fence, fv, 5000);
    gc_grbm_select(0, 0, 0, 0);
    return wrc;
}




int32_t bsp_amdgpu_gpu_launch_lsize(const uint32_t* code, uint32_t code_words,
        uint32_t rsrc1, uint32_t rsrc2, uint32_t rsrc3,
        uint32_t local_x, uint32_t local_y, uint32_t local_z,
        uint32_t groups_x, uint32_t groups_y, uint32_t groups_z,
        const void* karg, uint32_t karg_bytes) {
    if(bsp_amdgpu_gpu_init() != 0)
        return -1;
    gpu_submit_lock();
    int32_t r = launch_impl(code, code_words, rsrc1, rsrc2, rsrc3,
            local_x, local_y, local_z,
            groups_x, groups_y, groups_z, karg, karg_bytes);
    gpu_submit_unlock();
    return r;
}
int32_t bsp_amdgpu_gpu_launch(const uint32_t* code, uint32_t code_words,
        uint32_t rsrc1, uint32_t rsrc2, uint32_t rsrc3,
        uint32_t groups_x, uint32_t groups_y, uint32_t groups_z,
        const void* karg, uint32_t karg_bytes) {
    return bsp_amdgpu_gpu_launch_lsize(code, code_words, rsrc1, rsrc2, rsrc3,
            64, 1, 1, groups_x, groups_y, groups_z, karg, karg_bytes);
}

/* Staged dispatch: the packets and a release fence go into the ring now, but
 * the CP write pointer only moves in bsp_amdgpu_gpu_submit_staged(), after the
 * previously submitted dispatch has retired.  Kernels still run strictly one
 * after another, while the CPU gets the next submission ready in the
 * meantime.  Each staged dispatch gets its own karg slot: the previous kernel
 * may still be reading its arguments from the slot it was launched with. */
static uint32_t _staged_fence, _submitted_fence, _staged_slot;
static uint32_t _staged_wptr_before;
static uint32_t _staged_count;

static int32_t launch_staged_impl(const bsp_amdgpu_gpu_launch_t* d,
        uint32_t flags) {
    if(d == NULL)
        return -1;
    if(d->local_x == 0 || d->local_y == 0 || d->local_z == 0)
        return -1;
    if(d->code == NULL || d->code_words == 0 ||
            (uint64_t)d->code_words * 4ULL > DYN_SHADER_SLOT)
        return -1;
    if(d->groups_x == 0 || d->groups_y == 0 || d->groups_z == 0)
        return -1;
    if(d->karg_bytes > KARG_SLOT_BYTES ||
            (d->karg_bytes != 0 && d->karg == NULL))
        return -1;
    if(_staged_count >= 48u)
        return -1;
    uint64_t shader_mc = resolve_shader_mc(d->code, d->code_words);
    if(shader_mc == 0)
        return -1;
    uint32_t slot = _staged_slot;
    _staged_slot = (_staged_slot + 1u) % KARG_SLOT_MAX;
    write_karg_slot(slot, d->karg, d->karg_bytes);
    volatile uint32_t *ring = _comp_ring;
    const uint32_t ring_words = CP_RING_SIZE / 4u;
    if(_staged_count == 0)
        _staged_wptr_before = _ring_wptr;
    uint32_t abs_start = _ring_wptr;
    uint32_t off = abs_start & (ring_words - 1u);
    if(off + LAUNCH_WORDS_MAX + SUBMIT_TAIL_WORDS > ring_words) {
        uint32_t pad = ring_words - off;
        if(pad == 1u) {
            ring[off] = 0xFFFF1000u;
        } else {
            ring[off] = 0xC0000000u | (0x10u << 8) | ((pad - 2u) << 16);
            for(uint32_t i = 1; i < pad; i++)
                ring[off + i] = 0;
        }
        abs_start += pad;
        off = 0;
    }
    uint32_t pos = off;
    if(flags & BSP_LAUNCH_INVALIDATE)
        pos = emit_cache_flush(ring, pos);
    pos = emit_compute_state_l(ring, pos, shader_mc,
            d->rsrc1, d->rsrc2, d->rsrc3,
            comp_mc(COMP_KARG_OFF + (uint64_t)slot * KARG_SLOT_BYTES),
            d->local_x, d->local_y, d->local_z);
    pos = emit_dispatch_xyz(ring, pos,
            d->groups_x, d->groups_y, d->groups_z);
    pos = emit_wait_fence(ring, pos, 0);
    uint32_t fv = 0;
    if(flags & BSP_LAUNCH_WRITEBACK) {
        pos = emit_cache_flush(ring, pos);
        fv = ++_fence_seq;
        if(fv == 0)
            fv = ++_fence_seq;
        pos = emit_release_fence(ring, pos, fv);
        _staged_fence = fv;
    }
    __sync_synchronize();
    _ring_wptr = abs_start + (pos - off);
    _staged_count++;
    return 0;
}

/* Nothing else touches GC registers between two staged submits, so the
 * doorbell keeps the compute pipe selected and skips the readback that only
 * guards the deselect; that readback is a PCIe round trip per submission.
 * wait_staged_impl() puts the default selection back. */
int32_t bsp_amdgpu_gpu_fence_staged(void) {
    if(bsp_amdgpu_gpu_init() != 0)
        return -1;
    gpu_submit_lock();
    volatile uint32_t *ring = _comp_ring;
    const uint32_t ring_words = CP_RING_SIZE / 4u;
    if(_staged_count == 0)
        _staged_wptr_before = _ring_wptr;
    uint32_t abs_start = _ring_wptr;
    uint32_t off = abs_start & (ring_words - 1u);
    if(off + 32u > ring_words) {
        uint32_t pad = ring_words - off;
        if(pad == 1u) {
            ring[off] = 0xFFFF1000u;
        } else {
            ring[off] = 0xC0000000u | (0x10u << 8) | ((pad - 2u) << 16);
            for(uint32_t i = 1; i < pad; i++)
                ring[off + i] = 0;
        }
        abs_start += pad;
        off = 0;
    }
    uint32_t pos = off;
    pos = emit_cache_flush(ring, pos);
    uint32_t fv = ++_fence_seq;
    if(fv == 0)
        fv = ++_fence_seq;
    pos = emit_release_fence(ring, pos, fv);
    pos = emit_wait_fence(ring, pos, fv);
    __sync_synchronize();
    _ring_wptr = abs_start + (pos - off);
    _staged_fence = fv;
    _staged_count++;
    gpu_submit_unlock();
    return 0;
}

static void cp_wptr_write_staged(uint32_t wptr) {
    cp_wptr_write_fast(wptr);
}

static int32_t submit_staged_impl(void) {
    /* Ring the doorbell immediately so the CPU can stage the next dispatch
     * while the GPU runs; only the batch's final dispatch carries the
     * host-visible release fence waited by wait_staged_impl(). */
    cp_wptr_write_staged(_ring_wptr);
    if(_staged_fence != 0) {
        _submitted_fence = _staged_fence;
        _staged_fence = 0;
    }
    _staged_count = 0;
    return 0;
}

static int32_t wait_staged_impl(void) {
    gc_grbm_select(0, 0, 0, 0);
    if(_submitted_fence == 0)
        return 0;
    volatile uint32_t *fence =
            (volatile uint32_t *)(_wb_va + MES_WB_FENCE);
    int32_t r = wait_fence_ge(fence, _submitted_fence, 5000);
    _submitted_fence = 0;
    return r;
}

int32_t bsp_amdgpu_gpu_launch_staged(const bsp_amdgpu_gpu_launch_t* d,
        uint32_t flags) {
    if(bsp_amdgpu_gpu_init() != 0)
        return -1;
    gpu_submit_lock();
    int32_t r = launch_staged_impl(d, flags);
    gpu_submit_unlock();
    return r;
}

int32_t bsp_amdgpu_gpu_submit_staged(void) {
    if(bsp_amdgpu_gpu_init() != 0)
        return -1;
    gpu_submit_lock();
    int32_t r = submit_staged_impl();
    gpu_submit_unlock();
    return r;
}

int32_t bsp_amdgpu_gpu_wait_staged(void) {
    if(bsp_amdgpu_gpu_init() != 0)
        return -1;
    gpu_submit_lock();
    int32_t r = wait_staged_impl();
    gpu_submit_unlock();
    return r;
}
