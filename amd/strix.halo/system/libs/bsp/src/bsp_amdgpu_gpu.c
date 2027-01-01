#include <bsp/bsp_amdgpu_gpu.h>
#include "ac_vcn_vp9_default.h"
#include "ac_vcn_dec.h"
#include "ac_vcn_av1_parse.h"
#include "ac_vcn_enc_av1_default_cdf.h"
#include <bsp/bsp_amdgpu.h>
#include <ewoksys/syscall.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <ewoksys/kernel_tic.h>
#include <fcntl.h>
#include <unistd.h>
#include <stdlib.h>
#include <sys/shm.h>
#include <ewoksys/shm.h>
#include <ewoksys/dma.h>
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
#define PSP_VRAM_SIZE     0x02000000ULL
#define PSP_GPU_BASE      0x8000000000ULL
#define PSP_RING_SIZE     0x1000U
#define PSP_MBOX_READY    0x80000000U
#define PSP_MBOX_MASK     0x8000ffffU

#define GCVM_GART_OFF     0x01000000ULL
/* 8 MiB of 8-byte PTEs = 4 GiB of GART VA: enough for 3B-class models
 * including tied-head packing and KV.  It sits above the VCN/PSP areas and
 * before the dummy target inside the 32 MiB PSP VRAM window. */
#define GCVM_DUMMY_OFF    0x01800000ULL
#define GCVM_GART_SIZE    0x00800000U
#define GCVM_GART_START   0x7fff00000000ULL
#define GCVM_GART_END     0x7fffffffffffULL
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
#define CP_RING_SIZE      0x10000U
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
static uint32_t _staged_fence, _submitted_fence, _staged_wptr_before;
static uint32_t _pipe_drain_wptr;
static int32_t wait_staged_impl(void);
static uint32_t _fence_seq;
static uint64_t _fb_mc_base, _vram_pa_off;
static uint32_t _mmhub1;
static int _psp_ring_inited;
static int _psp_tmr_ready;
static uint64_t _psp_cmd_addr;
static uint64_t _psp_fence_addr;
static volatile uint8_t *_psp_cmd_cpu;
static volatile uint8_t *_psp_fence_cpu;

static void psp_buf_defaults(void) {
    if(_psp_cmd_addr == 0) {
        _psp_cmd_addr = PSP_GPU_BASE + PSP_VRAM_OFF + PSP_CMD_OFF;
        _psp_fence_addr = PSP_GPU_BASE + PSP_VRAM_OFF + PSP_FENCE_OFF;
        _psp_cmd_cpu = _vram + PSP_CMD_OFF;
        _psp_fence_cpu = _vram + PSP_FENCE_OFF;
    }
}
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

static void mmhub_tlb_invalidate(void) {
    if(_mmhub1 == 0)
        return;
    uint32_t b = _mmhub1;
    uint32_t sem = b + 0x851u + 17u;
    uint32_t req = b + 0x863u + 17u;
    uint32_t ack = b + 0x875u + 17u;
    for(int i = 0; i < 100000; i++) {
        if(bsp_amdgpu_rreg(sem) & 1u)
            break;
    }
    bsp_amdgpu_wreg(req, 0x00f90001u);
    for(int i = 0; i < 100000; i++) {
        if(bsp_amdgpu_rreg(ack) & 1u)
            break;
    }
    bsp_amdgpu_wreg(sem, 0);
}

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
    _mmhub1 = mmhub1;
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
    __sync_synchronize();
    int ready = 0;
    for(int i = 0; i < 2000; i++) {
        if(psp_reg(0x80u) & 0x80000000u) {
            ready = 1;
            break;
        }
        usleep(1000);
    }
    if(!ready) {
        printf("amdgpu-psp: mbox not ready r80=%08x\n",
                (unsigned)psp_reg(0x80u));
        return -1;
    }
    /* A previous driver may have left a KM ring registered; destroy first. */
    psp_wreg(0x80u, 0x00030000u);
    __sync_synchronize();
    (void)wait_mbox(0x80u, PSP_MBOX_MASK, PSP_MBOX_READY, 2000);
    uint64_t mc = PSP_GPU_BASE + PSP_VRAM_OFF + PSP_RING_OFF;
    psp_wreg(0x85u, (uint32_t)mc);
    psp_wreg(0x86u, (uint32_t)(mc >> 32));
    psp_wreg(0x87u, PSP_RING_SIZE);
    __sync_synchronize();
    psp_wreg(0x80u, 0x00020000u);
    __sync_synchronize();
    int ret = wait_mbox(0x80u, PSP_MBOX_MASK, PSP_MBOX_READY, 5000);
    if(ret == 0)
        _psp_ring_inited = 1;
    else
        printf("amdgpu-psp: ring create timeout r80=%08x\n",
                (unsigned)psp_reg(0x80u));
    return ret;
}

static uint32_t _psp_last_fence;
static int psp_ring_submit(uint32_t fence_value) {
    volatile uint8_t *ring = _vram + PSP_RING_OFF;
    static uint32_t fence_seq = 0;
    if(fence_value == 1u) { fence_value = ++fence_seq; _psp_last_fence = fence_value; }
    uint32_t wptr = psp_reg(0x83u);
    uint32_t ring_dw = PSP_RING_SIZE / 4;
    uint32_t frame_pos;
    if((wptr % ring_dw) == 0)
        frame_pos = 0;
    else
        frame_pos = (wptr / (64u / 4u)) * 64u;
    if(frame_pos + 64u > PSP_RING_SIZE)
        return -1;
    psp_buf_defaults();
    uint64_t cmd_mc = _psp_cmd_addr;
    uint64_t fence_mc = _psp_fence_addr;
    volatile uint8_t *frame = ring + frame_pos;
    for(uint32_t i = 0; i < 64; i++)
        frame[i] = 0;
    put32(frame, 0, (uint32_t)cmd_mc);
    put32(frame, 4, (uint32_t)(cmd_mc >> 32));
    put32(frame, 8, 0);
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
    psp_buf_defaults();
    volatile uint8_t *fence = _psp_fence_cpu;
    if(fence_value == 1u && _psp_last_fence != 0) fence_value = _psp_last_fence;
    for(int i = 0; i < timeout_ms; i++) {
        if(get32(fence, 0) == fence_value)
            return 0;
        usleep(1000);
    }
    return -1;
}

struct psp_result {
    uint32_t status;
    uint32_t fw_addr_lo;
    uint32_t fw_addr_hi;
    uint32_t tmr_size;
};

static int psp_submit_simple_resp(uint32_t cmd_id, const uint8_t *payload,
        uint32_t payload_len, struct psp_result *out) {
    psp_buf_defaults();
    volatile uint8_t *cmd = _psp_cmd_cpu;
    volatile uint8_t *fence = _psp_fence_cpu;
    for(uint32_t i = 0; i < 1024; i++)
        cmd[i] = 0;
    for(uint32_t i = 0; i < 16; i++)
        fence[i] = 0;
    put32(cmd, 0, 0);
    put32(cmd, 4, 0);
    put32(cmd, 8, cmd_id);
    for(uint32_t i = 0; i < payload_len; i++)
        cmd[28 + i] = payload[i];
    __sync_synchronize();
    if(psp_ring_submit(1) != 0)
        return -1;
    int ret = psp_wait_fence(1, 5000);
    uint32_t status = get32(cmd, 864);
    if(out) {
        out->status = status;
        out->fw_addr_lo = get32(cmd, 872);
        out->fw_addr_hi = get32(cmd, 876);
        out->tmr_size = get32(cmd, 880);
    }
    return (ret == 0 && status == 0) ? 0 : -1;
}

static int psp_submit_simple(uint32_t cmd_id, const uint8_t *payload,
        uint32_t payload_len, uint32_t *resp_status) {
    struct psp_result res;
    int ret = psp_submit_simple_resp(cmd_id, payload, payload_len, &res);
    if(resp_status)
        *resp_status = res.status;
    return ret;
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
    put32(cmd, 0, 0);
    put32(cmd, 4, 0);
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
    printf("amdgpu-psp: toc payload=%u tmr_size=%x resp_fw=%08x/%08x\n",
            (unsigned)payload_size, (unsigned)tmr_size,
            (unsigned)get32(cmd, 872), (unsigned)get32(cmd, 876));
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
    uint64_t tmr_mc = 0x8000000000ULL;
    uint64_t tmr_pa = (tmr_mc >= fb_base) ? tmr_mc - fb_base + fb_offset : 0;
    if(tmr_pa == 0 || (tmr_pa & 4095u) != 0)
        return -1;
    for(uint32_t i = 0; i < 1024; i++)
        cmd[i] = 0;
    for(uint32_t i = 0; i < 16; i++)
        fence[i] = 0;
    put32(cmd, 0, 0);
    put32(cmd, 4, 0);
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
static uint32_t emit_cache_flush_m(volatile uint32_t *ring, uint32_t pos,
                                   uint32_t gcr) {
    ring[pos++] = 0xC0000000u | (0x58u << 8) | (6u << 16);
    ring[pos++] = 0;
    ring[pos++] = 0xffffffffu;
    ring[pos++] = 0x00ffffffu;
    ring[pos++] = 0;
    ring[pos++] = 0;
    ring[pos++] = 0x0000000Au;
    ring[pos++] = gcr;
    return pos;
}
static uint32_t emit_cache_flush(volatile uint32_t *ring, uint32_t pos) {
    static uint32_t gcr = 0;
    if(gcr == 0) {
        gcr = 0xC3B1u;
        const char *e = getenv("BSP_GCR");
        if(e && e[0]) {
            uint32_t v = 0;
            if(e[0]=='0' && (e[1]=='x'||e[1]=='X')) e += 2;
            while(*e) {
                uint32_t d;
                if(*e>='0'&&*e<='9') d = (uint32_t)(*e-'0');
                else if(*e>='a'&&*e<='f') d = (uint32_t)(*e-'a'+10);
                else if(*e>='A'&&*e<='F') d = (uint32_t)(*e-'A'+10);
                else break;
                v = (v << 4) | d;
                e++;
            }
            if(v) gcr = v;
        }
    }
    return emit_cache_flush_m(ring, pos, gcr);
}
static uint32_t emit_compute_state_l(volatile uint32_t *ring, uint32_t pos,
        uint64_t shader_mc, uint32_t rsrc1, uint32_t rsrc2, uint32_t rsrc3,
        uint64_t karg_mc, uint32_t lx, uint32_t ly, uint32_t lz) {
    /* Emit the full compute state on every dispatch: the CP shadow state
     * is not guaranteed to survive across queues/GRBM deselects, and the
     * board-verified sequence programs every register each time. */
    uint64_t src = shader_mc >> 8;
    uint32_t pgm[2] = { (uint32_t)src, (uint32_t)(src >> 32) };
    pos = emit_sh_regs(ring, pos, 0x1bacu, pgm, 2);
    uint32_t rsrc[2] = { rsrc1, rsrc2 };
    pos = emit_sh_regs(ring, pos, 0x1bb2u, rsrc, 2);
    pos = emit_sh1(ring, pos, 0x1bc8u, rsrc3);
    pos = emit_sh1(ring, pos, 0x1bb5u, 0);
    pos = emit_sh1(ring, pos, 0x1bb4u, 0);
    uint32_t start[3] = { 0, 0, 0 };
    pos = emit_sh_regs(ring, pos, 0x1ba4u, start, 3);
    uint32_t nt[3] = { lx, ly, lz };
    pos = emit_sh_regs(ring, pos, 0x1ba7u, nt, 3);
    uint32_t se[5] = { 0xffffffffu, 0xffffffffu, 0, 0xffffffffu,
                       0xffffffffu };
    pos = emit_sh_regs(ring, pos, 0x1bb6u, se, 5);
    uint32_t ud[2] = { (uint32_t)karg_mc, (uint32_t)(karg_mc >> 32) };
    return emit_sh_regs(ring, pos, 0x1be0u, ud, 2);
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
static uint32_t emit_partial_flush(volatile uint32_t *ring, uint32_t pos) {
    static uint32_t ev = 0xffffffffu;
    if(ev == 0xffffffffu) {
        ev = 4u;
        const char *e = getenv("BSP_EVT_IDX");
        if(e && e[0]) ev = (uint32_t)atoi(e);
    }
    ring[pos++] = 0xC0000000u | (0x46u << 8) | (0u << 16);
    ring[pos++] = 0x07u | ((ev & 7u) << 8);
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

/* PACKET3_WAIT_REG_MEM: the CP polls the fence word until it reaches
 * `value` (>=, 32-bit compare) before processing the following packets.
 * Gives strict in-order dispatch without a CPU round trip per kernel. */
static uint32_t emit_wait_fence(volatile uint32_t *ring, uint32_t pos,
        uint32_t value) {
    ring[pos++] = 0xC0000000u | (0x3Cu << 8) | (5u << 16);
    ring[pos++] = 0x15u; /* function=GE(5) | mem_space=1 (memory) */
    ring[pos++] = (uint32_t)_fence_mc;
    ring[pos++] = (uint32_t)(_fence_mc >> 32);
    ring[pos++] = value;
    ring[pos++] = 0xffffffffu;
    ring[pos++] = 0x00000001u; /* poll interval */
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
        frag = e ? atoi(e) : 0;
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
    /* Flush the posted GART PTE writes before the GCVM invalidation request. */
    if(pages > 0) {
        (void)gart[slot];
        (void)gart[slot + pages - 1u];
    }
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

/* ---- VCN 4.0.5/4.0.6 unified ring support ---- */
#define VCN_HW_ID             12u
#define VCN_VRAM_BASE         0x00980000u
#define VCN_VRAM_STRIDE       0x00200000u
#define VCN_VCPU_SIZE         0x000A1000u
#define VCN_RING_OFFSET       0x00140000u
#define VCN_IB_OFFSET         0x00150000u
#define VCN_DPG_OFFSET        0x00158000u
#define VCN_MAP_SIZE          0x00160000u
#define VCN_DMA_SIZE          0x00400000u
#define VCN_DMA_FW_OFF        0x00000000u
#define VCN_DMA_VCPU_OFF      0x00100000u
#define VCN_DMA_RING_OFF      0x00210000u
#define VCN_DMA_DPG_OFF       0x00220000u
#define VCN_RING_DWORDS       4096u
#define VCN_DOORBELL_VA       0x8200F00000ULL
#define VCN_DOORBELL_PAGE     0x1000u
#define VCN_FW_BUF_CAP        0x00200000u
#define VCN_DOORBELL_ROOT_IDX 0x188u

struct vcn_state {
    int inited;
    uint32_t inst;
    uint32_t base;
    uint32_t ip_major, ip_minor, ip_rev;
    uint64_t map_gva;
    uint64_t vcpu_gva;
    uint64_t ring_gva;
    volatile uint8_t *vcpu;
    volatile uint32_t *ring;
    uint32_t fw_size;
    uint32_t fw_page;
    uint32_t fw_shared_off;
    uint32_t vram_off;
    ewokos_addr_t dma_va;
    uint64_t dma_gva;
    uint32_t tmr_lo, tmr_hi;
    int direct_fw;
    uint32_t doorbell;
    uint32_t wptr;
};
static struct vcn_state _vcn[2];
static volatile uint32_t *_vcn_db;
static int gpu_platform_init(void);

static uint32_t vcn_rreg(struct vcn_state *st, uint32_t off) {
    return bsp_amdgpu_rreg(st->base + off);
}
static void vcn_wreg(struct vcn_state *st, uint32_t off, uint32_t v) {
    bsp_amdgpu_wreg(st->base + off, v);
}
static uint32_t vcn_align_page(uint32_t n) {
    return (n + 4095u) & ~4095u;
}

static int vcn_setup_nbio_doorbells(uint32_t inst) {
    bsp_amdgpu_ip_t nbio;
    if(bsp_amdgpu_discovery_ip(_disc, sizeof(_disc), 0, 108, 0, &nbio) != 0 ||
            nbio.base_count < 4)
        return -1;
    uint32_t rsmu_idx = bsp_amdgpu_ip_reg_base(&nbio, 1);
    uint32_t rsmu_data = rsmu_idx + 1u;
    uint32_t aper = bsp_amdgpu_ip_reg_base(&nbio, 2) + 0x00c0u;
    uint32_t range_reg = bsp_amdgpu_ip_reg_base(&nbio, 3) +
            (inst == 0 ? 0x4f0af3u : 0x4f0af8u);
    /* Enable the BAR2 doorbell aperture if a previous driver disabled it. */
    uint32_t en = bsp_amdgpu_rreg(aper);
    if((en & 1u) == 0)
        bsp_amdgpu_wreg(aper, en | 1u);
    /* Program this VCN instance's doorbell range through RSMU. */
    bsp_amdgpu_wreg(rsmu_idx, range_reg * 4u);
    (void)bsp_amdgpu_rreg(rsmu_idx);
    uint32_t dr = bsp_amdgpu_rreg(rsmu_data);
    uint32_t offset = ((VCN_DOORBELL_ROOT_IDX << 1) + 8u * inst) << 2;
    dr &= ~(0xffcu | (0x1fu << 16));
    dr |= (offset & 0xffcu) | (8u << 16);
    bsp_amdgpu_wreg(rsmu_data, dr);
    __sync_synchronize();
    printf("amdgpu-vcn: nbio db aper=%08x range=%x dr=%08x off=%x\n",
            (unsigned)bsp_amdgpu_rreg(aper), (unsigned)range_reg,
            (unsigned)dr, (unsigned)offset);
    return 0;
}

static int vcn_map_doorbells(void) {
    if(_vcn_db != NULL)
        return 0;
    uint64_t base = bsp_amdgpu_doorbell_base();
    if(base == 0)
        return -1;
    if(syscall3(SYS_MEM_MAP_NOCACHE, VCN_DOORBELL_VA,
            (ewokos_addr_t)base, VCN_DOORBELL_PAGE) != VCN_DOORBELL_VA)
        return -1;
    _vcn_db = (volatile uint32_t *)(uintptr_t)VCN_DOORBELL_VA;
    return 0;
}

static int vcn_fw_path(uint32_t inst, char *out, uint32_t size) {
    bsp_amdgpu_ip_t ip0;
    if(bsp_amdgpu_discovery_ip(_disc, sizeof(_disc), 0, VCN_HW_ID, 0,
            &ip0) != 0)
        return -1;
    bool per_inst = ip0.major == 4 && ip0.minor == 0 && ip0.revision == 6;
    int n;
    if(inst > 0 && per_inst)
        n = snprintf(out, size, "/usr/lib/firmware/amdgpu/vcn_%u_%u_%u_%u.bin",
                (unsigned)ip0.major, (unsigned)ip0.minor,
                (unsigned)ip0.revision, (unsigned)inst);
    else
        n = snprintf(out, size, "/usr/lib/firmware/amdgpu/vcn_%u_%u_%u.bin",
                (unsigned)ip0.major, (unsigned)ip0.minor,
                (unsigned)ip0.revision);
    return (n <= 0 || (uint32_t)n >= size) ? -1 : 0;
}

static int vcn_psp_load_fw(struct vcn_state *st) {
    uint32_t inst = st->inst;
    char path[128];
    if(vcn_fw_path(inst, path, sizeof(path)) != 0) {
        printf("amdgpu-vcn: fw path lookup failed inst=%u\n", (unsigned)inst);
        return -1;
    }
    if(!_psp_ring_inited) {
        printf("amdgpu-vcn: initializing PSP ring for %s\n", path);
        if(psp_ring_create() != 0)
            return -1;
    }
    if(!_psp_tmr_ready) {
        if(psp_load_toc_cmd(_disc, sizeof(_disc)) != 0) {
            printf("amdgpu-vcn: PSP TOC/TMR setup failed\n");
            return -1;
        }
        _psp_tmr_ready = 1;
        printf("amdgpu-vcn: PSP TOC/TMR ready\n");
    }
    if(0 && st->dma_va != 0) {
        uint64_t sv_cmd = _psp_cmd_addr, sv_fen = _psp_fence_addr;
        volatile uint8_t *sv_cc = _psp_cmd_cpu, *sv_fc = _psp_fence_cpu;
        _psp_cmd_addr = st->dma_gva + 0x230000ULL;
        _psp_fence_addr = st->dma_gva + 0x231000ULL;
        _psp_cmd_cpu = (volatile uint8_t *)(uintptr_t)(st->dma_va + 0x230000u);
        _psp_fence_cpu = (volatile uint8_t *)(uintptr_t)(st->dma_va + 0x231000u);
        struct psp_result gres;
        int gr = psp_submit_simple_resp(0x01u, NULL, 0, &gres);
        printf("amdgpu-vcn: PSP GVA test cmd=%llx fence=%llx r=%d st=%x fence_val=%x\n",
                (unsigned long long)_psp_cmd_addr,
                (unsigned long long)_psp_fence_addr, gr,
                (unsigned)gres.status,
                (unsigned)get32(_psp_fence_cpu, 0));
        _psp_cmd_addr = sv_cmd; _psp_fence_addr = sv_fen;
        _psp_cmd_cpu = sv_cc; _psp_fence_cpu = sv_fc;
    }
    volatile uint8_t *fw = _vram + PSP_FWPRI_OFF;
    uint32_t file_size = 0;
    if(read_file_toc(path, fw, VCN_FW_BUF_CAP, &file_size) != 0 ||
            file_size < 32) {
        printf("amdgpu-vcn: firmware read failed %s\n", path);
        return -1;
    }
    uint32_t total = get32(fw, 0);
    uint32_t header_size = get32(fw, 4);
    uint16_t hv_major = (uint16_t)(fw[8] | ((uint16_t)fw[9] << 8));
    uint32_t ucode_size = get32(fw, 20);
    uint32_t ucode_offset = get32(fw, 24);
    if(hv_major != 1 || header_size < 32 || total > file_size ||
            ucode_offset > file_size || ucode_size == 0 ||
            ucode_size > file_size - ucode_offset ||
            ucode_offset + ucode_size > VCN_FW_BUF_CAP) {
        printf("amdgpu-vcn: bad firmware header %s file=%u\n", path,
                (unsigned)file_size);
        return -1;
    }
    printf("amdgpu-vcn: fw hdr total=%x hdr=%x uoff=%x usize=%x first=%02x %02x %02x %02x\n",
            (unsigned)total, (unsigned)header_size, (unsigned)ucode_offset,
            (unsigned)ucode_size, (unsigned)fw[ucode_offset],
            (unsigned)fw[ucode_offset + 1], (unsigned)fw[ucode_offset + 2],
            (unsigned)fw[ucode_offset + 3]);
    /* Move the payload down to the start of the PSP private buffer. */
    for(uint32_t i = 0; i < ucode_size; i++)
        fw[i] = fw[ucode_offset + i];
    __sync_synchronize();
    if(ucode_size > 0) {
        (void)fw[0];
        (void)fw[ucode_size - 1u];
    }
    uint64_t mc = comp_mc(PSP_FWPRI_OFF);
    uint8_t payload[16];
    for(uint32_t i = 0; i < 4; i++) {
        payload[i] = (uint8_t)(mc >> (i * 8));
        payload[4 + i] = (uint8_t)(mc >> (32 + i * 8));
        payload[8 + i] = (uint8_t)(ucode_size >> (i * 8));
        payload[12 + i] = (uint8_t)((inst == 0 ? 13u : 58u) >> (i * 8));
    }
    struct psp_result res;
    int r = psp_submit_simple_resp(0x06u, payload, sizeof(payload), &res);
    if(r != 0 || res.status != 0) {
        printf("amdgpu-vcn: PSP load fw failed inst=%u status=%x\n",
                (unsigned)inst, (unsigned)res.status);
        return -1;
    }
    st->fw_size = ucode_size;
    st->fw_page = vcn_align_page(ucode_size + 8u);
    st->fw_shared_off = 0xa0000u;
    st->direct_fw = 0;
    st->tmr_lo = res.fw_addr_lo;
    st->tmr_hi = res.fw_addr_hi;
    printf("amdgpu-vcn: PSP fw inst=%u size=%x tmr=%08x%08x %s\n",
            (unsigned)inst, (unsigned)ucode_size,
            (unsigned)res.fw_addr_hi, (unsigned)res.fw_addr_lo, path);
    return 0;
}

static int vcn_read_fw_direct(struct vcn_state *st, volatile uint8_t *dst) {
    char path[128];
    uint32_t inst = st->inst;
    if(vcn_fw_path(inst, path, sizeof(path)) != 0) {
        printf("amdgpu-vcn: fw path lookup failed inst=%u\n", (unsigned)inst);
        return -1;
    }
    volatile uint8_t *fw = _vram + PSP_FWPRI_OFF;
    uint32_t file_size = 0;
    if(read_file_toc(path, fw, VCN_FW_BUF_CAP, &file_size) != 0 ||
            file_size < 32) {
        printf("amdgpu-vcn: firmware read failed %s\n", path);
        return -1;
    }
    uint32_t ucode_size = get32(fw, 20);
    uint32_t ucode_offset = get32(fw, 24);
    uint16_t hv_major = (uint16_t)(fw[8] | ((uint16_t)fw[9] << 8));
    if(hv_major != 1 || ucode_offset > file_size || ucode_size == 0 ||
            ucode_size > file_size - ucode_offset) {
        printf("amdgpu-vcn: bad firmware header %s file=%u\n", path,
                (unsigned)file_size);
        return -1;
    }
    for(uint32_t i = 0; i < ucode_size; i++)
        dst[i] = fw[ucode_offset + i];
    __sync_synchronize();
    if(ucode_size > 0)
        (void)dst[ucode_size - 1u];
    st->fw_size = ucode_size;
    st->fw_page = vcn_align_page(ucode_size + 8u);
    st->direct_fw = 1;
    st->fw_shared_off = st->fw_page + 0xa0000u;
    printf("amdgpu-vcn: direct fw inst=%u size=%x page=%x %s\n",
            (unsigned)inst, (unsigned)ucode_size, (unsigned)st->fw_page,
            path);
    return 0;
}

static int vcn_power_up(uint32_t inst) {
    bsp_amdgpu_ip_t mp1;
    if(bsp_amdgpu_discovery_ip(_disc, sizeof(_disc), 0, 1, 0, &mp1) != 0 ||
            mp1.base_count == 0)
        return -1;
    uint32_t mp1b = bsp_amdgpu_ip_reg_base(&mp1, 0);
    uint32_t msg = inst == 0 ? 0x07u : 0x05u;
    uint32_t resp = smu_cmd(mp1b, msg, inst << 16);
    if(resp != 1) {
        printf("amdgpu-vcn: SMU PowerUpVcn%u resp=%u\n",
                (unsigned)inst, (unsigned)resp);
        return -1;
    }
    return 0;
}

struct vcn_dpg_list {
    volatile uint32_t *buf;
    uint32_t n;
};

static uint32_t vcn_dpg_offset(uint32_t base, uint32_t reg) {
    uint32_t addr = (base + reg) << 2;
    uint32_t low = addr & 0xfffffu;
    uint32_t off;
    if(low >= 0x1fb00u && low < 0x1fb00u + 0x2600u)
        off = low - 0x1fb00u;
    else if(low >= 0x1f800u && low < 0x1f800u + 0x600u)
        off = low - 0x1f800u + 0x30000u;
    else if(low >= 0x80300u && low < 0x80300u + 0x2600u)
        off = low - 0x80300u;
    else if(low >= 0x80000u && low < 0x80000u + 0x600u)
        off = low - 0x80000u + 0x30000u;
    else
        off = low;
    return off >> 2;
}

static void vcn_dpg_add(struct vcn_state *st, struct vcn_dpg_list *l,
        uint32_t reg, uint32_t value) {
    if(l->n >= 64u)
        return;
    l->buf[l->n * 2u] = vcn_dpg_offset(st->base, reg);
    l->buf[l->n * 2u + 1u] = value;
    l->n++;
}

static int vcn_start_dpg(struct vcn_state *st) {
    uint32_t inst = st->inst;
    if(vcn_power_up(inst) != 0)
        return -1;
    /* DPG mode is required on this APU: the VCN power domain stays gated
     * until the register list is applied by PSP. */
    uint32_t pwr = vcn_rreg(st, 0x0002u);
    vcn_wreg(st, 0x0002u, (pwr & ~0x3u) | 1u);
    pwr = vcn_rreg(st, 0x0002u);
    pwr |= (1u << 2) | (1u << 8);
    vcn_wreg(st, 0x0002u, pwr);

    volatile uint32_t *sram = (volatile uint32_t *)(_vram + st->vram_off + VCN_DPG_OFFSET);
    for(uint32_t i = 0; i < 64u * 2u; i++)
        sram[i] = 0;
    struct vcn_dpg_list l = { .buf = sram, .n = 0 };

    /* VCPU_CNTL with PRB timeout + clock + reset held */
    uint32_t v = (0xffu << 20) | (1u << 9) | (1u << 28);
    vcn_dpg_add(st, &l, 0x0196u, v);
    vcn_dpg_add(st, &l, 0x00e1u, 0);

    vcn_dpg_add(st, &l, 0x02b0u,
            (1u << 8) | (1u << 9) | (1u << 14) | (1u << 12) |
            (1u << 13) | (1u << 21) | 0x8u | 0x00100000u);
    vcn_dpg_add(st, &l, 0x01d4u, 0x2u << 3);
    vcn_dpg_add(st, &l, 0x01d6u,
            (1u << 6) | (2u << 12) | (3u << 18) | (4u << 24));
    vcn_dpg_add(st, &l, 0x01d8u,
            (1u << 6) | (2u << 12) | (3u << 18) | (4u << 24));
    vcn_dpg_add(st, &l, 0x01dau, (0u << 0) | (1u << 3) | (2u << 6));

    uint64_t stack_gva, ctx_gva, fw_shared_gva;
    if(st->direct_fw) {
        /* direct mode is not used with DPG */
        stack_gva = st->vcpu_gva + st->fw_page;
        ctx_gva = stack_gva + 0x20000ULL;
        fw_shared_gva = st->vcpu_gva + st->fw_shared_off;
    } else {
        stack_gva = st->vcpu_gva;
        ctx_gva = st->vcpu_gva + 0x20000ULL;
        fw_shared_gva = st->vcpu_gva + st->fw_shared_off;
    }

    /* cache window 0: fw */
    if(st->direct_fw) {
        vcn_dpg_add(st, &l, 0x0244u, (uint32_t)st->vcpu_gva);
        vcn_dpg_add(st, &l, 0x0245u, (uint32_t)(st->vcpu_gva >> 32));
        vcn_dpg_add(st, &l, 0x0180u, 256u >> 3);
        vcn_dpg_add(st, &l, 0x0181u, st->fw_page);
    } else {
        vcn_dpg_add(st, &l, 0x0244u, 0);
        vcn_dpg_add(st, &l, 0x0245u, 0);
        vcn_dpg_add(st, &l, 0x0180u, 0);
        vcn_dpg_add(st, &l, 0x0181u, 0);
    }

    /* cache window 1: stack */
    if(st->direct_fw) {
        vcn_dpg_add(st, &l, 0x0270u, (uint32_t)stack_gva);
        vcn_dpg_add(st, &l, 0x0271u, (uint32_t)(stack_gva >> 32));
        vcn_dpg_add(st, &l, 0x0182u, 0);
    } else {
        vcn_dpg_add(st, &l, 0x0270u, 0);
        vcn_dpg_add(st, &l, 0x0271u, 0);
        vcn_dpg_add(st, &l, 0x0182u, 0);
    }
    vcn_dpg_add(st, &l, 0x0183u, 0x00020000u);

    /* cache window 2: context */
    vcn_dpg_add(st, &l, 0x0274u, (uint32_t)ctx_gva);
    vcn_dpg_add(st, &l, 0x0275u, (uint32_t)(ctx_gva >> 32));
    vcn_dpg_add(st, &l, 0x0184u, 0);
    vcn_dpg_add(st, &l, 0x0185u, 0x00080000u);

    /* non-cache window */
    vcn_dpg_add(st, &l, 0x0240u, (uint32_t)fw_shared_gva);
    vcn_dpg_add(st, &l, 0x0241u, (uint32_t)(fw_shared_gva >> 32));
    vcn_dpg_add(st, &l, 0x0192u, 0);
    vcn_dpg_add(st, &l, 0x0193u, 0x00001000u);

    vcn_dpg_add(st, &l, 0x0042u, bsp_amdgpu_rreg(_gc0 + 0x13deu));

    v = (0xffu << 20) | (1u << 9); /* release VCPU reset */
    vcn_dpg_add(st, &l, 0x0196u, v);
    uint32_t lmi2 = 0x1fu << 17; /* RE_OFLD_MIF_WR_REQ_NUM */
    vcn_dpg_add(st, &l, 0x02aeu, lmi2);
    vcn_dpg_add(st, &l, 0x00e1u, 1u << 1);

    /* Reload the VCN register list through PSP (GFX_FW_TYPE_VCN{0,1}_RAM). */
    __sync_synchronize();
    if(l.n > 0)
        (void)sram[l.n * 2u - 1u];
    uint64_t mc = comp_mc(st->vram_off + VCN_DPG_OFFSET);
    uint8_t payload[16];
    for(uint32_t i = 0; i < 4; i++) {
        payload[i] = (uint8_t)(mc >> (i * 8));
        payload[4 + i] = (uint8_t)(mc >> (32 + i * 8));
        payload[8 + i] = (uint8_t)((l.n * 8u) >> (i * 8));
        payload[12 + i] = (uint8_t)((inst == 0 ? 49u : 50u) >> (i * 8));
    }
    struct psp_result res;
    int r = psp_submit_simple_resp(0x06u, payload, sizeof(payload), &res);
    printf("amdgpu-vcn: sram cmd r=%d st=%x n=%u mc=%llx\n",
            r, (unsigned)res.status, (unsigned)l.n,
            (unsigned long long)mc);
    if(r != 0 || res.status != 0)
        return -1;
    for(uint32_t i = 0; i < 8u && i < l.n; i++)
        printf("amdgpu-vcn:   [%u] off=%x val=%08x\n", (unsigned)i,
                (unsigned)sram[i * 2u], (unsigned)sram[i * 2u + 1u]);
    {
        uint32_t nz = 0, first = 0;
        for(uint32_t i = 0; i < 0xa0000u; i++) {
            if(st->vcpu[i] != 0) {
                if(nz == 0) first = i;
                nz++;
            }
        }
        printf("amdgpu-vcn: memscan vcpu nonzero=%u first=%x fwsh=%08x/%08x/%08x\n",
                (unsigned)nz, (unsigned)first,
                (unsigned)get32(st->vcpu + st->fw_shared_off, 0),
                (unsigned)get32(st->vcpu + st->fw_shared_off, 16),
                (unsigned)get32(st->vcpu + st->fw_shared_off, 17));
    }
    printf("amdgpu-vcn: after sram lmi_ctrl=%08x rbsize=%08x mux=%08x pwr=%08x\n",
            (unsigned)vcn_rreg(st, 0x02b0u),
            (unsigned)vcn_rreg(st, 0x00ecu),
            (unsigned)vcn_rreg(st, 0x01dau),
            (unsigned)vcn_rreg(st, 0x0002u));
    /* Ring setup runs after PSP has powered up the VCN domain. */
    vcn_wreg(st, 0x00eau, (uint32_t)st->ring_gva);
    vcn_wreg(st, 0x00ebu, (uint32_t)(st->ring_gva >> 32));
    vcn_wreg(st, 0x00ecu, VCN_RING_DWORDS);
    uint32_t tmp = vcn_rreg(st, 0x0085u);
    tmp &= ~(1u << 2);
    vcn_wreg(st, 0x0085u, tmp);
    volatile uint8_t *sh = st->vcpu + st->fw_shared_off;
    put32(sh, 17, get32(sh, 17) | 1u);
    vcn_wreg(st, 0x00acu, 0);
    vcn_wreg(st, 0x00adu, 0);
    tmp = vcn_rreg(st, 0x00acu);
    vcn_wreg(st, 0x00adu, tmp);
    st->wptr = vcn_rreg(st, 0x00adu);
    tmp = vcn_rreg(st, 0x0085u);
    tmp |= (1u << 2);
    vcn_wreg(st, 0x0085u, tmp);
    put32(sh, 17, get32(sh, 17) & ~3u);
    vcn_wreg(st, 0x0072u, (st->doorbell << 2) | (1u << 30));
    __sync_synchronize();
    uint32_t dbc0 = vcn_rreg(st, 0x0072u);
    printf("amdgpu-vcn: dbctrl_after_start=%08x db_base=%llx doorbell=%x\n",
            (unsigned)dbc0,
            (unsigned long long)bsp_amdgpu_doorbell_base(),
            (unsigned)st->doorbell);
    printf("amdgpu-vcn: start_dpg inst=%u entries=%u pwr=%08x rb_en=%08x rptr=%08x\n",
            (unsigned)inst, (unsigned)l.n, (unsigned)vcn_rreg(st, 0x0002u),
            (unsigned)vcn_rreg(st, 0x0085u),
            (unsigned)vcn_rreg(st, 0x00acu));
    printf("amdgpu-vcn: rb base=%08x:%08x size=%x status=%08x vcpu=%08x c0=%08x:%08x\n",
            (unsigned)vcn_rreg(st, 0x00ebu), (unsigned)vcn_rreg(st, 0x00eau),
            (unsigned)vcn_rreg(st, 0x00ecu), (unsigned)vcn_rreg(st, 0x0143u),
            (unsigned)vcn_rreg(st, 0x0196u),
            (unsigned)vcn_rreg(st, 0x0245u), (unsigned)vcn_rreg(st, 0x0244u));
    return 0;
}

static void vcn_disable_clock_gating(struct vcn_state *st) {
    uint32_t data = vcn_rreg(st, 0x00c2u);
    data &= ~0x00000001u;
    data = (data & ~0x000007c0u) | (1u << 2) | (4u << 6);
    data &= ~0xfffff800u;
    vcn_wreg(st, 0x00c2u, data);
    data = vcn_rreg(st, 0x00c1u);
    data &= ~0x007fffffu;
    vcn_wreg(st, 0x00c1u, data);
    for(int i = 0; i < 1000; i++) {
        if((vcn_rreg(st, 0x00c1u) & 0x007fffffu) == 0)
            break;
        usleep(100);
    }
}

static void vcn_power_on_dldo(struct vcn_state *st) {
    /* Strix Halo has VCN PG support (soc21 pg_flags), so follow that branch. */
    vcn_wreg(st, 0x0064u, 1u << 6); /* ONO2 config 1 */
    for(int i = 0; i < 1000; i++) {
        if((vcn_rreg(st, 0x0065u) & (1u << 3)) == 0)
            break;
        usleep(100);
    }
    vcn_wreg(st, 0x0064u, 2u << 8); /* ONO3 config 2 */
    for(int i = 0; i < 1000; i++) {
        if((vcn_rreg(st, 0x0065u) & (1u << 4)) != 0)
            break;
        usleep(100);
    }
    vcn_wreg(st, 0x0064u, 2u << 10); /* ONO4 config 2 */
    for(int i = 0; i < 1000; i++) {
        if((vcn_rreg(st, 0x0065u) & (1u << 5)) != 0)
            break;
        usleep(100);
    }
    vcn_wreg(st, 0x0064u, 2u << 12); /* ONO5 config 2 */
    for(int i = 0; i < 1000; i++) {
        if((vcn_rreg(st, 0x0065u) & (1u << 6)) != 0)
            break;
        usleep(100);
    }
    uint32_t data = vcn_rreg(st, 0x0002u);
    data &= ~0x107u; /* non-DPG: clear PG_MODE */
    data |= 0x2u | 0x100u;
    vcn_wreg(st, 0x0002u, data);
    __sync_synchronize();
}

static int vcn_start_direct(struct vcn_state *st) {
    uint32_t inst = st->inst;
    if(vcn_power_up(inst) != 0)
        return -1;
    vcn_power_on_dldo(st);
    vcn_disable_clock_gating(st);
    printf("amdgpu-vcn: start inst=%u pwr=%08x dldo=%08x st=%08x\n",
            (unsigned)inst, (unsigned)vcn_rreg(st, 0x0002u),
            (unsigned)vcn_rreg(st, 0x0065u),
            (unsigned)vcn_rreg(st, 0x0143u));

    /* Keep the VCN clock domain out of reset and disable static gating. */
    uint32_t tmp = vcn_rreg(st, 0x0143u);
    vcn_wreg(st, 0x0143u, tmp | 0x4u); /* UVD_STATUS__UVD_BUSY */

    tmp = vcn_rreg(st, 0x0196u);
    tmp |= (1u << 9); /* UVD_VCPU_CNTL__CLK_EN */
    vcn_wreg(st, 0x0196u, tmp);

    tmp = vcn_rreg(st, 0x00e1u);
    tmp &= ~(1u << 1); /* UVD_MASTINT_EN__VCPU_EN */
    vcn_wreg(st, 0x00e1u, tmp);

    tmp = vcn_rreg(st, 0x02aeu);
    tmp &= ~(1u << 8); /* UVD_LMI_CTRL2__STALL_ARB_UMC */
    vcn_wreg(st, 0x02aeu, tmp);

    tmp = vcn_rreg(st, 0x0147u);
    tmp &= ~((1u << 2) | (1u << 13)); /* LMI / LMI_UMC soft reset */
    vcn_wreg(st, 0x0147u, tmp);

    tmp = vcn_rreg(st, 0x02b0u);
    tmp |= (1u << 8) | (1u << 12) | (1u << 13) | (1u << 21);
    vcn_wreg(st, 0x02b0u, tmp);

    tmp = vcn_rreg(st, 0x01d4u);
    tmp &= ~(0x38u << 0);
    tmp |= (0x2u << 3); /* replacement mode */
    vcn_wreg(st, 0x01d4u, tmp);
    vcn_wreg(st, 0x01d6u,
            (1u << 6) | (2u << 12) | (3u << 18) | (4u << 24));
    vcn_wreg(st, 0x01d8u,
            (1u << 6) | (2u << 12) | (3u << 18) | (4u << 24));
    vcn_wreg(st, 0x01dau, (0u << 0) | (1u << 3) | (2u << 6));

    /* Memory controller windows: fw (TMR or direct vcpu page), stack/context, fw_shared. */
    uint32_t fw_cache_size = st->fw_page;
    uint64_t stack_gva, ctx_gva, fw_shared_gva;
    if(st->direct_fw) {
        vcn_wreg(st, 0x0244u, (uint32_t)st->vcpu_gva);
        vcn_wreg(st, 0x0245u, (uint32_t)(st->vcpu_gva >> 32));
        vcn_wreg(st, 0x0180u, 256u >> 3);
        stack_gva = st->vcpu_gva + st->fw_page;
        ctx_gva = stack_gva + 0x20000ULL;
        fw_shared_gva = st->vcpu_gva + st->fw_shared_off;
    } else {
        vcn_wreg(st, 0x0244u, st->tmr_lo);
        vcn_wreg(st, 0x0245u, st->tmr_hi);
        vcn_wreg(st, 0x0180u, 0);
        stack_gva = st->vcpu_gva;
        ctx_gva = st->vcpu_gva + 0x20000ULL;
        fw_shared_gva = st->vcpu_gva + 0xa0000ULL;
    }
    vcn_wreg(st, 0x0181u, fw_cache_size);

    vcn_wreg(st, 0x0270u, (uint32_t)stack_gva);
    vcn_wreg(st, 0x0271u, (uint32_t)(stack_gva >> 32));
    vcn_wreg(st, 0x0182u, 0);
    vcn_wreg(st, 0x0183u, 0x00020000u);

    vcn_wreg(st, 0x0274u, (uint32_t)ctx_gva);
    vcn_wreg(st, 0x0275u, (uint32_t)(ctx_gva >> 32));
    vcn_wreg(st, 0x0184u, 0);
    vcn_wreg(st, 0x0185u, 0x00080000u);

    vcn_wreg(st, 0x0240u, (uint32_t)fw_shared_gva);
    vcn_wreg(st, 0x0241u, (uint32_t)(fw_shared_gva >> 32));
    vcn_wreg(st, 0x0192u, 0);
    vcn_wreg(st, 0x0193u, 0x00001000u);

    vcn_wreg(st, 0x0042u, bsp_amdgpu_rreg(_gc0 + 0x13deu));

    tmp = vcn_rreg(st, 0x0106u);
    tmp &= ~(1u << 3); /* UVD_RB_ARB_CTRL__VCPU_DIS */
    vcn_wreg(st, 0x0106u, tmp);

    tmp = vcn_rreg(st, 0x0196u);
    tmp &= ~(1u << 28); /* UVD_VCPU_CNTL__BLK_RST */
    vcn_wreg(st, 0x0196u, tmp);
    usleep(1000);
    printf("amdgpu-vcn: after vcpu release status=%08x vcpu=%08x lmi=%08x\n",
            (unsigned)vcn_rreg(st, 0x0143u),
            (unsigned)vcn_rreg(st, 0x0196u),
            (unsigned)vcn_rreg(st, 0x02b1u));

    int ready = 0;
    for(int retry = 0; retry < 10 && !ready; retry++) {
        for(int k = 0; k < 100; k++) {
            uint32_t status = vcn_rreg(st, 0x0143u);
            if(status & 2u) {
                ready = 1;
                break;
            }
            usleep(10000);
        }
        if(!ready) {
            tmp = vcn_rreg(st, 0x0196u);
            vcn_wreg(st, 0x0196u, tmp | (1u << 28));
            usleep(10000);
            tmp = vcn_rreg(st, 0x0196u);
            vcn_wreg(st, 0x0196u, tmp & ~(1u << 28));
            usleep(10000);
        }
    }
    if(!ready) {
        printf("amdgpu-vcn: inst=%u VCPU not responding status=%08x vcpu=%08x\n",
                (unsigned)inst, (unsigned)vcn_rreg(st, 0x0143u),
                (unsigned)vcn_rreg(st, 0x0196u));
        printf("amdgpu-vcn: dbg lmi_ctrl=%08x lmi2=%08x soft=%08x pwr=%08x dldo=%08x\n",
                (unsigned)vcn_rreg(st, 0x02b0u),
                (unsigned)vcn_rreg(st, 0x02aeu),
                (unsigned)vcn_rreg(st, 0x0147u),
                (unsigned)vcn_rreg(st, 0x0002u),
                (unsigned)vcn_rreg(st, 0x0065u));
        printf("amdgpu-vcn: dbg cache0=%08x:%08x off=%x size=%x c1=%08x:%08x c2=%08x:%08x nc0=%08x:%08x\n",
                (unsigned)vcn_rreg(st, 0x0245u), (unsigned)vcn_rreg(st, 0x0244u),
                (unsigned)vcn_rreg(st, 0x0180u), (unsigned)vcn_rreg(st, 0x0181u),
                (unsigned)vcn_rreg(st, 0x0271u), (unsigned)vcn_rreg(st, 0x0270u),
                (unsigned)vcn_rreg(st, 0x0275u), (unsigned)vcn_rreg(st, 0x0274u),
                (unsigned)vcn_rreg(st, 0x0241u), (unsigned)vcn_rreg(st, 0x0240u));
        return -1;
    }

    tmp = vcn_rreg(st, 0x00e1u);
    tmp |= (1u << 1); /* UVD_MASTINT_EN__VCPU_EN */
    vcn_wreg(st, 0x00e1u, tmp);

    tmp = vcn_rreg(st, 0x0143u);
    tmp &= ~0x4u; /* clear UVD_STATUS__UVD_BUSY */
    vcn_wreg(st, 0x0143u, tmp);

    vcn_wreg(st, 0x0072u, (st->doorbell << 2) | (1u << 30));
    vcn_wreg(st, 0x00eau, (uint32_t)st->ring_gva);
    vcn_wreg(st, 0x00ebu, (uint32_t)(st->ring_gva >> 32));
    vcn_wreg(st, 0x00ecu, VCN_RING_DWORDS);

    tmp = vcn_rreg(st, 0x0085u);
    tmp &= ~(1u << 2); /* VCN_RB_ENABLE__RB1_EN */
    vcn_wreg(st, 0x0085u, tmp);

    volatile uint8_t *sh = st->vcpu + st->fw_shared_off;
    put32(sh, 17, get32(sh, 17) & ~0x3u); /* clear queue_mode flags */
    put32(sh, 17, get32(sh, 17) | 1u); /* FW_QUEUE_RING_RESET */

    vcn_wreg(st, 0x00acu, 0); /* RB_RPTR */
    vcn_wreg(st, 0x00adu, 0); /* RB_WPTR */
    tmp = vcn_rreg(st, 0x00acu);
    vcn_wreg(st, 0x00adu, tmp);
    st->wptr = vcn_rreg(st, 0x00adu);

    tmp = vcn_rreg(st, 0x0085u);
    tmp |= (1u << 2);
    vcn_wreg(st, 0x0085u, tmp);
    put32(sh, 17, get32(sh, 17) & ~0x3u); /* clear RING_RESET|DPG_HOLD_OFF */
    __sync_synchronize();
    (void)vcn_rreg(st, 0x0085u);
    return 0;
}

static int vcn_start(struct vcn_state *st) {
    if(!st->direct_fw)
        return vcn_start_dpg(st);
    return vcn_start_direct(st);
}

int32_t bsp_amdgpu_vcn_init(uint32_t inst) {
    if(inst >= 2u)
        return -1;
    if(gpu_platform_init() != 0)
        return -1;
    struct vcn_state *st = &_vcn[inst];
    if(st->inited)
        return 0;
    bsp_amdgpu_ip_t ip;
    if(bsp_amdgpu_discovery_ip(_disc, sizeof(_disc), 0, VCN_HW_ID,
                (uint8_t)inst, &ip) != 0 || ip.base_count < 2) {
        printf("amdgpu-vcn: no VCN instance %u\n", (unsigned)inst);
        return -1;
    }
    if(vcn_map_doorbells() != 0) {
        printf("amdgpu-vcn: doorbell map failed\n");
        return -1;
    }
    if(vcn_setup_nbio_doorbells(inst) != 0)
        printf("amdgpu-vcn: NBIO doorbell setup failed\n");
    st->inst = inst;
    st->base = bsp_amdgpu_ip_reg_base(&ip, 1);
    st->ip_major = ip.major;
    st->ip_minor = ip.minor;
    st->ip_rev = ip.revision;
    st->doorbell = (VCN_DOORBELL_ROOT_IDX << 1) + 2u + 8u * inst;

    uint32_t off = VCN_VRAM_BASE + inst * VCN_VRAM_STRIDE;
    st->vram_off = off;
    if(st->dma_va == 0) {
        ewokos_addr_t dv = dma_alloc(VCN_DMA_SIZE);
        if(dv == 0) {
            printf("amdgpu-vcn: dma alloc failed\n");
            return -1;
        }
        ewokos_addr_t dp = dma_phy_addr(dv);
        if(dp == 0) {
            dma_free(dv);
            return -1;
        }
        uint64_t dg = gart_map_phys((uint64_t)dp, VCN_DMA_SIZE);
        if(dg == 0) {
            printf("amdgpu-vcn: GART map failed inst=%u\n", (unsigned)inst);
            dma_free(dv);
            return -1;
        }
        mmhub_tlb_invalidate();
        st->dma_va = dv;
        st->dma_gva = dg;
        printf("amdgpu-vcn: dma va=%llx pa=%llx gva=%llx\n",
                (unsigned long long)dv, (unsigned long long)dp,
                (unsigned long long)dg);
        uint64_t slot = (dg - GCVM_GART_START) >> 12;
        volatile uint64_t *gt = (volatile uint64_t *)(_vram + GCVM_GART_OFF);
        printf("amdgpu-vcn: gart mmhub=%x pdb=%x/%x gs=%x/%x c0=%x pte[%llx]=%llx\n",
                (unsigned)_mmhub1,
                (unsigned)bsp_amdgpu_rreg(_mmhub1 + 0x8acu),
                (unsigned)bsp_amdgpu_rreg(_mmhub1 + 0x8abu),
                (unsigned)bsp_amdgpu_rreg(_mmhub1 + 0x8ccu),
                (unsigned)bsp_amdgpu_rreg(_mmhub1 + 0x8cbu),
                (unsigned)bsp_amdgpu_rreg(_mmhub1 + 0x840u),
                (unsigned long long)slot,
                (unsigned long long)gt[slot]);
    }
    st->vcpu_gva = comp_mc(off);
    st->ring_gva = st->dma_gva + VCN_DMA_RING_OFF;
    st->map_gva = st->vcpu_gva;
    st->vcpu = _vram + off;
    st->ring = (volatile uint32_t *)(uintptr_t)(st->dma_va + VCN_DMA_RING_OFF);
    for(uint32_t i = 0; i < 0x110000u; i++)
        st->vcpu[i] = 0;
    for(uint32_t i = 0; i < VCN_RING_DWORDS; i++)
        st->ring[i] = 0;
    if(vcn_psp_load_fw(st) != 0) {
        printf("amdgpu-vcn: PSP fw load failed, trying direct load\n");
        if(vcn_read_fw_direct(st, st->vcpu) != 0)
            return -1;
    }
    volatile uint8_t *sh = st->vcpu + st->fw_shared_off;
    put32(sh, 0, (1u << 2) | (1u << 11) | (1u << 4)); /* unified + SMU DPM + DRM key */
    put32(sh, 17, 0);
    sh[16] = 1;  /* sq.is_enabled */
    sh[120] = 1; /* smu_interface_type = APU */
    sh[124] = 2; /* drm key wa method */
    __sync_synchronize();

    if(vcn_start(st) != 0) {
        printf("amdgpu-vcn: start failed inst=%u\n", (unsigned)inst);
        return -1;
    }
    st->inited = 1;
    printf("amdgpu-vcn: inst=%u ip=%u.%u.%u base=%05x gva=%llx db=%x ready\n",
            (unsigned)inst, (unsigned)st->ip_major, (unsigned)st->ip_minor,
            (unsigned)st->ip_rev, (unsigned)st->base,
            (unsigned long long)st->map_gva, (unsigned)st->doorbell);
    return 0;
}

int32_t bsp_amdgpu_vcn_ring_test(uint32_t inst) {
    if(inst >= 2u || !_vcn[inst].inited)
        return -1;
    struct vcn_state *st = &_vcn[inst];
    uint32_t old_rptr = vcn_rreg(st, 0x00acu);
    uint32_t wptr = st->wptr;
    uint32_t slot = wptr & (VCN_RING_DWORDS - 1u);
    st->ring[slot] = 0x00000001u; /* VCN_ENC_CMD_END */
    for(uint32_t i = 1; i < 64u; i++)
        st->ring[(wptr + i) & (VCN_RING_DWORDS - 1u)] = 0u; /* NO_OP pad to 64 dw */
    __sync_synchronize();
    (void)st->ring[(wptr + 63u) & (VCN_RING_DWORDS - 1u)];
    wptr = (wptr + 64u) & (VCN_RING_DWORDS - 1u);
    st->wptr = wptr;
    _vcn_db[st->doorbell] = wptr;
    __sync_synchronize();
    usleep(5000);
    int moved = 0;
    for(int i = 0; i < 2000; i++) {
        if(vcn_rreg(st, 0x00acu) != old_rptr) {
            moved = 1;
            break;
        }
        usleep(1000);
    }
    printf("amdgpu-vcn: ring test inst=%u rptr=%08x old=%08x wptr=%08x moved=%d status=%08x pwr=%08x dbctrl=%08x\n",
            (unsigned)inst, (unsigned)vcn_rreg(st, 0x00acu),
            (unsigned)old_rptr, (unsigned)wptr, moved,
            (unsigned)vcn_rreg(st, 0x0143u), (unsigned)vcn_rreg(st, 0x0002u),
            (unsigned)vcn_rreg(st, 0x0072u));
    return moved ? 0 : -1;
}


#define VCN_IB_MSG_CREATE_OFF  0x00240000u
#define VCN_IB_MSG_DESTROY_OFF 0x00241000u
#define VCN_IB_BUF_OFF         0x00242000u
#define VCN_IB_FENCE_OFF       0x00243000u

static int vcn_ib_submit_and_wait(struct vcn_state *st, uint32_t msg_off,
        uint32_t ib_off, uint32_t fence_off, uint32_t seq, uint32_t msg_handle) {
    volatile uint32_t *msg = (volatile uint32_t *)(uintptr_t)(st->dma_va + msg_off);
    volatile uint32_t *ib = (volatile uint32_t *)(uintptr_t)(st->dma_va + ib_off);
    volatile uint32_t *fence = (volatile uint32_t *)(uintptr_t)(st->dma_va + fence_off);
    uint64_t msg_gva = st->dma_gva + msg_off;
    uint64_t ib_gva = st->dma_gva + ib_off;
    uint64_t fence_gva = st->dma_gva + fence_off;
    for(uint32_t i = 0; i < 72u; i++) ib[i] = 0;
    if(msg_handle == 1u) {
        msg[0]=0x28; msg[1]=0x38; msg[2]=1; msg[3]=0; msg[4]=1; msg[5]=0;
        msg[6]=1; msg[7]=0x28; msg[8]=0x10; msg[9]=0; msg[10]=7; msg[11]=0;
        msg[12]=0x780; msg[13]=0x440;
    } else {
        msg[0]=0x28; msg[1]=0x18; msg[2]=0; msg[3]=2; msg[4]=1; msg[5]=0;
    }
    /* Unified queue decode IB: header 8 dw + 2 + 33 decode buffer = 43 dw */
    ib[0]=0x10; ib[1]=0x30000002; ib[2]=0; ib[3]=39;
    ib[4]=0x10; ib[5]=0x30000001; ib[6]=3; ib[7]=39u*4u;
    ib[8]=140; ib[9]=1;
    ib[10]=1; ib[11]=(uint32_t)(msg_gva>>32); ib[12]=(uint32_t)msg_gva;
    for(uint32_t i=13;i<43;i++) ib[i]=0;
    uint32_t sum=0; for(uint32_t i=0;i<39;i++) sum += ib[4+i];
    ib[2]=sum;
    __sync_synchronize();
    for(uint32_t i=0;i<1024u;i++) fence[i]=0;
    __sync_synchronize();
    uint32_t w = st->wptr;
    volatile uint32_t *ring = st->ring;
    uint32_t mask = VCN_RING_DWORDS - 1u;
    ring[(w+0)&mask]=2; ring[(w+1)&mask]=0;
    ring[(w+2)&mask]=(uint32_t)ib_gva; ring[(w+3)&mask]=(uint32_t)(ib_gva>>32);
    ring[(w+4)&mask]=43;
    ring[(w+5)&mask]=3;
    ring[(w+6)&mask]=(uint32_t)fence_gva; ring[(w+7)&mask]=(uint32_t)(fence_gva>>32);
    ring[(w+8)&mask]=seq; ring[(w+9)&mask]=4;
    ring[(w+10)&mask]=1;
    for(uint32_t i=11;i<64;i++) ring[(w+i)&mask]=0;
    __sync_synchronize();
    (void)ring[(w+63)&mask]; (void)ib[42]; (void)msg[13];
    w = (w+64u)&mask; st->wptr=w;
    _vcn_db[st->doorbell]=w;
    __sync_synchronize();
    int ok=0;
    for(int i=0;i<3000;i++) {
        if(fence[0] == seq) { ok=1; break; }
        usleep(1000);
    }
    printf("amdgpu-vcn: ib handle=%u seq=%u ok=%d fence=%08x msg0=%08x msg1=%08x msg2=%08x msg3=%08x pwr=%08x status=%08x rptr=%08x wptr=%08x\n",
            (unsigned)msg_handle, (unsigned)seq, ok,
            (unsigned)fence[0], (unsigned)msg[0], (unsigned)msg[1],
            (unsigned)msg[2], (unsigned)msg[3],
            (unsigned)vcn_rreg(st,0x2u), (unsigned)vcn_rreg(st,0x143u),
            (unsigned)vcn_rreg(st,0xacu), (unsigned)vcn_rreg(st,0xadu));
    return ok ? 0 : -1;
}

int32_t bsp_amdgpu_vcn_ib_test(uint32_t inst) {
    if(inst >= 2u || !_vcn[inst].inited)
        return -1;
    struct vcn_state *st = &_vcn[inst];
    int r1 = vcn_ib_submit_and_wait(st, VCN_IB_MSG_CREATE_OFF,
            VCN_IB_BUF_OFF, VCN_IB_FENCE_OFF, 1, 1);
    int r2 = vcn_ib_submit_and_wait(st, VCN_IB_MSG_DESTROY_OFF,
            VCN_IB_BUF_OFF, VCN_IB_FENCE_OFF, 2, 2);
    return (r1 == 0 && r2 == 0) ? 0 : -1;
}


#define VCN_DEC_MSG_OFF     0x000000u
#define VCN_DEC_SESS_OFF    0x010000u
#define VCN_DEC_CTX_OFF     0x030000u
#define VCN_DEC_BS_OFF      0x140000u
#define VCN_DEC_TARGET_OFF  0x150000u
#define VCN_DEC_DPB_OFF     0x180000u
#define VCN_DEC_IB_OFF      0x1b0000u
#define VCN_DEC_FENCE_OFF   0x1b1000u
#define VCN_DEC_SLOTS_OFF   0x220000u
#define VCN_DEC_MSG_BYTES   0x2be0u
#define VCN_DEC_SESS_BYTES  0x20000u
#define VCN_DEC_CTX_BYTES   0xcc000u
#define VCN_DEC_BS_BYTES    0x6000u
#define VCN_DEC_SURF_BYTES  0x18000u
#define VCN_DEC_W           256u
#define VCN_DEC_H           256u
#define VCN_DEC_PITCH       256u
#define VCN_DEC_UVPITCH     128u

static void vcn_put32(volatile uint8_t *p, uint32_t off, uint32_t v) {
    p[off] = (uint8_t)v; p[off+1] = (uint8_t)(v>>8);
    p[off+2] = (uint8_t)(v>>16); p[off+3] = (uint8_t)(v>>24);
}
static void vcn_bzero(volatile uint8_t *p, uint32_t n) {
    for(uint32_t i=0;i<n;i++) p[i]=0;
}
static uint32_t vcn_sum_bytes(volatile uint8_t *p, uint32_t n) {
    uint32_t s=0; for(uint32_t i=0;i<n;i++) s += p[i]; return s;
}

static int vcn_dec_submit(struct vcn_state *st, uint32_t flags,
        uint64_t msg_gva, uint64_t sess_gva, uint64_t target_gva,
        uint64_t bs_gva, uint64_t ctx_gva, uint64_t fb_gva, uint64_t it_gva,
        uint32_t seq) {
    volatile uint32_t *ib = (volatile uint32_t *)(uintptr_t)(st->dma_va + VCN_DEC_IB_OFF);
    volatile uint32_t *fence = (volatile uint32_t *)(uintptr_t)(st->dma_va + VCN_DEC_FENCE_OFF);
    uint64_t ib_gva = st->dma_gva + VCN_DEC_IB_OFF;
    uint64_t fence_gva = st->dma_gva + VCN_DEC_FENCE_OFF;
    for(uint32_t i=0;i<72u;i++) ib[i]=0;
    ib[0]=0x10; ib[1]=0x30000002; ib[2]=0; ib[3]=39;
    ib[4]=0x10; ib[5]=0x30000001; ib[6]=3; ib[7]=39u*4u;
    ib[8]=140; ib[9]=1; /* decode buffer package */
    volatile uint32_t *db = &ib[10];
    db[0]=flags;
    db[1]=(uint32_t)(msg_gva>>32); db[2]=(uint32_t)msg_gva;
    db[5]=(uint32_t)(target_gva>>32); db[6]=(uint32_t)target_gva;
    db[7]=(uint32_t)(sess_gva>>32); db[8]=(uint32_t)sess_gva;
    db[9]=(uint32_t)(bs_gva>>32); db[10]=(uint32_t)bs_gva;
    db[11]=(uint32_t)(ctx_gva>>32); db[12]=(uint32_t)ctx_gva;
    db[13]=(uint32_t)(fb_gva>>32); db[14]=(uint32_t)fb_gva;
    db[21]=(uint32_t)(it_gva>>32); db[22]=(uint32_t)it_gva;
    uint32_t sum=0; for(uint32_t i=0;i<39u;i++) sum += ib[4+i];
    ib[2]=sum;
    for(uint32_t i=0;i<1024u;i++) fence[i]=0;
    __sync_synchronize();
    uint32_t w=st->wptr;
    volatile uint32_t *ring=st->ring;
    uint32_t mask=VCN_RING_DWORDS-1u;
    ring[(w+0)&mask]=2; ring[(w+1)&mask]=0;
    ring[(w+2)&mask]=(uint32_t)ib_gva; ring[(w+3)&mask]=(uint32_t)(ib_gva>>32);
    ring[(w+4)&mask]=43;
    ring[(w+5)&mask]=3;
    ring[(w+6)&mask]=(uint32_t)fence_gva; ring[(w+7)&mask]=(uint32_t)(fence_gva>>32);
    ring[(w+8)&mask]=seq; ring[(w+9)&mask]=4;
    ring[(w+10)&mask]=1;
    for(uint32_t i=11;i<64u;i++) ring[(w+i)&mask]=0;
    __sync_synchronize();
    (void)ring[(w+63)&mask]; (void)ib[42];
    w=(w+64u)&mask; st->wptr=w;
    _vcn_db[st->doorbell]=w;
    __sync_synchronize();
    int ok=0;
    for(int i=0;i<3000;i++){ if(fence[0]==seq){ok=1;break;} usleep(1000); }
    printf("amdgpu-vcn: dec submit seq=%u flags=%x ok=%d fence=%08x\n",
            (unsigned)seq,(unsigned)flags,ok,(unsigned)fence[0]);
    return ok?0:-1;
}

int32_t bsp_amdgpu_vcn_decode_test(uint32_t inst) {
    if(inst >= 2u || !_vcn[inst].inited) return -1;
    struct vcn_state *st = &_vcn[inst];
    volatile uint8_t *msg = (volatile uint8_t *)(uintptr_t)(st->dma_va + VCN_DEC_MSG_OFF);
    volatile uint8_t *sess = (volatile uint8_t *)(uintptr_t)(st->dma_va + VCN_DEC_SESS_OFF);
    volatile uint8_t *ctx = (volatile uint8_t *)(uintptr_t)(st->dma_va + VCN_DEC_CTX_OFF);
    volatile uint8_t *bs = (volatile uint8_t *)(uintptr_t)(st->dma_va + VCN_DEC_BS_OFF);
    volatile uint8_t *target = (volatile uint8_t *)(uintptr_t)(st->dma_va + VCN_DEC_TARGET_OFF);
    volatile uint8_t *dpb = (volatile uint8_t *)(uintptr_t)(st->dma_va + VCN_DEC_DPB_OFF);
    uint64_t msg_gva = st->dma_gva + VCN_DEC_MSG_OFF;
    uint64_t sess_gva = st->dma_gva + VCN_DEC_SESS_OFF;
    uint64_t ctx_gva = st->dma_gva + VCN_DEC_CTX_OFF;
    uint64_t bs_gva = st->dma_gva + VCN_DEC_BS_OFF;
    uint64_t target_gva = st->dma_gva + VCN_DEC_TARGET_OFF;
    uint64_t dpb_gva = st->dma_gva + VCN_DEC_DPB_OFF;
    uint64_t fb_gva = msg_gva + 0x2000u;
    uint64_t it_gva = msg_gva + 0x2800u;
    vcn_bzero(sess, VCN_DEC_SESS_BYTES);
    vcn_bzero(ctx, VCN_DEC_CTX_BYTES);
    vcn_bzero(target, VCN_DEC_SURF_BYTES);
    vcn_bzero(dpb, VCN_DEC_SURF_BYTES);

    /* Mesa-style create session message */
    vcn_bzero(msg, VCN_DEC_MSG_BYTES);
    vcn_put32(msg, 0, 40); vcn_put32(msg, 4, 56);
    vcn_put32(msg, 8, 1); vcn_put32(msg, 12, 0);
    vcn_put32(msg, 16, 1); vcn_put32(msg, 20, 0);
    vcn_put32(msg, 24, 1); vcn_put32(msg, 28, 40);
    vcn_put32(msg, 32, 16); vcn_put32(msg, 36, 0);
    vcn_put32(msg, 40, 7); vcn_put32(msg, 44, 0);
    vcn_put32(msg, 48, VCN_DEC_W); vcn_put32(msg, 52, VCN_DEC_H);
    __sync_synchronize();
    if(vcn_dec_submit(st, 0x100001u, msg_gva, sess_gva, 0,0,0,0,0, 1) != 0) return -1;
    printf("amdgpu-vcn: create fb=%08x/%08x/%08x status=%x val=%x err=%x\n",
            (unsigned)get32(msg,0x2000), (unsigned)get32(msg,0x2004),
            (unsigned)get32(msg,0x2008), (unsigned)get32(msg,0x2010),
            (unsigned)get32(msg,0x2014), (unsigned)get32(msg,0x2018));

    /* read H264 idr stream into bitstream buffer */
    uint32_t bs_size = 0;
    if(read_file_toc("/tmp/vcn/t256.h264", bs, VCN_DEC_BS_BYTES, &bs_size) != 0 || bs_size == 0) {
        printf("amdgpu-vcn: bitstream read failed\n");
        return -1;
    }
    uint32_t bsd_size = (bs_size + 127u) & ~127u;
    for(uint32_t i=bs_size;i<VCN_DEC_BS_BYTES;i++) bs[i]=0;

    /* Mesa-style decode message for H264_PERF, DPB dynamic tier 2 */
    vcn_bzero(msg, VCN_DEC_MSG_BYTES);
    vcn_put32(msg, 0, 40); vcn_put32(msg, 4, 1552);
    vcn_put32(msg, 8, 3); vcn_put32(msg, 12, 1);
    vcn_put32(msg, 16, 1); vcn_put32(msg, 20, 1);
    vcn_put32(msg, 24, 2); vcn_put32(msg, 28, 72);
    vcn_put32(msg, 32, 188); vcn_put32(msg, 36, 0);
    vcn_put32(msg, 40, 6); vcn_put32(msg, 44, 428);
    vcn_put32(msg, 48, 1124); vcn_put32(msg, 52, 0);
    vcn_put32(msg, 56, 0x10); vcn_put32(msg, 60, 260);
    vcn_put32(msg, 64, 168); vcn_put32(msg, 68, 0);
    /* decode struct at offset 72 */
    uint32_t d = 72;
    vcn_put32(msg, d+0, 7);                 /* H264_PERF */
    vcn_put32(msg, d+4, 1);                 /* USE_DYNAMIC_DPB */
    vcn_put32(msg, d+8, VCN_DEC_W);
    vcn_put32(msg, d+12, VCN_DEC_H);
    vcn_put32(msg, d+16, bsd_size);
    vcn_put32(msg, d+20, 0);
    vcn_put32(msg, d+24, VCN_DEC_SURF_BYTES); /* dt_size */
    vcn_put32(msg, d+28, 0);
    vcn_put32(msg, d+32, 0);
    vcn_put32(msg, d+36, VCN_DEC_CTX_BYTES);
    vcn_put32(msg, d+40, VCN_DEC_SESS_BYTES);
    vcn_put32(msg, d+44, 0);
    vcn_put32(msg, d+48, 0);
    vcn_put32(msg, d+72, VCN_DEC_PITCH);
    vcn_put32(msg, d+76, 0);
    vcn_put32(msg, d+80, 0);
    vcn_put32(msg, d+84, 0);
    vcn_put32(msg, d+88, 3);                /* array mode gfx11 */
    vcn_put32(msg, d+92, 0);
    vcn_put32(msg, d+96, 0);
    vcn_put32(msg, d+100, VCN_DEC_PITCH);
    vcn_put32(msg, d+104, VCN_DEC_UVPITCH);
    vcn_put32(msg, d+108, 0);
    vcn_put32(msg, d+112, 0);
    vcn_put32(msg, d+116, 3);
    vcn_put32(msg, d+124, 0);
    vcn_put32(msg, d+128, 0);
    vcn_put32(msg, d+132, 0);
    vcn_put32(msg, d+136, 0);
    vcn_put32(msg, d+140, 0);
    vcn_put32(msg, d+144, VCN_DEC_W*VCN_DEC_H);
    vcn_put32(msg, d+148, VCN_DEC_W*VCN_DEC_H);
    vcn_put32(msg, d+152, 0);
    vcn_put32(msg, d+156, 0);
    vcn_put32(msg, d+160, 1);               /* mif_wrc_en */
    /* dynamic dpb tier2 at offset 260 */
    uint32_t y = 260;
    vcn_put32(msg, y+0, 0);
    vcn_put32(msg, y+4, VCN_DEC_PITCH);
    vcn_put32(msg, y+8, VCN_DEC_H);
    vcn_put32(msg, y+12, VCN_DEC_W*VCN_DEC_H);
    vcn_put32(msg, y+16, VCN_DEC_UVPITCH);
    vcn_put32(msg, y+20, VCN_DEC_H/2);
    vcn_put32(msg, y+24, (VCN_DEC_W/2)*(VCN_DEC_H/2)*2);
    vcn_put32(msg, y+28, 0);
    vcn_put32(msg, y+32, (uint32_t)dpb_gva);
    vcn_put32(msg, y+36, (uint32_t)(dpb_gva>>32));
    /* AVC struct at offset 428 */
    uint32_t a = 428;
    vcn_put32(msg, a+0, 0);                 /* baseline profile */
    vcn_put32(msg, a+4, 30);                /* level 3.0 */
    vcn_put32(msg, a+8, 0x5);               /* direct8x8 | frame_mbs_only */
    vcn_put32(msg, a+12, 0x8);              /* deblocking_filter_control_present */
    msg[a+16] = 1; msg[a+17]=0; msg[a+18]=0; msg[a+19]=0;
    msg[a+20] = 2; msg[a+21]=0; msg[a+22]=0; msg[a+23]=0;
    msg[a+24] = 0xfd; msg[a+25]=0; msg[a+26]=0xfe; msg[a+27]=0;
    msg[a+28]=0; msg[a+29]=0; msg[a+30]=0; msg[a+31]=0;
    /* scaling lists: flat 16 */
    for(uint32_t i=0;i<96u;i++) msg[a+36+i]=16;
    for(uint32_t i=0;i<128u;i++) msg[a+132+i]=16;
    vcn_put32(msg, a+260, 0);               /* frame_num */
    for(uint32_t i=0;i<16u;i++) msg[a+472+i]=0xff; /* ref_frame_list */
    vcn_put32(msg, a+464, 0);               /* decoded_pic_idx */
    vcn_put32(msg, a+468, 0);               /* curr_pic_ref_frame_num */
    /* feedback header at 0x2000 */
    vcn_put32(msg, 0x2000, 44);
    vcn_put32(msg, 0x2004, 44);
    vcn_put32(msg, 0x2008, 0);
    /* IT scaling table at 0x2800 */
    for(uint32_t i=0;i<96u;i++) msg[0x2800+i]=16;
    for(uint32_t i=0;i<128u;i++) msg[0x2800+96+i]=16;
    __sync_synchronize();
    for(uint32_t i=0;i<16u;i++) (void)msg[i];
    if(vcn_dec_submit(st, 0x100a1du, msg_gva, sess_gva, target_gva,
            bs_gva, ctx_gva, fb_gva, it_gva, 2) != 0) {
        printf("amdgpu-vcn: decode submit failed\n");
        return -1;
    }
    printf("amdgpu-vcn: decode fb hdr=%u tot=%u nb=%u fbn=%u status=%08x value=%08x err=%08x fid=%u off=%u sz=%u\n",
            (unsigned)get32(msg,0x2000),(unsigned)get32(msg,0x2004),
            (unsigned)get32(msg,0x2008),(unsigned)get32(msg,0x200c),
            (unsigned)get32(msg,0x2010),(unsigned)get32(msg,0x2014),
            (unsigned)get32(msg,0x2018),(unsigned)get32(msg,0x201c),
            (unsigned)get32(msg,0x2020),(unsigned)get32(msg,0x2024));
    printf("amdgpu-vcn: target Ysum=%08x UVsum=%08x firstY=%u,%u,%u,%u firstUV=%u,%u,%u,%u\n",
            (unsigned)vcn_sum_bytes(target, VCN_DEC_W*VCN_DEC_H),
            (unsigned)vcn_sum_bytes(target + VCN_DEC_W*VCN_DEC_H,
                    VCN_DEC_W*VCN_DEC_H/2),
            (unsigned)target[0],(unsigned)target[1],(unsigned)target[2],(unsigned)target[3],
            (unsigned)target[VCN_DEC_W*VCN_DEC_H],(unsigned)target[VCN_DEC_W*VCN_DEC_H+1],
            (unsigned)target[VCN_DEC_W*VCN_DEC_H+2],(unsigned)target[VCN_DEC_W*VCN_DEC_H+3]);
    printf("amdgpu-vcn: dpb Ysum=%08x UVsum=%08x firstY=%u,%u,%u,%u firstUV=%u,%u,%u,%u\n",
            (unsigned)vcn_sum_bytes(dpb, VCN_DEC_W*VCN_DEC_H),
            (unsigned)vcn_sum_bytes(dpb + VCN_DEC_W*VCN_DEC_H,
                    VCN_DEC_W*VCN_DEC_H/2),
            (unsigned)dpb[0],(unsigned)dpb[1],(unsigned)dpb[2],(unsigned)dpb[3],
            (unsigned)dpb[VCN_DEC_W*VCN_DEC_H],(unsigned)dpb[VCN_DEC_W*VCN_DEC_H+1],
            (unsigned)dpb[VCN_DEC_W*VCN_DEC_H+2],(unsigned)dpb[VCN_DEC_W*VCN_DEC_H+3]);
    (void)st; (void)d; (void)y; (void)a;
    return 0;
}


/* ---------- minimal H.264 parser + multi-frame VCN decode test ---------- */
struct vcn_br { const uint8_t *p; uint32_t nbits; uint32_t pos; int err; };
static uint32_t vcn_br_u(struct vcn_br *b, int n) {
    uint32_t v=0;
    for(int i=0;i<n;i++) {
        if(b->pos >= b->nbits) { b->err=1; return 0; }
        uint32_t bit=(b->p[b->pos>>3] >> (7-(b->pos&7))) & 1u;
        v=(v<<1)|bit; b->pos++;
    }
    return v;
}
static void vcn_br_skip(struct vcn_br *b, int n) {
    if(n<=0) return;
    if(b->pos + (uint32_t)n > b->nbits) { b->err=1; b->pos=b->nbits; return; }
    b->pos += (uint32_t)n;
}
static uint32_t vcn_br_ue(struct vcn_br *b) {
    int lz=0;
    while(b->pos < b->nbits) {
        uint32_t bit=(b->p[b->pos>>3] >> (7-(b->pos&7))) & 1u;
        if(bit) break;
        lz++; b->pos++;
        if(lz>31){b->err=1;return 0;}
    }
    if(b->pos>=b->nbits){b->err=1;return 0;}
    b->pos++;
    uint32_t v=0;
    for(int i=0;i<lz;i++) v=(v<<1)|vcn_br_u(b,1);
    return v + ((1u<<lz)-1u);
}
static int32_t vcn_br_se(struct vcn_br *b) {
    uint32_t u=vcn_br_ue(b);
    if(u&1u) return (int32_t)((u>>1)+1u);
    return -(int32_t)(u>>1);
}
static int vcn_br_more_rbsp(struct vcn_br *b) {
    if(b->pos >= b->nbits) return 0;
    int last=(int)b->nbits-1;
    while(last >= (int)b->pos) {
        if((b->p[last>>3] >> (7-(last&7))) & 1u) break;
        last--;
    }
    return (int)b->pos < last;
}
static int vcn_nal_unescape(const uint8_t *src, uint32_t n, uint8_t *dst, uint32_t cap) {
    uint32_t o=0; int zeros=0;
    for(uint32_t i=0;i<n;i++) {
        uint8_t c=src[i];
        if(zeros>=2 && c==3) { zeros=0; continue; }
        if(o<cap) dst[o++]=c;
        if(c==0) zeros++; else zeros=0;
    }
    return (int)o;
}
struct vcn_h264_sps {
    uint8_t profile_idc, level_idc, chroma_format_idc, separate_colour_plane_flag;
    uint8_t bit_depth_luma_minus8, bit_depth_chroma_minus8;
    uint8_t log2_max_frame_num_minus4, pic_order_cnt_type, log2_max_pic_order_cnt_lsb_minus4;
    uint8_t delta_pic_order_always_zero_flag;
    int32_t offset_for_non_ref_pic, offset_for_top_to_bottom_field;
    uint8_t num_ref_frames_in_pic_order_cnt_cycle;
    int32_t offset_for_ref_frame[256];
    uint8_t max_num_ref_frames, frame_mbs_only_flag, mb_adaptive_frame_field_flag;
    uint8_t direct_8x8_inference_flag, gaps_in_frame_num_value_allowed_flag;
    uint8_t frame_cropping_flag;
    uint32_t crop_left, crop_right, crop_top, crop_bottom;
    uint32_t pic_width_in_mbs_minus1, pic_height_in_map_units_minus1;
    uint8_t ScalingList4x4[6][16];
    uint8_t ScalingList8x8[6][64];
};
struct vcn_h264_pps {
    uint8_t valid;
    uint8_t entropy_coding_mode_flag, bottom_field_pic_order_in_frame_present_flag;
    uint8_t num_slice_groups_minus1, slice_group_map_type, slice_group_change_rate_minus1;
    uint8_t num_ref_idx_l0_default_active_minus1, num_ref_idx_l1_default_active_minus1;
    uint8_t weighted_pred_flag, weighted_bipred_idc;
    int8_t pic_init_qp_minus26, pic_init_qs_minus26, chroma_qp_index_offset, second_chroma_qp_index_offset;
    uint8_t deblocking_filter_control_present_flag, constrained_intra_pred_flag, redundant_pic_cnt_present_flag;
    uint8_t transform_8x8_mode_flag;
    uint8_t ScalingList4x4[6][16];
    uint8_t ScalingList8x8[6][64];
};
struct vcn_h264_ref {
    uint8_t slot, long_term;
    uint32_t frame_num, long_term_idx;
    int32_t poc_top, poc_bot;
};
#define VCN_POOL_CHUNK     0x00800000u
#define VCN_POOL_MAX       96
struct vcn_pool {
    int nchunks;
    ewokos_addr_t va[VCN_POOL_MAX];
    uint64_t gva;
    uint32_t slot;
    uint32_t pages;
    uint32_t capacity;
};
static volatile uint8_t *vcn_pool_ptr(struct vcn_pool *p, uint32_t off) {
    if((int)(off / VCN_POOL_CHUNK) >= p->nchunks) return NULL;
    return (volatile uint8_t *)(uintptr_t)(p->va[off / VCN_POOL_CHUNK] + (off % VCN_POOL_CHUNK));
}
static int vcn_pool_create(struct vcn_pool *p, uint32_t bytes) {
    vcn_bzero((volatile uint8_t*)p, sizeof(*p));
    if(bytes == 0) return -1;
    uint32_t n=(bytes + VCN_POOL_CHUNK - 1u)/VCN_POOL_CHUNK;
    if(n == 0) n=1;
    if(n > VCN_POOL_MAX) return -1;
    for(uint32_t i=0;i<n;i++) {
        ewokos_addr_t va=dma_alloc_cached(VCN_POOL_CHUNK);
        if(va == 0) { for(uint32_t j=0;j<i;j++) dma_free(p->va[j]); vcn_bzero((volatile uint8_t*)p,sizeof(*p)); return -1; }
        p->va[i]=va;
    }
    p->nchunks=(int)n;
    uint32_t ppc=VCN_POOL_CHUNK/4096u;
    uint32_t total_pages=(uint32_t)n*ppc;
    uint32_t slot=0;
    if(gart_alloc_pages(total_pages,1u,&slot) != 0) {
        for(uint32_t i=0;i<n;i++) dma_free(p->va[i]);
        vcn_bzero((volatile uint8_t*)p,sizeof(*p));
        return -1;
    }
    volatile uint64_t *gart=(volatile uint64_t*)(_vram + GCVM_GART_OFF);
    for(uint32_t c=0;c<n;c++) {
        uint64_t phy=(uint64_t)dma_phy_addr(p->va[c]) & ~0xfffULL;
        for(uint32_t k=0;k<ppc;k++)
            gart[slot + c*ppc + k] = (phy + (uint64_t)k*4096ULL) | GCVM_PTE_SYS_FLAGS;
    }
    __sync_synchronize();
    (void)gart[slot];
    (void)gart[slot + total_pages - 1u];
    uint32_t inv_req=1u | 0x00f80000u;
    bsp_amdgpu_wreg(_gc0 + 0x16c0u, inv_req);
    for(int i=0;i<100000;i++) { if(bsp_amdgpu_rreg(_gc0 + 0x16d2u) & 1u) break; }
    p->gva=GCVM_GART_START + (uint64_t)slot*4096ULL;
    p->slot=slot; p->pages=total_pages; p->capacity=(uint32_t)n*VCN_POOL_CHUNK;
    return 0;
}
static void vcn_pool_destroy(struct vcn_pool *p) {
    if(p->nchunks > 0) {
        volatile uint64_t *gart=(volatile uint64_t*)(_vram + GCVM_GART_OFF);
        for(uint32_t i=0;i<p->pages;i++) { gart[p->slot+i]=0; gart_bit_clr(p->slot+i); }
        __sync_synchronize();
        uint32_t inv_req=1u | 0x00f80000u;
        bsp_amdgpu_wreg(_gc0 + 0x16c0u, inv_req);
        for(int i=0;i<100000;i++) { if(bsp_amdgpu_rreg(_gc0 + 0x16d2u) & 1u) break; }
        for(int i=0;i<p->nchunks;i++) if(p->va[i]) dma_free(p->va[i]);
    }
    vcn_bzero((volatile uint8_t*)p,sizeof(*p));
}
static void vcn_pool_zero(struct vcn_pool *p, uint32_t off, uint32_t bytes) {
    while(bytes > 0) {
        uint32_t ci=off / VCN_POOL_CHUNK;
        uint32_t co=off % VCN_POOL_CHUNK;
        if(ci >= (uint32_t)p->nchunks) return;
        uint32_t n=VCN_POOL_CHUNK - co; if(n>bytes) n=bytes;
        memset((void*)(uintptr_t)(p->va[ci] + co), 0, n);
        off+=n; bytes-=n;
    }
}
static void vcn_pool_copy_in(struct vcn_pool *p, uint32_t off, const uint8_t *src, uint32_t bytes) {
    while(bytes > 0) {
        uint32_t ci=off / VCN_POOL_CHUNK;
        uint32_t co=off % VCN_POOL_CHUNK;
        if(ci >= (uint32_t)p->nchunks) return;
        uint32_t n=VCN_POOL_CHUNK - co; if(n>bytes) n=bytes;
        memcpy((void*)(uintptr_t)(p->va[ci] + co), src, n);
        off+=n; bytes-=n; src+=n;
    }
}
static void vcn_pool_copy_out(struct vcn_pool *p, uint32_t off, uint8_t *dst, uint32_t bytes) {
    while(bytes > 0) {
        uint32_t ci=off / VCN_POOL_CHUNK;
        uint32_t co=off % VCN_POOL_CHUNK;
        if(ci >= (uint32_t)p->nchunks) return;
        uint32_t n=VCN_POOL_CHUNK - co; if(n>bytes) n=bytes;
        memcpy(dst, (const void*)(uintptr_t)(p->va[ci] + co), n);
        off+=n; bytes-=n; dst+=n;
    }
}
static uint8_t vcn_pool_get8(struct vcn_pool *p, uint32_t off) {
    uint32_t ci=off / VCN_POOL_CHUNK, co=off % VCN_POOL_CHUNK;
    if(ci >= (uint32_t)p->nchunks) return 0;
    return ((volatile uint8_t*)(uintptr_t)p->va[ci])[co];
}
static uint32_t vcn_pool_sum(struct vcn_pool *p, uint32_t off, uint32_t bytes) {
    uint32_t sum=0;
    while(bytes > 0) {
        uint32_t ci=off / VCN_POOL_CHUNK;
        uint32_t co=off % VCN_POOL_CHUNK;
        if(ci >= (uint32_t)p->nchunks) break;
        uint32_t n=VCN_POOL_CHUNK - co; if(n>bytes) n=bytes;
        volatile uint8_t *d=(volatile uint8_t*)(uintptr_t)(p->va[ci] + co);
        for(uint32_t i=0;i<n;i++) sum += d[i];
        off+=n; bytes-=n;
    }
    return sum;
}
struct vcn_h264_dec {
    int hw_ready;
    uint32_t stream_handle, seq_no, frame_idx;
    struct vcn_h264_sps sps;
    struct vcn_h264_pps pps;
    int have_sps, have_pps;
    struct vcn_h264_ref refs[16];
    int nrefs;
    int prev_frame_num;
    uint32_t prev_frame_num_offset;
    int prev_poc_msb, prev_poc_lsb;
    int prev_ref_poc_msb, prev_ref_poc_lsb;
    uint32_t width, height, mbw, mbh;
    uint32_t disp_width, disp_height;
    uint32_t surf_pitch, uv_pitch, surf_bytes;
    uint32_t ctx_size;
    struct vcn_pool pool;
    int pool_ready;
    uint32_t msg_off, sess_off, ctx_off, bs_off, bs_bytes;
    uint32_t target_off, ib_off, fence_off;
    uint32_t dpb_off[17];
    int num_slots;
    uint64_t total_dec_us;
};
struct vcn_h264_slice {
    int valid;
    int nal_type, nal_ref_idc;
    uint32_t first_mb, slice_type, pps_id, frame_num;
    int field_pic, bottom_field, idr, idr_long_term;
    uint32_t idr_pic_id, poc_lsb;
    int32_t delta_poc_bottom, delta_poc[2];
    uint32_t num_ref_l0, num_ref_l1;
    int adaptive_marking, nmmco;
    struct { int op; uint32_t diff; uint32_t long_idx; } mmco[32];
};
static const uint8_t vcn_def_scale4[2][16] = {
    { 6,13,20,28, 13,20,28,32, 20,28,32,37, 28,32,37,42 },
    { 10,14,20,24, 14,20,24,27, 20,24,27,30, 24,27,30,34 }
};
static const uint8_t vcn_def_scale8[2][64] = {
    { 6,10,13,16,18,23,25,27, 10,11,16,18,23,25,27,29,
      13,16,18,23,25,27,29,31, 16,18,23,25,27,29,31,33,
      18,23,25,27,29,31,33,36, 23,25,27,29,31,33,36,38,
      25,27,29,31,33,36,38,40, 27,29,31,33,36,38,40,42 },
    { 9,13,15,17,19,21,22,24, 13,13,17,19,21,22,24,25,
      15,17,19,21,22,24,25,27, 17,19,21,22,24,25,27,28,
      19,21,22,24,25,27,28,30, 21,22,24,25,27,28,30,32,
      22,24,25,27,28,30,32,33, 24,25,27,28,30,32,33,35 }
};
static const uint8_t vcn_zz4[16] = {0,1,4,8,5,2,3,6,9,12,13,10,7,11,14,15};
static const uint8_t vcn_zz8[64] = {
    0,1,8,16,9,2,3,10,17,24,32,25,18,11,4,5,
    12,19,26,33,40,48,41,34,27,20,13,6,7,14,21,28,
    35,42,49,56,57,50,43,36,29,22,15,23,30,37,44,51,
    58,59,52,45,38,31,39,46,53,60,61,54,47,55,62,63
};
static void vcn_h264_default_scaling(struct vcn_h264_sps *sps, struct vcn_h264_pps *pps) {
    for(int i=0;i<6;i++) for(int j=0;j<16;j++) { sps->ScalingList4x4[i][j]=16; pps->ScalingList4x4[i][j]=16; }
    for(int i=0;i<6;i++) for(int j=0;j<64;j++) { sps->ScalingList8x8[i][j]=16; pps->ScalingList8x8[i][j]=16; }
}
static int vcn_h264_parse_scaling_list(struct vcn_br *b, uint8_t *list, int size, const uint8_t *dflt) {
    uint8_t tmp[64];
    for(int i=0;i<size;i++) tmp[i]=dflt[i];
    int present=(int)vcn_br_u(b,1);
    if(present) {
        int last=8, next=8;
        const uint8_t *scan=size==16?vcn_zz4:vcn_zz8;
        for(int j=0;j<size;j++) {
            if(next) {
                int delta=vcn_br_se(b);
                next=(last+delta+256)&255;
            }
            if(next) last=next;
            tmp[scan[j]]=(uint8_t)last;
            if(b->err) return -1;
        }
    }
    for(int i=0;i<size;i++) list[i]=tmp[i];
    return 0;
}
static int vcn_h264_parse_sps(struct vcn_h264_dec *d, const uint8_t *rb, int n) {
    struct vcn_h264_sps *s=&d->sps;
    struct vcn_br b={rb,(uint32_t)n*8,0,0};
    vcn_bzero((volatile uint8_t*)s,sizeof(*s));
    vcn_h264_default_scaling(s,&d->pps);
    s->profile_idc=(uint8_t)vcn_br_u(&b,8);
    vcn_br_u(&b,8); /* constraint flags + reserved */
    s->level_idc=(uint8_t)vcn_br_u(&b,8);
    vcn_br_ue(&b); /* sps id */
    if(s->profile_idc==100||s->profile_idc==110||s->profile_idc==122||s->profile_idc==244||
       s->profile_idc==44||s->profile_idc==83||s->profile_idc==86||s->profile_idc==118||
       s->profile_idc==128||s->profile_idc==138||s->profile_idc==139||s->profile_idc==134||s->profile_idc==135) {
        s->chroma_format_idc=(uint8_t)vcn_br_ue(&b);
        if(s->chroma_format_idc==3) s->separate_colour_plane_flag=(uint8_t)vcn_br_u(&b,1);
        s->bit_depth_luma_minus8=(uint8_t)vcn_br_ue(&b);
        s->bit_depth_chroma_minus8=(uint8_t)vcn_br_ue(&b);
        vcn_br_u(&b,1); /* qpprime */
        int seq_scaling=(int)vcn_br_u(&b,1);
        if(seq_scaling) {
            int count=s->chroma_format_idc!=3?8:12;
            uint8_t tmp[6][64]; for(int i=0;i<6;i++) for(int j=0;j<64;j++) tmp[i][j]=s->ScalingList8x8[i][j];
            for(int i=0;i<count;i++) {
                if(i<6) {
                    int mi=(i==1)?2:((i==2)?1:i);
                    vcn_h264_parse_scaling_list(&b,s->ScalingList4x4[mi],16,vcn_def_scale4[i<3?0:1]);
                } else {
                    int bi=i-6;
                    if(bi==0||bi==3) {
                        int mi=(bi==0)?0:1;
                        vcn_h264_parse_scaling_list(&b,tmp[mi],64,vcn_def_scale8[bi==0?0:1]);
                        for(int j=0;j<64;j++) s->ScalingList8x8[mi][j]=tmp[mi][j];
                    } else {
                        uint8_t scratch[64];
                        vcn_h264_parse_scaling_list(&b,scratch,64,vcn_def_scale8[bi<3?0:1]);
                    }
                }
            }
        }
    } else s->chroma_format_idc=1;
    s->log2_max_frame_num_minus4=(uint8_t)vcn_br_ue(&b);
    s->pic_order_cnt_type=(uint8_t)vcn_br_ue(&b);
    if(s->pic_order_cnt_type==0) s->log2_max_pic_order_cnt_lsb_minus4=(uint8_t)vcn_br_ue(&b);
    else if(s->pic_order_cnt_type==1) {
        s->delta_pic_order_always_zero_flag=(uint8_t)vcn_br_u(&b,1);
        s->offset_for_non_ref_pic=vcn_br_se(&b);
        s->offset_for_top_to_bottom_field=vcn_br_se(&b);
        s->num_ref_frames_in_pic_order_cnt_cycle=(uint8_t)vcn_br_ue(&b);
        for(int i=0;i<s->num_ref_frames_in_pic_order_cnt_cycle;i++) s->offset_for_ref_frame[i]=vcn_br_se(&b);
    }
    s->max_num_ref_frames=(uint8_t)vcn_br_ue(&b);
    s->gaps_in_frame_num_value_allowed_flag=(uint8_t)vcn_br_u(&b,1);
    s->pic_width_in_mbs_minus1=vcn_br_ue(&b);
    s->pic_height_in_map_units_minus1=vcn_br_ue(&b);
    s->frame_mbs_only_flag=(uint8_t)vcn_br_u(&b,1);
    if(!s->frame_mbs_only_flag) s->mb_adaptive_frame_field_flag=(uint8_t)vcn_br_u(&b,1);
    s->direct_8x8_inference_flag=(uint8_t)vcn_br_u(&b,1);
    s->frame_cropping_flag=(uint8_t)vcn_br_u(&b,1);
    if(s->frame_cropping_flag){
        s->crop_left=vcn_br_ue(&b); s->crop_right=vcn_br_ue(&b);
        s->crop_top=vcn_br_ue(&b); s->crop_bottom=vcn_br_ue(&b);
    }
    d->mbw=s->pic_width_in_mbs_minus1+1;
    d->mbh=(s->pic_height_in_map_units_minus1+1)*(s->frame_mbs_only_flag?1:2);
    d->width=d->mbw*16; d->height=d->mbh*16;
    uint32_t unit_x=1, unit_y=(s->frame_mbs_only_flag?1:2);
    if(s->chroma_format_idc==1) { unit_x=2; unit_y*=2; }
    else if(s->chroma_format_idc==2) { unit_x=2; }
    d->disp_width=d->width - (s->crop_left+s->crop_right)*unit_x;
    d->disp_height=d->height - (s->crop_top+s->crop_bottom)*unit_y;
    if(d->disp_width>d->width) d->disp_width=d->width;
    if(d->disp_height>d->height) d->disp_height=d->height;
    d->have_sps=!b.err;
    for(int i=0;i<6;i++) for(int j=0;j<16;j++) d->pps.ScalingList4x4[i][j]=s->ScalingList4x4[i][j];
    for(int i=0;i<2;i++) for(int j=0;j<64;j++) d->pps.ScalingList8x8[i][j]=s->ScalingList8x8[i][j];
    printf("amdgpu-vcn: SPS prof=%u lvl=%u chroma=%u bdl=%u logfn=%u poc_t=%u maxref=%u mb=%ux%u frameonly=%u\n",
        (unsigned)s->profile_idc,(unsigned)s->level_idc,(unsigned)s->chroma_format_idc,
        (unsigned)s->bit_depth_luma_minus8,(unsigned)s->log2_max_frame_num_minus4,
        (unsigned)s->pic_order_cnt_type,(unsigned)s->max_num_ref_frames,
        (unsigned)d->mbw,(unsigned)d->mbh,(unsigned)s->frame_mbs_only_flag);
    return b.err?-1:0;
}
static int vcn_h264_parse_pps(struct vcn_h264_dec *d, const uint8_t *rb, int n, uint32_t *pps_id) {
    struct vcn_h264_pps *p=&d->pps;
    struct vcn_br b={rb,(uint32_t)n*8,0,0};
    /* inherit defaults from sps scaling */
    *p=d->pps; p->valid=1;
    *pps_id=vcn_br_ue(&b);
    uint32_t sps_id=vcn_br_ue(&b); (void)sps_id;
    p->entropy_coding_mode_flag=(uint8_t)vcn_br_u(&b,1);
    p->bottom_field_pic_order_in_frame_present_flag=(uint8_t)vcn_br_u(&b,1);
    if(d->sps.chroma_format_idc==3) vcn_br_u(&b,1);
    p->num_slice_groups_minus1=(uint8_t)vcn_br_ue(&b);
    if(p->num_slice_groups_minus1>0) {
        p->slice_group_map_type=(uint8_t)vcn_br_ue(&b);
        if(p->slice_group_map_type==0) { for(int i=0;i<=p->num_slice_groups_minus1;i++) vcn_br_ue(&b); }
        else if(p->slice_group_map_type==2) { for(int i=0;i<p->num_slice_groups_minus1;i++){vcn_br_ue(&b);vcn_br_ue(&b);} }
        else if(p->slice_group_map_type==3||p->slice_group_map_type==4||p->slice_group_map_type==5) {
            vcn_br_u(&b,1); p->slice_group_change_rate_minus1=(uint8_t)vcn_br_ue(&b);
        } else if(p->slice_group_map_type==6) {
            uint32_t nbits=vcn_br_ue(&b)+1; uint32_t ngrp=p->num_slice_groups_minus1+1;
            for(uint32_t i=0;i<ngrp;i++) vcn_br_u(&b,(int)nbits);
        }
    }
    p->num_ref_idx_l0_default_active_minus1=(uint8_t)vcn_br_ue(&b);
    p->num_ref_idx_l1_default_active_minus1=(uint8_t)vcn_br_ue(&b);
    p->weighted_pred_flag=(uint8_t)vcn_br_u(&b,1);
    p->weighted_bipred_idc=(uint8_t)vcn_br_u(&b,2);
    p->pic_init_qp_minus26=(int8_t)vcn_br_se(&b);
    p->pic_init_qs_minus26=(int8_t)vcn_br_se(&b);
    p->chroma_qp_index_offset=(int8_t)vcn_br_se(&b);
    p->deblocking_filter_control_present_flag=(uint8_t)vcn_br_u(&b,1);
    p->constrained_intra_pred_flag=(uint8_t)vcn_br_u(&b,1);
    p->redundant_pic_cnt_present_flag=(uint8_t)vcn_br_u(&b,1);
    p->second_chroma_qp_index_offset=p->chroma_qp_index_offset;
    if(vcn_br_more_rbsp(&b)) {
        p->transform_8x8_mode_flag=(uint8_t)vcn_br_u(&b,1);
        int pic_scaling=(int)vcn_br_u(&b,1);
        if(pic_scaling) {
            int count=p->transform_8x8_mode_flag?8:6;
            for(int i=0;i<count;i++) {
                if(i<6) {
                    int mi=(i==1)?2:((i==2)?1:i);
                    vcn_h264_parse_scaling_list(&b,p->ScalingList4x4[mi],16,vcn_def_scale4[i<3?0:1]);
                } else {
                    int bi=i-6;
                    if(bi==0||bi==3) {
                        int mi=(bi==0)?0:1;
                        vcn_h264_parse_scaling_list(&b,p->ScalingList8x8[mi],64,vcn_def_scale8[bi==0?0:1]);
                    } else {
                        uint8_t scratch[64];
                        vcn_h264_parse_scaling_list(&b,scratch,64,vcn_def_scale8[bi<3?0:1]);
                    }
                }
            }
        }
        p->second_chroma_qp_index_offset=(int8_t)vcn_br_se(&b);
    }
    p->valid=!b.err;
    printf("amdgpu-vcn: PPS id=%u ent=%u deblk=%u wpred=%u bipred=%u l0def=%u qp=%d cqp=%d scqp=%d t8x8=%u\n",
        (unsigned)*pps_id,(unsigned)p->entropy_coding_mode_flag,
        (unsigned)p->deblocking_filter_control_present_flag,(unsigned)p->weighted_pred_flag,
        (unsigned)p->weighted_bipred_idc,(unsigned)p->num_ref_idx_l0_default_active_minus1,
        (int)p->pic_init_qp_minus26,(int)p->chroma_qp_index_offset,
        (int)p->second_chroma_qp_index_offset,(unsigned)p->transform_8x8_mode_flag);
    return b.err?-1:0;
}
static int vcn_h264_parse_slice(struct vcn_h264_dec *d, const uint8_t *rb, int n, int nal_type, int nal_ref, struct vcn_h264_slice *si) {
    vcn_bzero((volatile uint8_t*)si,sizeof(*si));
    si->nal_type=nal_type; si->nal_ref_idc=nal_ref;
    struct vcn_br b={rb,(uint32_t)n*8,0,0};
    struct vcn_h264_sps *s=&d->sps;
    si->first_mb=vcn_br_ue(&b);
    si->slice_type=vcn_br_ue(&b);
    si->pps_id=vcn_br_ue(&b);
    if(!d->have_sps || !d->pps.valid) return -1;
    si->idr=(nal_type==5);
    si->frame_num=vcn_br_u(&b,s->log2_max_frame_num_minus4+4);
    if(!s->frame_mbs_only_flag) {
        si->field_pic=(int)vcn_br_u(&b,1);
        if(si->field_pic) si->bottom_field=(int)vcn_br_u(&b,1);
    }
    if(si->idr) si->idr_pic_id=vcn_br_ue(&b);
    if(s->pic_order_cnt_type==0) {
        si->poc_lsb=vcn_br_u(&b,s->log2_max_pic_order_cnt_lsb_minus4+4);
        if(d->pps.bottom_field_pic_order_in_frame_present_flag && !si->field_pic)
            si->delta_poc_bottom=vcn_br_se(&b);
    } else if(s->pic_order_cnt_type==1 && !s->delta_pic_order_always_zero_flag) {
        si->delta_poc[0]=vcn_br_se(&b);
        if(d->pps.bottom_field_pic_order_in_frame_present_flag && !si->field_pic)
            si->delta_poc[1]=vcn_br_se(&b);
    }
    if(d->pps.redundant_pic_cnt_present_flag) vcn_br_ue(&b);
    int slice_mod=si->slice_type%5;
    if(slice_mod==1) vcn_br_u(&b,1); /* direct_spatial_mv_pred_flag */
    si->num_ref_l0=d->pps.num_ref_idx_l0_default_active_minus1;
    si->num_ref_l1=(slice_mod==1)?d->pps.num_ref_idx_l1_default_active_minus1:0;
    if(slice_mod!=2 && slice_mod!=4) {
        int override=(int)vcn_br_u(&b,1);
        if(override) {
            si->num_ref_l0=vcn_br_ue(&b);
            if(slice_mod==1) si->num_ref_l1=vcn_br_ue(&b);
        }
        if(slice_mod!=2) {
            int flag=(int)vcn_br_u(&b,1);
            if(flag) {
                for(;;) {
                    uint32_t idc=vcn_br_ue(&b);
                    if(idc==3) break;
                    if(idc==0||idc==1) vcn_br_ue(&b);
                    else if(idc==2) vcn_br_ue(&b);
                    if(b.err) break;
                }
            }
        }
        if(slice_mod==1) {
            int flag=(int)vcn_br_u(&b,1);
            if(flag) {
                for(;;) {
                    uint32_t idc=vcn_br_ue(&b);
                    if(idc==3) break;
                    if(idc==0||idc==1) vcn_br_ue(&b);
                    else if(idc==2) vcn_br_ue(&b);
                    if(b.err) break;
                }
            }
        }
    }
    /* skip pred_weight_table if present */
    if((d->pps.weighted_pred_flag && (slice_mod==0||slice_mod==3)) ||
       (d->pps.weighted_bipred_idc==1 && slice_mod==1)) {
        vcn_br_ue(&b); vcn_br_ue(&b); /* luma_log2_weight_denom, chroma */
        int n0=(int)si->num_ref_l0+1;
        int n1=(slice_mod==1)?(int)si->num_ref_l1+1:0;
        for(int i=0;i<n0;i++) {
            if(vcn_br_u(&b,1)) { vcn_br_se(&b); vcn_br_se(&b); }
            if(vcn_br_u(&b,1)) { vcn_br_se(&b); vcn_br_se(&b); vcn_br_se(&b); vcn_br_se(&b); }
        }
        for(int i=0;i<n1;i++) {
            if(vcn_br_u(&b,1)) { vcn_br_se(&b); vcn_br_se(&b); }
            if(vcn_br_u(&b,1)) { vcn_br_se(&b); vcn_br_se(&b); vcn_br_se(&b); vcn_br_se(&b); }
        }
    }
    if(nal_ref!=0) {
        if(si->idr) {
            vcn_br_u(&b,1); /* no_output_of_prior_pics_flag */
            si->idr_long_term=(int)vcn_br_u(&b,1);
        } else {
            si->adaptive_marking=(int)vcn_br_u(&b,1);
            if(si->adaptive_marking) {
                for(;;) {
                    uint32_t op=vcn_br_ue(&b);
                    if(op==0) break;
                    if(si->nmmco<32) {
                        si->mmco[si->nmmco].op=(int)op;
                        if(op==1||op==3) si->mmco[si->nmmco].diff=vcn_br_ue(&b);
                        if(op==2) si->mmco[si->nmmco].long_idx=vcn_br_ue(&b);
                        if(op==3||op==6) si->mmco[si->nmmco].long_idx=vcn_br_ue(&b);
                        if(op==4) si->mmco[si->nmmco].long_idx=vcn_br_ue(&b);
                        si->nmmco++;
                    } else break;
                    if(b.err) break;
                }
            }
        }
    }
    si->valid=!b.err;
    return b.err?-1:0;
}
static int vcn_h264_find_ref_frame_num(struct vcn_h264_dec *d, uint32_t picnum, int *idx) {
    for(int i=0;i<d->nrefs;i++) if(!d->refs[i].long_term && ((d->refs[i].frame_num)&0xffu)==picnum) { *idx=i; return 0; }
    return -1;
}
static void vcn_h264_remove_ref(struct vcn_h264_dec *d, int idx) {
    if(idx<0||idx>=d->nrefs) return;
    for(int i=idx;i<d->nrefs-1;i++) d->refs[i]=d->refs[i+1];
    d->nrefs--;
}
static int vcn_h264_add_ref(struct vcn_h264_dec *d, uint8_t slot, uint32_t frame_num, int32_t poc_top, int32_t poc_bot, int long_term, uint32_t lt_idx) {
    if(d->nrefs>=16) return -1;
    struct vcn_h264_ref *r=&d->refs[d->nrefs++];
    r->slot=slot; r->frame_num=frame_num; r->poc_top=poc_top; r->poc_bot=poc_bot;
    r->long_term=(uint8_t)long_term; r->long_term_idx=lt_idx;
    return 0;
}
static void vcn_h264_apply_marking(struct vcn_h264_dec *d, struct vcn_h264_slice *si, uint8_t cur_slot, int32_t poc_top, int32_t poc_bot) {
    /* Called after decoding current picture. */
    int max_refs=d->sps.max_num_ref_frames;
    if(si->idr) {
        d->nrefs=0;
        if(max_refs>0) {
            if(si->idr_long_term) vcn_h264_add_ref(d,cur_slot,si->frame_num,poc_top,poc_bot,1,0);
            else vcn_h264_add_ref(d,cur_slot,si->frame_num,poc_top,poc_bot,0,0);
        }
        return;
    }
    if(si->nal_ref_idc==0) return;
    if(max_refs==0) return;
    int mark_lt=-1; uint32_t mark_lt_idx=0;
    uint32_t max_frame_num=1u<<(d->sps.log2_max_frame_num_minus4+4);
    if(si->adaptive_marking) {
        for(int k=0;k<si->nmmco;k++) {
            int op=si->mmco[k].op;
            uint32_t diff=si->mmco[k].diff, lt=si->mmco[k].long_idx;
            if(op==1) {
                uint32_t picnum=(si->frame_num + max_frame_num - (diff+1u)) % max_frame_num;
                int idx; if(vcn_h264_find_ref_frame_num(d,picnum,&idx)==0) vcn_h264_remove_ref(d,idx);
            } else if(op==2) {
                for(int i=0;i<d->nrefs;i++) if(d->refs[i].long_term && d->refs[i].long_term_idx==lt) { vcn_h264_remove_ref(d,i); break; }
            } else if(op==3) {
                uint32_t picnum=(si->frame_num + max_frame_num - (diff+1u)) % max_frame_num;
                int idx; if(vcn_h264_find_ref_frame_num(d,picnum,&idx)==0) {
                    d->refs[idx].long_term=1; d->refs[idx].long_term_idx=lt;
                }
            } else if(op==4) {
                for(int i=d->nrefs-1;i>=0;i--) if(d->refs[i].long_term && d->refs[i].long_term_idx>=lt) vcn_h264_remove_ref(d,i);
            } else if(op==5) {
                d->nrefs=0;
            } else if(op==6) {
                mark_lt=1; mark_lt_idx=lt;
            }
        }
    } else {
        /* sliding window: evict shortest FrameNumWrap short-term refs before adding */
        uint32_t cur_fn=si->frame_num;
        int short_cnt=0;
        for(int i=0;i<d->nrefs;i++) if(!d->refs[i].long_term) short_cnt++;
        int total=d->nrefs;
        while(total >= max_refs && short_cnt>0) {
            int best=-1; int best_wrap=0;
            for(int i=0;i<d->nrefs;i++) {
                if(d->refs[i].long_term) continue;
                int wrap=(int)d->refs[i].frame_num - ((d->refs[i].frame_num > cur_fn)?(int)max_frame_num:0);
                if(best<0 || wrap<best_wrap) { best=i; best_wrap=wrap; }
            }
            if(best<0) break;
            vcn_h264_remove_ref(d,best);
            short_cnt--; total--;
        }
    }
    if(mark_lt>0) vcn_h264_add_ref(d,cur_slot,si->frame_num,poc_top,poc_bot,1,mark_lt_idx);
    else vcn_h264_add_ref(d,cur_slot,si->frame_num,poc_top,poc_bot,0,0);
}
static void vcn_h264_filter_refs_after(struct vcn_h264_dec *d) {
    /* enforce DPB max count: evict oldest short-term refs if needed */
    while(d->nrefs > d->sps.max_num_ref_frames && d->nrefs>0) {
        int best=-1; int best_poc=0;
        for(int i=0;i<d->nrefs;i++) {
            if(d->refs[i].long_term) continue;
            if(best<0 || d->refs[i].poc_top<best_poc) { best=i; best_poc=d->refs[i].poc_top; }
        }
        if(best<0) best=0;
        vcn_h264_remove_ref(d,best);
    }
}

static struct vcn_h264_dec _h264_dec[2];
static uint8_t _h264_file[0x800000];

static int vcn_pool_submit_core(struct vcn_state *st, struct vcn_pool *p,
        uint32_t ib_off, uint32_t fence_off, uint32_t flags,
        uint64_t msg_gva, uint64_t sess_gva, uint64_t target_gva,
        uint64_t bs_gva, uint64_t ctx_gva, uint64_t fb_gva, uint64_t it_gva,
        uint64_t prob_gva, uint64_t dpb_gva, uint32_t seq) {
    volatile uint32_t *ib=(volatile uint32_t*)vcn_pool_ptr(p,ib_off);
    volatile uint32_t *fence=(volatile uint32_t*)vcn_pool_ptr(p,fence_off);
    if(ib==NULL || fence==NULL) return -1;
    uint64_t ib_gva=p->gva + ib_off;
    uint64_t fence_gva=p->gva + fence_off;
    for(uint32_t i=0;i<72u;i++) ib[i]=0;
    ib[0]=0x10; ib[1]=0x30000002; ib[2]=0; ib[3]=39;
    ib[4]=0x10; ib[5]=0x30000001; ib[6]=3; ib[7]=39u*4u;
    ib[8]=140; ib[9]=1;
    volatile uint32_t *db=&ib[10];
    db[0]=flags;
    db[1]=(uint32_t)(msg_gva>>32); db[2]=(uint32_t)msg_gva;
    db[5]=(uint32_t)(target_gva>>32); db[6]=(uint32_t)target_gva;
    db[7]=(uint32_t)(sess_gva>>32); db[8]=(uint32_t)sess_gva;
    db[9]=(uint32_t)(bs_gva>>32); db[10]=(uint32_t)bs_gva;
    db[11]=(uint32_t)(ctx_gva>>32); db[12]=(uint32_t)ctx_gva;
    db[3]=(uint32_t)(dpb_gva>>32); db[4]=(uint32_t)dpb_gva;
    db[13]=(uint32_t)(fb_gva>>32); db[14]=(uint32_t)fb_gva;
    db[17]=(uint32_t)(prob_gva>>32); db[18]=(uint32_t)prob_gva;
    db[21]=(uint32_t)(it_gva>>32); db[22]=(uint32_t)it_gva;
    uint32_t sum=0; for(uint32_t i=0;i<39u;i++) sum += ib[4+i];
    ib[2]=sum;
    fence[0]=0;
    __sync_synchronize();
    uint32_t w=st->wptr;
    volatile uint32_t *ring=st->ring;
    uint32_t mask=VCN_RING_DWORDS-1u;
    ring[(w+0)&mask]=2; ring[(w+1)&mask]=0;
    ring[(w+2)&mask]=(uint32_t)ib_gva; ring[(w+3)&mask]=(uint32_t)(ib_gva>>32);
    ring[(w+4)&mask]=43;
    ring[(w+5)&mask]=3;
    ring[(w+6)&mask]=(uint32_t)fence_gva; ring[(w+7)&mask]=(uint32_t)(fence_gva>>32);
    ring[(w+8)&mask]=seq; ring[(w+9)&mask]=4;
    ring[(w+10)&mask]=1;
    for(uint32_t i=11;i<64u;i++) ring[(w+i)&mask]=0;
    __sync_synchronize();
    (void)ring[(w+63)&mask]; (void)ib[42];
    w=(w+64u)&mask; st->wptr=w;
    _vcn_db[st->doorbell]=w;
    __sync_synchronize();
    int ok=0;
    for(int i=0;i<40000000;i++) {
        if(fence[0]==seq) { ok=1; break; }
        __asm__ __volatile__("pause");
    }
    if(!ok) {
        for(int i=0;i<3000;i++) { if(fence[0]==seq){ok=1;break;} usleep(1000); }
    }
    if(!ok)
        printf("amdgpu-vcn: dec submit timeout seq=%u flags=%x fence=%08x\n",
                (unsigned)seq,(unsigned)flags,(unsigned)fence[0]);
    return ok?0:-1;
}

static int vcn_pool_submit(struct vcn_state *st, struct vcn_h264_dec *d, uint32_t flags,
        uint64_t msg_gva, uint64_t sess_gva, uint64_t target_gva,
        uint64_t bs_gva, uint64_t ctx_gva, uint64_t fb_gva, uint64_t it_gva,
        uint32_t seq) {
    return vcn_pool_submit_core(st,&d->pool,d->ib_off,d->fence_off,flags,
        msg_gva,sess_gva,target_gva,bs_gva,ctx_gva,fb_gva,it_gva,0,0,seq);
}

static int vcn_h264_init_hw(struct vcn_state *st, struct vcn_h264_dec *d) {
    if(!d->sps.frame_mbs_only_flag) {
        printf("amdgpu-vcn: interlaced stream unsupported\n");
        return -1;
    }
    d->width=d->mbw*16; d->height=d->mbh*16;
    if(d->width==0 || d->height==0 || d->width>4096 || d->height>4096) {
        printf("amdgpu-vcn: unsupported resolution %ux%u\n",(unsigned)d->width,(unsigned)d->height);
        return -1;
    }
    d->surf_pitch=(d->width+255u)&~255u;
    d->uv_pitch=((d->width/2u)+127u)&~127u;
    d->surf_bytes=(d->surf_pitch + d->uv_pitch)*d->height;
    unsigned width_in_mb=d->width/16, height_in_mb=d->height/16;
    unsigned fs=width_in_mb*height_in_mb, level_mbs;
    switch(d->sps.level_idc) {
        case 10: level_mbs=396; break;
        case 11: level_mbs=900; break;
        case 12: case 13: level_mbs=2376; break;
        case 20: level_mbs=2376; break;
        case 21: level_mbs=4752; break;
        case 22: level_mbs=8100; break;
        case 30: level_mbs=8100; break;
        case 31: level_mbs=18000; break;
        case 32: level_mbs=20480; break;
        case 40: level_mbs=32768; break;
        case 41: level_mbs=32768; break;
        case 42: level_mbs=34816; break;
        case 50: level_mbs=110400; break;
        case 51: case 52: level_mbs=184320; break;
        default: level_mbs=184320; break;
    }
    unsigned num_dpb=(level_mbs/fs)+1u;
    unsigned max_refs=(unsigned)d->sps.max_num_ref_frames+1u;
    if(max_refs>17u) max_refs=17u;
    unsigned cap=17u<num_dpb?17u:num_dpb;
    if(cap<max_refs) cap=max_refs;
    if(cap>17u) cap=17u;
    uint32_t mb_bytes=width_in_mb*height_in_mb*192u;
    d->ctx_size=cap*((mb_bytes+255u)&~255u);
    d->num_slots=(int)d->sps.max_num_ref_frames+1;
    if(d->num_slots<1) d->num_slots=1;
    if(d->num_slots>17) d->num_slots=17;
    uint32_t off=0;
    d->msg_off=off; off+=0x4000u;
    d->sess_off=off; off=(off+0x20000u+4095u)&~4095u;
    d->ib_off=off; off+=0x1000u;
    d->fence_off=off; off+=0x1000u;
    d->bs_off=off;
    d->bs_bytes=d->width*d->height/2u;
    if(d->bs_bytes<0x10000u) d->bs_bytes=0x10000u;
    d->bs_bytes=(d->bs_bytes+4095u)&~4095u;
    off+=d->bs_bytes;
    d->ctx_off=off; off+=((d->ctx_size+4095u)&~4095u);
    uint32_t surf_aligned=(d->surf_bytes+4095u)&~4095u;
    for(int i=0;i<d->num_slots;i++) { d->dpb_off[i]=off; off+=surf_aligned; }
    off=(off+VCN_POOL_CHUNK-1u)&~(VCN_POOL_CHUNK-1u);
    d->target_off=off; off+=surf_aligned;
    printf("amdgpu-vcn: alloc pool %ux%u surf=%x pitch=%u/%u slots=%d ctx=%x total=%x\n",
        (unsigned)d->width,(unsigned)d->height,(unsigned)d->surf_bytes,
        (unsigned)d->surf_pitch,(unsigned)d->uv_pitch,d->num_slots,
        (unsigned)d->ctx_size,(unsigned)off);
    if(vcn_pool_create(&d->pool,off)!=0) {
        printf("amdgpu-vcn: pool alloc failed size=%x\n",(unsigned)off);
        return -1;
    }
    d->pool_ready=1;
    vcn_pool_zero(&d->pool,d->sess_off,0x20000u);
    vcn_pool_zero(&d->pool,d->ctx_off,d->ctx_size);
    vcn_pool_zero(&d->pool,d->msg_off,0x4000u);
    volatile uint8_t *msg=vcn_pool_ptr(&d->pool,d->msg_off);
    vcn_put32(msg,0,40); vcn_put32(msg,4,56);
    vcn_put32(msg,8,1); vcn_put32(msg,12,0);
    vcn_put32(msg,16,d->stream_handle); vcn_put32(msg,20,0);
    vcn_put32(msg,24,1); vcn_put32(msg,28,40);
    vcn_put32(msg,32,16); vcn_put32(msg,36,0);
    vcn_put32(msg,40,7); vcn_put32(msg,44,0);
    vcn_put32(msg,48,d->width); vcn_put32(msg,52,d->height);
    __sync_synchronize();
    uint64_t msg_gva=d->pool.gva+d->msg_off;
    uint64_t sess_gva=d->pool.gva+d->sess_off;
    if(vcn_pool_submit(st,d,0x100001u,msg_gva,sess_gva,0,0,0,0,0,++d->seq_no)!=0)
        return -1;
    d->hw_ready=1;
    printf("amdgpu-vcn: h264 hw session created\n");
    return 0;
}

static int vcn_h264_decode_au(struct vcn_state *st, struct vcn_h264_dec *d, const uint8_t *au, uint32_t au_size, struct vcn_h264_slice *si) {
    if(!d->hw_ready && vcn_h264_init_hw(st,d)!=0) return -1;
    /* POC calculation */
    int32_t poc_top, poc_bot;
    uint32_t max_frame_num=1u<<(d->sps.log2_max_frame_num_minus4+4);
    if(d->sps.pic_order_cnt_type==2) {
        uint32_t fno;
        if(si->idr) { fno=0; d->prev_frame_num=0; d->prev_frame_num_offset=0; }
        else fno=(d->prev_frame_num>si->frame_num)?(d->prev_frame_num_offset+max_frame_num):d->prev_frame_num_offset;
        int32_t temp;
        if(si->idr) temp=0;
        else if(si->nal_ref_idc==0) temp=(int32_t)(2*(fno+si->frame_num))-1;
        else temp=(int32_t)(2*(fno+si->frame_num));
        poc_top=temp; poc_bot=temp;
        d->prev_frame_num=(int)si->frame_num;
        d->prev_frame_num_offset=(int)fno;
    } else if(d->sps.pic_order_cnt_type==0) {
        uint32_t max_lsb=1u<<(d->sps.log2_max_pic_order_cnt_lsb_minus4+4);
        int32_t msb;
        if(si->idr) { msb=0; }
        else {
            int prev_lsb=d->prev_ref_poc_lsb, prev_msb=d->prev_ref_poc_msb;
            if((int)si->poc_lsb < prev_lsb && (uint32_t)(prev_lsb-(int)si->poc_lsb)>=max_lsb/2) msb=prev_msb+(int32_t)max_lsb;
            else if((int)si->poc_lsb > prev_lsb && (uint32_t)((int)si->poc_lsb-prev_lsb)>max_lsb/2) msb=prev_msb-(int32_t)max_lsb;
            else msb=prev_msb;
        }
        poc_top=msb+(int32_t)si->poc_lsb;
        poc_bot=poc_top+si->delta_poc_bottom;
        if(si->idr || si->nal_ref_idc!=0) {
            d->prev_ref_poc_msb=msb; d->prev_ref_poc_lsb=(int)si->poc_lsb;
        }
    } else {
        /* type 1 minimal approximation */
        int32_t temp = si->idr?0:(si->nal_ref_idc==0? -1 : 0);
        poc_top = temp; poc_bot=temp;
    }
    /* choose free DPB slot */
    if(si->idr) d->nrefs=0;
    uint8_t used[17]; for(int i=0;i<17;i++) used[i]=0;
    for(int i=0;i<d->nrefs;i++) used[d->refs[i].slot&0x7fu]=1;
    int slot=0; while(slot<d->num_slots && used[slot]) slot++;
    if(slot>=d->num_slots) { printf("amdgpu-vcn: no free dpb slot\n"); return -1; }
    uint64_t dpb_gva=d->pool.gva + d->dpb_off[slot];
    uint32_t bsd_size=(au_size+127u)&~127u;
    if(bsd_size>d->bs_bytes) { printf("amdgpu-vcn: au too big %u > %u\n",(unsigned)au_size,(unsigned)d->bs_bytes); return -1; }
    vcn_pool_zero(&d->pool,d->bs_off,bsd_size);
    vcn_pool_copy_in(&d->pool,d->bs_off,au,au_size);
    /* build message */
    volatile uint8_t *msg=vcn_pool_ptr(&d->pool,d->msg_off);
    if(msg==NULL) return -1;
    vcn_bzero(msg,VCN_DEC_MSG_BYTES);
    vcn_put32(msg,0,40); vcn_put32(msg,4,1552);
    vcn_put32(msg,8,3); vcn_put32(msg,12,1);
    vcn_put32(msg,16,d->stream_handle); vcn_put32(msg,20,(uint32_t)d->frame_idx+1u);
    vcn_put32(msg,24,2); vcn_put32(msg,28,72);
    vcn_put32(msg,32,188); vcn_put32(msg,36,0);
    vcn_put32(msg,40,6); vcn_put32(msg,44,428);
    vcn_put32(msg,48,1124); vcn_put32(msg,52,0);
    vcn_put32(msg,56,0x10); vcn_put32(msg,60,260);
    vcn_put32(msg,64,168); vcn_put32(msg,68,0);
    uint32_t d0=72;
    vcn_put32(msg,d0+0,7);
    vcn_put32(msg,d0+4,1);
    vcn_put32(msg,d0+8,d->width);
    vcn_put32(msg,d0+12,d->height);
    vcn_put32(msg,d0+16,bsd_size);
    vcn_put32(msg,d0+20,0);
    vcn_put32(msg,d0+24,d->surf_bytes);
    vcn_put32(msg,d0+28,0);
    vcn_put32(msg,d0+32,0);
    vcn_put32(msg,d0+36,d->ctx_size);
    vcn_put32(msg,d0+40,VCN_DEC_SESS_BYTES);
    vcn_put32(msg,d0+44,0);
    vcn_put32(msg,d0+48,0);
    uint32_t db_pitch=(d->width+31u)&~31u;
    uint32_t luma_bytes=d->surf_pitch*d->height;
    vcn_put32(msg,d0+72,db_pitch);
    vcn_put32(msg,d0+76,0);
    vcn_put32(msg,d0+80,0);
    vcn_put32(msg,d0+84,0);
    vcn_put32(msg,d0+88,3);
    vcn_put32(msg,d0+92,0);
    vcn_put32(msg,d0+96,0);
    vcn_put32(msg,d0+100,d->surf_pitch);
    vcn_put32(msg,d0+104,d->uv_pitch);
    vcn_put32(msg,d0+108,0);
    vcn_put32(msg,d0+112,0);
    vcn_put32(msg,d0+116,3);
    vcn_put32(msg,d0+124,0);
    vcn_put32(msg,d0+128,0);
    vcn_put32(msg,d0+132,0);
    vcn_put32(msg,d0+136,0);
    vcn_put32(msg,d0+140,0);
    vcn_put32(msg,d0+144,luma_bytes);
    vcn_put32(msg,d0+148,luma_bytes);
    vcn_put32(msg,d0+152,0);
    vcn_put32(msg,d0+156,0);
    vcn_put32(msg,d0+160,1);
    uint32_t y0=260;
    vcn_put32(msg,y0+0,0);
    vcn_put32(msg,y0+4,d->surf_pitch);
    vcn_put32(msg,y0+8,d->height);
    vcn_put32(msg,y0+12,luma_bytes);
    vcn_put32(msg,y0+16,d->uv_pitch);
    vcn_put32(msg,y0+20,d->height/2);
    vcn_put32(msg,y0+24,d->uv_pitch*d->height);
    vcn_put32(msg,y0+28,(uint32_t)d->nrefs);
    vcn_put32(msg,y0+32,(uint32_t)dpb_gva);
    vcn_put32(msg,y0+36,(uint32_t)(dpb_gva>>32));
    for(int i=0;i<d->nrefs && i<16;i++) {
        uint64_t rgva=d->pool.gva + d->dpb_off[d->refs[i].slot&0x7fu];
        vcn_put32(msg,y0+40+i*4,(uint32_t)rgva);
        vcn_put32(msg,y0+104+i*4,(uint32_t)(rgva>>32));
    }
    uint32_t a0=428;
    int profile=d->sps.profile_idc==66?0:(d->sps.profile_idc==77?1:2);
    vcn_put32(msg,a0+0,(uint32_t)profile);
    vcn_put32(msg,a0+4,d->sps.level_idc);
    uint32_t spsf=0;
    spsf |= (uint32_t)d->sps.direct_8x8_inference_flag<<0;
    spsf |= (uint32_t)d->sps.mb_adaptive_frame_field_flag<<1;
    spsf |= (uint32_t)d->sps.frame_mbs_only_flag<<2;
    spsf |= (uint32_t)d->sps.delta_pic_order_always_zero_flag<<3;
    spsf |= (uint32_t)d->sps.gaps_in_frame_num_value_allowed_flag<<5;
    vcn_put32(msg,a0+8,spsf);
    uint32_t ppsf=0;
    ppsf |= (uint32_t)d->pps.transform_8x8_mode_flag<<0;
    ppsf |= (uint32_t)d->pps.redundant_pic_cnt_present_flag<<1;
    ppsf |= (uint32_t)d->pps.constrained_intra_pred_flag<<2;
    ppsf |= (uint32_t)d->pps.deblocking_filter_control_present_flag<<3;
    ppsf |= (uint32_t)d->pps.weighted_bipred_idc<<4;
    ppsf |= (uint32_t)d->pps.weighted_pred_flag<<6;
    ppsf |= (uint32_t)d->pps.bottom_field_pic_order_in_frame_present_flag<<7;
    ppsf |= (uint32_t)d->pps.entropy_coding_mode_flag<<8;
    vcn_put32(msg,a0+12,ppsf);
    msg[a0+16]=(uint8_t)d->sps.chroma_format_idc;
    msg[a0+17]=d->sps.bit_depth_luma_minus8;
    msg[a0+18]=d->sps.bit_depth_chroma_minus8;
    msg[a0+19]=d->sps.log2_max_frame_num_minus4;
    msg[a0+20]=d->sps.pic_order_cnt_type;
    msg[a0+21]=d->sps.log2_max_pic_order_cnt_lsb_minus4;
    msg[a0+22]=d->sps.max_num_ref_frames;
    msg[a0+24]=(uint8_t)d->pps.pic_init_qp_minus26;
    msg[a0+25]=(uint8_t)d->pps.pic_init_qs_minus26;
    msg[a0+26]=(uint8_t)d->pps.chroma_qp_index_offset;
    msg[a0+27]=(uint8_t)d->pps.second_chroma_qp_index_offset;
    msg[a0+28]=d->pps.num_slice_groups_minus1;
    msg[a0+29]=d->pps.slice_group_map_type;
    msg[a0+30]=(uint8_t)si->num_ref_l0;
    msg[a0+31]=(uint8_t)si->num_ref_l1;
    msg[a0+32]=(uint8_t)(d->pps.slice_group_change_rate_minus1&0xff);
    msg[a0+33]=(uint8_t)((d->pps.slice_group_change_rate_minus1>>8)&0xff);
    for(int i=0;i<6;i++) for(int j=0;j<16;j++) {
        uint8_t v=d->pps.ScalingList4x4[i][j];
        msg[a0+36+i*16+j]=v; msg[0x2800+i*16+j]=v;
    }
    for(int i=0;i<2;i++) for(int j=0;j<64;j++) {
        uint8_t v=d->pps.ScalingList8x8[i][j];
        msg[a0+132+i*64+j]=v; msg[0x2800+96+i*64+j]=v;
    }
    vcn_put32(msg,a0+260,si->frame_num);
    for(int i=0;i<16;i++) {
        if(i<d->nrefs) {
            vcn_put32(msg,a0+264+i*4,d->refs[i].frame_num);
            vcn_put32(msg,a0+336+i*8,(uint32_t)d->refs[i].poc_top);
            vcn_put32(msg,a0+340+i*8,(uint32_t)d->refs[i].poc_bot);
        }
    }
    vcn_put32(msg,a0+328,(uint32_t)poc_top);
    vcn_put32(msg,a0+332,(uint32_t)poc_bot);
    vcn_put32(msg,a0+464,slot);
    vcn_put32(msg,a0+468,(uint32_t)d->nrefs);
    for(int i=0;i<16;i++) {
        if(i<d->nrefs) msg[a0+472+i]=(uint8_t)((d->refs[i].slot&0x7fu)|(d->refs[i].long_term?0x80:0));
        else msg[a0+472+i]=0xff;
    }
    uint32_t usedflags=0;
    for(int i=0;i<d->nrefs && i<16;i++) usedflags |= 3u<<(2*i);
    vcn_put32(msg,a0+1120,usedflags);
    /* feedback header */
    vcn_put32(msg,0x2000,44); vcn_put32(msg,0x2004,44); vcn_put32(msg,0x2008,0);
    __sync_synchronize();
    uint64_t msg_gva=d->pool.gva+d->msg_off;
    uint64_t sess_gva=d->pool.gva+d->sess_off;
    uint64_t ctx_gva=d->pool.gva+d->ctx_off;
    uint64_t target_gva=d->pool.gva+d->target_off;
    uint64_t bs_gva=d->pool.gva+d->bs_off;
    uint64_t fb_gva=msg_gva+0x2000u;
    uint64_t it_gva=msg_gva+0x2800u;
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    if(vcn_pool_submit(st,d,0x100a1du,msg_gva,sess_gva,target_gva,bs_gva,ctx_gva,fb_gva,it_gva,++d->seq_no)!=0)
        return -1;
    clock_gettime(CLOCK_MONOTONIC, &t1);
    uint32_t dec_us=(uint32_t)((t1.tv_sec-t0.tv_sec)*1000000 + (t1.tv_nsec-t0.tv_nsec)/1000);
    d->total_dec_us += dec_us;
    (void)msg_gva; (void)luma_bytes;
    vcn_h264_apply_marking(d,si,(uint8_t)slot,poc_top,poc_bot);
    vcn_h264_filter_refs_after(d);
    d->frame_idx++;
    return 0;
}

static void vcn_smu_power_down_inst(uint32_t inst);
static void vcn_h264_hw_close(struct vcn_state *st, struct vcn_h264_dec *d) {
    if(!d->hw_ready) return;
    volatile uint8_t *msg=vcn_pool_ptr(&d->pool,d->msg_off);
    vcn_bzero(msg,VCN_DEC_MSG_BYTES);
    vcn_put32(msg,0,40); vcn_put32(msg,4,24);
    vcn_put32(msg,8,0); vcn_put32(msg,12,2);
    vcn_put32(msg,16,d->stream_handle); vcn_put32(msg,20,0);
    __sync_synchronize();
    uint64_t msg_gva=d->pool.gva+d->msg_off;
    uint64_t sess_gva=d->pool.gva+d->sess_off;
    (void)vcn_pool_submit(st,d,0x100001u,msg_gva,sess_gva,0,0,0,0,0,++d->seq_no);
    volatile uint8_t *sh=st->vcpu + st->fw_shared_off;
    put32(sh,17,get32(sh,17)|2u);
    for(int i=0;i<1000;i++) {
        if((vcn_rreg(st,0x2u)&3u)==1u) break;
        usleep(100);
    }
    for(int i=0;i<1000;i++) {
        if(vcn_rreg(st,0xacu)==vcn_rreg(st,0xadu)) break;
        usleep(100);
    }
    uint32_t pwr=vcn_rreg(st,0x2u);
    vcn_wreg(st,0x2u,pwr&~4u);
    (void)vcn_rreg(st,0x143u);
    vcn_smu_power_down_inst(st->inst);
    d->hw_ready=0;
    printf("amdgpu-vcn: hw closed pwr=%08x\n",(unsigned)vcn_rreg(st,0x2u));
    vcn_pool_destroy(&d->pool);
    d->pool_ready=0;
}

static void vcn_smu_power_down_inst(uint32_t inst) {
    bsp_amdgpu_ip_t mp1;
    if(bsp_amdgpu_discovery_ip(_disc,sizeof(_disc),0,1,0,&mp1)==0 && mp1.base_count>0) {
        uint32_t mp1b=bsp_amdgpu_ip_reg_base(&mp1,0);
        (void)smu_cmd(mp1b, inst==0 ? 0x06u : 0x04u, 0u);
    }
}
int32_t bsp_amdgpu_vcn_h264_dec_open(uint32_t inst) {
    if(inst>=2u || !_vcn[inst].inited) return -1;
    if(_h264_dec[inst].hw_ready) bsp_amdgpu_vcn_h264_dec_close(inst);
    vcn_bzero((volatile uint8_t*)&_h264_dec[inst],sizeof(_h264_dec[inst]));
    _h264_dec[inst].stream_handle=1;
    return 0;
}

int32_t bsp_amdgpu_vcn_h264_dec_packet(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t *nv12, uint32_t cap, uint32_t *out_w, uint32_t *out_h) {
    if(inst>=2u || !_vcn[inst].inited || data==NULL || size<4) return -1;
    struct vcn_state *st=&_vcn[inst];
    struct vcn_h264_dec *d=&_h264_dec[inst];
    struct vcn_h264_slice first_si; int first_valid=0;
    uint32_t pos=0;
    while(pos+3 < size) {
        int sc=0;
        if(data[pos]==0 && data[pos+1]==0 && data[pos+2]==1) sc=3;
        else if(pos+4<=size && data[pos]==0 && data[pos+1]==0 && data[pos+2]==0 && data[pos+3]==1) sc=4;
        if(!sc) { pos++; continue; }
        uint32_t hdr=pos+(uint32_t)sc;
        if(hdr>=size) break;
        int nal_ref=data[hdr]>>5;
        int nal_type=data[hdr]&0x1f;
        uint32_t body=hdr+1;
        uint32_t next=body;
        while(next+2 < size) {
            if(data[next]==0 && data[next+1]==0 && (data[next+2]==1 || (next+3<size && data[next+2]==0 && data[next+3]==1))) break;
            next++;
        }
        if(next+2>=size) next=size;
        uint32_t blen=next>body?next-body:0;
        if(nal_type==7 || nal_type==8) {
            uint8_t rb[1024];
            int rbl=vcn_nal_unescape(data+body,blen,rb,sizeof(rb));
            if(nal_type==7) vcn_h264_parse_sps(d,rb,rbl);
            else { uint32_t pid; vcn_h264_parse_pps(d,rb,rbl,&pid); }
        } else if(nal_type==1 || nal_type==5) {
            uint8_t rb[1024];
            int rbl=vcn_nal_unescape(data+body,blen,rb,sizeof(rb));
            struct vcn_h264_slice si;
            if(first_valid==0 && vcn_h264_parse_slice(d,rb,rbl,nal_type,nal_ref,&si)==0) {
                first_si=si; first_valid=1;
            }
        }
        pos=next;
    }
    if(!first_valid) return 0;
    if(vcn_h264_decode_au(st,d,data,size,&first_si)!=0) return -1;
    uint32_t ow=d->disp_width, oh=d->disp_height;
    if(out_w) *out_w=ow;
    if(out_h) *out_h=oh;
    uint32_t need=ow*oh + ow*(oh/2u);
    if(nv12!=NULL) {
        if(cap < need) return -2;
        uint32_t unit_x=1, unit_y=(d->sps.frame_mbs_only_flag?1u:2u);
        if(d->sps.chroma_format_idc==1) { unit_x=2; unit_y*=2; }
        uint32_t y_off=d->target_off;
        uint32_t y_row=(uint32_t)d->sps.crop_top*unit_y;
        uint32_t y_col=(uint32_t)d->sps.crop_left*unit_x;
        for(uint32_t r=0;r<oh;r++)
            vcn_pool_copy_out(&d->pool,y_off+(y_row+r)*d->surf_pitch+y_col,
                    nv12+r*ow,ow);
        uint32_t luma_bytes=d->surf_pitch*d->height;
        uint32_t uv_base=d->target_off+luma_bytes;
        uint32_t uv_row=(uint32_t)d->sps.crop_top*unit_y/2u;
        uint32_t uv_col=(uint32_t)d->sps.crop_left*unit_x; /* bytes in NV12: unit_x=pixels */
        uint8_t *dst=nv12+ow*oh;
        uint32_t uvw=ow;
        for(uint32_t r=0;r<oh/2u;r++)
            vcn_pool_copy_out(&d->pool,uv_base+(uv_row+r)*(d->uv_pitch*2u)+uv_col,
                    dst+r*uvw,uvw);
    }
    return 1;
}

int32_t bsp_amdgpu_vcn_h264_dec_packet_direct(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t **y, uint32_t *y_stride, uint8_t **uv, uint32_t *uv_stride,
        uint32_t *out_w, uint32_t *out_h) {
    int r=bsp_amdgpu_vcn_h264_dec_packet(inst,data,size,NULL,0,out_w,out_h);
    if(r!=1) return r;
    if(inst>=2u) return -1;
    struct vcn_h264_dec *d=&_h264_dec[inst];
    if(d->surf_bytes>VCN_POOL_CHUNK) return -4;
    uint32_t unit_x=1, unit_y=(d->sps.frame_mbs_only_flag?1u:2u);
    if(d->sps.chroma_format_idc==1) { unit_x=2; unit_y*=2; }
    uint32_t yrow=(uint32_t)d->sps.crop_top*unit_y;
    uint32_t ycol=(uint32_t)d->sps.crop_left*unit_x;
    uint32_t luma_bytes=d->surf_pitch*d->height;
    uint8_t *base=(uint8_t*)(uintptr_t)vcn_pool_ptr(&d->pool,d->target_off);
    if(y) *y=base + yrow*d->surf_pitch + ycol;
    if(y_stride) *y_stride=d->surf_pitch;
    if(uv) *uv=base + luma_bytes + (yrow/2u)*(d->uv_pitch*2u) + d->sps.crop_left*unit_x;
    if(uv_stride) *uv_stride=d->uv_pitch*2u;
    return 1;
}

int32_t bsp_amdgpu_vcn_h264_dec_close(uint32_t inst) {
    if(inst>=2u || !_vcn[inst].inited) return -1;
    uint64_t total=_h264_dec[inst].total_dec_us;
    uint32_t frames=(uint32_t)_h264_dec[inst].frame_idx;
    vcn_h264_hw_close(&_vcn[inst],&_h264_dec[inst]);
    if(frames>0)
        printf("amdgpu-vcn: dec frames=%u total_us=%llu avg_us=%llu\n",
            (unsigned)frames,(unsigned long long)total,
            (unsigned long long)(total/frames));
    return 0;
}


/* ---------------- minimal HEVC (H.265) hardware decoder ---------------- */
#define H265_MAX_SPS_RPS 64
struct vcn_h265_rps {
    int num_delta_pocs, num_negative_pics, rps_idx_num_delta_pocs;
    int delta_poc[32];
    uint8_t used[32];
};
struct vcn_h265_sps {
    uint32_t width, height, disp_w, disp_h;
    uint32_t crop_left, crop_right, crop_top, crop_bottom;
    uint8_t chroma_format_idc, separate_colour_plane_flag;
    uint8_t bit_depth_luma_minus8, bit_depth_chroma_minus8;
    uint8_t log2_max_poc_lsb_minus4;
    uint8_t max_dec_pic_buffering_minus1;
    uint8_t log2_min_cb_minus3, log2_diff_max_min_cb;
    uint8_t log2_min_tb_minus2, log2_diff_max_min_tb;
    uint8_t max_transform_hierarchy_depth_inter, max_transform_hierarchy_depth_intra;
    uint8_t pcm_enabled_flag, pcm_loop_filter_disabled_flag;
    uint8_t pcm_sample_bit_depth_luma_minus1, pcm_sample_bit_depth_chroma_minus1;
    uint8_t log2_min_pcm_cb_minus3, log2_diff_max_min_pcm_cb;
    uint8_t scaling_list_enabled_flag, amp_enabled_flag, sao_enabled_flag;
    uint8_t long_term_ref_pics_present_flag, sps_temporal_mvp_enabled_flag, strong_intra_smoothing_enabled_flag;
    uint8_t num_st_rps, num_long_term_ref_pics_sps;
    struct vcn_h265_rps st_rps[H265_MAX_SPS_RPS];
    uint16_t lt_poc_lsb[32];
    uint8_t lt_used[32];
    uint8_t valid;
};
struct vcn_h265_pps {
    uint8_t valid;
    uint8_t dependent_slice_segments_enabled_flag, output_flag_present_flag;
    uint8_t num_extra_slice_header_bits;
    uint8_t sign_data_hiding_enabled_flag, cabac_init_present_flag;
    uint8_t num_ref_idx_l0_default_active_minus1, num_ref_idx_l1_default_active_minus1;
    int8_t init_qp_minus26;
    uint8_t constrained_intra_pred_flag, transform_skip_enabled_flag, cu_qp_delta_enabled_flag;
    uint8_t diff_cu_qp_delta_depth;
    int8_t cb_qp_offset, cr_qp_offset;
    uint8_t slice_chroma_qp_offsets_present_flag;
    uint8_t weighted_pred_flag, weighted_bipred_flag;
    uint8_t transquant_bypass_enabled_flag;
    uint8_t tiles_enabled_flag, entropy_coding_sync_enabled_flag;
    uint8_t num_tile_columns_minus1, num_tile_rows_minus1, uniform_spacing_flag;
    uint8_t loop_filter_across_tiles_enabled_flag;
    uint16_t column_width_minus1[19], row_height_minus1[21];
    uint8_t loop_filter_across_slices_enabled_flag;
    uint8_t deblocking_filter_control_present_flag, deblocking_override_enabled_flag, deblocking_disabled_flag;
    int8_t beta_offset_div2, tc_offset_div2;
    uint8_t lists_modification_present_flag, slice_header_extension_present_flag;
    uint8_t log2_parallel_merge_level_minus2;
};
struct vcn_h265_slice {
    int valid;
    int nal_type, temporal_id, is_idr, is_irap, is_ref;
    uint32_t first_slice, pps_id, slice_type;
    int32_t poc_lsb, curr_poc;
    struct vcn_h265_rps rps;
    uint32_t st_rps_bits;
    int have_rps;
};
struct vcn_h265_ref { uint8_t slot; int32_t poc; uint8_t long_term; uint32_t lt_idx; };
struct vcn_h265_dec {
    int hw_ready;
    uint32_t stream_handle, seq_no, frame_idx;
    struct vcn_h265_sps sps;
    struct vcn_h265_pps pps;
    struct vcn_h265_ref refs[16];
    int nrefs;
    int32_t prev_poc_tid0;
    uint32_t width, height, disp_w, disp_h;
    uint32_t surf_pitch, uv_pitch, surf_bytes, luma_bytes;
    uint32_t dpb_pitch, dpb_uv_pitch, dpb_luma_bytes, dpb_surf_bytes;
    int want_p010, out_p010;
    uint32_t ctx_size, num_slots;
    uint32_t msg_off, sess_off, ib_off, fence_off, bs_off, bs_bytes, ctx_off, target_off;
    uint32_t last_out_off;
    uint32_t dpb_off[17];
    uint64_t total_dec_us;
    struct vcn_pool pool;
    int pool_ready;
};
static struct vcn_h265_dec _h265_dec[2];

static void vcn_h265_skip_ptl(struct vcn_br *b, int max_sub_layers_minus1) {
    int profile_space=(int)vcn_br_u(b,2); (void)profile_space;
    int tier=(int)vcn_br_u(b,1); (void)tier;
    int profile=vcn_br_u(b,5);
    uint32_t compat=0;
    for(int i=0;i<32;i++) { if(vcn_br_u(b,1)) compat |= (1u<<i); }
    vcn_br_skip(b,4);
    #define H265_CHK(id) (profile==(id) || (compat & (1u<<(id))))
    if(H265_CHK(4)||H265_CHK(5)||H265_CHK(6)||H265_CHK(7)||H265_CHK(8)||H265_CHK(9)||H265_CHK(10)) {
        vcn_br_skip(b,9);
        if(H265_CHK(5)||H265_CHK(9)||H265_CHK(10)) { vcn_br_skip(b,1); vcn_br_skip(b,33); }
        else vcn_br_skip(b,34);
    } else if(H265_CHK(2)) {
        vcn_br_skip(b,43);
    } else vcn_br_skip(b,43);
    #undef H265_CHK
    vcn_br_skip(b,1); /* inbld flag */
    vcn_br_skip(b,8); /* level idc */
    for(int i=0;i<max_sub_layers_minus1;i++) vcn_br_u(b,1);
    for(int i=0;i<max_sub_layers_minus1;i++) vcn_br_u(b,1);
    if(max_sub_layers_minus1>0) for(int i=max_sub_layers_minus1;i<8;i++) vcn_br_skip(b,2);
}
static int vcn_h265_parse_rps(struct vcn_br *b, struct vcn_h265_rps *r, struct vcn_h265_sps *sps, int is_slice, int rps_pos) {
    vcn_bzero((volatile uint8_t*)r,sizeof(*r));
    int predict=0;
    if((is_slice ? (sps->num_st_rps>0) : (rps_pos>0)) && sps->num_st_rps>0)
        predict=(int)vcn_br_u(b,1);
    if(predict) {
        const struct vcn_h265_rps *ref=NULL;
        if(is_slice) {
            uint32_t d=vcn_br_ue(b)+1u;
            if(d>sps->num_st_rps) return -1;
            ref=&sps->st_rps[sps->num_st_rps-d];
        } else ref=&sps->st_rps[rps_pos-1];
        r->rps_idx_num_delta_pocs=ref->num_delta_pocs;
        int sign=(int)vcn_br_u(b,1);
        int abs_delta=(int)vcn_br_ue(b)+1;
        int delta=(1-(sign<<1))*abs_delta;
        int k=0,k0=0;
        for(int i=0;i<=ref->num_delta_pocs;i++) {
            int used=(int)vcn_br_u(b,1);
            int use_delta=0;
            if(!used) use_delta=(int)vcn_br_u(b,1);
            if(used||use_delta) {
                int dp=(i<ref->num_delta_pocs)?(delta+ref->delta_poc[i]):delta;
                if(k<32) { r->delta_poc[k]=dp; r->used[k]=(uint8_t)used; if(dp<0) k0++; k++; }
            }
        }
        r->num_delta_pocs=k; r->num_negative_pics=k0;
        for(int i=1;i<k;i++) {
            int dp=r->delta_poc[i], used=r->used[i];
            for(int j=i-1;j>=0;j--) {
                if(dp<r->delta_poc[j]) { r->delta_poc[j+1]=r->delta_poc[j]; r->used[j+1]=r->used[j]; r->delta_poc[j]=dp; r->used[j]=(uint8_t)used; }
            }
        }
        for(int i=0;i<k0/2;i++) {
            int j=k0-1-i;
            int t=r->delta_poc[i]; r->delta_poc[i]=r->delta_poc[j]; r->delta_poc[j]=t;
            uint8_t u=r->used[i]; r->used[i]=r->used[j]; r->used[j]=u;
        }
    } else {
        uint32_t neg=vcn_br_ue(b), pos=vcn_br_ue(b);
        if(neg>=32||pos>=32) return -1;
        r->num_negative_pics=(int)neg; r->num_delta_pocs=(int)(neg+pos);
        int prev=0;
        for(uint32_t i=0;i<neg;i++) {
            int dp=(int)vcn_br_ue(b)+1;
            prev -= dp;
            r->delta_poc[i]=prev;
            r->used[i]=(uint8_t)vcn_br_u(b,1);
        }
        prev=0;
        for(uint32_t i=0;i<pos;i++) {
            int dp=(int)vcn_br_ue(b)+1;
            prev += dp;
            r->delta_poc[neg+i]=prev;
            r->used[neg+i]=(uint8_t)vcn_br_u(b,1);
        }
    }
    return b->err?-1:0;
}
static int vcn_h265_parse_sps(struct vcn_h265_dec *d, const uint8_t *rb, int n) {
    struct vcn_h265_sps *s=&d->sps;
    vcn_bzero((volatile uint8_t*)s,sizeof(*s));
    struct vcn_br b={rb,(uint32_t)n*8,0,0};
    vcn_br_skip(&b,4); /* vps id */
    int max_sub=(int)vcn_br_u(&b,3);
    vcn_br_skip(&b,1); /* temporal nesting */
    vcn_h265_skip_ptl(&b,max_sub);
    vcn_br_ue(&b); /* sps id */
    s->chroma_format_idc=(uint8_t)vcn_br_ue(&b);
    if(s->chroma_format_idc==3) s->separate_colour_plane_flag=(uint8_t)vcn_br_u(&b,1);
    s->width=vcn_br_ue(&b); s->height=vcn_br_ue(&b);
    uint32_t cl=0,cr=0,ct=0,cb=0;
    int conf=(int)vcn_br_u(&b,1);
    if(conf) { cl=vcn_br_ue(&b); cr=vcn_br_ue(&b); ct=vcn_br_ue(&b); cb=vcn_br_ue(&b); }
    uint32_t subw=(s->chroma_format_idc==1||s->chroma_format_idc==2)?2u:1u;
    uint32_t subh=(s->chroma_format_idc==1)?2u:1u;
    s->crop_left=cl; s->crop_right=cr; s->crop_top=ct; s->crop_bottom=cb;
    s->disp_w=s->width-(cl+cr)*subw; s->disp_h=s->height-(ct+cb)*subh;
    if(s->disp_w>s->width) s->disp_w=s->width;
    if(s->disp_h>s->height) s->disp_h=s->height;
    s->bit_depth_luma_minus8=(uint8_t)vcn_br_ue(&b);
    s->bit_depth_chroma_minus8=(uint8_t)vcn_br_ue(&b);
    s->log2_max_poc_lsb_minus4=(uint8_t)vcn_br_ue(&b);
    int ordering=(int)vcn_br_u(&b,1);
    int start=ordering?0:max_sub;
    for(int i=start;i<=max_sub;i++) {
        s->max_dec_pic_buffering_minus1=(uint8_t)vcn_br_ue(&b);
        vcn_br_ue(&b); vcn_br_ue(&b);
    }
    s->log2_min_cb_minus3=(uint8_t)vcn_br_ue(&b);
    s->log2_diff_max_min_cb=(uint8_t)vcn_br_ue(&b);
    s->log2_min_tb_minus2=(uint8_t)vcn_br_ue(&b);
    s->log2_diff_max_min_tb=(uint8_t)vcn_br_ue(&b);
    s->max_transform_hierarchy_depth_inter=(uint8_t)vcn_br_ue(&b);
    s->max_transform_hierarchy_depth_intra=(uint8_t)vcn_br_ue(&b);
    s->scaling_list_enabled_flag=(uint8_t)vcn_br_u(&b,1);
    if(s->scaling_list_enabled_flag) {
        int present=(int)vcn_br_u(&b,1);
        if(present) { printf("h265: scaling list data unsupported\n"); return -1; }
    }
    s->amp_enabled_flag=(uint8_t)vcn_br_u(&b,1);
    s->sao_enabled_flag=(uint8_t)vcn_br_u(&b,1);
    s->pcm_enabled_flag=(uint8_t)vcn_br_u(&b,1);
    if(s->pcm_enabled_flag) {
        s->pcm_sample_bit_depth_luma_minus1=(uint8_t)vcn_br_u(&b,4);
        s->pcm_sample_bit_depth_chroma_minus1=(uint8_t)vcn_br_u(&b,4);
        s->log2_min_pcm_cb_minus3=(uint8_t)vcn_br_ue(&b);
        s->log2_diff_max_min_pcm_cb=(uint8_t)vcn_br_ue(&b);
        s->pcm_loop_filter_disabled_flag=(uint8_t)vcn_br_u(&b,1);
    }
    s->num_st_rps=(uint8_t)vcn_br_ue(&b);
    if(s->num_st_rps>H265_MAX_SPS_RPS) return -1;
    for(int i=0;i<s->num_st_rps;i++)
        if(vcn_h265_parse_rps(&b,&s->st_rps[i],s,0,i)!=0) return -1;
    s->long_term_ref_pics_present_flag=(uint8_t)vcn_br_u(&b,1);
    if(s->long_term_ref_pics_present_flag) {
        s->num_long_term_ref_pics_sps=(uint8_t)vcn_br_ue(&b);
        int npoc=s->log2_max_poc_lsb_minus4+4;
        for(int i=0;i<s->num_long_term_ref_pics_sps && i<32;i++) {
            s->lt_poc_lsb[i]=(uint16_t)vcn_br_u(&b,npoc);
            s->lt_used[i]=(uint8_t)vcn_br_u(&b,1);
        }
    }
    s->sps_temporal_mvp_enabled_flag=(uint8_t)vcn_br_u(&b,1);
    s->strong_intra_smoothing_enabled_flag=(uint8_t)vcn_br_u(&b,1);
    vcn_br_u(&b,1); /* vui present; stop */
    s->valid=!b.err;
    printf("h265: SPS %ux%u disp=%ux%u chroma=%u bd=%u/%u log2poc=%u maxbuf=%u cb=%u/%u tb=%u/%u td=%u/%u scal=%u amp=%u sao=%u pcm=%u strps=%u lt=%u tmvp=%u strong=%u\n",
        (unsigned)s->width,(unsigned)s->height,(unsigned)s->disp_w,(unsigned)s->disp_h,
        (unsigned)s->chroma_format_idc,(unsigned)s->bit_depth_luma_minus8,(unsigned)s->bit_depth_chroma_minus8,
        (unsigned)s->log2_max_poc_lsb_minus4,(unsigned)s->max_dec_pic_buffering_minus1,
        (unsigned)s->log2_min_cb_minus3,(unsigned)s->log2_diff_max_min_cb,
        (unsigned)s->log2_min_tb_minus2,(unsigned)s->log2_diff_max_min_tb,
        (unsigned)s->max_transform_hierarchy_depth_inter,(unsigned)s->max_transform_hierarchy_depth_intra,
        (unsigned)s->scaling_list_enabled_flag,(unsigned)s->amp_enabled_flag,(unsigned)s->sao_enabled_flag,
        (unsigned)s->pcm_enabled_flag,(unsigned)s->num_st_rps,(unsigned)s->long_term_ref_pics_present_flag,
        (unsigned)s->sps_temporal_mvp_enabled_flag,(unsigned)s->strong_intra_smoothing_enabled_flag);
    return s->valid?0:-1;
}
static int vcn_h265_parse_pps(struct vcn_h265_dec *d, const uint8_t *rb, int n, uint32_t *pps_id) {
    struct vcn_h265_pps *p=&d->pps;
    vcn_bzero((volatile uint8_t*)p,sizeof(*p));
    p->uniform_spacing_flag=1;
    struct vcn_br b={rb,(uint32_t)n*8,0,0};
    *pps_id=vcn_br_ue(&b);
    vcn_br_ue(&b); /* sps id */
    p->dependent_slice_segments_enabled_flag=(uint8_t)vcn_br_u(&b,1);
    p->output_flag_present_flag=(uint8_t)vcn_br_u(&b,1);
    p->num_extra_slice_header_bits=(uint8_t)vcn_br_u(&b,3);
    p->sign_data_hiding_enabled_flag=(uint8_t)vcn_br_u(&b,1);
    p->cabac_init_present_flag=(uint8_t)vcn_br_u(&b,1);
    p->num_ref_idx_l0_default_active_minus1=(uint8_t)vcn_br_ue(&b);
    p->num_ref_idx_l1_default_active_minus1=(uint8_t)vcn_br_ue(&b);
    p->init_qp_minus26=(int8_t)vcn_br_se(&b);
    p->constrained_intra_pred_flag=(uint8_t)vcn_br_u(&b,1);
    p->transform_skip_enabled_flag=(uint8_t)vcn_br_u(&b,1);
    p->cu_qp_delta_enabled_flag=(uint8_t)vcn_br_u(&b,1);
    if(p->cu_qp_delta_enabled_flag) p->diff_cu_qp_delta_depth=(uint8_t)vcn_br_ue(&b);
    p->cb_qp_offset=(int8_t)vcn_br_se(&b);
    p->cr_qp_offset=(int8_t)vcn_br_se(&b);
    p->slice_chroma_qp_offsets_present_flag=(uint8_t)vcn_br_u(&b,1);
    p->weighted_pred_flag=(uint8_t)vcn_br_u(&b,1);
    p->weighted_bipred_flag=(uint8_t)vcn_br_u(&b,1);
    p->transquant_bypass_enabled_flag=(uint8_t)vcn_br_u(&b,1);
    p->tiles_enabled_flag=(uint8_t)vcn_br_u(&b,1);
    p->entropy_coding_sync_enabled_flag=(uint8_t)vcn_br_u(&b,1);
    if(p->tiles_enabled_flag) {
        p->num_tile_columns_minus1=(uint8_t)vcn_br_ue(&b);
        p->num_tile_rows_minus1=(uint8_t)vcn_br_ue(&b);
        p->uniform_spacing_flag=(uint8_t)vcn_br_u(&b,1);
        if(!p->uniform_spacing_flag) {
            for(int i=0;i<p->num_tile_columns_minus1 && i<19;i++)
                p->column_width_minus1[i]=(uint16_t)vcn_br_ue(&b);
            for(int i=0;i<p->num_tile_rows_minus1 && i<21;i++)
                p->row_height_minus1[i]=(uint16_t)vcn_br_ue(&b);
        }
        p->loop_filter_across_tiles_enabled_flag=(uint8_t)vcn_br_u(&b,1);
    } else {
        p->loop_filter_across_tiles_enabled_flag=1;
    }
    p->loop_filter_across_slices_enabled_flag=(uint8_t)vcn_br_u(&b,1);
    p->deblocking_filter_control_present_flag=(uint8_t)vcn_br_u(&b,1);
    if(p->deblocking_filter_control_present_flag) {
        p->deblocking_override_enabled_flag=(uint8_t)vcn_br_u(&b,1);
        p->deblocking_disabled_flag=(uint8_t)vcn_br_u(&b,1);
        if(!p->deblocking_disabled_flag) {
            p->beta_offset_div2=(int8_t)vcn_br_se(&b);
            p->tc_offset_div2=(int8_t)vcn_br_se(&b);
        }
    }
    int pps_scaling=(int)vcn_br_u(&b,1);
    if(pps_scaling) { printf("h265: pps scaling list unsupported\n"); return -1; }
    p->lists_modification_present_flag=(uint8_t)vcn_br_u(&b,1);
    p->log2_parallel_merge_level_minus2=(uint8_t)vcn_br_ue(&b);
    p->slice_header_extension_present_flag=(uint8_t)vcn_br_u(&b,1);
    p->valid=!b.err;
    printf("h265: PPS id=%u dep=%u out=%u extra=%u sighide=%u cabacinit=%u l0=%u l1=%u qp=%d cb=%d cr=%d w=%u/%u bypass=%u tiles=%u wpp=%u lf_tiles=%u lf_slices=%u dbk=%u/%u/%u beta=%d tc=%d lists=%u parmerge=%u\n",
        (unsigned)*pps_id,(unsigned)p->dependent_slice_segments_enabled_flag,(unsigned)p->output_flag_present_flag,
        (unsigned)p->num_extra_slice_header_bits,(unsigned)p->sign_data_hiding_enabled_flag,(unsigned)p->cabac_init_present_flag,
        (unsigned)p->num_ref_idx_l0_default_active_minus1,(unsigned)p->num_ref_idx_l1_default_active_minus1,
        (int)p->init_qp_minus26,(int)p->cb_qp_offset,(int)p->cr_qp_offset,
        (unsigned)p->weighted_pred_flag,(unsigned)p->weighted_bipred_flag,(unsigned)p->transquant_bypass_enabled_flag,
        (unsigned)p->tiles_enabled_flag,(unsigned)p->entropy_coding_sync_enabled_flag,
        (unsigned)p->loop_filter_across_tiles_enabled_flag,(unsigned)p->loop_filter_across_slices_enabled_flag,
        (unsigned)p->deblocking_filter_control_present_flag,(unsigned)p->deblocking_override_enabled_flag,(unsigned)p->deblocking_disabled_flag,
        (int)p->beta_offset_div2,(int)p->tc_offset_div2,(unsigned)p->lists_modification_present_flag,
        (unsigned)p->log2_parallel_merge_level_minus2);
    return p->valid?0:-1;
}
static int vcn_h265_compute_poc(struct vcn_h265_sps *sps, int poc_tid0, int poc_lsb, int nal_type) {
    int max_lsb=1<<(sps->log2_max_poc_lsb_minus4+4);
    int prev_lsb=poc_tid0 % max_lsb;
    int prev_msb=poc_tid0 - prev_lsb;
    int msb;
    if(poc_lsb < prev_lsb && prev_lsb-poc_lsb >= max_lsb/2) msb=prev_msb+max_lsb;
    else if(poc_lsb > prev_lsb && poc_lsb-prev_lsb > max_lsb/2) msb=prev_msb-max_lsb;
    else msb=prev_msb;
    if(nal_type==16||nal_type==17||nal_type==18) msb=0;
    return msb+poc_lsb;
}
static int vcn_h265_parse_slice(struct vcn_h265_dec *d, const uint8_t *rb, int n, int nal_type, int temporal_id, struct vcn_h265_slice *sh) {
    vcn_bzero((volatile uint8_t*)sh,sizeof(*sh));
    sh->nal_type=nal_type; sh->temporal_id=temporal_id;
    sh->is_idr=(nal_type==19||nal_type==20);
    sh->is_irap=(nal_type>=16 && nal_type<=23);
    sh->is_ref=(nal_type>=1 && nal_type<=9 && (nal_type&1)) || sh->is_irap;
    struct vcn_br b={rb,(uint32_t)n*8,0,0};
    uint32_t first=vcn_br_u(&b,1);
    sh->first_slice=first;
    if(sh->is_irap) vcn_br_u(&b,1); /* no_output_of_prior_pics */
    sh->pps_id=vcn_br_ue(&b);
    if(!first) {
        if(d->pps.dependent_slice_segments_enabled_flag) vcn_br_u(&b,1);
        uint32_t ctb_w=(d->sps.width + (1u<<(d->sps.log2_min_cb_minus3+3+d->sps.log2_diff_max_min_cb))-1u) >> (d->sps.log2_min_cb_minus3+3+d->sps.log2_diff_max_min_cb);
        uint32_t ctb_h=(d->sps.height + (1u<<(d->sps.log2_min_cb_minus3+3+d->sps.log2_diff_max_min_cb))-1u) >> (d->sps.log2_min_cb_minus3+3+d->sps.log2_diff_max_min_cb);
        uint32_t nctb=ctb_w*ctb_h; int bits=0; while((1u<<bits)<nctb) bits++;
        vcn_br_skip(&b,bits);
        sh->valid=!b.err; return b.err?-1:0;
    }
    sh->slice_type=vcn_br_ue(&b);
    if(d->pps.output_flag_present_flag) vcn_br_u(&b,1);
    if(d->sps.separate_colour_plane_flag) vcn_br_u(&b,2);
    if(!sh->is_idr) {
        int npoc=d->sps.log2_max_poc_lsb_minus4+4;
        sh->poc_lsb=(int32_t)vcn_br_u(&b,npoc);
        int sps_flag=(int)vcn_br_u(&b,1);
        int pos_after_flag=(int)b.pos;
        if(!sps_flag) {
            if(vcn_h265_parse_rps(&b,&sh->rps,&d->sps,1,0)!=0) return -1;
            sh->have_rps=1;
            sh->st_rps_bits=(uint32_t)((int)b.pos-pos_after_flag);
        } else {
            if(d->sps.num_st_rps>0) {
                int bits=0; while((1u<<bits)<d->sps.num_st_rps) bits++;
                int idx=bits>0?(int)vcn_br_u(&b,bits):0;
                if(idx>=d->sps.num_st_rps) return -1;
                sh->rps=d->sps.st_rps[idx];
                sh->have_rps=1;
            }
            sh->st_rps_bits=0;
        }
        if(d->sps.long_term_ref_pics_present_flag) {
            uint32_t nlts=0, nlt=0;
            if(d->sps.num_long_term_ref_pics_sps>0) nlts=vcn_br_ue(&b);
            nlt=vcn_br_ue(&b);
            int maxpoc=d->sps.log2_max_poc_lsb_minus4+4;
            for(uint32_t i=0;i<nlts+nlt;i++) {
                if(i<nlts) {
                    if(d->sps.num_long_term_ref_pics_sps>1) {
                        int bits=0; while((1u<<bits)<d->sps.num_long_term_ref_pics_sps) bits++;
                        vcn_br_u(&b,bits);
                    }
                } else {
                    vcn_br_u(&b,maxpoc); vcn_br_u(&b,1);
                }
                int dmsb=(int)vcn_br_u(&b,1);
                if(dmsb) vcn_br_ue(&b);
            }
        }
        if(d->sps.sps_temporal_mvp_enabled_flag) vcn_br_u(&b,1);
        sh->curr_poc=vcn_h265_compute_poc(&d->sps,d->prev_poc_tid0,sh->poc_lsb,nal_type);
    } else {
        sh->curr_poc=0;
    }
    sh->valid=!b.err;
    return b.err?-1:0;
}

static int vcn_h265_init_hw(struct vcn_state *st, struct vcn_h265_dec *d) {
    struct vcn_h265_sps *s=&d->sps;
    d->width=s->width; d->height=s->height; d->disp_w=s->disp_w; d->disp_h=s->disp_h;
    if(d->width==0 || d->height==0 || d->width>8192 || d->height>4352) return -1;
    d->surf_pitch=(d->width+255u)&~255u;
    d->uv_pitch=((d->width/2u)+127u)&~127u;
    d->luma_bytes=d->surf_pitch*d->height;
    d->surf_bytes=(d->surf_pitch+d->uv_pitch)*d->height;
    int main10=(s->bit_depth_luma_minus8!=0 || s->bit_depth_chroma_minus8!=0);
    if(main10) {
        d->dpb_pitch=(d->width+127u)&~127u;
        d->dpb_uv_pitch=((d->width/2u)+63u)&~63u;
        d->dpb_luma_bytes=d->dpb_pitch*2u*d->height;
        d->dpb_surf_bytes=d->dpb_luma_bytes + d->dpb_uv_pitch*2u*d->height;
    } else {
        d->dpb_pitch=d->surf_pitch;
        d->dpb_uv_pitch=d->uv_pitch;
        d->dpb_luma_bytes=d->luma_bytes;
        d->dpb_surf_bytes=d->surf_bytes;
    }
    d->out_p010=0;
    if(main10 && d->want_p010) {
        d->surf_pitch=d->dpb_pitch;
        d->uv_pitch=d->dpb_uv_pitch;
        d->luma_bytes=d->dpb_luma_bytes;
        d->surf_bytes=d->dpb_surf_bytes;
        d->out_p010=1;
    }
    unsigned max_refs=(s->width*s->height>=4096*2000)?8:17;
    uint32_t w16=(d->width+255u)/16u, h16=(d->height+255u)/16u;
    if(!main10) {
        d->ctx_size=w16*h16*16u*max_refs + 52u*1024u;
    } else {
        uint32_t log2_ctb=s->log2_min_cb_minus3+3u+s->log2_diff_max_min_cb;
        uint32_t cw=(d->width+15u)&~15u, ch=(d->height+15u)&~15u;
        uint32_t width_in_ctb=(cw + (1u<<log2_ctb)-1u)>>log2_ctb;
        uint32_t height_in_ctb=(ch + (1u<<log2_ctb)-1u)>>log2_ctb;
        uint32_t num16=((1u<<log2_ctb)>>4)*((1u<<log2_ctb)>>4);
        uint32_t ctx_row=(width_in_ctb*num16*16u+255u)&~255u;
        uint32_t max_mb_addr=(ch*8u+2047u)/2048u;
        uint32_t coeff10=(s->bit_depth_luma_minus8||s->bit_depth_chroma_minus8)?2u:1u;
        uint32_t cm_size=(uint32_t)max_refs*ctx_row*height_in_ctb;
        uint32_t db_left_pxl=coeff10*(max_mb_addr*2048u+1024u);
        uint32_t db_left_ctx=256u*(32u+16u*4u);
        d->ctx_size=cm_size+db_left_ctx+db_left_pxl;
    }
    d->num_slots=(uint32_t)s->max_dec_pic_buffering_minus1+1u;
    if(d->num_slots<1) d->num_slots=1;
    if(d->num_slots>17) d->num_slots=17;
    uint32_t off=0;
    d->msg_off=off; off+=0x4000u;
    d->sess_off=off; off=(off+0x20000u+4095u)&~4095u;
    d->ib_off=off; off+=0x1000u;
    d->fence_off=off; off+=0x1000u;
    d->bs_off=off;
    d->bs_bytes=d->width*d->height/2u;
    if(d->bs_bytes<0x10000u) d->bs_bytes=0x10000u;
    d->bs_bytes=(d->bs_bytes+4095u)&~4095u;
    off+=d->bs_bytes;
    d->ctx_off=off; off+=(d->ctx_size+4095u)&~4095u;
    uint32_t sa=(d->surf_bytes+4095u)&~4095u;
    uint32_t dsa=(d->dpb_surf_bytes+4095u)&~4095u;
    for(uint32_t i=0;i<d->num_slots;i++) { d->dpb_off[i]=off; off+=dsa; }
    off=(off+VCN_POOL_CHUNK-1u)&~(VCN_POOL_CHUNK-1u);
    d->target_off=off; off+=sa;
    printf("h265: pool alloc %ux%u surf=%x pitch=%u/%u slots=%u ctx=%x total=%x\n",
        (unsigned)d->width,(unsigned)d->height,(unsigned)d->surf_bytes,
        (unsigned)d->surf_pitch,(unsigned)d->uv_pitch,(unsigned)d->num_slots,
        (unsigned)d->ctx_size,(unsigned)off);
    if(vcn_pool_create(&d->pool,off)!=0) return -1;
    d->pool_ready=1;
    vcn_pool_zero(&d->pool,d->sess_off,0x20000u);
    vcn_pool_zero(&d->pool,d->ctx_off,d->ctx_size);
    vcn_pool_zero(&d->pool,d->msg_off,0x4000u);
    volatile uint8_t *msg=vcn_pool_ptr(&d->pool,d->msg_off);
    vcn_put32(msg,0,40); vcn_put32(msg,4,56);
    vcn_put32(msg,8,1); vcn_put32(msg,12,0);
    vcn_put32(msg,16,d->stream_handle); vcn_put32(msg,20,0);
    vcn_put32(msg,24,1); vcn_put32(msg,28,40);
    vcn_put32(msg,32,16); vcn_put32(msg,36,0);
    vcn_put32(msg,40,0x10); vcn_put32(msg,44,0);
    vcn_put32(msg,48,d->width); vcn_put32(msg,52,d->height);
    __sync_synchronize();
    uint64_t msg_gva=d->pool.gva+d->msg_off;
    uint64_t sess_gva=d->pool.gva+d->sess_off;
    if(vcn_pool_submit_core(st,&d->pool,d->ib_off,d->fence_off,0x100001u,
            msg_gva,sess_gva,0,0,0,0,0,0,0,++d->seq_no)!=0) return -1;
    d->hw_ready=1;
    return 0;
}
static void vcn_h265_put16(volatile uint8_t *p, uint32_t off, uint16_t v) {
    p[off]=(uint8_t)v; p[off+1]=(uint8_t)(v>>8);
}
static void vcn_h265_put32(volatile uint8_t *p, uint32_t off, uint32_t v) { vcn_put32(p,off,v); }

static int vcn_h265_decode_au(struct vcn_state *st, struct vcn_h265_dec *d, const uint8_t *au, uint32_t au_size, struct vcn_h265_slice *sh) {
    if(!d->hw_ready && vcn_h265_init_hw(st,d)!=0) return -1;
    struct vcn_h265_sps *s=&d->sps;
    /* update pocTid0 */
    if(sh->first_slice && sh->temporal_id==0 &&
       !(sh->nal_type<=8 && (sh->nal_type&1)==0) && !(sh->nal_type==6||sh->nal_type==8))
        d->prev_poc_tid0=sh->curr_poc;
    if(sh->is_irap) d->nrefs=0;
    /* drop refs not present in current RPS if non-IRAP */
    if(!sh->is_irap && sh->have_rps) {
        int keep[16]; for(int i=0;i<16;i++) keep[i]=0;
        for(int k=0;k<sh->rps.num_delta_pocs;k++) {
            int want_poc=sh->curr_poc+sh->rps.delta_poc[k];
            for(int i=0;i<d->nrefs;i++) if(d->refs[i].poc==want_poc) { keep[i]=1; break; }
        }
        int w=0;
        for(int i=0;i<d->nrefs;i++) if(keep[i]) d->refs[w++]=d->refs[i];
        d->nrefs=w;
    }
    uint8_t usedslots[17]; for(int i=0;i<17;i++) usedslots[i]=0;
    for(int i=0;i<d->nrefs;i++) usedslots[d->refs[i].slot&0x7fu]=1;
    int slot=0; while(slot<(int)d->num_slots && usedslots[slot]) slot++;
    if(slot>=(int)d->num_slots) { printf("h265: no free dpb slot\n"); return -1; }
    uint64_t dpb_gva=d->pool.gva+d->dpb_off[slot];
    uint32_t bsd=(au_size+127u)&~127u;
    if(bsd>d->bs_bytes) { printf("h265: au too big %u>%u\n",(unsigned)au_size,(unsigned)d->bs_bytes); return -1; }
    vcn_pool_zero(&d->pool,d->bs_off,bsd);
    vcn_pool_copy_in(&d->pool,d->bs_off,au,au_size);
    volatile uint8_t *msg=vcn_pool_ptr(&d->pool,d->msg_off);
    if(!msg) return -1;
    vcn_bzero(msg,0x4000u);
    /* header: total =40+16+16+188+168+296=724 */
    vcn_put32(msg,0,40); vcn_put32(msg,4,724);
    vcn_put32(msg,8,3); vcn_put32(msg,12,1);
    vcn_put32(msg,16,d->stream_handle); vcn_put32(msg,20,(uint32_t)d->frame_idx+1u);
    vcn_put32(msg,24,2); vcn_put32(msg,28,72);
    vcn_put32(msg,32,188); vcn_put32(msg,36,0);
    vcn_put32(msg,40,0x0d); vcn_put32(msg,44,428);
    vcn_put32(msg,48,296); vcn_put32(msg,52,0);
    vcn_put32(msg,56,0x10); vcn_put32(msg,60,260);
    vcn_put32(msg,64,168); vcn_put32(msg,68,0);
    uint32_t d0=72;
    vcn_put32(msg,d0+0,0x10);
    vcn_put32(msg,d0+4,1);
    vcn_put32(msg,d0+8,d->width);
    vcn_put32(msg,d0+12,d->height);
    vcn_put32(msg,d0+16,bsd);
    vcn_put32(msg,d0+20,0);
    vcn_put32(msg,d0+24,d->surf_bytes);
    vcn_put32(msg,d0+28,0);
    vcn_put32(msg,d0+32,0);
    vcn_put32(msg,d0+36,d->ctx_size);
    vcn_put32(msg,d0+40,0x20000u);
    vcn_put32(msg,d0+44,0); vcn_put32(msg,d0+48,0);
    uint32_t dbpitch=d->dpb_pitch;
    vcn_put32(msg,d0+72,dbpitch);
    vcn_put32(msg,d0+76,0); vcn_put32(msg,d0+80,0); vcn_put32(msg,d0+84,0);
    vcn_put32(msg,d0+88,3); vcn_put32(msg,d0+92,0); vcn_put32(msg,d0+96,0);
    vcn_put32(msg,d0+100,d->surf_pitch);
    vcn_put32(msg,d0+104,d->uv_pitch);
    vcn_put32(msg,d0+108,0); vcn_put32(msg,d0+112,0); vcn_put32(msg,d0+116,3);
    vcn_put32(msg,d0+124,0); vcn_put32(msg,d0+128,0); vcn_put32(msg,d0+132,0);
    vcn_put32(msg,d0+136,0); vcn_put32(msg,d0+140,0);
    vcn_put32(msg,d0+144,d->luma_bytes);
    vcn_put32(msg,d0+148,d->luma_bytes);
    vcn_put32(msg,d0+152,0); vcn_put32(msg,d0+156,0);
    vcn_put32(msg,d0+160,1);
    uint32_t y0=260;
    vcn_put32(msg,y0+0,0);
    vcn_put32(msg,y0+4,d->dpb_pitch);
    vcn_put32(msg,y0+8,d->height);
    vcn_put32(msg,y0+12,d->dpb_luma_bytes);
    vcn_put32(msg,y0+16,d->dpb_uv_pitch);
    vcn_put32(msg,y0+20,d->height/2u);
    vcn_put32(msg,y0+24,d->dpb_uv_pitch*2u*d->height);
    vcn_put32(msg,y0+28,(uint32_t)d->nrefs);
    vcn_put32(msg,y0+32,(uint32_t)dpb_gva);
    vcn_put32(msg,y0+36,(uint32_t)(dpb_gva>>32));
    for(int i=0;i<d->nrefs && i<15;i++) {
        uint64_t rgva=d->pool.gva+d->dpb_off[d->refs[i].slot&0x7fu];
        vcn_put32(msg,y0+40+i*4,(uint32_t)rgva);
        vcn_put32(msg,y0+104+i*4,(uint32_t)(rgva>>32));
    }
    /* HEVC codec at offset 428 */
    uint32_t h0=428;
    uint32_t spsflags=0;
    spsflags |= (uint32_t)s->scaling_list_enabled_flag<<0;
    spsflags |= (uint32_t)s->amp_enabled_flag<<1;
    spsflags |= (uint32_t)s->sao_enabled_flag<<2;
    spsflags |= (uint32_t)s->pcm_enabled_flag<<3;
    spsflags |= (uint32_t)s->pcm_loop_filter_disabled_flag<<4;
    spsflags |= (uint32_t)s->long_term_ref_pics_present_flag<<5;
    spsflags |= (uint32_t)s->sps_temporal_mvp_enabled_flag<<6;
    spsflags |= (uint32_t)s->strong_intra_smoothing_enabled_flag<<7;
    spsflags |= (uint32_t)s->separate_colour_plane_flag<<8;
    if(sh->st_rps_bits) spsflags |= 1u<<11;
    vcn_put32(msg,h0+0,spsflags);
    uint32_t ppsf=0;
    struct vcn_h265_pps *p=&d->pps;
    ppsf |= (uint32_t)p->dependent_slice_segments_enabled_flag<<0;
    ppsf |= (uint32_t)p->output_flag_present_flag<<1;
    ppsf |= (uint32_t)p->sign_data_hiding_enabled_flag<<2;
    ppsf |= (uint32_t)p->cabac_init_present_flag<<3;
    ppsf |= (uint32_t)p->constrained_intra_pred_flag<<4;
    ppsf |= (uint32_t)p->transform_skip_enabled_flag<<5;
    ppsf |= (uint32_t)p->cu_qp_delta_enabled_flag<<6;
    ppsf |= (uint32_t)p->slice_chroma_qp_offsets_present_flag<<7;
    ppsf |= (uint32_t)p->weighted_pred_flag<<8;
    ppsf |= (uint32_t)p->weighted_bipred_flag<<9;
    ppsf |= (uint32_t)p->transquant_bypass_enabled_flag<<10;
    ppsf |= (uint32_t)p->tiles_enabled_flag<<11;
    ppsf |= (uint32_t)p->entropy_coding_sync_enabled_flag<<12;
    ppsf |= (uint32_t)p->uniform_spacing_flag<<13;
    ppsf |= (uint32_t)p->loop_filter_across_tiles_enabled_flag<<14;
    ppsf |= (uint32_t)p->loop_filter_across_slices_enabled_flag<<15;
    ppsf |= (uint32_t)p->deblocking_override_enabled_flag<<16;
    ppsf |= (uint32_t)p->deblocking_disabled_flag<<17;
    ppsf |= (uint32_t)p->lists_modification_present_flag<<18;
    ppsf |= (uint32_t)p->slice_header_extension_present_flag<<19;
    vcn_put32(msg,h0+4,ppsf);
    msg[h0+8]=s->chroma_format_idc;
    msg[h0+9]=s->bit_depth_luma_minus8;
    msg[h0+10]=s->bit_depth_chroma_minus8;
    msg[h0+11]=s->log2_max_poc_lsb_minus4;
    msg[h0+12]=s->max_dec_pic_buffering_minus1;
    msg[h0+13]=s->log2_min_cb_minus3;
    msg[h0+14]=s->log2_diff_max_min_cb;
    msg[h0+15]=s->log2_min_tb_minus2;
    msg[h0+16]=s->log2_diff_max_min_tb;
    msg[h0+17]=s->max_transform_hierarchy_depth_inter;
    msg[h0+18]=s->max_transform_hierarchy_depth_intra;
    msg[h0+19]=s->pcm_sample_bit_depth_luma_minus1;
    msg[h0+20]=s->pcm_sample_bit_depth_chroma_minus1;
    msg[h0+21]=s->log2_min_pcm_cb_minus3;
    msg[h0+22]=s->log2_diff_max_min_pcm_cb;
    msg[h0+23]=p->num_extra_slice_header_bits;
    msg[h0+24]=s->num_st_rps;
    msg[h0+25]=s->num_long_term_ref_pics_sps;
    msg[h0+26]=p->num_ref_idx_l0_default_active_minus1;
    msg[h0+27]=p->num_ref_idx_l1_default_active_minus1;
    msg[h0+28]=(uint8_t)p->cb_qp_offset;
    msg[h0+29]=(uint8_t)p->cr_qp_offset;
    msg[h0+30]=(uint8_t)p->beta_offset_div2;
    msg[h0+31]=(uint8_t)p->tc_offset_div2;
    msg[h0+32]=p->diff_cu_qp_delta_depth;
    msg[h0+33]=p->num_tile_columns_minus1;
    msg[h0+34]=p->num_tile_rows_minus1;
    msg[h0+35]=p->log2_parallel_merge_level_minus2;
    for(int i=0;i<19;i++) vcn_h265_put16(msg,h0+36+i*2,p->column_width_minus1[i]);
    for(int i=0;i<21;i++) vcn_h265_put16(msg,h0+74+i*2,p->row_height_minus1[i]);
    msg[h0+116]=(uint8_t)p->init_qp_minus26;
    msg[h0+117]=(uint8_t)sh->rps.rps_idx_num_delta_pocs;
    msg[h0+118]=(uint8_t)slot;
    vcn_put32(msg,h0+120,(uint32_t)sh->curr_poc);
    uint8_t ref_order[16]; for(int i=0;i<16;i++) msg[h0+124+i]=0x7f;
    for(int i=0;i<8;i++) { msg[h0+204+i]=0xff; msg[h0+212+i]=0xff; msg[h0+220+i]=0xff; }
    for(int i=0;i<d->nrefs && i<15;i++) {
        msg[h0+124+i]=(uint8_t)d->refs[i].slot;
        vcn_put32(msg,h0+140+i*4,(uint32_t)d->refs[i].poc);
        ref_order[i]=(uint8_t)i;
    }
    /* fill current used RPS sets if app provided RPS */
    if(sh->have_rps) {
        /* gather indices for before/after used */
        int nb=0,na=0;
        for(int k=0;k<sh->rps.num_delta_pocs;k++) {
            if(!sh->rps.used[k]) continue;
            int want=sh->curr_poc+sh->rps.delta_poc[k];
            int idx=-1;
            for(int i=0;i<d->nrefs;i++) if(d->refs[i].poc==want) { idx=i; break; }
            if(idx<0) continue;
            if(want < sh->curr_poc) {
                if(nb<8) msg[h0+204+nb++]=(uint8_t)idx;
            } else if(want > sh->curr_poc) {
                if(na<8) msg[h0+212+na++]=(uint8_t)idx;
            }
        }
        /* sort before descending POC, after ascending POC */
        for(int i=1;i<nb;i++) { uint8_t a=msg[h0+204+i]; int pa=d->refs[a].poc; int j=i-1; while(j>=0 && d->refs[msg[h0+204+j]].poc < pa) { msg[h0+204+j+1]=msg[h0+204+j]; j--; } msg[h0+204+j+1]=(uint8_t)a; }
        for(int i=1;i<na;i++) { uint8_t a=msg[h0+212+i]; int pa=d->refs[a].poc; int j=i-1; while(j>=0 && d->refs[msg[h0+212+j]].poc > pa) { msg[h0+212+j+1]=msg[h0+212+j]; j--; } msg[h0+212+j+1]=(uint8_t)a; }
    }
    msg[h0+236]=0; msg[h0+237]=sh->is_ref?0:1;
    if(s->bit_depth_luma_minus8 || s->bit_depth_chroma_minus8) {
        if(d->out_p010) {
            msg[h0+238]=1; msg[h0+239]=1; /* p010_mode, msb_mode */
        } else {
            msg[h0+238]=0; msg[h0+239]=0;
            msg[h0+240]=5; msg[h0+241]=5;
            msg[h0+242]=4; msg[h0+243]=4;
        }
    }
    vcn_put32(msg,h0+276,sh->st_rps_bits);
    vcn_put32(msg,0x2000,44); vcn_put32(msg,0x2004,44); vcn_put32(msg,0x2008,0);
    __sync_synchronize();
    struct timespec t0,t1; clock_gettime(CLOCK_MONOTONIC,&t0);
    uint64_t msg_gva=d->pool.gva+d->msg_off;
    uint64_t sess_gva=d->pool.gva+d->sess_off;
    uint64_t ctx_gva=d->pool.gva+d->ctx_off;
    uint64_t target_gva=d->pool.gva+d->target_off;
    uint64_t bs_gva=d->pool.gva+d->bs_off;
    uint64_t fb_gva=msg_gva+0x2000u;
    uint64_t it_gva=msg_gva+0x2800u;
    if(vcn_pool_submit_core(st,&d->pool,d->ib_off,d->fence_off,0x100a1du,
            msg_gva,sess_gva,target_gva,bs_gva,ctx_gva,fb_gva,it_gva,0,0,++d->seq_no)!=0)
        return -1;
    clock_gettime(CLOCK_MONOTONIC,&t1);
    d->total_dec_us += (uint64_t)((t1.tv_sec-t0.tv_sec)*1000000+(t1.tv_nsec-t0.tv_nsec)/1000);
    /* update DPB refs */
    if(sh->is_irap) {
        d->nrefs=0;
        if(sh->is_ref) { d->refs[0].slot=(uint8_t)slot; d->refs[0].poc=sh->curr_poc; d->refs[0].long_term=0; d->nrefs=1; }
    } else if(sh->is_ref) {
        if(d->nrefs<16) { d->refs[d->nrefs].slot=(uint8_t)slot; d->refs[d->nrefs].poc=sh->curr_poc; d->refs[d->nrefs].long_term=0; d->nrefs++; }
        int maxrefs=(int)s->max_dec_pic_buffering_minus1;
        if(maxrefs<0) maxrefs=0;
        while(d->nrefs>maxrefs) {
            int best=0;
            for(int i=1;i<d->nrefs;i++) if(d->refs[i].poc<d->refs[best].poc) best=i;
            for(int i=best;i<d->nrefs-1;i++) d->refs[i]=d->refs[i+1];
            d->nrefs--;
        }
    }
    d->frame_idx++;
    return 0;
}

int32_t bsp_amdgpu_vcn_h265_dec_open_ex(uint32_t inst, uint32_t flags) {
    if(inst>=2u || !_vcn[inst].inited) return -1;
    if(_h265_dec[inst].hw_ready) bsp_amdgpu_vcn_h265_dec_close(inst);
    vcn_bzero((volatile uint8_t*)&_h265_dec[inst],sizeof(_h265_dec[inst]));
    _h265_dec[inst].stream_handle=1;
    _h265_dec[inst].want_p010=(flags & BSP_VCN_H265_DEC_FLAG_P010)?1:0;
    return 0;
}
int32_t bsp_amdgpu_vcn_h265_dec_open(uint32_t inst) {
    return bsp_amdgpu_vcn_h265_dec_open_ex(inst,0);
}
int32_t bsp_amdgpu_vcn_h265_dec_packet(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t *nv12, uint32_t cap, uint32_t *out_w, uint32_t *out_h) {
    if(inst>=2u || !_vcn[inst].inited || !data || size<4) return -1;
    struct vcn_state *st=&_vcn[inst];
    struct vcn_h265_dec *d=&_h265_dec[inst];
    struct vcn_h265_slice first_sh; int have_sh=0;
    uint32_t pos=0;
    while(pos+3<size) {
        int sc=0;
        if(data[pos]==0&&data[pos+1]==0&&data[pos+2]==1) sc=3;
        else if(pos+4<=size&&data[pos]==0&&data[pos+1]==0&&data[pos+2]==0&&data[pos+3]==1) sc=4;
        if(!sc) { pos++; continue; }
        uint32_t hdr=pos+(uint32_t)sc;
        if(hdr+1>=size) break;
        int typ=(data[hdr]>>1)&0x3f;
        int tid=((data[hdr+1]&7))-1;
        uint32_t body=hdr+2;
        uint32_t next=body;
        while(next+2<size) {
            if(data[next]==0&&data[next+1]==0&&(data[next+2]==1||(next+3<size&&data[next+2]==0&&data[next+3]==1))) break;
            next++;
        }
        if(next+2>=size) next=size;
        uint32_t blen=next>body?next-body:0;
        if(typ==33 || typ==34) {
            uint8_t rb[1024];
            int rbl=vcn_nal_unescape(data+body,blen,rb,sizeof(rb));
            if(typ==33) vcn_h265_parse_sps(d,rb,rbl);
            else { uint32_t pid; vcn_h265_parse_pps(d,rb,rbl,&pid); }
        } else if(typ<32) {
            uint8_t rb[1024];
            int rbl=vcn_nal_unescape(data+body,blen,rb,sizeof(rb));
            struct vcn_h265_slice sh;
            if(vcn_h265_parse_slice(d,rb,rbl,typ,tid,&sh)==0 && sh.first_slice && !have_sh) {
                first_sh=sh; have_sh=1;
            }
        }
        pos=next;
    }
    if(!have_sh) return 0;
    if(vcn_h265_decode_au(st,d,data,size,&first_sh)!=0) return -1;
    uint32_t ow=d->disp_w, oh=d->disp_h;
    if(out_w) *out_w=ow; if(out_h) *out_h=oh;
    if(nv12) {
        uint32_t need=ow*oh + ow*(oh/2u);
        if(cap<need) return -2;
        uint32_t subw=(d->sps.chroma_format_idc==1||d->sps.chroma_format_idc==2)?2u:1u;
        uint32_t subh=(d->sps.chroma_format_idc==1)?2u:1u;
        uint32_t yx=d->sps.crop_left*subw;
        uint32_t yy=d->sps.crop_top*subh;
        for(uint32_t r=0;r<oh;r++)
            vcn_pool_copy_out(&d->pool,d->target_off+(yy+r)*d->surf_pitch+yx,
                nv12+r*ow,ow);
        uint32_t uvb=d->target_off+d->luma_bytes;
        uint32_t uvx=d->sps.crop_left*subw; /* bytes in interleaved UV */
        uint32_t uvy=d->sps.crop_top*subh/2u;
        uint8_t *dst=nv12+ow*oh;
        for(uint32_t r=0;r<oh/2u;r++)
            vcn_pool_copy_out(&d->pool,uvb+(uvy+r)*(d->uv_pitch*2u)+uvx,dst+r*ow,ow);
    }
    return 1;
}
int32_t bsp_amdgpu_vcn_h265_dec_packet_direct(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t **y, uint32_t *y_stride, uint8_t **uv, uint32_t *uv_stride,
        uint32_t *out_w, uint32_t *out_h) {
    int r=bsp_amdgpu_vcn_h265_dec_packet(inst,data,size,NULL,0,out_w,out_h);
    if(r!=1) return r;
    if(inst>=2u) return -1;
    struct vcn_h265_dec *d=&_h265_dec[inst];
    if(d->surf_bytes>VCN_POOL_CHUNK) return -4;
    uint32_t subw=(d->sps.chroma_format_idc==1||d->sps.chroma_format_idc==2)?2u:1u;
    uint32_t subh=(d->sps.chroma_format_idc==1)?2u:1u;
    uint32_t yrow=d->sps.crop_top*subh;
    uint32_t ycol=d->sps.crop_left*subw;
    uint8_t *base=(uint8_t*)(uintptr_t)vcn_pool_ptr(&d->pool,d->target_off);
    if(y) *y=base + yrow*d->surf_pitch + ycol;
    if(y_stride) *y_stride=d->surf_pitch;
    if(uv) *uv=base + d->luma_bytes + (yrow/2u)*(d->uv_pitch*2u) + d->sps.crop_left*subw;
    if(uv_stride) *uv_stride=d->uv_pitch*2u;
    return 1;
}

int32_t bsp_amdgpu_vcn_h265_dec_packet_p010(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t *p010, uint32_t cap, uint32_t *out_w, uint32_t *out_h) {
    if(inst>=2u) return -1;
    struct vcn_h265_dec *d=&_h265_dec[inst];
    int r=bsp_amdgpu_vcn_h265_dec_packet(inst,data,size,NULL,0,out_w,out_h);
    if(r!=1) return r;
    if(!d->out_p010) return -4;
    uint32_t ow=out_w?*out_w:d->disp_w, oh=out_h?*out_h:d->disp_h;
    uint32_t need=3u*ow*oh;
    if(p010) {
        if(cap<need) return -2;
        uint32_t subw=(d->sps.chroma_format_idc==1||d->sps.chroma_format_idc==2)?2u:1u;
        uint32_t subh=(d->sps.chroma_format_idc==1)?2u:1u;
        uint32_t yrow=d->sps.crop_top*subh, ycol=d->sps.crop_left*subw;
        uint8_t *out=p010;
        uint32_t yb=d->surf_pitch*2u;
        for(uint32_t r=0;r<oh;r++)
            vcn_pool_copy_out(&d->pool,d->target_off+(yrow+r)*yb+ycol*2u,out+r*ow*2u,ow*2u);
        uint8_t *uvout=p010+ow*2u*oh;
        uint32_t uvb=d->target_off+d->luma_bytes;
        uint32_t uvrow=yrow/2u;
        uint32_t uvbrow=d->uv_pitch*4u;
        uint32_t uvcol=d->sps.crop_left*subw*2u;
        for(uint32_t r=0;r<oh/2u;r++)
            vcn_pool_copy_out(&d->pool,uvb+(uvrow+r)*uvbrow+uvcol,uvout+r*ow*2u,ow*2u);
    }
    return 1;
}
int32_t bsp_amdgpu_vcn_h265_dec_packet_direct_p010(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t **y, uint32_t *y_stride, uint8_t **uv, uint32_t *uv_stride,
        uint32_t *out_w, uint32_t *out_h) {
    int r=bsp_amdgpu_vcn_h265_dec_packet_p010(inst,data,size,NULL,0,out_w,out_h);
    if(r!=1) return r;
    struct vcn_h265_dec *d=&_h265_dec[inst];
    if(!d->out_p010) return -4;
    if(d->surf_bytes>VCN_POOL_CHUNK) return -4;
    uint32_t subw=(d->sps.chroma_format_idc==1||d->sps.chroma_format_idc==2)?2u:1u;
    uint32_t subh=(d->sps.chroma_format_idc==1)?2u:1u;
    uint32_t yrow=d->sps.crop_top*subh, ycol=d->sps.crop_left*subw;
    uint8_t *base=(uint8_t*)(uintptr_t)vcn_pool_ptr(&d->pool,d->target_off);
    if(y) *y=base + yrow*d->surf_pitch*2u + ycol*2u;
    if(y_stride) *y_stride=d->surf_pitch*2u;
    if(uv) *uv=base + d->luma_bytes + (yrow/2u)*(d->uv_pitch*4u) + d->sps.crop_left*subw*2u;
    if(uv_stride) *uv_stride=d->uv_pitch*4u;
    return 1;
}

int32_t bsp_amdgpu_vcn_h265_dec_close(uint32_t inst) {
    if(inst>=2u || !_vcn[inst].inited) return -1;
    struct vcn_h265_dec *d=&_h265_dec[inst];
    if(d->hw_ready) {
        volatile uint8_t *msg=vcn_pool_ptr(&d->pool,d->msg_off);
        vcn_bzero(msg,VCN_DEC_MSG_BYTES);
        vcn_put32(msg,0,40); vcn_put32(msg,4,24);
        vcn_put32(msg,8,0); vcn_put32(msg,12,2);
        vcn_put32(msg,16,d->stream_handle); vcn_put32(msg,20,0);
        __sync_synchronize();
        uint64_t msg_gva=d->pool.gva+d->msg_off;
        uint64_t sess_gva=d->pool.gva+d->sess_off;
        (void)vcn_pool_submit_core(&_vcn[inst],&d->pool,d->ib_off,d->fence_off,0x100001u,
            msg_gva,sess_gva,0,0,0,0,0,0,0,++d->seq_no);
        /* stop dpg and power down */
        struct vcn_state *st=&_vcn[inst];
        volatile uint8_t *fws=st->vcpu + st->fw_shared_off;
        put32(fws,17,get32(fws,17)|2u);
        for(int i=0;i<1000;i++){ if((vcn_rreg(st,0x2u)&3u)==1u) break; usleep(100); }
        for(int i=0;i<1000;i++){ if(vcn_rreg(st,0xacu)==vcn_rreg(st,0xadu)) break; usleep(100); }
        uint32_t pwr=vcn_rreg(st,0x2u);
        vcn_wreg(st,0x2u,pwr&~4u);
        (void)vcn_rreg(st,0x143u);
        vcn_smu_power_down_inst(st->inst);
        usleep(2000);
        vcn_pool_destroy(&d->pool);
        uint64_t total=d->total_dec_us; uint32_t frames=(uint32_t)d->frame_idx;
        vcn_bzero((volatile uint8_t*)d,sizeof(*d));
        if(frames) printf("h265: dec frames=%u total_us=%llu avg_us=%llu\n",(unsigned)frames,
            (unsigned long long)total,(unsigned long long)(total/frames));
    } else {
        vcn_bzero((volatile uint8_t*)d,sizeof(*d));
    }
    return 0;
}

/* ---------------- minimal VP9 hardware decoder ---------------- */
typedef struct { unsigned short classes_mask[2]; unsigned short bits_mask[2]; unsigned char joints_mask; unsigned char sign_mask[2]; unsigned char class0_mask[2]; unsigned char class0_fp_mask[2]; unsigned char fp_mask[2]; unsigned char class0_hp_mask[2]; unsigned char hp_mask[2]; unsigned char reserve[11]; } vcn_vp9_nmv_ctx_mask_t;
typedef struct { unsigned char sign; unsigned char classes[10]; unsigned char class0[1]; unsigned char bits[10]; unsigned char class0_fp[2][3]; unsigned char fp[3]; unsigned char class0_hp; unsigned char hp; } vcn_vp9_nmv_component_t;
typedef struct { vcn_vp9_nmv_ctx_mask_t nmvc_mask; unsigned char coef_probs[4][2][2][6][6][3]; unsigned char y_mode_prob[4][9]; unsigned char uv_mode_prob[10][9]; unsigned char single_ref_prob[5][2]; unsigned char switchable_interp_prob[4][2]; unsigned char partition_prob[16][3]; unsigned char inter_mode_probs[7][3]; unsigned char mbskip_probs[3]; unsigned char intra_inter_prob[4]; unsigned char comp_inter_prob[5]; unsigned char comp_ref_prob[5]; unsigned char tx_probs_32x32[2][3]; unsigned char tx_probs_16x16[2][2]; unsigned char tx_probs_8x8[2][1]; unsigned char mv_joints[3]; vcn_vp9_nmv_component_t mv_comps[2]; } vcn_vp9_probs_t;
typedef struct { uint32_t feature_data[8]; uint8_t tree_probs[7]; uint8_t pred_probs[3]; uint8_t abs_delta; uint8_t feature_mask[8]; } vcn_vp9_seg_t;
typedef struct {
    uint32_t frame_header_flags;
    uint8_t frame_context_idx, reset_frame_context, curr_pic_idx, interp_filter;
    uint8_t filter_level, sharpness_level;
    uint8_t lf_adj_level[8][4][2];
    uint8_t base_qindex;
    int8_t y_dc_delta_q, uv_ac_delta_q, uv_dc_delta_q;
    uint8_t log2_tile_cols, log2_tile_rows, tx_mode, reference_mode, chroma_format;
    uint8_t ref_frame_map[8];
    uint8_t frame_refs[3], ref_frame_sign_bias[3], frame_to_show;
    uint8_t bit_depth_luma_minus8, bit_depth_chroma_minus8;
    uint8_t p010_mode, msb_mode, luma_10to8, chroma_10to8;
    uint32_t vp9_frame_size, compressed_header_size, uncompressed_header_size;
    uint8_t reserved[2];
} vcn_vp9_msg_t;
struct vcn_vp9_ref { int valid; uint8_t slot; uint32_t width,height; };
struct vcn_vp9_hdr {
    int valid, show_existing, show_existing_idx;
    int profile, keyframe, show_frame, errorres, intraonly, invisible;
    uint32_t width,height, render_w,render_h;
    uint32_t refresh_mask;
    int refidx[3], signbias[3];
    int highprec, filtermode, refreshctx, parallelmode, frame_ctx_idx, resetctx;
    int ref_deltas[4], mode_deltas[2];
    int lf_delta_enabled, lf_delta_updated;
    int filter_level, sharpness;
    int yac_qi, ydc_qdelta, uvdc_qdelta, uvac_qdelta, lossless;
    int seg_enabled, seg_update_map, seg_temporal, seg_update_data, seg_abs;
    struct { int q_en, q_val, lf_en, lf_val, ref_en, ref_val, skip_en; } feat[8];
    int seg_prob[7], seg_pred[3];
    uint32_t uncompressed_size, compressed_size;
    int log2_tile_cols, log2_tile_rows;
    int bit_depth;
    uint8_t lflvl[8][4][2];
};
struct vcn_vp9_dec {
    int hw_ready, ten_bit;
    uint32_t stream_handle, seq_no, frame_idx;
    uint32_t width,height,db_height,surf_pitch,uv_pitch,surf_bytes,luma_bytes,uv_bytes;
    uint32_t ctx_size, msg_off, sess_off, ctx_off, bs_off, bs_bytes, target_off, ib_off, fence_off, probs_off;
    uint32_t dpb_off[9];
    int refs[8]; int prev_invisible; uint32_t prev_w,prev_h; int last_slot; uint32_t last_out_off;
    uint64_t total_dec_us;
    struct vcn_pool pool; int pool_ready;
    struct vcn_vp9_hdr hdr;
};
static struct vcn_vp9_dec _vp9_dec[2];
static void vp9_fill_probs_table(uint8_t *ptr) {
    vcn_bzero((volatile uint8_t*)ptr,2560);
    vcn_vp9_probs_t *p=(vcn_vp9_probs_t*)ptr;
    memcpy(&p->coef_probs[0],default_coef_probs_4x4,sizeof(default_coef_probs_4x4));
    memcpy(&p->coef_probs[1],default_coef_probs_8x8,sizeof(default_coef_probs_8x8));
    memcpy(&p->coef_probs[2],default_coef_probs_16x16,sizeof(default_coef_probs_16x16));
    memcpy(&p->coef_probs[3],default_coef_probs_32x32,sizeof(default_coef_probs_32x32));
    memcpy(p->y_mode_prob,default_if_y_probs,sizeof(default_if_y_probs));
    memcpy(p->uv_mode_prob,default_if_uv_probs,sizeof(default_if_uv_probs));
    memcpy(p->single_ref_prob,default_single_ref_p,sizeof(default_single_ref_p));
    memcpy(p->switchable_interp_prob,default_switchable_interp_prob,sizeof(default_switchable_interp_prob));
    memcpy(p->partition_prob,default_partition_probs,sizeof(default_partition_probs));
    memcpy(p->inter_mode_probs,default_inter_mode_probs,sizeof(default_inter_mode_probs));
    memcpy(p->mbskip_probs,default_skip_probs,sizeof(default_skip_probs));
    memcpy(p->intra_inter_prob,default_intra_inter_p,sizeof(default_intra_inter_p));
    memcpy(p->comp_inter_prob,default_comp_inter_p,sizeof(default_comp_inter_p));
    memcpy(p->comp_ref_prob,default_comp_ref_p,sizeof(default_comp_ref_p));
    memcpy(p->tx_probs_32x32,default_tx_probs_32x32,sizeof(default_tx_probs_32x32));
    memcpy(p->tx_probs_16x16,default_tx_probs_16x16,sizeof(default_tx_probs_16x16));
    memcpy(p->tx_probs_8x8,default_tx_probs_8x8,sizeof(default_tx_probs_8x8));
    memcpy(p->mv_joints,default_nmv_joints,sizeof(default_nmv_joints));
    memcpy(&p->mv_comps[0],default_nmv_components,sizeof(default_nmv_components));
}
static int vp9_clip(int v,int bits){ int max=(1<<bits)-1; if(v<0)return 0; if(v>max)return max; return v; }
static int vp9_sbits_inv(struct vcn_br *b,int n){ int v=(int)vcn_br_u(b,n); int s=(int)vcn_br_u(b,1); return s?-v:v; }
static int vp9_decode012(struct vcn_br *b){ int x=(int)vcn_br_u(b,1); if(!x)return 0; return 1+(int)vcn_br_u(b,1); }
static int vp9_parse_header(const uint8_t *data,uint32_t size,struct vcn_vp9_hdr *h,struct vcn_vp9_dec *d) {
    vcn_bzero((volatile uint8_t*)h,sizeof(*h));
    struct vcn_br b={data,size*8,0,0};
    if(vcn_br_u(&b,2)!=2) return -1;
    int profile=(int)vcn_br_u(&b,1) | ((int)vcn_br_u(&b,1)<<1);
    if(profile==3) profile += (int)vcn_br_u(&b,1);
    if(profile!=0 && profile!=2) return -1;
    h->profile=profile;
    h->bit_depth=(profile==0)?8:10;
    if(vcn_br_u(&b,1)) { /* show_existing_frame */
        h->show_existing=1;
        h->show_existing_idx=(int)vcn_br_u(&b,3);
        h->valid=!b.err; return h->valid?0:-1;
    }
    h->keyframe = !vcn_br_u(&b,1);
    h->show_frame = vcn_br_u(&b,1);
    h->invisible = !h->show_frame;
    h->errorres = (int)vcn_br_u(&b,1);
    int last_invisible = d?d->prev_invisible:0;
    int use_prev = !h->errorres && !last_invisible;
    uint32_t w=0,hh=0;
    if(h->keyframe) {
        if(vcn_br_u(&b,24)!=0x498342u) return -1;
        if(profile>=1) {
            if(profile==2) h->bit_depth=(vcn_br_u(&b,1)?12:10);
            int cs=(int)vcn_br_u(&b,3);
            if(cs!=7) vcn_br_u(&b,1);
            if(profile&1) { vcn_br_u(&b,1); vcn_br_u(&b,1); vcn_br_u(&b,1); }
        } else {
            vcn_br_u(&b,3); vcn_br_u(&b,1); h->bit_depth=8;
        }
        h->refresh_mask=0xff;
        w=vcn_br_u(&b,16)+1u; hh=vcn_br_u(&b,16)+1u;
        if(vcn_br_u(&b,1)) { vcn_br_u(&b,16); vcn_br_u(&b,16); }
    } else {
        h->intraonly = h->show_frame ? 0 : (int)vcn_br_u(&b,1);
        h->resetctx = h->errorres ? 0 : (int)vcn_br_u(&b,2);
        if(h->intraonly) {
            if(vcn_br_u(&b,24)!=0x498342u) return -1;
            if(profile>=1) {
                if(profile==2) h->bit_depth=(vcn_br_u(&b,1)?12:10);
                int cs=(int)vcn_br_u(&b,3);
                if(cs!=7) vcn_br_u(&b,1);
                if(profile&1) { vcn_br_u(&b,1); vcn_br_u(&b,1); vcn_br_u(&b,1); }
            } else h->bit_depth=8;
            h->refresh_mask=vcn_br_u(&b,8);
            w=vcn_br_u(&b,16)+1u; hh=vcn_br_u(&b,16)+1u;
            if(vcn_br_u(&b,1)) { vcn_br_u(&b,16); vcn_br_u(&b,16); }
        } else {
            h->refresh_mask=vcn_br_u(&b,8);
            for(int i=0;i<3;i++) { h->refidx[i]=(int)vcn_br_u(&b,3); h->signbias[i]=(int)vcn_br_u(&b,1) && !h->errorres; }
            int size_in_refs=0;
            for(int i=0;i<3;i++) { if(vcn_br_u(&b,1)) { size_in_refs=i+1; break; } }
            if(!size_in_refs) { w=vcn_br_u(&b,16)+1u; hh=vcn_br_u(&b,16)+1u; }
            else {
                int ridx=h->refidx[size_in_refs-1];
                if(d && ridx>=0 && ridx<8 && d->refs[ridx]>=0) {
                    w=d->width; hh=d->height;
                } else { w=d?d->width:256; hh=d?d->height:256; }
            }
            if(vcn_br_u(&b,1)) { vcn_br_u(&b,16); vcn_br_u(&b,16); }
            h->highprec=(int)vcn_br_u(&b,1);
            if(vcn_br_u(&b,1)) h->filtermode=4; else h->filtermode=(int)vcn_br_u(&b,2);
        }
    }
    h->refreshctx = h->errorres ? 0 : (int)vcn_br_u(&b,1);
    h->parallelmode = h->errorres ? 1 : (int)vcn_br_u(&b,1);
    h->frame_ctx_idx = (int)vcn_br_u(&b,2);
    if(h->keyframe || h->intraonly) h->frame_ctx_idx=0;
    if(h->keyframe || h->errorres || h->intraonly) {
        h->ref_deltas[0]=1; h->ref_deltas[1]=0; h->ref_deltas[2]=-1; h->ref_deltas[3]=-1;
        h->mode_deltas[0]=0; h->mode_deltas[1]=0;
        for(int i=0;i<8;i++){h->feat[i].q_en=h->feat[i].lf_en=h->feat[i].ref_en=h->feat[i].skip_en=0;}
    } else {
        /* inherited from previous header state handled in decoder context later; defaults if first */
        h->ref_deltas[0]=1; h->ref_deltas[1]=0; h->ref_deltas[2]=-1; h->ref_deltas[3]=-1;
    }
    h->filter_level=(int)vcn_br_u(&b,6);
    h->sharpness=(int)vcn_br_u(&b,3);
    h->lf_delta_enabled=(int)vcn_br_u(&b,1);
    if(h->lf_delta_enabled) {
        h->lf_delta_updated=(int)vcn_br_u(&b,1);
        if(h->lf_delta_updated) {
            for(int i=0;i<4;i++) if(vcn_br_u(&b,1)) h->ref_deltas[i]=vp9_sbits_inv(&b,6);
            for(int i=0;i<2;i++) if(vcn_br_u(&b,1)) h->mode_deltas[i]=vp9_sbits_inv(&b,6);
        }
    }
    h->yac_qi=(int)vcn_br_u(&b,8);
    h->ydc_qdelta=vcn_br_u(&b,1)?vp9_sbits_inv(&b,4):0;
    h->uvdc_qdelta=vcn_br_u(&b,1)?vp9_sbits_inv(&b,4):0;
    h->uvac_qdelta=vcn_br_u(&b,1)?vp9_sbits_inv(&b,4):0;
    h->lossless=(h->yac_qi==0 && h->ydc_qdelta==0 && h->uvdc_qdelta==0 && h->uvac_qdelta==0);
    h->seg_enabled=(int)vcn_br_u(&b,1);
    if(h->seg_enabled) {
        h->seg_update_map=(int)vcn_br_u(&b,1);
        if(h->seg_update_map) {
            for(int i=0;i<7;i++) h->seg_prob[i]=vcn_br_u(&b,1)?(int)vcn_br_u(&b,8):255;
            h->seg_temporal=(int)vcn_br_u(&b,1);
            if(h->seg_temporal) for(int i=0;i<3;i++) h->seg_pred[i]=vcn_br_u(&b,1)?(int)vcn_br_u(&b,8):255;
        }
        h->seg_update_data=(int)vcn_br_u(&b,1);
        if(h->seg_update_data) {
            h->seg_abs=(int)vcn_br_u(&b,1);
            for(int i=0;i<8;i++) {
                h->feat[i].q_en=(int)vcn_br_u(&b,1); if(h->feat[i].q_en) h->feat[i].q_val=vp9_sbits_inv(&b,8);
                h->feat[i].lf_en=(int)vcn_br_u(&b,1); if(h->feat[i].lf_en) h->feat[i].lf_val=vp9_sbits_inv(&b,6);
                h->feat[i].ref_en=(int)vcn_br_u(&b,1); if(h->feat[i].ref_en) h->feat[i].ref_val=(int)vcn_br_u(&b,2);
                h->feat[i].skip_en=(int)vcn_br_u(&b,1);
            }
        }
    } else { h->seg_update_map=h->seg_temporal=h->seg_update_data=0; }
    /* compute per-segment lflvl */
    for(int i=0;i<8;i++) {
        int lflvl;
        if(h->seg_enabled && h->feat[i].lf_en) lflvl=h->seg_abs?vp9_clip(h->feat[i].lf_val,6):vp9_clip(h->filter_level+h->feat[i].lf_val,6);
        else lflvl=h->filter_level;
        int sh=h->filter_level>=32;
        if(h->lf_delta_enabled) {
            h->lflvl[i][0][0]=h->lflvl[i][0][1]=(uint8_t)vp9_clip(lflvl+h->ref_deltas[0]*(1<<sh),6);
            for(int j=1;j<4;j++) {
                h->lflvl[i][j][0]=(uint8_t)vp9_clip(lflvl+(h->ref_deltas[j]+h->mode_deltas[0])*(1<<sh),6);
                h->lflvl[i][j][1]=(uint8_t)vp9_clip(lflvl+(h->ref_deltas[j]+h->mode_deltas[1])*(1<<sh),6);
            }
        } else {
            for(int j=0;j<4;j++){h->lflvl[i][j][0]=h->lflvl[i][j][1]=(uint8_t)lflvl;}
        }
    }
    /* tiling */
    uint32_t sb_cols=(w+63u)>>6;
    int log2cols=0;
    while(sb_cols > (64u<<log2cols)) log2cols++;
    int max=0; while((sb_cols>>max)>=4) max++; max=max>0?max-1:0; if(max<0)max=0;
    while(max>log2cols) { if(vcn_br_u(&b,1)) log2cols++; else break; }
    int log2rows=vp9_decode012(&b);
    h->log2_tile_cols=log2cols; h->log2_tile_rows=log2rows;
    h->compressed_size=vcn_br_u(&b,16);
    h->uncompressed_size=(b.pos+7u)/8u;
    h->width=w; h->height=hh;
    h->show_existing=0;
    h->valid=!b.err;
    (void)use_prev;
    return h->valid?0:-1;
}
static int vp9_init_hw(struct vcn_state *st, struct vcn_vp9_dec *d) {
    if(d->width==0 || d->height==0 || d->width>8192 || d->height>4352) return -1;
    d->db_height=(d->height+63u)&~63u;
    if(d->ten_bit) {
        d->surf_pitch=(d->width+127u)&~127u;
        d->uv_pitch=((d->width/2u)+63u)&~63u;
        d->luma_bytes=d->surf_pitch*2u*d->db_height;
        d->uv_bytes=d->uv_pitch*4u*(d->db_height/2u);
        d->ctx_size=2304u*5u + 32u*2u*128u*68u + 9u*64u*2u*128u*68u +
                    8u*2u*2u*8192u + 8u*2u*4096u;
    } else {
        d->surf_pitch=(d->width+255u)&~255u;
        d->uv_pitch=((d->width/2u)+127u)&~127u;
        d->luma_bytes=d->surf_pitch*d->db_height;
        d->uv_bytes=d->uv_pitch*d->db_height;
        d->ctx_size=2304u*5u + 32u*2u*128u*68u + 9u*64u*2u*128u*68u + 8u*2u*2u*8192u;
    }
    d->surf_bytes=d->luma_bytes+d->uv_bytes;
    uint32_t off=0;
    d->msg_off=off; off+=0x4000u;
    d->sess_off=off; off=(off+0x20000u+4095u)&~4095u;
    d->ib_off=off; off+=0x1000u;
    d->fence_off=off; off+=0x1000u;
    d->bs_off=off;
    d->bs_bytes=d->width*d->height*2u;
    if(d->bs_bytes<0x10000u) d->bs_bytes=0x10000u;
    d->bs_bytes=(d->bs_bytes+4095u)&~4095u;
    off+=d->bs_bytes;
    d->ctx_off=off; off+=(d->ctx_size+4095u)&~4095u;
    uint32_t sa=(d->surf_bytes+4095u)&~4095u;
    for(int i=0;i<9;i++) { d->dpb_off[i]=off; off+=sa; }
    off=(off+VCN_POOL_CHUNK-1u)&~(VCN_POOL_CHUNK-1u);
    d->target_off=off; off+=sa;
    d->probs_off=d->msg_off+0x2800u;
    if(vcn_pool_create(&d->pool,off)!=0) return -1;
    d->pool_ready=1;
    vcn_pool_zero(&d->pool,d->sess_off,0x20000u);
    vcn_pool_zero(&d->pool,d->ctx_off,d->ctx_size);
    vcn_pool_zero(&d->pool,d->msg_off,0x4000u);
    vcn_pool_zero(&d->pool,d->probs_off,2560u);
    uint8_t *pt=(uint8_t*)(uintptr_t)vcn_pool_ptr(&d->pool,d->probs_off);
    vp9_fill_probs_table(pt);
    uint8_t *ctp=(uint8_t*)(uintptr_t)vcn_pool_ptr(&d->pool,d->ctx_off);
    vp9_fill_probs_table(ctp);
    for(int i=0;i<9;i++) vcn_pool_zero(&d->pool,d->dpb_off[i],d->surf_bytes);
    vcn_pool_zero(&d->pool,d->target_off,d->surf_bytes);
    volatile uint8_t *msg=vcn_pool_ptr(&d->pool,d->msg_off);
    vcn_put32(msg,0,40); vcn_put32(msg,4,56);
    vcn_put32(msg,8,1); vcn_put32(msg,12,0);
    vcn_put32(msg,16,d->stream_handle); vcn_put32(msg,20,0);
    vcn_put32(msg,24,1); vcn_put32(msg,28,40);
    vcn_put32(msg,32,16); vcn_put32(msg,36,0);
    vcn_put32(msg,40,0x11); vcn_put32(msg,44,0);
    vcn_put32(msg,48,d->width); vcn_put32(msg,52,d->height);
    __sync_synchronize();
    uint64_t msg_gva=d->pool.gva+d->msg_off;
    uint64_t sess_gva=d->pool.gva+d->sess_off;
    if(vcn_pool_submit_core(st,&d->pool,d->ib_off,d->fence_off,0x100001u,
            msg_gva,sess_gva,0,0,0,0,0,0,0,++d->seq_no)!=0) return -1;
    d->hw_ready=1;
    return 0;
}
static int vp9_decode_frame(struct vcn_state *st, struct vcn_vp9_dec *d, const uint8_t *data, uint32_t size) {
    struct vcn_vp9_hdr *h=&d->hdr;
    if(vp9_parse_header(data,size,h,d)!=0) return -1;
    if(h->bit_depth!=8 && h->bit_depth!=10) return -1;
    if(h->show_existing) {
        if(h->show_existing_idx<0 || h->show_existing_idx>=8) return -1;
        int sl=d->refs[h->show_existing_idx];
        if(sl<0) return -1;
        d->last_out_off=d->dpb_off[sl];
        d->last_slot=sl;
        d->frame_idx++;
        return 0;
    }
    if(!d->hw_ready) {
        d->width=h->width; d->height=h->height; d->ten_bit=(h->bit_depth==10);
        if(vp9_init_hw(st,d)!=0) return -1;
    }
    if(h->width!=d->width || h->height!=d->height || (h->bit_depth==10)!=d->ten_bit) return -1;
    /* choose free slot not referenced by current refs */
    uint8_t used[9]; for(int i=0;i<9;i++) used[i]=0;
    if(!h->keyframe && !h->intraonly) {
        for(int j=0;j<8;j++) if(d->refs[j]>=0) used[d->refs[j]]=1;
    }
    int cur=-1;
    for(int i=0;i<9;i++) if(!used[i]) { cur=i; break; }
    if(cur<0) return -1;
    uint8_t ref_map[8];
    for(int j=0;j<8;j++) {
        int sl=d->refs[j];
        ref_map[j]=(sl>=0)?(uint8_t)sl:0x7f;
    }
    uint32_t bsd=(size+127u)&~127u;
    if(bsd>d->bs_bytes) return -1;
    vcn_pool_copy_in(&d->pool,d->bs_off,data,size);
    volatile uint8_t *msg=vcn_pool_ptr(&d->pool,d->msg_off);
    if(!msg) return -1;
    vcn_bzero(msg,0x2800u); /* preserve default VP9 prob table at +0x2800 */
    /* total =40+16+16+188+168+120=548 */
    vcn_put32(msg,0,40); vcn_put32(msg,4,548);
    vcn_put32(msg,8,3); vcn_put32(msg,12,1);
    vcn_put32(msg,16,d->stream_handle); vcn_put32(msg,20,(uint32_t)d->frame_idx+1u);
    vcn_put32(msg,24,2); vcn_put32(msg,28,72);
    vcn_put32(msg,32,188); vcn_put32(msg,36,0);
    vcn_put32(msg,40,0x0E); vcn_put32(msg,44,428);
    vcn_put32(msg,48,120); vcn_put32(msg,52,0);
    vcn_put32(msg,56,0x10); vcn_put32(msg,60,260);
    vcn_put32(msg,64,168); vcn_put32(msg,68,0);
    uint32_t d0=72;
    vcn_put32(msg,d0+0,0x11);
    vcn_put32(msg,d0+4,1);
    vcn_put32(msg,d0+8,d->width);
    vcn_put32(msg,d0+12,d->height);
    vcn_put32(msg,d0+16,bsd);
    vcn_put32(msg,d0+20,0);
    vcn_put32(msg,d0+24,d->surf_bytes);
    vcn_put32(msg,d0+28,0);
    vcn_put32(msg,d0+32,0);
    vcn_put32(msg,d0+36,d->ctx_size);
    vcn_put32(msg,d0+40,0x20000u);
    vcn_put32(msg,d0+44,0); vcn_put32(msg,d0+48,0);
    vcn_put32(msg,d0+72,d->surf_pitch);
    vcn_put32(msg,d0+76,d->db_height); vcn_put32(msg,d0+80,0); vcn_put32(msg,d0+84,0);
    vcn_put32(msg,d0+88,3); vcn_put32(msg,d0+92,0); vcn_put32(msg,d0+96,0);
    vcn_put32(msg,d0+100,d->surf_pitch);
    vcn_put32(msg,d0+104,d->uv_pitch);
    vcn_put32(msg,d0+108,0); vcn_put32(msg,d0+112,0); vcn_put32(msg,d0+116,3);
    vcn_put32(msg,d0+124,0); vcn_put32(msg,d0+128,0); vcn_put32(msg,d0+132,0);
    vcn_put32(msg,d0+136,0); vcn_put32(msg,d0+140,0);
    vcn_put32(msg,d0+144,d->luma_bytes);
    vcn_put32(msg,d0+148,d->luma_bytes);
    vcn_put32(msg,d0+152,0); vcn_put32(msg,d0+156,0);
    vcn_put32(msg,d0+160,1);
    uint32_t y0=260;
    vcn_put32(msg,y0+0,0);
    vcn_put32(msg,y0+4,d->surf_pitch);
    vcn_put32(msg,y0+8,d->db_height);
    vcn_put32(msg,y0+12,d->luma_bytes);
    vcn_put32(msg,y0+16,d->uv_pitch);
    vcn_put32(msg,y0+20,d->db_height/2u);
    vcn_put32(msg,y0+24,d->uv_bytes);
    int nvalid=0; for(int j=0;j<8;j++) if(ref_map[j]!=0x7f) nvalid++;
    vcn_put32(msg,y0+28,(uint32_t)nvalid);
    uint64_t cur_gva=d->pool.gva+d->dpb_off[cur];
    vcn_put32(msg,y0+32,(uint32_t)cur_gva);
    vcn_put32(msg,y0+36,(uint32_t)(cur_gva>>32));
    for(int j=0;j<8;j++) {
        if(ref_map[j]!=0x7f) {
            uint64_t rgva=d->pool.gva+d->dpb_off[ref_map[j]&0x7fu];
            vcn_put32(msg,y0+40+j*4,(uint32_t)rgva);
            vcn_put32(msg,y0+104+j*4,(uint32_t)(rgva>>32));
        }
    }
    uint32_t v0=428;
    uint32_t fflags=0;
    fflags |= (uint32_t)(h->keyframe?0:1)<<1;
    fflags |= (uint32_t)h->errorres<<2;
    fflags |= (uint32_t)h->intraonly<<3;
    fflags |= (uint32_t)(h->keyframe?0:h->highprec)<<4;
    fflags |= (uint32_t)h->refreshctx<<5;
    fflags |= (uint32_t)h->parallelmode<<6;
    fflags |= (uint32_t)h->seg_enabled<<7;
    fflags |= (uint32_t)(h->seg_enabled && h->seg_update_map)<<8;
    fflags |= (uint32_t)(h->seg_enabled && h->seg_temporal)<<9;
    fflags |= (uint32_t)(h->seg_enabled && h->seg_update_data)<<10;
    fflags |= (uint32_t)h->lf_delta_enabled<<11;
    fflags |= (uint32_t)h->lf_delta_updated<<12;
    int useprev=0;
    if(!h->keyframe && !h->intraonly && !h->errorres) useprev=1;
    fflags |= (uint32_t)useprev<<13;
    fflags |= 1u<<14;
    vcn_put32(msg,v0+0,fflags);
    msg[v0+4]=(uint8_t)h->frame_ctx_idx;
    msg[v0+5]=(uint8_t)h->resetctx;
    msg[v0+6]=(uint8_t)cur;
    int interp=h->filtermode ^ (h->filtermode<=1);
    msg[v0+7]=(uint8_t)interp;
    msg[v0+8]=(uint8_t)h->filter_level;
    msg[v0+9]=(uint8_t)h->sharpness;
    memcpy((void*)((uintptr_t)msg+v0+10),h->lflvl,64);
    msg[v0+74]=(uint8_t)(h->lossless?0:h->yac_qi);
    msg[v0+75]=(uint8_t)(h->lossless?0:h->ydc_qdelta);
    msg[v0+76]=(uint8_t)(h->lossless?0:h->uvac_qdelta);
    msg[v0+77]=(uint8_t)(h->lossless?0:h->uvdc_qdelta);
    msg[v0+78]=(uint8_t)h->log2_tile_cols;
    msg[v0+79]=(uint8_t)h->log2_tile_rows;
    msg[v0+80]=0; msg[v0+81]=0;
    msg[v0+82]=1;
    for(int j=0;j<8;j++) msg[v0+83+j]=ref_map[j];
    for(int i=0;i<3;i++) {
        int ri=(!h->keyframe && !h->intraonly)?h->refidx[i]:0;
        msg[v0+91+i]=(ri>=0 && ri<8)?ref_map[ri]:0x7f;
        msg[v0+94+i]=(uint8_t)(h->signbias[i]?1:0);
    }
    msg[v0+97]=0;
    msg[v0+98]=(uint8_t)(h->bit_depth-8); msg[v0+99]=(uint8_t)(h->bit_depth-8);
    if(h->bit_depth==10) { msg[v0+100]=1; msg[v0+101]=1; }
    msg[v0+102]=0; msg[v0+103]=0;
    vcn_put32(msg,v0+104,bsd);
    vcn_put32(msg,v0+108,h->compressed_size);
    vcn_put32(msg,v0+112,h->uncompressed_size);
    /* prob segment data */
    uint8_t *probs=(uint8_t*)(uintptr_t)vcn_pool_ptr(&d->pool,d->probs_off);
    vcn_bzero((volatile uint8_t*)(probs+2304u),256u);
    if(h->seg_enabled) {
        vcn_vp9_seg_t *seg=(vcn_vp9_seg_t*)(probs+2304u);
        for(int i=0;i<8;i++) {
            seg->feature_data[i]=((uint32_t)(h->feat[i].q_val)&0xffffu)
                | (((uint32_t)(h->feat[i].lf_val)&0xffu)<<16)
                | (((uint32_t)(h->feat[i].ref_val)&0xfu)<<24);
            seg->feature_mask[i]=(uint8_t)((h->feat[i].q_en?1:0)|(h->feat[i].lf_en?2:0)|(h->feat[i].ref_en?4:0)|(h->feat[i].skip_en?8:0));
        }
        for(int i=0;i<7;i++) seg->tree_probs[i]=(uint8_t)h->seg_prob[i];
        for(int i=0;i<3;i++) seg->pred_probs[i]=(uint8_t)h->seg_pred[i];
        seg->abs_delta=(uint8_t)h->seg_abs;
    }
    vcn_put32(msg,0x2000,44); vcn_put32(msg,0x2004,44); vcn_put32(msg,0x2008,0);
    __sync_synchronize();
    uint64_t msg_gva=d->pool.gva+d->msg_off;
    uint64_t sess_gva=d->pool.gva+d->sess_off;
    uint64_t ctx_gva=d->pool.gva+d->ctx_off;
    uint64_t target_gva=d->pool.gva+d->target_off;
    uint64_t bs_gva=d->pool.gva+d->bs_off;
    uint64_t fb_gva=msg_gva+0x2000u;
    uint64_t prob_gva=d->pool.gva+d->probs_off;
    struct timespec t0,t1;
    clock_gettime(CLOCK_MONOTONIC,&t0);
    if(vcn_pool_submit_core(st,&d->pool,d->ib_off,d->fence_off,0x10181du,
            msg_gva,sess_gva,target_gva,bs_gva,ctx_gva,fb_gva,0,prob_gva,0,++d->seq_no)!=0) return -1;
    clock_gettime(CLOCK_MONOTONIC,&t1);
    d->total_dec_us += (uint64_t)((t1.tv_sec-t0.tv_sec)*1000000+(t1.tv_nsec-t0.tv_nsec)/1000);
    for(int j=0;j<8;j++) if(h->refresh_mask & (1u<<j)) d->refs[j]=cur;
    d->last_slot=cur;
    d->last_out_off=d->target_off;
    d->prev_invisible=h->invisible;
    d->prev_w=h->width; d->prev_h=h->height;
    d->frame_idx++;
    return 0;
}
int32_t bsp_amdgpu_vcn_vp9_dec_open(uint32_t inst) {
    if(inst>=2u || !_vcn[inst].inited) return -1;
    if(_vp9_dec[inst].hw_ready) bsp_amdgpu_vcn_vp9_dec_close(inst);
    vcn_bzero((volatile uint8_t*)&_vp9_dec[inst],sizeof(_vp9_dec[inst]));
    _vp9_dec[inst].stream_handle=1;
    for(int i=0;i<8;i++) _vp9_dec[inst].refs[i]=-1;
    return 0;
}
int32_t bsp_amdgpu_vcn_vp9_dec_packet(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t *nv12, uint32_t cap, uint32_t *out_w, uint32_t *out_h) {
    if(inst>=2u || !data || size<4) return -1;
    struct vcn_vp9_dec *d=&_vp9_dec[inst];
    if(vp9_decode_frame(&_vcn[inst],d,data,size)!=0) return -1;
    if(d->ten_bit) return -3;
    uint32_t ow=d->width, oh=d->height;
    if(out_w)*out_w=ow; if(out_h)*out_h=oh;
    if(nv12) {
        uint32_t need=ow*oh + ow*(oh/2u);
        if(cap<need) return -2;
        for(uint32_t r=0;r<oh;r++)
            vcn_pool_copy_out(&d->pool,d->last_out_off+r*d->surf_pitch,nv12+r*ow,ow);
        uint8_t *dst=nv12+ow*oh;
        uint32_t uvb=d->last_out_off+d->luma_bytes;
        for(uint32_t r=0;r<oh/2u;r++)
            vcn_pool_copy_out(&d->pool,uvb+r*d->uv_pitch*2u,dst+r*ow,ow);
    }
    return 1;
}
int32_t bsp_amdgpu_vcn_vp9_dec_packet_direct(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t **y, uint32_t *y_stride, uint8_t **uv, uint32_t *uv_stride,
        uint32_t *out_w, uint32_t *out_h) {
    int r=bsp_amdgpu_vcn_vp9_dec_packet(inst,data,size,NULL,0,out_w,out_h);
    if(r!=1) return r;
    struct vcn_vp9_dec *d=&_vp9_dec[inst];
    if(d->surf_bytes>VCN_POOL_CHUNK) return -4;
    uint8_t *base=(uint8_t*)(uintptr_t)vcn_pool_ptr(&d->pool,d->last_out_off);
    if(y) *y=base;
    if(y_stride) *y_stride=d->surf_pitch;
    if(uv) *uv=base+d->luma_bytes;
    if(uv_stride) *uv_stride=d->uv_pitch*2u;
    return 1;
}

int32_t bsp_amdgpu_vcn_vp9_dec_packet_p010(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t *p010, uint32_t cap, uint32_t *out_w, uint32_t *out_h) {
    if(inst>=2u || !data || size<4) return -1;
    struct vcn_vp9_dec *d=&_vp9_dec[inst];
    if(vp9_decode_frame(&_vcn[inst],d,data,size)!=0) return -1;
    if(!d->ten_bit) return -3;
    uint32_t ow=d->width, oh=d->height;
    if(out_w)*out_w=ow; if(out_h)*out_h=oh;
    if(p010) {
        uint32_t need=ow*oh*3u;
        if(cap<need) return -2;
        uint32_t yb=d->surf_pitch*2u, uvb=d->uv_pitch*4u;
        for(uint32_t r=0;r<oh;r++)
            vcn_pool_copy_out(&d->pool,d->last_out_off+r*yb,p010+r*ow*2u,ow*2u);
        uint8_t *dst=p010+ow*oh*2u;
        uint32_t cbase=d->last_out_off+d->luma_bytes;
        for(uint32_t r=0;r<oh/2u;r++)
            vcn_pool_copy_out(&d->pool,cbase+r*uvb,dst+r*ow*2u,ow*2u);
    }
    return 1;
}

int32_t bsp_amdgpu_vcn_vp9_dec_packet_direct_p010(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t **y, uint32_t *y_stride, uint8_t **uv, uint32_t *uv_stride,
        uint32_t *out_w, uint32_t *out_h) {
    int r=bsp_amdgpu_vcn_vp9_dec_packet_p010(inst,data,size,NULL,0,out_w,out_h);
    if(r!=1) return r;
    struct vcn_vp9_dec *d=&_vp9_dec[inst];
    if(d->surf_bytes>VCN_POOL_CHUNK) return -4;
    uint8_t *base=(uint8_t*)(uintptr_t)vcn_pool_ptr(&d->pool,d->last_out_off);
    if(y) *y=base;
    if(y_stride) *y_stride=d->surf_pitch*2u;
    if(uv) *uv=base+d->luma_bytes;
    if(uv_stride) *uv_stride=d->uv_pitch*4u;
    return 1;
}

int32_t bsp_amdgpu_vcn_vp9_dec_close(uint32_t inst) {
    if(inst>=2u) return -1;
    struct vcn_vp9_dec *d=&_vp9_dec[inst];
    if(d->hw_ready) {
        volatile uint8_t *msg=vcn_pool_ptr(&d->pool,d->msg_off);
        vcn_bzero(msg,VCN_DEC_MSG_BYTES);
        vcn_put32(msg,0,40); vcn_put32(msg,4,24);
        vcn_put32(msg,8,0); vcn_put32(msg,12,2);
        vcn_put32(msg,16,d->stream_handle); vcn_put32(msg,20,0);
        __sync_synchronize();
        uint64_t msg_gva=d->pool.gva+d->msg_off;
        uint64_t sess_gva=d->pool.gva+d->sess_off;
        (void)vcn_pool_submit_core(&_vcn[inst],&d->pool,d->ib_off,d->fence_off,0x100001u,
            msg_gva,sess_gva,0,0,0,0,0,0,0,++d->seq_no);
        struct vcn_state *st=&_vcn[inst];
        volatile uint8_t *fws=st->vcpu + st->fw_shared_off;
        put32(fws,17,get32(fws,17)|2u);
        for(int i=0;i<1000;i++){ if((vcn_rreg(st,0x2u)&3u)==1u) break; usleep(100); }
        for(int i=0;i<1000;i++){ if(vcn_rreg(st,0xacu)==vcn_rreg(st,0xadu)) break; usleep(100); }
        uint32_t pwr=vcn_rreg(st,0x2u);
        vcn_wreg(st,0x2u,pwr&~4u);
        (void)vcn_rreg(st,0x143u);
        vcn_smu_power_down_inst(st->inst);
        usleep(2000);
        vcn_pool_destroy(&d->pool);
        uint64_t total=d->total_dec_us; uint32_t frames=(uint32_t)d->frame_idx;
        vcn_bzero((volatile uint8_t*)d,sizeof(*d));
        if(frames) printf("vp9: dec frames=%u total_us=%llu avg_us=%llu\n",(unsigned)frames,
            (unsigned long long)total,(unsigned long long)(total/frames));
    } else vcn_bzero((volatile uint8_t*)d,sizeof(*d));
    return 0;
}


/* ---------------- AV1 hardware decoder ---------------- */
#define AV1_MSG_REGION     0x9000u
#define AV1_PROBS_OFF      0x2800u
#define AV1_PROBS_BYTES    20736u
struct vcn_av1_dec {
    int hw_ready, src_ten_bit, out_p010;
    uint32_t stream_handle, seq_no, frame_idx;
    uint32_t width,height,disp_width,disp_height,chroma_height,db_height,surf_pitch,uv_pitch,surf_bytes,luma_bytes,uv_bytes;
    uint8_t chroma_format;
    uint32_t db_pitch,db_uv_pitch,db_luma_bytes,db_uv_bytes,db_surf_bytes;
    uint32_t ctx_size, msg_off, sess_off, ctx_off, bs_off, bs_bytes, target_off, ib_off, fence_off, probs_off;
    uint32_t dpb_off[9];
    uint8_t ref_slot[8];
    uint32_t last_out_off, last_w, last_h;
    uint64_t total_dec_us;
    struct vcn_pool pool; int pool_ready;
    struct ac_av1_parse_state pstate;
};
static struct vcn_av1_dec _av1_dec[2];
#define AV1_CTX_INIT_BYTES (4u*20480u)
static uint8_t _av1_ctx_init[AV1_CTX_INIT_BYTES];

static int av1_init_hw(struct vcn_state *st, struct vcn_av1_dec *d) {
    if(d->width==0 || d->height==0 || d->width>8192 || d->height>4352) return -1;
    d->db_height=(d->height+63u)&~63u;
    d->chroma_height=(d->chroma_format==1?d->db_height/2u:d->db_height);
    if(d->out_p010) {
        d->surf_pitch=(d->width+127u)&~127u;
        d->uv_pitch=((d->width/2u)+63u)&~63u;
        d->luma_bytes=d->surf_pitch*2u*d->db_height;
        d->uv_bytes=d->uv_pitch*4u*d->chroma_height;
        d->db_pitch=d->surf_pitch;
        d->db_uv_pitch=d->uv_pitch;
        d->db_luma_bytes=d->luma_bytes;
        d->db_uv_bytes=d->uv_bytes;
    } else {
        d->surf_pitch=(d->width+255u)&~255u;
        d->uv_pitch=((d->width/2u)+127u)&~127u;
        d->luma_bytes=d->surf_pitch*d->db_height;
        d->uv_bytes=d->uv_pitch*2u*d->chroma_height;
        d->db_pitch=d->surf_pitch;
        d->db_uv_pitch=d->uv_pitch;
        d->db_luma_bytes=d->luma_bytes;
        d->db_uv_bytes=d->uv_bytes;
    }
    d->surf_bytes=d->luma_bytes+d->uv_bytes;
    d->db_surf_bytes=d->db_luma_bytes+d->db_uv_bytes;
    d->ctx_size=ac_vcn_dec_calc_ctx_size_av1(RDECODE_AV1_VER_1);
    uint32_t off=0;
    d->msg_off=off; off+=AV1_MSG_REGION;
    d->sess_off=off; off=(off+0x20000u+4095u)&~4095u;
    d->ib_off=off; off+=0x1000u;
    d->fence_off=off; off+=0x1000u;
    d->bs_off=off;
    d->bs_bytes=d->width*d->height*2u;
    if(d->bs_bytes<0x10000u) d->bs_bytes=0x10000u;
    d->bs_bytes=(d->bs_bytes+4095u)&~4095u;
    off+=d->bs_bytes;
    d->ctx_off=off; off+=(d->ctx_size+4095u)&~4095u;
    uint32_t sa=(d->surf_bytes+4095u)&~4095u;
    uint32_t dsa=(d->db_surf_bytes+4095u)&~4095u;
    for(int i=0;i<9;i++) { d->dpb_off[i]=off; off+=dsa; }
    off=(off+VCN_POOL_CHUNK-1u)&~(VCN_POOL_CHUNK-1u);
    d->target_off=off; off+=sa;
    d->probs_off=d->msg_off+AV1_PROBS_OFF;
    if(vcn_pool_create(&d->pool,off)!=0) return -1;
    d->pool_ready=1;
    vcn_pool_zero(&d->pool,d->sess_off,0x20000u);
    vcn_pool_zero(&d->pool,d->ctx_off,d->ctx_size);
    vcn_pool_zero(&d->pool,d->msg_off,AV1_MSG_REGION);
    memset(_av1_ctx_init,0,AV1_CTX_INIT_BYTES);
    ac_vcn_av1_init_probs(RDECODE_AV1_VER_1, _av1_ctx_init);
    vcn_pool_copy_in(&d->pool,d->ctx_off,_av1_ctx_init,AV1_CTX_INIT_BYTES);
    for(int i=0;i<9;i++) vcn_pool_zero(&d->pool,d->dpb_off[i],d->db_surf_bytes);
    vcn_pool_zero(&d->pool,d->target_off,d->surf_bytes);
    volatile uint8_t *msg=vcn_pool_ptr(&d->pool,d->msg_off);
    vcn_bzero(msg,AV1_PROBS_OFF);
    vcn_put32(msg,0,40); vcn_put32(msg,4,56);
    vcn_put32(msg,8,1); vcn_put32(msg,12,0);
    vcn_put32(msg,16,d->stream_handle); vcn_put32(msg,20,0);
    vcn_put32(msg,24,1); vcn_put32(msg,28,40);
    vcn_put32(msg,32,16); vcn_put32(msg,36,0);
    vcn_put32(msg,40,RDECODE_CODEC_AV1); vcn_put32(msg,44,0);
    vcn_put32(msg,48,d->width); vcn_put32(msg,52,d->height);
    __sync_synchronize();
    uint64_t msg_gva=d->pool.gva+d->msg_off;
    uint64_t sess_gva=d->pool.gva+d->sess_off;
    if(vcn_pool_submit_core(st,&d->pool,d->ib_off,d->fence_off,0x100001u,
            msg_gva,sess_gva,0,0,0,0,0,0,0,++d->seq_no)!=0) return -1;
    d->hw_ready=1;
    return 0;
}

static int av1_decode_frame(struct vcn_state *st, struct vcn_av1_dec *d, const uint8_t *data, uint32_t size, int out_p10) {
    struct ac_av1_pkt pkt;
    if(ac_av1_parse_packet(&d->pstate,data,size,&pkt)!=0) return -1;
    if(pkt.apply_grain) return -1;
    if(pkt.show_existing) {
        int idx=pkt.frame_to_show_map_idx;
        if(idx<0 || idx>=8) return -1;
        int sl=d->ref_slot[idx];
        if(sl>=9) return -1;
        d->last_out_off=d->dpb_off[sl];
        d->last_w=pkt.width; d->last_h=pkt.height;
        d->frame_idx++;
        return 0;
    }
    if(!d->hw_ready) {
        d->disp_width=pkt.width; d->disp_height=pkt.height; d->chroma_format=pkt.chroma_format;
        d->chroma_height=pkt.chroma_height;
        d->width=pkt.width; d->height=pkt.height;
        d->src_ten_bit=pkt.ten_bit; d->out_p010=out_p10;
        if(av1_init_hw(st,d)!=0) return -1;
    }
    if(pkt.width!=d->disp_width || pkt.height!=d->disp_height || pkt.chroma_height!=d->chroma_height || pkt.chroma_format!=d->chroma_format || pkt.ten_bit!=d->src_ten_bit) return -1;
    uint8_t used[9]={0};
    for(int i=0;i<7;i++) {
        int logical=pkt.ref_frame_idx[i];
        if(logical<8 && d->ref_slot[logical]<9) used[d->ref_slot[logical]]=1;
    }
    int cur=-1;
    for(int i=0;i<9;i++) if(!used[i]) { cur=i; break; }
    if(cur<0) cur=0;
    int cur_slot=0;
    for(int i=0;i<8;i++) if(pkt.refresh_frame_flags & (1u<<i)) { cur_slot=i; break; }
    uint8_t ref_map[8];
    for(int j=0;j<8;j++) ref_map[j]=(uint8_t)j;
    rvcn_dec_message_av1_t *m=&pkt.msg;
    m->curr_pic_idx=(unsigned char)cur_slot;
    m->p010_mode=d->out_p010?1:0;
    m->msb_mode=d->out_p010?1:0;
    if(d->src_ten_bit && !d->out_p010) { m->luma_10to8=5; m->chroma_10to8=5; } else { m->luma_10to8=0; m->chroma_10to8=0; }
    m->uncompressed_header_size=0;
    m->av1_intrabc_workaround=0;
    for(int i=0;i<8;i++) m->ref_frame_map[i]=ref_map[i];
    for(int i=0;i<7;i++) {
        if(pkt.frame_is_intra) m->frame_refs[i]=0x7f;
        else {
            uint8_t logical=pkt.ref_frame_idx[i];
            m->frame_refs[i]=(logical<8)?logical:0x7f;
        }
    }
    if(pkt.bs_offset+pkt.bs_size>size) return -1;
    uint32_t bsd=(pkt.bs_size+127u)&~127u;
    if(bsd>d->bs_bytes) return -1;
    vcn_pool_copy_in(&d->pool,d->bs_off,data+pkt.bs_offset,pkt.bs_size);
    uint8_t *probs=(uint8_t*)(uintptr_t)vcn_pool_ptr(&d->pool,d->probs_off);
    if(probs) {
        vcn_bzero(probs,256);
        if((m->frame_header_flags>>25)&1u) {
            int16_t *fd=(int16_t*)probs;
            for(int i=0;i<8;i++) for(int j=0;j<8;j++) fd[i*8+j]=(int16_t)pkt.msg.feature_data[i][j];
            memcpy(probs+128,m->feature_mask,8);
        }
    }
    volatile uint8_t *msg=vcn_pool_ptr(&d->pool,d->msg_off);
    if(!msg) return -1;
    vcn_bzero(msg,AV1_PROBS_OFF);
    vcn_put32(msg,0,40); vcn_put32(msg,4,4012);
    vcn_put32(msg,8,3); vcn_put32(msg,12,1);
    vcn_put32(msg,16,d->stream_handle); vcn_put32(msg,20,(uint32_t)d->frame_idx+1u);
    vcn_put32(msg,24,2); vcn_put32(msg,28,72);
    vcn_put32(msg,32,188); vcn_put32(msg,36,0);
    vcn_put32(msg,40,RDECODE_MESSAGE_AV1); vcn_put32(msg,44,428);
    vcn_put32(msg,48,3584); vcn_put32(msg,52,0);
    vcn_put32(msg,56,0x10); vcn_put32(msg,60,260);
    vcn_put32(msg,64,168); vcn_put32(msg,68,0);
    uint32_t d0=72;
    vcn_put32(msg,d0+0,RDECODE_CODEC_AV1);
    vcn_put32(msg,d0+4,1);
    vcn_put32(msg,d0+8,d->width);
    vcn_put32(msg,d0+12,d->height);
    vcn_put32(msg,d0+16,bsd);
    vcn_put32(msg,d0+20,d->db_surf_bytes*9u);
    vcn_put32(msg,d0+24,d->surf_bytes);
    vcn_put32(msg,d0+28,0);
    vcn_put32(msg,d0+32,0);
    vcn_put32(msg,d0+36,d->ctx_size);
    vcn_put32(msg,d0+40,0x20000u);
    vcn_put32(msg,d0+44,0); vcn_put32(msg,d0+48,0);
    vcn_put32(msg,d0+72,d->db_pitch);
    vcn_put32(msg,d0+76,d->db_height); vcn_put32(msg,d0+80,0); vcn_put32(msg,d0+84,0);
    vcn_put32(msg,d0+88,3); vcn_put32(msg,d0+92,0); vcn_put32(msg,d0+96,0);
    vcn_put32(msg,d0+100,d->surf_pitch);
    vcn_put32(msg,d0+104,d->uv_pitch);
    vcn_put32(msg,d0+108,0); vcn_put32(msg,d0+112,0); vcn_put32(msg,d0+116,3);
    vcn_put32(msg,d0+124,0); vcn_put32(msg,d0+128,0); vcn_put32(msg,d0+132,0);
    vcn_put32(msg,d0+136,0); vcn_put32(msg,d0+140,0);
    vcn_put32(msg,d0+144,d->luma_bytes);
    vcn_put32(msg,d0+148,d->luma_bytes);
    vcn_put32(msg,d0+152,0); vcn_put32(msg,d0+156,0);
    vcn_put32(msg,d0+160,1);
    uint32_t y0=260;
    vcn_put32(msg,y0+0,0);
    vcn_put32(msg,y0+4,d->db_pitch);
    vcn_put32(msg,y0+8,d->db_height);
    vcn_put32(msg,y0+12,d->db_luma_bytes);
    vcn_put32(msg,y0+16,d->db_uv_pitch);
    vcn_put32(msg,y0+20,d->chroma_height);
    vcn_put32(msg,y0+24,d->db_uv_bytes);
    vcn_put32(msg,y0+28,8u);
    uint64_t cur_gva=d->pool.gva+d->dpb_off[cur];
    vcn_put32(msg,y0+32,(uint32_t)cur_gva);
    vcn_put32(msg,y0+36,(uint32_t)(cur_gva>>32));
    for(int j=0;j<8;j++) {
        int phys=d->ref_slot[j];
        if(phys>=9) phys=cur;
        uint64_t rgva=d->pool.gva+d->dpb_off[phys];
        vcn_put32(msg,y0+40+j*4,(uint32_t)rgva);
        vcn_put32(msg,y0+104+j*4,(uint32_t)(rgva>>32));
    }
    memcpy((void*)((uintptr_t)msg+428),m,sizeof(*m));
    volatile uint32_t *fbhdr=(volatile uint32_t*)(uintptr_t)(msg+0x2000);
    fbhdr[0]=44; fbhdr[1]=44; fbhdr[2]=0; fbhdr[3]=0; fbhdr[4]=0; fbhdr[5]=0; fbhdr[6]=0;
    __sync_synchronize();
    uint64_t msg_gva=d->pool.gva+d->msg_off;
    uint64_t sess_gva=d->pool.gva+d->sess_off;
    uint64_t ctx_gva=d->pool.gva+d->ctx_off;
    uint64_t target_gva=d->pool.gva+d->target_off;
    uint64_t bs_gva=d->pool.gva+d->bs_off;
    uint64_t fb_gva=msg_gva+0x2000u;
    uint64_t prob_gva=d->pool.gva+d->probs_off;
    struct timespec t0,t1;
    clock_gettime(CLOCK_MONOTONIC,&t0);
    uint64_t dpb_gva=d->pool.gva+d->dpb_off[0];
    if(vcn_pool_submit_core(st,&d->pool,d->ib_off,d->fence_off,0x10181fu,
            msg_gva,sess_gva,target_gva,bs_gva,ctx_gva,fb_gva,0,prob_gva,dpb_gva,++d->seq_no)!=0) return -1;
    clock_gettime(CLOCK_MONOTONIC,&t1);
    d->total_dec_us += (uint64_t)((t1.tv_sec-t0.tv_sec)*1000000+(t1.tv_nsec-t0.tv_nsec)/1000);
    for(int i=0;i<8;i++) if(pkt.refresh_frame_flags & (1u<<i)) d->ref_slot[i]=(uint8_t)cur;
    d->last_out_off=d->target_off; d->last_w=d->disp_width; d->last_h=d->disp_height;
    d->frame_idx++;
    return pkt.show_frame ? 1 : 0;
}

int32_t bsp_amdgpu_vcn_av1_dec_open(uint32_t inst) {
    if(inst>=2u || !_vcn[inst].inited) return -1;
    if(_av1_dec[inst].hw_ready) bsp_amdgpu_vcn_av1_dec_close(inst);
    vcn_bzero((volatile uint8_t*)&_av1_dec[inst],sizeof(_av1_dec[inst]));
    _av1_dec[inst].stream_handle=1;
    for(int i=0;i<8;i++) _av1_dec[inst].ref_slot[i]=0x7f;
    ac_av1_reset(&_av1_dec[inst].pstate);
    return 0;
}
int32_t bsp_amdgpu_vcn_av1_dec_packet(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t *nv12, uint32_t cap, uint32_t *out_w, uint32_t *out_h) {
    if(inst>=2u || !data || size<4) return -1;
    struct vcn_av1_dec *d=&_av1_dec[inst];
    int dr=av1_decode_frame(&_vcn[inst],d,data,size,0);
    if(dr<0) return dr;
    if(dr==0) return 0;
    if(d->src_ten_bit) return -3;
    uint32_t ow=d->last_w, oh=d->last_h;
    if(out_w)*out_w=ow; if(out_h)*out_h=oh;
    if(nv12) {
        uint32_t need=ow*oh + ow*(oh/2u);
        if(cap<need) return -2;
        for(uint32_t r=0;r<oh;r++)
            vcn_pool_copy_out(&d->pool,d->last_out_off+r*d->surf_pitch,nv12+r*ow,ow);
        uint8_t *dst=nv12+ow*oh;
        uint32_t uvb=d->last_out_off+d->luma_bytes;
        for(uint32_t r=0;r<oh/2u;r++)
            vcn_pool_copy_out(&d->pool,uvb+r*d->uv_pitch*2u,dst+r*ow,ow);
    }
    return 1;
}
int32_t bsp_amdgpu_vcn_av1_dec_packet_direct(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t **y, uint32_t *y_stride, uint8_t **uv, uint32_t *uv_stride,
        uint32_t *out_w, uint32_t *out_h) {
    int r=bsp_amdgpu_vcn_av1_dec_packet(inst,data,size,NULL,0,out_w,out_h);
    if(r!=1) return r;
    struct vcn_av1_dec *d=&_av1_dec[inst];
    if(d->surf_bytes>VCN_POOL_CHUNK) return -4;
    uint8_t *base=(uint8_t*)(uintptr_t)vcn_pool_ptr(&d->pool,d->last_out_off);
    if(y) *y=base;
    if(y_stride) *y_stride=d->surf_pitch;
    if(uv) *uv=base+d->luma_bytes;
    if(uv_stride) *uv_stride=d->uv_pitch*2u;
    return 1;
}
int32_t bsp_amdgpu_vcn_av1_dec_packet_p010(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t *p010, uint32_t cap, uint32_t *out_w, uint32_t *out_h) {
    if(inst>=2u || !data || size<4) return -1;
    struct vcn_av1_dec *d=&_av1_dec[inst];
    int dr=av1_decode_frame(&_vcn[inst],d,data,size,1);
    if(dr<0) return dr;
    if(dr==0) return 0;
    if(!d->src_ten_bit) return -3;
    return -3;
    uint32_t ow=d->last_w, oh=d->last_h, ch=(d->chroma_format==2?oh:oh/2u);
    if(out_w)*out_w=ow; if(out_h)*out_h=oh;
    if(p010) {
        uint32_t need=ow*oh*2u + ow*ch*2u;
        if(cap<need) return -2;
        uint32_t yb=d->surf_pitch*2u, uvb=d->uv_pitch*4u;
        for(uint32_t r=0;r<oh;r++)
            vcn_pool_copy_out(&d->pool,d->last_out_off+r*yb,p010+r*ow*2u,ow*2u);
        uint8_t *dst=p010+ow*oh*2u;
        uint32_t cbase=d->last_out_off+d->luma_bytes;
        for(uint32_t r=0;r<ch;r++)
            vcn_pool_copy_out(&d->pool,cbase+r*uvb,dst+r*ow*2u,ow*2u);
    }
    return 1;
}
int32_t bsp_amdgpu_vcn_av1_dec_packet_direct_p010(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t **y, uint32_t *y_stride, uint8_t **uv, uint32_t *uv_stride,
        uint32_t *out_w, uint32_t *out_h) {
    int r=bsp_amdgpu_vcn_av1_dec_packet_p010(inst,data,size,NULL,0,out_w,out_h);
    if(r!=1) return r;
    struct vcn_av1_dec *d=&_av1_dec[inst];
    if(d->surf_bytes>VCN_POOL_CHUNK) return -4;
    uint8_t *base=(uint8_t*)(uintptr_t)vcn_pool_ptr(&d->pool,d->last_out_off);
    if(y) *y=base;
    if(y_stride) *y_stride=d->surf_pitch*2u;
    if(uv) *uv=base+d->luma_bytes;
    if(uv_stride) *uv_stride=d->uv_pitch*4u;
    return 1;
}
int32_t bsp_amdgpu_vcn_av1_dec_close(uint32_t inst) {
    if(inst>=2u) return -1;
    struct vcn_av1_dec *d=&_av1_dec[inst];
    if(d->hw_ready) {
        volatile uint8_t *msg=vcn_pool_ptr(&d->pool,d->msg_off);
        vcn_bzero(msg,AV1_PROBS_OFF);
        vcn_put32(msg,0,40); vcn_put32(msg,4,24);
        vcn_put32(msg,8,0); vcn_put32(msg,12,2);
        vcn_put32(msg,16,d->stream_handle); vcn_put32(msg,20,0);
        __sync_synchronize();
        uint64_t msg_gva=d->pool.gva+d->msg_off;
        uint64_t sess_gva=d->pool.gva+d->sess_off;
        (void)vcn_pool_submit_core(&_vcn[inst],&d->pool,d->ib_off,d->fence_off,0x100001u,
            msg_gva,sess_gva,0,0,0,0,0,0,0,++d->seq_no);
        struct vcn_state *st=&_vcn[inst];
        volatile uint8_t *fws=st->vcpu + st->fw_shared_off;
        put32(fws,17,get32(fws,17)|2u);
        for(int i=0;i<1000;i++){ if((vcn_rreg(st,0x2u)&3u)==1u) break; usleep(100); }
        for(int i=0;i<1000;i++){ if(vcn_rreg(st,0xacu)==vcn_rreg(st,0xadu)) break; usleep(100); }
        uint32_t pwr=vcn_rreg(st,0x2u);
        vcn_wreg(st,0x2u,pwr&~4u);
        (void)vcn_rreg(st,0x143u);
        vcn_smu_power_down_inst(st->inst);
        usleep(2000);
        vcn_pool_destroy(&d->pool);
        uint64_t total=d->total_dec_us; uint32_t frames=(uint32_t)d->frame_idx;
        vcn_bzero((volatile uint8_t*)d,sizeof(*d));
        if(frames) printf("av1: dec frames=%u total_us=%llu avg_us=%llu\n",(unsigned)frames,
            (unsigned long long)total,(unsigned long long)(total/frames));
    } else vcn_bzero((volatile uint8_t*)d,sizeof(*d));
    return 0;
}

/* ---------------- minimal H264 hardware encoder test ---------------- */
#define ENC_VER            0x0001000fu
#define AV1_ENC_VER        0x0001000bu
#define ENC_SI_BYTES       0x20000u
#define ENC_FB_BYTES       0x1000u
#define ENC_BS_BYTES       0x100000u
#define ENC_IB_BYTES       0x10000u
#define ENC_FENCE_BYTES    0x1000u
#define ENC_W              256u
#define ENC_H              256u
#define ENC_PITCH          256u
#define ENC_UVPITCH        128u
#define ENC_SURF_BYTES     0x18000u
#define ENC_DPB_SLOTS      2u
#define ENC_DPB_BYTES      (ENC_DPB_SLOTS*ENC_SURF_BYTES)

struct enc_writer { uint8_t *buf; uint32_t cdw; uint32_t total_task; };
static void enc_put32(struct enc_writer *w, uint32_t v) {
    uint32_t *b=(uint32_t*)(void*)w->buf; b[w->cdw++]=v;
}
static uint32_t enc_begin(struct enc_writer *w, uint32_t cmd) {
    uint32_t pos=w->cdw; enc_put32(w,0); enc_put32(w,cmd); return pos;
}
static void enc_end(struct enc_writer *w, uint32_t pos) {
    uint32_t *b=(uint32_t*)(void*)w->buf;
    uint32_t sz=(w->cdw-pos)*4u;
    b[pos]=sz; w->total_task+=sz;
}
static void enc_addr(struct enc_writer *w, uint64_t gva) {
    enc_put32(w,(uint32_t)(gva>>32)); enc_put32(w,(uint32_t)gva);
}
static void enc_zeros(struct enc_writer *w, uint32_t n) { for(uint32_t i=0;i<n;i++) enc_put32(w,0); }

struct enc_bitw { uint8_t *bytes; uint32_t bitpos; uint32_t bits_total; };
static void ebw_bits(struct enc_bitw *b, uint32_t v, int n) {
    for(int i=n-1;i>=0;i--) {
        uint32_t bit=(v>>i)&1u;
        uint32_t pos=b->bitpos;
        if((pos&7u)==0) b->bytes[pos>>3]=0;
        if(bit) b->bytes[pos>>3] |= (uint8_t)(1u << (7-(pos&7u)));
        b->bitpos++;
    }
    b->bits_total += (uint32_t)n;
}
static void ebw_ue(struct enc_bitw *b, uint32_t v) {
    uint32_t code=v+1u; int bits=0;
    while(code){bits++;code>>=1;}
    if(bits>1) ebw_bits(b,0,bits-1);
    ebw_bits(b,v+1u,bits);
}
static void ebw_se(struct enc_bitw *b, int32_t v) {
    uint32_t code = v==0 ? 0u : (v<0 ? ((uint32_t)(-v)<<1) : (((uint32_t)v<<1)-1u));
    ebw_ue(b,code);
}
static int enc_write_sps_pps(uint8_t *out, uint32_t cap, uint32_t w, uint32_t h, uint32_t aw, uint32_t ah, int profile, int cabac) {
    struct enc_bitw b; uint32_t off=0;
    /* SPS: 256x256 baseline/profile66 level30, poc type2, cafs */
    uint8_t *sps=out+off;
    /* NAL header + start code will be inserted via simple emulation-safe writer below */
    /* build RBSP bodies without EPB first, then add start code/EPB */
    uint8_t tmp[512];
    uint32_t n=0;
    for(int i=0;i<32;i++) tmp[n++]=0;
    /* start code 00 00 00 01 */
    n=0; tmp[n++]=0; tmp[n++]=0; tmp[n++]=0; tmp[n++]=1;
    tmp[n++]=0x67;
    uint8_t *base=tmp+n;
    ebw_reset: ;
    memset(&b,0,sizeof(b));
    b.bytes = out+64; /* scratch bit buffer after header */
    /* We'll directly write into a temp buffer of bytes starting at out+64 */
    /* SPS RBSP */
    ebw_bits(&b,(uint32_t)profile,8);
    ebw_bits(&b,0,8);
    ebw_bits(&b,30,8);
    ebw_ue(&b,0); /* sps id */
    ebw_ue(&b,0); /* log2_max_frame_num_minus4 */
    ebw_ue(&b,2); /* poc type 2 */
    ebw_ue(&b,1); /* max_num_ref_frames */
    ebw_bits(&b,0,1); /* gaps */
    ebw_ue(&b,(aw/16)-1);
    ebw_ue(&b,(ah/16)-1);
    ebw_bits(&b,1,1); /* frame_mbs_only */
    ebw_bits(&b,1,1); /* direct8x8 */
    uint32_t crop_right=(aw>w)?((aw-w)/2u):0u;
    uint32_t crop_bottom=(ah>h)?((ah-h)/2u):0u;
    int crop_flag=(crop_right||crop_bottom)?1:0;
    ebw_bits(&b,(uint32_t)crop_flag,1);
    if(crop_flag) { ebw_ue(&b,0); ebw_ue(&b,crop_right); ebw_ue(&b,0); ebw_ue(&b,crop_bottom); }
    ebw_bits(&b,0,1); /* vui */
    ebw_bits(&b,1,1); /* stop */
    uint32_t sps_bits=b.bits_total;
    uint32_t sps_bytes=(sps_bits+7)/8;
    /* EPB insert body */
    uint32_t o=0; int zeros=0;
    out[o++]=0; out[o++]=0; out[o++]=0; out[o++]=1; out[o++]=0x67;
    for(uint32_t i=0;i<sps_bytes;i++) {
        uint8_t c=b.bytes[i];
        if(zeros>=2 && c<=3) { out[o++]=3; zeros=0; }
        out[o++]=c; zeros = c==0 ? zeros+1 : 0;
    }
    /* PPS */
    memset(&b,0,sizeof(b)); b.bytes=out+256;
    ebw_ue(&b,0); /* pps id */
    ebw_ue(&b,0); /* sps id */
    ebw_bits(&b,(uint32_t)(cabac?1:0),1); /* entropy coding */
    ebw_bits(&b,0,1); /* bottom field pic order */
    ebw_ue(&b,0); /* slice groups */
    ebw_ue(&b,0); /* l0 default */
    ebw_ue(&b,0); /* l1 default */
    ebw_bits(&b,0,1); /* weighted pred */
    ebw_bits(&b,0,2); /* weighted bipred */
    ebw_se(&b,0); /* init qp */
    ebw_se(&b,0); /* init qs */
    ebw_se(&b,0); /* chroma qp offset */
    ebw_bits(&b,1,1); /* deblocking_filter_control_present */
    ebw_bits(&b,0,1); /* constrained intra */
    ebw_bits(&b,0,1); /* redundant pic */
    ebw_bits(&b,1,1); /* stop */
    uint32_t pps_bits=b.bits_total;
    uint32_t pps_bytes=(pps_bits+7)/8;
    out[o++]=0; out[o++]=0; out[o++]=0; out[o++]=1; out[o++]=0x68;
    zeros=0;
    for(uint32_t i=0;i<pps_bytes;i++) {
        uint8_t c=b.bytes[i];
        if(zeros>=2 && c<=3) { out[o++]=3; zeros=0; }
        out[o++]=c; zeros = c==0 ? zeros+1 : 0;
    }
    (void)base; (void)cap;
    return (int)o;
}

static int vcn_ring_submit_raw(struct vcn_state *st, struct vcn_pool *p, uint32_t ib_off,
        uint32_t ib_len_dw, uint32_t fence_off, uint32_t seq) {
    volatile uint32_t *fence=(volatile uint32_t*)vcn_pool_ptr(p,fence_off);
    if(fence==NULL) return -1;
    fence[0]=0;
    __sync_synchronize();
    uint64_t ib_gva=p->gva + ib_off;
    uint64_t fence_gva=p->gva + fence_off;
    uint32_t w=st->wptr;
    volatile uint32_t *ring=st->ring;
    uint32_t mask=VCN_RING_DWORDS-1u;
    ring[(w+0)&mask]=2; ring[(w+1)&mask]=0;
    ring[(w+2)&mask]=(uint32_t)ib_gva; ring[(w+3)&mask]=(uint32_t)(ib_gva>>32);
    ring[(w+4)&mask]=ib_len_dw;
    ring[(w+5)&mask]=3;
    ring[(w+6)&mask]=(uint32_t)fence_gva; ring[(w+7)&mask]=(uint32_t)(fence_gva>>32);
    ring[(w+8)&mask]=seq; ring[(w+9)&mask]=4;
    ring[(w+10)&mask]=1;
    for(uint32_t i=11;i<64u;i++) ring[(w+i)&mask]=0;
    __sync_synchronize();
    (void)ring[(w+63)&mask];
    w=(w+64u)&mask; st->wptr=w;
    _vcn_db[st->doorbell]=w;
    __sync_synchronize();
    int ok=0;
    for(int i=0;i<40000000;i++) { if(fence[0]==seq){ok=1;break;} __asm__ __volatile__("pause"); }
    if(!ok) {
        for(int i=0;i<3000;i++) { if(fence[0]==seq){ok=1;break;} usleep(1000); }
    }
    return ok?0:-1;
}
static void enc_sq_finalize(uint32_t *ib, uint32_t len_dw) {
    ib[0]=0x10; ib[1]=0x30000002; ib[2]=0; ib[3]=len_dw-4u;
    ib[4]=0x10; ib[5]=0x30000001; ib[6]=2; ib[7]=(len_dw-4u)*4u;
    uint32_t sum=0;
    for(uint32_t i=4;i<len_dw;i++) sum += ib[i];
    ib[2]=sum;
}

struct vcn_h264_enc_ctx {
    int open;
    struct vcn_state *st;
    uint32_t inst, width, height, aligned_w, aligned_h, qp;
    uint32_t pitch_luma, pitch_uv, surf_bytes;
    uint32_t luma_size, chroma_size, dpb_slots, dpb_bytes;
    uint32_t si_off, fb_off, ib_off, fence_off, bs_off, in_off, dpb_off;
    uint32_t bs_bytes, headers_len, bs_offset;
    uint32_t seq, task_id, frame_idx, frame_num;
    uint32_t cur_slot, ref_slot, poc_seq;
    int cabac, profile;
    uint64_t total_hw_us, total_copy_us, total_out_us;
    struct vcn_pool pool;
    int pool_ready, hw_ready;
};
static struct vcn_h264_enc_ctx _h264_enc[2];

static int enc_submit_begin(struct vcn_h264_enc_ctx *e, uint32_t *out_task_len) {
    struct vcn_pool *p=&e->pool;
    uint32_t *ib=(uint32_t*)(void*)vcn_pool_ptr(p,e->ib_off);
    struct enc_writer w; w.buf=(uint8_t*)(void*)ib; w.cdw=8; w.total_task=0;
    uint64_t si_gva=p->gva+e->si_off;
    uint32_t pos=enc_begin(&w,0x1);
    enc_put32(&w,ENC_VER); enc_addr(&w,si_gva); enc_put32(&w,0);
    enc_end(&w,pos);
    w.total_task=0;
    e->task_id++;
    pos=enc_begin(&w,0x2); uint32_t *task_ptr=&ib[w.cdw]; enc_put32(&w,0);
    enc_put32(&w,e->task_id); enc_put32(&w,0);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x01000001u); enc_end(&w,pos);
    pos=enc_begin(&w,0x3);
    enc_put32(&w,1); enc_put32(&w,e->aligned_w); enc_put32(&w,e->aligned_h);
    enc_put32(&w,e->aligned_w-e->width); enc_put32(&w,e->aligned_h-e->height);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0);
    enc_put32(&w,0); enc_put32(&w,0);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x00200001u); enc_put32(&w,0); enc_put32(&w,(e->aligned_w/16)*(e->aligned_h/16)); enc_end(&w,pos);
    pos=enc_begin(&w,0x00200002u);
    enc_put32(&w,0); enc_put32(&w,(uint32_t)e->cabac); enc_put32(&w,0); enc_put32(&w,1); enc_put32(&w,1);
    enc_put32(&w,(uint32_t)e->profile); enc_put32(&w,30); enc_put32(&w,0); enc_put32(&w,0);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x00200004u); enc_put32(&w,1); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x4); enc_put32(&w,1); enc_put32(&w,1); enc_end(&w,pos);
    pos=enc_begin(&w,0x6); enc_put32(&w,0); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x9); for(int i=0;i<5;i++) enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x18); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x5); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x7);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,30); enc_put32(&w,1);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x5); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x1du);
    enc_put32(&w,e->qp); enc_put32(&w,e->qp); enc_put32(&w,e->qp);
    enc_put32(&w,0); enc_put32(&w,51); enc_put32(&w,0); enc_put32(&w,51);
    enc_put32(&w,0); enc_put32(&w,51);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x01000004u); enc_end(&w,pos);
    pos=enc_begin(&w,0x01000005u); enc_end(&w,pos);
    *task_ptr=w.total_task;
    *out_task_len=w.total_task;
    enc_sq_finalize(ib,w.cdw);
    return vcn_ring_submit_raw(e->st,p,e->ib_off,w.cdw,e->fence_off,++e->seq);
}

int32_t bsp_amdgpu_vcn_h264_enc_open(uint32_t inst, uint32_t width, uint32_t height, uint32_t qp) {
    return bsp_amdgpu_vcn_h264_enc_open_ex(inst,width,height,qp,0);
}
int32_t bsp_amdgpu_vcn_h264_enc_open_ex(uint32_t inst, uint32_t width, uint32_t height, uint32_t qp, uint32_t flags) {
    if(inst>=2u || !_vcn[inst].inited) return -1;
    if(width==0 || height==0 || (width&1u) || (height&1u) || width>4096u || height>4096u) return -1;
    uint32_t aw=(width+15u)&~15u, ah=(height+15u)&~15u;
    if((aw-width)>14u || (ah-height)>14u) return -1;
    if(qp<1u) qp=1u; if(qp>51u) qp=51u;
    if(_h264_enc[inst].open) bsp_amdgpu_vcn_h264_enc_close(inst);
    vcn_bzero((volatile uint8_t*)&_h264_enc[inst],sizeof(_h264_enc[inst]));
    struct vcn_h264_enc_ctx *e=&_h264_enc[inst];
    e->st=&_vcn[inst]; e->inst=inst; e->width=width; e->height=height;
    e->aligned_w=aw; e->aligned_h=ah; e->qp=qp;
    e->cabac=(flags & BSP_VCN_H264_ENC_FLAG_CABAC)?1:0;
    e->profile=e->cabac?77:66;
    e->pitch_luma=(width+255u)&~255u;
    e->pitch_uv=((width/2u)+127u)&~127u;
    e->surf_bytes=(e->pitch_luma+e->pitch_uv)*height;
    e->dpb_slots=2;
    uint32_t dpb_h=ah>256u?ah:256u;
    e->luma_size=(e->pitch_luma*dpb_h+255u)&~255u;
    e->chroma_size=(e->luma_size/2u+255u)&~255u;
    e->dpb_bytes=e->dpb_slots*(e->luma_size+e->chroma_size);
    uint32_t off=0;
    e->si_off=off; off+=ENC_SI_BYTES;
    e->fb_off=off; off+=ENC_FB_BYTES;
    e->ib_off=off; off+=ENC_IB_BYTES;
    e->fence_off=off; off+=ENC_FENCE_BYTES;
    e->bs_bytes=width*height;
    if(e->bs_bytes<0x100000u) e->bs_bytes=0x100000u;
    e->bs_bytes=(e->bs_bytes+4095u)&~4095u;
    e->bs_off=off; off+=e->bs_bytes;
    e->in_off=off; off+=(e->surf_bytes+4095u)&~4095u;
    e->dpb_off=off; off+=e->dpb_bytes;
    if(vcn_pool_create(&e->pool,off)!=0) { printf("enc: pool fail %x\n",(unsigned)off); return -1; }
    e->pool_ready=1;
    vcn_pool_zero(&e->pool,e->si_off,ENC_SI_BYTES);
    vcn_pool_zero(&e->pool,e->fb_off,ENC_FB_BYTES);
    vcn_pool_zero(&e->pool,e->bs_off,e->bs_bytes);
    vcn_pool_zero(&e->pool,e->in_off,e->surf_bytes);
    vcn_pool_zero(&e->pool,e->dpb_off,e->dpb_bytes);
    uint8_t hdr[512];
    vcn_bzero((volatile uint8_t*)hdr,sizeof(hdr));
    int hlen=enc_write_sps_pps(hdr,sizeof(hdr),width,height,aw,ah,e->profile,e->cabac);
    if(hlen<=0 || hlen>256) { vcn_pool_destroy(&e->pool); return -1; }
    e->headers_len=(uint32_t)hlen;
    e->bs_offset=(e->headers_len+15u)&~15u;
    vcn_pool_copy_in(&e->pool,e->bs_off,hdr,e->headers_len);
    e->task_id=0; e->seq=0; e->frame_idx=0; e->frame_num=0; e->ref_slot=0; e->cur_slot=0;
    uint32_t tlen=0;
    if(enc_submit_begin(e,&tlen)!=0) { printf("enc: session init failed\n"); vcn_pool_destroy(&e->pool); return -1; }
    e->hw_ready=1;
    e->open=1;
    printf("enc: open %ux%u qp=%u pitch=%u/%u dpb=%x bs=%x pool=%x\n",
        (unsigned)width,(unsigned)height,(unsigned)qp,(unsigned)e->pitch_luma,(unsigned)e->pitch_uv,
        (unsigned)e->dpb_bytes,(unsigned)e->bs_bytes,(unsigned)off);
    return 0;
}

int32_t bsp_amdgpu_vcn_h264_enc_frame(uint32_t inst, const uint8_t *nv12, uint32_t in_cap,
        uint8_t *out, uint32_t out_cap, uint32_t *out_size, int force_idr) {
    if(inst>=2u || !_h264_enc[inst].open || _h264_enc[inst].inst!=inst) return -1;
    struct vcn_h264_enc_ctx *e=&_h264_enc[inst];
    struct vcn_pool *p=&e->pool;
    uint32_t need_in=e->width*e->height + e->width*(e->height/2u);
    struct timespec c0,c1,c2;
    clock_gettime(CLOCK_MONOTONIC,&c0);
    if(nv12!=NULL) {
        if(in_cap < need_in) return -1;
        for(uint32_t r=0;r<e->height;r++)
            vcn_pool_copy_in(p,e->in_off+r*e->pitch_luma,nv12+r*e->width,e->width);
        const uint8_t *uvsrc=nv12+e->width*e->height;
        for(uint32_t r=0;r<e->height/2u;r++)
            vcn_pool_copy_in(p,e->in_off+e->pitch_luma*e->height+r*(e->pitch_uv*2u),
                uvsrc+r*e->width,e->width);
    }
    clock_gettime(CLOCK_MONOTONIC,&c1);
    e->total_copy_us += (uint64_t)((c1.tv_sec-c0.tv_sec)*1000000 + (c1.tv_nsec-c0.tv_nsec)/1000);
    vcn_pool_zero(p,e->fb_off,ENC_FB_BYTES);
    uint32_t is_idr=(e->frame_idx==0 || force_idr)?1u:0u;
    uint32_t fn=is_idr?0u:(e->frame_num & 15u);
    uint32_t ref_slot=e->ref_slot, cur_slot=e->cur_slot;
    if(is_idr) { cur_slot=0; ref_slot=0xffffffffu; e->frame_num=0; }
    else { ref_slot=e->ref_slot; cur_slot=1u-e->ref_slot; }
    if(is_idr) e->poc_seq=0;
    uint32_t poc=(uint32_t)(e->poc_seq*2u);
    uint32_t ref_poc=(uint32_t)((e->poc_seq>0?(e->poc_seq-1u):0u)*2u);
    e->poc_seq++;
    uint32_t box_avail=e->bs_bytes-e->bs_offset;
    uint32_t *ib=(uint32_t*)(void*)vcn_pool_ptr(p,e->ib_off);
    struct enc_writer w; w.buf=(uint8_t*)(void*)ib; w.cdw=8; w.total_task=0;
    uint64_t si_gva=p->gva+e->si_off;
    uint64_t fb_gva=p->gva+e->fb_off;
    uint64_t dpb_gva=p->gva+e->dpb_off;
    uint64_t bs_gva=p->gva+e->bs_off;
    uint64_t in_gva=p->gva+e->in_off;
    uint32_t pos=enc_begin(&w,0x1);
    enc_put32(&w,ENC_VER); enc_addr(&w,si_gva); enc_put32(&w,0);
    enc_end(&w,pos);
    w.total_task=0;
    e->task_id++;
    pos=enc_begin(&w,0x2); uint32_t *task_ptr=&ib[w.cdw]; enc_put32(&w,0);
    enc_put32(&w,e->task_id); enc_put32(&w,1);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x5); enc_put32(&w,0); enc_end(&w,pos);
    {
        uint32_t tpl[16]; for(int i=0;i<16;i++) tpl[i]=0;
        uint32_t insts[16]; uint32_t nbits[16];
        for(int i=0;i<16;i++){insts[i]=0;nbits[i]=0;}
        if(is_idr) {
            uint32_t seg2=(0x08u<<8)|(1u<<7)|(0u<<3)|(1u<<2);
            tpl[0]=0x65u<<24; tpl[1]=seg2<<(32-15); tpl[2]=2u<<(32-3);
            insts[0]=1;nbits[0]=8; insts[1]=0x00020000u;nbits[1]=0;
            insts[2]=1;nbits[2]=15; insts[3]=0x00020001u;nbits[3]=0;
            insts[4]=1;nbits[4]=3; insts[5]=0;nbits[5]=0;
        } else {
            uint32_t seg2, seg2bits;
            if(e->cabac) { seg2=(0x06u<<9)|(1u<<8)|((fn&0xfu)<<4)|1u; seg2bits=14; }
            else { seg2=(0x06u<<8)|(1u<<7)|((fn&0xfu)<<3); seg2bits=13; }
            tpl[0]=0x41u<<24; tpl[1]=seg2<<(32-seg2bits); tpl[2]=2u<<(32-3);
            insts[0]=1;nbits[0]=8; insts[1]=0x00020000u;nbits[1]=0;
            insts[2]=1;nbits[2]=seg2bits; insts[3]=0x00020001u;nbits[3]=0;
            insts[4]=1;nbits[4]=3; insts[5]=0;nbits[5]=0;
        }
        pos=enc_begin(&w,0xbu);
        for(int i=0;i<16;i++) enc_put32(&w,tpl[i]);
        for(int i=0;i<16;i++){ enc_put32(&w,insts[i]); enc_put32(&w,nbits[i]); }
        enc_end(&w,pos);
    }
    pos=enc_begin(&w,0xfu);
    enc_put32(&w,is_idr?2u:1u);
    enc_put32(&w,box_avail);
    enc_addr(&w,in_gva); enc_addr(&w,in_gva+e->pitch_luma*e->height);
    enc_put32(&w,e->pitch_luma); enc_put32(&w,e->pitch_uv); enc_put32(&w,0);
    enc_put32(&w,is_idr?0xffffffffu:ref_slot);
    enc_put32(&w,is_idr?0u:cur_slot);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x00200003u);
    enc_put32(&w,0);
    enc_put32(&w,poc);
    enc_put32(&w,0);
    enc_put32(&w,is_idr?0u:2u);
    enc_put32(&w,0); enc_put32(&w,0);
    enc_put32(&w,is_idr?0u:ref_poc);
    enc_put32(&w,0xffffffffu);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0);
    enc_put32(&w,0xffffffffu);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0);
    enc_put32(&w,1);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x11u);
    enc_addr(&w,dpb_gva);
    enc_put32(&w,2);
    enc_put32(&w,e->pitch_luma); enc_put32(&w,e->pitch_luma);
    enc_put32(&w,e->dpb_slots);
    for(uint32_t i=0;i<34;i++) {
        uint32_t lo=0,ch=0;
        if(i<e->dpb_slots) { lo=i*(e->luma_size+e->chroma_size); ch=lo+e->luma_size; }
        enc_put32(&w,lo); enc_put32(&w,ch); enc_put32(&w,0); enc_put32(&w,0);
    }
    enc_put32(&w,e->pitch_luma); enc_put32(&w,e->pitch_luma);
    for(uint32_t i=0;i<34;i++){ enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); }
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0);
    enc_put32(&w,0); enc_put32(&w,0);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x12u); enc_put32(&w,0); enc_addr(&w,bs_gva); enc_put32(&w,e->bs_bytes); enc_put32(&w,e->bs_offset); enc_end(&w,pos);
    pos=enc_begin(&w,0x15u); enc_put32(&w,0); enc_addr(&w,fb_gva); enc_put32(&w,16); enc_put32(&w,40); enc_end(&w,pos);
    pos=enc_begin(&w,0x10u); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x14u); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x0cu); for(int i=0;i<7;i++) enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x0du); for(int i=0;i<4;i++) enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x01000006u); enc_end(&w,pos);
    pos=enc_begin(&w,0x01000003u); enc_end(&w,pos);
    *task_ptr=w.total_task;
    enc_sq_finalize(ib,w.cdw);
    __sync_synchronize();
    clock_gettime(CLOCK_MONOTONIC,&c1);
    if(vcn_ring_submit_raw(e->st,p,e->ib_off,w.cdw,e->fence_off,++e->seq)!=0) return -1;
    clock_gettime(CLOCK_MONOTONIC,&c2);
    e->total_hw_us += (uint64_t)((c2.tv_sec-c1.tv_sec)*1000000 + (c2.tv_nsec-c1.tv_nsec)/1000);
    volatile uint32_t *fbp=(volatile uint32_t*)vcn_pool_ptr(p,e->fb_off);
    uint32_t slice_size=0;
    if(fbp[1]) {
        uint32_t v6=fbp[6], v8=fbp[8];
        slice_size = (v6>=v8)?(v6-v8):0;
    }
    if(slice_size==0) return -2;
    uint32_t total=(is_idr?e->headers_len:0u)+slice_size;
    if(out_size) *out_size=total;
    if(out!=NULL) {
        if(out_cap<total) return -3;
        struct timespec o0,o1; clock_gettime(CLOCK_MONOTONIC,&o0);
        uint32_t o=0;
        if(is_idr) { vcn_pool_copy_out(p,e->bs_off,out,e->headers_len); o=e->headers_len; }
        vcn_pool_copy_out(p,e->bs_off+e->bs_offset,out+o,slice_size);
        clock_gettime(CLOCK_MONOTONIC,&o1);
        e->total_out_us += (uint64_t)((o1.tv_sec-o0.tv_sec)*1000000 + (o1.tv_nsec-o0.tv_nsec)/1000);
    }
    e->cur_slot=cur_slot; e->ref_slot=cur_slot;
    if(!is_idr) e->frame_num=(e->frame_num+1u)&15u;
    else e->frame_num=1u;
    e->frame_idx++;
    return 0;
}

int32_t bsp_amdgpu_vcn_h264_enc_close(uint32_t inst) {
    if(inst>=2u || !_h264_enc[inst].open || _h264_enc[inst].inst!=inst) return -1;
    struct vcn_h264_enc_ctx *e=&_h264_enc[inst];
    struct vcn_pool *p=&e->pool;
    uint32_t *ib=(uint32_t*)(void*)vcn_pool_ptr(p,e->ib_off);
    struct enc_writer w; w.buf=(uint8_t*)(void*)ib; w.cdw=8; w.total_task=0;
    uint64_t si_gva=p->gva+e->si_off;
    uint32_t pos=enc_begin(&w,0x1); enc_put32(&w,ENC_VER); enc_addr(&w,si_gva); enc_put32(&w,0); enc_end(&w,pos);
    w.total_task=0;
    e->task_id++;
    pos=enc_begin(&w,0x2); uint32_t *task_ptr=&ib[w.cdw]; enc_put32(&w,0); enc_put32(&w,e->task_id); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x01000002u); enc_end(&w,pos);
    *task_ptr=w.total_task;
    enc_sq_finalize(ib,w.cdw);
    int cr=vcn_ring_submit_raw(e->st,p,e->ib_off,w.cdw,e->fence_off,++e->seq);
    if(cr!=0) printf("enc: close ib timeout\n");
    usleep(2000);
    volatile uint8_t *sh=e->st->vcpu + e->st->fw_shared_off;
    put32(sh,17,get32(sh,17)|2u);
    int w1=0,w2=0,w3=0;
    for(int i=0;i<2000;i++){ if((vcn_rreg(e->st,0x2u)&3u)==1u){w1=1;break;} usleep(100); }
    for(int i=0;i<2000;i++){ if(vcn_rreg(e->st,0xacu)==vcn_rreg(e->st,0xadu)){w2=1;break;} usleep(100); }
    for(int i=0;i<2000;i++){ if((vcn_rreg(e->st,0x2u)&3u)==1u){w3=1;break;} usleep(100); }
    uint32_t pwr=vcn_rreg(e->st,0x2u);
    vcn_wreg(e->st,0x2u,pwr&~4u);
    (void)vcn_rreg(e->st,0x143u);
    vcn_smu_power_down_inst(inst);
    usleep(5000);
    uint64_t hw=e->total_hw_us, cpy=e->total_copy_us, outt=e->total_out_us;
    uint32_t frames=e->frame_idx;
    vcn_pool_destroy(p);
    vcn_bzero((volatile uint8_t*)e,sizeof(*e));
    if(frames)
        printf("enc: close frames=%u hw_avg=%llu copy_avg=%llu out_avg=%llu w=%d/%d/%d cr=%d\n",
            (unsigned)frames,(unsigned long long)(hw/frames),
            (unsigned long long)(cpy/frames),(unsigned long long)(outt/frames),w1,w2,w3,cr);
    else
        printf("enc: close done w1=%d w2=%d cr=%d\n",w1,w2,cr);
    return 0;
}

/* ---------------- minimal HEVC (H.265) hardware encoder ---------------- */
#define H265_ENC_SI_BYTES   0x20000u
#define H265_ENC_FB_BYTES   0x1000u
#define H265_ENC_BS_BYTES   0x100000u
#define H265_ENC_IB_BYTES   0x10000u
#define H265_ENC_FENCE      0x1000u

struct vcn_h265_enc_ctx {
    int open;
    struct vcn_state *st;
    uint32_t inst, width, height, aligned_w, aligned_h, qp;
    uint32_t pitch_luma, pitch_uv, surf_bytes, in_luma_bytes;
    uint32_t dpb_pitch, dpb_aligned_h, luma_size, chroma_size, dpb_slots, dpb_bytes;
    int ten_bit;
    uint32_t si_off, fb_off, ib_off, fence_off, bs_off, in_off, dpb_off;
    uint32_t bs_bytes, headers_len, bs_offset;
    uint32_t seq, task_id, frame_idx, poc_seq;
    uint32_t cur_slot, ref_slot;
    uint64_t total_hw_us, total_copy_us, total_out_us;
    struct vcn_pool pool;
    int pool_ready, hw_ready;
};
static struct vcn_h265_enc_ctx _h265_enc[2];

static void h265_emit_nal(uint8_t *out, uint32_t *o, uint8_t n0, uint8_t n1, const uint8_t *rbsp, uint32_t bytes) {
    out[(*o)++]=0; out[(*o)++]=0; out[(*o)++]=0; out[(*o)++]=1;
    out[(*o)++]=n0; out[(*o)++]=n1;
    int zeros=0;
    for(uint32_t i=0;i<bytes;i++) {
        uint8_t c=rbsp[i];
        if(zeros>=2 && c<=3) { out[(*o)++]=3; zeros=0; }
        out[(*o)++]=c;
        zeros = c==0 ? zeros+1 : 0;
    }
}
static void h265_ptl_bits(struct enc_bitw *b, uint8_t profile, uint8_t level) {
    ebw_bits(b,0,2); ebw_bits(b,0,1); ebw_bits(b,profile,5);
    for(int i=0;i<32;i++) ebw_bits(b,(uint32_t)(i==profile),1);
    ebw_bits(b,1,1); ebw_bits(b,0,1); ebw_bits(b,0,1); ebw_bits(b,1,1);
    for(int i=0;i<43;i++) ebw_bits(b,0,1);
    ebw_bits(b,0,1);
    ebw_bits(b,level,8);
}
static int enc_write_hevc_headers(uint8_t *out, uint32_t cap, uint32_t width, uint32_t height, uint32_t aw, uint32_t ah, int ten_bit) {
    uint8_t rbsp[512]; struct enc_bitw b; uint32_t o=0;
    (void)cap;
    /* VPS */
    memset(rbsp,0,sizeof(rbsp)); memset(&b,0,sizeof(b)); b.bytes=rbsp;
    ebw_bits(&b,0,4); ebw_bits(&b,1,1); ebw_bits(&b,1,1); ebw_bits(&b,0,6);
    ebw_bits(&b,0,3); ebw_bits(&b,1,1); ebw_bits(&b,0xffff,16);
    h265_ptl_bits(&b,ten_bit?2:1,120);
    ebw_bits(&b,0,1); /* sub_layer_ordering_info_present */
    ebw_ue(&b,1); /* vps_max_dec_pic_buffering_minus1 */
    ebw_ue(&b,0); ebw_ue(&b,0);
    ebw_bits(&b,0,6); ebw_ue(&b,0);
    ebw_bits(&b,0,1); ebw_bits(&b,0,1);
    ebw_bits(&b,1,1);
    h265_emit_nal(out,&o,0x40,0x01,rbsp,(b.bits_total+7u)/8u);
    /* SPS */
    memset(rbsp,0,sizeof(rbsp)); memset(&b,0,sizeof(b)); b.bytes=rbsp;
    ebw_bits(&b,0,4); ebw_bits(&b,0,3); ebw_bits(&b,1,1);
    h265_ptl_bits(&b,ten_bit?2:1,120);
    ebw_ue(&b,0); /* sps id */
    ebw_ue(&b,1); /* chroma_format_idc 420 */
    ebw_ue(&b,aw); ebw_ue(&b,ah);
    uint32_t crop_right=(aw-width)/2u, crop_bottom=(ah-height)/2u;
    int crop_flag=(crop_right||crop_bottom)?1:0;
    ebw_bits(&b,(uint32_t)crop_flag,1);
    if(crop_flag) { ebw_ue(&b,0); ebw_ue(&b,crop_right); ebw_ue(&b,0); ebw_ue(&b,crop_bottom); }
    ebw_ue(&b,ten_bit?2:0); ebw_ue(&b,ten_bit?2:0);
    ebw_ue(&b,4); /* log2_max_pic_order_cnt_lsb_minus4 */
    ebw_bits(&b,0,1);
    ebw_ue(&b,1); ebw_ue(&b,0); ebw_ue(&b,0);
    ebw_ue(&b,1); /* log2_min_cb_minus3 */
    ebw_ue(&b,2); /* log2_diff_max_min_cb (max CB 64) */
    ebw_ue(&b,1); /* log2_min_tb_minus2 */
    ebw_ue(&b,2); /* log2_diff_max_min_tb */
    ebw_ue(&b,3); ebw_ue(&b,3);
    ebw_bits(&b,0,1); /* scaling_list_enabled */
    ebw_bits(&b,0,1); /* amp_enabled */
    ebw_bits(&b,0,1); /* sao_enabled */
    ebw_bits(&b,0,1); /* pcm_enabled */
    ebw_ue(&b,0); /* num_short_term_ref_pic_sets */
    ebw_bits(&b,0,1); /* long_term_ref_pics_present */
    ebw_bits(&b,0,1); /* sps_temporal_mvp_enabled */
    ebw_bits(&b,1,1); /* strong_intra_smoothing_enabled */
    ebw_bits(&b,0,1); /* vui present */
    ebw_bits(&b,0,1); /* sps extension present */
    ebw_bits(&b,1,1);
    h265_emit_nal(out,&o,0x42,0x01,rbsp,(b.bits_total+7u)/8u);
    /* PPS */
    memset(rbsp,0,sizeof(rbsp)); memset(&b,0,sizeof(b)); b.bytes=rbsp;
    ebw_ue(&b,0); ebw_ue(&b,0);
    ebw_bits(&b,1,1); /* dependent_slice_segments_enabled_flag */
    ebw_bits(&b,0,1); /* output_flag_present */
    ebw_bits(&b,0,3); /* num_extra_slice_header_bits */
    ebw_bits(&b,0,1); /* sign_data_hiding */
    ebw_bits(&b,1,1); /* cabac_init_present */
    ebw_ue(&b,0); ebw_ue(&b,0); /* ref idx defaults */
    ebw_se(&b,0); /* init_qp_minus26 */
    ebw_bits(&b,0,1); /* constrained_intra */
    ebw_bits(&b,0,1); /* transform_skip_enabled */
    ebw_bits(&b,0,1); /* cu_qp_delta_enabled */
    ebw_se(&b,0); ebw_se(&b,0); /* cb/cr qp offset */
    ebw_bits(&b,0,1); /* slice_chroma_qp_offsets_present */
    ebw_bits(&b,0,1); /* weighted_pred */
    ebw_bits(&b,0,1); /* weighted_bipred */
    ebw_bits(&b,0,1); /* transquant_bypass */
    ebw_bits(&b,0,1); /* tiles_enabled */
    ebw_bits(&b,0,1); /* entropy_coding_sync */
    ebw_bits(&b,1,1); /* loop_filter_across_slices */
    ebw_bits(&b,1,1); /* deblocking_filter_control_present */
    ebw_bits(&b,0,1); /* deblocking_filter_override */
    ebw_bits(&b,0,1); /* deblocking_filter_disabled */
    ebw_se(&b,0); ebw_se(&b,0); /* beta/tc */
    ebw_bits(&b,0,1); /* pps_scaling_list_data_present */
    ebw_bits(&b,0,1); /* lists_modification_present */
    ebw_ue(&b,0); /* log2_parallel_merge_level_minus2 */
    ebw_bits(&b,0,1); ebw_bits(&b,0,1); /* slice_seg_header_ext, pps_ext */
    ebw_bits(&b,1,1);
    h265_emit_nal(out,&o,0x44,0x01,rbsp,(b.bits_total+7u)/8u);
    return (int)o;
}

static int h265_enc_session_begin(struct vcn_h265_enc_ctx *e) {
    struct vcn_pool *p=&e->pool;
    uint32_t *ib=(uint32_t*)(void*)vcn_pool_ptr(p,e->ib_off);
    struct enc_writer w; w.buf=(uint8_t*)(void*)ib; w.cdw=8; w.total_task=0;
    uint64_t si_gva=p->gva+e->si_off;
    uint32_t pos=enc_begin(&w,0x1);
    enc_put32(&w,ENC_VER); enc_addr(&w,si_gva); enc_put32(&w,0); enc_end(&w,pos);
    w.total_task=0;
    e->task_id++;
    pos=enc_begin(&w,0x2); uint32_t *task_ptr=&ib[w.cdw]; enc_put32(&w,0);
    enc_put32(&w,e->task_id); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x01000001u); enc_end(&w,pos);
    pos=enc_begin(&w,0x3); /* session_init HEVC */
    enc_put32(&w,0);
    enc_put32(&w,e->aligned_w); enc_put32(&w,e->aligned_h);
    enc_put32(&w,e->aligned_w-e->width); enc_put32(&w,e->aligned_h-e->height);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0);
    enc_put32(&w,0); enc_put32(&w,0);
    enc_end(&w,pos);
    uint32_t ctb_w=(e->width+63u)/64u, ctb_h=(e->height+63u)/64u;
    uint32_t nctb=ctb_w*ctb_h;
    pos=enc_begin(&w,0x00100001u); /* slice_control_hevc */
    enc_put32(&w,0); enc_put32(&w,nctb); enc_put32(&w,nctb);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x00100002u); /* spec_misc_hevc 9 fields */
    enc_put32(&w,1); /* log2_min_cb_minus3 */
    enc_put32(&w,1); /* amp_disabled */
    enc_put32(&w,1); /* strong_intra_smoothing */
    enc_put32(&w,0); /* constrained_intra */
    enc_put32(&w,0); /* cabac_init_flag */
    enc_put32(&w,1); enc_put32(&w,1); /* half/quarter pel */
    enc_put32(&w,1); /* transform_skip_disabled */
    enc_put32(&w,0); /* cu_qp_delta_enabled */
    enc_end(&w,pos);
    pos=enc_begin(&w,0x00100003u); /* deblocking_filter_hevc 7 fields */
    enc_put32(&w,1); /* loop_filter_across_slices */
    enc_put32(&w,0); /* deblocking_filter_disabled */
    enc_put32(&w,0); enc_put32(&w,0);
    enc_put32(&w,0); enc_put32(&w,0);
    enc_put32(&w,1); /* disable_sao */
    enc_end(&w,pos);
    pos=enc_begin(&w,0x4); enc_put32(&w,1); enc_put32(&w,1); enc_end(&w,pos);
    pos=enc_begin(&w,0x6); enc_put32(&w,0); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x9); for(int i=0;i<5;i++) enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x18); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x5); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x7);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,30); enc_put32(&w,1);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x5); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x1du);
    enc_put32(&w,e->qp); enc_put32(&w,e->qp); enc_put32(&w,e->qp);
    enc_put32(&w,0); enc_put32(&w,51); enc_put32(&w,0); enc_put32(&w,51);
    enc_put32(&w,0); enc_put32(&w,51);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x01000004u); enc_end(&w,pos);
    pos=enc_begin(&w,0x01000005u); enc_end(&w,pos);
    *task_ptr=w.total_task;
    enc_sq_finalize(ib,w.cdw);
    return vcn_ring_submit_raw(e->st,p,e->ib_off,w.cdw,e->fence_off,++e->seq);
}

int32_t bsp_amdgpu_vcn_h265_enc_open(uint32_t inst, uint32_t width, uint32_t height, uint32_t qp) {
    return bsp_amdgpu_vcn_h265_enc_open_ex(inst,width,height,qp,0);
}
int32_t bsp_amdgpu_vcn_h265_enc_open_ex(uint32_t inst, uint32_t width, uint32_t height, uint32_t qp, uint32_t flags) {
    if(inst>=2u || !_vcn[inst].inited) return -1;
    if(width==0 || height==0 || (width&1u) || (height&1u) || width>4096u || height>4096u) return -1;
    uint32_t aw=(width+63u)&~63u, ah=(height+15u)&~15u;
    if((aw-width)>62u || (ah-height)>14u) return -1;
    if(qp<1u) qp=1u; if(qp>51u) qp=51u;
    if(_h265_enc[inst].open) bsp_amdgpu_vcn_h265_enc_close(inst);
    vcn_bzero((volatile uint8_t*)&_h265_enc[inst],sizeof(_h265_enc[inst]));
    struct vcn_h265_enc_ctx *e=&_h265_enc[inst];
    e->st=&_vcn[inst]; e->inst=inst; e->width=width; e->height=height;
    e->aligned_w=aw; e->aligned_h=ah; e->qp=qp;
    e->ten_bit=(flags & BSP_VCN_H265_ENC_FLAG_10BIT)?1:0;
    if(e->ten_bit) {
        e->pitch_luma=(width+127u)&~127u;
        e->pitch_uv=((width/2u)+63u)&~63u;
        e->in_luma_bytes=e->pitch_luma*2u*height;
        e->surf_bytes=e->in_luma_bytes + e->pitch_uv*2u*height;
    } else {
        e->pitch_luma=(width+255u)&~255u;
        e->pitch_uv=((width/2u)+127u)&~127u;
        e->in_luma_bytes=e->pitch_luma*height;
        e->surf_bytes=(e->pitch_luma+e->pitch_uv)*height;
    }
    uint32_t daw=(width+63u)&~63u, dah=(height+63u)&~63u;
    if(daw<aw) daw=aw; if(dah<ah) dah=ah;
    e->dpb_pitch=(daw+255u)&~255u;
    e->dpb_aligned_h=dah>256u?dah:256u;
    uint32_t luma_pre=(e->dpb_pitch*e->dpb_aligned_h+255u)&~255u;
    uint32_t chroma_pre=(luma_pre/2u+255u)&~255u;
    if(e->ten_bit) { e->luma_size=luma_pre*2u; e->chroma_size=chroma_pre*2u; }
    else { e->luma_size=luma_pre; e->chroma_size=chroma_pre; }
    e->dpb_slots=2;
    e->dpb_bytes=e->dpb_slots*(e->luma_size+e->chroma_size);
    uint32_t off=0;
    e->si_off=off; off+=H265_ENC_SI_BYTES;
    e->fb_off=off; off+=H265_ENC_FB_BYTES;
    e->ib_off=off; off+=H265_ENC_IB_BYTES;
    e->fence_off=off; off+=H265_ENC_FENCE;
    e->bs_bytes=width*height;
    if(e->bs_bytes<0x100000u) e->bs_bytes=0x100000u;
    e->bs_bytes=(e->bs_bytes+4095u)&~4095u;
    e->bs_off=off; off+=e->bs_bytes;
    e->in_off=off; off+=(e->surf_bytes+4095u)&~4095u;
    e->dpb_off=off; off+=e->dpb_bytes;
    if(vcn_pool_create(&e->pool,off)!=0) { printf("h265 enc: pool fail %x\n",(unsigned)off); return -1; }
    e->pool_ready=1;
    vcn_pool_zero(&e->pool,e->si_off,H265_ENC_SI_BYTES);
    vcn_pool_zero(&e->pool,e->fb_off,H265_ENC_FB_BYTES);
    vcn_pool_zero(&e->pool,e->bs_off,e->bs_bytes);
    vcn_pool_zero(&e->pool,e->in_off,e->surf_bytes);
    vcn_pool_zero(&e->pool,e->dpb_off,e->dpb_bytes);
    uint8_t hdr[1024]; vcn_bzero((volatile uint8_t*)hdr,sizeof(hdr));
    int hlen=enc_write_hevc_headers(hdr,sizeof(hdr),width,height,aw,ah,e->ten_bit);
    if(hlen<=0 || hlen>512) { vcn_pool_destroy(&e->pool); return -1; }
    e->headers_len=(uint32_t)hlen;
    e->bs_offset=(e->headers_len+15u)&~15u;
    vcn_pool_copy_in(&e->pool,e->bs_off,hdr,e->headers_len);
    e->task_id=0; e->seq=0; e->frame_idx=0; e->poc_seq=0; e->cur_slot=0; e->ref_slot=0;
    if(h265_enc_session_begin(e)!=0) { printf("h265 enc: session init fail\n"); vcn_pool_destroy(&e->pool); return -1; }
    e->hw_ready=1; e->open=1;
    printf("h265 enc: open %ux%u qp=%u bd=%u aligned=%ux%u pitch=%u/%u dpb=%x bs=%x hdr=%u\n",
        (unsigned)width,(unsigned)height,(unsigned)qp,(unsigned)(e->ten_bit?10:8),(unsigned)aw,(unsigned)ah,
        (unsigned)e->pitch_luma,(unsigned)e->pitch_uv,(unsigned)e->dpb_bytes,
        (unsigned)e->bs_bytes,(unsigned)e->headers_len);
    return 0;
}

static void h265_enc_slice_template(struct enc_writer *w, struct vcn_h265_enc_ctx *e, int is_idr, uint32_t poc_lsb) {
    uint32_t tpl[16]; uint32_t insts[16]; uint32_t nbits[16];
    for(int i=0;i<16;i++){tpl[i]=0;insts[i]=0;nbits[i]=0;}
    uint32_t nal_type=is_idr?20u:1u;
    uint32_t hdr=(nal_type<<9)|1u;
    tpl[0]=hdr<<16;
    tpl[1]=is_idr?0x40000000u:0x80000000u;
    uint8_t sb[8]; memset(sb,0,sizeof(sb));
    struct enc_bitw b; memset(&b,0,sizeof(b)); b.bytes=sb;
    ebw_ue(&b,is_idr?2u:1u); /* slice_type I=2 P=1 */
    if(!is_idr) {
        ebw_bits(&b,poc_lsb&0xffu,8);
        ebw_bits(&b,0,1); /* short_term_ref_pic_set_sps_flag explicit */
        ebw_ue(&b,1); /* num_negative_pics */
        ebw_ue(&b,0); /* num_positive_pics */
        ebw_ue(&b,0); /* delta_poc_s0_minus1 */
        ebw_bits(&b,1,1); /* used_by_curr_pic_s0_flag */
        ebw_bits(&b,0,1); /* num_ref_idx_active_override_flag */
        ebw_bits(&b,0,1); /* cabac_init_flag */
        ebw_ue(&b,0); /* five_minus_max_num_merge_cand=0 */
    }
    uint32_t seg3bits=b.bits_total;
    tpl[2]=((uint32_t)sb[0]<<24)|((uint32_t)sb[1]<<16)|((uint32_t)sb[2]<<8)|(uint32_t)sb[3];
    tpl[3]=0x80000000u; /* loop_filter_across_slices */
    insts[0]=1; nbits[0]=16; /* COPY */
    insts[1]=0x00010001u; nbits[1]=0; /* FIRST_SLICE */
    insts[2]=1; nbits[2]=is_idr?2:1; /* COPY no_output/pps_id */
    insts[3]=0x00010002u; nbits[3]=0; /* SLICE_SEGMENT */
    insts[4]=0x00010000u; nbits[4]=0; /* DEPENDENT_SLICE_END */
    insts[5]=1; nbits[5]=seg3bits; /* COPY slice_type/RPS/etc */
    insts[6]=0x00010003u; nbits[6]=0; /* SLICE_QP_DELTA */
    insts[7]=1; nbits[7]=1; /* COPY loop filter flag */
    insts[8]=0; nbits[8]=0; /* END */
    uint32_t pos=enc_begin(w,0xbu);
    for(int i=0;i<16;i++) enc_put32(w,tpl[i]);
    for(int i=0;i<16;i++){ enc_put32(w,insts[i]); enc_put32(w,nbits[i]); }
    enc_end(w,pos);
}

int32_t bsp_amdgpu_vcn_h265_enc_frame(uint32_t inst, const uint8_t *nv12, uint32_t in_cap,
        uint8_t *out, uint32_t out_cap, uint32_t *out_size, int force_idr) {
    if(inst>=2u || !_h265_enc[inst].open || _h265_enc[inst].inst!=inst) return -1;
    struct vcn_h265_enc_ctx *e=&_h265_enc[inst];
    struct vcn_pool *p=&e->pool;
    uint32_t need_in=e->ten_bit ? 3u*e->width*e->height : (e->width*e->height + e->width*(e->height/2u));
    struct timespec c0,c1,c2;
    clock_gettime(CLOCK_MONOTONIC,&c0);
    if(nv12) {
        if(in_cap<need_in) return -1;
        if(e->ten_bit) {
            for(uint32_t r=0;r<e->height;r++)
                vcn_pool_copy_in(p,e->in_off+r*e->pitch_luma*2u,nv12+r*e->width*2u,e->width*2u);
            const uint8_t *uvsrc=nv12+e->width*2u*e->height;
            for(uint32_t r=0;r<e->height/2u;r++)
                vcn_pool_copy_in(p,e->in_off+e->in_luma_bytes+r*(e->pitch_uv*4u),uvsrc+r*e->width*2u,e->width*2u);
        } else {
            for(uint32_t r=0;r<e->height;r++)
                vcn_pool_copy_in(p,e->in_off+r*e->pitch_luma,nv12+r*e->width,e->width);
            const uint8_t *uvsrc=nv12+e->width*e->height;
            for(uint32_t r=0;r<e->height/2u;r++)
                vcn_pool_copy_in(p,e->in_off+e->in_luma_bytes+r*(e->pitch_uv*2u),uvsrc+r*e->width,e->width);
        }
    }
    clock_gettime(CLOCK_MONOTONIC,&c1);
    e->total_copy_us += (uint64_t)((c1.tv_sec-c0.tv_sec)*1000000 + (c1.tv_nsec-c0.tv_nsec)/1000);
    vcn_pool_zero(p,e->fb_off,H265_ENC_FB_BYTES);
    int is_idr=(e->frame_idx==0 || force_idr)?1:0;
    uint32_t ref_slot=e->ref_slot, cur_slot=1u-e->ref_slot;
    uint32_t poc_lsb;
    if(is_idr) { cur_slot=0; ref_slot=0xffffffffu; e->poc_seq=0; poc_lsb=0; }
    else { poc_lsb=e->poc_seq & 0xffu; }
    uint32_t box_avail=e->bs_bytes-e->bs_offset;
    uint32_t *ib=(uint32_t*)(void*)vcn_pool_ptr(p,e->ib_off);
    struct enc_writer w; w.buf=(uint8_t*)(void*)ib; w.cdw=8; w.total_task=0;
    uint64_t si_gva=p->gva+e->si_off;
    uint64_t fb_gva=p->gva+e->fb_off;
    uint64_t dpb_gva=p->gva+e->dpb_off;
    uint64_t bs_gva=p->gva+e->bs_off;
    uint64_t in_gva=p->gva+e->in_off;
    uint32_t pos=enc_begin(&w,0x1);
    enc_put32(&w,ENC_VER); enc_addr(&w,si_gva); enc_put32(&w,0); enc_end(&w,pos);
    w.total_task=0;
    e->task_id++;
    pos=enc_begin(&w,0x2); uint32_t *task_ptr=&ib[w.cdw]; enc_put32(&w,0);
    enc_put32(&w,e->task_id); enc_put32(&w,1); enc_end(&w,pos);
    pos=enc_begin(&w,0x5); enc_put32(&w,0); enc_end(&w,pos);
    h265_enc_slice_template(&w,e,is_idr,poc_lsb);
    pos=enc_begin(&w,0xfu);
    enc_put32(&w,is_idr?2u:1u);
    enc_put32(&w,box_avail);
    enc_addr(&w,in_gva); enc_addr(&w,in_gva+e->in_luma_bytes);
    enc_put32(&w,e->pitch_luma); enc_put32(&w,e->pitch_uv); enc_put32(&w,0);
    enc_put32(&w,is_idr?0xffffffffu:ref_slot);
    enc_put32(&w,is_idr?0u:cur_slot);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x11u);
    enc_addr(&w,dpb_gva);
    enc_put32(&w,e->ten_bit?0x10000000u:2u); /* rec swizzle */
    enc_put32(&w,e->dpb_pitch); enc_put32(&w,e->dpb_pitch);
    enc_put32(&w,e->dpb_slots);
    for(uint32_t i=0;i<34;i++) {
        uint32_t lo=0,ch=0;
        if(i<e->dpb_slots) { lo=i*(e->luma_size+e->chroma_size); ch=lo+e->luma_size; }
        enc_put32(&w,lo); enc_put32(&w,ch); enc_put32(&w,0); enc_put32(&w,0);
    }
    enc_put32(&w,e->dpb_pitch); enc_put32(&w,e->dpb_pitch);
    for(uint32_t i=0;i<34;i++){ enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); }
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x12u); enc_put32(&w,0); enc_addr(&w,bs_gva); enc_put32(&w,e->bs_bytes); enc_put32(&w,e->bs_offset); enc_end(&w,pos);
    pos=enc_begin(&w,0x15u); enc_put32(&w,0); enc_addr(&w,fb_gva); enc_put32(&w,16); enc_put32(&w,40); enc_end(&w,pos);
    pos=enc_begin(&w,0x10u); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x14u); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x0cu);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0);
    enc_put32(&w,(uint32_t)e->ten_bit); enc_put32(&w,(uint32_t)e->ten_bit);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x0du);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,(uint32_t)e->ten_bit);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x01000006u); enc_end(&w,pos);
    pos=enc_begin(&w,0x01000003u); enc_end(&w,pos);
    *task_ptr=w.total_task;
    enc_sq_finalize(ib,w.cdw);
    __sync_synchronize();
    clock_gettime(CLOCK_MONOTONIC,&c1);
    if(vcn_ring_submit_raw(e->st,p,e->ib_off,w.cdw,e->fence_off,++e->seq)!=0) return -1;
    clock_gettime(CLOCK_MONOTONIC,&c2);
    e->total_hw_us += (uint64_t)((c2.tv_sec-c1.tv_sec)*1000000 + (c2.tv_nsec-c1.tv_nsec)/1000);
    volatile uint32_t *fbp=(volatile uint32_t*)vcn_pool_ptr(p,e->fb_off);
    uint32_t slice_size=(fbp[1] && fbp[6]>=fbp[8])?(fbp[6]-fbp[8]):0;
    if(!fbp[1] || slice_size==0) return -2;
    uint32_t total=(is_idr?e->headers_len:0u)+slice_size;
    if(out_size) *out_size=total;
    if(out) {
        if(out_cap<total) return -3;
        struct timespec o0,o1; clock_gettime(CLOCK_MONOTONIC,&o0);
        uint32_t oo=0;
        if(is_idr) { vcn_pool_copy_out(p,e->bs_off,out,e->headers_len); oo=e->headers_len; }
        vcn_pool_copy_out(p,e->bs_off+e->bs_offset,out+oo,slice_size);
        clock_gettime(CLOCK_MONOTONIC,&o1);
        e->total_out_us += (uint64_t)((o1.tv_sec-o0.tv_sec)*1000000 + (o1.tv_nsec-o0.tv_nsec)/1000);
    }
    e->cur_slot=cur_slot; e->ref_slot=cur_slot;
    e->poc_seq++;
    e->frame_idx++;
    return 0;
}

int32_t bsp_amdgpu_vcn_h265_enc_close(uint32_t inst) {
    if(inst>=2u || !_h265_enc[inst].open || _h265_enc[inst].inst!=inst) return -1;
    struct vcn_h265_enc_ctx *e=&_h265_enc[inst];
    struct vcn_pool *p=&e->pool;
    uint32_t *ib=(uint32_t*)(void*)vcn_pool_ptr(p,e->ib_off);
    struct enc_writer w; w.buf=(uint8_t*)(void*)ib; w.cdw=8; w.total_task=0;
    uint64_t si_gva=p->gva+e->si_off;
    uint32_t pos=enc_begin(&w,0x1); enc_put32(&w,ENC_VER); enc_addr(&w,si_gva); enc_put32(&w,0); enc_end(&w,pos);
    w.total_task=0;
    e->task_id++;
    pos=enc_begin(&w,0x2); uint32_t *task_ptr=&ib[w.cdw]; enc_put32(&w,0); enc_put32(&w,e->task_id); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x01000002u); enc_end(&w,pos);
    *task_ptr=w.total_task;
    enc_sq_finalize(ib,w.cdw);
    int cr=vcn_ring_submit_raw(e->st,p,e->ib_off,w.cdw,e->fence_off,++e->seq);
    if(cr) printf("h265 enc: close timeout\n");
    usleep(2000);
    volatile uint8_t *sh=e->st->vcpu + e->st->fw_shared_off;
    put32(sh,17,get32(sh,17)|2u);
    int w1=0,w2=0;
    for(int i=0;i<2000;i++){ if((vcn_rreg(e->st,0x2u)&3u)==1u){w1=1;break;} usleep(100); }
    for(int i=0;i<2000;i++){ if(vcn_rreg(e->st,0xacu)==vcn_rreg(e->st,0xadu)){w2=1;break;} usleep(100); }
    uint32_t pwr=vcn_rreg(e->st,0x2u);
    vcn_wreg(e->st,0x2u,pwr&~4u);
    (void)vcn_rreg(e->st,0x143u);
    vcn_smu_power_down_inst(inst);
    usleep(5000);
    uint64_t hw=e->total_hw_us, cpy=e->total_copy_us, outt=e->total_out_us;
    uint32_t frames=e->frame_idx;
    vcn_pool_destroy(p);
    vcn_bzero((volatile uint8_t*)e,sizeof(*e));
    if(frames) printf("h265 enc: close frames=%u hw_avg=%llu copy_avg=%llu out_avg=%llu w=%d/%d cr=%d\n",
        (unsigned)frames,(unsigned long long)(hw/frames),(unsigned long long)(cpy/frames),
        (unsigned long long)(outt/frames),w1,w2,cr);
    return 0;
}


/* ---------------- AV1 hardware encoder ---------------- */
#define AV1_ENC_SI_BYTES       0x20000u
#define AV1_ENC_FB_BYTES       0x2000u
#define AV1_ENC_BS_BYTES       0x400000u
#define AV1_ENC_IB_BYTES       0x20000u
#define AV1_ENC_FENCE_BYTES    0x1000u
#define AV1_ENC_CDF_BYTES      VCN_ENC_AV1_DEFAULT_CDF_SIZE
#define AV1_ENC_CDF_FRAME_BYTES 22528u
#define AV1_ENC_CDEF_CTX_BYTES 1536u
#define AV1_ENC_SDB_BYTES      947200u

struct vcn_av1_enc_ctx {
    int open;
    struct vcn_state *st;
    uint32_t inst,width,height,aligned_w,aligned_h,qp;
    uint32_t pitch_luma,pitch_uv,surf_bytes,in_luma_bytes;
    uint32_t dpb_pitch,dpb_aligned_h,luma_size,chroma_size,dpb_slots,dpb_bytes;
    uint32_t sdb_off,si_off,fb_off,ib_off,fence_off,bs_off,in_off,dpb_off,cdf_off;
    uint32_t bs_bytes,headers_len,bs_offset;
    uint32_t ten_bit,bpp;
    uint32_t seq,task_id,frame_idx;
    uint8_t seq_obu[64];
    uint64_t total_hw_us,total_copy_us,total_out_us;
    struct vcn_pool pool;
    int pool_ready,hw_ready;
};
static struct vcn_av1_enc_ctx _av1_enc[2];

static uint32_t av1_enc_value_bits(uint32_t value) {
    uint32_t i=1;
    while(value>1) { i++; value>>=1; }
    return i;
}
static void av1_enc_leb128(uint8_t *buf,uint32_t value,uint32_t fixed) {
    uint32_t i=0;
    do {
        uint8_t byte=value&0x7fu;
        value>>=7;
        if(value || i+1u<fixed) byte|=0x80u;
        buf[i++]=byte;
    } while(value && i<fixed);
    while(i<fixed) buf[i++]=0;
}
static int av1_enc_write_sequence(uint8_t *out,uint32_t cap,uint32_t width,uint32_t height,uint32_t ten_bit) {
    static const uint8_t seq_256_8[] = {
        0x0au,0x0bu,0x00u,0x00u,0x00u,0x04u,0x43u,0xfdu,
        0xfeu,0x01u,0x0eu,0x00u,0x20u
    };
    static const uint8_t seq_256_10[] = {
        0x0au,0x0bu,0x00u,0x00u,0x00u,0x04u,0x43u,0xfdu,
        0xfeu,0x01u,0x0eu,0x20u,0x20u
    };
    struct enc_bitw b;
    uint8_t rbsp[256];
    uint32_t wb,hb;
    if(cap<128) return -1;
    if(width==256u && height==256u) {
        const uint8_t *seq=ten_bit?seq_256_10:seq_256_8;
        if(cap<sizeof(seq_256_8)) return -1;
        memcpy(out,seq,sizeof(seq_256_8));
        return (int)sizeof(seq_256_8);
    }
    memset(rbsp,0,sizeof(rbsp));
    memset(&b,0,sizeof(b)); b.bytes=rbsp;
    /* temporal delimiter is not part of sequence OBU. */
    /* obu header: sequence header, has_size. */
    ebw_bits(&b,0x0au,8);
    /* one-byte LEB128 placeholder for obu_size. */
    uint32_t size_pos=b.bits_total/8u;
    ebw_bits(&b,0,8);
    ebw_bits(&b,0,3); /* seq_profile MAIN */
    ebw_bits(&b,0,1); /* still_picture */
    ebw_bits(&b,0,1); /* reduced_still_picture_header */
    ebw_bits(&b,0,1); /* timing_info_present */
    ebw_bits(&b,0,1); /* initial_display_delay_present */
    ebw_bits(&b,0,5); /* operating_points_cnt_minus_1 */
    ebw_bits(&b,0,12); /* operating_point_idc[0] */
    ebw_bits(&b,0,5); /* seq_level_idx[0] */
    wb=av1_enc_value_bits(width); hb=av1_enc_value_bits(height);
    ebw_bits(&b,wb-1u,4);
    ebw_bits(&b,hb-1u,4);
    ebw_bits(&b,width-1u,(int)wb);
    ebw_bits(&b,height-1u,(int)hb);
    ebw_bits(&b,0,1); /* frame_id_numbers_present */
    ebw_bits(&b,0,1); /* use_128x128_superblock */
    ebw_bits(&b,0,1); /* enable_filter_intra */
    ebw_bits(&b,0,1); /* enable_intra_edge_filter */
    ebw_bits(&b,0,1); /* enable_interintra_compound */
    ebw_bits(&b,0,1); /* enable_masked_compound */
    ebw_bits(&b,0,1); /* enable_warped_motion */
    ebw_bits(&b,0,1); /* enable_dual_filter */
    ebw_bits(&b,1,1); /* enable_order_hint */
    ebw_bits(&b,0,1); /* enable_jnt_comp */
    ebw_bits(&b,0,1); /* enable_ref_frame_mvs */
    ebw_bits(&b,0,1); /* seq_choose_screen_content_tools */
    ebw_bits(&b,0,1); /* seq_force_screen_content_tools */
    ebw_bits(&b,7,3); /* order_hint_bits_minus_1 */
    ebw_bits(&b,0,1); /* enable_superres */
    ebw_bits(&b,0,1); /* enable_cdef */
    ebw_bits(&b,0,1); /* enable_restoration */
    ebw_bits(&b,ten_bit?1u:0u,1); /* high_bitdepth */
    ebw_bits(&b,0,1); /* mono_chrome */
    ebw_bits(&b,0,1); /* color_description_present */
    ebw_bits(&b,0,1); /* color_range */
    ebw_bits(&b,0,2); /* chroma_sample_position */
    ebw_bits(&b,0,1); /* separate_uv_delta_q */
    ebw_bits(&b,0,1); /* film_grain_params_present */
    ebw_bits(&b,1,1); /* trailing one */
    while((b.bits_total&7u)!=0) { ebw_bits(&b,0,1); }
    uint32_t bytes=(b.bits_total+7u)/8u;
    uint32_t obu_size=bytes-size_pos-1u;
    av1_enc_leb128(rbsp+size_pos,obu_size,1);
    if(bytes>cap) return -1;
    memcpy(out,rbsp,bytes);
    return (int)bytes;
}
struct av1_ibw {
    struct enc_writer *w;
    uint32_t *copy;
    uint32_t bits;
    uint32_t pos;
    uint8_t bytes[512];
};
static void av1_ib_bits(struct av1_ibw *x,uint32_t v,int n) {
    for(int i=n-1;i>=0;i--) {
        uint32_t bit=(v>>i)&1u;
        uint32_t pos=x->pos;
        if((pos&7u)==0) x->bytes[pos/8u]=0;
        if(bit) x->bytes[pos/8u] |= (uint8_t)(1u<<(7-(pos&7u)));
        x->pos++;
        x->bits++;
    }
}
static void av1_ib_flush_header(struct av1_ibw *x) {
    while((x->pos&7u)!=0) {
        x->bytes[x->pos/8u] &= (uint8_t)~(1u<<(7-(x->pos&7u)));
        x->pos++;
    }
}
static void av1_ib_copy_finish(struct av1_ibw *x) {
    if(!x->copy) return;
    uint32_t bytes=(x->pos+7u)/8u;
    uint32_t dw=(x->bits+31u)/32u;
    x->copy[0]=dw*4u+12u;
    x->copy[2]=x->bits;
    for(uint32_t i=0;i<dw;i++) {
        uint32_t v=0;
        for(uint32_t j=0;j<4u;j++) {
            uint32_t off=i*4u+j;
            if(off<bytes) v |= (uint32_t)x->bytes[off]<<(24u-8u*j);
        }
        enc_put32(x->w,v);
    }
    x->copy=NULL; x->bits=0; x->pos=0;
}
static void av1_ib_instruction(struct av1_ibw *x,uint32_t type,uint32_t obu_start_type) {
    av1_ib_flush_header(x);
    av1_ib_copy_finish(x);
    x->copy=(uint32_t*)(void*)x->w->buf + x->w->cdw;
    enc_put32(x->w,0);
    enc_put32(x->w,type);
    if(type==1u) {
        enc_put32(x->w,0);
    } else {
        x->copy[0]=8u;
        if(type==2u) { x->copy[0]=12u; enc_put32(x->w,obu_start_type); }
        x->copy=NULL;
    }
    x->bits=0; x->pos=0;
    memset(x->bytes,0,sizeof(x->bytes));
}
static void av1_emit_frame_instructions(struct enc_writer *w,uint32_t width,uint32_t height,uint32_t qp,int key,int show_frame,uint32_t order_hint,uint32_t refresh_flags,uint32_t ref_slot) {
    struct av1_ibw x;
    memset(&x,0,sizeof(x)); x.w=w;
    uint32_t cmd=enc_begin(w,0x300002u);
    (void)width; (void)height; (void)qp;
    av1_ib_instruction(&x,2u,2u); /* OBU_START FRAME_HEADER */
    av1_ib_instruction(&x,1u,0u); /* COPY OBU header */
    av1_ib_bits(&x,0x1au,8);
    av1_ib_instruction(&x,3u,0u); /* OBU_SIZE */
    av1_ib_instruction(&x,1u,0u); /* COPY uncompressed header prefix */
    av1_ib_bits(&x,0,1); /* show_existing_frame */
    if(key) {
        av1_ib_bits(&x,0,2); /* frame_type KEY */
        av1_ib_bits(&x,show_frame?1u:0u,1);
        av1_ib_bits(&x,0,1); /* disable_cdf_update */
        av1_ib_bits(&x,0,1); /* frame_size_override_flag */
        av1_ib_bits(&x,order_hint&0xffu,8);
        av1_ib_bits(&x,0,1); /* render_and_frame_size_different */
        av1_ib_bits(&x,0,1); /* disable_frame_end_update_cdf */
    } else {
        av1_ib_bits(&x,1,2); /* frame_type INTER */
        av1_ib_bits(&x,show_frame?1u:0u,1);
        av1_ib_bits(&x,0,1); /* error_resilient_mode */
        av1_ib_bits(&x,0,1); /* disable_cdf_update */
        av1_ib_bits(&x,0,1); /* frame_size_override_flag */
        av1_ib_bits(&x,order_hint&0xffu,8);
        av1_ib_bits(&x,ref_slot,3); /* primary_ref_frame */
        av1_ib_bits(&x,refresh_flags&0xffu,8);
        av1_ib_bits(&x,0,1); /* frame_refs_short_signaling */
        for(int i=0;i<7;i++) av1_ib_bits(&x,ref_slot,3); /* ref_frame_idx */
        av1_ib_bits(&x,0,1); /* render_and_frame_size_different */
        av1_ib_instruction(&x,5u,0u); /* ALLOW_HIGH_PRECISION_MV */
        av1_ib_instruction(&x,7u,0u); /* READ_INTERPOLATION_FILTER */
        av1_ib_instruction(&x,1u,0u); /* COPY motion and frame-end CDF */
        av1_ib_bits(&x,0,1); /* is_motion_mode_switchable */
        av1_ib_bits(&x,0,1); /* disable_frame_end_update_cdf */
    }
    av1_ib_instruction(&x,0x00000009u,0u); /* TILE_INFO */
    av1_ib_instruction(&x,0x0000000au,0u); /* QUANTIZATION */
    av1_ib_instruction(&x,1u,0u); /* COPY segmentation_enabled */
    av1_ib_bits(&x,0,1);
    av1_ib_instruction(&x,0x0000000bu,0u); /* DELTA_Q */
    av1_ib_instruction(&x,0x00000006u,0u); /* DELTA_LF */
    av1_ib_instruction(&x,0x00000008u,0u); /* LOOP_FILTER */
    av1_ib_instruction(&x,0x0000000cu,0u); /* CDEF */
    av1_ib_instruction(&x,0x0000000du,0u); /* READ_TX_MODE */
    av1_ib_instruction(&x,1u,0u); /* COPY tx mode suffix */
    av1_ib_bits(&x,0,1);
    if(!key) av1_ib_bits(&x,0,8); /* reference_select, reduced_tx_set, is_global[7] */
    av1_ib_instruction(&x,4u,0u); /* OBU_END frame header */
    av1_ib_instruction(&x,2u,3u); /* OBU_START TILE_GROUP */
    av1_ib_instruction(&x,1u,0u); /* COPY tile-group OBU header */
    av1_ib_bits(&x,0x22u,8);
    av1_ib_instruction(&x,3u,0u); /* OBU_SIZE */
    av1_ib_instruction(&x,0x0000000eu,0u); /* TILE_GROUP_OBU */
    av1_ib_instruction(&x,4u,0u); /* OBU_END tile group */
    av1_ib_instruction(&x,0u,0u); /* END */
    enc_end(w,cmd);
}

static int av1_enc_write_leb(uint8_t *out,uint32_t value) {
    int n=0;
    do {
        uint8_t b=value&0x7fu;
        value>>=7;
        if(value)b|=0x80u;
        out[n++]=b;
    } while(value);
    return n;
}
static int av1_enc_write_frame_header(uint8_t *out,uint32_t cap,int key,uint32_t qp,uint32_t order,uint32_t refresh) {
    struct enc_bitw b;
    uint8_t rbsp[128];
    uint32_t bytes;
    if(cap<64)return -1;
    memset(rbsp,0,sizeof(rbsp));
    memset(&b,0,sizeof(b)); b.bytes=rbsp;
    ebw_bits(&b,0,1);
    ebw_bits(&b,key?0u:1u,2);
    ebw_bits(&b,1,1);
    if(!key)ebw_bits(&b,0,1);
    ebw_bits(&b,0,1);
    ebw_bits(&b,0,1);
    ebw_bits(&b,order&0xffu,8);
    if(!key) {
        ebw_bits(&b,0,3);
        ebw_bits(&b,refresh&0xffu,8);
        ebw_bits(&b,0,1);
        for(int i=0;i<7;i++)ebw_bits(&b,0,3);
    }
    ebw_bits(&b,0,1);
    if(!key) {
        ebw_bits(&b,0,1);
        ebw_bits(&b,0,1);
        ebw_bits(&b,0,2);
        ebw_bits(&b,0,1);
    }
    ebw_bits(&b,0,1);
    ebw_bits(&b,1,1);
    ebw_bits(&b,0,1);
    ebw_bits(&b,0,1);
    ebw_bits(&b,qp&0xffu,8);
    for(int i=0;i<3;i++)ebw_bits(&b,0,1);
    ebw_bits(&b,0,1);
    ebw_bits(&b,0,1);
    ebw_bits(&b,0,1);
    ebw_bits(&b,1,6);
    ebw_bits(&b,1,6);
    ebw_bits(&b,1,6);
    ebw_bits(&b,1,6);
    ebw_bits(&b,0,3);
    ebw_bits(&b,0,1);
    ebw_bits(&b,0,1);
    if(!key)ebw_bits(&b,0,1);
    ebw_bits(&b,0,1);
    if(!key)for(int i=0;i<7;i++)ebw_bits(&b,0,1);
    ebw_bits(&b,1,1);
    while((b.bits_total&7u)!=0)ebw_bits(&b,0,1);
    bytes=(b.bits_total+7u)/8u;
    if(bytes>cap)return -1;
    memcpy(out,rbsp,bytes);
    return (int)bytes;
}

static int av1_enc_session_begin(struct vcn_av1_enc_ctx *e) {
    struct vcn_pool *p=&e->pool;
    uint32_t *ib=(uint32_t*)(void*)vcn_pool_ptr(p,e->ib_off);
    struct enc_writer w; w.buf=(uint8_t*)(void*)ib; w.cdw=8; w.total_task=0;
    uint64_t si_gva=p->gva+e->si_off;
    uint32_t pos=enc_begin(&w,0x1);
    enc_put32(&w,ENC_VER); enc_addr(&w,si_gva); enc_put32(&w,0); enc_end(&w,pos);
    w.total_task=0;
    e->task_id++;
    pos=enc_begin(&w,0x2); uint32_t *task_ptr=&ib[w.cdw]; enc_put32(&w,0);
    enc_put32(&w,e->task_id); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x01000001u); enc_end(&w,pos);
    pos=enc_begin(&w,0x3);
    enc_put32(&w,2);
    enc_put32(&w,e->aligned_w); enc_put32(&w,e->aligned_h);
    enc_put32(&w,e->aligned_w-e->width); enc_put32(&w,e->aligned_h-e->height);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,0);
    enc_put32(&w,1); enc_put32(&w,0);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x4); enc_put32(&w,1); enc_put32(&w,1); enc_end(&w,pos);
    pos=enc_begin(&w,0x6); enc_put32(&w,0); enc_put32(&w,64); enc_end(&w,pos);
    pos=enc_begin(&w,0x18); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x5); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x7);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,30); enc_put32(&w,1);
    enc_put32(&w,20000000); enc_zeros(&w,3);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x5); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x1du);
    enc_put32(&w,88u); enc_put32(&w,0); enc_put32(&w,0);
    enc_put32(&w,1); enc_put32(&w,255);
    enc_put32(&w,1); enc_put32(&w,255);
    enc_put32(&w,1); enc_put32(&w,255);
    enc_zeros(&w,3);
    enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,1); enc_put32(&w,0);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x01000004u); enc_end(&w,pos);
    pos=enc_begin(&w,0x01000005u); enc_end(&w,pos);
    *task_ptr=w.total_task;
    enc_sq_finalize(ib,w.cdw);
    return vcn_ring_submit_raw(e->st,p,e->ib_off,w.cdw,e->fence_off,++e->seq);
}

int32_t bsp_amdgpu_vcn_av1_enc_open_ex(uint32_t inst,uint32_t width,uint32_t height,uint32_t qindex,uint32_t bit_depth) {
    if(inst>=2u || !_vcn[inst].inited) return -1;
    if(width==0 || height==0 || (width&1u) || (height&1u) || width>4096u || height>4096u) return -1;
    if(bit_depth!=8u && bit_depth!=10u) return -1;
    uint32_t aw=(width+63u)&~63u, ah=(height+15u)&~15u;
    if(qindex<1u) qindex=1u; if(qindex>255u) qindex=255u;
    if(_av1_enc[inst].open) bsp_amdgpu_vcn_av1_enc_close(inst);
    vcn_bzero((volatile uint8_t*)&_av1_enc[inst],sizeof(_av1_enc[inst]));
    struct vcn_av1_enc_ctx *e=&_av1_enc[inst];
    e->st=&_vcn[inst]; e->inst=inst; e->width=width; e->height=height;
    e->aligned_w=aw; e->aligned_h=ah; e->qp=qindex;
    e->ten_bit=(bit_depth==10u)?1u:0u; e->bpp=1u+e->ten_bit;
    e->pitch_luma=(width+255u)&~255u;
    e->pitch_uv=((width/2u)+127u)&~127u;
    e->in_luma_bytes=e->pitch_luma*height*e->bpp;
    e->surf_bytes=(e->pitch_luma+e->pitch_uv)*height*e->bpp;
    uint32_t daw=(width+63u)&~63u,dah=(height+63u)&~63u;
    if(daw<aw) daw=aw; if(dah<ah) dah=ah;
    e->dpb_pitch=(daw+255u)&~255u;
    e->dpb_aligned_h=dah>256u?dah:256u;
    e->luma_size=(e->dpb_pitch*e->dpb_aligned_h*e->bpp+255u)&~255u;
    e->chroma_size=(e->luma_size/2u+255u)&~255u;
    e->dpb_slots=2u;
    uint32_t rec_unit=e->luma_size+e->chroma_size+AV1_ENC_CDF_FRAME_BYTES+AV1_ENC_CDEF_CTX_BYTES;
    e->dpb_bytes=AV1_ENC_SDB_BYTES+e->dpb_slots*rec_unit;
    uint32_t off=0;
    e->si_off=off; off+=AV1_ENC_SI_BYTES;
    e->fb_off=off; off+=AV1_ENC_FB_BYTES;
    e->ib_off=off; off+=AV1_ENC_IB_BYTES;
    e->fence_off=off; off+=AV1_ENC_FENCE_BYTES;
    e->cdf_off=off; off=(off+AV1_ENC_CDF_BYTES+4095u)&~4095u;
    e->bs_bytes=4u*width*height;
    if(e->bs_bytes<0x40000u) e->bs_bytes=0x40000u;
    e->bs_bytes=(e->bs_bytes+4095u)&~4095u;
    e->bs_off=off; off+=e->bs_bytes;
    e->in_off=off; off+=(e->surf_bytes+4095u)&~4095u;
    e->dpb_off=off; off+=e->dpb_bytes;
    if(vcn_pool_create(&e->pool,off)!=0) { printf("av1 enc: pool fail %x\n",(unsigned)off); return -1; }
    e->pool_ready=1;
    vcn_pool_zero(&e->pool,e->si_off,AV1_ENC_SI_BYTES);
    vcn_pool_zero(&e->pool,e->fb_off,AV1_ENC_FB_BYTES);
    vcn_pool_zero(&e->pool,e->bs_off,e->bs_bytes);
    vcn_pool_zero(&e->pool,e->in_off,e->surf_bytes);
    vcn_pool_zero(&e->pool,e->dpb_off,e->dpb_bytes);
    vcn_pool_copy_in(&e->pool,e->cdf_off,(const uint8_t*)rvcn_av1_cdf_default_table,AV1_ENC_CDF_BYTES);
    uint8_t hdr[1024]; vcn_bzero((volatile uint8_t*)hdr,sizeof(hdr));
    int sl=av1_enc_write_sequence(hdr,sizeof(hdr),width,height,e->ten_bit);
    if(sl<=0 || sl>(int)sizeof(e->seq_obu)) { vcn_pool_destroy(&e->pool); return -1; }
    memcpy(e->seq_obu,hdr,(size_t)sl);
    e->headers_len=(uint32_t)sl;
    e->bs_offset=16u;
    hdr[0]=0x12u; hdr[1]=0u;
    memcpy(hdr+2,e->seq_obu,(size_t)sl);
    vcn_pool_copy_in(&e->pool,e->bs_off,hdr,(size_t)sl+2u);
    if(av1_enc_session_begin(e)!=0) { printf("av1 enc: session init fail\n"); vcn_pool_destroy(&e->pool); return -1; }
    e->hw_ready=1; e->open=1;
    printf("av1 enc: open %ux%u qindex=%u bitdepth=%u aligned=%ux%u pitch=%u/%u dpb=%x bs=%x hdr=%u\n",
        (unsigned)width,(unsigned)height,(unsigned)qindex,(unsigned)bit_depth,(unsigned)aw,(unsigned)ah,
        (unsigned)e->pitch_luma,(unsigned)e->pitch_uv,(unsigned)e->dpb_bytes,
        (unsigned)e->bs_bytes,(unsigned)e->headers_len);
    return 0;
}

int32_t bsp_amdgpu_vcn_av1_enc_open(uint32_t inst,uint32_t width,uint32_t height,uint32_t qindex) {
    return bsp_amdgpu_vcn_av1_enc_open_ex(inst,width,height,qindex,8u);
}

int32_t bsp_amdgpu_vcn_av1_enc_frame(uint32_t inst,const uint8_t *nv12,uint32_t in_cap,
        uint8_t *out,uint32_t out_cap,uint32_t *out_size,int force_key) {
    if(inst>=2u || !_av1_enc[inst].open || _av1_enc[inst].inst!=inst) return -1;
    struct vcn_av1_enc_ctx *e=&_av1_enc[inst];
    struct vcn_pool *p=&e->pool;
    uint32_t need_in=(e->width*e->height+e->width*(e->height/2u))*e->bpp;
    struct timespec c0,c1,c2;
    clock_gettime(CLOCK_MONOTONIC,&c0);
    if(nv12) {
        if(in_cap<need_in) return -1;
        uint32_t row_bytes=e->width*e->bpp;
        uint32_t luma_stride=e->pitch_luma*e->bpp;
        uint32_t uv_stride=e->pitch_uv*2u*e->bpp;
        const uint8_t *in=nv12;
        for(uint32_t r=0;r<e->height;r++)
            vcn_pool_copy_in(p,e->in_off+r*luma_stride,in+r*row_bytes,row_bytes);
        const uint8_t *uvsrc=in+(size_t)e->width*e->height*e->bpp;
        for(uint32_t r=0;r<e->height/2u;r++)
            vcn_pool_copy_in(p,e->in_off+e->in_luma_bytes+r*uv_stride,uvsrc+r*row_bytes,row_bytes);
    }
    clock_gettime(CLOCK_MONOTONIC,&c1);
    e->total_copy_us += (uint64_t)((c1.tv_sec-c0.tv_sec)*1000000+(c1.tv_nsec-c0.tv_nsec)/1000);
    uint8_t tu[16]; tu[0]=0x12u; tu[1]=0u;
    memcpy(tu+2,e->seq_obu,e->headers_len);
    vcn_pool_copy_in(p,e->bs_off,tu,e->headers_len+2u);
    vcn_pool_zero(p,e->fb_off,AV1_ENC_FB_BYTES);
    int key=(e->frame_idx==0 || force_key)?1:0;
    uint32_t box_avail=key ? (e->bs_bytes-e->bs_offset) : e->bs_bytes;
    uint32_t *ib=(uint32_t*)(void*)vcn_pool_ptr(p,e->ib_off);
    struct enc_writer w; w.buf=(uint8_t*)(void*)ib; w.cdw=8; w.total_task=0;
    uint64_t si_gva=p->gva+e->si_off, fb_gva=p->gva+e->fb_off, dpb_gva=p->gva+e->dpb_off;
    uint64_t bs_gva=p->gva+e->bs_off, in_gva=p->gva+e->in_off, cdf_gva=p->gva+e->cdf_off;
    uint32_t pos=enc_begin(&w,0x1);
    enc_put32(&w,ENC_VER); enc_addr(&w,si_gva); enc_put32(&w,0); enc_end(&w,pos);
    w.total_task=0;
    e->task_id++;
    pos=enc_begin(&w,0x2); uint32_t *task_ptr=&ib[w.cdw]; enc_put32(&w,0);
    enc_put32(&w,e->task_id); enc_put32(&w,1); enc_end(&w,pos);
    if(!key) {
        pos=enc_begin(&w,0x4); enc_put32(&w,1); enc_put32(&w,1); enc_end(&w,pos);
        pos=enc_begin(&w,0x5); enc_put32(&w,0); enc_end(&w,pos);
        pos=enc_begin(&w,0x1du);
        enc_put32(&w,88u); enc_put32(&w,e->qp); enc_put32(&w,e->qp);
        enc_put32(&w,1); enc_put32(&w,255);
        enc_put32(&w,1); enc_put32(&w,255);
        enc_put32(&w,1); enc_put32(&w,255);
        enc_zeros(&w,3);
        enc_put32(&w,0); enc_put32(&w,0); enc_put32(&w,1); enc_put32(&w,0);
        enc_end(&w,pos);
    }
    pos=enc_begin(&w,0x5); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x9); enc_zeros(&w,5); enc_end(&w,pos);
    pos=enc_begin(&w,0x300001u);
    enc_put32(&w,0); enc_put32(&w,0x10u); enc_put32(&w,0u);
    enc_put32(&w,0u); enc_put32(&w,0u); enc_put32(&w,1u);
    enc_put32(&w,0u); enc_put32(&w,0u);
    enc_put32(&w,0xffffffffu); enc_put32(&w,0xffffffffu);
    enc_end(&w,pos);
    uint32_t recon_idx=key?0u:((e->frame_idx&1u)?1u:0u);
    uint32_t ref_idx=key?0xffffffffu:(recon_idx?0u:1u);
    uint32_t av1_ref_slot = key ? 0u : ref_idx;
    uint32_t av1_refresh = key ? 0xffu : (av1_ref_slot ? 1u : 2u);
    av1_emit_frame_instructions(&w,e->width,e->height,e->qp,key,1,
        e->frame_idx & 0xffu,av1_refresh,av1_ref_slot);
    pos=enc_begin(&w,0xfu);
    enc_put32(&w,key?2u:1u);
    enc_put32(&w,box_avail);
    enc_addr(&w,in_gva); enc_addr(&w,in_gva+e->in_luma_bytes);
    enc_put32(&w,e->pitch_luma); enc_put32(&w,e->pitch_uv); enc_put32(&w,0);
    enc_put32(&w,ref_idx);
    enc_put32(&w,recon_idx);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x19u);
    enc_put32(&w,key?1u:0u);
    enc_put32(&w,(uint32_t)cdf_gva); enc_put32(&w,(uint32_t)(cdf_gva>>32));
    enc_end(&w,pos);
    pos=enc_begin(&w,0x11u);
    enc_addr(&w,dpb_gva);
    enc_put32(&w,e->ten_bit?0x10000000u:2u); /* swizzle mode */
    enc_put32(&w,e->dpb_pitch); enc_put32(&w,e->dpb_pitch);
    enc_put32(&w,key?1u:2u);
    uint32_t unit=e->luma_size+e->chroma_size+AV1_ENC_CDF_FRAME_BYTES+AV1_ENC_CDEF_CTX_BYTES;
    for(uint32_t i=0;i<34;i++) {
        uint32_t base=(i<e->dpb_slots)?i*unit+AV1_ENC_SDB_BYTES:0u;
        enc_put32(&w,base);
        enc_put32(&w,base+e->luma_size);
        enc_put32(&w,base+e->luma_size+e->chroma_size);
        enc_put32(&w,base+e->luma_size+e->chroma_size+AV1_ENC_CDF_FRAME_BYTES);
    }
    enc_put32(&w,e->dpb_pitch); enc_put32(&w,e->dpb_pitch);
    for(uint32_t i=0;i<34;i++) enc_zeros(&w,4);
    enc_zeros(&w,5);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x12u);
    enc_put32(&w,0); enc_addr(&w,bs_gva); enc_put32(&w,e->bs_bytes); enc_put32(&w,e->bs_offset);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x15u);
    enc_put32(&w,0); enc_addr(&w,fb_gva); enc_put32(&w,16); enc_put32(&w,40);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x10u); enc_zeros(&w,3); enc_end(&w,pos);
    pos=enc_begin(&w,0x14u); enc_zeros(&w,4); enc_end(&w,pos);
    pos=enc_begin(&w,0x0cu);
    enc_zeros(&w,5); enc_put32(&w,e->ten_bit); enc_put32(&w,e->ten_bit);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x0du);
    enc_zeros(&w,3); enc_put32(&w,e->ten_bit);
    enc_end(&w,pos);
    pos=enc_begin(&w,0x01000006u); enc_end(&w,pos);
    pos=enc_begin(&w,0x01000003u); enc_end(&w,pos);
    *task_ptr=w.total_task;
    enc_sq_finalize(ib,w.cdw);
    __sync_synchronize();
    clock_gettime(CLOCK_MONOTONIC,&c1);
    if(vcn_ring_submit_raw(e->st,p,e->ib_off,w.cdw,e->fence_off,++e->seq)!=0) return -1;
    clock_gettime(CLOCK_MONOTONIC,&c2);
    e->total_hw_us += (uint64_t)((c2.tv_sec-c1.tv_sec)*1000000+(c2.tv_nsec-c1.tv_nsec)/1000);
    volatile uint32_t *fbp=(volatile uint32_t*)vcn_pool_ptr(p,e->fb_off);
    uint32_t raw_start=e->bs_offset;
    uint32_t header_out=2u+e->headers_len;
    uint8_t raw_first=0;
    uint32_t raw_len=(fbp[1] && fbp[6]>fbp[8]) ? (fbp[6]-fbp[8]) : 0;
    if(raw_len) {
        for(uint32_t off=12u; off<=24u; off++) {
            uint8_t candidate=vcn_pool_get8(p,e->bs_off+off);
            if(candidate==0x1au || candidate==0x32u ||
               candidate==0x22u || candidate==0x2au) {
                raw_start=off; raw_first=candidate; break;
            }
        }
        if(raw_start==e->bs_offset) {
            raw_first=vcn_pool_get8(p,e->bs_off+e->bs_offset);
        }
        if(raw_start+raw_len>e->bs_bytes) raw_len=0;
    }
    if(raw_len && (raw_first==0x1au || raw_first==0x32u ||
                   raw_first==0x22u || raw_first==0x2au)) {
        uint32_t cpu_header=key ? (raw_start<e->headers_len+2u ? raw_start : e->headers_len+2u) : 2u;
        uint32_t total=cpu_header+raw_len;
        if(out_size) *out_size=total;
        if(out) {
            if(out_cap<total) return -3;
            struct timespec o0,o1; clock_gettime(CLOCK_MONOTONIC,&o0);
            vcn_pool_copy_out(p,e->bs_off,out,cpu_header);
            vcn_pool_copy_out(p,e->bs_off+raw_start,out+cpu_header,raw_len);
            clock_gettime(CLOCK_MONOTONIC,&o1);
            e->total_out_us += (uint64_t)((o1.tv_sec-o0.tv_sec)*1000000+(o1.tv_nsec-o0.tv_nsec)/1000);
        }
        e->frame_idx++;
        return 0;
    }
    uint32_t fallback_start=raw_start;
    uint32_t raw_size=raw_len;
    uint8_t fhdr[128];
    int fhlen=av1_enc_write_frame_header(fhdr,sizeof(fhdr),key,e->qp,e->frame_idx&0xffu,key?0xffu:1u);
    if(fhlen<0) return -4;
    uint8_t obu_size[3];
    int slen=av1_enc_write_leb(obu_size,(uint32_t)fhlen+raw_size);
    uint32_t total=header_out+1u+(uint32_t)slen+(uint32_t)fhlen+raw_size;
    if(!fbp[1] || raw_size==0 || total>e->bs_bytes) return -2;
    if(out_size) *out_size=total;
    if(out) {
        if(out_cap<total) return -3;
        struct timespec o0,o1; clock_gettime(CLOCK_MONOTONIC,&o0);
        uint32_t oo=0;
        out[oo++]=0x12u; out[oo++]=0u;
        memcpy(out+oo,e->seq_obu,e->headers_len); oo+=e->headers_len;
        out[oo++]=0x32u;
        memcpy(out+oo,obu_size,(size_t)slen); oo+=(uint32_t)slen;
        memcpy(out+oo,fhdr,(size_t)fhlen); oo+=(uint32_t)fhlen;
        vcn_pool_copy_out(p,e->bs_off+fallback_start,out+oo,raw_size);
        clock_gettime(CLOCK_MONOTONIC,&o1);
        e->total_out_us += (uint64_t)((o1.tv_sec-o0.tv_sec)*1000000+(o1.tv_nsec-o0.tv_nsec)/1000);
    }
    e->frame_idx++;
    return 0;
}

int32_t bsp_amdgpu_vcn_av1_enc_close(uint32_t inst) {
    if(inst>=2u || !_av1_enc[inst].open || _av1_enc[inst].inst!=inst) return -1;
    struct vcn_av1_enc_ctx *e=&_av1_enc[inst];
    struct vcn_pool *p=&e->pool;
    uint32_t *ib=(uint32_t*)(void*)vcn_pool_ptr(p,e->ib_off);
    struct enc_writer w; w.buf=(uint8_t*)(void*)ib; w.cdw=8; w.total_task=0;
    uint64_t si_gva=p->gva+e->si_off;
    uint32_t pos=enc_begin(&w,0x1);
    enc_put32(&w,ENC_VER); enc_addr(&w,si_gva); enc_put32(&w,0); enc_end(&w,pos);
    w.total_task=0;
    e->task_id++;
    pos=enc_begin(&w,0x2); uint32_t *task_ptr=&ib[w.cdw]; enc_put32(&w,0);
    enc_put32(&w,e->task_id); enc_put32(&w,0); enc_end(&w,pos);
    pos=enc_begin(&w,0x01000002u); enc_end(&w,pos);
    *task_ptr=w.total_task;
    enc_sq_finalize(ib,w.cdw);
    int cr=vcn_ring_submit_raw(e->st,p,e->ib_off,w.cdw,e->fence_off,++e->seq);
    if(cr) printf("av1 enc: close timeout\n");
    usleep(2000);
    volatile uint8_t *sh=e->st->vcpu + e->st->fw_shared_off;
    put32(sh,17,get32(sh,17)|2u);
    int w1=0,w2=0;
    for(int i=0;i<2000;i++){ if((vcn_rreg(e->st,0x2u)&3u)==1u){w1=1;break;} usleep(100); }
    for(int i=0;i<2000;i++){ if(vcn_rreg(e->st,0xacu)==vcn_rreg(e->st,0xadu)){w2=1;break;} usleep(100); }
    uint32_t pwr=vcn_rreg(e->st,0x2u);
    vcn_wreg(e->st,0x2u,pwr&~4u);
    (void)vcn_rreg(e->st,0x143u);
    vcn_smu_power_down_inst(inst);
    usleep(5000);
    uint64_t hw=e->total_hw_us,c=e->total_copy_us,o=e->total_out_us;
    uint32_t f=e->frame_idx;
    vcn_pool_destroy(p);
    vcn_bzero((volatile uint8_t*)e,sizeof(*e));
    if(f) printf("av1 enc: close frames=%u hw_avg=%llu copy_avg=%llu out_avg=%llu w=%d/%d cr=%d\n",
        (unsigned)f,(unsigned long long)(hw/f),(unsigned long long)(c/f),
        (unsigned long long)(o/f),w1,w2,cr);
    return 0;
}

int32_t bsp_amdgpu_vcn_encode_test(uint32_t inst) {
    if(inst>=2u || !_vcn[inst].inited) return -1;
    if(bsp_amdgpu_vcn_h264_enc_open(inst,256,256,26)!=0) return -1;
    static uint8_t frame_in[256*256*3/2];
    static uint8_t outbuf[100000];
    int outfd=open("/tmp/vcn/encp.h264",O_WRONLY|O_CREAT|O_TRUNC,0666);
    for(int fi=0;fi<3;fi++) {
        uint8_t yv=(uint8_t)(fi==0?100:(fi==1?140:60));
        uint8_t uvv=(uint8_t)(128+fi*20);
        for(int i=0;i<256*256;i++) frame_in[i]=yv;
        for(int i=0;i<256*256/2;i++) frame_in[256*256+i]=uvv;
        struct timespec t0,t1; clock_gettime(CLOCK_MONOTONIC,&t0);
        uint32_t sz=0;
        int r=bsp_amdgpu_vcn_h264_enc_frame(inst,frame_in,sizeof(frame_in),outbuf,sizeof(outbuf),&sz,0);
        clock_gettime(CLOCK_MONOTONIC,&t1);
        uint32_t us=(uint32_t)((t1.tv_sec-t0.tv_sec)*1000000+(t1.tv_nsec-t0.tv_nsec)/1000);
        printf("enc: frame=%d r=%d size=%u us=%u\n",fi,r,(unsigned)sz,(unsigned)us);
        if(r!=0) break;
        if(outfd>=0) (void)write(outfd,(const void*)outbuf,sz);
    }
    if(outfd>=0) close(outfd);
    bsp_amdgpu_vcn_h264_enc_close(inst);
    return 0;
}

int32_t bsp_amdgpu_vcn_decode_stream_test(uint32_t inst, const char *path) {
    if(inst >= 2u || !_vcn[inst].inited) return -1;
    struct vcn_state *st = &_vcn[inst];
    vcn_bzero((volatile uint8_t*)_h264_file,sizeof(_h264_file));
    uint32_t fsize=0;
    if(read_file_toc(path,(volatile uint8_t*)_h264_file,sizeof(_h264_file),&fsize)!=0 || fsize<4) {
        printf("amdgpu-vcn: stream read failed\n"); return -1;
    }
    printf("amdgpu-vcn: stream bytes=%u\n",(unsigned)fsize);
    vcn_bzero((volatile uint8_t*)&_h264_dec[inst],sizeof(_h264_dec[inst]));
    _h264_dec[inst].stream_handle=1;
    /* split NALs and decode access units */
    int au_start=-1, au_end=-1, has_vcl=0, pending_start=-1;
    struct vcn_h264_slice first_si; int first_slice_valid=0;
    uint32_t pos=0;
    /* find first start code */
    while(pos+3 < fsize) {
        int sc_len=0;
        if(_h264_file[pos]==0 && _h264_file[pos+1]==0 && _h264_file[pos+2]==1) sc_len=3;
        else if(pos+4<=fsize && _h264_file[pos]==0 && _h264_file[pos+1]==0 && _h264_file[pos+2]==0 && _h264_file[pos+3]==1) sc_len=4;
        if(!sc_len) { pos++; continue; }
        uint32_t nal_start=pos;
        uint32_t hdr=pos+sc_len;
        if(hdr>=fsize) break;
        int nal_ref=_h264_file[hdr]>>5;
        int nal_type=_h264_file[hdr]&0x1f;
        uint32_t nal_body=hdr+1;
        uint32_t next=nal_body;
        while(next+2 < fsize) {
            if(_h264_file[next]==0 && _h264_file[next+1]==0 && (_h264_file[next+2]==1 || (_h264_file[next+2]==0 && next+3<fsize && _h264_file[next+3]==1))) break;
            next++;
        }
        if(next+2>=fsize) next=fsize;
        uint32_t nal_end=next;
        uint32_t body_len=nal_end>nal_body?nal_end-nal_body:0;
        if(nal_type==7 || nal_type==8) {
            uint8_t rb[1024];
            int rb_len=vcn_nal_unescape(_h264_file+nal_body,body_len,rb,sizeof(rb));
            if(nal_type==7) vcn_h264_parse_sps(&_h264_dec[inst],rb,rb_len);
            else { uint32_t pid; vcn_h264_parse_pps(&_h264_dec[inst],rb,rb_len,&pid); }
        }
        if(nal_type==7||nal_type==8||nal_type==6||nal_type==9) {
            if(!has_vcl) { if(au_start<0) au_start=(int)nal_start; }
            else if(pending_start<0) pending_start=(int)nal_start;
        } else if(nal_type==1 || nal_type==5) {
            uint8_t rb[1024];
            int rb_len=vcn_nal_unescape(_h264_file+nal_body,body_len,rb,sizeof(rb));
            struct vcn_br fb={rb,(uint32_t)rb_len*8,0,0};
            uint32_t first_mb=vcn_br_ue(&fb);
            struct vcn_h264_slice si;
            int parsed=vcn_h264_parse_slice(&_h264_dec[inst],rb,rb_len,nal_type,nal_ref,&si);
            if(first_mb==0 && has_vcl) {
                /* finish previous AU */
                if(au_start>=0 && au_end>au_start) {
                    if(first_slice_valid) {
                        if(vcn_h264_decode_au(st,&_h264_dec[inst],_h264_file+(uint32_t)au_start,(uint32_t)(au_end-au_start),&first_si)!=0)
                            printf("amdgpu-vcn: decode AU failed\n");
                    }
                }
                au_start = pending_start>=0 ? pending_start : (int)nal_start;
                has_vcl=0; pending_start=-1; first_slice_valid=0;
            }
            if(!has_vcl) {
                if(au_start<0) au_start=(int)nal_start;
                if(pending_start>=0 && pending_start<au_start) au_start=pending_start;
                first_si=si; first_slice_valid=parsed==0;
                has_vcl=1; pending_start=-1;
            }
            au_end=(int)nal_end;
        }
        pos=nal_end;
    }
    if(has_vcl && au_start>=0 && au_end>au_start && first_slice_valid) {
        if(vcn_h264_decode_au(st,&_h264_dec[inst],_h264_file+(uint32_t)au_start,(uint32_t)(au_end-au_start),&first_si)!=0)
            printf("amdgpu-vcn: decode final AU failed\n");
    }
    printf("amdgpu-vcn: decoded frames=%u total_us=%llu avg_us=%llu\n",
        (unsigned)_h264_dec[inst].frame_idx,
        (unsigned long long)_h264_dec[inst].total_dec_us,
        (unsigned long long)(_h264_dec[inst].frame_idx?_h264_dec[inst].total_dec_us/_h264_dec[inst].frame_idx:0));
    vcn_h264_hw_close(st,&_h264_dec[inst]);
    return (int32_t)_h264_dec[inst].frame_idx;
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

/* Stop a HQD (queue) left active by an earlier GPU user: a previous EwokOS
 * process that exited without unmapping its queues, or the OS driver before
 * us.  Reprogramming an active HQD (or overwriting its ring/MQD memory)
 * leaves the CP KIQ/MES queue dead so every later doorbell is ignored and the
 * caller times out with "kiq timeout" / "set_hw_rsrc failed". */
static void hqd_deactivate(uint32_t me, uint32_t pipe) {
    gc_grbm_select(me, pipe, 0, 0);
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
    gc_grbm_select(0, 0, 0, 0);
    __sync_synchronize();
}

static int setup_queues(const void *data, uint32_t size) {
    volatile uint8_t *base = _vram;
    volatile uint32_t *kiq_ring =
            (volatile uint32_t *)(base + COMP_KIQ_RING_OFF);
    volatile uint32_t *kiq_mqd =
            (volatile uint32_t *)(base + COMP_KIQ_MQD_OFF);
    uint32_t kiq_db = (uint32_t)MES_DOORBELL_1 * 2u;
    hqd_deactivate(3, 1);   /* KIQ */
    hqd_deactivate(3, 0);   /* MES scheduler queue */
    hqd_deactivate(1, 0);   /* compute queue */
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

static volatile int _platform_lock;
static int _platform_state;

static int gpu_platform_init(void) {
    if(_platform_state == 1)
        return 0;
    while(__sync_lock_test_and_set(&_platform_lock, 1))
        usleep(1000);
    if(_platform_state == 1) {
        __sync_lock_release(&_platform_lock);
        return 0;
    }
    if(_platform_state == -1) {
        __sync_lock_release(&_platform_lock);
        return -1;
    }
    _platform_state = -1;
    int rc = -1;
    if(bsp_amdgpu_init() != 0) {
        printf("amdgpu-runtime: bsp_amdgpu_init failed\n");
        goto out;
    }
    int32_t dsize = bsp_amdgpu_read_discovery(_disc, sizeof(_disc));
    if(dsize <= 0) {
        printf("amdgpu-runtime: discovery failed\n");
        goto out;
    }
    bsp_amdgpu_ip_t mp0, gc;
    if(bsp_amdgpu_discovery_ip(_disc, (uint32_t)dsize, 0, 255, 0, &mp0) != 0
            || mp0.base_count == 0 ||
            bsp_amdgpu_discovery_ip(_disc, (uint32_t)dsize, 0, 11, 0,
                &gc) != 0 || gc.base_count < 2) {
        printf("amdgpu-runtime: IP discovery failed\n");
        goto out;
    }
    _mp0 = bsp_amdgpu_ip_reg_base(&mp0, 0);
    _gc0 = bsp_amdgpu_ip_reg_base(&gc, 0);
    _gc1 = bsp_amdgpu_ip_reg_base(&gc, 1);
    uint64_t phy = bsp_amdgpu_fb_aperture_base() + PSP_VRAM_OFF;
    if(syscall3(SYS_MEM_MAP_NOCACHE, GPU_VRAM_VA,
            (ewokos_addr_t)phy, PSP_VRAM_SIZE) != GPU_VRAM_VA) {
        printf("amdgpu-runtime: VRAM map failed\n");
        goto out;
    }
    _vram = (volatile uint8_t *)(uintptr_t)GPU_VRAM_VA;
    if(mmhub_init(_disc, (uint32_t)dsize) != 0) {
        printf("amdgpu-runtime: MMHUB init failed\n");
        goto out;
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
            goto out;
        }
    }
    if(gfx_wake(_disc, (uint32_t)dsize) != 0) {
        printf("amdgpu-runtime: SMU wake failed\n");
        goto out;
    }
    int booted = 0;
    for(int i = 0; i < 5000; i++) {
        if(bsp_amdgpu_rreg(_gc1 + 0x4e7eu) & 0x80000000u) {
            booted = 1;
            break;
        }
        usleep(1000);
    }
    if(!booted) {
        printf("amdgpu-runtime: GPU boot timeout\n");
        goto out;
    }
    rc = 0;
out:
    _platform_state = rc == 0 ? 1 : 0;
    __sync_lock_release(&_platform_lock);
    return rc;
}

static int32_t gpu_init_body(void) {
    if(gpu_platform_init() != 0)
        return -1;
    int32_t dsize = (int32_t)(_disc[10] | ((uint32_t)_disc[11] << 8));
    if(gfxhub_init(_disc, (uint32_t)dsize) != 0) {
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
    while(__sync_lock_test_and_set(&_gpu_lock, 1))
        usleep(1000);
}
static void gpu_submit_unlock(void) {
    __sync_lock_release(&_gpu_lock);
}
static uint32_t _karg_slot_next;
static inline uint32_t alloc_karg_slot(void) {
    uint32_t slot = _karg_slot_next;
    _karg_slot_next = (_karg_slot_next + 1u) % KARG_SLOT_MAX;
    return slot;
}
static void write_karg_slot(uint32_t slot, const void* karg, uint32_t karg_bytes);

static int wait_fence(volatile uint32_t *fence, uint32_t fv, int timeout_ms) {
    /* Short spin window for sub-100us jobs, then park on the timer.
       The old 200k-pause + usleep(10) design busy-spun the entire GPU
       execution (usleep <= 200us busy-waits on EwokOS x86), burning
       several cores on steady GUI traffic; 1ms parking keeps the idle
       CPU near zero at a sub-frame latency cost. */
    for(uint32_t i = 0; i < 2000u; i++) {
        if(*fence == fv)
            return 0;
#if defined(__x86_64__)
        __asm__ __volatile__("pause");
#endif
    }
    uint64_t deadline = kernel_tic_ms(0) + (uint64_t)timeout_ms;
    while(kernel_tic_ms(0) < deadline) {
        if(*fence == fv)
            return 0;
        usleep(500);
    }
    if(*fence == fv)
        return 0;
    return -3;
}

/* Monotonic fence wait: later releases may overwrite the same word before a
 * caller reaps an older token, so equality is not enough. */
static int wait_fence_ge(volatile uint32_t *fence, uint32_t fv, int timeout_ms) {
    uint64_t deadline = kernel_tic_ms(0) + (uint64_t)timeout_ms;
    uint32_t spins = 0;
    for(;;) {
        if((int32_t)(*fence - fv) >= 0)
            return 0;
#if defined(__x86_64__)
        __asm__ __volatile__("pause");
#endif
        if((++spins & 0x3ffffu) == 0u && kernel_tic_ms(0) >= deadline)
            break;
    }
    return -3;
}

static int32_t fill_phys_impl(uint64_t phys, uint32_t bytes,
        uint32_t value) {
    if(phys == 0 || bytes < 4)
        return -1;
    uint32_t words = bytes / 4u;
    uint64_t gva = gart_map_phys(phys, bytes);
    if(gva == 0)
        return -2;
    if(_submitted_fence != 0 && wait_staged_impl() != 0) return -3;
    volatile uint32_t *ring = _comp_ring;
    volatile uint32_t *fence =
            (volatile uint32_t *)(_wb_va + MES_WB_FENCE);
    uint32_t karg[4] = { (uint32_t)gva, (uint32_t)(gva >> 32), words, value };
    uint32_t kslot = alloc_karg_slot();
    write_karg_slot(kslot, karg, (uint32_t)sizeof(karg));
    uint64_t kmc = comp_mc(COMP_KARG_OFF + (uint64_t)kslot * KARG_SLOT_BYTES);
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
    pos = emit_compute_state_l(ring, pos, _shader_mc,
            FILL32_RSRC1, FILL32_RSRC2, FILL32_RSRC3, kmc, 64, 1, 1);
    uint32_t groups = (words + 63u) / 64u;
    pos = emit_dispatch(ring, pos, groups);
    uint32_t fv = ++_fence_seq;
    if(fv == 0)
        fv = ++_fence_seq;
    pos = emit_cache_flush(ring, pos);
    pos = emit_release_fence(ring, pos, fv);
    __sync_synchronize();
    _ring_wptr = abs_start + (pos - off);
    cp_wptr_write(1, 0, _ring_wptr);
    int32_t wrc = wait_fence(fence, fv, 5000);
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
#define LAUNCH_WORDS_MAX  96u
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
    if(_submitted_fence != 0 && wait_staged_impl() != 0) return -3;
    volatile uint32_t *ring = _comp_ring;
    volatile uint32_t *fence =
            (volatile uint32_t *)(_wb_va + MES_WB_FENCE);
    uint32_t karg[8] = {
        (uint32_t)ga, (uint32_t)(ga >> 32),
        (uint32_t)gb, (uint32_t)(gb >> 32),
        (uint32_t)gc, (uint32_t)(gc >> 32),
        words, 0
    };
    uint32_t kslot = alloc_karg_slot();
    write_karg_slot(kslot, karg, (uint32_t)sizeof(karg));
    uint64_t kmc = comp_mc(COMP_KARG_OFF + (uint64_t)kslot * KARG_SLOT_BYTES);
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
    pos = emit_compute_state_l(ring, pos, _add3_shader_mc,
            ADD3_RSRC1, ADD3_RSRC2, ADD3_RSRC3, kmc, 64, 1, 1);
    uint32_t groups = (words + 63u) / 64u;
    pos = emit_dispatch(ring, pos, groups);
    uint32_t fv = ++_fence_seq;
    if(fv == 0)
        fv = ++_fence_seq;
    pos = emit_cache_flush(ring, pos);
    pos = emit_release_fence(ring, pos, fv);
    __sync_synchronize();
    _ring_wptr = abs_start + (pos - off);
    cp_wptr_write(1, 0, _ring_wptr);
    int32_t wrc = wait_fence(fence, fv, 5000);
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
    if(_submitted_fence != 0 && wait_staged_impl() != 0) return -3;
    volatile uint32_t *ring = _comp_ring;
    volatile uint32_t *fence =
            (volatile uint32_t *)(_wb_va + MES_WB_FENCE);
    uint32_t karg[12] = {
        (uint32_t)sgva, (uint32_t)(sgva >> 32),
        (uint32_t)dgva, (uint32_t)(dgva >> 32),
        sx, sy, dx, dy, w, h, spitch, dpitch
    };
    uint32_t kslot = alloc_karg_slot();
    write_karg_slot(kslot, karg, (uint32_t)sizeof(karg));
    uint64_t kmc = comp_mc(COMP_KARG_OFF + (uint64_t)kslot * KARG_SLOT_BYTES);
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
            kmc, 64, 1, 1);
    uint32_t gx = use_vec ? (w + 255u) / 256u : (w + 63u) / 64u;
    pos = emit_dispatch_xy(ring, pos, gx, h);
    uint32_t fv = ++_fence_seq;
    if(fv == 0)
        fv = ++_fence_seq;
    pos = emit_cache_flush(ring, pos);
    pos = emit_release_fence(ring, pos, fv);
    __sync_synchronize();
    _ring_wptr = abs_start + (pos - off);
    cp_wptr_write(1, 0, _ring_wptr);
    int32_t wrc = wait_fence(fence, fv, 5000);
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
    if(code_words > 0) {
        (void)dst[0];
        (void)dst[code_words - 1u];
    }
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
    __sync_synchronize();
    /* Force the posted VRAM BAR writes to complete before the doorbell write
     * to the separate MMIO BAR can reach the CP. */
    if(kq > 0)
        (void)kb[0];
    if(kq > 1)
        (void)kb[kq - 1u];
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
    if(_submitted_fence != 0 && wait_staged_impl() != 0)
        return -3;
    uint64_t shader_mc = resolve_shader_mc(code, code_words);
    if(shader_mc == 0)
        return -1;
    uint32_t kslot = alloc_karg_slot();
    write_karg_slot(kslot, karg, karg_bytes);
    uint64_t kmc = comp_mc(COMP_KARG_OFF + (uint64_t)kslot * KARG_SLOT_BYTES);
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
            rsrc1, rsrc2, rsrc3, kmc, local_x, local_y, local_z);
    pos = emit_dispatch_xyz(ring, pos, groups_x, groups_y, groups_z);
    uint32_t fv = ++_fence_seq;
    if(fv == 0)
        fv = ++_fence_seq;
    pos = emit_cache_flush(ring, pos);
    pos = emit_release_fence(ring, pos, fv);
    __sync_synchronize();
    _ring_wptr = abs_start + (pos - off);
    cp_wptr_write(1, 0, _ring_wptr);
    return wait_fence_ge(fence, fv, 5000);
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
    if(_staged_fence != 0)
        return -1;
    {
        const uint32_t ring_words = CP_RING_SIZE / 4u;
        uint32_t used = _ring_wptr - _pipe_drain_wptr;
        if(_submitted_fence != 0 &&
                used + LAUNCH_WORDS_MAX + SUBMIT_TAIL_WORDS > ring_words) {
            if(wait_staged_impl() != 0)
                return -1;
            _pipe_drain_wptr = _ring_wptr;
        }
    }
    uint32_t code_n_before = _dyn_code_n;
    uint64_t shader_mc = resolve_shader_mc(d->code, d->code_words);
    if(shader_mc == 0)
        return -1;
    const int code_added = (_dyn_code_n != code_n_before);
    uint32_t slot = alloc_karg_slot();
    const int slot_wrapped = (slot == 0u);
    write_karg_slot(slot, d->karg, d->karg_bytes);
    volatile uint32_t *ring = _comp_ring;
    const uint32_t ring_words = CP_RING_SIZE / 4u;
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
    if(flags & BSP_LAUNCH_WAIT_PREV) {
        if(_submitted_fence != 0)
            pos = emit_wait_fence(ring, pos, _submitted_fence);
    } else {
        static int sync_mode = -1;
        if(sync_mode < 0) {
            const char *e = getenv("BSP_PARTIAL_SYNC");
            const char *ns = getenv("BSP_NOSYNC");
            if(ns && ns[0]) sync_mode = 0;
            else if(e && e[0] == '0') sync_mode = 1;
            else sync_mode = 2;
        }
        if(sync_mode == 2) {
            pos = emit_partial_flush(ring, pos);
        } else if(sync_mode == 0) {
        } else if(_submitted_fence != 0) {
            pos = emit_wait_fence(ring, pos, _submitted_fence);
        }
    }
    if(flags & BSP_LAUNCH_INVALIDATE)
        pos = emit_cache_flush(ring, pos);
    else if(code_added || slot_wrapped)
        pos = emit_cache_flush(ring, pos);
    pos = emit_compute_state_l(ring, pos, shader_mc,
            d->rsrc1, d->rsrc2, d->rsrc3,
            comp_mc(COMP_KARG_OFF + (uint64_t)slot * KARG_SLOT_BYTES),
            d->local_x, d->local_y, d->local_z);
    pos = emit_dispatch_xyz(ring, pos,
            d->groups_x, d->groups_y, d->groups_z);
    /* The writeback is only needed before the CPU reads device memory again;
     * the invalidate in front of every dispatch is not optional: without it
     * the CP can fetch a stale kernarg and the dispatch never retires. */
    if(flags & BSP_LAUNCH_WRITEBACK)
        pos = emit_cache_flush(ring, pos);
    uint32_t fv = ++_fence_seq;
    if(fv == 0)
        fv = ++_fence_seq;
    pos = emit_release_fence(ring, pos, fv);
    __sync_synchronize();
    _ring_wptr = abs_start + (pos - off);
    _staged_fence = fv;
    return 0;
}

/* Stage a bare flush + release fence (no dispatch) into the ring. */
int32_t bsp_amdgpu_gpu_fence_staged(void) {
    if(bsp_amdgpu_gpu_init() != 0)
        return -1;
    gpu_submit_lock();
    if(_staged_fence != 0) {
        gpu_submit_unlock();
        return -1;
    }
    volatile uint32_t *ring = _comp_ring;
    const uint32_t ring_words = CP_RING_SIZE / 4u;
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
    __sync_synchronize();
    _ring_wptr = abs_start + (pos - off);
    _staged_fence = fv;
    gpu_submit_unlock();
    return 0;
}

/* Nothing else touches GC registers between two staged submits, so the
 * doorbell keeps the compute pipe selected and skips the readback that only
 * guards the deselect; that readback is a PCIe round trip per submission.
 * wait_staged_impl() puts the default selection back. */
static void cp_wptr_write_staged(uint32_t wptr) {
    gc_grbm_select(1, 0, 0, 0);
    bsp_amdgpu_wreg(_gc0 + 0x1fdfu, wptr);
    bsp_amdgpu_wreg(_gc0 + 0x1fe0u, 0);
    __sync_synchronize();
}

static int32_t submit_staged_impl(void) {
    if(_staged_fence == 0)
        return -1;
    /* The ring packet stream carries an in-order WAIT_REG_MEM on the
     * previous fence before each dispatch, so the CPU does not wait here:
     * dispatches queue in the ring and the CP serializes them. */
    cp_wptr_write_staged(_ring_wptr);
    _submitted_fence = _staged_fence;
    _staged_fence = 0;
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
    _pipe_drain_wptr = _ring_wptr;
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
