/*
 * backend.c - Strix Halo (gfx1151) KUDA BSP backend.
 *
 * Consumes the kudacc gfx1151 image (gfx1151_kuda_image.h): each kernel
 * record carries the gfx1151 machine code words + COMPUTE_PGM_RSRC1/2/3 +
 * kernarg layout.  Device allocations are physically contiguous NOCACHE shm
 * segments; at launch every pointer argument is mapped into the GPU GART
 * window, the kernarg buffer is filled (user args + clang hidden workgroup
 * args), and the staged BSP calls dispatch the queued kernels on the real
 * MEC/MES compute queue.  Launches are queued and submitted one at a time,
 * each after the previous one retires; anything that reads or writes device
 * memory from the CPU flushes first.
 */
#include "internal.h"
#include <kuda_sim.h>
#include "gfx1151_kuda_image.h"
#include <bsp/bsp_amdgpu_gpu.h>
#include <ewoksys/klog.h>
#include <ewoksys/dma.h>
#include <ewoksys/sys.h>
#include <unistd.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <fcntl.h>

#define GFX_TOTAL_MEM_FALLBACK ((uint64_t)8 << 30)
#define GFX_MAX_KARG  512u

struct gfx_pool {
    struct gfx_pool *next;
    void *va;
    uint64_t phy;
    uint64_t gva;
    size_t size;
    size_t used;
};

struct gfx_alloc {
    struct gfx_alloc *next;
    struct gfx_pool *pool;
    void *va;
    uint64_t phy;
    uint64_t gva;
    size_t size;
};

struct gfx_ctx {
    struct gfx_alloc *allocs;
    struct gfx_pool *pools;
    size_t used;
};

static void prof_dump(void);

static CUresult gfx_flush(void);
static CUresult gfx_submit_batch(void);

static int gfx_cacheable_pools(void)
{
    const char *e = getenv("GFX1151_CACHEABLE");
    return !(e && e[0] == '0' && e[1] == '\0');
}

static void gfx_dcache_sync(const void *base, size_t n)
{
#if defined(__x86_64__) || defined(__i386__)
    if (!gfx_cacheable_pools())
        return;
    uintptr_t p = (uintptr_t)base & ~(uintptr_t)63;
    uintptr_t end = ((uintptr_t)base + n + 63u) & ~(uintptr_t)63;
    while (p < end) {
        __asm__ __volatile__("clflush (%0)" : : "r"(p) : "memory");
        p += 64;
    }
    __asm__ __volatile__("mfence" : : : "memory");
#else
    (void)base;
    (void)n;
#endif
}

#define GFX_POOL_BYTES (32u * 1024u * 1024u)
#define GFX_ALLOC_ALIGN 256u
static int dma_alloc_phys(size_t bytes, void **va, uint64_t *phy)
{
    if (bytes == 0 || bytes > (size_t)UINT32_MAX)
        return -1;
    ewokos_addr_t a = gfx_cacheable_pools() ?
        dma_alloc_cached((uint32_t)bytes) : dma_alloc((uint32_t)bytes);
    if (a == 0)
        return -1;
    ewokos_addr_t pa = dma_phy_addr(a);
    if (pa == 0) {
        dma_free(a);
        return -1;
    }
    *va = (void *)(uintptr_t)a;
    *phy = (uint64_t)pa;
    return 0;
}

static int gfx_probe(void)
{
    const char *off = getenv("GFX1151_ENABLE");
    if (off && off[0] == '0' && off[1] == '\0')
        return 0;
    int rc = bsp_amdgpu_gpu_init();
    slog("kuda: gfx1151 probe rc=%d\n", rc);
    return rc == 0 ? 1 : 0;
}

static CUresult gfx_device_name(CUdevice dev, char *name, int len)
{
    (void)dev;
    strncpy(name, "AMD Radeon 8060S (gfx1151, Strix Halo)", (size_t)len - 1);
    name[len - 1] = '\0';
    return KUDA_SUCCESS;
}

static CUresult gfx_device_attr(CUdevice dev, CUdevice_attribute attrib, int *pi)
{
    (void)dev;
    switch (attrib) {
    case KU_DEVICE_ATTRIBUTE_MAX_THREADS_PER_BLOCK:
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_X:
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_Y:
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_Z:
        *pi = 1024;
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_GRID_DIM_X:
        *pi = 0x7fffffff;
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_GRID_DIM_Y:
    case KU_DEVICE_ATTRIBUTE_MAX_GRID_DIM_Z:
        *pi = 65535;
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_SHARED_MEMORY_PER_BLOCK:
    case KU_DEVICE_ATTRIBUTE_MAX_SHARED_MEMORY_PER_BLOCK_OPTIN:
        *pi = 65536;
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_SHARED_MEMORY_PER_MULTIPROCESSOR:
        *pi = 131072;
        break;
    case KU_DEVICE_ATTRIBUTE_TOTAL_CONSTANT_MEMORY:
        *pi = 65536;
        break;
    case KU_DEVICE_ATTRIBUTE_WARP_SIZE:
        *pi = 32;
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_REGISTERS_PER_BLOCK:
    case KU_DEVICE_ATTRIBUTE_MAX_REGISTERS_PER_MULTIPROCESSOR:
        *pi = 65536;
        break;
    case KU_DEVICE_ATTRIBUTE_CLOCK_RATE:
        *pi = 2900000;
        break;
    case KU_DEVICE_ATTRIBUTE_MULTIPROCESSOR_COUNT:
        *pi = 40;
        break;
    case KU_DEVICE_ATTRIBUTE_INTEGRATED:
    case KU_DEVICE_ATTRIBUTE_UNIFIED_ADDRESSING:
        *pi = 1;
        break;
    case KU_DEVICE_ATTRIBUTE_CAN_MAP_HOST_MEMORY:
    case KU_DEVICE_ATTRIBUTE_CONCURRENT_KERNELS:
    case KU_DEVICE_ATTRIBUTE_ASYNC_ENGINE_COUNT:
    case KU_DEVICE_ATTRIBUTE_COOPERATIVE_LAUNCH:
    case KU_DEVICE_ATTRIBUTE_RESERVED_SHARED_MEMORY_PER_BLOCK:
        *pi = 0;
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_THREADS_PER_MULTIPROCESSOR:
        *pi = 2048;
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCKS_PER_MULTIPROCESSOR:
        *pi = 16;
        break;
    case KU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MAJOR:
        *pi = 11;
        break;
    case KU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MINOR:
        *pi = 5;
        break;
    default:
        return KUDA_ERROR_INVALID_VALUE;
    }
    return KUDA_SUCCESS;
}

CUresult kuda_sim_device_attr(CUdevice_attribute attrib, int *pi)
{
    return gfx_device_attr(0, attrib, pi);
}

int kuda_sim_arch_ok(int arch)
{
    return arch == (int)GFX1151_KUDA_ARCH;
}

static const struct kuda_sim_kernel _dummy_sim_kernels[1] = { { 0, 0, {0}, 0, 0 } };
const struct kuda_sim_module kuda_sim_module_ops = {
    KUDA_SIM_MODULE_MAGIC, 0, _dummy_sim_kernels
};

CUresult kuda_sim_module_load_image(CUmodule mod, const void *image, size_t size_hint)
{
    (void)mod; (void)image; (void)size_hint;
    return KUDA_ERROR_NOT_SUPPORTED;
}

static uint64_t gfx_total_mem(void)
{
    static uint64_t total = 0;
    if (total == 0) {
        sys_info_t info;
        if (sys_get_sys_info(&info) == 0 && info.sys_dma.size != 0)
            total = (uint64_t)info.sys_dma.size;
        else
            total = GFX_TOTAL_MEM_FALLBACK;
    }
    return total;
}

static CUresult gfx_device_total_mem(CUdevice dev, size_t *bytes)
{
    (void)dev;
    *bytes = (size_t)gfx_total_mem();
    return KUDA_SUCCESS;
}

static size_t total_mem_avail(struct gfx_ctx *gc);

static CUresult gfx_ctx_create(CUcontext ctx)
{
    struct gfx_ctx *gc = (struct gfx_ctx *)calloc(1, sizeof(*gc));
    if (!gc)
        return KUDA_ERROR_OUT_OF_MEMORY;
    ctx->be_priv = gc;
    return KUDA_SUCCESS;
}

static CUresult gfx_ctx_destroy(CUcontext ctx)
{
    CUresult r = gfx_flush();
    if (r != KUDA_SUCCESS)
        return r;
    struct gfx_ctx *gc = (struct gfx_ctx *)ctx->be_priv;
    if (gc) {
        while (gc->allocs) {
            struct gfx_alloc *a = gc->allocs;
            gc->allocs = a->next;
            free(a);
        }
        while (gc->pools) {
            struct gfx_pool *p = gc->pools;
            gc->pools = p->next;
            if (p->va) dma_free((ewokos_addr_t)(uintptr_t)p->va);
            free(p);
        }
        prof_dump();
        free(gc);
    }
    ctx->be_priv = NULL;
    return KUDA_SUCCESS;
}

static CUresult gfx_ctx_sync(CUcontext ctx)
{
    (void)ctx;
    return gfx_flush();
}

static CUresult gfx_module_load_image(CUmodule mod, const void *image, size_t size_hint)
{
    if (!image || size_hint < sizeof(struct gfx1151_kuda_header))
        return KUDA_ERROR_INVALID_IMAGE;
    const struct gfx1151_kuda_header *h = (const struct gfx1151_kuda_header *)image;
    if (h->magic != GFX1151_KUDA_MAGIC || h->version != GFX1151_KUDA_VERSION ||
        h->arch != GFX1151_KUDA_ARCH)
        return KUDA_ERROR_INVALID_IMAGE;
    if (h->kernel_count == 0 || h->kernel_count > KUDA_MAX_KERNELS ||
        h->header_bytes != sizeof(*h) || h->total_bytes > size_hint ||
        h->total_bytes < h->header_bytes +
            h->kernel_count * (uint32_t)sizeof(struct gfx1151_kuda_kernel))
        return KUDA_ERROR_INVALID_IMAGE;
    uint8_t *copy = (uint8_t *)malloc(h->total_bytes);
    if (!copy)
        return KUDA_ERROR_OUT_OF_MEMORY;
    memcpy(copy, image, h->total_bytes);
    h = (const struct gfx1151_kuda_header *)copy;
    const struct gfx1151_kuda_kernel *recs =
        (const struct gfx1151_kuda_kernel *)(copy + h->header_bytes);
    for (uint32_t i = 0; i < h->kernel_count; i++) {
        const struct gfx1151_kuda_kernel *r = &recs[i];
        if (r->code_offset < h->header_bytes || r->code_offset > h->total_bytes ||
            (uint64_t)r->code_offset + (uint64_t)r->code_words * 4ULL > h->total_bytes ||
            r->nparams > GFX1151_KUDA_MAX_PARAMS ||
            r->nhidden > GFX1151_KUDA_MAX_HIDDEN || r->kernarg_size > GFX_MAX_KARG) {
            free(copy);
            return KUDA_ERROR_INVALID_IMAGE;
        }
        struct kuda_kernel_info *k = &mod->kernels[i];
        memset(k, 0, sizeof(*k));
        memcpy(k->name, r->name, GFX1151_KUDA_NAME_MAX);
        k->name[KUDA_NAME_MAX - 1] = '\0';
        k->nparams = r->nparams;
        uint16_t end = 0;
        for (uint16_t p = 0; p < r->nparams; p++) {
            k->params[p].ordinal = r->params[p].ordinal;
            k->params[p].offset = r->params[p].offset;
            k->params[p].size = r->params[p].size;
            uint16_t e = r->params[p].offset + r->params[p].size;
            if (e > end) end = e;
        }
        k->param_total = end;
        k->shared_size = r->shared_size;
        k->frame_size = r->private_size;
        k->reg_count = ((r->rsrc1 & 0x3fu) + 1u) * 8u;
    }
    mod->image_copy = copy;
    mod->image_size = h->total_bytes;
    mod->nkernels = (int)h->kernel_count;
    mod->be_priv = NULL;
    return KUDA_SUCCESS;
}

static CUresult gfx_module_nop(CUmodule mod) { (void)mod; return KUDA_SUCCESS; }

static CUresult gfx_mem_alloc(CUcontext ctx, CUdeviceptr *dptr, size_t bytes)
{
    struct gfx_ctx *gc = (struct gfx_ctx *)ctx->be_priv;
    if (!gc || bytes > (size_t)UINT32_MAX || bytes > total_mem_avail(gc))
        return KUDA_ERROR_OUT_OF_MEMORY;
    size_t asz = bytes ? bytes : 1;
    size_t aligned = (asz + GFX_ALLOC_ALIGN - 1) & ~(size_t)(GFX_ALLOC_ALIGN - 1);
    struct gfx_alloc *a = (struct gfx_alloc *)calloc(1, sizeof(*a));
    if (!a)
        return KUDA_ERROR_OUT_OF_MEMORY;
    struct gfx_pool *p = gc->pools;
    while (p && p->size - p->used < aligned)
        p = p->next;
    if (!p) {
        size_t psize = aligned > GFX_POOL_BYTES ? aligned : GFX_POOL_BYTES;
        p = (struct gfx_pool *)calloc(1, sizeof(*p));
        if (!p) { free(a); return KUDA_ERROR_OUT_OF_MEMORY; }
        if (dma_alloc_phys(psize, &p->va, &p->phy) != 0) {
            slog("kuda: gfx1151 pool alloc failed bytes=%zu used=%zu\n", psize, gc->used);
            free(p); free(a);
            return KUDA_ERROR_OUT_OF_MEMORY;
        }
        p->size = psize;
        p->used = 0;
        p->gva = 0;
        p->next = gc->pools;
        gc->pools = p;
    }
    a->pool = p;
    a->va = (void *)((uint8_t *)p->va + p->used);
    a->phy = p->phy + p->used;
    a->gva = 0;
    a->size = asz;
    p->used += aligned;
    a->next = gc->allocs;
    gc->allocs = a;
    gc->used += bytes;
    *dptr = (CUdeviceptr)(uintptr_t)a->va;
    return KUDA_SUCCESS;
}

static struct gfx_alloc *find_range(CUcontext ctx, CUdeviceptr ptr, size_t need,
                                    size_t *offset)
{
    struct gfx_ctx *gc = (struct gfx_ctx *)ctx->be_priv;
    for (struct gfx_alloc *a = gc->allocs; a; a = a->next) {
        uintptr_t base = (uintptr_t)a->va;
        if (ptr >= base && ptr - base <= a->size &&
            need <= a->size - (size_t)(ptr - base)) {
            *offset = (size_t)(ptr - base);
            return a;
        }
    }
    return NULL;
}

static struct gfx_pool *find_pool(CUcontext ctx, CUdeviceptr ptr,
                                  size_t *offset)
{
    struct gfx_ctx *gc = (struct gfx_ctx *)ctx->be_priv;
    for (struct gfx_pool *p = gc->pools; p; p = p->next) {
        uintptr_t base = (uintptr_t)p->va;
        if (ptr >= base && ptr - base < p->used) {
            *offset = (size_t)(ptr - base);
            return p;
        }
    }
    return NULL;
}

static CUresult gfx_mem_free(CUcontext ctx, CUdeviceptr dptr)
{
    CUresult r = gfx_flush();
    if (r != KUDA_SUCCESS)
        return r;
    struct gfx_ctx *gc = (struct gfx_ctx *)ctx->be_priv;
    for (struct gfx_alloc **pp = &gc->allocs; *pp; pp = &(*pp)->next) {
        struct gfx_alloc *a = *pp;
        if ((CUdeviceptr)(uintptr_t)a->va == dptr) {
            *pp = a->next;
            if (a->gva != 0)
                bsp_amdgpu_gpu_unmap_phys(a->gva);
            gc->used -= a->size;
            free(a);
            return KUDA_SUCCESS;
        }
    }
    return KUDA_ERROR_INVALID_VALUE;
}

static CUresult gfx_mem_info(CUcontext ctx, size_t *free_bytes, size_t *total)
{
    struct gfx_ctx *gc = (struct gfx_ctx *)ctx->be_priv;
    *total = (size_t)gfx_total_mem();
    *free_bytes = *total - gc->used;
    return KUDA_SUCCESS;
}

static CUresult gfx_mem_dev_addr(CUcontext ctx, CUdeviceptr ptr, CUdeviceptr *out)
{
    struct gfx_ctx *gc = (struct gfx_ctx *)ctx->be_priv;
    if (!gc || !out)
        return KUDA_ERROR_INVALID_VALUE;
    size_t off = 0;
    struct gfx_pool *pl = find_pool(ctx, ptr, &off);
    if (!pl)
        return KUDA_ERROR_INVALID_VALUE;
    if (pl->gva == 0) {
        size_t rem = pl->size;
        if (rem > UINT32_MAX)
            rem = UINT32_MAX;
        pl->gva = bsp_amdgpu_gpu_map_phys(pl->phy, (uint32_t)rem);
        if (pl->gva == 0)
            return KUDA_ERROR_OUT_OF_MEMORY;
    }
    *out = (CUdeviceptr)(pl->gva + (uint64_t)off);
    return KUDA_SUCCESS;
}

static CUresult gfx_memcpy_h2d(CUcontext ctx, CUdeviceptr dst, const void *src, size_t n)
{
    CUresult r = gfx_flush();
    if (r != KUDA_SUCCESS)
        return r;
    size_t off;
    if (!find_range(ctx, dst, n, &off))
        return KUDA_ERROR_INVALID_VALUE;
    memcpy((void *)(uintptr_t)dst, src, n);
    gfx_dcache_sync((const void *)(uintptr_t)dst, n);
    return KUDA_SUCCESS;
}
static CUresult gfx_memcpy_d2h(CUcontext ctx, void *dst, CUdeviceptr src, size_t n)
{
    CUresult r = gfx_flush();
    if (r != KUDA_SUCCESS)
        return r;
    size_t off;
    if (!find_range(ctx, src, n, &off))
        return KUDA_ERROR_INVALID_VALUE;
    gfx_dcache_sync((const void *)(uintptr_t)src, n);
    memcpy(dst, (const void *)(uintptr_t)src, n);
    return KUDA_SUCCESS;
}
static CUresult gfx_memcpy_d2d(CUcontext ctx, CUdeviceptr dst, CUdeviceptr src, size_t n)
{
    CUresult r = gfx_flush();
    if (r != KUDA_SUCCESS)
        return r;
    size_t o1, o2;
    if (!find_range(ctx, src, n, &o1) || !find_range(ctx, dst, n, &o2))
        return KUDA_ERROR_INVALID_VALUE;
    gfx_dcache_sync((const void *)(uintptr_t)src, n);
    memmove((void *)(uintptr_t)dst, (const void *)(uintptr_t)src, n);
    gfx_dcache_sync((const void *)(uintptr_t)dst, n);
    return KUDA_SUCCESS;
}
static CUresult gfx_memset_d8(CUcontext ctx, CUdeviceptr dst, unsigned char v, size_t n)
{
    CUresult r = gfx_flush();
    if (r != KUDA_SUCCESS)
        return r;
    size_t off;
    if (!find_range(ctx, dst, n, &off))
        return KUDA_ERROR_INVALID_VALUE;
    memset((void *)(uintptr_t)dst, v, n);
    gfx_dcache_sync((const void *)(uintptr_t)dst, n);
    return KUDA_SUCCESS;
}
static CUresult gfx_memset_d32(CUcontext ctx, CUdeviceptr dst, unsigned int v, size_t count)
{
    CUresult r = gfx_flush();
    if (r != KUDA_SUCCESS)
        return r;
    size_t off;
    if ((dst & 3u) || count > SIZE_MAX / 4u || !find_range(ctx, dst, count * 4u, &off))
        return KUDA_ERROR_INVALID_VALUE;
    uint32_t *p = (uint32_t *)(uintptr_t)dst;
    for (size_t i = 0; i < count; i++)
        p[i] = v;
    gfx_dcache_sync(p, count * 4u);
    return KUDA_SUCCESS;
}

/* Launches are queued so the CPU can prepare the next submission while the
 * GPU runs the current one: a per-launch round trip costs more than most of
 * the small kernels in a token.  The queue is flushed before anything touches
 * device memory behind the GPU's back. */
#define GFX_PEND_MAX 48u

static uint32_t pend_max(void)
{
    static int v = -1;
    if (v < 0) {
        const char *e = getenv("KUDA_PEND_MAX");
        v = e ? atoi(e) : (int)GFX_PEND_MAX;
        if (v < 1)
            v = 1;
        if (v > (int)GFX_PEND_MAX)
            v = (int)GFX_PEND_MAX;
    }
    return (uint32_t)v;
}

struct gfx_pending {
    bsp_amdgpu_gpu_launch_t desc;
    uint8_t karg[GFX_MAX_KARG];
    uint64_t mapped[GFX1151_KUDA_MAX_PARAMS];
    uint32_t nmapped;
    int strict;
};
static int _strict_order;
static int _strict_managed;
void kuSetStrictOrder(int on)
{
    _strict_order = on ? 1 : 0;
    _strict_managed = 1;
}

static struct gfx_pending _pend[GFX_PEND_MAX];
static uint32_t _pend_n;
static uint32_t _inflight;
static CUresult gfx_submit_batch(void)
{
    if (_pend_n == 0)
        return KUDA_SUCCESS;
    /* Cap the in-flight window to what fits the 32 KiB CP ring with margin
     * (each staged packet can reach ~69 words / 276 B including the initial
     * constant-state block). */
    const uint32_t max_inflight = 2048u;
    if (_inflight + _pend_n > max_inflight) {
        int32_t wrc = bsp_amdgpu_gpu_wait_staged();
        if (wrc != 0) {
            slog("kuda: gfx1151 inflight wait rc=%d\n", wrc);
            return KUDA_ERROR_LAUNCH_FAILED;
        }
        _inflight = 0;
    }
    int32_t rc = 0;
    for (uint32_t i = 0; i < _pend_n && rc == 0; i++) {
        /* Strict launches (batch prefill) flush and wait on the previous
         * release fence: without both, async prefill reads stale kernarg
         * slots or overlapping kernel outputs and drifts.  Decode launches
         * after DenseEngine clears strict order stay byte-identical while
         * skipping the per-dispatch ACQUIRE_MEM; KLLM_DECODE_INV restores
         * the old full-flush behavior. */
        uint32_t flags = 0;
        if (_pend[i].strict)
            flags = BSP_LAUNCH_INVALIDATE | BSP_LAUNCH_WAIT_PREV;
        else if (!_strict_managed || getenv("KLLM_DECODE_INV"))
            flags = BSP_LAUNCH_INVALIDATE;
        rc = bsp_amdgpu_gpu_launch_staged(&_pend[i].desc, flags);
        if (rc == 0)
            rc = bsp_amdgpu_gpu_submit_staged();
    }
    _inflight += _pend_n;
    for (uint32_t i = 0; i < _pend_n; i++)
        _pend[i].nmapped = 0;
    _pend_n = 0;
    if (rc == 0)
        return KUDA_SUCCESS;
    slog("kuda: gfx1151 queued launch rc=%d\n", rc);
    return KUDA_ERROR_LAUNCH_FAILED;
}

static CUresult gfx_flush(void)
{
    CUresult r = gfx_submit_batch();
    if (r != KUDA_SUCCESS)
        return r;
    if (_inflight != 0) {
        int32_t wrc = bsp_amdgpu_gpu_wait_staged();
        _inflight = 0;
        if (wrc != 0) {
            slog("kuda: gfx1151 wait rc=%d\n", wrc);
            return KUDA_ERROR_LAUNCH_FAILED;
        }
    }
    return KUDA_SUCCESS;
}

static CUresult gfx_prepare(CUcontext ctx, CUfunction f,
                            const struct kuda_launch_cfg *cfg,
                            struct gfx_pending *p)
{
    if (f->be_id < 0)
        f->be_id = (int)(f->kernel - f->mod->kernels);
    unsigned index = (unsigned)f->be_id;
    const uint8_t *img = f->mod->image_copy;
    const struct gfx1151_kuda_header *h = (const struct gfx1151_kuda_header *)img;
    if (index >= h->kernel_count)
        return KUDA_ERROR_INVALID_HANDLE;
    const struct gfx1151_kuda_kernel *rec =
        (const struct gfx1151_kuda_kernel *)(img + h->header_bytes) + index;
    if (cfg->grid[0] == 0 || cfg->grid[1] == 0 || cfg->grid[2] == 0 ||
        cfg->block[0] == 0 || cfg->block[1] == 0 || cfg->block[2] == 0)
        return KUDA_ERROR_INVALID_VALUE;
    if (cfg->smem > rec->shared_size + 32768u)
        return KUDA_ERROR_LAUNCH_OUT_OF_RESOURCES;
    uint8_t *karg = p->karg;
    if (rec->kernarg_size > GFX_MAX_KARG)
        return KUDA_ERROR_LAUNCH_OUT_OF_RESOURCES;
    memset(karg, 0, rec->kernarg_size);
    if (cfg->params && cfg->params_size > 0) {
        size_t n = cfg->params_size < rec->kernarg_size ? cfg->params_size : rec->kernarg_size;
        memcpy(karg, cfg->params, n);
    }
    for (uint16_t i = 0; i < rec->nhidden; i++) {
        const struct gfx1151_kuda_hidden *hd = &rec->hidden[i];
        if ((size_t)hd->offset + hd->size > rec->kernarg_size)
            continue;
        uint64_t val = 0;
        switch (hd->kind) {
        case GFX1151_HID_BLOCK_COUNT_X: val = cfg->grid[0]; break;
        case GFX1151_HID_BLOCK_COUNT_Y: val = cfg->grid[1]; break;
        case GFX1151_HID_BLOCK_COUNT_Z: val = cfg->grid[2]; break;
        case GFX1151_HID_GROUP_SIZE_X: val = cfg->block[0]; break;
        case GFX1151_HID_GROUP_SIZE_Y: val = cfg->block[1]; break;
        case GFX1151_HID_GROUP_SIZE_Z: val = cfg->block[2]; break;
        case GFX1151_HID_REMAINDER_X:
        case GFX1151_HID_REMAINDER_Y:
        case GFX1151_HID_REMAINDER_Z: val = 0; break;
        case GFX1151_HID_GLOBAL_OFFSET_X:
        case GFX1151_HID_GLOBAL_OFFSET_Y:
        case GFX1151_HID_GLOBAL_OFFSET_Z: val = 0; break;
        case GFX1151_HID_DYNAMIC_LDS_SIZE:
            val = cfg->smem > rec->shared_size ? cfg->smem - rec->shared_size : 0;
            break;
        case GFX1151_HID_GRID_DIMS: val = 3; break;
        default: break;
        }
        memcpy(karg + hd->offset, &val, hd->size < sizeof(val) ? hd->size : sizeof(val));
    }
    uint32_t nmapped = 0;
    for (uint16_t i = 0; i < rec->nparams; i++) {
        const struct gfx1151_kuda_param *prm = &rec->params[i];
        if (prm->kind != GFX1151_PARAM_POINTER)
            continue;
        if ((size_t)prm->offset + 8 > rec->kernarg_size)
            continue;
        CUdeviceptr ptr = 0;
        memcpy(&ptr, karg + prm->offset, 8);
        if (ptr == 0)
            continue;
        size_t off = 0;
        struct gfx_pool *pl = find_pool(ctx, ptr, &off);
        if (!pl) {
            slog("kuda: gfx1151 launch %s arg %u bad ptr %llx\n", rec->name,
                 i, (unsigned long long)ptr);
            goto fail;
        }
        if (pl->gva == 0) {
            size_t rem = pl->size;
            if (rem > UINT32_MAX)
                rem = UINT32_MAX;
            pl->gva = bsp_amdgpu_gpu_map_phys(pl->phy, (uint32_t)rem);
            if (pl->gva == 0) {
                slog("kuda: gfx1151 launch %s arg %u map failed (phys=%llx rem=%zu)\n",
                     rec->name, i, (unsigned long long)pl->phy, rem);
                goto fail;
            }
        }
        uint64_t gva = pl->gva + (uint64_t)off;
        memcpy(karg + prm->offset, &gva, 8);
    }
    p->nmapped = nmapped;
    uint32_t used = 0;
    for (uint16_t k = 0; k < rec->nparams; k++) {
        const struct gfx1151_kuda_param *prm = &rec->params[k];
        uint32_t end = (uint32_t)prm->offset + (uint32_t)prm->size;
        if (end > used && end <= rec->kernarg_size)
            used = end;
    }
    for (uint16_t k = 0; k < rec->nhidden; k++) {
        const struct gfx1151_kuda_hidden *hd = &rec->hidden[k];
        uint32_t end = (uint32_t)hd->offset + (uint32_t)hd->size;
        if (end > used && end <= rec->kernarg_size)
            used = end;
    }
    used = (used + 7u) & ~7u;
    if (used == 0)
        used = 8;
    if (used > rec->kernarg_size)
        used = rec->kernarg_size;
    p->desc.code = (const uint32_t *)(img + rec->code_offset);
    p->desc.code_words = rec->code_words;
    p->desc.rsrc1 = rec->rsrc1;
    p->desc.rsrc2 = rec->rsrc2;
    p->desc.rsrc3 = rec->rsrc3;
    p->desc.local_x = cfg->block[0];
    p->desc.local_y = cfg->block[1];
    p->desc.local_z = cfg->block[2];
    p->desc.groups_x = cfg->grid[0];
    p->desc.groups_y = cfg->grid[1];
    p->desc.groups_z = cfg->grid[2];
    p->desc.karg = karg;
    p->desc.karg_bytes = used;
    return KUDA_SUCCESS;
fail:
    for (uint32_t j = 0; j < nmapped; j++)
        bsp_amdgpu_gpu_unmap_phys(p->mapped[j]);
    p->nmapped = 0;
    return KUDA_ERROR_LAUNCH_OUT_OF_RESOURCES;
}

struct gfx_prof_ent {
    char name[96];
    double ms;
    unsigned calls;
};
static struct gfx_prof_ent _prof[128];
static int _nprof;
static int prof_on(void)
{
    static int v = -1;
    if (v < 0) {
        const char *e = getenv("KUDA_PROF");
        v = (e && e[0] == '1' && e[1] == '\0') ? 1 : 0;
    }
    return v;
}
static void prof_add(const char *name, double ms)
{
    if (!prof_on())
        return;
    for (int i = 0; i < _nprof; i++) {
        if (strcmp(_prof[i].name, name) == 0) {
            _prof[i].ms += ms;
            _prof[i].calls++;
            return;
        }
    }
    if (_nprof < 128) {
        strncpy(_prof[_nprof].name, name, 95);
        _prof[_nprof].name[95] = '\0';
        _prof[_nprof].ms = ms;
        _prof[_nprof].calls = 1;
        _nprof++;
    }
}
static void prof_dump(void)
{
    if (!prof_on())
        return;
    for (int i = 0; i < _nprof; i++) {
        printf("KPROF %-28s calls=%u ms=%.3f per=%.2fus\n",
               _prof[i].name, _prof[i].calls, _prof[i].ms,
               _prof[i].calls ? _prof[i].ms * 1000.0 / _prof[i].calls : 0.0);
    }
    fflush(stdout);
}

static int sync_launch(void)
{
    static int v = -1;
    if (v < 0) {
        const char *e = getenv("KUDA_SYNC_LAUNCH");
        v = (e && e[0] == '1' && e[1] == '\0') ? 1 : 0;
    }
    return v;
}

static CUresult gfx_launch(CUcontext ctx, CUfunction f, const struct kuda_launch_cfg *cfg)
{
    if (sync_launch()) {
        struct gfx_pending *p = &_pend[0];
        CUresult r = gfx_prepare(ctx, f, cfg, p);
        if (r != KUDA_SUCCESS)
            return r;
        struct timespec _t0, _t1;
        if (prof_on())
            clock_gettime(CLOCK_MONOTONIC, &_t0);
        int32_t rc = bsp_amdgpu_gpu_launch_lsize(p->desc.code,
                p->desc.code_words, p->desc.rsrc1, p->desc.rsrc2,
                p->desc.rsrc3, p->desc.local_x, p->desc.local_y,
                p->desc.local_z, p->desc.groups_x, p->desc.groups_y,
                p->desc.groups_z, p->desc.karg, p->desc.karg_bytes);
        if (prof_on()) {
            clock_gettime(CLOCK_MONOTONIC, &_t1);
            double _ms = (double)(_t1.tv_sec - _t0.tv_sec) * 1e3 +
                         (double)(_t1.tv_nsec - _t0.tv_nsec) * 1e-6;
            prof_add(f->kernel->name, _ms);
        }
        for (uint32_t j = 0; j < p->nmapped; j++)
            bsp_amdgpu_gpu_unmap_phys(p->mapped[j]);
        p->nmapped = 0;
        if (rc == 0)
            return KUDA_SUCCESS;
        slog("kuda: gfx1151 launch %s rc=%d\n", f->kernel->name, rc);
        return KUDA_ERROR_LAUNCH_FAILED;
    }
    struct gfx_pending *p = &_pend[_pend_n];
    CUresult r = gfx_prepare(ctx, f, cfg, p);
    if (r != KUDA_SUCCESS)
        return r;
    p->strict = _strict_order;
    _pend_n++;
    if (_pend_n >= pend_max())
        return gfx_submit_batch();
    return KUDA_SUCCESS;
}

static size_t total_mem_avail(struct gfx_ctx *gc)
{
    const uint64_t cap = gfx_total_mem();
    return cap > gc->used ? (size_t)(cap - gc->used) : 0;
}

static CUresult gfx_stream_nop(CUstream s) { (void)s; return KUDA_SUCCESS; }
static CUresult gfx_stream_sync(CUcontext c, CUstream s) { (void)c; (void)s; return gfx_flush(); }
static CUresult gfx_stream_wait(CUcontext c, CUstream s, CUevent e, unsigned f)
{ (void)c; (void)s; (void)e; (void)f; return KUDA_SUCCESS; }
static CUresult gfx_event_create(CUevent e) { e->be_priv = NULL; return KUDA_SUCCESS; }
static CUresult gfx_event_destroy(CUevent e) { free(e->be_priv); e->be_priv = NULL; return KUDA_SUCCESS; }
static CUresult gfx_event_record(CUevent e, CUstream s)
{
    (void)s;
    CUresult r = gfx_flush();
    if (r != KUDA_SUCCESS)
        return r;
    struct timespec *ts = (struct timespec *)e->be_priv;
    if (!ts) {
        ts = (struct timespec *)malloc(sizeof(*ts));
        if (!ts)
            return KUDA_ERROR_OUT_OF_MEMORY;
        e->be_priv = ts;
    }
    return clock_gettime(CLOCK_MONOTONIC, ts) == 0 ? KUDA_SUCCESS : KUDA_ERROR_UNKNOWN;
}
static CUresult gfx_event_nop(CUevent e) { (void)e; return KUDA_SUCCESS; }
static CUresult gfx_event_elapsed(CUevent start, CUevent end, float *ms)
{
    const struct timespec *a = (const struct timespec *)start->be_priv;
    const struct timespec *b = (const struct timespec *)end->be_priv;
    if (!a || !b)
        return KUDA_ERROR_INVALID_HANDLE;
    *ms = (float)((double)(b->tv_sec - a->tv_sec) * 1e3 +
                  (double)(b->tv_nsec - a->tv_nsec) * 1e-6);
    return KUDA_SUCCESS;
}
static CUresult gfx_graph_instantiate(CUcontext ctx, struct CUgraphExec_st *exec,
                                      const struct kuda_launch_cfg *ls, size_t n)
{
    (void)ctx; (void)exec; (void)ls; (void)n;
    return KUDA_SUCCESS;
}
static CUresult gfx_graph_exec(CUcontext ctx, struct CUgraphExec_st *exec,
                               const struct kuda_launch_cfg *ls, size_t n)
{
    (void)exec;
    for (size_t i = 0; i < n; i++) {
        if (!ls[i].func) continue;
        CUresult r = gfx_launch(ctx, ls[i].func, &ls[i]);
        if (r) return r;
    }
    return KUDA_SUCCESS;
}
static void gfx_graph_exec_destroy(CUcontext ctx, struct CUgraphExec_st *exec)
{
    (void)ctx; (void)exec;
}

static const struct kuda_backend gfx1151_backend = {
    .name = "strix.halo-gfx1151",
    .image_arch = GFX1151_KUDA_ARCH,
    .probe = gfx_probe,
    .device_name = gfx_device_name,
    .device_attr = gfx_device_attr,
    .device_total_mem = gfx_device_total_mem,
    .ctx_create = gfx_ctx_create,
    .ctx_destroy = gfx_ctx_destroy,
    .ctx_sync = gfx_ctx_sync,
    .module_load_image = gfx_module_load_image,
    .module_load = gfx_module_nop,
    .module_unload = gfx_module_nop,
    .mem_alloc = gfx_mem_alloc,
    .mem_free = gfx_mem_free,
    .mem_info = gfx_mem_info,
    .mem_dev_addr = gfx_mem_dev_addr,
    .memcpy_h2d = gfx_memcpy_h2d,
    .memcpy_d2h = gfx_memcpy_d2h,
    .memcpy_d2d = gfx_memcpy_d2d,
    .memset_d8 = gfx_memset_d8,
    .memset_d32 = gfx_memset_d32,
    .launch = gfx_launch,
    .stream_create = gfx_stream_nop,
    .stream_destroy = gfx_stream_nop,
    .stream_sync = gfx_stream_sync,
    .stream_query = gfx_stream_sync,
    .stream_wait_event = gfx_stream_wait,
    .event_create = gfx_event_create,
    .event_destroy = gfx_event_destroy,
    .event_record = gfx_event_record,
    .event_sync = gfx_event_nop,
    .event_query = gfx_event_nop,
    .event_elapsed = gfx_event_elapsed,
    .graph_instantiate = gfx_graph_instantiate,
    .graph_exec = gfx_graph_exec,
    .graph_exec_destroy = gfx_graph_exec_destroy,
};

const struct kuda_backend *kuda_backend_bsp(void)
{
    return &gfx1151_backend;
}
