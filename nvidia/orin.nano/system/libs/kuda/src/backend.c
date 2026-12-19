/*
 * backend.c - orin (GA10B, sm_87) hardware backend on libga10b.
 *
 * The ga10b_dev.h surface is either the in-process driver (libga10b) or the
 * gpud client (libga10br).  Device memory is unified DRAM (uncached CPU
 * alias + GPU VA).  Launches are queued and reach the GPU in submission
 * order by the next synchronization point: stream/context/event sync, or
 * any CPU access to device memory (those hand the L2 back first, which
 * drains the queue).  A launch that fails after queueing is reported there
 * and by every later launch.  Events time with CLOCK_MONOTONIC after
 * draining, i.e. around completed work.
 */
#include "internal.h"
#include "orin_kuda_bsp.h"
#include <ga10b/ga10b_dev.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/stat.h>
#ifdef __aarch64__
#include <arm_neon.h>

/* Read from the uncached DMA alias: Normal-NC loads cannot prefetch, so a
 * plain memcpy serializes on DRAM latency (~530 MB/s).  Eight independent
 * 16B loads in flight overlap that latency (MLP), ~4x the throughput. */
static void nc_read_copy(void *dst, const void *src, size_t n)
{
    const uint8_t *s = (const uint8_t *)src;
    uint8_t *d = (uint8_t *)dst;
    size_t i = 0;
    for (; i + 128 <= n; i += 128) {
        float64x2_t a0 = vld1q_f64((const float64_t *)(s + i));
        float64x2_t a1 = vld1q_f64((const float64_t *)(s + i + 16));
        float64x2_t a2 = vld1q_f64((const float64_t *)(s + i + 32));
        float64x2_t a3 = vld1q_f64((const float64_t *)(s + i + 48));
        float64x2_t a4 = vld1q_f64((const float64_t *)(s + i + 64));
        float64x2_t a5 = vld1q_f64((const float64_t *)(s + i + 80));
        float64x2_t a6 = vld1q_f64((const float64_t *)(s + i + 96));
        float64x2_t a7 = vld1q_f64((const float64_t *)(s + i + 112));
        vst1q_f64((float64_t *)(d + i), a0);
        vst1q_f64((float64_t *)(d + i + 16), a1);
        vst1q_f64((float64_t *)(d + i + 32), a2);
        vst1q_f64((float64_t *)(d + i + 48), a3);
        vst1q_f64((float64_t *)(d + i + 64), a4);
        vst1q_f64((float64_t *)(d + i + 80), a5);
        vst1q_f64((float64_t *)(d + i + 96), a6);
        vst1q_f64((float64_t *)(d + i + 112), a7);
    }
    for (; i + 16 <= n; i += 16)
        vst1q_f64((float64_t *)(d + i), vld1q_f64((const float64_t *)(s + i)));
    for (; i < n; i++)
        d[i] = s[i];
}
static void nc_write_copy(void *dst, const void *src, size_t n)
{
    const uint8_t *s = (const uint8_t *)src;
    uint8_t *d = (uint8_t *)dst;
    size_t i = 0;
    for (; i + 128 <= n; i += 128) {
        uint8x16_t a0 = vld1q_u8(s + i);
        uint8x16_t a1 = vld1q_u8(s + i + 16);
        uint8x16_t a2 = vld1q_u8(s + i + 32);
        uint8x16_t a3 = vld1q_u8(s + i + 48);
        uint8x16_t a4 = vld1q_u8(s + i + 64);
        uint8x16_t a5 = vld1q_u8(s + i + 80);
        uint8x16_t a6 = vld1q_u8(s + i + 96);
        uint8x16_t a7 = vld1q_u8(s + i + 112);
        vst1q_u8(d + i, a0);
        vst1q_u8(d + i + 16, a1);
        vst1q_u8(d + i + 32, a2);
        vst1q_u8(d + i + 48, a3);
        vst1q_u8(d + i + 64, a4);
        vst1q_u8(d + i + 80, a5);
        vst1q_u8(d + i + 96, a6);
        vst1q_u8(d + i + 112, a7);
    }
    for (; i + 16 <= n; i += 16)
        vst1q_u8(d + i, vld1q_u8(s + i));
    for (; i < n; i++)
        d[i] = s[i];
}
#else
static void nc_read_copy(void *dst, const void *src, size_t n)
{
    memcpy(dst, src, n);
}
static void nc_write_copy(void *dst, const void *src, size_t n)
{
    memcpy(dst, src, n);
}
#endif

struct ga10b_alloc {
    struct ga10b_alloc *next;
    uint64_t gpu_va;
    void *cpu_va;      /* uncached alias */
    size_t size;
};

struct ga10b_ctx {
    struct ga10b_alloc *allocs;
    size_t used;
    /* CPU wrote device memory since the last L2 invalidate: the GPU may
     * hold stale L2 lines for those buffers.  Syncs are on demand (only
     * around CPU writes/reads), not per launch — back-to-back launches
     * share L2 state. */
    int cpu_dirty;
    int gpu_dirty;
};

static void ga10b_alloc_release(struct ga10b_alloc *a);

static int ga10b_probe(void)
{
    /* The signed firmware set is machine-specific and staged at the
     * libga10b default path; its presence marks a GA10B machine.  Bring-up
     * itself is deferred to kuCtxCreate (it touches hardware). */
    struct stat st;
    return stat("/fs/nvidia/ga10b", &st) == 0 && S_ISDIR(st.st_mode) ? 1 : 0;
}

static CUresult ga10b_device_name(CUdevice dev, char *name, int len)
{
    (void)dev;
    strncpy(name, "Orin Nano (GA10B)", len - 1);
    name[len - 1] = '\0';
    return KUDA_SUCCESS;
}

static CUresult ga10b_device_attr(CUdevice dev, CUdevice_attribute attrib, int *pi)
{
    (void)dev;
    return kuda_ga10b_device_attr(attrib, pi);
}

static size_t ga10b_total_mem(void)
{
    uint64_t total = (uint64_t)8 << 30; /* 8GB LPDDR5 shared with the CPU */
    return total > SIZE_MAX ? SIZE_MAX : (size_t)total;
}

static CUresult ga10b_device_total_mem(CUdevice dev, size_t *bytes)
{
    (void)dev;
    *bytes = ga10b_total_mem();
    return KUDA_SUCCESS;
}

static CUresult ga10b_ctx_create(CUcontext ctx)
{
    struct ga10b_ctx *gc = (struct ga10b_ctx *)calloc(1, sizeof(*gc));
    if (!gc)
        return KUDA_ERROR_OUT_OF_MEMORY;
    if (ga10b_dev_open(NULL) != 0) {
        free(gc);
        return KUDA_ERROR_UNKNOWN; /* driver klog has the failing stage */
    }
    ctx->be_priv = gc;
    return KUDA_SUCCESS;
}

static CUresult ga10b_ctx_destroy(CUcontext ctx)
{
    struct ga10b_ctx *gc = (struct ga10b_ctx *)ctx->be_priv;
    if (gc) {
        while (gc->allocs) {
            struct ga10b_alloc *a = gc->allocs;
            gc->allocs = a->next;
            ga10b_alloc_release(a);
            free(a);
        }
        free(gc);
    }
    ctx->be_priv = NULL;
    return KUDA_SUCCESS;
}

/* A sticky queue failure means no further kernel reaches the GPU this
 * session, so it must not be reported as a per-launch timeout the caller
 * could shrug off and keep computing with. */
static CUresult ga10b_launch_error(void)
{
    return ga10b_dev_poisoned() ? KUDA_ERROR_CONTEXT_IS_DESTROYED
                                : KUDA_ERROR_LAUNCH_FAILED;
}

/* Run every queued launch to completion. */
static CUresult ga10b_drain(void)
{
    return ga10b_dev_flush() == 0 ? KUDA_SUCCESS : ga10b_launch_error();
}

static CUresult ga10b_ctx_sync(CUcontext ctx)
{
    (void)ctx;
    return ga10b_drain();
}

static CUresult ga10b_module_load_image(CUmodule mod, const void *image,
                                        size_t size_hint)
{
    return orin_module_parse(mod, image, size_hint, 1);
}

static CUresult ga10b_module_load(CUmodule mod)
{
    /* Sim descriptor modules are a sim-backend concept; the hardware path
     * only accepts binary images through module_load_image. */
    (void)mod;
    return KUDA_ERROR_NOT_SUPPORTED;
}

static CUresult ga10b_module_unload(CUmodule mod)
{
    /* libga10b keeps uploaded code/banks for the process lifetime (the g2dd
     * model); the host-side image copy is freed by the core. */
    (void)mod;
    return KUDA_SUCCESS;
}

static CUresult ga10b_mem_alloc(CUcontext ctx, CUdeviceptr *dptr, size_t n)
{
    struct ga10b_ctx *gc = (struct ga10b_ctx *)ctx->be_priv;
    if (n > UINT32_MAX)
        return KUDA_ERROR_OUT_OF_MEMORY;
    struct ga10b_alloc *a = (struct ga10b_alloc *)calloc(1, sizeof(*a));
    if (!a)
        return KUDA_ERROR_OUT_OF_MEMORY;
    /* the driver zero-fills through the CPU alias; flush any dirty L2 lines
     * a previous life of these pool pages may have left */
    ga10b_dev_sync_to_cpu();
    gc->gpu_dirty = 0;
    if (ga10b_dev_alloc((uint32_t)n, &a->cpu_va, &a->gpu_va) != 0) {
        free(a);
        return KUDA_ERROR_OUT_OF_MEMORY;
    }
    a->size = n;
    a->next = gc->allocs;
    gc->allocs = a;
    gc->used += n;
    gc->cpu_dirty = 1; /* ga10b_dev_alloc zero-fills through the CPU alias */
    *dptr = (CUdeviceptr)a->gpu_va;
    return KUDA_SUCCESS;
}

static void ga10b_alloc_release(struct ga10b_alloc *a)
{
    ga10b_dev_free(a->cpu_va, a->gpu_va, (uint32_t)a->size);
}

static CUresult ga10b_mem_free(CUcontext ctx, CUdeviceptr dptr)
{
    struct ga10b_ctx *gc = (struct ga10b_ctx *)ctx->be_priv;
    struct ga10b_alloc **pp = &gc->allocs;
    while (*pp && (CUdeviceptr)(*pp)->gpu_va != dptr)
        pp = &(*pp)->next;
    if (!*pp)
        return KUDA_ERROR_INVALID_VALUE;
    struct ga10b_alloc *a = *pp;
    *pp = a->next;
    gc->used -= a->size;
    ga10b_alloc_release(a);
    free(a);
    return KUDA_SUCCESS;
}

static CUresult ga10b_mem_info(CUcontext ctx, size_t *free, size_t *total)
{
    struct ga10b_ctx *gc = (struct ga10b_ctx *)ctx->be_priv;
    *total = ga10b_total_mem();
    *free = *total - gc->used;
    return KUDA_SUCCESS;
}

/* CPU alias of [dptr, dptr+n) if it lies inside one live allocation. */
static void *ga10b_range(CUcontext ctx, CUdeviceptr dptr, size_t n)
{
    struct ga10b_ctx *gc = (struct ga10b_ctx *)ctx->be_priv;
    for (struct ga10b_alloc *a = gc->allocs; a; a = a->next) {
        CUdeviceptr base = (CUdeviceptr)a->gpu_va;
        if (dptr >= base && dptr - base <= a->size &&
            n <= a->size - (size_t)(dptr - base))
            return (uint8_t *)a->cpu_va + (size_t)(dptr - base);
    }
    return NULL;
}

/* CPU -> GPU handoff for buffers the GPU may have written: L2 invalidate
 * only drops CLEAN lines, so dirty GPU results must be flushed back first
 * or the GPU would re-read its own stale L2 data over the CPU's DRAM write
 * (in-place kernels).  g2dd's fixed-direction canvases never hit this.
 * The dsb drains the CPU store buffer to PoC first: the DMA pool alias is
 * Normal-NC, so without it buffered CPU stores can race the GPU's L2
 * writeback / invalidate and land in DRAM out of order. */
static void ga10b_cpu_write_begin(CUcontext ctx)
{
    struct ga10b_ctx *gc = (struct ga10b_ctx *)ctx->be_priv;
    __asm__ volatile("dsb sy" ::: "memory");
    if (gc->gpu_dirty) {
        ga10b_dev_sync_to_cpu();
        gc->gpu_dirty = 0;
    }
    gc->cpu_dirty = 1;
}

static CUresult ga10b_memcpy_h2d(CUcontext ctx, CUdeviceptr dst, const void *src, size_t n)
{
    void *p = ga10b_range(ctx, dst, n);
    if (!p)
        return KUDA_ERROR_INVALID_VALUE;
    /* NC streaming write measured faster than cached-alias write+clean
     * (7.3 vs 6.1 GB/s: write-allocate reads + clean overhead) */
    ga10b_cpu_write_begin(ctx);
    nc_write_copy(p, src, n);
    return KUDA_SUCCESS;
}

/* CPU read of device memory: GPU L2 flush puts the data in DRAM, then the
 * MLP-unrolled NC copy overlaps DRAM read latency. */
static int ga10b_dev_read(CUcontext ctx, void *dst, CUdeviceptr src, size_t n)
{
    if (ga10b_dev_sync_to_cpu() != 0)
        return -1; /* a queued launch failed: the data is not there */
    ((struct ga10b_ctx *)ctx->be_priv)->gpu_dirty = 0;
    __asm__ volatile("dsb sy" ::: "memory");
    void *p = ga10b_range(ctx, src, n);
    if (p != NULL)
        nc_read_copy(dst, p, n);
    return 0;
}

static CUresult ga10b_memcpy_d2h(CUcontext ctx, void *dst, CUdeviceptr src, size_t n)
{
    if (!ga10b_range(ctx, src, n))
        return KUDA_ERROR_INVALID_VALUE;
    return ga10b_dev_read(ctx, dst, src, n) == 0 ? KUDA_SUCCESS
                                                 : ga10b_launch_error();
}

static CUresult ga10b_memcpy_d2d(CUcontext ctx, CUdeviceptr dst, CUdeviceptr src, size_t n)
{
    void *d = ga10b_range(ctx, dst, n);
    void *s = ga10b_range(ctx, src, n);
    if (!d || !s) {
        printf("DBG d2d fail dst=%llx src=%llx n=%zu d=%p s=%p\n",
               (unsigned long long)dst, (unsigned long long)src, n, d, s);
        for (struct ga10b_alloc *a = ((struct ga10b_ctx *)ctx->be_priv)->allocs;
             a; a = a->next)
            printf("DBG   alloc base=%llx size=%zu\n",
                   (unsigned long long)a->gpu_va, (size_t)a->size);
        return KUDA_ERROR_INVALID_VALUE;
    }
    ga10b_dev_sync_to_cpu();
    ((struct ga10b_ctx *)ctx->be_priv)->gpu_dirty = 0;
    __asm__ volatile("dsb sy" ::: "memory");
    /* NC source reads benefit from MLP; overlapping ranges keep memmove. */
    uint8_t *dl = (uint8_t *)d, *sl = (uint8_t *)s;
    if (dl + n <= sl || sl + n <= dl)
        nc_read_copy(d, s, n);
    else
        memmove(d, s, n);
    ((struct ga10b_ctx *)ctx->be_priv)->cpu_dirty = 1;
    return KUDA_SUCCESS;
}

static CUresult ga10b_memset_d8(CUcontext ctx, CUdeviceptr dst, unsigned char v, size_t n)
{
    void *p = ga10b_range(ctx, dst, n);
    if (!p)
        return KUDA_ERROR_INVALID_VALUE;
    ga10b_cpu_write_begin(ctx);
    memset(p, v, n);
    return KUDA_SUCCESS;
}

static CUresult ga10b_memset_d32(CUcontext ctx, CUdeviceptr dst, unsigned int v, size_t n)
{
    if (n > SIZE_MAX / sizeof(uint32_t) || (dst & 3))
        return KUDA_ERROR_INVALID_VALUE;
    void *p = ga10b_range(ctx, dst, n * sizeof(uint32_t));
    if (!p)
        return KUDA_ERROR_INVALID_VALUE;
    ga10b_cpu_write_begin(ctx);
    uint32_t *w = (uint32_t *)p;
    for (size_t i = 0; i < n; i++)
        w[i] = v;
    return KUDA_SUCCESS;
}

static CUresult ga10b_launch(CUcontext ctx, CUfunction f, const struct kuda_launch_cfg *cfg)
{
    (void)ctx;
    const struct kuda_kernel_info *k = f->kernel;
    if (cfg->smem < k->shared_size)
        return KUDA_ERROR_INVALID_VALUE;
    uint32_t dyn = cfg->smem - k->shared_size;
    ga10b_module_t *m = (ga10b_module_t *)f->mod->be_priv;
    int kid = f->be_id;
    if (kid < 0) {
        kid = ga10b_module_kernel(m, k->name);
        if (kid < 0)
            return KUDA_ERROR_NOT_FOUND;
        f->be_id = kid;
    }
    /* The core packed the params into the cbank0 window; hand the driver
     * pointers back into it, one per ordinal. */
    void *args[KUDA_MAX_PARAMS];
    for (unsigned i = 0; i < k->nparams; i++)
        args[i] = (uint8_t *)cfg->params + k->params[i].offset;
    struct ga10b_ctx *gc = (struct ga10b_ctx *)ctx->be_priv;
    if (gc->cpu_dirty) {
        __asm__ volatile("dsb sy" ::: "memory");
        ga10b_dev_sync_to_gpu();
        gc->cpu_dirty = 0;
    }
    int r = ga10b_dev_launch_async(m, kid, cfg->grid, cfg->block, args, dyn);
    if (r == 0) {
        gc->gpu_dirty = 1;
        return KUDA_SUCCESS;
    }
    return ga10b_launch_error();
}

static CUresult ga10b_stream_create(CUstream s)
{
    (void)s;
    return KUDA_SUCCESS;
}

static CUresult ga10b_stream_destroy(CUstream s)
{
    (void)s;
    return KUDA_SUCCESS;
}

static CUresult ga10b_stream_sync(CUcontext ctx, CUstream s)
{
    (void)ctx;
    (void)s;
    return ga10b_drain();
}

static CUresult ga10b_stream_query(CUcontext ctx, CUstream s)
{
    (void)ctx;
    (void)s;
    return ga10b_drain();
}

static CUresult ga10b_stream_wait_event(CUcontext ctx, CUstream s, CUevent ev, unsigned flags)
{
    (void)ctx;
    (void)s;
    (void)ev;
    (void)flags;
    return KUDA_SUCCESS; /* one queue, in order: the event precedes what follows */
}

static CUresult ga10b_event_create(CUevent ev)
{
    ev->be_priv = NULL;
    return KUDA_SUCCESS;
}

static CUresult ga10b_event_destroy(CUevent ev)
{
    free(ev->be_priv);
    ev->be_priv = NULL;
    return KUDA_SUCCESS;
}

static CUresult ga10b_event_record(CUevent ev, CUstream s)
{
    (void)s;
    /* the event marks the point where the work queued so far has finished */
    CUresult r = ga10b_drain();
    if (r != KUDA_SUCCESS)
        return r;
    struct timespec now;
    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0)
        return KUDA_ERROR_UNKNOWN;
    struct timespec *ts = (struct timespec *)ev->be_priv;
    if (!ts) {
        ts = (struct timespec *)malloc(sizeof(*ts));
        if (!ts)
            return KUDA_ERROR_OUT_OF_MEMORY;
        ev->be_priv = ts;
    }
    *ts = now;
    return KUDA_SUCCESS;
}

static CUresult ga10b_event_sync(CUevent ev)
{
    (void)ev;
    return KUDA_SUCCESS; /* recording drained the queue */
}

static CUresult ga10b_event_query(CUevent ev)
{
    (void)ev;
    return KUDA_SUCCESS;
}

static CUresult ga10b_event_elapsed(CUevent a, CUevent b, float *ms)
{
    const struct timespec *ta = (const struct timespec *)a->be_priv;
    const struct timespec *tb = (const struct timespec *)b->be_priv;
    if (!ta || !tb)
        return KUDA_ERROR_INVALID_HANDLE; /* never recorded */
    *ms = (float)((double)(tb->tv_sec - ta->tv_sec) * 1e3 +
                  (double)(tb->tv_nsec - ta->tv_nsec) * 1e-6);
    return KUDA_SUCCESS;
}

/* ---- graph batch submission ----
 * instantiate resolves every node's kernel id once and pre-builds the
 * per-node launch state in the driver (QMD templates on the in-process
 * path); exec replays the topologically ordered batch with one doorbell.
 * Empty (join) nodes carry dependencies only and submit no GPU work. */

struct ga10b_graph_priv {
    ga10b_graph_t *devg;          /* driver-side pre-built batch, or NULL */
    ga10b_dev_graph_node_t *nodes;
    size_t n;
};

static CUresult ga10b_graph_instantiate(CUcontext ctx, struct CUgraphExec_st *exec,
                                        const struct kuda_launch_cfg *launches, size_t n)
{
    (void)ctx;
    struct ga10b_graph_priv *gp = (struct ga10b_graph_priv *)calloc(1, sizeof(*gp));
    if (!gp)
        return KUDA_ERROR_OUT_OF_MEMORY;
    gp->n = n;
    if (n) {
        gp->nodes = (ga10b_dev_graph_node_t *)calloc(n, sizeof(*gp->nodes));
        if (!gp->nodes) {
            free(gp);
            return KUDA_ERROR_OUT_OF_MEMORY;
        }
    }
    CUresult r = KUDA_SUCCESS;
    for (size_t i = 0; i < n; i++) {
        const struct kuda_launch_cfg *cfg = &launches[i];
        ga10b_dev_graph_node_t *nd = &gp->nodes[i];
        if (!cfg->func)
            continue; /* empty join node */
        const struct kuda_kernel_info *k = cfg->func->kernel;
        if (cfg->smem < k->shared_size) {
            r = KUDA_ERROR_INVALID_VALUE;
            goto fail;
        }
        ga10b_module_t *m = (ga10b_module_t *)cfg->func->mod->be_priv;
        int kid = cfg->func->be_id;
        if (kid < 0) {
            kid = ga10b_module_kernel(m, k->name);
            if (kid < 0) {
                r = KUDA_ERROR_NOT_FOUND;
                goto fail;
            }
            cfg->func->be_id = kid;
        }
        nd->m = m;
        nd->kernel = kid;
        for (unsigned d = 0; d < 3; d++) {
            nd->grid[d] = cfg->grid[d];
            nd->block[d] = cfg->block[d];
        }
        nd->dyn_smem = cfg->smem - k->shared_size;
        nd->params = cfg->params;
        nd->params_size = (uint32_t)cfg->params_size;
    }
    gp->devg = ga10b_dev_graph_instantiate(gp->nodes, (uint32_t)n);
    /* devg NULL (e.g. allocation failure): exec falls back to per-node
     * async launches, which the driver still batches into one RPC/flush */
    exec->be_priv = gp;
    return KUDA_SUCCESS;
fail:
    free(gp->nodes);
    free(gp);
    return r;
}

static CUresult ga10b_graph_exec(CUcontext ctx, struct CUgraphExec_st *exec,
                                 const struct kuda_launch_cfg *launches, size_t n)
{
    struct ga10b_graph_priv *gp = (struct ga10b_graph_priv *)exec->be_priv;
    struct ga10b_ctx *gc = (struct ga10b_ctx *)ctx->be_priv;
    /* SetParams reallocates the node's parameter window: refresh the borrowed
     * pointers from the launch array the core just filled */
    for (size_t i = 0; i < n; i++) {
        gp->nodes[i].params = launches[i].params;
        gp->nodes[i].params_size = (uint32_t)launches[i].params_size;
    }
    if (gc->cpu_dirty) {
        __asm__ volatile("dsb sy" ::: "memory");
        ga10b_dev_sync_to_gpu();
        gc->cpu_dirty = 0;
    }
    if (gp->devg) {
        int r = ga10b_dev_graph_exec(gp->devg, gp->nodes);
        if (r == 0) {
            gc->gpu_dirty = 1;
            return KUDA_SUCCESS;
        }
        return ga10b_launch_error();
    }
    for (size_t i = 0; i < n; i++) {
        const ga10b_dev_graph_node_t *nd = &gp->nodes[i];
        if (!nd->m)
            continue;
        const struct kuda_kernel_info *k = launches[i].func->kernel;
        void *args[KUDA_MAX_PARAMS];
        for (unsigned p = 0; p < k->nparams; p++)
            args[p] = (uint8_t *)nd->params + k->params[p].offset;
        gc->gpu_dirty = 1;
        if (ga10b_dev_launch_async(nd->m, nd->kernel, nd->grid, nd->block,
                                   args, nd->dyn_smem) != 0)
            return ga10b_launch_error();
    }
    return ga10b_drain();
}

static void ga10b_graph_exec_destroy(CUcontext ctx, struct CUgraphExec_st *exec)
{
    (void)ctx;
    struct ga10b_graph_priv *gp = (struct ga10b_graph_priv *)exec->be_priv;
    if (gp) {
        ga10b_dev_graph_destroy(gp->devg);
        free(gp->nodes);
        free(gp);
    }
    exec->be_priv = NULL;
}

static const struct kuda_backend ga10b_backend = {
    .name = "orin-ga10b",
    .image_arch = KUDA_GA10B_SM,
    .probe = ga10b_probe,
    .device_name = ga10b_device_name,
    .device_attr = ga10b_device_attr,
    .device_total_mem = ga10b_device_total_mem,
    .ctx_create = ga10b_ctx_create,
    .ctx_destroy = ga10b_ctx_destroy,
    .ctx_sync = ga10b_ctx_sync,
    .module_load_image = ga10b_module_load_image,
    .module_load = ga10b_module_load,
    .module_unload = ga10b_module_unload,
    .mem_alloc = ga10b_mem_alloc,
    .mem_free = ga10b_mem_free,
    .mem_info = ga10b_mem_info,
    .memcpy_h2d = ga10b_memcpy_h2d,
    .memcpy_d2h = ga10b_memcpy_d2h,
    .memcpy_d2d = ga10b_memcpy_d2d,
    .memset_d8 = ga10b_memset_d8,
    .memset_d32 = ga10b_memset_d32,
    .launch = ga10b_launch,
    .stream_create = ga10b_stream_create,
    .stream_destroy = ga10b_stream_destroy,
    .stream_sync = ga10b_stream_sync,
    .stream_query = ga10b_stream_query,
    .stream_wait_event = ga10b_stream_wait_event,
    .event_create = ga10b_event_create,
    .event_destroy = ga10b_event_destroy,
    .event_record = ga10b_event_record,
    .event_sync = ga10b_event_sync,
    .event_query = ga10b_event_query,
    .event_elapsed = ga10b_event_elapsed,
    .graph_instantiate = ga10b_graph_instantiate,
    .graph_exec = ga10b_graph_exec,
    .graph_exec_destroy = ga10b_graph_exec_destroy,
};

const struct kuda_backend *kuda_backend_bsp(void)
{
    return &ga10b_backend;
}