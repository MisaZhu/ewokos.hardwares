#include "internal.h"
#include "q8b_kuda_image.h"
#include <adreno/adreno_prog.h>
#include <g2dclient/g2dclient.h>
#include <ewoksys/klog.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define Q8B_TOTAL_MEM ((uint64_t)8 << 30)
#define Q8B_UNIFORM_BYTES 256u
/* a launch of at most this many workgroups waits for the next launch (or
   the next sync point) and shares its driver round trip */
#define Q8B_BATCH_SMALL_GROUPS 128u
#define Q8B_POOL_BYTES (64u * 1024u * 1024u)
#define Q8B_POOL_MIN_ALLOC (1024u * 1024u)
#define Q8B_POOL_ALIGN 256u
/* Every direct (non-pool) allocation is its own shm segment and consumes
   one of the kernel's SHM_MAX (128) per-process attach slots, shared with
   the uniform segment, pools and transient program uploads. Models with
   many sub-MB tensors (gemma4: 125 of them) exhaust the table mid-load;
   past this budget new allocations sub-allocate from a pool instead. */
#define Q8B_DIRECT_ALLOC_MAX 96u

struct q8b_pool {
    struct q8b_pool *next;
    int shm_id;
    uint32_t *va;
    ewokos_addr_t phy;
    size_t size;
    size_t used;
};

struct q8b_alloc {
    struct q8b_alloc *next;
    struct q8b_pool *pool;
    int shm_id;
    uint32_t *va;
    ewokos_addr_t phy;
    size_t size;
};

typedef char q8b_batch_uniforms_fit[Q8B_UNIFORM_BYTES / 4u <= G2D_CL_BATCH_UNIFORMS ? 1 : -1];

struct q8b_ctx {
    struct q8b_alloc *allocs;
    struct q8b_pool *pools;
    size_t used;
    unsigned ndirect; /* direct segments attached, see Q8B_DIRECT_ALLOC_MAX */
    int uniform_shm;
    uint32_t *uniform;
    ewokos_addr_t uniform_phy;
    int sync;   /* run every launch to completion */
    int pool_always;
    int queued; /* a launch may still be running */
    int batch;  /* hold small launches back, see Q8B_BATCH_SMALL_GROUPS */
    uint32_t npending;
    g2d_cl_batch_entry_t pending[G2D_CL_BATCH_MAX];
};

CUresult q8b_module_parse(CUmodule mod, const void *image, size_t size_hint,
                          int upload);

static size_t total_mem(void)
{
    return Q8B_TOTAL_MEM > SIZE_MAX ? SIZE_MAX : (size_t)Q8B_TOTAL_MEM;
}

static int q8b_probe(void)
{
    const char *enable = getenv("ADRENO_ENABLE");
    if (enable != NULL && enable[0] == '0' && enable[1] == '\0') {
        klog("kuda: ADRENO_ENABLE=0, staying on the CPU simulator\n");
        return 0;
    }
    uint32_t version = 0;
    int rc = g2d_get_version(&version);
    klog("kuda: g2d probe rc=%d version=%u\n", rc, version);
    return rc == G2D_OK && version == 690 ? 1 : 0;
}

static CUresult q8b_device_name(CUdevice dev, char *name, int len)
{
    (void)dev;
    strncpy(name, "Adreno 690 (QCOM8GEN3)", (size_t)len - 1);
    name[len - 1] = '\0';
    return KUDA_SUCCESS;
}

static CUresult q8b_device_attr(CUdevice dev, CUdevice_attribute attrib, int *pi)
{
    (void)dev;
    switch (attrib) {
    case KU_DEVICE_ATTRIBUTE_MAX_THREADS_PER_BLOCK:
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_X:
        *pi = 1024;
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_Y:
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_Z:
        *pi = 256;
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
    case KU_DEVICE_ATTRIBUTE_MAX_SHARED_MEMORY_PER_MULTIPROCESSOR:
        *pi = 32768;
        break;
    case KU_DEVICE_ATTRIBUTE_TOTAL_CONSTANT_MEMORY:
        *pi = 65536;
        break;
    case KU_DEVICE_ATTRIBUTE_WARP_SIZE:
        *pi = 64;
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_REGISTERS_PER_BLOCK:
    case KU_DEVICE_ATTRIBUTE_MAX_REGISTERS_PER_MULTIPROCESSOR:
        *pi = 65536;
        break;
    case KU_DEVICE_ATTRIBUTE_CLOCK_RATE: {
        uint32_t hz = 0;
        if (g2d_get_clock(&hz) != G2D_OK)
            return KUDA_ERROR_NOT_SUPPORTED;
        *pi = (int)(hz / 1000u);
        break;
    }
    case KU_DEVICE_ATTRIBUTE_MULTIPROCESSOR_COUNT:
        *pi = 8;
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
        *pi = 4096;
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCKS_PER_MULTIPROCESSOR:
        *pi = 32;
        break;
    case KU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MAJOR:
        *pi = 6;
        break;
    case KU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MINOR:
        *pi = 0;
        break;
    default:
        return KUDA_ERROR_INVALID_VALUE;
    }
    return KUDA_SUCCESS;
}

CUresult kuda_sim_device_attr(CUdevice_attribute attrib, int *pi)
{
    return q8b_device_attr(0, attrib, pi);
}

static CUresult q8b_device_total_mem(CUdevice dev, size_t *bytes)
{
    (void)dev;
    *bytes = total_mem();
    return KUDA_SUCCESS;
}

/* A launch is only queued on the GPU (g2d_cl_dispatch_deferred); collect it
   before the CPU touches device memory or anything it references goes away. */
static CUresult q8b_flush(struct q8b_ctx *qc, int finish)
{
    uint32_t n = qc->npending;
    int rc;
    if (!n && !(finish && qc->queued))
        return KUDA_SUCCESS;
    qc->npending = 0;
    rc = n ? g2d_cl_dispatch_batch(qc->pending, n, finish) : g2d_cl_finish();
    qc->queued = rc == G2D_OK && !finish;
    if (rc != G2D_OK) {
        klog("kuda: queued launch failed rc=%d pending=%u\n", rc, n);
        if (n)
            g2d_cl_finish(); /* settle whatever part of the batch did start */
        return KUDA_ERROR_LAUNCH_FAILED;
    }
    return KUDA_SUCCESS;
}

static CUresult q8b_finish(struct q8b_ctx *qc)
{
    return qc ? q8b_flush(qc, 1) : KUDA_SUCCESS;
}

static CUresult q8b_ctx_create(CUcontext ctx)
{
    struct q8b_ctx *qc = (struct q8b_ctx *)calloc(1, sizeof(*qc));
    if (!qc)
        return KUDA_ERROR_OUT_OF_MEMORY;
    qc->uniform_shm = -1;
    if (g2d_shm_alloc_phy(Q8B_UNIFORM_BYTES, &qc->uniform_shm,
                          &qc->uniform, &qc->uniform_phy) != 0) {
        free(qc);
        return KUDA_ERROR_OUT_OF_MEMORY;
    }
    /* KUDA_Q8B_SYNC=1: every launch runs to completion (A/B and debugging) */
    const char *sync = getenv("KUDA_Q8B_SYNC");
    qc->sync = sync && *sync && *sync != '0';
    /* KUDA_Q8B_BATCH=0: every launch gets its own driver round trip */
    const char *batch = getenv("KUDA_Q8B_BATCH");
    qc->batch = !qc->sync && !(batch && *batch == '0');
    const char *pool = getenv("KUDA_Q8B_POOL");
    qc->pool_always = pool && *pool && *pool != '0';
    ctx->be_priv = qc;
    return KUDA_SUCCESS;
}

static void free_alloc(struct q8b_alloc *a)
{
    if (!a->pool)
        g2d_shm_free(a->va);
    free(a);
}

static CUresult q8b_ctx_destroy(CUcontext ctx)
{
    struct q8b_ctx *qc = (struct q8b_ctx *)ctx->be_priv;
    q8b_finish(qc);
    while (qc->allocs) {
        struct q8b_alloc *a = qc->allocs;
        qc->allocs = a->next;
        free_alloc(a);
    }
    if (qc->uniform)
        g2d_shm_free(qc->uniform);
    while (qc->pools) {
        struct q8b_pool *pool = qc->pools;
        qc->pools = pool->next;
        g2d_shm_free(pool->va);
        free(pool);
    }
    free(qc);
    ctx->be_priv = NULL;
    return KUDA_SUCCESS;
}

static CUresult q8b_ctx_sync(CUcontext ctx)
{
    return q8b_finish((struct q8b_ctx *)ctx->be_priv);
}

static CUresult q8b_module_load_image(CUmodule mod, const void *image,
                                      size_t size_hint)
{
    return q8b_module_parse(mod, image, size_hint, 1);
}

static CUresult q8b_module_load(CUmodule mod)
{
    (void)mod;
    return KUDA_SUCCESS;
}

static CUresult q8b_module_unload(CUmodule mod)
{
    struct q8b_module_state {
        uint32_t count;
        int handles[];
    } *state = (void *)mod->be_priv;
    if (state) {
        if (mod->ctx)
            q8b_finish((struct q8b_ctx *)mod->ctx->be_priv);
        for (uint32_t i = 0; i < state->count; i++) {
            if (state->handles[i] >= 0) {
                g2d_cl_program_free_req_t req = { state->handles[i] };
                g2d_cl_program_free(&req);
            }
        }
        free(state);
        mod->be_priv = NULL;
    }
    return KUDA_SUCCESS;
}

static CUresult q8b_mem_alloc(CUcontext ctx, CUdeviceptr *dptr, size_t bytes)
{
    struct q8b_ctx *qc = (struct q8b_ctx *)ctx->be_priv;
    if (bytes > UINT32_MAX || bytes > total_mem() - qc->used)
        return KUDA_ERROR_OUT_OF_MEMORY;
    struct q8b_alloc *a = (struct q8b_alloc *)calloc(1, sizeof(*a));
    if (!a)
        return KUDA_ERROR_OUT_OF_MEMORY;
    a->shm_id = -1;
    a->size = bytes;
    if (qc->pool_always || qc->pools || bytes >= Q8B_POOL_MIN_ALLOC ||
        qc->ndirect >= Q8B_DIRECT_ALLOC_MAX) {
        size_t aligned = (bytes + Q8B_POOL_ALIGN - 1) & ~(Q8B_POOL_ALIGN - 1);
        struct q8b_pool *pool = qc->pools;
        while (pool && aligned > pool->size - pool->used)
            pool = pool->next;
        if (!pool) {
            size_t pool_size = aligned > Q8B_POOL_BYTES ? aligned : Q8B_POOL_BYTES;
            pool = (struct q8b_pool *)calloc(1, sizeof(*pool));
            if (!pool) {
                free(a);
                return KUDA_ERROR_OUT_OF_MEMORY;
            }
            pool->shm_id = -1;
            int rc = g2d_shm_alloc_phy((uint32_t)pool_size, &pool->shm_id,
                                       &pool->va, &pool->phy);
            if (rc != 0 && pool_size != aligned) {
                pool_size = aligned;
                rc = g2d_shm_alloc_phy((uint32_t)pool_size, &pool->shm_id,
                                       &pool->va, &pool->phy);
            }
            if (rc != 0) {
                klog("kuda: %zu-byte pool alloc failed for bytes=%zu used=%llu\n",
                     pool_size, bytes, (unsigned long long)qc->used);
                free(pool);
                free(a);
                return KUDA_ERROR_OUT_OF_MEMORY;
            }
            pool->size = pool_size;
            pool->next = qc->pools;
            qc->pools = pool;
        }
        a->pool = pool;
        a->shm_id = pool->shm_id;
        a->va = (uint32_t *)((uint8_t *)pool->va + pool->used);
        a->phy = pool->phy + pool->used;
        pool->used += aligned;
    } else if (g2d_shm_alloc_phy((uint32_t)bytes, &a->shm_id, &a->va, &a->phy) != 0) {
        klog("kuda: shm alloc failed bytes=%zu used=%llu\n",
             bytes, (unsigned long long)qc->used);
        free(a);
        return KUDA_ERROR_OUT_OF_MEMORY;
    } else {
        qc->ndirect++;
    }
    a->next = qc->allocs;
    qc->allocs = a;
    qc->used += bytes;
    *dptr = (CUdeviceptr)(uintptr_t)a->va;
    return KUDA_SUCCESS;
}

static struct q8b_alloc *find_range(CUcontext ctx, CUdeviceptr ptr, size_t bytes,
                                    size_t *offset)
{
    struct q8b_ctx *qc = (struct q8b_ctx *)ctx->be_priv;
    for (struct q8b_alloc *a = qc->allocs; a; a = a->next) {
        uintptr_t base = (uintptr_t)a->va;
        if (ptr >= base && ptr - base <= a->size &&
            bytes <= a->size - (size_t)(ptr - base)) {
            *offset = (size_t)(ptr - base);
            return a;
        }
    }
    return NULL;
}

static CUresult q8b_mem_free(CUcontext ctx, CUdeviceptr dptr)
{
    struct q8b_ctx *qc = (struct q8b_ctx *)ctx->be_priv;
    q8b_finish(qc);
    for (struct q8b_alloc **pp = &qc->allocs; *pp; pp = &(*pp)->next) {
        struct q8b_alloc *a = *pp;
        if ((CUdeviceptr)(uintptr_t)a->va == dptr) {
            *pp = a->next;
            qc->used -= a->size;
            free_alloc(a);
            return KUDA_SUCCESS;
        }
    }
    return KUDA_ERROR_INVALID_VALUE;
}

static CUresult q8b_mem_info(CUcontext ctx, size_t *free_bytes, size_t *total)
{
    struct q8b_ctx *qc = (struct q8b_ctx *)ctx->be_priv;
    *total = total_mem();
    *free_bytes = *total - qc->used;
    return KUDA_SUCCESS;
}

static CUresult q8b_memcpy_h2d(CUcontext ctx, CUdeviceptr dst, const void *src,
                               size_t bytes)
{
    CUresult fr = q8b_finish((struct q8b_ctx *)ctx->be_priv);
    if (fr != KUDA_SUCCESS)
        return fr;
    size_t off;
    if (!find_range(ctx, dst, bytes, &off))
        return KUDA_ERROR_INVALID_VALUE;
    memcpy((void *)(uintptr_t)dst, src, bytes);
    (void)off;
    return KUDA_SUCCESS;
}

static CUresult q8b_memcpy_d2h(CUcontext ctx, void *dst, CUdeviceptr src,
                               size_t bytes)
{
    CUresult fr = q8b_finish((struct q8b_ctx *)ctx->be_priv);
    if (fr != KUDA_SUCCESS)
        return fr;
    size_t off;
    if (!find_range(ctx, src, bytes, &off))
        return KUDA_ERROR_INVALID_VALUE;
    memcpy(dst, (const void *)(uintptr_t)src, bytes);
    (void)off;
    return KUDA_SUCCESS;
}

static CUresult q8b_memcpy_d2d(CUcontext ctx, CUdeviceptr dst, CUdeviceptr src,
                               size_t bytes)
{
    CUresult fr = q8b_finish((struct q8b_ctx *)ctx->be_priv);
    if (fr != KUDA_SUCCESS)
        return fr;
    size_t dst_off, src_off;
    if (!find_range(ctx, dst, bytes, &dst_off) ||
        !find_range(ctx, src, bytes, &src_off))
        return KUDA_ERROR_INVALID_VALUE;
    memmove((void *)(uintptr_t)dst, (const void *)(uintptr_t)src, bytes);
    return KUDA_SUCCESS;
}

static CUresult q8b_memset_d8(CUcontext ctx, CUdeviceptr dst, unsigned char v,
                              size_t bytes)
{
    CUresult fr = q8b_finish((struct q8b_ctx *)ctx->be_priv);
    if (fr != KUDA_SUCCESS)
        return fr;
    size_t off;
    if (!find_range(ctx, dst, bytes, &off))
        return KUDA_ERROR_INVALID_VALUE;
    memset((void *)(uintptr_t)dst, v, bytes);
    return KUDA_SUCCESS;
}

static CUresult q8b_memset_d32(CUcontext ctx, CUdeviceptr dst, unsigned int v,
                               size_t count)
{
    size_t off;
    CUresult fr = q8b_finish((struct q8b_ctx *)ctx->be_priv);
    if (fr != KUDA_SUCCESS)
        return fr;
    if ((dst & 3u) || count > SIZE_MAX / 4u ||
        !find_range(ctx, dst, count * 4u, &off))
        return KUDA_ERROR_INVALID_VALUE;
    uint32_t *p = (uint32_t *)(uintptr_t)dst;
    for (size_t i = 0; i < count; i++)
        p[i] = v;
    return KUDA_SUCCESS;
}

static uint32_t read32(const void *base, uint32_t off)
{
    uint32_t v;
    memcpy(&v, (const uint8_t *)base + off, 4);
    return v;
}

static CUresult q8b_launch(CUcontext ctx, CUfunction f,
                           const struct kuda_launch_cfg *cfg)
{
    struct q8b_ctx *qc = (struct q8b_ctx *)ctx->be_priv;
    if (f->be_id < 0)
        f->be_id = (int)(f->kernel - f->mod->kernels);
    unsigned index = (unsigned)f->be_id;
    if (index >= (unsigned)f->mod->nkernels)
        return KUDA_ERROR_INVALID_HANDLE;
    const uint8_t *records = f->mod->image_copy + sizeof(struct q8b_kuda_header);
    const struct q8b_kuda_record *rec =
        (const struct q8b_kuda_record *)(records + index * sizeof(*rec));
    const struct {
        uint32_t count;
        int handles[];
    } *state = (const void *)f->mod->be_priv;
    if (!state || state->handles[index] < 0 || cfg->smem > rec->shared_size)
        return KUDA_ERROR_NOT_SUPPORTED;

    g2d_cl_dispatch_req_t req;
    uint32_t local = rec->local_size[0] * rec->local_size[1] * rec->local_size[2];
    uint64_t gx = (uint64_t)cfg->grid[0] * cfg->block[0];
    uint64_t gy = (uint64_t)cfg->grid[1] * cfg->block[1];
    uint64_t gz = (uint64_t)cfg->grid[2] * cfg->block[2];
    uint32_t groups[3] = {
        (uint32_t)((gx + rec->local_size[0] - 1) / rec->local_size[0]),
        (uint32_t)((gy + rec->local_size[1] - 1) / rec->local_size[1]),
        (uint32_t)((gz + rec->local_size[2] - 1) / rec->local_size[2])
    };
    if (gx > UINT32_MAX || gy > UINT32_MAX || gz > UINT32_MAX)
        return KUDA_ERROR_LAUNCH_OUT_OF_RESOURCES;
    if (rec->rows_per_group) {
        /* the kernel covers a fixed number of rows per workgroup: size the
           launch to one pass over the rows, whatever grid the caller picked */
        uint64_t need = 0;
        for (unsigned p = 0; p < rec->nparams; p++) {
            if (!(rec->params[p].flags & Q8B_KUDA_PARAM_ROWS))
                continue;
            uint32_t rows = read32(cfg->params, rec->params[p].offset);
            if (rows > (uint32_t)INT32_MAX)
                return KUDA_ERROR_INVALID_VALUE;
            need += (rows + rec->rows_per_group - 1u) / rec->rows_per_group;
        }
        if (need * local > UINT32_MAX)
            return KUDA_ERROR_LAUNCH_OUT_OF_RESOURCES;
        groups[0] = need ? (uint32_t)need : 1u;
        groups[1] = groups[2] = 1;
    }
    g2d_cl_dispatch_req_init(&req, state->handles[index], groups[0], groups[1],
                             groups[2], local);
    req.num_args = rec->pointer_count;
    uint32_t null_mask = 0;
    for (unsigned i = 0; i < rec->pointer_count; i++) {
        unsigned ordinal = rec->pointer_ordinals[i];
        uint64_t ptr;
        memcpy(&ptr, (const uint8_t *)cfg->params + rec->params[ordinal].offset, 8);
        if (!ptr) {
            if (!rec->null_mask_present)
                return KUDA_ERROR_INVALID_VALUE;
            null_mask |= 1u << i;
            req.args[i] = g2d_canvas(qc->uniform_shm, Q8B_UNIFORM_BYTES,
                                     Q8B_UNIFORM_BYTES / 4u, 1);
            req.args[i].phy = qc->uniform_phy;
            continue;
        }
        size_t off;
        struct q8b_alloc *a = find_range(ctx, ptr, 1, &off);
        if (!a || off > UINT32_MAX || a->size - off < 4)
            return KUDA_ERROR_INVALID_VALUE;
        uint32_t segment_size = a->pool ? (uint32_t)a->pool->size : (uint32_t)a->size;
        uint32_t segment_off = (uint32_t)off;
        if (a->pool)
            segment_off += (uint32_t)(a->phy - a->pool->phy);
        req.args[i] = g2d_canvas_shm_subrange(a->shm_id, segment_size,
                                              segment_off,
                                              segment_size - segment_off);
        req.args[i].phy = a->pool ? a->pool->phy : a->phy;
    }
    uint32_t unif[Q8B_UNIFORM_BYTES / 4u];
    if (rec->uniform_dwords * 4u > Q8B_UNIFORM_BYTES)
        return KUDA_ERROR_LAUNCH_OUT_OF_RESOURCES;
    if (rec->uniform_dwords) {
        memset(unif, 0, rec->uniform_dwords * 4u);
        for (unsigned i = 0; i < rec->scalar_count; i++) {
            unsigned ordinal = rec->scalars[i].ordinal;
            uint32_t value = read32(cfg->params, rec->params[ordinal].offset);
            unif[rec->scalars[i].uniform_dword] = value;
        }
        if (rec->null_mask_present)
            unif[rec->null_mask_dword] = null_mask;
        req.num_uniforms = rec->uniform_dwords;
    }
    if (qc->batch) {
        g2d_cl_batch_entry_t *e = &qc->pending[qc->npending++];
        uint64_t total = (uint64_t)groups[0] * groups[1] * groups[2];
        e->req = req;
        memcpy(e->unif, unif, rec->uniform_dwords * 4u);
        if (total <= Q8B_BATCH_SMALL_GROUPS && qc->npending < G2D_CL_BATCH_MAX)
            return KUDA_SUCCESS;
        /* a failure here may belong to any launch of the batch */
        CUresult fr = q8b_flush(qc, 0);
        if (fr != KUDA_SUCCESS)
            klog("kuda: launch %s groups=%u,%u,%u local=%u args=%u uniforms=%u shared=%u\n",
                 rec->name, groups[0], groups[1], groups[2], local,
                 req.num_args, req.num_uniforms, rec->shared_size);
        return fr;
    }
    if (rec->uniform_dwords) {
        memcpy(qc->uniform, unif, rec->uniform_dwords * 4u);
        req.unif = g2d_canvas(qc->uniform_shm, rec->uniform_dwords * 4u,
                              rec->uniform_dwords, 1);
        req.unif.phy = qc->uniform_phy;
    }
    int rc;
    if (qc->sync) {
        rc = g2d_cl_dispatch(&req);
    } else {
        /* a failure here may belong to the previously queued launch */
        rc = g2d_cl_dispatch_deferred(&req);
        qc->queued = rc == G2D_OK;
    }
    if (rc != G2D_OK) {
        klog("kuda: launch %s rc=%d groups=%u,%u,%u local=%u args=%u uniforms=%u shared=%u\n",
             rec->name, rc, groups[0], groups[1], groups[2], local,
             req.num_args, req.num_uniforms, rec->shared_size);
        return KUDA_ERROR_LAUNCH_FAILED;
    }
    return KUDA_SUCCESS;
}

static CUresult q8b_stream_nop(CUstream s) { (void)s; return KUDA_SUCCESS; }
static CUresult q8b_stream_sync(CUcontext c, CUstream s)
{ (void)s; return q8b_finish((struct q8b_ctx *)c->be_priv); }
static CUresult q8b_stream_wait(CUcontext c, CUstream s, CUevent e, unsigned f)
{ (void)s; (void)e; (void)f; return q8b_finish((struct q8b_ctx *)c->be_priv); }
static CUresult q8b_event_create(CUevent e)
{ e->be_priv = NULL; return KUDA_SUCCESS; }
static CUresult q8b_event_destroy(CUevent e)
{ free(e->be_priv); e->be_priv = NULL; return KUDA_SUCCESS; }
static CUresult q8b_event_record(CUevent e, CUstream s)
{
    (void)s;
    struct timespec *ts = (struct timespec *)e->be_priv;
    if (!ts) {
        ts = (struct timespec *)malloc(sizeof(*ts));
        if (!ts)
            return KUDA_ERROR_OUT_OF_MEMORY;
        e->be_priv = ts;
    }
    return clock_gettime(CLOCK_MONOTONIC, ts) == 0 ? KUDA_SUCCESS : KUDA_ERROR_UNKNOWN;
}
static CUresult q8b_event_nop(CUevent e) { (void)e; return KUDA_SUCCESS; }
static CUresult q8b_event_sync(CUevent e)
{ return q8b_finish((struct q8b_ctx *)e->ctx->be_priv); }
static CUresult q8b_event_elapsed(CUevent start, CUevent end, float *ms)
{
    const struct timespec *a = (const struct timespec *)start->be_priv;
    const struct timespec *b = (const struct timespec *)end->be_priv;
    if (!a || !b)
        return KUDA_ERROR_INVALID_HANDLE;
    *ms = (float)((double)(b->tv_sec - a->tv_sec) * 1e3 +
                  (double)(b->tv_nsec - a->tv_nsec) * 1e-6);
    return KUDA_SUCCESS;
}

/* Graph batch: replay the topologically ordered launches through the same
 * q8b_launch dispatch an ordinary kuLaunchKernel uses, so the driver-side
 * batching/deferred paths apply unchanged and the regular sync points drain
 * the batch.  Nothing to pre-build at instantiate; empty nodes carry no
 * function.  No NOT_SUPPORTED degradation on this backend. */
static CUresult q8b_graph_instantiate(CUcontext ctx, struct CUgraphExec_st *exec,
                                      const struct kuda_launch_cfg *launches, size_t n)
{
    (void)ctx; (void)exec; (void)launches; (void)n;
    return KUDA_SUCCESS;
}

static CUresult q8b_graph_exec(CUcontext ctx, struct CUgraphExec_st *exec,
                               const struct kuda_launch_cfg *launches, size_t n)
{
    (void)exec;
    for (size_t i = 0; i < n; i++) {
        if (!launches[i].func)
            continue; /* empty join node */
        CUresult r = q8b_launch(ctx, launches[i].func, &launches[i]);
        if (r)
            return r;
    }
    return KUDA_SUCCESS;
}

static void q8b_graph_exec_destroy(CUcontext ctx, struct CUgraphExec_st *exec)
{
    (void)ctx; (void)exec;
}

static const struct kuda_backend q8b_backend = {
    .name = "qcom8gen3-adreno",
    .image_arch = Q8B_KUDA_ARCH,
    .probe = q8b_probe,
    .device_name = q8b_device_name,
    .device_attr = q8b_device_attr,
    .device_total_mem = q8b_device_total_mem,
    .ctx_create = q8b_ctx_create,
    .ctx_destroy = q8b_ctx_destroy,
    .ctx_sync = q8b_ctx_sync,
    .module_load_image = q8b_module_load_image,
    .module_load = q8b_module_load,
    .module_unload = q8b_module_unload,
    .mem_alloc = q8b_mem_alloc,
    .mem_free = q8b_mem_free,
    .mem_info = q8b_mem_info,
    .memcpy_h2d = q8b_memcpy_h2d,
    .memcpy_d2h = q8b_memcpy_d2h,
    .memcpy_d2d = q8b_memcpy_d2d,
    .memset_d8 = q8b_memset_d8,
    .memset_d32 = q8b_memset_d32,
    .launch = q8b_launch,
    .stream_create = q8b_stream_nop,
    .stream_destroy = q8b_stream_nop,
    .stream_sync = q8b_stream_sync,
    .stream_query = q8b_stream_sync,
    .stream_wait_event = q8b_stream_wait,
    .event_create = q8b_event_create,
    .event_destroy = q8b_event_destroy,
    .event_record = q8b_event_record,
    .event_sync = q8b_event_sync,
    .event_query = q8b_event_nop,
    .event_elapsed = q8b_event_elapsed,
    .graph_instantiate = q8b_graph_instantiate,
    .graph_exec = q8b_graph_exec,
    .graph_exec_destroy = q8b_graph_exec_destroy,
};

const struct kuda_backend *kuda_backend_bsp(void)
{
    return &q8b_backend;
}
