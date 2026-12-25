/*
 * backend_g2d.c - Strix Halo (gfx1151) KUDA BSP backend over the g2dd
 * CL transport.
 *
 * The direct backend (backend.c) cold-initializes the MEC/MES compute
 * queue in the client process, which is exclusive: the GUI's g2dd owns
 * that queue for the whole boot (bsp_g2d is GPU-only on this machine),
 * so a second initializer fails with "MES set_hw_rsrc failed".  This
 * backend instead rides the SAME transport the raspi5/8gen3 KUDA
 * backends use: programs upload once via g2d_cl_program (kudacc gfx1151
 * machine code repackaged as a compute-only g2d_pgl_program_blob_t +
 * gfx1151 trailer), and every launch goes through the raw-kernarg
 * CL_DISPATCH_KARG verb, which maps the pointer arguments, patches the
 * native CUDA kernarg block and dispatches INSIDE g2dd - the process
 * that already owns the queue.  GUI and compute therefore coexist with
 * no reboot-to-headless and no second cold init.
 *
 * Dispatches run to completion inside the daemon (bsp_cl_dispatch_karg
 * waits for the launch to retire), so sync points have nothing to drain
 * and there is no client-side pending queue.  Device allocations come
 * from the kernel's dedicated sys_dma pool (dma_alloc): physically
 * contiguous NOCACHE runs drawn from general RAM within the board's
 * contig_phy_range span, mapped in the high DMA window.  Unlike shm
 * this is not bounded by the 1GB SHM_MAX_SIZE window, and dma_free
 * returns the pages, so sustained serving does not leak.  CPU memcpy
 * needs no cache maintenance on the NOCACHE mapping.
 */
#include "internal.h"
#include <kuda_sim.h>
#include "gfx1151_kuda_image.h"
#include <g2dclient/g2dclient.h>
#include <ewoksys/klog.h>
#include <ewoksys/dma.h>
#include <ewoksys/sys.h>
#include <sys/shm.h>
#include <unistd.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

/* Device memory is the kernel's sys_dma pool, whose span is set by
   kernel.conf contig_phy_range (8G on the reference board, raisable to
   the board's RAM for much larger models).  Query it at runtime instead
   of hardcoding: dma_alloc enforces the real ceiling per allocation. */
#define GFX_TOTAL_MEM_FALLBACK ((uint64_t)8 << 30)
#define GFX_MAX_KARG  512u
#define GFX_POOL_BYTES (32u * 1024u * 1024u)
#define GFX_ALLOC_ALIGN 256u
/* Allocations at or above this size get their own dma run (weights, KV
   pools, rope tables); smaller transient activations share dma-backed
   bump pools so per-op kernel page-attr walks stay off the hot path. */
#define GFX_DIRECT_BYTES (1u * 1024u * 1024u)

/* gfx1151 compute trailer bsp_cl_program expects after the code words
   (mirrors gfx1151_blob_trailer_t in the machine's bsp_cl.c). */
#define GFX1151_BLOB_TRAILER_MAGIC 0x35313147u
#define GFX1151_BLOB_TRAILER_VER   2u
typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t version;
    uint32_t main_rsrc1;
    uint32_t main_rsrc2;
    uint32_t main_rsrc3;
    uint32_t xform_rsrc1;
    uint32_t xform_rsrc2;
    uint32_t xform_rsrc3;
    uint32_t main_kind;
    uint32_t xform_kind;
    uint32_t karg_bytes;
    uint32_t main_local[3];
    uint32_t xform_local[3];
    uint32_t main_unif_span;
    uint32_t xform_unif_span;
} gfx1151_blob_trailer_t;

struct gfx_pool {
    struct gfx_pool *next;
    void *va;
    uint64_t phy;
    size_t size;
    size_t used;
    size_t live;
};

struct gfx_alloc {
    struct gfx_alloc *next;
    /* NULL = standalone dma run; otherwise a slice of a bump pool */
    struct gfx_pool *pool;
    void *va;
    uint64_t phy;
    size_t size;
};

struct gfx_ctx {
    struct gfx_alloc *allocs;
    struct gfx_pool *pools;
    size_t used;
};

/* Per-module daemon program handles, indexed by kernel record index;
   -1 = not resident.  Uploaded lazily on first launch: the daemon's
   64-slot cache is shared with every other CL/Vulkan client. */
struct gfx_mod_state {
    uint32_t count;
    int handles[];
};

static void prof_dump(void);

static int gfx_probe(void)
{
    const char *off = getenv("GFX1151_ENABLE");
    if (off && off[0] == '0' && off[1] == '\0')
        return 0;
    if (has_g2d() != 0)
        return 0;
    uint32_t version = 0;
    int rc = g2d_get_version(&version);
    slog("kuda: gfx1151-g2d probe rc=%d version=%u\n", rc, version);
    return rc == G2D_OK && version != 0 ? 1 : 0;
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

/* Live sys_dma span: scales with kernel.conf contig_phy_range, so a
   board configured for a hundreds-of-GB model reports that capacity. */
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

static size_t total_mem_avail(struct gfx_ctx *gc)
{
    uint64_t total = gfx_total_mem();
    return total > gc->used ? (size_t)(total - gc->used) : 0;
}

static CUresult gfx_ctx_create(CUcontext ctx)
{
    struct gfx_ctx *gc = (struct gfx_ctx *)calloc(1, sizeof(*gc));
    if (!gc)
        return KUDA_ERROR_OUT_OF_MEMORY;
    ctx->be_priv = gc;
    return KUDA_SUCCESS;
}

static void pool_free(struct gfx_pool *p)
{
    if (p->va)
        dma_free((ewokos_addr_t)(uintptr_t)p->va);
    free(p);
}

static CUresult gfx_ctx_destroy(CUcontext ctx)
{
    struct gfx_ctx *gc = (struct gfx_ctx *)ctx->be_priv;
    if (gc) {
        while (gc->allocs) {
            struct gfx_alloc *a = gc->allocs;
            gc->allocs = a->next;
            if (!a->pool)
                dma_free((ewokos_addr_t)(uintptr_t)a->va);
            free(a);
        }
        while (gc->pools) {
            struct gfx_pool *p = gc->pools;
            gc->pools = p->next;
            pool_free(p);
        }
        prof_dump();
        free(gc);
    }
    ctx->be_priv = NULL;
    return KUDA_SUCCESS;
}

/* Every dispatch runs to completion inside g2dd before the verb answers,
   so a sync point has nothing to drain.  Kept as the seam the mem ops and
   stream/event syncs call. */
static CUresult gfx_finish(void)
{
    return KUDA_SUCCESS;
}

static CUresult gfx_ctx_sync(CUcontext ctx)
{
    (void)ctx;
    return gfx_finish();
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
    struct gfx_mod_state *st = (struct gfx_mod_state *)calloc(1,
        sizeof(*st) + h->kernel_count * sizeof(int));
    if (!st) {
        free(copy);
        return KUDA_ERROR_OUT_OF_MEMORY;
    }
    st->count = h->kernel_count;
    for (uint32_t i = 0; i < st->count; i++)
        st->handles[i] = -1;
    mod->image_copy = copy;
    mod->image_size = h->total_bytes;
    mod->nkernels = (int)h->kernel_count;
    mod->be_priv = st;
    return KUDA_SUCCESS;
}

static CUresult gfx_module_nop(CUmodule mod) { (void)mod; return KUDA_SUCCESS; }

static CUresult gfx_module_unload(CUmodule mod)
{
    struct gfx_mod_state *st = (struct gfx_mod_state *)mod->be_priv;
    if (st) {
        for (uint32_t i = 0; i < st->count; i++) {
            if (st->handles[i] >= 0) {
                g2d_cl_program_free_req_t req = { st->handles[i] };
                g2d_cl_program_free(&req);
                st->handles[i] = -1;
            }
        }
        free(st);
        mod->be_priv = NULL;
    }
    return KUDA_SUCCESS;
}

/* Repackage one kudacc kernel record as the compute-only program blob
   bsp_cl_program parses: g2d_pgl_program_blob_t header (cs stage only) +
   machine code words + gfx1151 trailer.  Upload through a shm canvas
   exactly like the raspi5 backend's v3d_upload_program. */
static int gfx_upload_program(const struct gfx1151_kuda_kernel *rec,
                              const uint8_t *img)
{
    uint32_t code_bytes = rec->code_words * 4u;
    uint32_t payload = code_bytes + (uint32_t)sizeof(gfx1151_blob_trailer_t);
    uint32_t total = (uint32_t)sizeof(g2d_pgl_program_blob_t) + payload;
    uint8_t *buf = (uint8_t *)malloc(total);
    if (!buf)
        return -1;
    g2d_pgl_program_blob_t hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.magic = G2D_PGL_PROGRAM_MAGIC;
    hdr.version = G2D_PGL_PROGRAM_VERSION;
    hdr.payload_bytes = payload;
    hdr.cs_qpu_words = rec->code_words;
    hdr.cs_local_size[0] = 1;
    hdr.cs_local_size[1] = 1;
    hdr.cs_local_size[2] = 1;
    hdr.cs_shared_size = rec->shared_size;
    memcpy(buf, &hdr, sizeof(hdr));
    memcpy(buf + sizeof(hdr), img + rec->code_offset, code_bytes);
    gfx1151_blob_trailer_t tr;
    memset(&tr, 0, sizeof(tr));
    tr.magic = GFX1151_BLOB_TRAILER_MAGIC;
    tr.version = GFX1151_BLOB_TRAILER_VER;
    tr.main_rsrc1 = rec->rsrc1;
    tr.main_rsrc2 = rec->rsrc2;
    tr.main_rsrc3 = rec->rsrc3;
    tr.karg_bytes = GFX_MAX_KARG;
    tr.main_local[0] = 1;
    tr.main_local[1] = 1;
    tr.main_local[2] = 1;
    memcpy(buf + sizeof(hdr) + code_bytes, &tr, sizeof(tr));

    int shm_id = -1;
    uint32_t *va = NULL;
    ewokos_addr_t phy = 0;
    int handle = -1;
    if (g2d_shm_alloc_phy(total, &shm_id, &va, &phy) == 0) {
        memcpy(va, buf, total);
        g2d_cl_program_req_t req;
        req.blob = g2d_canvas(shm_id, total, total / 4u, 1);
        req.blob.phy = phy;
        handle = g2d_cl_program(&req);
        shmdt(va);
        shmctl(shm_id, IPC_RMID, NULL);
    }
    free(buf);
    if (handle < 0)
        slog("kuda: gfx1151-g2d cl_program %s failed rc=%d\n", rec->name, handle);
    return handle;
}

static void gfx_mod_evict(struct gfx_mod_state *st)
{
    for (uint32_t i = 0; i < st->count; i++) {
        if (st->handles[i] >= 0) {
            g2d_cl_program_free_req_t req = { st->handles[i] };
            g2d_cl_program_free(&req);
            st->handles[i] = -1;
        }
    }
}

static CUresult gfx_prog_resident(CUmodule mod, unsigned index,
                                  const struct gfx1151_kuda_kernel *rec)
{
    struct gfx_mod_state *st = (struct gfx_mod_state *)mod->be_priv;
    if (!st || index >= st->count)
        return KUDA_ERROR_INVALID_HANDLE;
    if (st->handles[index] >= 0)
        return KUDA_SUCCESS;
    int handle = gfx_upload_program(rec, mod->image_copy);
    /* -1/-2 may be the daemon's cache-full decline: other clients hold
       slots, so give back our own residents and retry once. */
    if (handle < 0) {
        gfx_mod_evict(st);
        handle = gfx_upload_program(rec, mod->image_copy);
    }
    if (handle < 0)
        return KUDA_ERROR_LAUNCH_FAILED;
    st->handles[index] = handle;
    return KUDA_SUCCESS;
}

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
    if (aligned >= GFX_DIRECT_BYTES) {
        /* Large, long-lived buffer (weights / KV / rope): its own dma
           run so freeing it returns the pages immediately. */
        ewokos_addr_t va = dma_alloc((uint32_t)aligned);
        if (!va) {
            slog("kuda: gfx1151-g2d dma alloc failed bytes=%zu used=%zu\n",
                 aligned, gc->used);
            free(a);
            return KUDA_ERROR_OUT_OF_MEMORY;
        }
        a->pool = NULL;
        a->va = (void *)(uintptr_t)va;
        a->phy = (uint64_t)dma_phy_addr(va);
    } else {
        struct gfx_pool *p = gc->pools;
        while (p && p->size - p->used < aligned)
            p = p->next;
        if (!p) {
            p = (struct gfx_pool *)calloc(1, sizeof(*p));
            if (!p) { free(a); return KUDA_ERROR_OUT_OF_MEMORY; }
            ewokos_addr_t va = dma_alloc(GFX_POOL_BYTES);
            if (!va) {
                slog("kuda: gfx1151-g2d pool alloc failed bytes=%u used=%zu\n",
                     GFX_POOL_BYTES, gc->used);
                free(p); free(a);
                return KUDA_ERROR_OUT_OF_MEMORY;
            }
            p->va = (void *)(uintptr_t)va;
            p->phy = (uint64_t)dma_phy_addr(va);
            p->size = GFX_POOL_BYTES;
            p->used = 0;
            p->live = 0;
            p->next = gc->pools;
            gc->pools = p;
        }
        a->pool = p;
        a->va = (void *)((uint8_t *)p->va + p->used);
        a->phy = p->phy + p->used;
        p->used += aligned;
        p->live++;
    }
    a->size = asz;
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

static CUresult gfx_mem_free(CUcontext ctx, CUdeviceptr dptr)
{
    struct gfx_ctx *gc = (struct gfx_ctx *)ctx->be_priv;
    for (struct gfx_alloc **pp = &gc->allocs; *pp; pp = &(*pp)->next) {
        struct gfx_alloc *a = *pp;
        if ((CUdeviceptr)(uintptr_t)a->va == dptr) {
            *pp = a->next;
            gc->used -= a->size;
            if (!a->pool) {
                dma_free((ewokos_addr_t)(uintptr_t)a->va);
            } else {
                struct gfx_pool *p = a->pool;
                p->live--;
                if (p->live == 0) {
                    /* Last slice gone: give the whole pool back so the
                       bump space does not accumulate across requests. */
                    for (struct gfx_pool **qp = &gc->pools; *qp;
                         qp = &(*qp)->next) {
                        if (*qp == p) {
                            *qp = p->next;
                            break;
                        }
                    }
                    pool_free(p);
                }
            }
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

/* The daemon resolves GPU addresses per dispatch; expose the PHYSICAL
   base here (the only device-side address a transport client owns). */
static CUresult gfx_mem_dev_addr(CUcontext ctx, CUdeviceptr ptr, CUdeviceptr *out)
{
    if (!out)
        return KUDA_ERROR_INVALID_VALUE;
    size_t off = 0;
    struct gfx_alloc *a = find_range(ctx, ptr, 0, &off);
    if (!a)
        return KUDA_ERROR_INVALID_VALUE;
    *out = (CUdeviceptr)(a->phy + (uint64_t)off);
    return KUDA_SUCCESS;
}

static CUresult gfx_memcpy_h2d(CUcontext ctx, CUdeviceptr dst, const void *src, size_t n)
{
    size_t off;
    if (!find_range(ctx, dst, n, &off))
        return KUDA_ERROR_INVALID_VALUE;
    memcpy((void *)(uintptr_t)dst, src, n);
    return KUDA_SUCCESS;
}
static CUresult gfx_memcpy_d2h(CUcontext ctx, void *dst, CUdeviceptr src, size_t n)
{
    size_t off;
    if (!find_range(ctx, src, n, &off))
        return KUDA_ERROR_INVALID_VALUE;
    memcpy(dst, (const void *)(uintptr_t)src, n);
    return KUDA_SUCCESS;
}
static CUresult gfx_memcpy_d2d(CUcontext ctx, CUdeviceptr dst, CUdeviceptr src, size_t n)
{
    size_t o1, o2;
    if (!find_range(ctx, src, n, &o1) || !find_range(ctx, dst, n, &o2))
        return KUDA_ERROR_INVALID_VALUE;
    memmove((void *)(uintptr_t)dst, (const void *)(uintptr_t)src, n);
    return KUDA_SUCCESS;
}
static CUresult gfx_memset_d8(CUcontext ctx, CUdeviceptr dst, unsigned char v, size_t n)
{
    size_t off;
    if (!find_range(ctx, dst, n, &off))
        return KUDA_ERROR_INVALID_VALUE;
    memset((void *)(uintptr_t)dst, v, n);
    return KUDA_SUCCESS;
}
static CUresult gfx_memset_d32(CUcontext ctx, CUdeviceptr dst, unsigned int v, size_t count)
{
    size_t off;
    if ((dst & 3u) || count > SIZE_MAX / 4u || !find_range(ctx, dst, count * 4u, &off))
        return KUDA_ERROR_INVALID_VALUE;
    uint32_t *p = (uint32_t *)(uintptr_t)dst;
    for (size_t i = 0; i < count; i++)
        p[i] = v;
    return KUDA_SUCCESS;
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

static CUresult gfx_launch(CUcontext ctx, CUfunction f, const struct kuda_launch_cfg *cfg)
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
    if (rec->kernarg_size > GFX_MAX_KARG)
        return KUDA_ERROR_LAUNCH_OUT_OF_RESOURCES;
    CUresult r = gfx_prog_resident(f->mod, index, rec);
    if (r != KUDA_SUCCESS)
        return r;
    struct gfx_mod_state *st = (struct gfx_mod_state *)f->mod->be_priv;

    g2d_cl_dispatch_karg_req_t req;
    memset(&req, 0, sizeof(req));
    req.prog_handle = st->handles[index];
    req.wg_count[0] = cfg->grid[0];
    req.wg_count[1] = cfg->grid[1];
    req.wg_count[2] = cfg->grid[2];
    req.local_size[0] = cfg->block[0];
    req.local_size[1] = cfg->block[1];
    req.local_size[2] = cfg->block[2];

    uint8_t *karg = req.karg;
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
    /* Torch fills pointer params with the kuMemAlloc dptr, which this
       backend hands out as the client VA.  The daemon maps PHYSICAL bases,
       so translate VA -> physical here before sending; the daemon then
       patches the slot with the GPU GVA.  Map span = the rest of the
       owning dma run (pool remainder for pooled slices, allocation
       remainder for standalone runs; dma runs are page-rounded so the
       kernel's own allocation always fits). */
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
        if (req.num_ptrs >= G2D_CL_KARG_MAX_PTRS)
            return KUDA_ERROR_LAUNCH_OUT_OF_RESOURCES;
        size_t off = 0;
        struct gfx_alloc *a = find_range(ctx, ptr, 0, &off);
        if (!a) {
            slog("kuda: gfx1151-g2d launch %s arg %u bad ptr %llx\n", rec->name,
                 i, (unsigned long long)ptr);
            return KUDA_ERROR_LAUNCH_OUT_OF_RESOURCES;
        }
        uint64_t phy = a->phy + (uint64_t)off;
        size_t span = a->size - off;
        if (a->pool)
            span = a->pool->size - (size_t)(ptr - (uintptr_t)a->pool->va);
        memcpy(karg + prm->offset, &phy, 8);
        req.ptrs[req.num_ptrs].offset = prm->offset;
        req.ptrs[req.num_ptrs].size = (uint32_t)span;
        req.num_ptrs++;
    }

    struct timespec _t0, _t1;
    if (prof_on())
        clock_gettime(CLOCK_MONOTONIC, &_t0);
    int32_t rc = g2d_cl_dispatch_karg(&req);
    if (prof_on()) {
        clock_gettime(CLOCK_MONOTONIC, &_t1);
        double _ms = (double)(_t1.tv_sec - _t0.tv_sec) * 1e3 +
                     (double)(_t1.tv_nsec - _t0.tv_nsec) * 1e-6;
        prof_add(f->kernel->name, _ms);
    }
    if (rc == G2D_OK)
        return KUDA_SUCCESS;
    slog("kuda: gfx1151-g2d launch %s rc=%d\n", f->kernel->name, rc);
    return KUDA_ERROR_LAUNCH_FAILED;
}

static CUresult gfx_stream_nop(CUstream s) { (void)s; return KUDA_SUCCESS; }
static CUresult gfx_stream_sync(CUcontext c, CUstream s) { (void)c; (void)s; return gfx_finish(); }
static CUresult gfx_stream_wait(CUcontext c, CUstream s, CUevent e, unsigned f)
{ (void)c; (void)s; (void)e; (void)f; return KUDA_SUCCESS; }
static CUresult gfx_event_create(CUevent e) { e->be_priv = NULL; return KUDA_SUCCESS; }
static CUresult gfx_event_destroy(CUevent e) { free(e->be_priv); e->be_priv = NULL; return KUDA_SUCCESS; }
static CUresult gfx_event_record(CUevent e, CUstream s)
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

static const struct kuda_backend gfx1151_g2d_backend = {
    .name = "strix.halo-gfx1151-g2d",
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
    .module_unload = gfx_module_unload,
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
    return &gfx1151_g2d_backend;
}