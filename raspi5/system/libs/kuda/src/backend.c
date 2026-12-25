/*
 * backend.c - raspi5 VideoCore VII (V3D 7.1) hardware backend.
 *
 * Same g2d CL transport as the qcom8gen3 Adreno backend: programs upload as
 * compute-only g2d_pgl_program_blob_t (kudacc-v3d output), launches go through
 * g2d_cl_dispatch into the daemon's CSD path.  Every launch runs to completion
 * inside the dispatch: the V3D CSD engine is a synchronous submit/wait engine
 * (no deferred ring like Adreno's), and this machine's bsp_cl carries no
 * BSP_CL_DEFERRED, so the daemon's cl_batch/cl_defer services decline.  Uploads
 * are lazy (first launch) with a bounded LRU, because the daemon's program
 * cache is a small shared resource (V3D_3D_MAX_PROGS).  V3D
 * specifics: up to 8 SSBO bases (uniforms), no shared memory on the CL route,
 * 256-thread workgroups, and gridDim/blockDim ride ordinary uniforms
 * (u_gdim* = dispatch groups, u_bdim* = the compiled workgroup shape) because
 * the CSD has no num-workgroups QUNIFORM the way Adreno does.
 *
 * Device allocations come from the kernel's dedicated sys_dma pool
 * (dma_alloc), the same model as the strix.halo g2d backend: physically
 * contiguous NOCACHE runs drawn from general RAM inside the board's
 * contig_phy_range span.  Unlike shm this is not bounded by the 1GB
 * SHM_MAX_SIZE window, dma_free really returns the pages, and the daemon
 * maps dma canvases per dispatch (no attach-cache pinning of dead weight
 * segments).  CPU memcpy needs no cache maintenance on the NOCACHE mapping.
 */
#include "internal.h"
#include "v3d_kuda_image.h"
#include <g2dclient/g2dclient.h>
#include <ewoksys/klog.h>
#include <ewoksys/dma.h>
#include <ewoksys/sys.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* Live sys_dma span: set by kernel.conf contig_phy_range (the VC-reachable
   low range on this board).  Query it at runtime instead of hardcoding:
   dma_alloc enforces the real ceiling per allocation. */
#define V3D_TOTAL_MEM_FALLBACK ((uint64_t)8 << 30)
#define V3D_UNIFORM_BYTES (G2D_CL_BATCH_UNIFORMS * 4u)
#define V3D_POOL_BYTES (32u * 1024u * 1024u)
/* Allocations at or above this size get their own dma run (weights, KV
   pools, rope tables); smaller transient activations share dma-backed
   bump pools so per-op kernel page-attr walks stay off the hot path. */
#define V3D_DIRECT_BYTES (1024u * 1024u)
#define V3D_MIN_ALIGN 256u

/* Grid-collapse cap for "// v3d_grid_stride" kernels.  The CSD charges a fixed
 * per-workgroup setup (~0.9us measured on this part), so a caller that maps one
 * workgroup per output tile pays that cost thousands of times on a large grid.
 * A grid-stride kernel loops over its output, so the launcher may shrink the
 * dispatch to a few persistent workgroups and let each loop.  Cap = 2 workgroups
 * per QPU (v3d_g2d_num_qpus()==12): the vec_add sweep peaked at 24 CSD groups
 * (~8.9 GB/s) vs 2.5 GB/s for the un-collapsed thousands-of-groups launch, and
 * two groups/QPU overlap TMU load latency.  Only kernels that assert grid-stride
 * via the pragma are collapsed. */
#define V3D_GS_MAX_WG 24u

struct v3d_pool {
    struct v3d_pool *next;
    uint32_t *va;
    ewokos_addr_t phy;
    size_t size;
    size_t used;
    size_t live;
};

struct v3d_alloc {
    struct v3d_alloc *next;
    /* NULL = standalone dma run; otherwise a slice of a bump pool */
    struct v3d_pool *pool;
    uint32_t *va;
    ewokos_addr_t phy;
    size_t size;
};

/* The daemon's lost-irq fallback proves completion from the retired-job
   signature (idle + CFG4 drained + CURRENT_CFG5/6 identity).  CFG5 is the
   cached program code address, so consecutive launches of one kernel differ
   only in CFG6 (the uniform canvas address): a single fixed canvas would let
   the PREVIOUS job's retired signature false-accept the next dispatch before
   the hardware takes it.  Rotate the canvas over a few slots so every launch
   carries a distinct CFG6. */
#define V3D_UNIFORM_SLOTS 4u

struct v3d_ctx {
    struct v3d_alloc *allocs;
    struct v3d_pool *pools;
    size_t used;
    uint32_t *uniform[V3D_UNIFORM_SLOTS];
    unsigned unif_slot;
    int pool_always;
    /* Set as soon as a launch has been handed to the daemon.  A GPU-visible run
       may only go back to the allocator once the device has been drained, and a
       context that never launched has nothing in flight to drain. */
    int launched;
};

CUresult v3d_module_parse(CUmodule mod, const void *image, size_t size_hint,
                          int upload);
int v3d_upload_program(const void *data, uint32_t bytes);

/* The daemon's V3D program cache holds V3D_3D_MAX_PROGS (16) slots shared
 * with every GPU client (portablegl raster programs included), so a module
 * with more kernels than slots cannot upload them all at load time.  Programs
 * upload lazily on first launch and stay resident in a client-side LRU capped
 * below the daemon limit; eviction frees the daemon slot.  The budget leaves
 * headroom for the raster clients running alongside. */
#define V3D_PROG_RESIDENT_MAX 12u

struct v3d_prog_ref {
    CUmodule mod;
    unsigned index;
    struct v3d_prog_ref *prev, *next;
};

static struct v3d_prog_ref *prog_lru; /* head = most recently launched */
static unsigned prog_n;

static void prog_unlink(struct v3d_prog_ref *r)
{
    if (r->prev)
        r->prev->next = r->next;
    else
        prog_lru = r->next;
    if (r->next)
        r->next->prev = r->prev;
    r->prev = r->next = NULL;
    prog_n--;
}

static void prog_push_front(struct v3d_prog_ref *r)
{
    r->prev = NULL;
    r->next = prog_lru;
    if (prog_lru)
        prog_lru->prev = r;
    prog_lru = r;
    prog_n++;
}

static struct v3d_prog_ref *prog_find(CUmodule mod, unsigned index)
{
    for (struct v3d_prog_ref *r = prog_lru; r; r = r->next)
        if (r->mod == mod && r->index == index)
            return r;
    return NULL;
}

/* Evict the least recently launched program.  Launches run to completion
 * inside their dispatch, so no queued work can reference the daemon handle. */
static void prog_evict_tail(void)
{
    struct v3d_prog_ref *r = prog_lru;
    if (!r)
        return;
    while (r->next)
        r = r->next;
    struct {
        uint32_t count;
        int handles[];
    } *state = (void *)r->mod->be_priv;
    if (state && state->handles[r->index] >= 0) {
        g2d_cl_program_free_req_t req = { state->handles[r->index] };
        g2d_cl_program_free(&req);
        state->handles[r->index] = -1;
    }
    prog_unlink(r);
    free(r);
}

static CUresult v3d_prog_resident(CUmodule mod, unsigned index,
                                  const struct v3d_kuda_record *rec)
{
    struct {
        uint32_t count;
        int handles[];
    } *state = (void *)mod->be_priv;
    struct v3d_prog_ref *r = prog_find(mod, index);
    if (r) {
        if (r != prog_lru) {
            prog_unlink(r);
            prog_push_front(r);
        }
        return KUDA_SUCCESS;
    }
    while (prog_n >= V3D_PROG_RESIDENT_MAX)
        prog_evict_tail();
    const uint8_t *blob = mod->image_copy + rec->blob_offset;
    int handle = v3d_upload_program(blob, rec->blob_bytes);
    /* -2 is the daemon's cache-full decline: other clients may hold slots,
       so give back our own residents one at a time and retry. */
    while (handle < 0 && prog_n > 0) {
        prog_evict_tail();
        handle = v3d_upload_program(blob, rec->blob_bytes);
    }
    if (handle < 0)
        return KUDA_ERROR_LAUNCH_FAILED;
    state->handles[index] = handle;
    r = (struct v3d_prog_ref *)calloc(1, sizeof(*r));
    if (!r) {
        g2d_cl_program_free_req_t req = { handle };
        g2d_cl_program_free(&req);
        state->handles[index] = -1;
        return KUDA_ERROR_OUT_OF_MEMORY;
    }
    r->mod = mod;
    r->index = index;
    prog_push_front(r);
    return KUDA_SUCCESS;
}

static uint64_t v3d_total_mem(void)
{
    static uint64_t total = 0;
    if (total == 0) {
        sys_info_t info;
        if (sys_get_sys_info(&info) == 0 && info.sys_dma.size != 0)
            total = (uint64_t)info.sys_dma.size;
        else
            total = V3D_TOTAL_MEM_FALLBACK;
    }
    return total;
}

static size_t total_mem(void)
{
    uint64_t total = v3d_total_mem();
    return total > SIZE_MAX ? SIZE_MAX : (size_t)total;
}

/* Pool slices are page-aligned: a dma canvas maps/unmaps whole pages in
   the daemon, so page-disjoint slices keep one dispatch's detach from
   pulling a page out from under another buffer. */
static size_t alloc_align(void)
{
    static size_t align = 0;
    if (align == 0) {
        sys_info_t info;
        align = V3D_MIN_ALIGN;
        if (sys_get_sys_info(&info) == 0 && info.page_size > align)
            align = info.page_size;
    }
    return align;
}

static int v3d_probe(void)
{
    const char *enable = getenv("V3D_ENABLE");
    if (enable != NULL && enable[0] == '0' && enable[1] == '\0') {
        slog("kuda: V3D_ENABLE=0, staying on the CPU simulator\n");
        return 0;
    }
    uint32_t version = 0;
    int rc = g2d_get_version(&version);
    slog("kuda: g2d probe rc=%d version=%u\n", rc, version);
    return rc == G2D_OK && version == V3D_KUDA_ARCH ? 1 : 0;
}

static CUresult v3d_device_name(CUdevice dev, char *name, int len)
{
    (void)dev;
    strncpy(name, "VideoCore VII (V3D 7.1)", (size_t)len - 1);
    name[len - 1] = '\0';
    return KUDA_SUCCESS;
}

static CUresult v3d_device_attr(CUdevice dev, CUdevice_attribute attrib, int *pi)
{
    (void)dev;
    switch (attrib) {
    case KU_DEVICE_ATTRIBUTE_MAX_THREADS_PER_BLOCK:
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_X:
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_Y:
        *pi = 256;   /* CSD workgroup limit (wg_size <= 256) */
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_Z:
        *pi = 1;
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
        *pi = 0;     /* the CSD CL route declines shared memory */
        break;
    case KU_DEVICE_ATTRIBUTE_TOTAL_CONSTANT_MEMORY:
        *pi = 65536; /* 16384-word uniform stream (V3D_3D_PROG_MAX_UNIF) */
        break;
    case KU_DEVICE_ATTRIBUTE_WARP_SIZE:
        *pi = 16;    /* QPU lanes */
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
        *pi = 2;     /* V3D 7.1 QPU slices */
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
        *pi = 256;
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCKS_PER_MULTIPROCESSOR:
        *pi = 16;
        break;
    case KU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MAJOR:
        *pi = 7;
        break;
    case KU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MINOR:
        *pi = 1;
        break;
    default:
        return KUDA_ERROR_INVALID_VALUE;
    }
    return KUDA_SUCCESS;
}

CUresult kuda_sim_device_attr(CUdevice_attribute attrib, int *pi)
{
    return v3d_device_attr(0, attrib, pi);
}

static CUresult v3d_device_total_mem(CUdevice dev, size_t *bytes)
{
    (void)dev;
    *bytes = total_mem();
    return KUDA_SUCCESS;
}

/* Every launch runs to completion inside g2d_cl_dispatch (the V3D CSD engine
   waits for CSD_DONE before answering), so a sync point has nothing to drain.
   Kept as the collection seam the mem ops and stream/event syncs call. */
static CUresult v3d_finish(struct v3d_ctx *vc)
{
    (void)vc;
    return KUDA_SUCCESS;
}

/* Ask the daemon to drain the device before GPU-visible pages go back to the
   allocator.  The V3D page table keeps a valid WRITABLE alias for every such
   page (it is built once in g2d_mmu_enable and never revoked on dma_free), and
   the L2T can still hold dirty lines for a run the caller is about to release,
   so a device store that lands after the release corrupts whatever owns the
   page now - invisibly, because a store through a valid PTE raises no MMU
   fault.  A context that never launched has nothing in flight and skips the
   round trip.  On a drain failure the caller must keep its runs allocated:
   leaking them costs memory, releasing them costs the system its integrity. */
static int v3d_release_ok(struct v3d_ctx *vc)
{
    int rc;

    if (!vc->launched)
        return 1;
    rc = g2d_cl_finish();
    if (rc == G2D_OK || rc == G2D_ERR_NOT_SUPPORTED) {
        /* G2D_ERR_NOT_SUPPORTED: the V3D block never came up, so nothing was
           ever submitted through it. */
        vc->launched = 0;
        return 1;
    }
    slog("kuda: device did not drain (rc=%d); keeping the dma runs allocated\n",
         rc);
    return 0;
}

static CUresult v3d_ctx_create(CUcontext ctx)
{
    struct v3d_ctx *vc = (struct v3d_ctx *)calloc(1, sizeof(*vc));
    if (!vc)
        return KUDA_ERROR_OUT_OF_MEMORY;
    for (unsigned i = 0; i < V3D_UNIFORM_SLOTS; i++) {
        ewokos_addr_t va = dma_alloc(V3D_UNIFORM_BYTES);
        if (!va) {
            while (i--)
                dma_free((ewokos_addr_t)(uintptr_t)vc->uniform[i]);
            free(vc);
            return KUDA_ERROR_OUT_OF_MEMORY;
        }
        vc->uniform[i] = (uint32_t *)(uintptr_t)va;
    }
    /* KUDA_V3D_POOL=1: route every allocation through the dma bump pools */
    const char *pool = getenv("KUDA_V3D_POOL");
    vc->pool_always = pool && *pool && *pool != '0';
    ctx->be_priv = vc;
    return KUDA_SUCCESS;
}

/* `drained` is the v3d_release_ok() verdict for this release operation: only a
   drained device may see these pages handed back (see v3d_release_ok).  When it
   is 0 the dma run is deliberately leaked - the bookkeeping node still goes, so
   the pages can never be reused by a new owner. */
static void pool_free(struct v3d_pool *pool, int drained)
{
    if (drained && pool->va)
        dma_free((ewokos_addr_t)(uintptr_t)pool->va);
    free(pool);
}

static void free_alloc(struct v3d_alloc *a, int drained)
{
    if (drained && !a->pool)
        dma_free((ewokos_addr_t)(uintptr_t)a->va);
    free(a);
}

static CUresult v3d_ctx_destroy(CUcontext ctx)
{
    struct v3d_ctx *vc = (struct v3d_ctx *)ctx->be_priv;
    int drained;

    v3d_finish(vc);
    drained = v3d_release_ok(vc);
    while (vc->allocs) {
        struct v3d_alloc *a = vc->allocs;
        vc->allocs = a->next;
        free_alloc(a, drained);
    }
    for (unsigned i = 0; i < V3D_UNIFORM_SLOTS; i++)
        if (drained && vc->uniform[i])
            dma_free((ewokos_addr_t)(uintptr_t)vc->uniform[i]);
    while (vc->pools) {
        struct v3d_pool *pool = vc->pools;
        vc->pools = pool->next;
        pool_free(pool, drained);
    }
    free(vc);
    ctx->be_priv = NULL;
    return KUDA_SUCCESS;
}

static CUresult v3d_ctx_sync(CUcontext ctx)
{
    return v3d_finish((struct v3d_ctx *)ctx->be_priv);
}

static CUresult v3d_module_load_image(CUmodule mod, const void *image,
                                      size_t size_hint)
{
    /* validate only: programs upload lazily on first launch, because the
       daemon's 16-slot program cache cannot hold a whole ops image */
    return v3d_module_parse(mod, image, size_hint, 0);
}

static CUresult v3d_module_load(CUmodule mod)
{
    (void)mod;
    return KUDA_SUCCESS;
}

static CUresult v3d_module_unload(CUmodule mod)
{
    struct v3d_module_state {
        uint32_t count;
        int handles[];
    } *state = (void *)mod->be_priv;
    if (state) {
        if (mod->ctx)
            v3d_finish((struct v3d_ctx *)mod->ctx->be_priv);
        for (uint32_t i = 0; i < state->count; i++) {
            if (state->handles[i] >= 0) {
                g2d_cl_program_free_req_t req = { state->handles[i] };
                g2d_cl_program_free(&req);
            }
        }
        /* drop this module's residents from the LRU without touching the
           daemon handles a second time (already freed above) */
        struct v3d_prog_ref *r = prog_lru;
        while (r) {
            struct v3d_prog_ref *next = r->next;
            if (r->mod == mod) {
                prog_unlink(r);
                free(r);
            }
            r = next;
        }
        free(state);
        mod->be_priv = NULL;
    }
    return KUDA_SUCCESS;
}

static CUresult v3d_mem_alloc(CUcontext ctx, CUdeviceptr *dptr, size_t bytes)
{
    struct v3d_ctx *vc = (struct v3d_ctx *)ctx->be_priv;
    if (bytes > UINT32_MAX || bytes > total_mem() - vc->used)
        return KUDA_ERROR_OUT_OF_MEMORY;
    size_t asz = bytes ? bytes : 1;
    size_t align = alloc_align();
    size_t aligned = (asz + align - 1) & ~(align - 1);
    struct v3d_alloc *a = (struct v3d_alloc *)calloc(1, sizeof(*a));
    if (!a)
        return KUDA_ERROR_OUT_OF_MEMORY;
    a->size = bytes;
    if (!vc->pool_always && aligned >= V3D_DIRECT_BYTES) {
        /* Large, long-lived buffer (weights / KV / rope): its own dma
           run so freeing it returns the pages immediately. */
        ewokos_addr_t va = dma_alloc((uint32_t)aligned);
        if (!va) {
            slog("kuda: dma alloc failed bytes=%zu used=%llu\n",
                 aligned, (unsigned long long)vc->used);
            free(a);
            return KUDA_ERROR_OUT_OF_MEMORY;
        }
        a->va = (uint32_t *)(uintptr_t)va;
        a->phy = dma_phy_addr(va);
    } else {
        struct v3d_pool *pool = vc->pools;
        while (pool && aligned > pool->size - pool->used)
            pool = pool->next;
        if (!pool) {
            size_t pool_size = aligned > V3D_POOL_BYTES ? aligned : V3D_POOL_BYTES;
            pool = (struct v3d_pool *)calloc(1, sizeof(*pool));
            if (!pool) {
                free(a);
                return KUDA_ERROR_OUT_OF_MEMORY;
            }
            ewokos_addr_t va = dma_alloc((uint32_t)pool_size);
            if (!va && pool_size != aligned) {
                pool_size = aligned;
                va = dma_alloc((uint32_t)pool_size);
            }
            if (!va) {
                slog("kuda: %zu-byte dma pool alloc failed for bytes=%zu used=%llu\n",
                     pool_size, bytes, (unsigned long long)vc->used);
                free(pool);
                free(a);
                return KUDA_ERROR_OUT_OF_MEMORY;
            }
            pool->va = (uint32_t *)(uintptr_t)va;
            pool->phy = dma_phy_addr(va);
            pool->size = pool_size;
            pool->next = vc->pools;
            vc->pools = pool;
        }
        a->pool = pool;
        a->va = (uint32_t *)((uint8_t *)pool->va + pool->used);
        a->phy = pool->phy + pool->used;
        pool->used += aligned;
        pool->live++;
    }
    a->next = vc->allocs;
    vc->allocs = a;
    vc->used += bytes;
    *dptr = (CUdeviceptr)(uintptr_t)a->va;
    return KUDA_SUCCESS;
}

static struct v3d_alloc *find_range(CUcontext ctx, CUdeviceptr ptr, size_t bytes,
                                    size_t *offset)
{
    struct v3d_ctx *vc = (struct v3d_ctx *)ctx->be_priv;
    for (struct v3d_alloc *a = vc->allocs; a; a = a->next) {
        uintptr_t base = (uintptr_t)a->va;
        if (ptr >= base && ptr - base <= a->size &&
            bytes <= a->size - (size_t)(ptr - base)) {
            *offset = (size_t)(ptr - base);
            return a;
        }
    }
    return NULL;
}

static CUresult v3d_mem_free(CUcontext ctx, CUdeviceptr dptr)
{
    struct v3d_ctx *vc = (struct v3d_ctx *)ctx->be_priv;
    v3d_finish(vc);
    for (struct v3d_alloc **pp = &vc->allocs; *pp; pp = &(*pp)->next) {
        struct v3d_alloc *a = *pp;
        if ((CUdeviceptr)(uintptr_t)a->va == dptr) {
            /* the device may still alias these pages: drain before any of them
               can be handed to a new owner (see v3d_release_ok) */
            int drained = v3d_release_ok(vc);
            *pp = a->next;
            /* a leaked run keeps its pages, so it keeps its accounting too */
            if (drained)
                vc->used -= a->size;
            if (a->pool) {
                struct v3d_pool *pool = a->pool;
                pool->live--;
                if (pool->live == 0) {
                    /* Last slice gone: give the whole pool back so the
                       bump space does not accumulate across requests. */
                    for (struct v3d_pool **qp = &vc->pools; *qp;
                         qp = &(*qp)->next) {
                        if (*qp == pool) {
                            *qp = pool->next;
                            break;
                        }
                    }
                    pool_free(pool, drained);
                }
            }
            free_alloc(a, drained);
            return KUDA_SUCCESS;
        }
    }
    return KUDA_ERROR_INVALID_VALUE;
}

static CUresult v3d_mem_info(CUcontext ctx, size_t *free_bytes, size_t *total)
{
    struct v3d_ctx *vc = (struct v3d_ctx *)ctx->be_priv;
    *total = total_mem();
    *free_bytes = *total - vc->used;
    return KUDA_SUCCESS;
}

static CUresult v3d_memcpy_h2d(CUcontext ctx, CUdeviceptr dst, const void *src,
                               size_t bytes)
{
    CUresult fr = v3d_finish((struct v3d_ctx *)ctx->be_priv);
    if (fr != KUDA_SUCCESS)
        return fr;
    size_t off;
    if (!find_range(ctx, dst, bytes, &off))
        return KUDA_ERROR_INVALID_VALUE;
    memcpy((void *)(uintptr_t)dst, src, bytes);
    (void)off;
    return KUDA_SUCCESS;
}

static CUresult v3d_memcpy_d2h(CUcontext ctx, void *dst, CUdeviceptr src,
                               size_t bytes)
{
    CUresult fr = v3d_finish((struct v3d_ctx *)ctx->be_priv);
    if (fr != KUDA_SUCCESS)
        return fr;
    size_t off;
    if (!find_range(ctx, src, bytes, &off))
        return KUDA_ERROR_INVALID_VALUE;
    memcpy(dst, (const void *)(uintptr_t)src, bytes);
    (void)off;
    return KUDA_SUCCESS;
}

static CUresult v3d_memcpy_d2d(CUcontext ctx, CUdeviceptr dst, CUdeviceptr src,
                               size_t bytes)
{
    CUresult fr = v3d_finish((struct v3d_ctx *)ctx->be_priv);
    if (fr != KUDA_SUCCESS)
        return fr;
    size_t dst_off, src_off;
    if (!find_range(ctx, dst, bytes, &dst_off) ||
        !find_range(ctx, src, bytes, &src_off))
        return KUDA_ERROR_INVALID_VALUE;
    memmove((void *)(uintptr_t)dst, (const void *)(uintptr_t)src, bytes);
    return KUDA_SUCCESS;
}

static CUresult v3d_memset_d8(CUcontext ctx, CUdeviceptr dst, unsigned char v,
                              size_t bytes)
{
    CUresult fr = v3d_finish((struct v3d_ctx *)ctx->be_priv);
    if (fr != KUDA_SUCCESS)
        return fr;
    size_t off;
    if (!find_range(ctx, dst, bytes, &off))
        return KUDA_ERROR_INVALID_VALUE;
    memset((void *)(uintptr_t)dst, v, bytes);
    return KUDA_SUCCESS;
}

static CUresult v3d_memset_d32(CUcontext ctx, CUdeviceptr dst, unsigned int v,
                               size_t count)
{
    size_t off;
    CUresult fr = v3d_finish((struct v3d_ctx *)ctx->be_priv);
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

static CUresult v3d_launch(CUcontext ctx, CUfunction f,
                           const struct kuda_launch_cfg *cfg)
{
    struct v3d_ctx *vc = (struct v3d_ctx *)ctx->be_priv;
    if (f->be_id < 0)
        f->be_id = (int)(f->kernel - f->mod->kernels);
    unsigned index = (unsigned)f->be_id;
    if (index >= (unsigned)f->mod->nkernels)
        return KUDA_ERROR_INVALID_HANDLE;
    const uint8_t *records = f->mod->image_copy + sizeof(struct v3d_kuda_header);
    const struct v3d_kuda_record *rec =
        (const struct v3d_kuda_record *)(records + index * sizeof(*rec));
    const struct {
        uint32_t count;
        int handles[];
    } *state = (const void *)f->mod->be_priv;
    if (!state || cfg->smem > rec->shared_size)
        return KUDA_ERROR_NOT_SUPPORTED;
    if (state->handles[index] < 0) {
        CUresult ur = v3d_prog_resident(f->mod, index, rec);
        if (ur != KUDA_SUCCESS)
            return ur;
    }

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
            if (!(rec->params[p].flags & V3D_KUDA_PARAM_ROWS))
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
    if (rec->grid_stride && groups[0] > V3D_GS_MAX_WG) {
        /* grid-stride kernel: collapse to one persistent workgroup per QPU;
           the kernel's gridDim stride loop still covers the whole output
           (u_gdim below is updated to the collapsed count). */
        groups[0] = V3D_GS_MAX_WG;
    }
    /* fresh canvas per launch: the retired-job identity check in the daemon
       keys on this address (CFG6), so it must differ from the previous
       dispatch even when the same kernel launches back to back */
    uint32_t *unif_canvas = vc->uniform[vc->unif_slot];
    vc->unif_slot = (vc->unif_slot + 1u) % V3D_UNIFORM_SLOTS;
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
            req.args[i] = g2d_canvas_dma((ewokos_addr_t)(uintptr_t)unif_canvas,
                                         V3D_UNIFORM_BYTES,
                                         V3D_UNIFORM_BYTES / 4u, 1);
            continue;
        }
        size_t off;
        struct v3d_alloc *a = find_range(ctx, ptr, 1, &off);
        if (!a || off > UINT32_MAX || a->size - off < 4)
            return KUDA_ERROR_INVALID_VALUE;
        /* dma canvas attach gate: the daemon resolves the SSBO base
           linearly from the sys_dma window and the QPU reads it as a
           vec4 uniform, so an interior pointer only needs dword
           alignment (allocation bases are page-aligned by construction). */
        if (ptr & 3u)
            return KUDA_ERROR_INVALID_VALUE;
        /* Map span = the rest of the owning dma run: pool remainder for
           pooled slices, allocation remainder for standalone runs.  The
           daemon resolves the exact physical base of ptr from the sys_dma
           window, so the SSBO lands on the argument, not the run base. */
        uint32_t span = a->pool
            ? (uint32_t)(a->pool->size - (size_t)(ptr - (uintptr_t)a->pool->va))
            : (uint32_t)(a->size - off);
        req.args[i] = g2d_canvas_dma((ewokos_addr_t)ptr, span, span / 4u, 1);
    }
    uint32_t unif[V3D_UNIFORM_BYTES / 4u];
    if (rec->uniform_dwords * 4u > V3D_UNIFORM_BYTES)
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
        /* gridDim/blockDim: the CSD carries no num-workgroups QUNIFORM, so
           the launcher fills the injected uniforms.  u_gdim is the dispatch
           group count and u_bdim the compiled workgroup shape, keeping
           gridDim*blockDim == total threads for grid-stride loops. */
        for (unsigned a = 0; a < 3; a++) {
            if (rec->gdim_dwords[a] != V3D_KUDA_NO_DWORD)
                unif[rec->gdim_dwords[a]] = groups[a];
            if (rec->bdim_dwords[a] != V3D_KUDA_NO_DWORD)
                unif[rec->bdim_dwords[a]] = rec->local_size[a];
        }
        req.num_uniforms = rec->uniform_dwords;
    }
    if (rec->uniform_dwords) {
        memcpy(unif_canvas, unif, rec->uniform_dwords * 4u);
        /* advertise the SEGMENT CAPACITY, not this launch's uniform span:
           the geometry gate checks size >= num_uniforms*4 and
           w == num_uniforms, and a constant capacity keeps one canvas
           shape for every kernel.  dma canvases are mapped per dispatch
           (never attach-cached), so there is no frozen first-fill size. */
        req.unif = g2d_canvas_dma((ewokos_addr_t)(uintptr_t)unif_canvas,
                                  V3D_UNIFORM_BYTES, rec->uniform_dwords, 1);
    }
    /* synchronous dispatch: this machine's bsp_cl has no deferred submit,
       so the daemon's cl_defer/cl_batch services would decline (-2) */
    /* From here on the device may still be working through this launch's
       trailing requests, so a later release has to ask for the drain. */
    vc->launched = 1;
    int rc = g2d_cl_dispatch(&req);
    if (rc != G2D_OK) {
        slog("kuda: launch %s rc=%d groups=%u,%u,%u local=%u args=%u uniforms=%u shared=%u\n",
             rec->name, rc, groups[0], groups[1], groups[2], local,
             req.num_args, req.num_uniforms, rec->shared_size);
        return KUDA_ERROR_LAUNCH_FAILED;
    }
    return KUDA_SUCCESS;
}

static CUresult v3d_stream_nop(CUstream s) { (void)s; return KUDA_SUCCESS; }
static CUresult v3d_stream_sync(CUcontext c, CUstream s)
{ (void)s; return v3d_finish((struct v3d_ctx *)c->be_priv); }
static CUresult v3d_stream_wait(CUcontext c, CUstream s, CUevent e, unsigned f)
{ (void)s; (void)e; (void)f; return v3d_finish((struct v3d_ctx *)c->be_priv); }
static CUresult v3d_event_create(CUevent e)
{ e->be_priv = NULL; return KUDA_SUCCESS; }
static CUresult v3d_event_destroy(CUevent e)
{ free(e->be_priv); e->be_priv = NULL; return KUDA_SUCCESS; }
static CUresult v3d_event_record(CUevent e, CUstream s)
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
static CUresult v3d_event_nop(CUevent e) { (void)e; return KUDA_SUCCESS; }
static CUresult v3d_event_sync(CUevent e)
{ return v3d_finish((struct v3d_ctx *)e->ctx->be_priv); }
static CUresult v3d_event_elapsed(CUevent start, CUevent end, float *ms)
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
 * v3d_launch dispatch an ordinary kuLaunchKernel uses; each launch runs to
 * completion on the GPU.  Nothing to pre-build at instantiate; empty nodes
 * carry no function.  No NOT_SUPPORTED degradation on this backend. */
static CUresult v3d_graph_instantiate(CUcontext ctx, struct CUgraphExec_st *exec,
                                      const struct kuda_launch_cfg *launches, size_t n)
{
    (void)ctx; (void)exec; (void)launches; (void)n;
    return KUDA_SUCCESS;
}

static CUresult v3d_graph_exec(CUcontext ctx, struct CUgraphExec_st *exec,
                               const struct kuda_launch_cfg *launches, size_t n)
{
    (void)exec;
    for (size_t i = 0; i < n; i++) {
        if (!launches[i].func)
            continue; /* empty join node */
        CUresult r = v3d_launch(ctx, launches[i].func, &launches[i]);
        if (r)
            return r;
    }
    return KUDA_SUCCESS;
}

static void v3d_graph_exec_destroy(CUcontext ctx, struct CUgraphExec_st *exec)
{
    (void)ctx; (void)exec;
}

static const struct kuda_backend v3d_backend = {
    .name = "raspi5-v3d",
    .image_arch = V3D_KUDA_ARCH,
    .probe = v3d_probe,
    .device_name = v3d_device_name,
    .device_attr = v3d_device_attr,
    .device_total_mem = v3d_device_total_mem,
    .ctx_create = v3d_ctx_create,
    .ctx_destroy = v3d_ctx_destroy,
    .ctx_sync = v3d_ctx_sync,
    .module_load_image = v3d_module_load_image,
    .module_load = v3d_module_load,
    .module_unload = v3d_module_unload,
    .mem_alloc = v3d_mem_alloc,
    .mem_free = v3d_mem_free,
    .mem_info = v3d_mem_info,
    .memcpy_h2d = v3d_memcpy_h2d,
    .memcpy_d2h = v3d_memcpy_d2h,
    .memcpy_d2d = v3d_memcpy_d2d,
    .memset_d8 = v3d_memset_d8,
    .memset_d32 = v3d_memset_d32,
    .launch = v3d_launch,
    .stream_create = v3d_stream_nop,
    .stream_destroy = v3d_stream_nop,
    .stream_sync = v3d_stream_sync,
    .stream_query = v3d_stream_sync,
    .stream_wait_event = v3d_stream_wait,
    .event_create = v3d_event_create,
    .event_destroy = v3d_event_destroy,
    .event_record = v3d_event_record,
    .event_sync = v3d_event_sync,
    .event_query = v3d_event_nop,
    .event_elapsed = v3d_event_elapsed,
    .graph_instantiate = v3d_graph_instantiate,
    .graph_exec = v3d_graph_exec,
    .graph_exec_destroy = v3d_graph_exec_destroy,
};

const struct kuda_backend *kuda_backend_bsp(void)
{
    return &v3d_backend;
}