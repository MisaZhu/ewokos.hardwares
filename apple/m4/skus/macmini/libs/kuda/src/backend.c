/*
 * backend.c - apple/m4 Apple AGX (M4 G16G) hardware backend.
 *
 * Two transports, selected at build time (KUDA_M4_BACKEND in the Makefile):
 * - g2d (default, -DKUDA_M4_G2D): rides g2dd's kllm IPC like the kllm
 *   engine, so the client coexists with the desktop's GPU offload.
 *   Registration goes through G2D_DEV_CNTL_KLLM_REGISTER, mappings through
 *   KLLM_MAP and launches through KLLM_SUBMIT; g2dd owns libagx.  Launches
 *   are queued into a per-context batch command buffer and flushed as one
 *   KLLM_SUBMIT (up to 195 chained jobs in a single firmware Work, which
 *   g2dd runs to completion inside its agx_dispatch_kllm); the queue is
 *   flushed at every sync, device-memory access or when full.  A per-launch
 *   submit was measured at ~1.4 ms (44 launches/token = ~60 ms/token for
 *   llm decode), so batching the whole token into one round trip is what
 *   makes the compute path usable.
 * - direct: links libagx and owns the AGX driver in-process: agx_init boots
 *   the firmware, m4k kernels register lazily at first launch through
 *   agx_shader_register (code copied into free slots of the dynamic compute
 *   code region) and every launch runs to completion inside
 *   agx_dispatch_kllm (synchronous retire-stamp wait, no queue).
 *   The client must therefore be the sole AGX owner: do not run it
 *   alongside g2dd GPU offload on the same boot.
 *
 * Device allocations are kernel sys_dma runs (dma_alloc): physically
 * contiguous NOCACHE memory, CPU-mapped at the dma window VA and GPU-mapped
 * through the kllm map verb at a bump-allocated VA in a dedicated window
 * (0x6000000000+, 16KiB aligned, clear of the AGX 2D alias window at
 * 0x4000000000..0x40c0000000 and the bsp kllm slots at 0x5000000000+).
 * CUdeviceptr is the GPU VA; memcpy translates through the allocation
 * table to the CPU alias (NOCACHE, so no cache maintenance).  GPU VAs are
 * never reused: freed runs keep their stale PTEs but no launch can name
 * them again (a free flushes the pending batch first).
 *
 * Launch packing mirrors the v3d backend: pointer args bind res_va[declared
 * binding] (null pointers ride the context scratch page + u_null_mask),
 * scalars/gridDim/blockDim pack the per-job params page at AGX binding 3
 * (<= 256 bytes, the agx_dispatch_kllm limit).  rows_per_group kernels are
 * sized to one pass over their rows; grid-stride collapse is deferred until
 * measured on the device (the full grid is always correct).
 */
#include "internal.h"
#include "kfatbin.h"
#include "m4_kuda_image.h"
#include <agx/agx.h>
#ifdef KUDA_M4_G2D
#include <g2dclient/g2dclient.h>
#include <m4_pgl.h>
#endif
#include <ewoksys/klog.h>
#include <ewoksys/dma.h>
#include <ewoksys/sys.h>
#include <ewoksys/shm.h>
#include <sys/ipc.h>
#include <sys/shm.h>
#include <unistd.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define M4_TOTAL_MEM_FALLBACK ((uint64_t)8 << 30)
/* AGX user UAT page: agx_kllm_map demands 16KiB-aligned VA and physical */
#define M4_MAP_ALIGN 0x4000u
#ifdef KUDA_M4_G2D
/* Deferred kllm batch: g2dd's submit command carries up to 195 chained jobs
   in one firmware Work (agx_dispatch_kllm), each with its own params page
   (<= 256 bytes at AGX binding 3).  Layout of the per-context dma command
   buffer: header, then the fixed 195-job array, then one 256-byte params
   slot per job. */
#define M4_KLLM_BATCH_MAX 195u
#define M4_KLLM_PARAMS_MAX 256u
#define M4_KLLM_JOBS_OFF ((uint32_t)sizeof(g2d_kllm_cmd_hdr_t))
#define M4_KLLM_PARAMS_OFF (M4_KLLM_JOBS_OFF + \
        M4_KLLM_BATCH_MAX * (uint32_t)sizeof(g2d_kllm_job_t))
#define M4_KLLM_CMD_BYTES (M4_KLLM_PARAMS_OFF + \
        M4_KLLM_BATCH_MAX * M4_KLLM_PARAMS_MAX)
#endif
/* Dedicated GPU VA window for kuda allocations: above every static AGX
   buffer slot (0x200000000..0x3080000000) and the code region
   (0x10000000000), below the 42-bit UAT ceiling.  Bump-only: the window
   spans 3.75 TiB, far beyond any dma-backed workload. */
#define M4_GPU_VA_BASE 0x6000000000ULL
#define M4_GPU_VA_END  (1ULL << 42)

/* One device-reachable run: dma_alloc when the process holds CAP_DMA,
   otherwise a NOCACHE shm segment (also a physically-contiguous run from
   the same device-reachable range, usable by unprivileged GUI apps). */
struct m4_run {
    uint8_t *cpu;
    uint64_t phy;
    uint64_t dma_va;       /* sys_dma-window VA g2dd resolves to phy */
    int shmid;             /* >= 0: shm segment, -1: dma_alloc run */
    uint32_t bytes;
};

static uint32_t g_shm_seq;

static int m4_run_alloc(uint32_t aligned, struct m4_run *r)
{
    memset(r, 0, sizeof(*r));
    r->shmid = -1;
    if (aligned == 0 || aligned > 0x7fffffffu)
        return 0;
    ewokos_addr_t va = dma_alloc(aligned);
    if (va) {
        r->cpu = (uint8_t *)(uintptr_t)va;
        r->phy = dma_phy_addr(va);
        r->dma_va = (uint64_t)va;
        r->bytes = aligned;
        return 1;
    }
    /* Desktop-launched apps run as uid 100 with an empty cnode (no
       CAP_DMA). Every shm segment is a contiguous device-reachable run, so
       derive the sys_dma-window VA g2dd expects from its physical base. */
    sys_info_t si;
    memset(&si, 0, sizeof(si));
    if (sys_get_sys_info(&si) != 0 || si.sys_dma.size == 0 ||
            si.sys_dma.v_base == 0)
        return 0;
    int id = -1;
    for (int i = 0; i < 8 && id <= 0; i++) {
        key_t key = (key_t)(0x4b445230u +
                (((uint32_t)getpid() & 0xffffu) << 16) +
                (g_shm_seq++ & 0xffffu));
        id = shmget(key, (int)aligned,
                0666 | IPC_CREAT | IPC_EXCL | SHM_NOCACHE);
    }
    if (id <= 0) {
        slog("kuda-m4: shmget failed bytes=%u (no CAP_DMA)\n", aligned);
        return 0;
    }
    void *map = shmat(id, 0, 0);
    if (map == NULL || map == (void *)-1) {
        shmctl(id, IPC_RMID, NULL);
        return 0;
    }
    ewokos_addr_t phy = shm_phy_addr(id, (ewokos_addr_t)(uintptr_t)map);
    if (phy == 0 || phy < si.sys_dma.phy_base ||
            phy - si.sys_dma.phy_base >= si.sys_dma.size ||
            aligned > si.sys_dma.size - (phy - si.sys_dma.phy_base)) {
        slog("kuda-m4: shm phy out of sys_dma range\n");
        shmdt(map);
        return 0;
    }
    r->cpu = (uint8_t *)map;
    r->phy = (uint64_t)phy;
    r->dma_va = (uint64_t)(si.sys_dma.v_base + (phy - si.sys_dma.phy_base));
    r->shmid = id;
    r->bytes = aligned;
    return 1;
}

static void m4_run_free(struct m4_run *r)
{
    if (r == NULL || r->cpu == NULL)
        return;
    if (r->shmid >= 0)
        shmdt(r->cpu);
    else
        dma_free((ewokos_addr_t)(uintptr_t)r->cpu);
    memset(r, 0, sizeof(*r));
    r->shmid = -1;
}

struct m4_alloc {
    struct m4_alloc *next;
    uint8_t *cpu;          /* NOCACHE dma/shm window alias */
    uint64_t gpu;          /* AGX UAT VA (the CUdeviceptr) */
    uint64_t phy;
    size_t size;
    struct m4_run run;
};

struct m4_ctx {
    struct m4_alloc *allocs;
    size_t used;
    /* scratch page for null pointer args: dispatch rejects a zero res_va,
       so a null SSBO binds here and the kernel skips it via u_null_mask */
    uint8_t *null_cpu;
    uint64_t null_gpu;
    struct m4_run null_run;
#ifdef KUDA_M4_G2D
    /* per-context kllm batch command buffer: header + job array +
       params slots; launches append here and m4_flush submits the batch */
    uint8_t *cmd_cpu;
    uint64_t cmd_va;
    uint32_t pending;      /* jobs queued in cmd_cpu, not yet submitted */
    struct m4_run cmd_run;
#endif
};

static uint64_t g_next_gpu_va = M4_GPU_VA_BASE;

CUresult m4_module_parse(CUmodule mod, const void *image, size_t size_hint);
const struct m4_kuda_record *m4_module_record(CUmodule mod, unsigned index);

/* layout shared with image.c's module state (ids indexed by kernel ordinal) */
struct m4_module_state {
    uint32_t count;
    int ids[];
};

/* First-launch registration: copy one kernel's main/launch into free AGX
   code slots and remember the shader id.  The id lives for the driver's
   lifetime (no unregister); a full code region declines the launch. */
static CUresult m4_shader_register(CUmodule mod, unsigned index)
{
    struct m4_module_state *state = (struct m4_module_state *)mod->be_priv;
    if (!state || index >= state->count)
        return KUDA_ERROR_INVALID_HANDLE;
    if (state->ids[index] >= 0)
        return KUDA_SUCCESS;
    const struct m4_kuda_record *rec = m4_module_record(mod, index);
    if (!rec)
        return KUDA_ERROR_INVALID_HANDLE;
    int id;
#ifdef KUDA_M4_G2D
    /* the blobs ride a transient dma command buffer; g2dd copies them into
       its code region, so the run goes back right after the round trip */
    _Static_assert(sizeof(g2d_kllm_reg_cmd_t) % 8 == 0,
                   "g2d reg header must stay 8-byte aligned (main_off)");
    uint32_t main_off = (uint32_t)sizeof(g2d_kllm_reg_cmd_t);
    uint32_t launch_off = main_off + ((rec->main_bytes + 7u) & ~7u);
    uint32_t total = launch_off + rec->launch_bytes;
    struct m4_run run;
    if (!m4_run_alloc((total + M4_MAP_ALIGN - 1) & ~(M4_MAP_ALIGN - 1), &run))
        return KUDA_ERROR_OUT_OF_MEMORY;
    uint8_t *buf = run.cpu;
    g2d_kllm_reg_cmd_t reg;
    memset(&reg, 0, sizeof(reg));
    reg.magic = G2D_KLLM_REG_CMD_MAGIC;
    reg.total_bytes = total;
    reg.main_off = main_off;
    reg.main_size = rec->main_bytes;
    reg.launch_off = launch_off;
    reg.launch_size = rec->launch_bytes;
    reg.code_entry = rec->code_entry;
    reg.local[0] = (uint16_t)rec->local_size[0];
    reg.local[1] = (uint16_t)rec->local_size[1];
    reg.local[2] = (uint16_t)rec->local_size[2];
    reg.resource_count = (uint8_t)rec->resource_count;
    memcpy(reg.resource_binding, rec->resource_binding, rec->resource_count);
    memcpy(reg.name, rec->name, sizeof(reg.name));
    memcpy(buf, &reg, sizeof(reg));
    memcpy(buf + main_off, mod->image_copy + rec->main_offset, rec->main_bytes);
    memcpy(buf + launch_off, mod->image_copy + rec->launch_offset, rec->launch_bytes);
    id = g2d_kllm_register(run.dma_va, total);
    m4_run_free(&run);
#else
    struct agx_compute_shader cs;
    memset(&cs, 0, sizeof(cs));
    cs.name = rec->name;
    cs.main = mod->image_copy + rec->main_offset;
    cs.main_size = rec->main_bytes;
    cs.launch = mod->image_copy + rec->launch_offset;
    cs.launch_size = rec->launch_bytes;
    cs.code_entry = rec->code_entry;
    cs.local[0] = (uint16_t)rec->local_size[0];
    cs.local[1] = (uint16_t)rec->local_size[1];
    cs.local[2] = (uint16_t)rec->local_size[2];
    cs.resource_count = (uint8_t)rec->resource_count;
    memcpy(cs.resource_binding, rec->resource_binding, rec->resource_count);
    id = agx_shader_register(&cs);
#endif
    if (id < 0) {
        slog("kuda-m4: shader register %s failed rc=%d (code region full?)\n",
             rec->name, id);
        return KUDA_ERROR_LAUNCH_OUT_OF_RESOURCES;
    }
    state->ids[index] = id;
    return KUDA_SUCCESS;
}

static int m4_ready_state; /* 0 = unprobed, 1 = ready, -1 = unavailable */

static int m4_ensure_ready(void)
{
    if (m4_ready_state == 0) {
#ifdef KUDA_M4_G2D
        uint32_t version = 0;
        int rc = g2d_get_version(&version);
        m4_ready_state = (rc == G2D_OK && version == M4_PGL_VERSION) ? 1 : -1;
        slog("kuda-m4: g2d AGX backend %s (rc=%d version=%u)\n",
             m4_ready_state == 1 ? "ready" : "unavailable", rc, version);
#else
        int rc = agx_init();
        m4_ready_state = (rc == AGX_OK && agx_ready()) ? 1 : -1;
        slog("kuda-m4: AGX driver %s\n",
             m4_ready_state == 1 ? "ready" : "unavailable");
#endif
    }
#ifndef KUDA_M4_G2D
    if (m4_ready_state == 1 && !agx_ready())
        m4_ready_state = -1;
#endif
    return m4_ready_state == 1;
}

static uint64_t m4_total_mem(void)
{
    static uint64_t total = 0;
    if (total == 0) {
        sys_info_t info;
        if (sys_get_sys_info(&info) == 0 && info.sys_dma.size != 0)
            total = (uint64_t)info.sys_dma.size;
        else
            total = M4_TOTAL_MEM_FALLBACK;
    }
    return total;
}

static size_t total_mem(void)
{
    uint64_t total = m4_total_mem();
    return total > SIZE_MAX ? SIZE_MAX : (size_t)total;
}

static int m4_probe(void)
{
    const char *enable = getenv("M4_ENABLE");
    if (enable != NULL && enable[0] == '0' && enable[1] == '\0') {
        slog("kuda: M4_ENABLE=0, staying on the CPU simulator\n");
        return 0;
    }
    return m4_ensure_ready() ? 1 : 0;
}

static CUresult m4_device_name(CUdevice dev, char *name, int len)
{
    (void)dev;
    strncpy(name, "Apple M4 GPU (AGX G16G)", (size_t)len - 1);
    name[len - 1] = '\0';
    return KUDA_SUCCESS;
}

static CUresult m4_device_attr(CUdevice dev, CUdevice_attribute attrib, int *pi)
{
    (void)dev;
    switch (attrib) {
    case KU_DEVICE_ATTRIBUTE_MAX_THREADS_PER_BLOCK:
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_X:
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_Y:
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_Z:
        *pi = 1024;  /* AGX workgroup limit (x*y*z <= 1024) */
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
        *pi = 0;     /* the Apple9 compute subset declines shared memory */
        break;
    case KU_DEVICE_ATTRIBUTE_TOTAL_CONSTANT_MEMORY:
        *pi = 65536;
        break;
    case KU_DEVICE_ATTRIBUTE_WARP_SIZE:
        *pi = 32;    /* AGX SIMD-group width */
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_REGISTERS_PER_BLOCK:
    case KU_DEVICE_ATTRIBUTE_MAX_REGISTERS_PER_MULTIPROCESSOR:
        *pi = 65536;
        break;
    case KU_DEVICE_ATTRIBUTE_CLOCK_RATE:
        return KUDA_ERROR_NOT_SUPPORTED;
    case KU_DEVICE_ATTRIBUTE_MULTIPROCESSOR_COUNT:
        *pi = 10;    /* M4 base GPU cores */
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
        *pi = 1024;
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCKS_PER_MULTIPROCESSOR:
        *pi = 16;
        break;
    case KU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MAJOR:
        *pi = 9;     /* Apple9 */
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
    return m4_device_attr(0, attrib, pi);
}

static CUresult m4_device_total_mem(CUdevice dev, size_t *bytes)
{
    (void)dev;
    *bytes = total_mem();
    return KUDA_SUCCESS;
}

/* Submit the queued launch batch as one KLLM_SUBMIT command; g2dd chains
   every job of the batch into a single firmware Work and waits for it, so
   this is the ONLY per-round-trip cost for the launches between two sync
   points (one per decoded token).  Idempotent when nothing is pending. */
static CUresult m4_flush(struct m4_ctx *mc)
{
#ifdef KUDA_M4_G2D
    if (mc->pending == 0)
        return KUDA_SUCCESS;
    uint32_t n = mc->pending;
    g2d_kllm_cmd_hdr_t hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.magic = G2D_KLLM_CMD_MAGIC;
    hdr.count = n;
    hdr.total_bytes = M4_KLLM_PARAMS_OFF + n * M4_KLLM_PARAMS_MAX;
    memcpy(mc->cmd_cpu, &hdr, sizeof(hdr));
    int rc = g2d_kllm_submit(mc->cmd_va, hdr.total_bytes);
    mc->pending = 0;
    if (rc != G2D_OK) {
        slog("kuda-m4: batch submit rc=%d jobs=%u\n", rc, n);
        return rc == G2D_ERR_NOT_SUPPORTED ? KUDA_ERROR_NOT_SUPPORTED
                                           : KUDA_ERROR_LAUNCH_FAILED;
    }
#else
    (void)mc;
#endif
    return KUDA_SUCCESS;
}

/* Flush the pending batch: every launch between two sync points runs inside
   one agx_dispatch_kllm Work (retire-stamp wait), so flushing IS the sync. */
static CUresult m4_finish(struct m4_ctx *mc)
{
    return m4_flush(mc);
}

/* Map a dma run into the AGX UAT at the next bump VA.  Returns the GPU VA
   or 0.  The mapping lives for the driver's lifetime (no unmap verb); the
   VA is never handed out again, so a freed run's stale PTEs are inert. */
static uint64_t m4_gpu_map(ewokos_addr_t dma_va, size_t bytes)
{
    uint64_t len = ((uint64_t)bytes + M4_MAP_ALIGN - 1) & ~(M4_MAP_ALIGN - 1);
    if (g_next_gpu_va + len > M4_GPU_VA_END)
        return 0;
    uint64_t va = g_next_gpu_va;
#ifdef KUDA_M4_G2D
    /* g2dd resolves the dma VA to physical itself; the dispatch path
       flushes the dirty UAT TLB before the first job runs */
    if (g2d_kllm_map(va, (uint64_t)dma_va, (uint32_t)len) != G2D_OK)
        return 0;
#else
    if (agx_kllm_map(va, dma_phy_addr(dma_va), (uint32_t)len) != AGX_OK)
        return 0;
    agx_kllm_flush();
#endif
    g_next_gpu_va += len;
    return va;
}

static CUresult m4_ctx_create(CUcontext ctx)
{
    struct m4_ctx *mc = (struct m4_ctx *)calloc(1, sizeof(*mc));
    if (!mc)
        return KUDA_ERROR_OUT_OF_MEMORY;
    if (!m4_run_alloc(M4_MAP_ALIGN, &mc->null_run)) {
        free(mc);
        return KUDA_ERROR_OUT_OF_MEMORY;
    }
    mc->null_cpu = mc->null_run.cpu;
    mc->null_gpu = m4_gpu_map(mc->null_run.dma_va, M4_MAP_ALIGN);
    if (!mc->null_gpu) {
        m4_run_free(&mc->null_run);
        free(mc);
        return KUDA_ERROR_OUT_OF_MEMORY;
    }
    memset(mc->null_cpu, 0, M4_MAP_ALIGN);
#ifdef KUDA_M4_G2D
    /* batch command buffer: header + up to 195 jobs + 256-byte params
       slots; CPU-only (g2dd reads it through the dma/shm window) */
    uint32_t cmd_bytes = (M4_KLLM_CMD_BYTES + M4_MAP_ALIGN - 1) &
                         ~(M4_MAP_ALIGN - 1);
    if (!m4_run_alloc(cmd_bytes, &mc->cmd_run)) {
        m4_run_free(&mc->null_run);
        free(mc);
        return KUDA_ERROR_OUT_OF_MEMORY;
    }
    mc->cmd_cpu = mc->cmd_run.cpu;
    mc->cmd_va = mc->cmd_run.dma_va;
#endif
    ctx->be_priv = mc;
    return KUDA_SUCCESS;
}

static CUresult m4_ctx_destroy(CUcontext ctx)
{
    struct m4_ctx *mc = (struct m4_ctx *)ctx->be_priv;
    m4_finish(mc);
    while (mc->allocs) {
        struct m4_alloc *a = mc->allocs;
        mc->allocs = a->next;
        m4_run_free(&a->run);
        free(a);
    }
    m4_run_free(&mc->null_run);
#ifdef KUDA_M4_G2D
    m4_run_free(&mc->cmd_run);
#endif
    free(mc);
    ctx->be_priv = NULL;
    return KUDA_SUCCESS;
}

static CUresult m4_ctx_sync(CUcontext ctx)
{
    return m4_finish((struct m4_ctx *)ctx->be_priv);
}

static CUresult m4_module_load_image(CUmodule mod, const void *image,
                                     size_t size_hint)
{
    if (!m4_ensure_ready())
        return KUDA_ERROR_NO_DEVICE;
    return m4_module_parse(mod, image, size_hint);
}

static CUresult m4_module_load(CUmodule mod)
{
    (void)mod;
    return KUDA_SUCCESS;
}

static CUresult m4_module_unload(CUmodule mod)
{
    /* registered code slots persist in the agx driver (no unregister);
       only the module's own copy and id table go back */
    free(mod->be_priv);
    mod->be_priv = NULL;
    return KUDA_SUCCESS;
}

static CUresult m4_mem_alloc(CUcontext ctx, CUdeviceptr *dptr, size_t bytes)
{
    struct m4_ctx *mc = (struct m4_ctx *)ctx->be_priv;
    if (bytes > UINT32_MAX || bytes > total_mem() - mc->used)
        return KUDA_ERROR_OUT_OF_MEMORY;
    size_t asz = bytes ? bytes : 1;
    size_t aligned = (asz + M4_MAP_ALIGN - 1) & ~(M4_MAP_ALIGN - 1);
    struct m4_alloc *a = (struct m4_alloc *)calloc(1, sizeof(*a));
    if (!a)
        return KUDA_ERROR_OUT_OF_MEMORY;
    if (!m4_run_alloc((uint32_t)aligned, &a->run)) {
        slog("kuda-m4: run alloc failed bytes=%zu used=%llu\n",
             aligned, (unsigned long long)mc->used);
        free(a);
        return KUDA_ERROR_OUT_OF_MEMORY;
    }
    a->cpu = a->run.cpu;
    a->phy = a->run.phy;
    a->size = bytes;
    a->gpu = m4_gpu_map(a->run.dma_va, aligned);
    if (!a->gpu) {
        m4_run_free(&a->run);
        free(a);
        return KUDA_ERROR_OUT_OF_MEMORY;
    }
    a->next = mc->allocs;
    mc->allocs = a;
    mc->used += bytes;
    *dptr = (CUdeviceptr)a->gpu;
    return KUDA_SUCCESS;
}

static struct m4_alloc *find_range(CUcontext ctx, CUdeviceptr ptr, size_t bytes,
                                   size_t *offset)
{
    struct m4_ctx *mc = (struct m4_ctx *)ctx->be_priv;
    for (struct m4_alloc *a = mc->allocs; a; a = a->next) {
        if (ptr >= a->gpu && ptr - a->gpu <= a->size &&
            bytes <= a->size - (size_t)(ptr - a->gpu)) {
            *offset = (size_t)(ptr - a->gpu);
            return a;
        }
    }
    return NULL;
}

static CUresult m4_mem_free(CUcontext ctx, CUdeviceptr dptr)
{
    struct m4_ctx *mc = (struct m4_ctx *)ctx->be_priv;
    m4_finish(mc);
    for (struct m4_alloc **pp = &mc->allocs; *pp; pp = &(*pp)->next) {
        struct m4_alloc *a = *pp;
        if (a->gpu == dptr) {
            *pp = a->next;
            mc->used -= a->size;
            /* dispatches are synchronous: nothing references the run any
               more.  Its GPU PTEs stay but the VA is never reused. */
            m4_run_free(&a->run);
            free(a);
            return KUDA_SUCCESS;
        }
    }
    return KUDA_ERROR_INVALID_VALUE;
}

static CUresult m4_mem_info(CUcontext ctx, size_t *free_bytes, size_t *total)
{
    struct m4_ctx *mc = (struct m4_ctx *)ctx->be_priv;
    *total = total_mem();
    *free_bytes = *total - mc->used;
    return KUDA_SUCCESS;
}

static CUresult m4_mem_dev_addr(CUcontext ctx, CUdeviceptr ptr, CUdeviceptr *out)
{
    (void)ctx;
    *out = ptr;   /* unified addressing: the GPU VA is the device address */
    return KUDA_SUCCESS;
}

static CUresult m4_memcpy_h2d(CUcontext ctx, CUdeviceptr dst, const void *src,
                              size_t bytes)
{
    size_t off;
    CUresult fr = m4_finish((struct m4_ctx *)ctx->be_priv);
    if (fr != KUDA_SUCCESS)
        return fr;
    struct m4_alloc *a = find_range(ctx, dst, bytes, &off);
    if (!a)
        return KUDA_ERROR_INVALID_VALUE;
    memcpy(a->cpu + off, src, bytes);
    return KUDA_SUCCESS;
}

static CUresult m4_memcpy_d2h(CUcontext ctx, void *dst, CUdeviceptr src,
                              size_t bytes)
{
    size_t off;
    CUresult fr = m4_finish((struct m4_ctx *)ctx->be_priv);
    if (fr != KUDA_SUCCESS)
        return fr;
    struct m4_alloc *a = find_range(ctx, src, bytes, &off);
    if (!a)
        return KUDA_ERROR_INVALID_VALUE;
    memcpy(dst, a->cpu + off, bytes);
    return KUDA_SUCCESS;
}

static CUresult m4_memcpy_d2d(CUcontext ctx, CUdeviceptr dst, CUdeviceptr src,
                              size_t bytes)
{
    size_t doff, soff;
    CUresult fr = m4_finish((struct m4_ctx *)ctx->be_priv);
    if (fr != KUDA_SUCCESS)
        return fr;
    struct m4_alloc *da = find_range(ctx, dst, bytes, &doff);
    struct m4_alloc *sa = find_range(ctx, src, bytes, &soff);
    if (!da || !sa)
        return KUDA_ERROR_INVALID_VALUE;
    memmove(da->cpu + doff, sa->cpu + soff, bytes);
    return KUDA_SUCCESS;
}

static CUresult m4_memset_d8(CUcontext ctx, CUdeviceptr dst, unsigned char v,
                             size_t bytes)
{
    size_t off;
    CUresult fr = m4_finish((struct m4_ctx *)ctx->be_priv);
    if (fr != KUDA_SUCCESS)
        return fr;
    struct m4_alloc *a = find_range(ctx, dst, bytes, &off);
    if (!a)
        return KUDA_ERROR_INVALID_VALUE;
    memset(a->cpu + off, v, bytes);
    return KUDA_SUCCESS;
}

static CUresult m4_memset_d32(CUcontext ctx, CUdeviceptr dst, unsigned int v,
                              size_t count)
{
    size_t off;
    if ((dst & 3u) || count > SIZE_MAX / 4u)
        return KUDA_ERROR_INVALID_VALUE;
    CUresult fr = m4_finish((struct m4_ctx *)ctx->be_priv);
    if (fr != KUDA_SUCCESS)
        return fr;
    struct m4_alloc *a = find_range(ctx, dst, count * 4u, &off);
    if (!a)
        return KUDA_ERROR_INVALID_VALUE;
    uint32_t *p = (uint32_t *)(a->cpu + off);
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

static CUresult m4_launch(CUcontext ctx, CUfunction f,
                          const struct kuda_launch_cfg *cfg)
{
    struct m4_ctx *mc = (struct m4_ctx *)ctx->be_priv;
    unsigned index = (unsigned)(f->kernel - f->mod->kernels);
    if (index >= (unsigned)f->mod->nkernels)
        return KUDA_ERROR_INVALID_HANDLE;
    struct m4_module_state *state = (struct m4_module_state *)f->mod->be_priv;
    if (!state)
        return KUDA_ERROR_INVALID_HANDLE;
    /* lazy registration: the 1MB code region cannot hold every module
       kernel at once, so code copies happen at first launch only */
    if (state->ids[index] < 0) {
        CUresult r = m4_shader_register(f->mod, index);
        if (r != KUDA_SUCCESS)
            return r;
    }
    if (f->be_id < 0)
        f->be_id = state->ids[index];
    const uint8_t *records = f->mod->image_copy + sizeof(struct m4_kuda_header);
    const struct m4_kuda_record *rec =
        (const struct m4_kuda_record *)(records + index * sizeof(*rec));
    if (cfg->smem != 0)   /* the Apple9 compute subset declines shared memory */
        return KUDA_ERROR_NOT_SUPPORTED;

    uint32_t local = rec->local_size[0] * rec->local_size[1] * rec->local_size[2];
    uint64_t gx = (uint64_t)cfg->grid[0] * cfg->block[0];
    uint64_t gy = (uint64_t)cfg->grid[1] * cfg->block[1];
    uint64_t gz = (uint64_t)cfg->grid[2] * cfg->block[2];
    if (gx > UINT32_MAX || gy > UINT32_MAX || gz > UINT32_MAX)
        return KUDA_ERROR_LAUNCH_OUT_OF_RESOURCES;
    uint32_t groups[3] = {
        (uint32_t)((gx + rec->local_size[0] - 1) / rec->local_size[0]),
        (uint32_t)((gy + rec->local_size[1] - 1) / rec->local_size[1]),
        (uint32_t)((gz + rec->local_size[2] - 1) / rec->local_size[2])
    };
    if (rec->rows_per_group) {
        /* the kernel covers a fixed number of rows per workgroup: size the
           launch to one pass over the rows, whatever grid the caller picked */
        uint64_t need = 0;
        for (unsigned p = 0; p < rec->nparams; p++) {
            if (!(rec->params[p].flags & M4_KUDA_PARAM_ROWS))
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
    /* grid-stride kernels keep the caller's full grid: correct without a
       device-measured collapse cap (the v3d 24-group cap is QPU-specific) */

    struct agx_kjob job;
    memset(&job, 0, sizeof(job));
    job.shader_id = state->ids[index];
    job.gx = groups[0];
    job.gy = groups[1];
    job.gz = groups[2];
    uint32_t null_mask = 0;
    for (unsigned i = 0; i < rec->pointer_count; i++) {
        unsigned ordinal = rec->pointer_ordinals[i];
        /* the shader binds pointer i at its declared AGX binding (dense
           order with binding 3 — the params page — skipped) */
        unsigned bind = m4_kuda_ssbo_binding(i);
        if (bind >= 8u)
            return KUDA_ERROR_INVALID_VALUE;
        uint64_t ptr;
        memcpy(&ptr, (const uint8_t *)cfg->params + rec->params[ordinal].offset, 8);
        if (!ptr) {
            if (!rec->null_mask_present)
                return KUDA_ERROR_INVALID_VALUE;
            null_mask |= 1u << i;
            job.res_va[bind] = mc->null_gpu;
            continue;
        }
        size_t off;
        if (!find_range(ctx, (CUdeviceptr)ptr, 1, &off))
            return KUDA_ERROR_INVALID_VALUE;
        /* the whole allocation is GPU-mapped, so an interior pointer only
           needs dword alignment for the SSBO word loads */
        if (ptr & 3u)
            return KUDA_ERROR_INVALID_VALUE;
        job.res_va[bind] = ptr;
    }
    uint32_t page[64];
    if (rec->uniform_dwords) {
        if (rec->uniform_dwords > 64u)
            return KUDA_ERROR_LAUNCH_OUT_OF_RESOURCES;
        memset(page, 0, rec->uniform_dwords * 4u);
        for (unsigned i = 0; i < rec->scalar_count; i++) {
            unsigned ordinal = rec->scalars[i].ordinal;
            page[rec->scalars[i].uniform_dword] =
                read32(cfg->params, rec->params[ordinal].offset);
        }
        if (rec->null_mask_present)
            page[rec->null_mask_dword] = null_mask;
        /* gridDim/blockDim ride the params UBO: u_gdim is the dispatch
           group count, u_bdim the compiled workgroup shape, keeping
           gridDim*blockDim == total threads for grid-stride loops */
        for (unsigned a = 0; a < 3; a++) {
            if (rec->gdim_dwords[a] != M4_KUDA_NO_DWORD)
                page[rec->gdim_dwords[a]] = groups[a];
            if (rec->bdim_dwords[a] != M4_KUDA_NO_DWORD)
                page[rec->bdim_dwords[a]] = rec->local_size[a];
        }
        job.params = page;
        job.params_size = rec->uniform_dwords * 4u;
    }
#ifdef KUDA_M4_G2D
    /* append the job to the deferred batch; m4_flush submits it as one
       KLLM_SUBMIT at the next sync, device-memory access, or full batch */
    if (mc->pending >= M4_KLLM_BATCH_MAX) {
        CUresult fr = m4_flush(mc);
        if (fr != KUDA_SUCCESS)
            return fr;
    }
    uint32_t idx = mc->pending;
    uint32_t params_off = M4_KLLM_PARAMS_OFF + idx * M4_KLLM_PARAMS_MAX;
    g2d_kllm_job_t wj;
    memset(&wj, 0, sizeof(wj));
    wj.shader_id = (uint32_t)job.shader_id;
    wj.gx = job.gx;
    wj.gy = job.gy;
    wj.gz = job.gz;
    wj.params_off = job.params_size ? params_off : 0;
    wj.params_size = job.params_size;
    memcpy(wj.res_va, job.res_va, sizeof(wj.res_va));
    memcpy(mc->cmd_cpu + M4_KLLM_JOBS_OFF + idx * sizeof(wj),
           &wj, sizeof(wj));
    if (job.params_size)
        memcpy(mc->cmd_cpu + params_off, job.params, job.params_size);
    mc->pending = idx + 1;
#else
    int rc = agx_dispatch_kllm(&job, 1);
    if (rc != AGX_OK) {
        slog("kuda-m4: launch %s rc=%d groups=%u,%u,%u local=%u ptrs=%u unif=%u\n",
             rec->name, rc, groups[0], groups[1], groups[2], local,
             rec->pointer_count, rec->uniform_dwords);
        return KUDA_ERROR_LAUNCH_FAILED;
    }
#endif
    return KUDA_SUCCESS;
}

static CUresult m4_stream_nop(CUstream s) { (void)s; return KUDA_SUCCESS; }
static CUresult m4_stream_sync(CUcontext c, CUstream s)
{ (void)s; return m4_finish((struct m4_ctx *)c->be_priv); }
static CUresult m4_stream_wait(CUcontext c, CUstream s, CUevent e, unsigned f)
{ (void)s; (void)e; (void)f; return m4_finish((struct m4_ctx *)c->be_priv); }
static CUresult m4_event_create(CUevent e)
{ e->be_priv = NULL; return KUDA_SUCCESS; }
static CUresult m4_event_destroy(CUevent e)
{ free(e->be_priv); e->be_priv = NULL; return KUDA_SUCCESS; }
static CUresult m4_event_record(CUevent e, CUstream s)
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
static CUresult m4_event_nop(CUevent e) { (void)e; return KUDA_SUCCESS; }
static CUresult m4_event_sync(CUevent e)
{ return m4_finish((struct m4_ctx *)e->ctx->be_priv); }
static CUresult m4_event_elapsed(CUevent start, CUevent end, float *ms)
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
 * m4_launch dispatch an ordinary kuLaunchKernel uses; each launch runs to
 * completion on the GPU.  Nothing to pre-build at instantiate; empty nodes
 * carry no function. */
static CUresult m4_graph_instantiate(CUcontext ctx, struct CUgraphExec_st *exec,
                                     const struct kuda_launch_cfg *launches, size_t n)
{
    (void)ctx; (void)exec; (void)launches; (void)n;
    return KUDA_SUCCESS;
}

static CUresult m4_graph_exec(CUcontext ctx, struct CUgraphExec_st *exec,
                              const struct kuda_launch_cfg *launches, size_t n)
{
    (void)exec;
    for (size_t i = 0; i < n; i++) {
        if (!launches[i].func)
            continue; /* empty join node */
        CUresult r = m4_launch(ctx, launches[i].func, &launches[i]);
        if (r)
            return r;
    }
    return m4_finish((struct m4_ctx *)ctx->be_priv);
}

static void m4_graph_exec_destroy(CUcontext ctx, struct CUgraphExec_st *exec)
{
    (void)ctx; (void)exec;
}

static const struct kuda_backend m4_backend = {
    .name = "apple-m4-agx",
    /* kfatbin entry selector tag (the m4k payload's internal arch stays
       M4_KUDA_ARCH, like the VK backend's 1000 vs its image content) */
    .image_arch = (int)KFATBIN_ARCH_M4,
    .probe = m4_probe,
    .device_name = m4_device_name,
    .device_attr = m4_device_attr,
    .device_total_mem = m4_device_total_mem,
    .ctx_create = m4_ctx_create,
    .ctx_destroy = m4_ctx_destroy,
    .ctx_sync = m4_ctx_sync,
    .module_load_image = m4_module_load_image,
    .module_load = m4_module_load,
    .module_unload = m4_module_unload,
    .mem_alloc = m4_mem_alloc,
    .mem_free = m4_mem_free,
    .mem_info = m4_mem_info,
    .mem_dev_addr = m4_mem_dev_addr,
    .memcpy_h2d = m4_memcpy_h2d,
    .memcpy_d2h = m4_memcpy_d2h,
    .memcpy_d2d = m4_memcpy_d2d,
    .memset_d8 = m4_memset_d8,
    .memset_d32 = m4_memset_d32,
    .launch = m4_launch,
    .stream_create = m4_stream_nop,
    .stream_destroy = m4_stream_nop,
    .stream_sync = m4_stream_sync,
    .stream_query = m4_stream_sync,
    .stream_wait_event = m4_stream_wait,
    .event_create = m4_event_create,
    .event_destroy = m4_event_destroy,
    .event_record = m4_event_record,
    .event_sync = m4_event_sync,
    .event_query = m4_event_nop,
    .event_elapsed = m4_event_elapsed,
    .graph_instantiate = m4_graph_instantiate,
    .graph_exec = m4_graph_exec,
    .graph_exec_destroy = m4_graph_exec_destroy,
};

const struct kuda_backend *kuda_backend_bsp(void)
{
    return &m4_backend;
}