/*
 * nvcc sm_87 cubin modules on GA10B: load, upload and launch.
 *
 * The cubin parser and the QMD v3.0 builder are the host-tested ones from
 * projects/kuda (libs/kuda/src/cubin.c, qmd.c), compiled into this driver.
 *
 * nvcc-generated SASS reads launch state from the head of constant bank 0,
 * which the KUDA driver fills at launch (seen in the vadd disassembly):
 *   c[0x0][0x00] blockDim.x/y/z      c[0x0][0x0c] gridDim.x/y/z
 *   c[0x0][0x28] initial R1 (per-thread stack pointer, top of local memory)
 *   c[0x0][0x118] 64-bit base added to every .E global address (0)
 * followed by the kernel parameters at param_base (0x160).
 */
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <unistd.h>
#include <ewoksys/klog.h>
#include <ewoksys/sys.h>

#include "ga10b.h"
#include "ga10b_devd.h"
#include "cubin.h"
#include "qmd.h"
#include "../nvcompiler/nv_meta.h"   /* compiled-kernel cb0 layout contract */

#define CB0_BLOCK_DIM      0x00u
#define CB0_GRID_DIM       0x0cu
#define CB0_STACK_PTR      0x28u
#define GA10B_WARPS_PER_SM 48u
#define GA10B_GPRS_PER_SM  65536u

static const uint16_t smem_kb[] = { 0, 8, 16, 32, 64, 100, 132, 164 };

static void bind_null_ssbos(uint32_t* cb0, uint64_t null_gpu_va);
char ga10b_last_kernel[64];

static int kernel_qmd(ga10b_chan_t* ch, ga10b_module_t* m, int kernel,
                      const uint32_t grid[3], const uint32_t block[3],
                      uint32_t dyn_smem, uint64_t cb0_gpu_va,
                      uint32_t payload, struct kuda_qmd* q);
static int kernel_submit(ga10b_chan_t* ch, ga10b_module_t* m, int kernel,
                         const uint32_t grid[3], const uint32_t block[3],
                         uint32_t dyn_smem);

typedef struct {
    uint64_t code_va;
    void*    code_cpu_va;
    void*    bank_va[KUBIN_NUM_CBANKS];
    uint64_t bank_gpu_va[KUBIN_NUM_CBANKS];
    uint32_t bank_size[KUBIN_NUM_CBANKS];
} mod_kernel_t;

struct ga10b_module {
    struct cubin_image img;
    void* image;                       /* private copy the parser points into */
    ga10b_gmmu_t* mm;                  /* VM the code/banks were uploaded into */
    mod_kernel_t k[KUBIN_MAX_KERNELS];
    /* Module-scope device globals: .nv.global.init contents + .nv.global
     * zeroed in one buffer; bank-4 relocs patch its GPU VA into the banks. */
    void* global_cpu_va;
    uint64_t global_gpu_va;
    uint32_t global_size;
};

int ga10b_buf_alloc(ga10b_gmmu_t* mm, uint32_t size, void** va,
                    uint64_t* gpu_va, int cacheable) {
    uint64_t phy;
    size = (size + 4095u) & ~4095u;
    if (ga10b_dma_alloc(size, 4096, va, &phy) != 0)
        return -1;
    *gpu_va = ga10b_gmmu_map_attr(mm, phy, size, cacheable);
    return *gpu_va != 0 ? 0 : -1;
}

void* ga10b_file_read(const char* path, uint32_t* size) {
    int fd = open(path, O_RDONLY);
    if (fd < 0)
        return NULL;
    off_t sz = lseek(fd, 0, SEEK_END);
    lseek(fd, 0, SEEK_SET);
    void* p = sz > 0 ? malloc((size_t)sz) : NULL;
    if (p != NULL && read(fd, p, (size_t)sz) != sz) {
        free(p);
        p = NULL;
    }
    close(fd);
    *size = (uint32_t)sz;
    return p;
}

ga10b_module_t* ga10b_module_load(ga10b_gmmu_t* mm, const void* image,
                                  uint32_t size) {
    ga10b_module_t* m = calloc(1, sizeof(*m));
    if (m == NULL)
        return NULL;
    m->image = malloc(size);
    if (m->image == NULL)
        goto fail;
    memcpy(m->image, image, size);
    m->mm = mm;
    int parse_rc = cubin_parse(&m->img, m->image, size);
    /* Accept device-global cubins only when every relocation is the bank-4
     * R_CUDA_64 pattern resolved below; anything else stays refused. */
    if (parse_rc != KUBIN_OK ||
        (cubin_needs_relocation(&m->img) && !cubin_reloc_supported(&m->img))) {
        klog("ga10b: cubin rejected (%u bytes) parse=%d kernels=%d reloc=%d\n",
             size, parse_rc, m->img.nkernels, cubin_needs_relocation(&m->img));
        goto fail;
    }
    /* Module-scope device storage, uploaded before the constant banks so
     * the bank-4 address table can be patched with its GPU VA.  Uncached
     * like the banks: the SM reads it with plain global loads. */
    m->global_size = cubin_global_size(&m->img);
    if (m->global_size != 0) {
        if (ga10b_buf_alloc(mm, m->global_size, &m->global_cpu_va,
                            &m->global_gpu_va, 0) != 0)
            goto fail;
        memset(m->global_cpu_va, 0, m->global_size);
        if (m->img.global_init_size != 0)
            memcpy(m->global_cpu_va, m->img.global_init,
                   m->img.global_init_size);
        klog("ga10b: globals %u bytes va=%llx init=%u bss=%u relocs=%u\n",
             m->global_size, (unsigned long long)m->global_gpu_va,
             m->img.global_init_size, m->img.global_bss_size,
             m->img.nreloc_entries);
    }
    for (int i = 0; i < m->img.nkernels; i++) {
        const struct cubin_kernel* k = &m->img.kernels[i];
        mod_kernel_t* mk = &m->k[i];
        void* code;
        if (ga10b_buf_alloc(mm, k->text_size, &code, &mk->code_va, 1) != 0)
            goto fail;
        mk->code_cpu_va = code;
        memcpy(code, k->text, k->text_size);
        /* The GMMU maps code non-coherent (NCOH): the GPU instruction fetch
         * reads DRAM, not the CPU cache.  Clean the dirty code lines to DRAM
         * so the SM fetches the real SASS, not stale zeros (CTA stall pc=0).
         * gpud runs at EL0, so use the kernel cache-maintenance syscall. */
        sys_cache_op(code, k->text_size, SYS_CACHE_OP_CLEAN);
        klog("ga10b: MAP %s code_va=%llx text=%u\n",
             k->name, (unsigned long long)mk->code_va, k->text_size);
        if (!strcmp(k->name, "gemv"))
            ga10b_gmmu_dump(mm, mk->code_va);
        /* constant banks: kernel-owned first, else the module-wide one */
        for (uint32_t b = 0; b < KUBIN_NUM_CBANKS; b++) {
            const struct cubin_cbank* src =
                k->cbank[b].size != 0 ? &k->cbank[b] : &m->img.cbank[b];
            uint32_t sz = src->size;
            if (b == 0 && sz < (uint32_t)k->param_base + k->param_total)
                sz = (uint32_t)k->param_base + k->param_total;
            mk->bank_size[b] = sz;
            if (sz == 0)
                continue;
            /* uncached: bank 0 is rewritten for every launch */
            if (ga10b_buf_alloc(mm, sz, &mk->bank_va[b], &mk->bank_gpu_va[b],
                                0) != 0)
                goto fail;
            if (src->size != 0 && src->data != NULL)
                memcpy(mk->bank_va[b], src->data, src->size);
            /* Relocations resolve against the module-wide banks only; a
             * kernel-owned bank of the same index replaces it wholesale
             * (and would carry its own, refused, relocation sections). */
            if (src == &m->img.cbank[b]) {
                for (uint32_t r = 0; r < m->img.nreloc_entries; r++) {
                    const struct cubin_reloc* rel = &m->img.relocs[r];
                    if (rel->bank != (int)b || !rel->supported)
                        continue;
                    uint64_t val = m->global_gpu_va + rel->global_offset +
                                   rel->addend;
                    memcpy((uint8_t*)mk->bank_va[b] + rel->offset, &val, 8);
                }
            }
        }
        /* FNV-1a of the SASS: compare against the host build of the same
         * shader to tell an on-device miscompile from a GPU-side fault */
        uint32_t fnv = 2166136261u;
        for (uint32_t j = 0; j < k->text_size; j++)
            fnv = (fnv ^ k->text[j]) * 16777619u;
        klog("ga10b: kernel %s text=%u fnv=%08x regs=%u frame=%u cb0=%u params=%u\n",
             k->name, k->text_size, fnv, k->reg_count,
             k->frame_size > k->min_stack ? k->frame_size : k->min_stack,
             mk->bank_size[0], k->nparams);
    }
    __asm__ volatile("dsb sy" ::: "memory");
    return m;
fail:
    if (m->global_cpu_va != NULL) {
        if (m->global_gpu_va != 0)
            ga10b_gmmu_unmap_free(mm, m->global_gpu_va,
                                  (m->global_size + 4095u) & ~4095u);
        ga10b_dma_free(m->global_cpu_va);
    }
    free(m->image);
    free(m);
    return NULL;
}

int ga10b_module_kernel(const ga10b_module_t* m, const char* name) {
    for (int i = 0; i < m->img.nkernels; i++)
        if (strcmp(m->img.kernels[i].name, name) == 0)
            return i;
    return -1;
}

/* args[i] points at kernel parameter i (kuLaunchKernel convention).  The
 * launch is synchronous, so the kernel's bank 0 is rewritten in place. */
int ga10b_kernel_launch(ga10b_chan_t* ch, ga10b_module_t* m, int kernel,
                        const uint32_t grid[3], const uint32_t block[3],
                        void* const* args) {
    return ga10b_kernel_launch_dyn(ch, m, kernel, grid, block, args, 0);
}

/* dynamic shared memory: the QMD sizes the carveout for static + dyn bytes
 * (extern __shared__ in the kernel); bypasses the 48KB static-smem cap */
int ga10b_kernel_launch_dyn(ga10b_chan_t* ch, ga10b_module_t* m, int kernel,
                            const uint32_t grid[3], const uint32_t block[3],
                            void* const* args, uint32_t dyn_smem) {
    if (kernel < 0 || kernel >= m->img.nkernels)
        return -1;
    const struct cubin_kernel* k = &m->img.kernels[kernel];
    mod_kernel_t* mk = &m->k[kernel];
    uint32_t local = k->frame_size > k->min_stack ? k->frame_size
                                                  : k->min_stack;
    uint32_t* cb0 = (uint32_t*)mk->bank_va[0];
    /* Pack params BEFORE the launch-state head.  cubin_pack_params() zeroes
     * [param_base, param_base+param_total); the kudacc backend emits params at
     * absolute cb0 offsets with param_base=0, so that memset would otherwise
     * wipe CB0_GRID_DIM (and block/stack), making gridDim read 0 on device
     * (grid-stride loops then spin forever).  Params never overlap the head
     * (uniforms start at 0x40, SSBOs at 0x200), so writing the head last is
     * safe for both the kudacc (param_base=0) and nvcc (param_base=0x160)
     * layouts. */
    if (cubin_pack_params(k, args, (uint8_t*)cb0 + k->param_base,
                          k->param_total) != KUBIN_OK)
        return -1;
    for (uint32_t i = 0; i < 3; i++) {
        cb0[CB0_BLOCK_DIM / 4u + i] = block[i];
        cb0[CB0_GRID_DIM / 4u + i] = grid[i];
    }
    cb0[CB0_STACK_PTR / 4u] = (local + 0xfu) & ~0xfu;
    if (k->param_base == 0)   /* kudacc SSBO-base layout only */
        bind_null_ssbos(cb0, ch->null_gpu_va);
    return kernel_submit(ch, m, kernel, grid, block, dyn_smem);
}

/* QMD of one launch; constant bank 0 is read at cb0_gpu_va.  payload is the
 * release0 value (ch->sem_val + 1 for a live launch, 0 for a graph template
 * that is patched at exec). */
static int kernel_qmd(ga10b_chan_t* ch, ga10b_module_t* m, int kernel,
                      const uint32_t grid[3], const uint32_t block[3],
                      uint32_t dyn_smem, uint64_t cb0_gpu_va,
                      uint32_t payload, struct kuda_qmd* q) {
    const struct cubin_kernel* k = &m->img.kernels[kernel];
    mod_kernel_t* mk = &m->k[kernel];
    struct kuda_qmd_launch l;
    memset(&l, 0, sizeof(l));
    l.dyn_smem = dyn_smem;
    l.program = mk->code_va;
    for (uint32_t b = 0; b < KUBIN_NUM_CBANKS; b++) {
        l.cbuf[b] = mk->bank_gpu_va[b];
        l.cbuf_size[b] = mk->bank_size[b];
    }
    l.cbuf[0] = cb0_gpu_va;
    l.semaphore = ch->sem_gpu_va;
    l.payload = payload;
    for (uint32_t i = 0; i < 3; i++) {
        l.grid[i] = grid[i];
        l.block[i] = block[i];
    }
    /* Registers cap residency long before the warp slots do: 88-112 per thread
     * is 18-23 warps of the 48 an SM can host.  Sizing the shared carveout for
     * the warp limit reserves memory no block can ever occupy and takes it out
     * of L1, so the target follows the register limit. */
    uint32_t warps = GA10B_WARPS_PER_SM;
    uint32_t by_regs = k->reg_count
                     ? GA10B_GPRS_PER_SM / (k->reg_count * 32u) : warps;
    if (by_regs < warps)
        warps = by_regs;
    if (warps == 0)
        warps = 1;
    if (kuda_qmd_from_kernel(q, k, &l, warps, smem_kb,
                             (int)(sizeof(smem_kb) / sizeof(smem_kb[0]))) != 0) {
        klog("ga10b: QMD build failed for %s\n", k->name);
        return -1;
    }
    snprintf(ga10b_last_kernel, sizeof ga10b_last_kernel, "%s", k->name);
    /* SYS_KPRINT writes the uart with interrupts off and the kernel lock held
     * (kernel/lib/src/kprintf.c), so console bytes stall the whole machine at
     * baud rate: the 65-line dump below is ~3250 chars ~282 ms per launch at
     * 115200, and it rotates the log cache past the run's own result lines. */
    if (!ga10b.quiet &&
        (!strcmp(k->name, "gemv") || !strcmp(k->name, "rmsnorm"))) {
        klog("ga10b: KQMD %s reg=%u pb=0x%x pt=%u sh=%u fr=%u ms=%u\n", k->name,
             k->reg_count, k->param_base, k->param_total, k->shared_size,
             k->frame_size, k->min_stack);
        for (int wi = 0; wi < 64; wi++)
            klog("ga10b: KQMD %s w[%d]=%08x\n", k->name, wi, q->w[wi]);
    }
    /* ~56 chars ~4.9 ms of the same stall on every launch.  Keep the first few
     * (they identify the driver build and the grid) plus a sparse sample. */
    static unsigned long qmd_log_n;
    unsigned long qn = ++qmd_log_n;
    if (qn <= 8)
        klog("ga10b: QMD %s shared=%u block=%ux%ux%u grid=%u pay=%u n=%lu\n",
             k->name, k->shared_size, block[0], block[1], block[2], grid[0],
             l.payload, qn);
    return 0;
}

/* Build the QMD from the (already-filled) constant banks and submit.  Shared
 * by the nvcc-param launch and the compiled-compute launch below. */
static int kernel_submit(ga10b_chan_t* ch, ga10b_module_t* m, int kernel,
                         const uint32_t grid[3], const uint32_t block[3],
                         uint32_t dyn_smem) {
    struct kuda_qmd q;
    if (kernel_qmd(ch, m, kernel, grid, block, dyn_smem,
                   m->k[kernel].bank_gpu_va[0], ch->sem_val + 1u, &q) != 0)
        return -1;
    __asm__ volatile("dsb sy" ::: "memory");
    return ga10b_compute_launch(ch, q.w);
}

/* Queue a launch without waiting for it (ga10b_compute_drain collects).  The
 * kernel's own bank 0 is still being read by earlier queued launches of the
 * same kernel, so this one gets a private copy in the queue ring.
 * 0 queued, 1 not queueable right now (drain, retry, else launch it
 * synchronously), -1 error. */
int ga10b_kernel_queue_dyn(ga10b_chan_t* ch, ga10b_module_t* m, int kernel,
                           const uint32_t grid[3], const uint32_t block[3],
                           void* const* args, uint32_t dyn_smem) {
    if (kernel < 0 || kernel >= m->img.nkernels)
        return -1;
    const struct cubin_kernel* k = &m->img.kernels[kernel];
    mod_kernel_t* mk = &m->k[kernel];
    uint32_t size = mk->bank_size[0];
    if (size < CB0_STACK_PTR + 4u)
        return -1;
    void* slot;
    uint64_t slot_gpu_va;
    int rc = ga10b_compute_queue_slot(ch, size, &slot, &slot_gpu_va);
    if (rc != 0)
        return rc;
    /* assembled in cached memory, one pass over the uncached slot */
    uint32_t cb0[GA10B_QUEUE_CB0 / 4u];
    const struct cubin_cbank* src =
        k->cbank[0].size != 0 ? &k->cbank[0] : &m->img.cbank[0];
    memset(cb0, 0, size);
    if (src->size != 0 && src->data != NULL)
        memcpy(cb0, src->data, src->size);
    uint32_t local = k->frame_size > k->min_stack ? k->frame_size
                                                  : k->min_stack;
    /* Pack params before the launch-state head -- see ga10b_kernel_launch_dyn:
     * cubin_pack_params()'s memset would wipe CB0_GRID_DIM for the kudacc
     * layout (param_base=0). */
    if (cubin_pack_params(k, args, (uint8_t*)cb0 + k->param_base,
                          k->param_total) != KUBIN_OK)
        return -1;
    for (uint32_t i = 0; i < 3; i++) {
        cb0[CB0_BLOCK_DIM / 4u + i] = block[i];
        cb0[CB0_GRID_DIM / 4u + i] = grid[i];
    }
    cb0[CB0_STACK_PTR / 4u] = (local + 0xfu) & ~0xfu;
    if (k->param_base == 0)   /* kudacc SSBO-base layout only */
        bind_null_ssbos(cb0, ch->null_gpu_va);
    memcpy(slot, cb0, size);
    struct kuda_qmd q;
    if (kernel_qmd(ch, m, kernel, grid, block, dyn_smem, slot_gpu_va,
                   ch->sem_val + 1u, &q) != 0)
        return -1;
    return ga10b_compute_queue(ch, q.w);
}

/* ---- graph batch: pre-filled templates + one-doorbell submission ---- */

/* Instantiate-time pre-fill: kmeta fixes the parameter window layout, block
 * shape, shared memory and bank bindings, so the whole QMD and the constant
 * bank 0 image can be built once per node.  Only the cb0 slot address and
 * the release0 payload stay open (patched per exec); the parameter window
 * itself is overlaid at exec, so SetParams snapshots take effect without
 * re-instantiation. */
int ga10b_graph_tpl_build(ga10b_chan_t* ch, ga10b_module_t* m, int kernel,
                          const uint32_t grid[3], const uint32_t block[3],
                          uint32_t dyn_smem, ga10b_graph_tpl_t* t) {
    if (m == NULL || kernel < 0 || kernel >= m->img.nkernels)
        return -1;
    const struct cubin_kernel* k = &m->img.kernels[kernel];
    mod_kernel_t* mk = &m->k[kernel];
    uint32_t size = mk->bank_size[0];
    if (size < CB0_STACK_PTR + 4u || size > GA10B_QUEUE_CB0)
        return -1;
    memset(t, 0, sizeof(*t));
    t->cb0_size = size;
    t->param_base = k->param_base;
    const struct cubin_cbank* src =
        k->cbank[0].size != 0 ? &k->cbank[0] : &m->img.cbank[0];
    if (src->size != 0 && src->data != NULL)
        memcpy(t->cb0, src->data, src->size);
    uint32_t local = k->frame_size > k->min_stack ? k->frame_size
                                                  : k->min_stack;
    for (uint32_t i = 0; i < 3; i++) {
        t->cb0[CB0_BLOCK_DIM / 4u + i] = block[i];
        t->cb0[CB0_GRID_DIM / 4u + i] = grid[i];
    }
    t->cb0[CB0_STACK_PTR / 4u] = (local + 0xfu) & ~0xfu;
    struct kuda_qmd q;
    if (kernel_qmd(ch, m, kernel, grid, block, dyn_smem, 0, 0, &q) != 0)
        return -1;
    memcpy(t->qmd, q.w, sizeof(t->qmd));
    return 0;
}

/* Exec-time patch + queue of one pre-filled node.  The parameter window is
 * the core's packed kmeta snapshot (offset + value), copied over the
 * template's param region; params never overlap the launch-state head. */
int ga10b_graph_exec_node(ga10b_chan_t* ch, ga10b_module_t* m, int kernel,
                          const ga10b_graph_tpl_t* t, const void* params,
                          uint32_t params_size) {
    if (m == NULL || kernel < 0 || kernel >= m->img.nkernels)
        return -1;
    const struct cubin_kernel* k = &m->img.kernels[kernel];
    if (params_size != k->param_total ||
        (k->param_total != 0 && params == NULL))
        return -1;
    void* slot;
    uint64_t slot_gpu_va;
    int rc = ga10b_compute_queue_slot(ch, t->cb0_size, &slot, &slot_gpu_va);
    if (rc != 0)
        return rc;
    memcpy(slot, t->cb0, t->cb0_size);
    /* Fixed-layout snapshots include a zero-filled launch head and unbound NULL bases. */
    uint32_t skip = t->param_base == 0 ? NV_UNIFORM_BASE_OFF : 0;
    if (k->param_total > skip)
        memcpy((uint8_t*)slot + t->param_base + skip,
               (const uint8_t*)params + skip, k->param_total - skip);
    if (t->param_base == 0 && t->cb0_size >= NV_TEXDESC_OFF)
        bind_null_ssbos(slot, ch->null_gpu_va);
    struct kuda_qmd q;
    memcpy(q.w, t->qmd, sizeof(q.w));
    /* same 16-align rounding kuda_qmd_from_kernel applied to the template */
    uint32_t cbsz = (t->cb0_size + 15u) & ~15u;
    if (kuda_qmd_set_cbuf(&q, 0, slot_gpu_va, cbsz) != 0)
        return -1;
    kuda_qmd_set_release0(&q, ch->sem_gpu_va, ch->sem_val + 1u);
    return ga10b_compute_queue(ch, q.w);
}

/* Bind NULL SSBO bases (VA 0) to the channel's readable scratch: the backend
 * lowers null-guarded loads unconditionally, so the load needs mapped memory
 * even when u_null_mask discards its result.  A valid GPU VA is never 0, so a
 * zero base unambiguously means a NULL (or unused) pointer argument. */
static void bind_null_ssbos(uint32_t* cb0, uint64_t null_gpu_va)
{
    for (uint32_t i = 0; i < NV_MAX_SSBO; i++) {
        uint64_t* slot = (uint64_t*)((uint8_t*)cb0 + NV_SSBO_BASE_OFF + i * 8u);
        if (*slot == 0)
            *slot = null_gpu_va;
    }
}

/* Launch a compiler-generated compute kernel (nvcompiler cubin).  Unlike the
 * nvcc param-window path, the kernel reads its uniform blob and SSBO base VAs
 * straight from constant bank 0 at the nv_meta.h layout offsets; fill those
 * here, then submit.  unif[] is the per-draw uniform blob (dword offsets from
 * pglc uniform reflection); ssbo_va[i] is the GPU VA bound to SSBO block i. */
int ga10b_kernel_launch_compute(ga10b_chan_t* ch, ga10b_module_t* m, int kernel,
                                const uint32_t grid[3], const uint32_t block[3],
                                const uint32_t* unif, uint32_t unif_dwords,
                                const uint64_t* ssbo_va, uint32_t nssbo,
                                const uint32_t* texdesc,
                                uint32_t texdesc_dwords) {
    if (kernel < 0 || kernel >= m->img.nkernels)
        return -1;
    const struct cubin_kernel* k = &m->img.kernels[kernel];
    mod_kernel_t* mk = &m->k[kernel];
    if (mk->bank_size[0] < NV_CB0_SIZE || nssbo > NV_MAX_SSBO ||
        (uint64_t)unif_dwords * 4ull > NV_SSBO_BASE_OFF - NV_UNIFORM_BASE_OFF ||
        (uint64_t)texdesc_dwords * 4ull > NV_MAX_TEX * NV_TEXDESC_STRIDE)
        return -1;
    uint32_t local = k->frame_size > k->min_stack ? k->frame_size
                                                  : k->min_stack;
    uint32_t* cb0 = (uint32_t*)mk->bank_va[0];
    for (uint32_t i = 0; i < 3; i++) {
        cb0[CB0_BLOCK_DIM / 4u + i] = block[i];
        cb0[CB0_GRID_DIM / 4u + i] = grid[i];
    }
    cb0[CB0_STACK_PTR / 4u] = (local + 0xfu) & ~0xfu;
    if (unif != NULL && unif_dwords != 0)
        memcpy((uint8_t*)cb0 + NV_UNIFORM_BASE_OFF, unif, unif_dwords * 4u);
    for (uint32_t i = 0; i < nssbo; i++)
        memcpy((uint8_t*)cb0 + NV_SSBO_BASE_OFF + i * 8u, &ssbo_va[i], 8u);
    memset((uint8_t*)cb0 + NV_TEXDESC_OFF, 0, NV_MAX_TEX * NV_TEXDESC_STRIDE);
    if (texdesc != NULL && texdesc_dwords != 0)
        memcpy((uint8_t*)cb0 + NV_TEXDESC_OFF, texdesc, texdesc_dwords * 4u);
    return kernel_submit(ch, m, kernel, grid, block, 0);
}

/* ---- daemon-side session teardown helpers (gpud only) ---- */

int ga10b_devd_kernel_info(ga10b_module_t* m, int kid,
                           ga10b_rpc_kinfo_rep_t* out) {
    if (m == NULL || kid < 0 || kid >= m->img.nkernels ||
        out == NULL || m->img.kernels[kid].nparams > GA10B_RPC_MAX_PARAMS)
        return -1;
    const struct cubin_kernel* k = &m->img.kernels[kid];
    memset(out, 0, sizeof(*out));
    out->nparams = k->nparams;
    out->param_total = k->param_total;
    for (uint32_t i = 0; i < k->nparams; i++) {
        out->off[i] = k->params[i].offset;
        out->sz[i] = k->params[i].size;
    }
    return 0;
}

const char* ga10b_devd_kernel_name(const ga10b_module_t* m, int kid) {
    if (m == NULL || kid < 0 || kid >= m->img.nkernels)
        return NULL;
    return m->img.kernels[kid].name;
}

void ga10b_dev_module_free(ga10b_module_t* m) {
    if (m == NULL)
        return;
    if (m->global_cpu_va != NULL) {
        if (m->global_gpu_va != 0)
            ga10b_gmmu_unmap_free(m->mm, m->global_gpu_va,
                                  (m->global_size + 4095u) & ~4095u);
        ga10b_dma_free(m->global_cpu_va);
    }
    for (int i = 0; i < m->img.nkernels; i++) {
        mod_kernel_t* mk = &m->k[i];
        if (mk->code_va != 0) {
            uint32_t sz = m->img.kernels[i].text_size;
            ga10b_gmmu_unmap_free(m->mm, mk->code_va, (sz + 4095u) & ~4095u);
            ga10b_dma_free(mk->code_cpu_va);
        }
        for (uint32_t b = 0; b < KUBIN_NUM_CBANKS; b++) {
            if (mk->bank_va[b] == NULL)
                continue;
            if (mk->bank_gpu_va[b] != 0)
                ga10b_gmmu_unmap_free(m->mm, mk->bank_gpu_va[b],
                                      (mk->bank_size[b] + 4095u) & ~4095u);
            ga10b_dma_free(mk->bank_va[b]);
        }
    }
    free(m->image);
    free(m);
}

/* ---- self-test: the projects/kuda vadd kernel ---- */

#define VADD_BLOCK 256u
#define VADD_GRID  4u
#define VADD_N     (VADD_BLOCK * VADD_GRID)

int ga10b_compute_vadd(ga10b_chan_t* ch, const char* cubin_path) {
    uint32_t fsize = 0;
    void* file = ga10b_file_read(cubin_path, &fsize);
    if (file == NULL) {
        klog("ga10b: cannot read cubin %s\n", cubin_path);
        return -1;
    }
    ga10b_module_t* m = ga10b_module_load(ch->mm, file, fsize);
    free(file);
    int kid = m != NULL ? ga10b_module_kernel(m, "vadd") : -1;
    if (kid < 0) {
        klog("ga10b: cubin has no usable vadd kernel\n");
        return -1;
    }

    void *va, *vb, *vc;
    uint64_t ga, gb, gc;
    if (ga10b_buf_alloc(ch->mm, VADD_N * 4u, &va, &ga, 0) != 0 ||
        ga10b_buf_alloc(ch->mm, VADD_N * 4u, &vb, &gb, 0) != 0 ||
        ga10b_buf_alloc(ch->mm, VADD_N * 4u, &vc, &gc, 0) != 0)
        return -1;
    float* fa = (float*)va;
    float* fb = (float*)vb;
    float* fc = (float*)vc;
    for (uint32_t i = 0; i < VADD_N; i++) {
        fa[i] = (float)i;
        fb[i] = (float)(2u * i) + 0.5f;
        fc[i] = -1.0f;
    }

    const uint32_t grid[3] = { VADD_GRID, 1, 1 };
    const uint32_t block[3] = { VADD_BLOCK, 1, 1 };
    void* args[3] = { &ga, &gb, &gc };
    int r = ga10b_kernel_launch(ch, m, kid, grid, block, args);
    if (!ga10b.hw)
        return r;

    uint32_t bad = 0, first = 0;
    for (uint32_t i = 0; i < VADD_N; i++) {
        if (fc[i] != fa[i] + fb[i]) {
            if (bad == 0)
                first = i;
            bad++;
        }
    }
    klog("ga10b: vadd c[0]=%d c[1]=%d c[255]=%d c[256]=%d c[1023]=%d (x10)\n",
         (int)(fc[0] * 10.0f), (int)(fc[1] * 10.0f), (int)(fc[255] * 10.0f),
         (int)(fc[256] * 10.0f), (int)(fc[1023] * 10.0f));
    if (r != 0 || bad != 0) {
        klog("ga10b: vadd FAIL launch=%d mismatches=%u/%u first=%u\n", r, bad,
             VADD_N, first);
        ga10b_gr_launch_postmortem();
        return -1;
    }
    klog("ga10b: vadd PASS (%u elements, %u blocks x %u threads)\n", VADD_N,
         VADD_GRID, VADD_BLOCK);
    return 0;
}
