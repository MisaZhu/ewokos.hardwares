/*
 * test_graph_tpl.c -- host dry-run of the graph batch path: the driver-level
 * ga10b_dev_graph_instantiate / ga10b_dev_graph_exec (one doorbell per exec)
 * over the real ga10b_compute.c templates, with the real cubin parser and
 * QMD builder linked in.
 *
 * The bring-up chain, DMA/GMMU and the queue/doorbell layer are recording
 * stubs: the assertions are about what the driver writes into a queue slot
 * and into a QMD, and about how often it rings the doorbell -- not about
 * MMIO.  (check_graph_doorbell in test_integration.c covers the MMIO side,
 * but it needs the signed firmware blobs.)
 *
 * Build (from libs/ga10b):
 *   cc -I. -Iinclude -I../bsp/include -Itest/host -Itest/host_gpud \
 *     -I$EWOK/system/basic/libc/libewoksys/include \
 *     -I$EWOK/system/basic/libc/libewoksys/ewoksys/include \
 *     -I$EWOK/kernel/kernel/include -I$EWOK/projects/kuda/libs/kuda/src \
 *     -I../nvcompiler -Wall -Wextra -o /tmp/test_graph_tpl \
 *     test/test_graph_tpl.c ga10b_dev.c ga10b_compute.c \
 *     $EWOK/projects/kuda/libs/kuda/src/cubin.c \
 *     $EWOK/projects/kuda/libs/kuda/src/qmd.c
 * Run: /tmp/test_graph_tpl [cubin_path [kernel_name]]
 */
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ga10b.h"
#include "ga10b_client_mem.h"
#include "ga10b_devd.h"
#include "cubin.h"
#include "qmd.h"
#include "nv_meta.h"
#include <ga10b/ga10b_dev.h>

static int fails;
#define EXPECT(cond) do { \
    if (!(cond)) { printf("FAIL line %d: %s\n", __LINE__, #cond); fails++; } \
} while (0)

/* constant bank 0 launch-state head, as filled by ga10b_compute.c */
#define CB0_BLOCK_DIM 0x00u
#define CB0_GRID_DIM  0x0cu
#define CB0_STACK_PTR 0x28u

/* ---------------- host shims: bring-up chain ---------------- */

int klog(const char* fmt, ...) { (void)fmt; return 0; }
int sys_cache_op(void* vaddr, unsigned int size, int op)
{
    (void)vaddr; (void)size; (void)op;
    return 0;
}

static ga10b_pmem_hdr_t g_pmem_hdr;
ga10b_pmem_hdr_t* ga10b_pmem_hdr(void) { return &g_pmem_hdr; }
void ga10b_os_self(uint32_t* pid, uint32_t* uuid)
{
    if (pid) *pid = 4242;
    if (uuid) *uuid = 1;
}
int ga10b_os_alive(uint32_t pid, uint32_t uuid) { (void)pid; (void)uuid; return 0; }

int ga10b_power_on(void) { return 0; }
int ga10b_map(void) { return 0; }
uint32_t ga10b_rd(uint32_t off) { (void)off; return 0; }
int ga10b_detect(void) { return 0; }
int ga10b_fuse_read(void) { return 0; }
int ga10b_gpc_clk_init(void) { return 0; }
int ga10b_mc_intr_mask(void) { return 0; }
int ga10b_priv_ring_init(void) { return 0; }
int ga10b_bus_init(void) { return 0; }
int ga10b_cg_early_init(void) { return 0; }
int ga10b_fb_ltc_early_init(void) { return 0; }
int ga10b_fb_init_hw(void) { return 0; }
int ga10b_acr_init(const char* fw_dir) { (void)fw_dir; return 0; }
int ga10b_acr_done(void) { return 0; }
int ga10b_acr_boot_gsp(void) { return 0; }
int ga10b_pmu_init(const char* fw_dir) { (void)fw_dir; return 0; }
int ga10b_pmu_boot(void) { return 0; }
int ga10b_pmu_bootstrap_gr(void) { return 0; }
int ga10b_gr_enable_hw(const char* fw_dir) { (void)fw_dir; return 0; }
int ga10b_gr_init(const char* fw_dir) { (void)fw_dir; return 0; }
void ga10b_gr_launch_postmortem(void) {}
int ga10b_ce_init(void) { return 0; }
int ga10b_ce_blit(ga10b_chan_t* ch, uint64_t src_va, uint32_t src_pitch,
                  uint64_t dst_va, uint32_t dst_pitch, uint32_t width_bytes,
                  uint32_t height)
{
    (void)ch; (void)src_va; (void)src_pitch; (void)dst_va; (void)dst_pitch;
    (void)width_bytes; (void)height;
    return 0;
}
int ga10b_fifo_init(void) { return 0; }
void ga10b_fifo_quiesce(int reset_engines) { (void)reset_engines; }
int ga10b_l2_invalidate(void) { return 0; }
int ga10b_l2_flush(void) { return 0; }
int ga10b_device_table(ga10b_devtable_t* t) { if (t) t->count = 0; return 0; }

int ga10b_client_mem_alloc(uint32_t size, void** va, uint64_t* phy)
{
    void* p = calloc(1, size ? size : 1);
    if (p == NULL)
        return -1;
    *va = p;
    *phy = 0x500000000ULL;
    return 0;
}
void ga10b_client_mem_free(void* va, uint32_t size) { (void)size; free(va); }

/* ---------------- host shims: DMA / GMMU ---------------- */

static uint64_t g_next_phy = 0x200000000ULL;
static uint64_t g_next_va = 0x100000000ULL;

int ga10b_dma_alloc(uint32_t size, uint32_t align, void** va, uint64_t* phy)
{
    void* p = NULL;
    if (align == 0)
        align = 4096;
    if (posix_memalign(&p, align, size ? size : 1) != 0)
        return -1;
    memset(p, 0, size);
    *va = p;
    *phy = g_next_phy;
    g_next_phy += ((uint64_t)size + 0xfffffULL) & ~0xfffffULL;
    return 0;
}

void ga10b_dma_free(void* va) { free(va); }

int ga10b_gmmu_init(ga10b_gmmu_t* mm)
{
    if (mm)
        memset(mm, 0, sizeof(*mm));
    return 0;
}

uint64_t ga10b_gmmu_map_attr(ga10b_gmmu_t* mm, uint64_t phy, uint32_t size,
                             int cacheable)
{
    uint64_t va = g_next_va;
    (void)mm; (void)phy; (void)cacheable;
    g_next_va += ((uint64_t)size + 0xfffULL) & ~0xfffULL;
    return va;
}

int ga10b_gmmu_map_at(ga10b_gmmu_t* mm, uint64_t va, uint64_t phy, uint32_t size,
                      int cacheable)
{
    (void)mm; (void)va; (void)phy; (void)size; (void)cacheable;
    return 0;
}

void ga10b_gmmu_unmap(ga10b_gmmu_t* mm, uint64_t va, uint32_t size)
{
    (void)mm; (void)va; (void)size;
}

void ga10b_gmmu_unmap_free(ga10b_gmmu_t* mm, uint64_t va, uint32_t size)
{
    (void)mm; (void)va; (void)size;
}

void ga10b_gmmu_dump(const ga10b_gmmu_t* mm, uint64_t va) { (void)mm; (void)va; }

/* ---------------- host shims: channel, queue, doorbell ---------------- */

#define STUB_SEM_GPU_VA  0x300000000ULL
#define STUB_NULL_GPU_VA 0x310000000ULL
#define STUB_SEM_VAL     7u
#define STUB_SLOTS       32

static struct { void* va; uint64_t gpu_va; uint32_t size; } g_slot[STUB_SLOTS];
static int g_slot_n;
static uint32_t g_qmd[STUB_SLOTS][KUDA_QMD_WORDS];
static int g_queue_n;
static int g_launch_n;      /* synchronous launches: must stay 0 in a batch */
static int g_submit_n;      /* doorbell rings */
static int g_drain_n;
static int g_slot_full_once; /* next slot request reports "queue full" */

int ga10b_chan_create(ga10b_gmmu_t* mm, ga10b_chan_t* ch, uint32_t devtype,
                      uint32_t inst)
{
    (void)devtype; (void)inst;
    memset(ch, 0, sizeof(*ch));
    ch->mm = mm;
    ch->sem_gpu_va = STUB_SEM_GPU_VA;
    ch->sem_val = STUB_SEM_VAL;
    ch->null_gpu_va = STUB_NULL_GPU_VA;
    return 0;
}

int ga10b_compute_queue_slot(ga10b_chan_t* ch, uint32_t cb0_size, void** cb0_va,
                             uint64_t* cb0_gpu_va)
{
    (void)ch;
    if (cb0_size == 0 || cb0_size > GA10B_QUEUE_CB0)
        return -1;
    if (g_slot_full_once) {
        g_slot_full_once = 0;
        return 1;                       /* queue full: submit + drain + retry */
    }
    if (g_slot_n == STUB_SLOTS)
        return 1;
    void* p = calloc(1, cb0_size);
    if (p == NULL)
        return -1;
    g_slot[g_slot_n].va = p;
    g_slot[g_slot_n].gpu_va = 0x400000000ULL + (uint64_t)g_slot_n * 0x10000ULL;
    g_slot[g_slot_n].size = cb0_size;
    *cb0_va = p;
    *cb0_gpu_va = g_slot[g_slot_n].gpu_va;
    g_slot_n++;
    return 0;
}

int ga10b_compute_queue(ga10b_chan_t* ch, const uint32_t* qmd_words)
{
    (void)ch;
    if (g_queue_n < STUB_SLOTS)
        memcpy(g_qmd[g_queue_n], qmd_words, sizeof(g_qmd[0]));
    g_queue_n++;
    return 0;
}

int ga10b_compute_launch(ga10b_chan_t* ch, const uint32_t* qmd_words)
{
    (void)ch; (void)qmd_words;
    g_launch_n++;
    return 0;
}

int ga10b_compute_submit(ga10b_chan_t* ch) { (void)ch; g_submit_n++; return 0; }

int ga10b_compute_drain(ga10b_chan_t* ch, uint32_t* retired)
{
    (void)ch;
    if (retired)
        *retired = (uint32_t)g_queue_n;
    g_drain_n++;
    return 0;
}

void ga10b_compute_timestamps(int enable) { (void)enable; }

int ga10b_compute_timestamp(uint32_t slot, uint64_t* timestamp)
{
    (void)slot;
    if (timestamp)
        *timestamp = 0;
    return -1;
}

/* ---------------- test ---------------- */

static uint8_t* load_file(const char* path, uint32_t* size)
{
    FILE* f = fopen(path, "rb");
    if (f == NULL)
        return NULL;
    fseek(f, 0, SEEK_END);
    long len = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (len <= 0) {
        fclose(f);
        return NULL;
    }
    uint8_t* buf = malloc((size_t)len);
    if (buf == NULL || fread(buf, 1, (size_t)len, f) != (size_t)len) {
        free(buf);
        fclose(f);
        return NULL;
    }
    fclose(f);
    *size = (uint32_t)len;
    return buf;
}

int main(int argc, char** argv)
{
    const char* cubin_path = argc > 1 ? argv[1]
        : "../../../../../../projects/kuda/cubin/vectorAdd.sm_87.cubin";
    uint32_t size = 0;
    uint8_t* image = load_file(cubin_path, &size);
    if (image == NULL) {
        printf("SKIP: no cubin at %s\n", cubin_path);
        return 0;
    }

    EXPECT(ga10b_dev_open(NULL) == 0);
    EXPECT(ga10b_dev_ready() == 1);

    ga10b_module_t* m = ga10b_dev_module(image, size);
    EXPECT(m != NULL);
    if (m == NULL)
        return 1;
    int kid = ga10b_module_kernel(m, argc > 2 ? argv[2] : "vadd");
    EXPECT(kid >= 0);
    if (kid < 0)
        return 1;
    ga10b_rpc_kinfo_rep_t info;
    EXPECT(ga10b_devd_kernel_info(m, kid, &info) == 0);
    printf("kernel %s: params=%u param_total=%u\n",
           ga10b_devd_kernel_name(m, kid), info.nparams, info.param_total);

    /* A channel with the state the stub gave the device channel, so the test
     * can rebuild exactly the template the driver built. */
    ga10b_chan_t ch;
    memset(&ch, 0, sizeof(ch));
    ch.sem_gpu_va = STUB_SEM_GPU_VA;
    ch.sem_val = STUB_SEM_VAL;
    ch.null_gpu_va = STUB_NULL_GPU_VA;

    const uint32_t grid[3] = { 5, 1, 1 };
    const uint32_t block[3] = { 256, 1, 1 };
    ga10b_graph_tpl_t tpl;
    EXPECT(ga10b_graph_tpl_build(&ch, m, kid, grid, block, 0, &tpl) == 0);
    EXPECT(tpl.cb0_size > 0 && tpl.cb0_size <= GA10B_QUEUE_CB0);
    EXPECT(tpl.param_base + info.param_total <= tpl.cb0_size);
    /* kmeta-fixed launch state lives in the template's cb0 head */
    EXPECT(tpl.cb0[CB0_BLOCK_DIM / 4u + 0] == block[0]);
    EXPECT(tpl.cb0[CB0_BLOCK_DIM / 4u + 1] == block[1]);
    EXPECT(tpl.cb0[CB0_BLOCK_DIM / 4u + 2] == block[2]);
    EXPECT(tpl.cb0[CB0_GRID_DIM / 4u + 0] == grid[0]);
    EXPECT(tpl.cb0[CB0_GRID_DIM / 4u + 1] == grid[1]);
    EXPECT(tpl.cb0[CB0_GRID_DIM / 4u + 2] == grid[2]);
    /* per-thread stack pointer: max(frame, min_stack) rounded up to 16 */
    EXPECT((tpl.cb0[CB0_STACK_PTR / 4u] & 0xfu) == 0);
    /* the template carries no slot address and no release payload yet */
    struct kuda_qmd patched;
    memcpy(patched.w, tpl.qmd, sizeof(patched.w));
    EXPECT(kuda_qmd_set_cbuf(&patched, 0, 0x400000000ULL,
                             (tpl.cb0_size + 15u) & ~15u) == 0);
    kuda_qmd_set_release0(&patched, ch.sem_gpu_va, ch.sem_val + 1u);
    EXPECT(memcmp(patched.w, tpl.qmd, sizeof(patched.w)) != 0);

    /* ---- instantiate + exec: one doorbell for the whole batch ---- */
    uint8_t params_a[GA10B_QUEUE_CB0] = {0}, params_b[GA10B_QUEUE_CB0] = {0};
    for (uint32_t p = 0; p < info.nparams; p++) {
        if (tpl.param_base || info.off[p] < NV_SSBO_BASE_OFF)
            memset(params_a + info.off[p], 0x5a, info.sz[p]);
        memset(params_b + info.off[p], 0xa5, info.sz[p]);
    }
    ga10b_dev_graph_node_t nodes[3];
    memset(nodes, 0, sizeof(nodes));
    nodes[0].m = m;
    nodes[0].kernel = kid;
    memcpy(nodes[0].grid, grid, sizeof(grid));
    memcpy(nodes[0].block, block, sizeof(block));
    nodes[0].params = params_a;
    nodes[0].params_size = info.param_total;
    nodes[1].m = NULL;                 /* empty join node: no GPU work */
    nodes[2] = nodes[0];
    nodes[2].params = params_b;

    ga10b_graph_t* g = ga10b_dev_graph_instantiate(nodes, 3);
    EXPECT(g != NULL);
    EXPECT(g_slot_n == 0 && g_queue_n == 0 && g_submit_n == 0);
    if (g == NULL)
        return 1;

    EXPECT(ga10b_dev_graph_exec(g, nodes) == 0);
    EXPECT(g_queue_n == 2);            /* the empty node queues nothing */
    EXPECT(g_slot_n == 2);
    EXPECT(g_launch_n == 0);           /* no per-node doorbell */
    EXPECT(g_submit_n == 1);           /* ONE doorbell for the batch */
    EXPECT(g_drain_n == 1);

    for (int i = 0; i < 2; i++) {
        /* the queued QMD is the template with exactly two patches */
        struct kuda_qmd want;
        memcpy(want.w, tpl.qmd, sizeof(want.w));
        EXPECT(kuda_qmd_set_cbuf(&want, 0, g_slot[i].gpu_va,
                                 (tpl.cb0_size + 15u) & ~15u) == 0);
        kuda_qmd_set_release0(&want, ch.sem_gpu_va, ch.sem_val + 1u);
        EXPECT(memcmp(g_qmd[i], want.w, sizeof(want.w)) == 0);

        /* the slot is the template cb0 with only the param window overlaid */
        const uint8_t* slot = (const uint8_t*)g_slot[i].va;
        const uint8_t* base = (const uint8_t*)tpl.cb0;
        const uint8_t* want_params = i == 0 ? params_a : params_b;
        EXPECT(g_slot[i].size == tpl.cb0_size);
        uint8_t expected[GA10B_QUEUE_CB0];
        memcpy(expected, base, tpl.cb0_size);
        if (!tpl.param_base) {
            uint64_t scratch = STUB_NULL_GPU_VA;
            for (unsigned j = 0; j < NV_MAX_SSBO; j++)
                memcpy(expected + NV_SSBO_BASE_OFF + 8 * j, &scratch, sizeof scratch);
        }
        for (unsigned p = 0; p < info.nparams; p++) {
            if (!tpl.param_base && !i && info.off[p] >= NV_SSBO_BASE_OFF)
                continue;
            memcpy(expected + tpl.param_base + info.off[p], want_params + info.off[p], info.sz[p]);
        }
        EXPECT(memcmp(slot, expected, tpl.cb0_size) == 0);
    }

    /* ---- error paths ---- */
    ga10b_dev_graph_node_t bad[1];
    memset(bad, 0, sizeof(bad));
    bad[0] = nodes[0];
    bad[0].kernel = 9999;              /* no such kernel in the module */
    EXPECT(ga10b_dev_graph_instantiate(bad, 1) == NULL);

    ga10b_dev_graph_node_t mismatch[1];
    mismatch[0] = nodes[0];
    mismatch[0].params_size = info.param_total + 4;
    ga10b_graph_t* g2 = ga10b_dev_graph_instantiate(mismatch, 1);
    EXPECT(g2 != NULL);
    if (g2 != NULL) {
        int before = g_submit_n;
        int queued = g_queue_n;
        EXPECT(ga10b_dev_graph_exec(g2, mismatch) != 0);
        EXPECT(g_queue_n == queued);       /* rejected before touching a slot */
        EXPECT(g_submit_n == before + 2);  /* queued part kicked, then the final submit */
        ga10b_dev_graph_destroy(g2);
    }

    /* queue full mid-batch: submit + drain, then retry the same node */
    g_slot_full_once = 1;
    int submits = g_submit_n;
    int queued_before = g_queue_n;
    EXPECT(ga10b_dev_graph_exec(g, nodes) == 0);
    EXPECT(g_submit_n == submits + 2);
    EXPECT(g_queue_n == queued_before + 2);

    ga10b_dev_graph_destroy(g);
    ga10b_dev_module_free(m);
    free(image);
    for (int i = 0; i < g_slot_n; i++)
        free(g_slot[i].va);

    if (fails)
        printf("test_graph_tpl FAIL (%d)\n", fails);
    else
        printf("test_graph_tpl PASS\n");
    return fails ? 1 : 0;
}
