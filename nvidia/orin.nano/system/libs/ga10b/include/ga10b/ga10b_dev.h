/*
 * GA10B (Orin Nano GPU) compute device, as seen by the machine bsp layer.
 * One device per process; ga10b_dev_open() runs the full secure bring-up
 * (ACR, PMU RTOS, FECS/GPCCS, golden context) and is idempotent.
 */
#ifndef GA10B_DEV_H
#define GA10B_DEV_H

#include <stdint.h>

typedef struct ga10b_module ga10b_module_t;

/* fw_dir NULL selects the default firmware directory.  0 on success. */
int ga10b_dev_open(const char* fw_dir);
int ga10b_dev_ready(void);

/* GPU VA of a page-aligned, physically contiguous buffer (0 on failure) */
uint64_t ga10b_dev_map(uint64_t phy, uint32_t size);
/* driver-owned GPU-visible buffer */
int ga10b_dev_alloc(uint32_t size, void** va, uint64_t* gpu_va);
/* release a ga10b_dev_alloc buffer: unmap the GPU VA and return the DMA
 * pool pages.  The GPU VA range itself is retired (bump allocator). */
void ga10b_dev_free(void* va, uint64_t gpu_va, uint32_t size);
/* GPU-side copy between device VAs on the async CE (LCE2), synchronous.
 * Both ranges must be mapped in the device VM.  0 on success. */
int ga10b_dev_copy(uint64_t dst_va, uint64_t src_va, uint32_t bytes);
/* The buffers above are cached by the GPU: hand them to the GPU after the
 * CPU wrote launch inputs, and back before the CPU reads launch outputs */
int ga10b_dev_sync_to_gpu(void);
int ga10b_dev_sync_to_cpu(void);

/* nvcc sm_87 cubin: load once, look kernels up by name, launch
 * synchronously.  args[i] points at kernel parameter i. */
ga10b_module_t* ga10b_dev_module(const void* cubin, uint32_t size);
int ga10b_module_kernel(const ga10b_module_t* m, const char* name);
int ga10b_dev_launch(ga10b_module_t* m, int kernel, const uint32_t grid[3],
                     const uint32_t block[3], void* const* args);
/* launch with dynamic shared memory (extern __shared__ bytes) */
int ga10b_dev_launch_dyn(ga10b_module_t* m, int kernel, const uint32_t grid[3],
                         const uint32_t block[3], void* const* args,
                         uint32_t dyn_smem);
/* Queued launch: runs in submission order no later than the next
 * ga10b_dev_flush, and before any other device call that could observe or
 * disturb it (sync, copy, free, map, a synchronous launch).  The args are
 * captured here.  A launch that fails after queueing is reported by the
 * flush and by every later queued launch. */
int ga10b_dev_launch_async(ga10b_module_t* m, int kernel,
                           const uint32_t grid[3], const uint32_t block[3],
                           void* const* args, uint32_t dyn_smem);
int ga10b_dev_flush(void);
/* Non-zero once a queued launch has failed: the failure is sticky for the
 * whole session (only close/reopen clears it), so every later launch returns
 * an error WITHOUT reaching the GPU.  Callers must not treat that as a
 * recoverable per-launch timeout -- no further kernel will run. */
int ga10b_dev_poisoned(void);
/* compiler-generated compute kernel: uniform blob + SSBO base VAs + texture
 * descriptors (nv_meta.h NV_TEXDESC_OFF) filled into constant bank 0; see
 * ga10b_kernel_launch_compute */
int ga10b_dev_launch_compute(ga10b_module_t* m, int kernel,
                             const uint32_t grid[3], const uint32_t block[3],
                             const uint32_t* unif, uint32_t unif_dwords,
                             const uint64_t* ssbo_va, uint32_t nssbo,
                             const uint32_t* texdesc, uint32_t texdesc_dwords);

/* Graph batch submission.  A node array in topological order; m == NULL
 * marks an empty (join) node with no GPU work.  params points at the packed
 * kmeta parameter window (param_total bytes) and is borrowed: exec reads the
 * current contents, so parameter updates between launches take effect.
 * instantiate pre-builds the per-node launch state (QMDs on the in-process
 * driver); exec submits the whole batch with ONE doorbell and returns when
 * it completed.  nodes must keep the same shape (module/kernel/geometry)
 * between instantiate and every exec; only params contents may change. */
typedef struct ga10b_graph ga10b_graph_t;
typedef struct {
    ga10b_module_t* m;
    int kernel;
    uint32_t grid[3];
    uint32_t block[3];
    uint32_t dyn_smem;
    const void* params;
    uint32_t params_size;
} ga10b_dev_graph_node_t;
ga10b_graph_t* ga10b_dev_graph_instantiate(const ga10b_dev_graph_node_t* nodes,
                                           uint32_t n);
int ga10b_dev_graph_exec(ga10b_graph_t* g, const ga10b_dev_graph_node_t* nodes);
void ga10b_dev_graph_destroy(ga10b_graph_t* g);

#endif
