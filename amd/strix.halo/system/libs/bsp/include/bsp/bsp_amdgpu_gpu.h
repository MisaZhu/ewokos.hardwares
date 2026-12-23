#ifndef BSP_BSP_AMDGPU_GPU_H
#define BSP_BSP_AMDGPU_GPU_H

#include <stdint.h>

/* Bring up the Strix Halo gfx1151 compute path for the resident g2dd process:
 * MMHUB/GART, PSP firmware (cold boot), SMU wake, GFXHUB, MES/KIQ and a
 * compute HQD.  Idempotent; returns 0 when usable, negative on failure. */
int32_t bsp_amdgpu_gpu_init(void);

/* Fill `bytes` at physical address `phys` with `value` (32-bit words) through
 * the GPU GART window.  Returns 0 on fence completion, negative on error. */
int32_t bsp_amdgpu_gpu_fill_phys(uint64_t phys, uint32_t bytes,
        uint32_t value);
/* c[i] = a[i] + b[i] over three physical buffers via GPU GART zero copy. */
int32_t bsp_amdgpu_gpu_add3_phys(uint64_t a_phys, uint64_t b_phys,
        uint64_t c_phys, uint32_t bytes);

/* Copy a w x h 32-bit pixel rectangle between physical buffers through the
 * GPU compute engine. Pitches are in bytes; the destination may be the GPU
 * framebuffer aperture. Returns 0 after the GPU fence completes. */
int32_t bsp_amdgpu_gpu_copy_rect_phys(uint64_t src_phys, uint32_t src_pitch,
        uint64_t dst_phys, uint32_t dst_pitch,
        uint32_t sx, uint32_t sy, uint32_t dx, uint32_t dy,
        uint32_t w, uint32_t h);

/* Map a physical buffer into the GPU GART window and return its GPU VA.
 * Requires bsp_amdgpu_gpu_init(); returns 0 on failure. */
uint64_t bsp_amdgpu_gpu_map_phys(uint64_t phys, uint32_t bytes);

/* Release a mapping pinned by bsp_amdgpu_gpu_map_phys() after the GPU work
 * that references its GPU VA has completed. */
void bsp_amdgpu_gpu_unmap_phys(uint64_t gva);

/* Launch an arbitrary gfx1151 compute kernel.  The code is copied into the
 * runtime's dynamic shader resident window and cached by pointer; karg is the
 * raw kernarg payload placed at the user-SGPR karg region.  Returns 0 after the
 * GPU fence completes, -3 on fence timeout, negative on bad arguments. */
int32_t bsp_amdgpu_gpu_launch(const uint32_t* code, uint32_t code_words,
        uint32_t rsrc1, uint32_t rsrc2, uint32_t rsrc3,
        uint32_t groups_x, uint32_t groups_y, uint32_t groups_z,
        const void* karg, uint32_t karg_bytes);

/* Same as bsp_amdgpu_gpu_launch with explicit workgroup local dimensions
 * (local_x*local_y*local_z <= 1024). */
int32_t bsp_amdgpu_gpu_launch_lsize(const uint32_t* code, uint32_t code_words,
        uint32_t rsrc1, uint32_t rsrc2, uint32_t rsrc3,
        uint32_t local_x, uint32_t local_y, uint32_t local_z,
        uint32_t groups_x, uint32_t groups_y, uint32_t groups_z,
        const void* karg, uint32_t karg_bytes);

/* One kernel dispatch for the staged submission calls below. */
typedef struct {
    const uint32_t* code;
    uint32_t code_words;
    uint32_t rsrc1, rsrc2, rsrc3;
    uint32_t local_x, local_y, local_z;
    uint32_t groups_x, groups_y, groups_z;
    const void* karg;
    uint32_t karg_bytes;
} bsp_amdgpu_gpu_launch_t;

/* Flags for bsp_amdgpu_gpu_launch_staged(). */
#define BSP_LAUNCH_INVALIDATE 1u  /* invalidate the GPU caches before the
                                   * dispatch; without it the CP can fetch a
                                   * stale kernarg and never retire */
#define BSP_LAUNCH_WRITEBACK  2u  /* write the caches back after it; only
                                   * needed before the CPU reads memory */

/* Stage one dispatch: packets and a release fence are written into the ring
 * but the CP write pointer stays put, so the kernel does not start yet.
 * bsp_amdgpu_gpu_submit_staged() waits for the previously submitted dispatch
 * to retire and then rings the doorbell for everything staged, which keeps
 * kernels strictly serialized while the CPU prepares the next one.
 * bsp_amdgpu_gpu_wait_staged() waits for the last submitted dispatch. */
int32_t bsp_amdgpu_gpu_launch_staged(const bsp_amdgpu_gpu_launch_t* d,
        uint32_t flags);
int32_t bsp_amdgpu_gpu_fence_staged(void);
int32_t bsp_amdgpu_gpu_submit_staged(void);
int32_t bsp_amdgpu_gpu_wait_staged(void);

#endif
