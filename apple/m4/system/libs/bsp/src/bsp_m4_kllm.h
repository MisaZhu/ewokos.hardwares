#ifndef BSP_M4_KLLM_H
#define BSP_M4_KLLM_H

#include <stdint.h>
#include <m4_pgl.h>

/* Shared kllm plumbing for the Vulkan GPU route (bsp_g3d kind-5 geometry and
 * bsp_cl compute).  Every entry point runs under bsp_m4_gpu_lock(). */

/* Fixed-role GPU VA slots in the AGX user UAT.  The window base is disjoint
 * from kuda's map window (0x6000000000+) and the g2d bench (0x3030000000);
 * each slot owns a 256 MiB VA range so a remap never aliases another role. */
enum {
	M4_KLLM_VA_VOUT = 0,
	M4_KLLM_VA_ATTR,
	M4_KLLM_VA_FB,
	M4_KLLM_VA_DEPTH,
	M4_KLLM_VA_CL0,   /* CL0 .. CL0+15: bsp_cl SSBO args, indexed by binding */
	M4_KLLM_VA_SLOTS = M4_KLLM_VA_CL0 + 16,
	/* g3d scatter-bin buffer aliases CL arg slot 8: bsp_cl and bsp_g3d
	 * never dispatch concurrently (gpu lock) and each verb rebinds the
	 * slots it uses, so the alias only costs a remap when alternating. */
	M4_KLLM_VA_BIN = M4_KLLM_VA_CL0 + 8
};

/* Register (or reuse, keyed by a content hash) one VERSION 2 kernel package
 * from a serialized blob.  agx_shader_register copies the code into free
 * slots, so the blob need not stay alive.  Returns the agx shader id for
 * agx_dispatch_kllm, or -1 when the package is out of contract / the code
 * region is full. */
int m4_kllm_register(const m4_pgl_kernel2_t *k, const uint8_t *blob,
		uint32_t size, const char *name);

/* Map a physical buffer into the slot's fixed VA range (page base + offset
 * for unaligned bases) and return the GPU VA of the buffer, or 0.  Repeated
 * calls with the same base reuse the mapping; a changed base/size remaps. */
uint64_t m4_kllm_bind(int slot, uint64_t phy, uint32_t bytes);

#endif