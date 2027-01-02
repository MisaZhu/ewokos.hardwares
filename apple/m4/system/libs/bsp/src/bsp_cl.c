/*
 * bsp_cl.c - Apple M4 (T8132/G16G) OpenCL/Vulkan compute offload.
 *
 * A VERSION 2 compute blob (m4_pgl.h, geom_kind 0, one kernel) carries a
 * real FE+Apple9-compiled package; it is registered through the shared kllm
 * cache (bsp_m4_kllm.c) and dispatched with agx_dispatch_kllm.  The __global
 * arguments arrive as physical bases indexed by SSBO binding (the same
 * zero-copy contract as the raspi5 CSD path) and are mapped into fixed-role
 * VA slots; the packed scalar uniforms ride the per-job params page at
 * binding 3.  Anything outside the contract declines so the client keeps
 * its CPU device.
 */

#include <bsp/bsp_cl.h>
#include <bsp/bsp_g3d.h>
#include <g2dclient/g2dclient.h>
#include <agx/agx.h>
#include <m4_pgl.h>
#include <ewoksys/klog.h>
#include <string.h>
#include "bsp_m4_gpu.h"
#include "bsp_m4_kllm.h"

#define M4_CL_MAX_PROGS 32

typedef struct {
	int used;
	m4_pgl_kernel2_t k;
	int sid;
} m4_cl_prog_t;
static m4_cl_prog_t g_cl_progs[M4_CL_MAX_PROGS];

int32_t bsp_cl_init(void)
{
	if(!bsp_m4_gpu_lock())
		return -1;
	bsp_m4_gpu_unlock();
	return 0;
}

int32_t bsp_cl_program(const void* blob, uint32_t size)
{
	if(!blob || size < sizeof(m4_pgl_blob2_t)) {
		slog("m4 cl: blob too small (%u)\n", size);
		return G2D_ERR_NOT_SUPPORTED;
	}
	m4_pgl_blob2_t b;
	memcpy(&b, blob, sizeof(b));
	if(b.hdr.magic != M4_PROG_MAGIC || b.hdr.version != M4_PROG_VERSION2 ||
			b.hdr.geom_kind != 0 || b.nkernels != 1) {
		slog("m4 cl: bad hdr magic=%08x ver=%u kind=%u nk=%u\n",
				b.hdr.magic, b.hdr.version, b.hdr.geom_kind, b.nkernels);
		return G2D_ERR_NOT_SUPPORTED;
	}
	if(!bsp_m4_gpu_lock()) {
		slog("m4 cl: gpu lock failed\n");
		return G2D_ERR_NOT_SUPPORTED;
	}
	int sid = m4_kllm_register(&b.kern[0], (const uint8_t *)blob, size,
			"vk_cl");
	int slot = -1;
	if(sid >= 0) {
		for(int i = 0; i < M4_CL_MAX_PROGS; i++) {
			if(!g_cl_progs[i].used) {
				slot = i;
				break;
			}
		}
		if(slot >= 0) {
			g_cl_progs[slot].used = 1;
			g_cl_progs[slot].k = b.kern[0];
			g_cl_progs[slot].sid = sid;
		}
	}
	bsp_m4_gpu_unlock();
	if(sid < 0) {
		const m4_pgl_kernel2_t *k = &b.kern[0];
		slog("m4 cl: register failed main=%u launch=%u entry=%u unif=%u "
				"local=%u,%u,%u rc=%u\n",
				k->main_size, k->launch_size, k->code_entry, k->unif_dwords,
				k->local[0], k->local[1], k->local[2], k->resource_count);
		return G2D_ERR_NOT_SUPPORTED;
	}
	return slot >= 0 ? slot : G2D_ERR_FAILED;
}

int32_t bsp_cl_dispatch(int32_t handle, const bsp_cl_dispatch_t* d)
{
	if(handle < 0 || handle >= M4_CL_MAX_PROGS || !g_cl_progs[handle].used ||
			d == NULL)
		return G2D_ERR_NOT_SUPPORTED;
	const m4_cl_prog_t *p = &g_cl_progs[handle];
	if(d->defer)
		return G2D_ERR_FAILED;   /* synchronous backend: no launch queue */
	uint32_t lanes = p->k.local[0] * p->k.local[1] * p->k.local[2];
	if(d->wg_size != lanes || d->wg_count[0] == 0 || d->wg_count[1] == 0 ||
			d->wg_count[2] == 0 || d->num_args > BSP_CL_MAX_ARGS ||
			d->num_uniforms > 64u ||
			d->num_uniforms < p->k.unif_dwords)
		return G2D_ERR_NOT_SUPPORTED;
	if(!bsp_m4_gpu_lock())
		return G2D_ERR_NOT_SUPPORTED;
	/* CL arg binds remap the shared CL VA slots: land any pending g3d
	   draws holding those VAs first */
	if(bsp_g3d_flush_locked() != G2D_OK) {
		bsp_m4_gpu_unlock();
		return G2D_ERR_FAILED;
	}
	struct agx_kjob job;
	memset(&job, 0, sizeof(job));
	job.shader_id = p->sid;
	job.gx = d->wg_count[0];
	job.gy = d->wg_count[1];
	job.gz = d->wg_count[2];
	job.params = d->unif;
	job.params_size = d->num_uniforms * 4u;
	int ok = 1;
	for(uint32_t i = 0; i < p->k.resource_count; i++) {
		if(p->k.resource_kind[i] == 1u)
			continue;   /* params UBO: bound by the runtime at binding 3 */
		uint32_t bnd = p->k.resource_binding[i];
		if(bnd >= d->num_args || d->arg_phy[bnd] == 0 ||
				d->arg_size[bnd] == 0) {
			ok = 0;
			break;
		}
		job.res_va[bnd] = m4_kllm_bind(M4_KLLM_VA_CL0 + (int)bnd,
				(uint64_t)d->arg_phy[bnd], d->arg_size[bnd]);
		if(!job.res_va[bnd]) {
			ok = 0;
			break;
		}
	}
	int rc = ok ? agx_dispatch_kllm(&job, 1) : AGX_ERR_FAILED;
	bsp_m4_gpu_unlock();
	if(rc == AGX_OK)
		return G2D_OK;
	if(rc == AGX_ERR_TIMEOUT)
		return G2D_ERR_TIMEOUT;
	if(!ok)
		return G2D_ERR_FAILED;   /* per-launch staging problem: CPU replay */
	slog("m4 cl: dispatch fail sid=%d grid=%u,%u,%u rc=%d\n",
			p->sid, d->wg_count[0], d->wg_count[1], d->wg_count[2], rc);
	return G2D_ERR_FAILED;
}

int32_t bsp_cl_finish(void)
{
	return G2D_OK;   /* dispatches run to completion inside bsp_cl_dispatch */
}

int32_t bsp_cl_program_free(int32_t handle)
{
	if(handle < 0 || handle >= M4_CL_MAX_PROGS || !g_cl_progs[handle].used)
		return G2D_ERR_NOT_SUPPORTED;
	g_cl_progs[handle].used = 0;
	/* the shader id stays in the shared registration cache (no unregister) */
	return G2D_OK;
}