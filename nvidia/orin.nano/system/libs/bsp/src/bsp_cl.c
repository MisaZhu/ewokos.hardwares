/*
 * bsp_cl.c - Orin Nano GA10B compute offload for the shared g2dd CL verbs.
 *
 * The same on-device mesa backend used by portablegl (libpglcompiler_be +
 * libga10b) compiles compute blobs into GA10B cubins; this wrapper maps the
 * dispatch's physical buffer arguments into the kind-0 compute launch path.
 * When the 3D backend is not initialized (GA10B_ENABLE opt-in missing) the
 * backend answers G2D_ERR_NOT_SUPPORTED and clients keep their CPU device.
 */

#include <bsp/bsp_cl.h>
#include <ga10b/ga10b_pgl.h>

int32_t bsp_cl_init(void) {
	return 0;
}

int32_t bsp_cl_program(const void* blob, uint32_t size) {
	int32_t h = ga10b_pgl_program_load(blob, size);
	if (h >= 0)
		return h;
	if (h == GA10B_PGL_E_DECLINED)
		return -1;   /* G2D_ERR_FAILED */
	if (h == GA10B_PGL_E_TIMEOUT)
		return -3;   /* G2D_ERR_TIMEOUT */
	return -2;           /* G2D_ERR_NOT_SUPPORTED */
}

int32_t bsp_cl_dispatch(int32_t handle, const bsp_cl_dispatch_t* d) {
	uint64_t phy[BSP_CL_MAX_ARGS];
	uint32_t sz[BSP_CL_MAX_ARGS];
	uint32_t n, i;

	if (d == NULL || d->num_args > BSP_CL_MAX_ARGS)
		return -1;
	n = d->num_args;
	for (i = 0; i < n; i++) {
		phy[i] = (uint64_t)d->arg_phy[i];
		sz[i] = d->arg_size[i];
	}
	int32_t rc = ga10b_pgl_compute_dispatch(handle, d->wg_count, d->wg_size,
	                                        n, phy, sz, d->unif,
	                                        d->num_uniforms);
	if (rc == GA10B_PGL_OK)
		return 0;
	if (rc == GA10B_PGL_E_DECLINED)
		return -1;
	if (rc == GA10B_PGL_E_TIMEOUT)
		return -3;
	return -2;
}

int32_t bsp_cl_program_free(int32_t handle) {
	return ga10b_pgl_program_free(handle) == GA10B_PGL_OK ? 0 : -2;
}
