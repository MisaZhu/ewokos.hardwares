#include <bsp/bsp_cl.h>
#include <g2dclient/g2dclient.h>

/* No OpenCL compute path on M4 yet: sticky decline so libOpenCL keeps its
   in-process CPU device. */
int32_t bsp_cl_init(void) {
	return -1;
}

int32_t bsp_cl_program(const void* blob, uint32_t size) {
	(void)blob; (void)size;
	return G2D_ERR_NOT_SUPPORTED;
}

int32_t bsp_cl_dispatch(int32_t handle, const bsp_cl_dispatch_t* d) {
	(void)handle; (void)d;
	return G2D_ERR_NOT_SUPPORTED;
}

int32_t bsp_cl_finish(void) {
	return G2D_OK;
}

int32_t bsp_cl_program_free(int32_t handle) {
	(void)handle;
	return G2D_ERR_NOT_SUPPORTED;
}
