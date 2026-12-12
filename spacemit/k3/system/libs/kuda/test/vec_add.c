/*
 * vec_add.c - K3 kuda BSP on-board smoke test: load the sm_87 ops cubin,
 * bind kernels to the riscv C twins and check results against the CPU.
 */
#include <kuda.h>
#include <ewoksys/klog.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(call) do { \
	CUresult rc_ = (call); \
	if (rc_ != KUDA_SUCCESS) { \
		const char *s_ = NULL; \
		kuGetErrorString(rc_, &s_); \
		klog("%s:%d: %s (%d)\n", __FILE__, __LINE__, s_ ? s_ : "KUDA error", rc_); \
		return 1; \
	} \
} while (0)

static int run_vec_add(CUmodule mod)
{
	const unsigned n = 1027;
	const size_t bytes = n * sizeof(float);
	CUdeviceptr da, db, dc;
	CHECK(kuMemAlloc(&da, bytes));
	CHECK(kuMemAlloc(&db, bytes));
	CHECK(kuMemAlloc(&dc, bytes));
	float *a = malloc(bytes), *b = malloc(bytes), *out = malloc(bytes);
	if (!a || !b || !out)
		return 1;
	for (unsigned i = 0; i < n; i++) {
		a[i] = (float)i * 0.25f;
		b[i] = (float)(n - i) * 0.5f;
	}
	CHECK(kuMemcpyHtoD(da, a, bytes));
	CHECK(kuMemcpyHtoD(db, b, bytes));
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "vec_add"));
	int count = (int)n;
	void *args[] = { &da, &db, &dc, &count };
	CHECK(kuLaunchKernel(fn, (n + 255) / 256, 1, 1, 256, 1, 1,
	                     0, NULL, args, NULL));
	CHECK(kuCtxSynchronize());
	CHECK(kuMemcpyDtoH(out, dc, bytes));
	for (unsigned i = 0; i < n; i++) {
		if (out[i] != a[i] + b[i]) {
			klog("vec_add mismatch[%u]: got=%f expected=%f\n",
			     i, out[i], a[i] + b[i]);
			return 1;
		}
	}
	klog("vec_add: %u values OK\n", n);
	return 0;
}

static int run_rmsnorm(CUmodule mod, int rows, int cols)
{
	size_t xbytes = (size_t)rows * cols * sizeof(float);
	CUdeviceptr dx, dg, dy;
	CHECK(kuMemAlloc(&dx, xbytes));
	CHECK(kuMemAlloc(&dg, (size_t)cols * sizeof(float)));
	CHECK(kuMemAlloc(&dy, xbytes));
	float *x = malloc(xbytes), *out = malloc(xbytes);
	float *gamma = malloc((size_t)cols * sizeof(float));
	if (!x || !out || !gamma)
		return 1;
	for (int r = 0; r < rows; r++)
		for (int c = 0; c < cols; c++)
			x[r * cols + c] = (float)((r * 17 + c * 13) % 127) * 0.01f - 0.6f;
	for (int c = 0; c < cols; c++)
		gamma[c] = 0.5f + (float)(c % 11) * 0.05f;
	CHECK(kuMemcpyHtoD(dx, x, xbytes));
	CHECK(kuMemcpyHtoD(dg, gamma, (size_t)cols * sizeof(float)));
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "rmsnorm"));
	float eps = 1e-5f;
	void *args[] = { &dx, &dg, &dy, &rows, &cols, &eps };
	CHECK(kuLaunchKernel(fn, rows, 1, 1, 64, 1, 1, 0, NULL, args, NULL));
	CHECK(kuCtxSynchronize());
	CHECK(kuMemcpyDtoH(out, dy, xbytes));
	for (int r = 0; r < rows; r++) {
		double ss = 0;
		for (int c = 0; c < cols; c++)
			ss += (double)x[r * cols + c] * x[r * cols + c];
		double inv = 1.0 / sqrt(ss / cols + eps);
		for (int c = 0; c < cols; c++) {
			double expected = gamma[c] * x[r * cols + c] * inv;
			if (fabs(out[r * cols + c] - expected) > 2e-5) {
				klog("rmsnorm mismatch[%d,%d]: got=%f expected=%f\n",
				     r, c, out[r * cols + c], expected);
				return 1;
			}
		}
	}
	klog("rmsnorm rows=%d cols=%d: OK\n", rows, cols);
	return 0;
}

int main(void)
{
	CHECK(kuInit(0));
	int ndev = 0;
	CHECK(kuDeviceGetCount(&ndev));
	if (ndev < 1) {
		klog("no compute device\n");
		return 1;
	}
	CUdevice dev;
	CHECK(kuDeviceGet(&dev, 0));
	char name[128];
	CHECK(kuDeviceGetName(name, sizeof(name), dev));
	int cores = 0, warp = 0;
	kuDeviceGetAttribute(&cores, KU_DEVICE_ATTRIBUTE_MULTIPROCESSOR_COUNT, dev);
	kuDeviceGetAttribute(&warp, KU_DEVICE_ATTRIBUTE_WARP_SIZE, dev);
	klog("kuda device: %s (cores=%d warp=%d)\n", name, cores, warp);
	CUcontext ctx;
	CHECK(kuCtxCreate(&ctx, 0, dev));
	CUmodule mod;
	CHECK(kuModuleLoad(&mod, "/lib/kuda/ops.cubin"));
	int rc = run_vec_add(mod);
	if (rc == 0)
		rc = run_rmsnorm(mod, 8, 256);
	kuModuleUnload(mod);
	kuCtxDestroy(ctx);
	if (rc == 0)
		klog("K3_KUDA_OK\n");
	return rc;
}