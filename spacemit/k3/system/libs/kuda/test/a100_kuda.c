/*
 * a100_kuda.c - 逐算子验证 A100 后端(kuda API 路径,同 llm)。
 * 每个算子前后打标记,定位挂死/出错的核。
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

static CUmodule mod;

static int op_vec_add(void) {
	const unsigned n = 1027;
	const size_t bytes = n * sizeof(float);
	CUdeviceptr da, db, dc;
	CHECK(kuMemAlloc(&da, bytes));
	CHECK(kuMemAlloc(&db, bytes));
	CHECK(kuMemAlloc(&dc, bytes));
	float *a = malloc(bytes), *b = malloc(bytes), *out = malloc(bytes);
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
	CHECK(kuLaunchKernel(fn, (n + 255) / 256, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
	CHECK(kuCtxSynchronize());
	CHECK(kuMemcpyDtoH(out, dc, bytes));
	for (unsigned i = 0; i < n; i++)
		if (out[i] != a[i] + b[i]) {
			klog("vec_add mismatch[%u]\n", i);
			return 1;
		}
	klog("OP_OK vec_add\n");
	return 0;
}

static int op_rmsnorm(void) {
	const int rows = 8, cols = 256;
	size_t xbytes = (size_t)rows * cols * sizeof(float);
	CUdeviceptr dx, dg, dy;
	CHECK(kuMemAlloc(&dx, xbytes));
	CHECK(kuMemAlloc(&dg, (size_t)cols * sizeof(float)));
	CHECK(kuMemAlloc(&dy, xbytes));
	float *x = malloc(xbytes), *out = malloc(xbytes);
	float *gamma = malloc((size_t)cols * sizeof(float));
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
			double want = gamma[c] * x[r * cols + c] * inv;
			if (fabs(out[r * cols + c] - want) > 2e-4) {
				klog("rmsnorm mismatch[%d,%d] got=%f want=%f\n",
				     r, c, out[r * cols + c], want);
				return 1;
			}
		}
	}
	klog("OP_OK rmsnorm\n");
	return 0;
}

static int op_gemv(void) {
	const int rows = 64, cols = 256;
	size_t wbytes = (size_t)rows * cols * sizeof(float);
	CUdeviceptr dw, dx, dy;
	CHECK(kuMemAlloc(&dw, wbytes));
	CHECK(kuMemAlloc(&dx, (size_t)cols * sizeof(float)));
	CHECK(kuMemAlloc(&dy, (size_t)rows * sizeof(float)));
	float *w = malloc(wbytes), *x = malloc((size_t)cols * sizeof(float));
	float *out = malloc((size_t)rows * sizeof(float));
	for (int r = 0; r < rows; r++)
		for (int c = 0; c < cols; c++)
			w[r * cols + c] = (float)((r * 7 + c * 13) % 101) * 0.01f - 0.5f;
	for (int c = 0; c < cols; c++)
		x[c] = (float)(c % 37) * 0.02f - 0.3f;
	CHECK(kuMemcpyHtoD(dw, w, wbytes));
	CHECK(kuMemcpyHtoD(dx, x, (size_t)cols * sizeof(float)));
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "gemv"));
	CUdeviceptr bias = 0;
	void *args[] = { &dw, &dx, &bias, &dy, &rows, &cols };
	CHECK(kuLaunchKernel(fn, (rows + 255) / 256, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
	CHECK(kuCtxSynchronize());
	CHECK(kuMemcpyDtoH(out, dy, (size_t)rows * sizeof(float)));
	for (int r = 0; r < rows; r++) {
		double want = 0;
		for (int c = 0; c < cols; c++)
			want += (double)w[r * cols + c] * x[c];
		if (fabs(out[r] - want) > 1e-2) {
			klog("gemv mismatch[%d] got=%f want=%f\n", r, out[r], want);
			return 1;
		}
	}
	klog("OP_OK gemv\n");
	return 0;
}

static int op_silu(void) {
	const unsigned n = 512;
	const size_t bytes = n * sizeof(float);
	CUdeviceptr dx;
	CHECK(kuMemAlloc(&dx, bytes));
	float *x = malloc(bytes), *out = malloc(bytes);
	for (unsigned i = 0; i < n; i++)
		x[i] = (float)(i % 200) * 0.05f - 5.0f;
	CHECK(kuMemcpyHtoD(dx, x, bytes));
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "silu"));
	int count = (int)n;
	void *args[] = { &dx, &count };
	CHECK(kuLaunchKernel(fn, (n + 255) / 256, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
	CHECK(kuCtxSynchronize());
	CHECK(kuMemcpyDtoH(out, dx, bytes));
	for (unsigned i = 0; i < n; i++) {
		double want = x[i] / (1.0 + exp(-(double)x[i]));
		if (fabs(out[i] - want) > 1e-3) {
			klog("silu mismatch[%u] got=%f want=%f\n", i, out[i], want);
			return 1;
		}
	}
	klog("OP_OK silu\n");
	return 0;
}

int main(void) {
	CHECK(kuInit(0));
	int ndev = 0;
	CHECK(kuDeviceGetCount(&ndev));
	if (ndev < 1) {
		klog("no device\n");
		return 1;
	}
	CUdevice dev;
	CHECK(kuDeviceGet(&dev, 0));
	char name[128];
	CHECK(kuDeviceGetName(name, sizeof(name), dev));
	klog("device: %s\n", name);
	CUcontext ctx;
	CHECK(kuCtxCreate(&ctx, 0, dev));
	CHECK(kuModuleLoad(&mod, "/lib/kuda/ops.a100"));
	klog("module loaded\n");
	if (op_vec_add()) return 1;
	if (op_rmsnorm()) return 1;
	if (op_gemv()) return 1;
	if (op_silu()) return 1;
	klog("A100_KUDA_OPS_OK\n");
	kuModuleUnload(mod);
	kuCtxDestroy(ctx);
	return 0;
}