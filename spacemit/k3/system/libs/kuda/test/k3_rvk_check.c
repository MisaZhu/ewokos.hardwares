/* SPDX-License-Identifier: Apache-2.0 */
/*
 * k3_rvk_check.c - EwokOS K3 end-to-end test for compiled CUDA -> RV64+RVV
 * kernels (.rvk / .kfatbin) via libkuda + libkudabsp (8x A100 worker pool).
 *
 * Usage:
 *   K3_KUDA_FORCE_COMPILED=1 /bin/k3_rvk_check /path/to/ops_rv.kfatbin
 */
#include <kuda.h>
#include <ewoksys/kernel_tic.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static double now_ms(void)
{
	uint64_t ns = 0;
	if (kernel_tic_nsec(&ns) == 0)
		return (double)ns * 1e-6;
	uint32_t sec = 0;
	uint64_t usec = 0;
	kernel_tic(&sec, &usec);
	return (double)sec * 1e3 + (double)usec * 1e-3;
}

static uint16_t f32_to_f16_sw(float f)
{
	uint32_t x;
	memcpy(&x, &f, 4);
	uint32_t s = (x >> 16) & 0x8000u;
	int32_t e = (int32_t)((x >> 23) & 0xFFu) - 112;
	uint32_t m = x & 0x007FFFFFu;
	if (e <= 0) return (uint16_t)s;
	if (e >= 31) return (uint16_t)(s | 0x7C00u);
	return (uint16_t)(s | ((uint32_t)e << 10) | ((m + 0x1000u) >> 13));
}

static float f16_to_f32_sw(uint16_t h)
{
	uint32_t s = ((uint32_t)(h & 0x8000u)) << 16;
	uint32_t e = (h >> 10) & 0x1Fu;
	uint32_t m = h & 0x03FFu;
	uint32_t r = (e == 0) ? s : (s | ((e + 112u) << 23) | (m << 13));
	float f;
	memcpy(&f, &r, 4);
	return f;
}

#define CHECK(expr) do { \
	CUresult _r = (expr); \
	if (_r != KUDA_SUCCESS) { \
		printf("FAIL: %s -> %d\n", #expr, (int)_r); \
		return 1; \
	} \
} while (0)

static float max_err(const float *a, const float *b, int n)
{
	float mx = 0.0f;
	for (int i = 0; i < n; i++) {
		float d = fabsf(a[i] - b[i]);
		if (isnan(d) || d > mx)
			mx = d;
	}
	return mx;
}

static float rel_err(const float *a, const float *b, int n)
{
	float md = 0.0f, mr = 1e-6f;
	for (int i = 0; i < n; i++) {
		float d = fabsf(a[i] - b[i]);
		float r = fabsf(b[i]);
		if (isnan(d) || d > md) md = d;
		if (r > mr) mr = r;
	}
	return md / mr;
}

int main(int argc, char **argv)
{
	const char *path = (argc > 1) ? argv[1] : "/lib/kuda/ops_rv.kfatbin";
	setenv("K3_KUDA_FORCE_COMPILED", "1", 0);

	CHECK(kuInit(0));
	CUdevice dev = 0;
	CHECK(kuDeviceGet(&dev, 0));
	char dname[128] = {0};
	CHECK(kuDeviceGetName(dname, sizeof(dname), dev));
	printf("k3_rvk_check: device = %s\n", dname);

	CUcontext ctx = NULL;
	CHECK(kuCtxCreate(&ctx, 0, dev));

	CUmodule mod = NULL;
	printf("k3_rvk_check: loading %s\n", path);
	CHECK(kuModuleLoad(&mod, path));

	/* 1. vec_add (float4 fast path, multi-block across A100 pool) */
	{
		int n = 4096;
		size_t bytes = (size_t)n * sizeof(float);
		float *ha = (float *)malloc(bytes);
		float *hb = (float *)malloc(bytes);
		float *hc = (float *)malloc(bytes);
		float *ref = (float *)malloc(bytes);
		for (int i = 0; i < n; i++) {
			ha[i] = sinf((float)i * 0.13f);
			hb[i] = cosf((float)i * 0.07f);
			ref[i] = ha[i] + hb[i];
		}
		CUdeviceptr da, db, dc;
		CHECK(kuMemAlloc(&da, bytes));
		CHECK(kuMemAlloc(&db, bytes));
		CHECK(kuMemAlloc(&dc, bytes));
		CHECK(kuMemcpyHtoD(da, ha, bytes));
		CHECK(kuMemcpyHtoD(db, hb, bytes));
		CUfunction fn;
		CHECK(kuModuleGetFunction(&fn, mod, "vec_add"));
		void *args[4] = { &da, &db, &dc, &n };
		CHECK(kuLaunchKernel(fn, 16, 1, 1, 64, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(hc, dc, bytes));
		float e = max_err(hc, ref, n);
		printf("  %s: vec_add(4096, 16x64) max_err=%.3e\n", e < 1e-6f ? "OK" : "FAIL", e);
		kuMemFree(da); kuMemFree(db); kuMemFree(dc);
		free(ha); free(hb); free(hc); free(ref);
		if (e >= 1e-6f) return 1;
	}

	/* 2. silu_mul (exercises kuda_rv_rt_t expf across 8x A100 workers) */
	{
		int n = 1024;
		size_t bytes = (size_t)n * sizeof(float);
		float *ha = (float *)malloc(bytes);
		float *hb = (float *)malloc(bytes);
		float *hy = (float *)malloc(bytes);
		float *ref = (float *)malloc(bytes);
		for (int i = 0; i < n; i++) {
			ha[i] = ((float)(i % 37) - 18.0f) * 0.15f;
			hb[i] = ((float)(i % 23) - 11.0f) * 0.2f;
			ref[i] = (ha[i] / (1.0f + expf(-ha[i]))) * hb[i];
		}
		CUdeviceptr da, db, dy;
		CHECK(kuMemAlloc(&da, bytes));
		CHECK(kuMemAlloc(&db, bytes));
		CHECK(kuMemAlloc(&dy, bytes));
		CHECK(kuMemcpyHtoD(da, ha, bytes));
		CHECK(kuMemcpyHtoD(db, hb, bytes));
		CUfunction fn;
		CHECK(kuModuleGetFunction(&fn, mod, "silu_mul"));
		void *args[4] = { &da, &db, &dy, &n };
		CHECK(kuLaunchKernel(fn, 8, 1, 1, 128, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(hy, dy, bytes));
		float e = max_err(hy, ref, n);
		printf("  %s: silu_mul(1024, 8x128) max_err=%.3e\n", e < 1e-5f ? "OK" : "FAIL", e);
		kuMemFree(da); kuMemFree(db); kuMemFree(dy);
		free(ha); free(hb); free(hy); free(ref);
		if (e >= 1e-5f) return 1;
	}

	/* 3. gemm (exercises 7-param pack + NULL pointer check) */
	{
		int M = 16, N = 16, K = 32;
		float *A = (float *)malloc((size_t)M * K * 4);
		float *B = (float *)malloc((size_t)K * N * 4);
		float *C = (float *)malloc((size_t)M * N * 4);
		float *ref = (float *)malloc((size_t)M * N * 4);
		for (int i = 0; i < M * K; i++) A[i] = sinf((float)i * 0.1f) * 0.5f;
		for (int i = 0; i < K * N; i++) B[i] = cosf((float)i * 0.08f) * 0.5f;
		for (int r = 0; r < M; r++)
			for (int c = 0; c < N; c++) {
				float s = 0.0f;
				for (int k = 0; k < K; k++) s += A[r * K + k] * B[k * N + c];
				ref[r * N + c] = s;
			}
		CUdeviceptr dA, dB, dC, dBias = 0;
		CHECK(kuMemAlloc(&dA, (size_t)M * K * 4));
		CHECK(kuMemAlloc(&dB, (size_t)K * N * 4));
		CHECK(kuMemAlloc(&dC, (size_t)M * N * 4));
		CHECK(kuMemcpyHtoD(dA, A, (size_t)M * K * 4));
		CHECK(kuMemcpyHtoD(dB, B, (size_t)K * N * 4));
		CUfunction fn;
		CHECK(kuModuleGetFunction(&fn, mod, "gemm"));
		void *args[7] = { &dA, &dB, &dBias, &dC, &M, &N, &K };
		CHECK(kuLaunchKernel(fn, 4, 1, 1, 64, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(C, dC, (size_t)M * N * 4));
		float e = max_err(C, ref, M * N);
		printf("  %s: gemm(16x16x32, NULL bias) max_err=%.3e\n", e < 1e-5f ? "OK" : "FAIL", e);
		kuMemFree(dA); kuMemFree(dB); kuMemFree(dC);
		free(A); free(B); free(C); free(ref);
		if (e >= 1e-5f) return 1;
	}

	/* 4. rmsnorm (M1: __shfl_down_sync + __syncthreads + __shared__, multi-row across A100 pool) */
	{
		int rows = 16, cols = 256;
		float eps = 1e-5f;
		size_t xbytes = (size_t)rows * cols * sizeof(float);
		size_t wbytes = (size_t)cols * sizeof(float);
		float *hx = (float *)malloc(xbytes);
		float *hw = (float *)malloc(wbytes);
		float *hy = (float *)malloc(xbytes);
		float *ref = (float *)malloc(xbytes);
		for (int i = 0; i < cols; i++) hw[i] = 0.5f + 0.5f * cosf((float)i * 0.11f);
		for (int r = 0; r < rows; r++) {
			float ss = 0.0f;
			for (int c = 0; c < cols; c++) {
				float v = sinf((float)(r * 13 + c) * 0.09f);
				hx[r * cols + c] = v;
				ss += v * v;
			}
			float inv = 1.0f / sqrtf(ss / (float)cols + eps);
			for (int c = 0; c < cols; c++)
				ref[r * cols + c] = hx[r * cols + c] * inv * hw[c];
		}
		CUdeviceptr dx, dw, dy;
		CHECK(kuMemAlloc(&dx, xbytes));
		CHECK(kuMemAlloc(&dw, wbytes));
		CHECK(kuMemAlloc(&dy, xbytes));
		CHECK(kuMemcpyHtoD(dx, hx, xbytes));
		CHECK(kuMemcpyHtoD(dw, hw, wbytes));
		CUfunction fn;
		CHECK(kuModuleGetFunction(&fn, mod, "rmsnorm"));
		void *args[6] = { &dx, &dw, &dy, &rows, &cols, &eps };
		CHECK(kuLaunchKernel(fn, (unsigned)rows, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(hy, dy, xbytes));
		float e = max_err(hy, ref, rows * cols);
		printf("  %s: rmsnorm(16x256, M1 shfl+barrier) max_err=%.3e\n", e < 1e-5f ? "OK" : "FAIL", e);
		kuMemFree(dx); kuMemFree(dw); kuMemFree(dy);
		free(hx); free(hw); free(hy); free(ref);
		if (e >= 1e-5f) return 1;
	}

	/* 5. softmax (M1: max + sum dual reduction + __shared__) */
	{
		int rows = 16, cols = 256;
		size_t bytes = (size_t)rows * cols * sizeof(float);
		float *hx = (float *)malloc(bytes);
		float *hy = (float *)malloc(bytes);
		float *ref = (float *)malloc(bytes);
		for (int r = 0; r < rows; r++) {
			float mx = -1e30f;
			for (int c = 0; c < cols; c++) {
				float v = sinf((float)(r * 7 + c) * 0.13f) * 3.0f;
				hx[r * cols + c] = v;
				if (v > mx) mx = v;
			}
			float s = 0.0f;
			for (int c = 0; c < cols; c++) {
				ref[r * cols + c] = expf(hx[r * cols + c] - mx);
				s += ref[r * cols + c];
			}
			for (int c = 0; c < cols; c++)
				ref[r * cols + c] /= s;
		}
		CUdeviceptr dx, dy;
		CHECK(kuMemAlloc(&dx, bytes));
		CHECK(kuMemAlloc(&dy, bytes));
		CHECK(kuMemcpyHtoD(dx, hx, bytes));
		CUfunction fn;
		CHECK(kuModuleGetFunction(&fn, mod, "softmax"));
		void *args[4] = { &dx, &dy, &rows, &cols };
		CHECK(kuLaunchKernel(fn, (unsigned)rows, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(hy, dy, bytes));
		float e = max_err(hy, ref, rows * cols);
		printf("  %s: softmax(16x256, M1 shfl+barrier) max_err=%.3e\n", e < 1e-5f ? "OK" : "FAIL", e);
		kuMemFree(dx); kuMemFree(dy);
		free(hx); free(hy); free(ref);
		if (e >= 1e-5f) return 1;
	}

	/* 6. argmax_f32 (M1: 1024-thread loop barrier + __shared__) */
	{
		int n = 4103, expect = 2719, got = -1;
		size_t bytes = (size_t)n * sizeof(float);
		float *hx = (float *)malloc(bytes);
		for (int i = 0; i < n; i++) hx[i] = sinf((float)i * 0.03f);
		hx[expect] = 9.5f;
		CUdeviceptr dx, dout;
		CHECK(kuMemAlloc(&dx, bytes));
		CHECK(kuMemAlloc(&dout, sizeof(int)));
		CHECK(kuMemcpyHtoD(dx, hx, bytes));
		CUfunction fn;
		CHECK(kuModuleGetFunction(&fn, mod, "argmax_f32"));
		void *args[3] = { &dx, &n, &dout };
		CHECK(kuLaunchKernel(fn, 1, 1, 1, 1024, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(&got, dout, sizeof(int)));
		printf("  %s: argmax_f32(n=%d, 1024-thr) got=%d expect=%d\n",
		       got == expect ? "OK" : "FAIL", n, got, expect);
		kuMemFree(dx); kuMemFree(dout);
		free(hx);
		if (got != expect) return 1;
	}

	/* 7. attention_decode_gqa3 (M1: G=4 switch + double-buffered __shfl_xor_sync + __syncthreads) */
	{
		int heads = 8, kv_heads = 2, hd = 64, plen = 37, maxpos = 64;
		float scale = 1.0f / sqrtf((float)hd);
		size_t qbytes = (size_t)heads * hd * sizeof(float);
		size_t kvbytes = (size_t)plen * kv_heads * hd * sizeof(float);
		float *hq = (float *)malloc(qbytes);
		float *hK = (float *)malloc(kvbytes);
		float *hV = (float *)malloc(kvbytes);
		float *ho = (float *)malloc(qbytes);
		float *ref = (float *)malloc(qbytes);
		for (int i = 0; i < heads * hd; i++) hq[i] = sinf((float)i * 0.13f) * 0.5f;
		for (int i = 0; i < plen * kv_heads * hd; i++) {
			hK[i] = cosf((float)i * 0.07f) * 0.4f;
			hV[i] = sinf((float)i * 0.05f) * 0.4f;
		}
		int g = heads / kv_heads;
		for (int h = 0; h < heads; h++) {
			int kh = h / g;
			float sc[64], mx = -1e30f;
			for (int p = 0; p < plen; p++) {
				float d = 0.0f;
				for (int j = 0; j < hd; j++)
					d += hq[h * hd + j] * hK[(p * kv_heads + kh) * hd + j];
				sc[p] = d * scale;
				if (sc[p] > mx) mx = sc[p];
			}
			float s = 0.0f;
			for (int p = 0; p < plen; p++) { sc[p] = expf(sc[p] - mx); s += sc[p]; }
			for (int j = 0; j < hd; j++) {
				float a = 0.0f;
				for (int p = 0; p < plen; p++)
					a += (sc[p] / s) * hV[(p * kv_heads + kh) * hd + j];
				ref[h * hd + j] = a;
			}
		}
		CUdeviceptr dq, dK, dV, dout;
		CHECK(kuMemAlloc(&dq, qbytes));
		CHECK(kuMemAlloc(&dK, kvbytes));
		CHECK(kuMemAlloc(&dV, kvbytes));
		CHECK(kuMemAlloc(&dout, qbytes));
		CHECK(kuMemcpyHtoD(dq, hq, qbytes));
		CHECK(kuMemcpyHtoD(dK, hK, kvbytes));
		CHECK(kuMemcpyHtoD(dV, hV, kvbytes));
		CUfunction fn;
		CHECK(kuModuleGetFunction(&fn, mod, "attention_decode_gqa3"));
		void *args[10] = { &dq, &dK, &dV, &dout, &heads, &kv_heads, &hd, &plen, &maxpos, &scale };
		CHECK(kuLaunchKernel(fn, (unsigned)kv_heads, 1, 1, 128, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(ho, dout, qbytes));
		float e = max_err(ho, ref, heads * hd);
		printf("  %s: attention_decode_gqa3(8/2x64, plen=%d, switch+shfl_xor) max_err=%.3e\n",
		       e < 1e-5f ? "OK" : "FAIL", plen, e);
		kuMemFree(dq); kuMemFree(dK); kuMemFree(dV); kuMemFree(dout);
		free(hq); free(hK); free(hV); free(ho); free(ref);
		if (e >= 1e-5f) return 1;
	}

	/* 7b. layernorm(16x256) correctness */
	{
		int rows = 16, cols = 256;
		float eps = 1e-5f;
		size_t xbytes = (size_t)rows * (size_t)cols * sizeof(float);
		size_t wbytes = (size_t)cols * sizeof(float);
		float *hx = (float *)malloc(xbytes), *hg = (float *)malloc(wbytes), *hb = (float *)malloc(wbytes);
		float *hy = (float *)malloc(xbytes), *ref = (float *)malloc(xbytes);
		for (int i = 0; i < rows * cols; i++) hx[i] = sinf((float)i * 0.09f) * 1.5f;
		for (int j = 0; j < cols; j++) { hg[j] = 0.8f + 0.3f * cosf((float)j * 0.05f); hb[j] = 0.1f * sinf((float)j); }
		for (int r = 0; r < rows; r++) {
			float mean = 0.0f;
			for (int j = 0; j < cols; j++) mean += hx[r * cols + j];
			mean /= (float)cols;
			float var = 0.0f;
			for (int j = 0; j < cols; j++) { float d = hx[r * cols + j] - mean; var += d * d; }
			float inv = 1.0f / sqrtf(var / (float)cols + eps);
			for (int j = 0; j < cols; j++) ref[r * cols + j] = (hx[r * cols + j] - mean) * inv * hg[j] + hb[j];
		}
		CUdeviceptr dx, dg, db, dy;
		CHECK(kuMemAlloc(&dx, xbytes)); CHECK(kuMemAlloc(&dg, wbytes));
		CHECK(kuMemAlloc(&db, wbytes)); CHECK(kuMemAlloc(&dy, xbytes));
		CHECK(kuMemcpyHtoD(dx, hx, xbytes)); CHECK(kuMemcpyHtoD(dg, hg, wbytes)); CHECK(kuMemcpyHtoD(db, hb, wbytes));
		CUfunction fn; CHECK(kuModuleGetFunction(&fn, mod, "layernorm"));
		void *args[7] = { &dx, &dg, &db, &dy, &rows, &cols, &eps };
		CHECK(kuLaunchKernel(fn, (unsigned)rows, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(hy, dy, xbytes));
		float e = max_err(hy, ref, rows * cols);
		printf("  %s: layernorm(16x256, SPMD) max_err=%.3e\n", e < 1e-5f ? "OK" : "FAIL", e);
		kuMemFree(dx); kuMemFree(dg); kuMemFree(db); kuMemFree(dy);
		free(hx); free(hg); free(hb); free(hy); free(ref);
		if (e >= 1e-5f) return 1;
	}

	/* 7c. gemv(37x128, warp-stride SPMD + RVV dot) correctness */
	{
		int M = 37, K = 128;
		size_t wbytes = (size_t)M * (size_t)K * sizeof(float);
		size_t xbytes = (size_t)K * sizeof(float);
		size_t ybytes = (size_t)M * sizeof(float);
		float *hW = (float *)malloc(wbytes), *hx = (float *)malloc(xbytes);
		float *hy = (float *)malloc(ybytes), *ref = (float *)malloc(ybytes);
		for (int i = 0; i < M * K; i++) hW[i] = sinf((float)i * 0.03f) * 0.5f;
		for (int k = 0; k < K; k++) hx[k] = cosf((float)k * 0.07f);
		for (int r = 0; r < M; r++) {
			float s = 0.0f;
			for (int k = 0; k < K; k++) s += hW[r * K + k] * hx[k];
			ref[r] = s;
		}
		CUdeviceptr dW, dx, dy;
		CHECK(kuMemAlloc(&dW, wbytes)); CHECK(kuMemAlloc(&dx, xbytes)); CHECK(kuMemAlloc(&dy, ybytes));
		CHECK(kuMemcpyHtoD(dW, hW, wbytes)); CHECK(kuMemcpyHtoD(dx, hx, xbytes));
		CUfunction fn; CHECK(kuModuleGetFunction(&fn, mod, "gemv"));
		CUdeviceptr dnull = 0;
		void *args[6] = { &dW, &dx, &dnull, &dy, &M, &K };
		CHECK(kuLaunchKernel(fn, 10, 1, 1, 128, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(hy, dy, ybytes));
		float e = max_err(hy, ref, M);
		printf("  %s: gemv(37x128, warp-stride SPMD) max_err=%.3e\n", e < 1e-4f ? "OK" : "FAIL", e);
		kuMemFree(dW); kuMemFree(dx); kuMemFree(dy);
		free(hW); free(hx); free(hy); free(ref);
		if (e >= 1e-4f) return 1;
	}

	/* 7d. attention_decode_gqa(8/2x64, plen=37, SPMD + group-stride V) correctness */
	{
		int heads = 8, kv_heads = 2, hd = 64, plen = 37, maxpos = 64;
		float scale = 1.0f / sqrtf((float)hd);
		size_t qbytes = (size_t)heads * (size_t)hd * sizeof(float);
		size_t kvbytes = (size_t)maxpos * (size_t)kv_heads * (size_t)hd * sizeof(float);
		float *hq = (float *)malloc(qbytes), *hK = (float *)malloc(kvbytes), *hV = (float *)malloc(kvbytes);
		float *ho = (float *)malloc(qbytes), *ref = (float *)malloc(qbytes);
		for (int i = 0; i < heads * hd; i++) hq[i] = sinf((float)i * 0.13f) * 0.4f;
		for (int i = 0; i < maxpos * kv_heads * hd; i++) {
			hK[i] = cosf((float)i * 0.05f) * 0.35f;
			hV[i] = sinf((float)i * 0.09f) * 0.5f;
		}
		for (int h = 0; h < heads; h++) {
			int kh = (h * kv_heads) / heads;
			float sc[64], mx = -1e30f;
			for (int p = 0; p < plen; p++) {
				float d = 0.0f;
				for (int j = 0; j < hd; j++) d += hq[h * hd + j] * hK[(p * kv_heads + kh) * hd + j];
				sc[p] = d * scale;
				if (sc[p] > mx) mx = sc[p];
			}
			float s = 0.0f;
			for (int p = 0; p < plen; p++) { sc[p] = expf(sc[p] - mx); s += sc[p]; }
			for (int j = 0; j < hd; j++) {
				float a = 0.0f;
				for (int p = 0; p < plen; p++) a += (sc[p] / s) * hV[(p * kv_heads + kh) * hd + j];
				ref[h * hd + j] = a;
			}
		}
		CUdeviceptr dq, dK, dV, dout;
		CHECK(kuMemAlloc(&dq, qbytes)); CHECK(kuMemAlloc(&dK, kvbytes));
		CHECK(kuMemAlloc(&dV, kvbytes)); CHECK(kuMemAlloc(&dout, qbytes));
		CHECK(kuMemcpyHtoD(dq, hq, qbytes)); CHECK(kuMemcpyHtoD(dK, hK, kvbytes)); CHECK(kuMemcpyHtoD(dV, hV, kvbytes));
		CUfunction fn; CHECK(kuModuleGetFunction(&fn, mod, "attention_decode_gqa"));
		void *args[10] = { &dq, &dK, &dV, &dout, &heads, &kv_heads, &hd, &plen, &maxpos, &scale };
		CHECK(kuLaunchKernel(fn, (unsigned)heads, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(ho, dout, qbytes));
		float e = max_err(ho, ref, heads * hd);
		printf("  %s: attention_decode_gqa(8/2x64, plen=%d, SPMD) max_err=%.3e\n", e < 1e-5f ? "OK" : "FAIL", plen, e);
		kuMemFree(dq); kuMemFree(dK); kuMemFree(dV); kuMemFree(dout);
		free(hq); free(hK); free(hV); free(ho); free(ref);
		if (e >= 1e-5f) return 1;
	}

	/* 7d. q4_0_gemv numerical verification (293x256, exercises 32-row IME2 on all 8 cores + tail) */
	{
		CUfunction fn;
		if (kuModuleGetFunction(&fn, mod, "q4_0_gemv") == KUDA_SUCCESS) {
			int N = 293, K = 256, nb = K / 32;
			size_t wb = (size_t)N * (size_t)nb * 18u;
			uint8_t *hW = (uint8_t *)malloc(wb);
			float *hx = (float *)malloc((size_t)K * sizeof(float));
			float *hy = (float *)malloc((size_t)N * sizeof(float));
			float *ref = (float *)malloc((size_t)N * sizeof(float));
			for (int i = 0; i < K; i++) hx[i] = sinf((float)i * 0.13f) * 0.7f;
			for (int r = 0; r < N; r++) {
				float acc = 0.0f;
				for (int b = 0; b < nb; b++) {
					uint8_t *blk = hW + ((size_t)r * (size_t)nb + (size_t)b) * 18u;
					uint16_t d16 = f32_to_f16_sw(0.05f + 0.02f * (float)((r + b) % 7));
					blk[0] = (uint8_t)(d16 & 0xffu);
					blk[1] = (uint8_t)(d16 >> 8);
					float d = f16_to_f32_sw(d16);
					for (int l = 0; l < 16; l++) {
						uint8_t lo = (uint8_t)((r * 5 + b * 3 + l * 7) & 15);
						uint8_t hi = (uint8_t)((r * 3 + b * 7 + l * 11 + 5) & 15);
						blk[2 + l] = (uint8_t)(lo | (hi << 4));
						acc += d * (float)((int)lo - 8) * hx[b * 32 + l];
						acc += d * (float)((int)hi - 8) * hx[b * 32 + l + 16];
					}
				}
				ref[r] = acc;
			}
			CUdeviceptr dW, dx, dy;
			CHECK(kuMemAlloc(&dW, wb));
			CHECK(kuMemAlloc(&dx, (size_t)K * sizeof(float)));
			CHECK(kuMemAlloc(&dy, (size_t)N * sizeof(float)));
			CHECK(kuMemcpyHtoD(dW, hW, wb));
			CHECK(kuMemcpyHtoD(dx, hx, (size_t)K * sizeof(float)));
			void *args[5] = { &dW, &dx, &dy, &N, &K };
			CHECK(kuLaunchKernel(fn, 8, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
			CHECK(kuCtxSynchronize());
			CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * sizeof(float)));
			float e = max_err(hy, ref, N);
			float rmax = 0.0f;
			for (int r = 0; r < N; r++) if (fabsf(ref[r]) > rmax) rmax = fabsf(ref[r]);
			float rel = rmax > 0.0f ? e / rmax : e;
			printf("  %s: q4_0_gemv(%dx%d) max_err=%.3e rel=%.3e\n",
			       rel < 2e-2f ? "OK" : "FAIL", N, K, e, rel);
			kuMemFree(dW); kuMemFree(dx); kuMemFree(dy);
			free(hW); free(hx); free(hy); free(ref);
			if (rel >= 2e-2f) return 1;
		}
	}

	/* 7e. q8_0_gemv & q6k_gemv numerical verification (293 rows, exercises 32-row i8 IME2 + tail) */
	{
		CUfunction fn;
		if (kuModuleGetFunction(&fn, mod, "q8_0_gemv") == KUDA_SUCCESS) {
			int N = 293, K = 256, nb = K / 32;
			size_t wb = (size_t)N * (size_t)nb * 34u;
			uint8_t *hW = (uint8_t *)malloc(wb);
			float *hx = (float *)malloc((size_t)K * sizeof(float));
			float *hy = (float *)malloc((size_t)N * sizeof(float));
			float *ref = (float *)malloc((size_t)N * sizeof(float));
			for (int i = 0; i < K; i++) hx[i] = sinf((float)i * 0.11f) * 0.6f;
			for (int r = 0; r < N; r++) {
				float acc = 0.0f;
				for (int b = 0; b < nb; b++) {
					uint8_t *blk = hW + ((size_t)r * (size_t)nb + (size_t)b) * 34u;
					uint16_t d16 = f32_to_f16_sw(0.02f + 0.01f * (float)((r + b) % 5));
					blk[0] = (uint8_t)(d16 & 0xffu);
					blk[1] = (uint8_t)(d16 >> 8);
					float d = f16_to_f32_sw(d16);
					for (int l = 0; l < 32; l++) {
						int8_t q = (int8_t)(((r * 7 + b * 13 + l * 17) % 199) - 99);
						((int8_t *)(blk + 2))[l] = q;
						acc += d * (float)q * hx[b * 32 + l];
					}
				}
				ref[r] = acc;
			}
			CUdeviceptr dW, dx, dy;
			CHECK(kuMemAlloc(&dW, wb));
			CHECK(kuMemAlloc(&dx, (size_t)K * sizeof(float)));
			CHECK(kuMemAlloc(&dy, (size_t)N * sizeof(float)));
			CHECK(kuMemcpyHtoD(dW, hW, wb));
			CHECK(kuMemcpyHtoD(dx, hx, (size_t)K * sizeof(float)));
			void *args[5] = { &dW, &dx, &dy, &N, &K };
			CHECK(kuLaunchKernel(fn, 8, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
			CHECK(kuCtxSynchronize());
			CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * sizeof(float)));
			float e = max_err(hy, ref, N), rmax = 0.0f;
			for (int r = 0; r < N; r++) if (fabsf(ref[r]) > rmax) rmax = fabsf(ref[r]);
			float rel = rmax > 0.0f ? e / rmax : e;
			printf("  %s: q8_0_gemv(%dx%d) max_err=%.3e rel=%.3e\n",
			       rel < 2e-2f ? "OK" : "FAIL", N, K, e, rel);
			kuMemFree(dW); kuMemFree(dx); kuMemFree(dy);
			free(hW); free(hx); free(hy); free(ref);
			if (rel >= 2e-2f) return 1;
		}
		if (kuModuleGetFunction(&fn, mod, "q6k_gemv") == KUDA_SUCCESS) {
			int N = 293, K = 512, nb = K / 256;
			size_t wb = (size_t)N * (size_t)nb * 210u;
			uint8_t *hW = (uint8_t *)malloc(wb);
			float *hx = (float *)malloc((size_t)K * sizeof(float));
			float *hy = (float *)malloc((size_t)N * sizeof(float));
			float *ref = (float *)malloc((size_t)N * sizeof(float));
			for (int i = 0; i < K; i++) hx[i] = cosf((float)i * 0.09f) * 0.8f;
			for (int r = 0; r < N; r++) {
				float acc = 0.0f;
				for (int b = 0; b < nb; b++) {
					uint8_t *blk = hW + ((size_t)r * (size_t)nb + (size_t)b) * 210u;
					for (int i = 0; i < 192; i++) blk[i] = (uint8_t)((r * 13 + b * 29 + i * 37) & 0xffu);
					for (int i = 0; i < 16; i++) ((int8_t *)(blk + 192))[i] = (int8_t)(((r * 5 + b * 3 + i * 11) % 31) - 15);
					uint16_t d16 = f32_to_f16_sw(0.01f + 0.005f * (float)((r + b) % 5));
					blk[208] = (uint8_t)(d16 & 0xffu);
					blk[209] = (uint8_t)(d16 >> 8);
					float d = f16_to_f32_sw(d16);
					for (int n = 0; n < 256; n += 128) {
						const uint8_t *ql = blk + n / 2;
						const uint8_t *qh = blk + 128 + n / 4;
						const int8_t *sc = (const int8_t *)(blk + 192) + n / 16;
						for (int is = 0; is < 2; is++) {
							const uint8_t *ql0 = ql + is * 16, *ql1 = ql0 + 32, *qhp = qh + is * 16;
							const float *x0 = hx + b * 256 + n + is * 16;
							for (int l = 0; l < 16; l++) {
								uint8_t b0 = ql0[l], b1 = ql1[l], bh = qhp[l];
								int q0 = ((int)(b0 & 0xFu) | (((int)(bh)      & 3) << 4)) - 32;
								int q1 = ((int)(b1 & 0xFu) | (((int)(bh >> 2) & 3) << 4)) - 32;
								int q2 = ((int)(b0 >> 4)   | (((int)(bh >> 4) & 3) << 4)) - 32;
								int q3 = ((int)(b1 >> 4)   | (((int)(bh >> 6) & 3) << 4)) - 32;
								acc += d * (float)sc[is]     * (float)q0 * x0[l];
								acc += d * (float)sc[is + 2] * (float)q1 * x0[l + 32];
								acc += d * (float)sc[is + 4] * (float)q2 * x0[l + 64];
								acc += d * (float)sc[is + 6] * (float)q3 * x0[l + 96];
							}
						}
					}
				}
				ref[r] = acc;
			}
			CUdeviceptr dW, dx, dy;
			CHECK(kuMemAlloc(&dW, wb));
			CHECK(kuMemAlloc(&dx, (size_t)K * sizeof(float)));
			CHECK(kuMemAlloc(&dy, (size_t)N * sizeof(float)));
			CHECK(kuMemcpyHtoD(dW, hW, wb));
			CHECK(kuMemcpyHtoD(dx, hx, (size_t)K * sizeof(float)));
			void *args[5] = { &dW, &dx, &dy, &N, &K };
			CHECK(kuLaunchKernel(fn, 8, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
			CHECK(kuCtxSynchronize());
			CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * sizeof(float)));
			float e = max_err(hy, ref, N), rmax = 0.0f;
			for (int r = 0; r < N; r++) if (fabsf(ref[r]) > rmax) rmax = fabsf(ref[r]);
			float rel = rmax > 0.0f ? e / rmax : e;
			printf("  %s: q6k_gemv(%dx%d) max_err=%.3e rel=%.3e\n",
			       rel < 2e-2f ? "OK" : "FAIL", N, K, e, rel);
			kuMemFree(dW); kuMemFree(dx); kuMemFree(dy);
			free(hW); free(hx); free(hy); free(ref);
			if (rel >= 2e-2f) return 1;
		}
		/* 7d. q4k_gemv(293x512) affine IME2 i4 accuracy check */
		{
			CUfunction fn;
			CHECK(kuModuleGetFunction(&fn, mod, "q4k_gemv"));
			int N = 293, K = 512, nb = K / 256;
			size_t rb = (size_t)nb * 144u, wb = (size_t)N * rb;
			uint8_t *hW = (uint8_t *)malloc(wb);
			float *hx = (float *)malloc((size_t)K * sizeof(float));
			float *hy = (float *)malloc((size_t)N * sizeof(float));
			float *ref = (float *)malloc((size_t)N * sizeof(float));
			for (int i = 0; i < K; i++) hx[i] = sinf((float)i * 0.033f) + 0.4f * cosf((float)i * 0.11f);
			uint32_t rng = 0x51a7c0deu;
			for (int r = 0; r < N; r++) {
				float acc = 0.0f;
				for (int b = 0; b < nb; b++) {
					uint8_t *blk = hW + (size_t)r * rb + (size_t)b * 144u;
					uint16_t dh = f32_to_f16_sw(0.02f + 0.004f * (float)((r + b) & 7));
					uint16_t dmh = f32_to_f16_sw(0.015f + 0.003f * (float)((r * 3 + b) & 7));
					blk[0] = (uint8_t)(dh & 0xFF); blk[1] = (uint8_t)(dh >> 8);
					blk[2] = (uint8_t)(dmh & 0xFF); blk[3] = (uint8_t)(dmh >> 8);
					for (int i = 0; i < 12; i++) {
						rng = rng * 1664525u + 1013904223u;
						blk[4 + i] = (uint8_t)((rng >> 16) & 0x3Fu);
					}
					for (int i = 0; i < 128; i++) {
						rng = rng * 1664525u + 1013904223u;
						blk[16 + i] = (uint8_t)((rng >> 16) & 0xFFu);
					}
					float d = f16_to_f32_sw(dh), dmin = f16_to_f32_sw(dmh);
					const uint8_t *sc = blk + 4, *qs = blk + 16;
					for (int p = 0; p < 4; p++) {
						for (int sub = 0; sub < 2; sub++) {
							int j = 2 * p + sub;
							uint32_t su = (j < 4) ? ((uint32_t)sc[j] & 63u) : (((uint32_t)sc[j + 4] & 0xFu) | (((uint32_t)sc[j - 4] >> 6) << 4));
							uint32_t mu = (j < 4) ? ((uint32_t)sc[j + 4] & 63u) : (((uint32_t)sc[j + 4] >> 4) | (((uint32_t)sc[j] >> 6) << 4));
							float ds = d * (float)su, dm = dmin * (float)mu;
							const uint8_t *qp = qs + p * 32;
							const float *xp = hx + b * 256 + p * 64 + sub * 32;
							for (int l = 0; l < 32; l++) {
								uint8_t qv = sub ? (qp[l] >> 4) : (qp[l] & 0xFu);
								acc += (ds * (float)qv - dm) * xp[l];
							}
						}
					}
				}
				ref[r] = acc;
			}
			CUdeviceptr dW, dx, dy;
			CHECK(kuMemAlloc(&dW, wb));
			CHECK(kuMemAlloc(&dx, (size_t)K * sizeof(float)));
			CHECK(kuMemAlloc(&dy, (size_t)N * sizeof(float)));
			CHECK(kuMemcpyHtoD(dW, hW, wb));
			CHECK(kuMemcpyHtoD(dx, hx, (size_t)K * sizeof(float)));
			void *args[5] = { &dW, &dx, &dy, &N, &K };
			CHECK(kuLaunchKernel(fn, 8, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
			CHECK(kuCtxSynchronize());
			CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * sizeof(float)));
			float e = max_err(hy, ref, N), rmax = 1.0f;
			for (int r = 0; r < N; r++) if (fabsf(ref[r]) > rmax) rmax = fabsf(ref[r]);
			float rel = e / rmax;
			printf("  %s: q4k_gemv(%dx%d) max_err=%.3e rel=%.3e\n",
			       rel < 2e-2f ? "OK" : "FAIL", N, K, e, rel);
			kuMemFree(dW); kuMemFree(dx); kuMemFree(dy);
			free(hW); free(hx); free(hy); free(ref);
			if (rel >= 2e-2f) return 1;
		}
	}

	/* 8. Comprehensive micro-benchmark (memory bandwidth GB/s & compute GFLOP/s) */
	{
		const int iters = 20;
		int n = 524288;
		size_t bytes = (size_t)n * sizeof(float);
		float *hx = (float *)malloc(bytes);
		for (int i = 0; i < n; i++) hx[i] = sinf((float)i * 0.01f);
		CUdeviceptr da, db, dc, dy;
		CHECK(kuMemAlloc(&da, bytes));
		CHECK(kuMemAlloc(&db, bytes));
		CHECK(kuMemAlloc(&dc, bytes));
		CHECK(kuMemAlloc(&dy, bytes));
		CHECK(kuMemcpyHtoD(da, hx, bytes));
		CHECK(kuMemcpyHtoD(db, hx, bytes));
		CHECK(kuMemcpyHtoD(dc, hx, bytes));

		CUfunction f_add, f_silu, f_gelu, f_rms, f_ln, f_sm, f_arg, f_gemm, f_gemv, f_attn, f_gqa;
		CHECK(kuModuleGetFunction(&f_add, mod, "vec_add"));
		CHECK(kuModuleGetFunction(&f_silu, mod, "silu_mul"));
		CHECK(kuModuleGetFunction(&f_gelu, mod, "gelu"));
		CHECK(kuModuleGetFunction(&f_rms, mod, "rmsnorm"));
		CHECK(kuModuleGetFunction(&f_ln, mod, "layernorm"));
		CHECK(kuModuleGetFunction(&f_sm, mod, "softmax"));
		CHECK(kuModuleGetFunction(&f_arg, mod, "argmax_f32"));
		CHECK(kuModuleGetFunction(&f_gemm, mod, "gemm"));
		CHECK(kuModuleGetFunction(&f_gemv, mod, "gemv"));
		CHECK(kuModuleGetFunction(&f_attn, mod, "attention_decode"));
		CHECK(kuModuleGetFunction(&f_gqa, mod, "attention_decode_gqa"));

		printf("  --- BENCH (%d iters, FORCE_COMPILED=%s) ---\n",
		       iters, getenv("K3_KUDA_FORCE_COMPILED") ? getenv("K3_KUDA_FORCE_COMPILED") : "1");

		void *a_add[4] = { &da, &db, &dy, &n };
		for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(f_add, (unsigned)(n / 1024), 1, 1, 256, 1, 1, 0, NULL, a_add, NULL));
		double t0 = now_ms();
		for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(f_add, (unsigned)(n / 1024), 1, 1, 256, 1, 1, 0, NULL, a_add, NULL));
		double ms_add = (now_ms() - t0) / iters;
		printf("  BENCH vec_add(512K)                 : %7.3f ms  (%5.2f GB/s)\n", ms_add, (3.0 * (double)bytes / 1e6) / ms_add);

		void *a_silu[4] = { &da, &db, &dy, &n };
		for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(f_silu, (unsigned)(n / 256), 1, 1, 256, 1, 1, 0, NULL, a_silu, NULL));
		t0 = now_ms();
		for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(f_silu, (unsigned)(n / 256), 1, 1, 256, 1, 1, 0, NULL, a_silu, NULL));
		double ms_silu = (now_ms() - t0) / iters;
		printf("  BENCH silu_mul(512K)                : %7.3f ms  (%5.2f GB/s)\n", ms_silu, (3.0 * (double)bytes / 1e6) / ms_silu);

		void *a_gelu[2] = { &dy, &n };
		for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(f_gelu, (unsigned)(n / 256), 1, 1, 256, 1, 1, 0, NULL, a_gelu, NULL));
		t0 = now_ms();
		for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(f_gelu, (unsigned)(n / 256), 1, 1, 256, 1, 1, 0, NULL, a_gelu, NULL));
		double ms_gelu = (now_ms() - t0) / iters;
		printf("  BENCH gelu(512K)                    : %7.3f ms  (%5.2f GB/s)\n", ms_gelu, (2.0 * (double)bytes / 1e6) / ms_gelu);

		int rows = 256, cols = 2048;
		float eps = 1e-5f;
		void *a_rms[6] = { &da, &db, &dy, &rows, &cols, &eps };
		for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(f_rms, (unsigned)rows, 1, 1, 256, 1, 1, 0, NULL, a_rms, NULL));
		t0 = now_ms();
		for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(f_rms, (unsigned)rows, 1, 1, 256, 1, 1, 0, NULL, a_rms, NULL));
		double ms_rms = (now_ms() - t0) / iters;
		printf("  BENCH rmsnorm(256x2048)             : %7.3f ms  (%5.2f GB/s)\n", ms_rms, (2.0 * (double)bytes / 1e6) / ms_rms);

		void *a_ln[7] = { &da, &db, &dc, &dy, &rows, &cols, &eps };
		for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(f_ln, (unsigned)rows, 1, 1, 256, 1, 1, 0, NULL, a_ln, NULL));
		t0 = now_ms();
		for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(f_ln, (unsigned)rows, 1, 1, 256, 1, 1, 0, NULL, a_ln, NULL));
		double ms_ln = (now_ms() - t0) / iters;
		printf("  BENCH layernorm(256x2048)           : %7.3f ms  (%5.2f GB/s)\n", ms_ln, (2.0 * (double)bytes / 1e6) / ms_ln);

		void *a_sm[4] = { &da, &dy, &rows, &cols };
		for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(f_sm, (unsigned)rows, 1, 1, 256, 1, 1, 0, NULL, a_sm, NULL));
		t0 = now_ms();
		for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(f_sm, (unsigned)rows, 1, 1, 256, 1, 1, 0, NULL, a_sm, NULL));
		double ms_sm = (now_ms() - t0) / iters;
		printf("  BENCH softmax(256x2048)             : %7.3f ms  (%5.2f GB/s)\n", ms_sm, (2.0 * (double)bytes / 1e6) / ms_sm);

		int arg_n = 131072;
		void *a_arg[3] = { &da, &arg_n, &dy };
		for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(f_arg, 1, 1, 1, 1024, 1, 1, 0, NULL, a_arg, NULL));
		t0 = now_ms();
		for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(f_arg, 1, 1, 1, 1024, 1, 1, 0, NULL, a_arg, NULL));
		double ms_arg = (now_ms() - t0) / iters;
		printf("  BENCH argmax_f32(128K, 1-blk)       : %7.3f ms  (%5.2f GB/s)\n", ms_arg, ((double)arg_n * 4.0 / 1e6) / ms_arg);

		/* gemm(128x128x128): 2*128^3 = 4.194M FLOPs */
		int gm = 128, gn = 128, gk = 128;
		CUdeviceptr dnull = 0;
		void *a_gemm[7] = { &da, &db, &dnull, &dy, &gm, &gn, &gk };
		unsigned gblk = (unsigned)((gm * gn + 255) / 256);
		for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(f_gemm, gblk, 1, 1, 256, 1, 1, 0, NULL, a_gemm, NULL));
		t0 = now_ms();
		for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(f_gemm, gblk, 1, 1, 256, 1, 1, 0, NULL, a_gemm, NULL));
		double ms_gemm = (now_ms() - t0) / iters;
		double gf_gemm = (2.0 * gm * gn * gk / 1e6) / ms_gemm;
		printf("  BENCH gemm(128x128x128)             : %7.3f ms  (%5.2f GFLOP/s)\n", ms_gemm, gf_gemm);

		/* gemv(256x2048): 2 MB weights, 1.049M FLOPs */
		int vm = 256, vk = 2048;
		void *a_gemv[6] = { &da, &db, &dnull, &dy, &vm, &vk };
		for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(f_gemv, 32, 1, 1, 256, 1, 1, 0, NULL, a_gemv, NULL));
		t0 = now_ms();
		for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(f_gemv, 32, 1, 1, 256, 1, 1, 0, NULL, a_gemv, NULL));
		double ms_gemv = (now_ms() - t0) / iters;
		printf("  BENCH gemv(256x2048)                : %7.3f ms  (%5.2f GB/s, %5.2f GFLOP/s)\n",
		       ms_gemv, ((double)vm * vk * 4.0 / 1e6) / ms_gemv, (2.0 * vm * vk / 1e6) / ms_gemv);

		/* attention_decode(32x64, plen=256) & attention_decode_gqa(32/8x64, plen=256) */
		int ah = 32, akvh = 8, ahd = 64, aplen = 256, amax = 256;
		float ascale = 1.0f / sqrtf((float)ahd);
		size_t akv_sz = (size_t)amax * (size_t)ah * (size_t)ahd * sizeof(float);
		CUdeviceptr dK2, dV2;
		CHECK(kuMemAlloc(&dK2, akv_sz)); CHECK(kuMemAlloc(&dV2, akv_sz));
		CHECK(kuMemcpyHtoD(dK2, hx, bytes)); CHECK(kuMemcpyHtoD(dV2, hx, bytes));
		void *a_attn[9] = { &da, &dK2, &dV2, &dy, &ah, &ahd, &aplen, &amax, &ascale };
		for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(f_attn, (unsigned)ah, 1, 1, 256, 1, 1, 0, NULL, a_attn, NULL));
		t0 = now_ms();
		for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(f_attn, (unsigned)ah, 1, 1, 256, 1, 1, 0, NULL, a_attn, NULL));
		double ms_attn = (now_ms() - t0) / iters;
		printf("  BENCH attention_decode(32x64,p=256) : %7.3f ms  (%5.2f GFLOP/s)\n",
		       ms_attn, (4.0 * ah * aplen * ahd / 1e6) / ms_attn);

		void *a_gqa[10] = { &da, &dK2, &dV2, &dy, &ah, &akvh, &ahd, &aplen, &amax, &ascale };
		for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(f_gqa, (unsigned)ah, 1, 1, 256, 1, 1, 0, NULL, a_gqa, NULL));
		t0 = now_ms();
		for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(f_gqa, (unsigned)ah, 1, 1, 256, 1, 1, 0, NULL, a_gqa, NULL));
		double ms_gqa = (now_ms() - t0) / iters;
		printf("  BENCH attention_decode_gqa(32/8,256): %7.3f ms  (%5.2f GFLOP/s)\n",
		       ms_gqa, (4.0 * ah * aplen * ahd / 1e6) / ms_gqa);

		/* Qwen3-0.6B attention_decode_gqa3(16/8x128, plen=35) benchmark */
		{
			CUfunction f_gqa3;
			if (kuModuleGetFunction(&f_gqa3, mod, "attention_decode_gqa3") == KUDA_SUCCESS) {
				int qh3 = 16, qkv3 = 8, qhd3 = 128, qpl3 = 35, qmax3 = 64;
				float qsc3 = 1.0f / sqrtf((float)qhd3);
				void *a_gqa3[10] = { &da, &dK2, &dV2, &dy, &qh3, &qkv3, &qhd3, &qpl3, &qmax3, &qsc3 };
				for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(f_gqa3, (unsigned)qkv3, 1, 1, 512, 1, 1, 0, NULL, a_gqa3, NULL));
				t0 = now_ms();
				for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(f_gqa3, (unsigned)qkv3, 1, 1, 512, 1, 1, 0, NULL, a_gqa3, NULL));
				double ms_gqa3 = (now_ms() - t0) / iters;
				printf("  BENCH attn_gqa3(16/8x128,p=35,Qwen3): %7.3f ms  (%5.2f GFLOP/s)\n",
				       ms_gqa3, (4.0 * qh3 * qpl3 * qhd3 / 1e6) / ms_gqa3);
			}
		}

		/* Quantized GEMV micro-benchmarks (1024x1024, grid=8/block=256 like Qwen3-0.6B!) */
		{
			static const struct { const char *name; int bsz; int blk_k; } qops[] = {
				{ "q8_0_gemv", 34, 32 },
				{ "q4_0_gemv", 18, 32 },
				{ "q4k_gemv", 144, 256 },
				{ "q6k_gemv", 210, 256 },
			};
			int qN = 1024, qK = 1024;
			size_t max_wb = (size_t)qN * (size_t)(qK / 32) * 34u;
			uint8_t *hW = (uint8_t *)malloc(max_wb);
			if (hW) {
				for (size_t i = 0; i < max_wb; i++) hW[i] = (uint8_t)((i * 37u + 13u) & 0x7fu);
				CUdeviceptr dqW;
				CHECK(kuMemAlloc(&dqW, max_wb));
				CHECK(kuMemcpyHtoD(dqW, hW, max_wb));
				for (int qi = 0; qi < 4; qi++) {
					CUfunction fq;
					if (kuModuleGetFunction(&fq, mod, qops[qi].name) != KUDA_SUCCESS)
						continue;
					size_t wb = (size_t)qN * (size_t)(qK / qops[qi].blk_k) * (size_t)qops[qi].bsz;
					void *aq[5] = { &dqW, &da, &dy, &qN, &qK };
					for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(fq, 8, 1, 1, 256, 1, 1, 0, NULL, aq, NULL));
					t0 = now_ms();
					for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(fq, 8, 1, 1, 256, 1, 1, 0, NULL, aq, NULL));
					double msq = (now_ms() - t0) / iters;
					printf("  BENCH %-11s(1024x1024,g=8)    : %7.3f ms  (%5.2f GB/s)\n",
					       qops[qi].name, msq, (double)wb / (msq * 1e6));
				}
				kuMemFree(dqW);
				free(hW);
			}
		}

		kuMemFree(dK2); kuMemFree(dV2);
		kuMemFree(da); kuMemFree(db); kuMemFree(dc); kuMemFree(dy);
		free(hx);
	}

	CHECK(kuModuleUnload(mod));

	/* 9. Optional custom standalone .cu module test (argv[2]) */
	if (argc > 2) {
		CUmodule cmod = NULL;
		printf("k3_rvk_check: loading custom %s\n", argv[2]);
		CHECK(kuModuleLoad(&cmod, argv[2]));

		/* 9a. custom_axpby_silu */
		{
			int n = 4099;
			float a = 0.7f, b = -0.35f;
			size_t bytes = (size_t)n * sizeof(float);
			float *hx = (float *)malloc(bytes), *hy = (float *)malloc(bytes);
			float *ho = (float *)malloc(bytes), *ref = (float *)malloc(bytes);
			for (int i = 0; i < n; i++) {
				hx[i] = sinf((float)i * 0.17f) * 2.0f;
				hy[i] = cosf((float)i * 0.11f) * 1.5f;
				float v = a * hx[i] + b * hy[i];
				ref[i] = v / (1.0f + expf(-v));
			}
			CUdeviceptr dx, dy, dout;
			CHECK(kuMemAlloc(&dx, bytes)); CHECK(kuMemAlloc(&dy, bytes)); CHECK(kuMemAlloc(&dout, bytes));
			CHECK(kuMemcpyHtoD(dx, hx, bytes)); CHECK(kuMemcpyHtoD(dy, hy, bytes));
			CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_axpby_silu"));
			void *args[6] = { &dx, &dy, &dout, &a, &b, &n };
			CHECK(kuLaunchKernel(fn, (unsigned)((n + 127) / 128), 1, 1, 128, 1, 1, 0, NULL, args, NULL));
			CHECK(kuCtxSynchronize());
			CHECK(kuMemcpyDtoH(ho, dout, bytes));
			float e = max_err(ho, ref, n);
			printf("  %s: custom_axpby_silu(n=%d) max_err=%.3e\n", e < 1e-5f ? "OK" : "FAIL", n, e);
			kuMemFree(dx); kuMemFree(dy); kuMemFree(dout);
			free(hx); free(hy); free(ho); free(ref);
			if (e >= 1e-5f) return 1;
		}
		/* 9b. custom_block_dot */
		{
			int n = 4099;
			unsigned nblk = 8;
			size_t bytes = (size_t)n * sizeof(float);
			float *ha = (float *)malloc(bytes), *hb = (float *)malloc(bytes);
			float partial[8] = {0};
			double ref = 0.0;
			for (int i = 0; i < n; i++) {
				ha[i] = sinf((float)i * 0.09f) * 0.5f;
				hb[i] = cosf((float)i * 0.05f) * 0.5f;
				ref += (double)ha[i] * (double)hb[i];
			}
			CUdeviceptr da, db, dp;
			CHECK(kuMemAlloc(&da, bytes)); CHECK(kuMemAlloc(&db, bytes)); CHECK(kuMemAlloc(&dp, sizeof(partial)));
			CHECK(kuMemcpyHtoD(da, ha, bytes)); CHECK(kuMemcpyHtoD(db, hb, bytes));
			CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_block_dot"));
			void *args[4] = { &da, &db, &dp, &n };
			CHECK(kuLaunchKernel(fn, nblk, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
			CHECK(kuCtxSynchronize());
			CHECK(kuMemcpyDtoH(partial, dp, sizeof(partial)));
			double got = 0.0;
			for (unsigned k = 0; k < nblk; k++) got += partial[k];
			float e = fabsf((float)(got - ref));
			printf("  %s: custom_block_dot(n=%d, 8x256, RVV vfredusum) err=%.3e\n", e < 1e-4f ? "OK" : "FAIL", n, e);
			kuMemFree(da); kuMemFree(db); kuMemFree(dp);
			free(ha); free(hb);
			if (e >= 1e-4f) return 1;
		}
		/* 9c. custom_hist_u32 (multi-core RV64A atomicAdd contention across 8x A100!) */
		{
			int n = 16384, bins = 32;
			int *idx = (int *)malloc((size_t)n * sizeof(int));
			uint32_t hist[32] = {0}, ref[32] = {0};
			for (int i = 0; i < n; i++) {
				idx[i] = (i * 7 + 3) % bins;
				ref[idx[i]]++;
			}
			CUdeviceptr di, dh;
			CHECK(kuMemAlloc(&di, (size_t)n * sizeof(int)));
			CHECK(kuMemAlloc(&dh, sizeof(hist)));
			CHECK(kuMemcpyHtoD(di, idx, (size_t)n * sizeof(int)));
			CHECK(kuMemcpyHtoD(dh, hist, sizeof(hist)));
			CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_hist_u32"));
			void *args[4] = { &di, &dh, &n, &bins };
			CHECK(kuLaunchKernel(fn, (unsigned)(n / 128), 1, 1, 128, 1, 1, 0, NULL, args, NULL));
			CHECK(kuCtxSynchronize());
			CHECK(kuMemcpyDtoH(hist, dh, sizeof(hist)));
			int bad = 0;
			for (int b = 0; b < bins; b++) if (hist[b] != ref[b]) bad++;
			printf("  %s: custom_hist_u32(n=%d, 8-core RV64A atomicAdd) bad=%d\n", bad == 0 ? "OK" : "FAIL", n, bad);
			kuMemFree(di); kuMemFree(dh);
			free(idx);
			if (bad) return 1;
		}
		/* 9d. custom_fp16_scale (Zfh/Zvfh) */
		{
			int n = 1024;
			float s = 1.5f;
			uint16_t *hin = (uint16_t *)malloc((size_t)n * 2);
			uint16_t *hout = (uint16_t *)malloc((size_t)n * 2);
			float *got = (float *)malloc((size_t)n * 4);
			float *ref = (float *)malloc((size_t)n * 4);
			for (int i = 0; i < n; i++) {
				float v = ((float)(i % 65) - 32.0f) * 0.125f;
				hin[i] = f32_to_f16_sw(v);
				ref[i] = f16_to_f32_sw(f32_to_f16_sw(f16_to_f32_sw(hin[i]) * s + 0.25f));
			}
			CUdeviceptr din, dout;
			CHECK(kuMemAlloc(&din, (size_t)n * 2)); CHECK(kuMemAlloc(&dout, (size_t)n * 2));
			CHECK(kuMemcpyHtoD(din, hin, (size_t)n * 2));
			CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_fp16_scale"));
			void *args[4] = { &din, &dout, &s, &n };
			CHECK(kuLaunchKernel(fn, 8, 1, 1, 128, 1, 1, 0, NULL, args, NULL));
			CHECK(kuCtxSynchronize());
			CHECK(kuMemcpyDtoH(hout, dout, (size_t)n * 2));
			for (int i = 0; i < n; i++) got[i] = f16_to_f32_sw(hout[i]);
			float e = max_err(got, ref, n);
			printf("  %s: custom_fp16_scale(n=%d, Zfh/Zvfh) max_err=%.3e\n", e < 1e-4f ? "OK" : "FAIL", n, e);
			kuMemFree(din); kuMemFree(dout);
			free(hin); free(hout); free(got); free(ref);
			if (e >= 1e-4f) return 1;
		}
		/* 9e. custom_dyn_smem_rev (extern __shared__ float[] + warpSize) */
		{
			int n = 300, bdim = 128;
			size_t bytes = (size_t)n * sizeof(float);
			float *hin = (float *)malloc(bytes), *ho = (float *)malloc(bytes), *ref = (float *)malloc(bytes);
			for (int i = 0; i < n; i++) hin[i] = (float)i * 0.5f - 10.0f;
			for (int base = 0; base < n; base += bdim) {
				int len = n - base; if (len > bdim) len = bdim;
				for (int t = 0; t < len; t++) ref[base + t] = hin[base + len - 1 - t] + 32.0f;
			}
			CUdeviceptr din, dout;
			CHECK(kuMemAlloc(&din, bytes)); CHECK(kuMemAlloc(&dout, bytes));
			CHECK(kuMemcpyHtoD(din, hin, bytes));
			CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_dyn_smem_rev"));
			void *args[3] = { &din, &dout, &n };
			CHECK(kuLaunchKernel(fn, (unsigned)((n + bdim - 1) / bdim), 1, 1, (unsigned)bdim, 1, 1,
			                     (unsigned)bdim * 4u, NULL, args, NULL));
			CHECK(kuCtxSynchronize());
			CHECK(kuMemcpyDtoH(ho, dout, bytes));
			float e = max_err(ho, ref, n);
			printf("  %s: custom_dyn_smem_rev(extern __shared__, n=%d) max_err=%.3e\n", e < 1e-6f ? "OK" : "FAIL", n, e);
			kuMemFree(din); kuMemFree(dout);
			free(hin); free(ho); free(ref);
			if (e >= 1e-6f) return 1;
		}
		/* 9f. custom_tiled_gemm_2d (2D __shared__ As[16][16], Bs[16][16] + uniform barrier loop) */
		{
			int M = 25, N = 37, K = 29;
			float *A = (float *)malloc((size_t)M * K * 4);
			float *B = (float *)malloc((size_t)K * N * 4);
			float *C = (float *)malloc((size_t)M * N * 4);
			float *ref = (float *)malloc((size_t)M * N * 4);
			for (int i = 0; i < M * K; i++) A[i] = sinf((float)i * 0.17f) * 0.5f;
			for (int i = 0; i < K * N; i++) B[i] = cosf((float)i * 0.13f) * 0.5f;
			for (int r = 0; r < M; r++)
				for (int c = 0; c < N; c++) {
					float acc = 0.0f;
					for (int k = 0; k < K; k++) acc += A[r * K + k] * B[k * N + c];
					ref[r * N + c] = acc;
				}
			CUdeviceptr dA, dB, dC;
			CHECK(kuMemAlloc(&dA, (size_t)M * K * 4));
			CHECK(kuMemAlloc(&dB, (size_t)K * N * 4));
			CHECK(kuMemAlloc(&dC, (size_t)M * N * 4));
			CHECK(kuMemcpyHtoD(dA, A, (size_t)M * K * 4));
			CHECK(kuMemcpyHtoD(dB, B, (size_t)K * N * 4));
			CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_tiled_gemm_2d"));
			void *args[6] = { &dA, &dB, &dC, &M, &N, &K };
			CHECK(kuLaunchKernel(fn, (unsigned)((N + 15) / 16), (unsigned)((M + 15) / 16), 1,
			                     16, 16, 1, 0, NULL, args, NULL));
			CHECK(kuCtxSynchronize());
			CHECK(kuMemcpyDtoH(C, dC, (size_t)M * N * 4));
			float e = max_err(C, ref, M * N);
			printf("  %s: custom_tiled_gemm_2d(25x37x29, 2D shared+SPMD) max_err=%.3e\n", e < 1e-5f ? "OK" : "FAIL", e);
			kuMemFree(dA); kuMemFree(dB); kuMemFree(dC);
			free(A); free(B); free(C); free(ref);
			if (e >= 1e-5f) return 1;
		}
		/* 9g. custom_warp_vote (ballot/any/all/activemask/shfl_up with bx=50) */
		{
			int n = 50;
			int hin[50], oany[50], oall[50], oup[50];
			uint32_t obal[50], oam[50];
			for (int i = 0; i < n; i++) hin[i] = (i < 32) ? ((i % 3 == 0) ? (i + 1) : -(i + 1)) : (i + 1);
			CUdeviceptr di, db, dan, dal, dam, dup;
			CHECK(kuMemAlloc(&di, sizeof(hin))); CHECK(kuMemAlloc(&db, sizeof(obal)));
			CHECK(kuMemAlloc(&dan, sizeof(oany))); CHECK(kuMemAlloc(&dal, sizeof(oall)));
			CHECK(kuMemAlloc(&dam, sizeof(oam))); CHECK(kuMemAlloc(&dup, sizeof(oup)));
			CHECK(kuMemcpyHtoD(di, hin, sizeof(hin)));
			CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_warp_vote"));
			void *args[7] = { &di, &db, &dan, &dal, &dam, &dup, &n };
			CHECK(kuLaunchKernel(fn, 1, 1, 1, (unsigned)n, 1, 1, 0, NULL, args, NULL));
			CHECK(kuCtxSynchronize());
			CHECK(kuMemcpyDtoH(obal, db, sizeof(obal)));
			CHECK(kuMemcpyDtoH(oany, dan, sizeof(oany)));
			CHECK(kuMemcpyDtoH(oall, dal, sizeof(oall)));
			CHECK(kuMemcpyDtoH(oam, dam, sizeof(oam)));
			CHECK(kuMemcpyDtoH(oup, dup, sizeof(oup)));
			int bad = 0;
			for (int i = 0; i < n; i++) {
				int wb = i & ~31, wl = (wb + 32 <= n) ? 32 : (n - wb);
				uint32_t eam = (wl == 32) ? 0xffffffffu : ((1u << wl) - 1u), ebal = 0u;
				for (int l = 0; l < wl; l++) if (hin[wb + l] > 0) ebal |= (1u << l);
				int eup = ((i & 31) >= 1) ? hin[i - 1] : hin[i];
				if (oam[i] != eam || obal[i] != ebal || oany[i] != (ebal != 0u) ||
				    oall[i] != (ebal == eam) || oup[i] != eup) bad++;
			}
			printf("  %s: custom_warp_vote(bx=50, ballot/any/all/activemask) bad=%d\n", bad == 0 ? "OK" : "FAIL", bad);
			kuMemFree(di); kuMemFree(db); kuMemFree(dan); kuMemFree(dal); kuMemFree(dam); kuMemFree(dup);
			if (bad) return 1;
		}
		/* 9h. custom_atomics_all (full 8-core RV64A atomic family) */
		{
			int n = 128;
			int vals[128], oi[5] = { 0, 10000, 999999, -999999, 0 };
			uint32_t ou[7] = { 0, 999999u, 0u, 0xffffffffu, 0u, 0u, 0u };
			uint64_t o64[2] = { 0, 0 };
			float of32[2] = { 0.0f, 0.0f };
			double of64[1] = { 0.0 };
			int rsum = 0, rmin = 999999, rmax = -999999;
			uint32_t rusum = 0, rumin = 999999u, rumax = 0, ruand = 0xffffffffu, ruor = 0, ruxor = 0;
			uint64_t ru64 = 0;
			for (int i = 0; i < n; i++) {
				int v = (i * 17) % 97 - 48;
				uint32_t u = (uint32_t)(i + 1);
				vals[i] = v; rsum += v;
				if (v < rmin) rmin = v;
				if (v > rmax) rmax = v;
				rusum += u; if (u < rumin) rumin = u; if (u > rumax) rumax = u;
				ruand &= ~(1u << (i & 15)); ruor |= (1u << (i & 31)); ruxor ^= u; ru64 += u;
			}
			CUdeviceptr dv, di, du, d64, df32, df64;
			CHECK(kuMemAlloc(&dv, sizeof(vals))); CHECK(kuMemAlloc(&di, sizeof(oi)));
			CHECK(kuMemAlloc(&du, sizeof(ou))); CHECK(kuMemAlloc(&d64, sizeof(o64)));
			CHECK(kuMemAlloc(&df32, sizeof(of32))); CHECK(kuMemAlloc(&df64, sizeof(of64)));
			CHECK(kuMemcpyHtoD(dv, vals, sizeof(vals))); CHECK(kuMemcpyHtoD(di, oi, sizeof(oi)));
			CHECK(kuMemcpyHtoD(du, ou, sizeof(ou))); CHECK(kuMemcpyHtoD(d64, o64, sizeof(o64)));
			CHECK(kuMemcpyHtoD(df32, of32, sizeof(of32))); CHECK(kuMemcpyHtoD(df64, of64, sizeof(of64)));
			CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_atomics_all"));
			void *args[7] = { &dv, &di, &du, &d64, &df32, &df64, &n };
			CHECK(kuLaunchKernel(fn, 4, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
			CHECK(kuCtxSynchronize());
			CHECK(kuMemcpyDtoH(oi, di, sizeof(oi))); CHECK(kuMemcpyDtoH(ou, du, sizeof(ou)));
			CHECK(kuMemcpyDtoH(o64, d64, sizeof(o64))); CHECK(kuMemcpyDtoH(of32, df32, sizeof(of32)));
			CHECK(kuMemcpyDtoH(of64, df64, sizeof(of64)));
			int bad = (oi[0] != rsum) + (oi[1] != 10000 - rsum) + (oi[2] != rmin) + (oi[3] != rmax) + (oi[4] != rsum) +
			          (ou[0] != rusum) + (ou[1] != rumin) + (ou[2] != rumax) + (ou[3] != ruand) + (ou[4] != ruor) +
			          (ou[5] != ruxor) + (ou[6] != 0xCAFEBABEu) + (o64[0] != ru64) + (o64[1] != ru64) +
			          (fabsf(of32[0] - (float)rsum * 0.25f) > 1e-4f) + (of32[1] != 42.5f) +
			          (fabs(of64[0] - (double)rsum * 0.125) > 1e-9);
			printf("  %s: custom_atomics_all(17 RV64A atomics, 8-core) bad=%d\n", bad == 0 ? "OK" : "FAIL", bad);
			kuMemFree(dv); kuMemFree(di); kuMemFree(du); kuMemFree(d64); kuMemFree(df32); kuMemFree(df64);
			if (bad) return 1;
		}
		/* 9i. custom_bits_and_half2 (Zfh/Zvfh half2 + bitops) */
		{
			int n = 64;
			float fa[128], fb[128], oh2[128];
			uint32_t uin[64], ob[256];
			uint64_t ullin[64];
			for (int i = 0; i < 128; i++) {
				fa[i] = ((float)((i % 17) - 8)) * 0.25f;
				fb[i] = ((float)((i % 13) - 6)) * 0.25f;
			}
			for (int i = 0; i < n; i++) {
				uin[i] = (i == 0) ? 0u : (0x80000001u ^ ((uint32_t)i * 0x01030507u));
				ullin[i] = (i == 0) ? 0ULL : (((uint64_t)i << 37) | (uint64_t)(i * 19 + 3));
			}
			CUdeviceptr dfa, dfb, du, dull, doh2, dob;
			CHECK(kuMemAlloc(&dfa, sizeof(fa))); CHECK(kuMemAlloc(&dfb, sizeof(fb)));
			CHECK(kuMemAlloc(&du, sizeof(uin))); CHECK(kuMemAlloc(&dull, sizeof(ullin)));
			CHECK(kuMemAlloc(&doh2, sizeof(oh2))); CHECK(kuMemAlloc(&dob, sizeof(ob)));
			CHECK(kuMemcpyHtoD(dfa, fa, sizeof(fa))); CHECK(kuMemcpyHtoD(dfb, fb, sizeof(fb)));
			CHECK(kuMemcpyHtoD(du, uin, sizeof(uin))); CHECK(kuMemcpyHtoD(dull, ullin, sizeof(ullin)));
			CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_bits_and_half2"));
			void *args[7] = { &dfa, &dfb, &du, &dull, &doh2, &dob, &n };
			CHECK(kuLaunchKernel(fn, 2, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
			CHECK(kuCtxSynchronize());
			CHECK(kuMemcpyDtoH(oh2, doh2, sizeof(oh2)));
			CHECK(kuMemcpyDtoH(ob, dob, sizeof(ob)));
			int bad = 0;
			for (int i = 0; i < n; i++) {
				float r0 = (fa[2 * i] - fb[2 * i]) + (fa[2 * i] + fb[2 * i + 1]);
				float r1 = (fa[2 * i + 1] - fb[2 * i + 1]) * 1.5f;
				if (fabsf(oh2[2 * i] - r0) > 0.05f || fabsf(oh2[2 * i + 1] - r1) > 0.05f) bad++;
				uint32_t fbits; memcpy(&fbits, &fa[2 * i], 4);
				if (ob[4 * i + 2] != fbits || ob[4 * i + 3] != 32u) bad++;
			}
			printf("  %s: custom_bits_and_half2(half2+bitops) bad=%d\n", bad == 0 ? "OK" : "FAIL", bad);
			kuMemFree(dfa); kuMemFree(dfb); kuMemFree(du); kuMemFree(dull); kuMemFree(doh2); kuMemFree(dob);
			if (bad) return 1;
		}
		/* 9j. custom_tiled_gemm_2d(128x128x128) micro-benchmark */
		{
			int M = 128, N = 128, K = 128;
			size_t mbytes = (size_t)M * (size_t)N * sizeof(float);
			float *ha = (float *)calloc((size_t)M * (size_t)K, sizeof(float));
			for (int i = 0; i < M * K; i++) ha[i] = sinf((float)i * 0.01f);
			CUdeviceptr dA, dB, dC;
			CHECK(kuMemAlloc(&dA, mbytes)); CHECK(kuMemAlloc(&dB, mbytes)); CHECK(kuMemAlloc(&dC, mbytes));
			CHECK(kuMemcpyHtoD(dA, ha, mbytes)); CHECK(kuMemcpyHtoD(dB, ha, mbytes));
			CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_tiled_gemm_2d"));
			void *args[6] = { &dA, &dB, &dC, &M, &N, &K };
			const int iters = 20;
			for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(fn, 8, 8, 1, 16, 16, 1, 0, NULL, args, NULL));
			double t0 = now_ms();
			for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(fn, 8, 8, 1, 16, 16, 1, 0, NULL, args, NULL));
			double ms = (now_ms() - t0) / iters;
			printf("  BENCH custom_tiled_gemm_2d(128^3)   : %7.3f ms  (%5.2f GFLOP/s)\n",
			       ms, (2.0 * M * N * K / 1e6) / ms);
			kuMemFree(dA); kuMemFree(dB); kuMemFree(dC);
			free(ha);
		}
		/* 9k. Generalized IME2 unseen custom quantized kernels + write coherence! */
		{
			const int iters = 20;
			/* (i) custom_strided_qdot (separate W & S, nkeys=2, IME2 i8) + kernel mutation coherence! */
			{
				int N = 1024, K = 1024, nb = K / 32;
				int8_t *hW = (int8_t *)malloc((size_t)N * K);
				float *hS = (float *)malloc((size_t)N * nb * sizeof(float));
				float *hx = (float *)malloc((size_t)K * sizeof(float));
				float *hy1 = (float *)malloc((size_t)N * sizeof(float));
				float *hy2 = (float *)malloc((size_t)N * sizeof(float));
				float *ref = (float *)malloc((size_t)N * sizeof(float));
				for (int i = 0; i < K; i++) hx[i] = sinf((float)i * 0.05f);
				for (int r = 0; r < N; r++) {
					float acc = 0.0f;
					for (int b = 0; b < nb; b++) {
						float sc = 0.02f + 0.005f * (float)((r + b) & 7);
						hS[r * nb + b] = sc;
						for (int l = 0; l < 32; l++) {
							int8_t qv = (int8_t)(((r * 13 + b * 29 + l * 7) % 241) - 120);
							hW[r * K + b * 32 + l] = qv;
							acc += sc * (float)qv * hx[b * 32 + l];
						}
					}
					ref[r] = acc;
				}
				CUdeviceptr dW, dS, dx, dy;
				CHECK(kuMemAlloc(&dW, (size_t)N * K));
				CHECK(kuMemAlloc(&dS, (size_t)N * nb * sizeof(float)));
				CHECK(kuMemAlloc(&dx, (size_t)K * sizeof(float)));
				CHECK(kuMemAlloc(&dy, (size_t)N * sizeof(float)));
				CHECK(kuMemcpyHtoD(dW, hW, (size_t)N * K));
				CHECK(kuMemcpyHtoD(dS, hS, (size_t)N * nb * sizeof(float)));
				CHECK(kuMemcpyHtoD(dx, hx, (size_t)K * sizeof(float)));
				CUfunction fn, fscale;
				CHECK(kuModuleGetFunction(&fn, cmod, "custom_strided_qdot"));
				CHECK(kuModuleGetFunction(&fscale, cmod, "custom_scale_inplace"));
				void *args[6] = { &dW, &dS, &dx, &dy, &N, &K };
				for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(fn, 8, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
				double t0 = now_ms();
				for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(fn, 8, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
				double ms = (now_ms() - t0) / iters;
				CHECK(kuMemcpyDtoH(hy1, dy, (size_t)N * sizeof(float)));
				float e1 = max_err(hy1, ref, N), rmax = 1.0f;
				for (int r = 0; r < N; r++) if (fabsf(ref[r]) > rmax) rmax = fabsf(ref[r]);
				float rel1 = e1 / rmax;
				double wb = (double)N * (double)K + (double)N * (double)nb * 4.0;
				printf("  %s: custom_strided_qdot(1024x1024)  : %7.3f ms  (%5.2f GB/s) rel=%.3e\n",
				       rel1 < 2e-2f ? "OK" : "FAIL", ms, wb / (ms * 1e6), rel1);
				if (rel1 >= 2e-2f) return 1;

				/* Kernel-to-kernel write-coherence test: mutate S in-place on device! */
				float factor = 2.0f;
				int sn = N * nb;
				void *sargs[3] = { &dS, &factor, &sn };
				CHECK(kuLaunchKernel(fscale, 8, 1, 1, 256, 1, 1, 0, NULL, sargs, NULL));
				CHECK(kuLaunchKernel(fn, 8, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
				CHECK(kuCtxSynchronize());
				CHECK(kuMemcpyDtoH(hy2, dy, (size_t)N * sizeof(float)));
				for (int r = 0; r < N; r++) ref[r] *= 2.0f;
				float e2 = max_err(hy2, ref, N), rel2 = e2 / (2.0f * rmax);
				printf("  %s: tile_cache write-coherence (S*=2 via kernel) max_err=%.3e rel=%.3e\n",
				       rel2 < 2e-2f ? "OK" : "FAIL", e2, rel2);
				kuMemFree(dW); kuMemFree(dS); kuMemFree(dx); kuMemFree(dy);
				free(hW); free(hS); free(hx); free(hy1); free(hy2); free(ref);
				if (rel2 >= 2e-2f) return 1;
			}
			/* (ii) custom_inline_i4_gemv (unseen inline __global__, scalar acc, i4 IME2) */
			{
				int N = 1024, K = 1024, nb = K / 32;
				uint8_t *hW = (uint8_t *)malloc((size_t)N * nb * 16u);
				float *hS = (float *)malloc((size_t)N * nb * sizeof(float));
				float *hx = (float *)malloc((size_t)K * sizeof(float));
				float *hy = (float *)malloc((size_t)N * sizeof(float));
				float *ref = (float *)malloc((size_t)N * sizeof(float));
				for (int i = 0; i < K; i++) hx[i] = sinf((float)i * 0.043f) + 0.5f * cosf((float)i * 0.17f);
				uint32_t rng = 0x12345678u;
				for (int r = 0; r < N; r++) {
					float acc = 0.0f;
					for (int b = 0; b < nb; b++) {
						float sc = 0.03f + 0.007f * (float)((r + b) & 7);
						hS[r * nb + b] = sc;
						for (int l = 0; l < 16; l++) {
							rng = rng * 1664525u + 1013904223u;
							uint8_t lo = (uint8_t)((rng >> 16) & 0xFu);
							uint8_t hi = (uint8_t)((rng >> 20) & 0xFu);
							hW[(r * nb + b) * 16 + l] = (uint8_t)(lo | (hi << 4));
							acc += sc * (float)((int)lo - 8) * hx[b * 32 + l];
							acc += sc * (float)((int)hi - 8) * hx[b * 32 + l + 16];
						}
					}
					ref[r] = acc;
				}
				CUdeviceptr dW, dS, dx, dy;
				CHECK(kuMemAlloc(&dW, (size_t)N * nb * 16u));
				CHECK(kuMemAlloc(&dS, (size_t)N * nb * sizeof(float)));
				CHECK(kuMemAlloc(&dx, (size_t)K * sizeof(float)));
				CHECK(kuMemAlloc(&dy, (size_t)N * sizeof(float)));
				CHECK(kuMemcpyHtoD(dW, hW, (size_t)N * nb * 16u));
				CHECK(kuMemcpyHtoD(dS, hS, (size_t)N * nb * sizeof(float)));
				CHECK(kuMemcpyHtoD(dx, hx, (size_t)K * sizeof(float)));
				CUfunction fn;
				CHECK(kuModuleGetFunction(&fn, cmod, "custom_inline_i4_gemv"));
				void *args[6] = { &dW, &dS, &dx, &dy, &N, &K };
				for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(fn, 8, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
				double t0 = now_ms();
				for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(fn, 8, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
				double ms = (now_ms() - t0) / iters;
				CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * sizeof(float)));
				float e = max_err(hy, ref, N), rmax = 1.0f;
				for (int r = 0; r < N; r++) if (fabsf(ref[r]) > rmax) rmax = fabsf(ref[r]);
				float rel = e / rmax;
				double wb = (double)N * (double)nb * 20.0;
				printf("  %s: custom_inline_i4_gemv(1024x1024): %7.3f ms  (%5.2f GB/s) rel=%.3e\n",
				       rel < 2e-2f ? "OK" : "FAIL", ms, wb / (ms * 1e6), rel);
				kuMemFree(dW); kuMemFree(dS); kuMemFree(dx); kuMemFree(dy);
				free(hW); free(hS); free(hx); free(hy); free(ref);
				if (rel >= 2e-2f) return 1;
			}
			/* (iii) custom_inline_i5_gemv (unseen 5-bit [-16,15], inline scalar, i8 IME2) */
			{
				int N = 1024, K = 1024, nb = K / 16;
				uint8_t *hW = (uint8_t *)malloc((size_t)N * nb * 16u);
				float *hS = (float *)malloc((size_t)N * nb * sizeof(float));
				float *hx = (float *)malloc((size_t)K * sizeof(float));
				float *hy = (float *)malloc((size_t)N * sizeof(float));
				float *ref = (float *)malloc((size_t)N * sizeof(float));
				for (int i = 0; i < K; i++) hx[i] = cosf((float)i * 0.037f) + 0.5f * sinf((float)i * 0.13f);
				uint32_t rng = 0x87654321u;
				for (int r = 0; r < N; r++) {
					float acc = 0.0f;
					for (int b = 0; b < nb; b++) {
						float sc = 0.025f + 0.004f * (float)((r * 3 + b) & 7);
						hS[r * nb + b] = sc;
						for (int l = 0; l < 16; l++) {
							rng = rng * 1664525u + 1013904223u;
							uint8_t raw = (uint8_t)((rng >> 16) & 0xFFu);
							hW[(r * nb + b) * 16 + l] = raw;
							acc += hx[b * 16 + l] * (sc * (float)((int)(raw & 0x1Fu) - 16));
						}
					}
					ref[r] = acc;
				}
				CUdeviceptr dW, dS, dx, dy;
				CHECK(kuMemAlloc(&dW, (size_t)N * nb * 16u));
				CHECK(kuMemAlloc(&dS, (size_t)N * nb * sizeof(float)));
				CHECK(kuMemAlloc(&dx, (size_t)K * sizeof(float)));
				CHECK(kuMemAlloc(&dy, (size_t)N * sizeof(float)));
				CHECK(kuMemcpyHtoD(dW, hW, (size_t)N * nb * 16u));
				CHECK(kuMemcpyHtoD(dS, hS, (size_t)N * nb * sizeof(float)));
				CHECK(kuMemcpyHtoD(dx, hx, (size_t)K * sizeof(float)));
				CUfunction fn;
				CHECK(kuModuleGetFunction(&fn, cmod, "custom_inline_i5_gemv"));
				void *args[6] = { &dW, &dS, &dx, &dy, &N, &K };
				for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(fn, 8, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
				double t0 = now_ms();
				for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(fn, 8, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
				double ms = (now_ms() - t0) / iters;
				CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * sizeof(float)));
				float e = max_err(hy, ref, N), rmax = 1.0f;
				for (int r = 0; r < N; r++) if (fabsf(ref[r]) > rmax) rmax = fabsf(ref[r]);
				float rel = e / rmax;
				double wb = (double)N * (double)nb * 20.0;
				printf("  %s: custom_inline_i5_gemv(1024x1024): %7.3f ms  (%5.2f GB/s) rel=%.3e\n",
				       rel < 2e-2f ? "OK" : "FAIL", ms, wb / (ms * 1e6), rel);
				kuMemFree(dW); kuMemFree(dS); kuMemFree(dx); kuMemFree(dy);
				free(hW); free(hS); free(hx); free(hy); free(ref);
				if (rel >= 2e-2f) return 1;
			}
			/* (iv) custom_affine_awq_u4_gemv (unseen AWQ/GPTQ affine u4 + runtime Z, 3 keys, 640B tile!) */
			{
				int N = 1024, K = 1024, nb = K / 32;
				uint8_t *hW = (uint8_t *)malloc((size_t)N * nb * 16u);
				float *hS = (float *)malloc((size_t)N * nb * sizeof(float));
				float *hZ = (float *)malloc((size_t)N * nb * sizeof(float));
				float *hx = (float *)malloc((size_t)K * sizeof(float));
				float *hy = (float *)malloc((size_t)N * sizeof(float));
				float *ref = (float *)malloc((size_t)N * sizeof(float));
				for (int i = 0; i < K; i++) hx[i] = sinf((float)i * 0.041f) + 0.5f * cosf((float)i * 0.13f);
				uint32_t rng = 0x2468ace1u;
				for (int r = 0; r < N; r++) {
					float acc = 0.0f;
					for (int b = 0; b < nb; b++) {
						float sc = 0.02f + 0.005f * (float)((r + b) & 7);
						float zp = 5.5f + 0.5f * (float)((r * 3 + b) & 7);
						hS[r * nb + b] = sc;
						hZ[r * nb + b] = zp;
						for (int l = 0; l < 16; l++) {
							rng = rng * 1664525u + 1013904223u;
							uint8_t lo = (uint8_t)((rng >> 16) & 0xFu);
							uint8_t hi = (uint8_t)((rng >> 20) & 0xFu);
							hW[(r * nb + b) * 16 + l] = (uint8_t)(lo | (hi << 4));
							acc += sc * ((float)lo - zp) * hx[b * 32 + l];
							acc += sc * ((float)hi - zp) * hx[b * 32 + l + 16];
						}
					}
					ref[r] = acc;
				}
				CUdeviceptr dW, dS, dZ, dx, dy;
				CHECK(kuMemAlloc(&dW, (size_t)N * nb * 16u));
				CHECK(kuMemAlloc(&dS, (size_t)N * nb * sizeof(float)));
				CHECK(kuMemAlloc(&dZ, (size_t)N * nb * sizeof(float)));
				CHECK(kuMemAlloc(&dx, (size_t)K * sizeof(float)));
				CHECK(kuMemAlloc(&dy, (size_t)N * sizeof(float)));
				CHECK(kuMemcpyHtoD(dW, hW, (size_t)N * nb * 16u));
				CHECK(kuMemcpyHtoD(dS, hS, (size_t)N * nb * sizeof(float)));
				CHECK(kuMemcpyHtoD(dZ, hZ, (size_t)N * nb * sizeof(float)));
				CHECK(kuMemcpyHtoD(dx, hx, (size_t)K * sizeof(float)));
				CUfunction fn;
				CHECK(kuModuleGetFunction(&fn, cmod, "custom_affine_awq_u4_gemv"));
				void *args[7] = { &dW, &dS, &dZ, &dx, &dy, &N, &K };
				for (int w = 0; w < 3; w++) CHECK(kuLaunchKernel(fn, 8, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
				double t0 = now_ms();
				for (int it = 0; it < iters; it++) CHECK(kuLaunchKernel(fn, 8, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
				double ms = (now_ms() - t0) / iters;
				CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * sizeof(float)));
				float e = max_err(hy, ref, N), rmax = 1.0f;
				for (int r = 0; r < N; r++) if (fabsf(ref[r]) > rmax) rmax = fabsf(ref[r]);
				float rel = e / rmax;
				double wb = (double)N * (double)nb * 24.0;
				printf("  %s: custom_affine_awq_u4(1024x1024) : %7.3f ms  (%5.2f GB/s) rel=%.3e\n",
				       rel < 2e-2f ? "OK" : "FAIL", ms, wb / (ms * 1e6), rel);
				kuMemFree(dW); kuMemFree(dS); kuMemFree(dZ); kuMemFree(dx); kuMemFree(dy);
				free(hW); free(hS); free(hZ); free(hx); free(hy); free(ref);
				if (rel >= 2e-2f) return 1;
			}
			/* (v) custom_argmin_offset + custom_col_first_gemm + custom_warp_dot_bias */
			{
				int off = 17, n = 4103, out_idx = 3;
				float *hx = (float *)malloc((size_t)(off + n) * sizeof(float));
				int hout[8] = { -1, -1, -1, -1, -1, -1, -1, -1 };
				int exp_i = 0; float exp_v = 1e38f;
				for (int i = 0; i < off + n; i++) hx[i] = sinf((float)i * 0.07f);
				hx[off + 2719] = -99.5f; hx[off + 3100] = -99.5f;
				for (int i = 0; i < n; i++) {
					float v = hx[off + i];
					if (v < exp_v || (v == exp_v && i < exp_i)) { exp_v = v; exp_i = i; }
				}
				CUdeviceptr dx, dout;
				CHECK(kuMemAlloc(&dx, (size_t)(off + n) * sizeof(float)));
				CHECK(kuMemAlloc(&dout, sizeof(hout)));
				CHECK(kuMemcpyHtoD(dx, hx, (size_t)(off + n) * sizeof(float)));
				CHECK(kuMemcpyHtoD(dout, hout, sizeof(hout)));
				CUfunction fn;
				CHECK(kuModuleGetFunction(&fn, cmod, "custom_argmin_offset"));
				void *args[5] = { &dx, &off, &n, &dout, &out_idx };
				CHECK(kuLaunchKernel(fn, 1, 1, 1, 1024, 1, 1, 0, NULL, args, NULL));
				CHECK(kuCtxSynchronize());
				CHECK(kuMemcpyDtoH(hout, dout, sizeof(hout)));
				printf("  %s: custom_argmin_offset(5-param,8-core split) got=%d expect=%d\n",
				       hout[out_idx] == exp_i ? "OK" : "FAIL", hout[out_idx], exp_i);
				kuMemFree(dx); kuMemFree(dout); free(hx);
				if (hout[out_idx] != exp_i) return 1;
			}
			{
				int N = 41, K = 137, xoff = 13;
				float *hW = (float *)malloc((size_t)N * K * sizeof(float));
				float *hx = (float *)malloc((size_t)(K + xoff) * sizeof(float));
				float *hb = (float *)malloc((size_t)N * sizeof(float));
				float *hy = (float *)malloc((size_t)N * sizeof(float));
				float *ref = (float *)malloc((size_t)N * sizeof(float));
				for (int i = 0; i < K + xoff; i++) hx[i] = sinf((float)i * 0.09f);
				for (int r = 0; r < N; r++) {
					hb[r] = 0.25f * (float)(r - 20);
					float acc = hb[r];
					for (int k = 0; k < K; k++) {
						hW[r * K + k] = cosf((float)(r * 31 + k) * 0.05f);
						acc += hW[r * K + k] * hx[xoff + k];
					}
					ref[r] = acc;
				}
				CUdeviceptr dW, dx, db, dy;
				CHECK(kuMemAlloc(&dW, (size_t)N * K * sizeof(float)));
				CHECK(kuMemAlloc(&dx, (size_t)(K + xoff) * sizeof(float)));
				CHECK(kuMemAlloc(&db, (size_t)N * sizeof(float)));
				CHECK(kuMemAlloc(&dy, (size_t)N * sizeof(float)));
				CHECK(kuMemcpyHtoD(dW, hW, (size_t)N * K * sizeof(float)));
				CHECK(kuMemcpyHtoD(dx, hx, (size_t)(K + xoff) * sizeof(float)));
				CHECK(kuMemcpyHtoD(db, hb, (size_t)N * sizeof(float)));
				CUfunction fn;
				CHECK(kuModuleGetFunction(&fn, cmod, "custom_warp_dot_bias"));
				void *args[7] = { &dW, &dx, &db, &dy, &N, &K, &xoff };
				CHECK(kuLaunchKernel(fn, 8, 1, 1, 128, 1, 1, 0, NULL, args, NULL));
				CHECK(kuCtxSynchronize());
				CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * sizeof(float)));
				float e = max_err(hy, ref, N);
				printf("  %s: custom_warp_dot_bias(xoff+lane0-bias) max_err=%.3e\n",
				       e < 1e-4f ? "OK" : "FAIL", e);
				kuMemFree(dW); kuMemFree(dx); kuMemFree(db); kuMemFree(dy);
				free(hW); free(hx); free(hb); free(hy); free(ref);
				if (e >= 1e-4f) return 1;
			}
			/* S8 on real A100 IME2: OP_BOR range ([1,8]|[1,8])+[0,7] -> max 22 -> must use I8, not I4! */
			{
				int N = 256, K = 512, nb = K / 32;
				uint8_t *hA = (uint8_t *)malloc((size_t)N * K);
				uint8_t *hB = (uint8_t *)malloc((size_t)N * K);
				uint8_t *hC = (uint8_t *)malloc((size_t)N * K);
				float *hsc = (float *)malloc((size_t)N * nb * sizeof(float));
				float *hx = (float *)malloc((size_t)K * sizeof(float));
				float *hy = (float *)malloc((size_t)N * sizeof(float));
				float *ref = (float *)malloc((size_t)N * sizeof(float));
				for (int i = 0; i < N * K; i++) {
					hA[i] = (uint8_t)((i * 3 + 6) & 7);
					hB[i] = (uint8_t)((i * 5 + 7) & 7);
					hC[i] = (uint8_t)((i * 7 + 5) & 7);
				}
				for (int i = 0; i < N * nb; i++) hsc[i] = 0.05f + 0.01f * (float)(i & 7);
				for (int k = 0; k < K; k++) hx[k] = 0.5f + sinf((float)k * 0.11f);
				for (int r = 0; r < N; r++) {
					float acc = 0.0f;
					for (int b = 0; b < nb; b++) {
						float d = hsc[r * nb + b];
						for (int l = 0; l < 32; l++) {
							int idx = r * K + b * 32 + l;
							int q = (((int)(hA[idx] & 7u) + 1) | ((int)(hB[idx] & 7u) + 1)) + (int)(hC[idx] & 7u);
							acc += d * (float)q * hx[b * 32 + l];
						}
					}
					ref[r] = acc;
				}
				CUdeviceptr dA, dB, dC, dsc, dx, dy;
				CHECK(kuMemAlloc(&dA, (size_t)N * K)); CHECK(kuMemAlloc(&dB, (size_t)N * K));
				CHECK(kuMemAlloc(&dC, (size_t)N * K)); CHECK(kuMemAlloc(&dsc, (size_t)N * nb * 4u));
				CHECK(kuMemAlloc(&dx, (size_t)K * 4u)); CHECK(kuMemAlloc(&dy, (size_t)N * 4u));
				CHECK(kuMemcpyHtoD(dA, hA, (size_t)N * K)); CHECK(kuMemcpyHtoD(dB, hB, (size_t)N * K));
				CHECK(kuMemcpyHtoD(dC, hC, (size_t)N * K)); CHECK(kuMemcpyHtoD(dsc, hsc, (size_t)N * nb * 4u));
				CHECK(kuMemcpyHtoD(dx, hx, (size_t)K * 4u));
				CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_bor_range_qgemv"));
				void *args[8] = { &dA, &dB, &dC, &dsc, &dx, &dy, &N, &K };
				CHECK(kuLaunchKernel(fn, 8, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
				CHECK(kuCtxSynchronize());
				CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * 4u));
				float e = rel_err(hy, ref, N);
				printf("  %s: S8 custom_bor_range_qgemv(A100 IME2 I8, q<=22) rel=%.3e\n",
				       e < 2e-2f ? "OK" : "FAIL", e);
				kuMemFree(dA); kuMemFree(dB); kuMemFree(dC); kuMemFree(dsc); kuMemFree(dx); kuMemFree(dy);
				free(hA); free(hB); free(hC); free(hsc); free(hx); free(hy); free(ref);
				if (e >= 2e-2f) return 1;
			}
			/* S9 on real A100 IME2: scalar-param cache tag hash (same dW, gs=1.0 then gs=2.5!) */
			{
				int N = 256, K = 512, nb = K / 32;
				uint8_t *hW = (uint8_t *)malloc((size_t)N * nb * 18u);
				float *hx = (float *)malloc((size_t)K * 4u);
				float *hy1 = (float *)malloc((size_t)N * 4u);
				float *hy2 = (float *)malloc((size_t)N * 4u);
				float *ref1 = (float *)malloc((size_t)N * 4u);
				float *ref2 = (float *)malloc((size_t)N * 4u);
				for (int r = 0; r < N; r++) {
					for (int b = 0; b < nb; b++) {
						uint8_t *blk = hW + ((size_t)r * nb + b) * 18u;
						uint16_t h = f32_to_f16_sw(0.05f + 0.01f * (float)((r + b) & 7));
						blk[0] = (uint8_t)(h & 0xFFu); blk[1] = (uint8_t)(h >> 8);
						for (int l = 0; l < 16; l++)
							blk[2 + l] = (uint8_t)(((r + b + l) & 0xFu) | ((((r * 3 + l) & 0xFu)) << 4));
					}
				}
				for (int k = 0; k < K; k++) hx[k] = cosf((float)k * 0.09f);
				float gs1 = 1.0f, gs2 = 2.5f;
				for (int r = 0; r < N; r++) {
					float acc = 0.0f;
					for (int b = 0; b < nb; b++) {
						const uint8_t *blk = hW + ((size_t)r * nb + b) * 18u;
						float d = f16_to_f32_sw((uint16_t)blk[0] | ((uint16_t)blk[1] << 8));
						for (int l = 0; l < 16; l++) {
							acc += d * (float)((int)(blk[2 + l] & 0xFu) - 8) * hx[b * 32 + l];
							acc += d * (float)((int)(blk[2 + l] >> 4) - 8) * hx[b * 32 + l + 16];
						}
					}
					ref1[r] = acc * gs1;
					ref2[r] = acc * gs2;
				}
				CUdeviceptr dW, dx, dy;
				CHECK(kuMemAlloc(&dW, (size_t)N * nb * 18u));
				CHECK(kuMemAlloc(&dx, (size_t)K * 4u));
				CHECK(kuMemAlloc(&dy, (size_t)N * 4u));
				CHECK(kuMemcpyHtoD(dW, hW, (size_t)N * nb * 18u));
				CHECK(kuMemcpyHtoD(dx, hx, (size_t)K * 4u));
				CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_inline_i4_scaled_gemv"));
				void *args1[6] = { &dW, &dx, &dy, &N, &K, &gs1 };
				CHECK(kuLaunchKernel(fn, 8, 1, 1, 32, 1, 1, 0, NULL, args1, NULL));
				CHECK(kuCtxSynchronize());
				CHECK(kuMemcpyDtoH(hy1, dy, (size_t)N * 4u));
				void *args2[6] = { &dW, &dx, &dy, &N, &K, &gs2 };
				CHECK(kuLaunchKernel(fn, 8, 1, 1, 32, 1, 1, 0, NULL, args2, NULL));
				CHECK(kuCtxSynchronize());
				CHECK(kuMemcpyDtoH(hy2, dy, (size_t)N * 4u));
				float e1 = rel_err(hy1, ref1, N), e2 = rel_err(hy2, ref2, N);
				float e = e1 > e2 ? e1 : e2;
				printf("  %s: S9 custom_inline_i4_scaled_gemv(A100 IME2 scalar-tag gs=1.0->2.5) rel=%.3e/%.3e\n",
				       e < 2e-2f ? "OK" : "FAIL", e1, e2);
				kuMemFree(dW); kuMemFree(dx); kuMemFree(dy);
				free(hW); free(hx); free(hy1); free(hy2); free(ref1); free(ref2);
				if (e >= 2e-2f) return 1;
			}
			/* S2 + S3 on 8-core A100 split-reduction */
			{
				int n = 4099, base = 500, add_off = 1000, out_s2 = -1, out_s3 = -99;
				float *hx = (float *)malloc((size_t)n * 4u);
				for (int i = 0; i < n; i++) hx[i] = sinf((float)i * 0.07f);
				hx[42] = 999.0f; hx[2719] = 42.5f;
				CUdeviceptr dx, dout;
				CHECK(kuMemAlloc(&dx, (size_t)n * 4u)); CHECK(kuMemAlloc(&dout, 4u));
				CHECK(kuMemcpyHtoD(dx, hx, (size_t)n * 4u));
				CUfunction fn2, fn3;
				CHECK(kuModuleGetFunction(&fn2, cmod, "custom_argmax_slice_base"));
				void *a2[4] = { &dx, &base, &n, &dout };
				CHECK(kuLaunchKernel(fn2, 1, 1, 1, 1024, 1, 1, 0, NULL, a2, NULL));
				CHECK(kuCtxSynchronize());
				CHECK(kuMemcpyDtoH(&out_s2, dout, 4u));
				CHECK(kuModuleGetFunction(&fn3, cmod, "custom_argmax_rhs_expr"));
				void *a3[4] = { &dx, &n, &add_off, &dout };
				CHECK(kuLaunchKernel(fn3, 1, 1, 1, 1024, 1, 1, 0, NULL, a3, NULL));
				CHECK(kuCtxSynchronize());
				CHECK(kuMemcpyDtoH(&out_s3, dout, 4u));
				int ok = (out_s2 == 2719 && out_s3 == 1042);
				printf("  %s: S2/S3 8-core split-red (slice=%d/2719, rhs=%d/1042)\n",
				       ok ? "OK" : "FAIL", out_s2, out_s3);
				kuMemFree(dx); kuMemFree(dout); free(hx);
				if (!ok) return 1;
			}
			/* Canonicalization + __dp4a IME2 hardware verification (1024x1024, 8x A100) */
			{
				int N = 1024, K = 1024, nb = K / 32;
				/* #39: 1-thread/row + bsum + fmaf + sign-ext shift -> IME2 I4 */
				{
					size_t wbytes = (size_t)N * nb * 16u, sbytes = (size_t)N * nb * 4u;
					uint8_t *hW = (uint8_t *)malloc(wbytes);
					float *hS = (float *)malloc(sbytes), *hx = (float *)malloc((size_t)K * 4u);
					float *hy = (float *)malloc((size_t)N * 4u), *ref = (float *)malloc((size_t)N * 4u);
					for (int k = 0; k < K; k++) hx[k] = sinf((float)k * 0.09f) * 0.4f;
					for (int r = 0; r < N; r++) {
						float acc = 0.0f;
						for (int b = 0; b < nb; b++) {
							float d = 0.02f + 0.005f * (float)((r + b) & 7);
							hS[r * nb + b] = d;
							float bsum = 0.0f;
							for (int l = 0; l < 16; l++) {
								uint8_t byte = (uint8_t)(((r * 13 + b * 7 + l * 5) & 0xF) |
								                         (((r * 3 + b * 11 + l * 9) & 0xF) << 4));
								hW[(r * nb + b) * 16 + l] = byte;
								int q0 = ((int)((uint32_t)(byte & 0xFu) << 28)) >> 28;
								int q1 = ((int)((uint32_t)(byte >> 4) << 28)) >> 28;
								bsum += (float)q0 * hx[b * 32 + l] + (float)q1 * hx[b * 32 + l + 16];
							}
							acc += d * bsum;
						}
						ref[r] = acc;
					}
					CUdeviceptr dW, dS, dx, dy;
					CHECK(kuMemAlloc(&dW, wbytes)); CHECK(kuMemAlloc(&dS, sbytes));
					CHECK(kuMemAlloc(&dx, (size_t)K * 4u)); CHECK(kuMemAlloc(&dy, (size_t)N * 4u));
					CHECK(kuMemcpyHtoD(dW, hW, wbytes)); CHECK(kuMemcpyHtoD(dS, hS, sbytes));
					CHECK(kuMemcpyHtoD(dx, hx, (size_t)K * 4u));
					CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_q4_one_thr_row_bsum_fma"));
					void *args[6] = { &dW, &dS, &dx, &dy, &N, &K };
					CHECK(kuLaunchKernel(fn, 32, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double t0 = now_ms();
					for (int it = 0; it < 20; it++)
						CHECK(kuLaunchKernel(fn, 32, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double ms = (now_ms() - t0) / 20.0;
					double gbs = (double)(wbytes + sbytes + (size_t)K * 4u) / (ms * 1e6);
					CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * 4u));
					float re = rel_err(hy, ref, N);
					printf("  %s: #39 q4_1thr_bsum_fma(1024x1024)  : %7.3f ms  (%5.2f GB/s) rel=%.3e\n",
					       re < 2e-2f ? "OK" : "FAIL", ms, gbs, re);
					kuMemFree(dW); kuMemFree(dS); kuMemFree(dx); kuMemFree(dy);
					free(hW); free(hS); free(hx); free(hy); free(ref);
					if (re >= 2e-2f) return 1;
				}
				/* #40: 1-warp/row quantized GEMV -> IME2 I4 */
				{
					size_t wbytes = (size_t)N * nb * 16u, sbytes = (size_t)N * nb * 4u;
					uint8_t *hW = (uint8_t *)malloc(wbytes);
					float *hS = (float *)malloc(sbytes), *hx = (float *)malloc((size_t)K * 4u);
					float *hy = (float *)malloc((size_t)N * 4u), *ref = (float *)malloc((size_t)N * 4u);
					for (int k = 0; k < K; k++) hx[k] = cosf((float)k * 0.07f) * 0.5f;
					for (int r = 0; r < N; r++) {
						float acc = 0.0f;
						for (int b = 0; b < nb; b++) {
							float d = 0.015f + 0.004f * (float)((r + b) & 7);
							hS[r * nb + b] = d;
							for (int l = 0; l < 16; l++) {
								uint8_t byte = (uint8_t)(((r * 17 + b * 5 + l * 3) & 0xF) |
								                         (((r * 7 + b * 13 + l * 11) & 0xF) << 4));
								hW[(r * nb + b) * 16 + l] = byte;
								acc += (d * (float)((int)(byte & 0xFu) - 8)) * hx[b * 32 + l] +
								       (d * (float)((int)(byte >> 4) - 8)) * hx[b * 32 + l + 16];
							}
						}
						ref[r] = acc;
					}
					CUdeviceptr dW, dS, dx, dy;
					CHECK(kuMemAlloc(&dW, wbytes)); CHECK(kuMemAlloc(&dS, sbytes));
					CHECK(kuMemAlloc(&dx, (size_t)K * 4u)); CHECK(kuMemAlloc(&dy, (size_t)N * 4u));
					CHECK(kuMemcpyHtoD(dW, hW, wbytes)); CHECK(kuMemcpyHtoD(dS, hS, sbytes));
					CHECK(kuMemcpyHtoD(dx, hx, (size_t)K * 4u));
					CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_q4_warp_per_row"));
					void *args[6] = { &dW, &dS, &dx, &dy, &N, &K };
					/* 1024 warps = 32768 threads -> grid=128, block=256 */
					CHECK(kuLaunchKernel(fn, 128, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double t0 = now_ms();
					for (int it = 0; it < 20; it++)
						CHECK(kuLaunchKernel(fn, 128, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double ms = (now_ms() - t0) / 20.0;
					double gbs = (double)(wbytes + sbytes + (size_t)K * 4u) / (ms * 1e6);
					CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * 4u));
					float re = rel_err(hy, ref, N);
					printf("  %s: #40 q4_warp_per_row(1024x1024)  : %7.3f ms  (%5.2f GB/s) rel=%.3e\n",
					       re < 2e-2f ? "OK" : "FAIL", ms, gbs, re);
					kuMemFree(dW); kuMemFree(dS); kuMemFree(dx); kuMemFree(dy);
					free(hW); free(hS); free(hx); free(hy); free(ref);
					if (re >= 2e-2f) return 1;
				}
				/* #41: warp-stride I8 + bsum + bias/ReLU epilogue (disjoint IME2 + aliased guard) */
				{
					size_t wbytes = (size_t)N * (size_t)K, sbytes = (size_t)N * nb * 4u;
					float alpha = 1.25f;
					int8_t *hW = (int8_t *)malloc(wbytes);
					float *hS = (float *)malloc(sbytes), *hx = (float *)malloc((size_t)K * 4u);
					float *hb = (float *)malloc((size_t)N * 4u), *hy = (float *)malloc((size_t)N * 4u);
					float *hy2 = (float *)malloc((size_t)N * 4u), *ref = (float *)malloc((size_t)N * 4u);
					for (int k = 0; k < K; k++) hx[k] = sinf((float)k * 0.11f) * 0.3f;
					for (int r = 0; r < N; r++) {
						hb[r] = ((r & 1) ? 0.5f : -0.5f) * (float)((r % 7) + 1) * 0.2f;
						float acc = 0.0f;
						for (int b = 0; b < nb; b++) {
							float d = 0.01f + 0.002f * (float)((r + b) & 7);
							hS[r * nb + b] = d;
							float bsum = 0.0f;
							for (int l = 0; l < 32; l++) {
								int8_t q = (int8_t)(((r * 19 + b * 11 + l * 7) % 121) - 60);
								hW[(r * nb + b) * 32 + l] = q;
								bsum += (float)q * hx[b * 32 + l];
							}
							acc += d * bsum;
						}
						float v = acc * alpha + hb[r];
						ref[r] = v > 0.0f ? v : 0.0f;
					}
					CUdeviceptr dW, dS, dx, db, dy;
					CHECK(kuMemAlloc(&dW, wbytes)); CHECK(kuMemAlloc(&dS, sbytes));
					CHECK(kuMemAlloc(&dx, (size_t)K * 4u)); CHECK(kuMemAlloc(&db, (size_t)N * 4u));
					CHECK(kuMemAlloc(&dy, (size_t)N * 4u));
					CHECK(kuMemcpyHtoD(dW, hW, wbytes)); CHECK(kuMemcpyHtoD(dS, hS, sbytes));
					CHECK(kuMemcpyHtoD(dx, hx, (size_t)K * 4u)); CHECK(kuMemcpyHtoD(db, hb, (size_t)N * 4u));
					CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_q8_warp_stride_epilogue"));
					void *args[8] = { &dW, &dS, &dx, &db, &dy, &N, &K, &alpha };
					CHECK(kuLaunchKernel(fn, 8, 1, 1, 128, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double t0 = now_ms();
					for (int it = 0; it < 20; it++)
						CHECK(kuLaunchKernel(fn, 8, 1, 1, 128, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double ms = (now_ms() - t0) / 20.0;
					double gbs = (double)(wbytes + sbytes + (size_t)K * 4u) / (ms * 1e6);
					CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * 4u));
					/* Also test in-place aliased bias == y! */
					CHECK(kuMemcpyHtoD(dy, hb, (size_t)N * 4u));
					void *args_al[8] = { &dW, &dS, &dx, &dy, &dy, &N, &K, &alpha };
					CHECK(kuLaunchKernel(fn, 8, 1, 1, 128, 1, 1, 0, NULL, args_al, NULL));
					CHECK(kuCtxSynchronize());
					CHECK(kuMemcpyDtoH(hy2, dy, (size_t)N * 4u));
					float re1 = rel_err(hy, ref, N), re2 = rel_err(hy2, ref, N);
					printf("  %s: #41 q8_warp_epilogue(1024x1024) : %7.3f ms  (%5.2f GB/s) rel=%.3e/alias=%.3e\n",
					       (re1 < 2e-2f && re2 < 1e-4f) ? "OK" : "FAIL", ms, gbs, re1, re2);
					kuMemFree(dW); kuMemFree(dS); kuMemFree(dx); kuMemFree(db); kuMemFree(dy);
					free(hW); free(hS); free(hx); free(hb); free(hy); free(hy2); free(ref);
					if (re1 >= 2e-2f || re2 >= 1e-4f) return 1;
				}
				/* #43: llama.cpp-style explicit __dp4a GEMV -> IME2 kfe_spacemit_ime2_i8_q8x (ZERO quant loss!) */
				{
					size_t wbytes = (size_t)N * (size_t)K, sbytes = (size_t)N * nb * 4u;
					int8_t *hW = (int8_t *)malloc(wbytes), *hX = (int8_t *)malloc((size_t)K);
					float *hSw = (float *)malloc(sbytes), *hSx = (float *)malloc((size_t)nb * 4u);
					float *hb = (float *)malloc((size_t)N * 4u), *hy = (float *)malloc((size_t)N * 4u);
					float *ref = (float *)malloc((size_t)N * 4u);
					for (int b = 0; b < nb; b++) hSx[b] = 0.02f + 0.003f * (float)(b & 7);
					for (int k = 0; k < K; k++) hX[k] = (int8_t)(((k * 13) % 121) - 60);
					for (int r = 0; r < N; r++) {
						hb[r] = 0.1f * (float)(r - 512);
						float acc = 0.0f;
						for (int b = 0; b < nb; b++) {
							float dw = 0.015f + 0.004f * (float)((r + b) & 7);
							hSw[r * nb + b] = dw;
							int isum = 0;
							for (int l = 0; l < 32; l++) {
								int8_t q = (int8_t)(((r * 23 + b * 17 + l * 5) % 121) - 60);
								hW[(r * nb + b) * 32 + l] = q;
								isum += (int)q * (int)hX[b * 32 + l];
							}
							acc += dw * hSx[b] * (float)isum;
						}
						ref[r] = acc + hb[r];
					}
					CUdeviceptr dW, dSw, dX, dSx, db, dy;
					CHECK(kuMemAlloc(&dW, wbytes)); CHECK(kuMemAlloc(&dSw, sbytes));
					CHECK(kuMemAlloc(&dX, (size_t)K)); CHECK(kuMemAlloc(&dSx, (size_t)nb * 4u));
					CHECK(kuMemAlloc(&db, (size_t)N * 4u)); CHECK(kuMemAlloc(&dy, (size_t)N * 4u));
					CHECK(kuMemcpyHtoD(dW, hW, wbytes)); CHECK(kuMemcpyHtoD(dSw, hSw, sbytes));
					CHECK(kuMemcpyHtoD(dX, hX, (size_t)K)); CHECK(kuMemcpyHtoD(dSx, hSx, (size_t)nb * 4u));
					CHECK(kuMemcpyHtoD(db, hb, (size_t)N * 4u));
					CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_dp4a_q8_gemv"));
					void *args[8] = { &dW, &dSw, &dX, &dSx, &db, &dy, &N, &K };
					CHECK(kuLaunchKernel(fn, 32, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double t0 = now_ms();
					for (int it = 0; it < 20; it++)
						CHECK(kuLaunchKernel(fn, 32, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double ms = (now_ms() - t0) / 20.0;
					double gbs = (double)(wbytes + sbytes + (size_t)K) / (ms * 1e6);
					CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * 4u));
					float re = rel_err(hy, ref, N);
					printf("  %s: #43 dp4a_q8_gemv(1024x1024,IME2): %7.3f ms  (%5.2f GB/s) rel=%.3e\n",
					       re < 1e-3f ? "OK" : "FAIL", ms, gbs, re);
					kuMemFree(dW); kuMemFree(dSw); kuMemFree(dX); kuMemFree(dSx); kuMemFree(db); kuMemFree(dy);
					free(hW); free(hX); free(hSw); free(hSx); free(hb); free(hy); free(ref);
					if (re >= 1e-3f) return 1;
				}
				/* #44: Hand-written scalar int8_t x int8_t block-dot -> IME2 kfe_spacemit_ime2_i8_q8x */
				{
					size_t wbytes = (size_t)N * (size_t)K, sbytes = (size_t)N * nb * 4u;
					int8_t *hW = (int8_t *)malloc(wbytes), *hX = (int8_t *)malloc((size_t)K);
					float *hSw = (float *)malloc(sbytes), *hSx = (float *)malloc((size_t)nb * 4u);
					float *hy = (float *)malloc((size_t)N * 4u), *ref = (float *)malloc((size_t)N * 4u);
					for (int b = 0; b < nb; b++) hSx[b] = 0.025f + 0.004f * (float)(b & 7);
					for (int k = 0; k < K; k++) hX[k] = (int8_t)(((k * 19 + 5) % 121) - 60);
					for (int r = 0; r < N; r++) {
						float acc = 0.0f;
						for (int b = 0; b < nb; b++) {
							float dw = 0.012f + 0.003f * (float)((r + b) & 7);
							hSw[r * nb + b] = dw;
							int isum = 0;
							for (int l = 0; l < 32; l++) {
								int8_t q = (int8_t)(((r * 17 + b * 29 + l * 7) % 121) - 60);
								hW[(r * nb + b) * 32 + l] = q;
								isum += (int)q * (int)hX[b * 32 + l];
							}
							acc += dw * hSx[b] * (float)isum;
						}
						ref[r] = acc;
					}
					CUdeviceptr dW, dSw, dX, dSx, dy;
					CHECK(kuMemAlloc(&dW, wbytes)); CHECK(kuMemAlloc(&dSw, sbytes));
					CHECK(kuMemAlloc(&dX, (size_t)K)); CHECK(kuMemAlloc(&dSx, (size_t)nb * 4u));
					CHECK(kuMemAlloc(&dy, (size_t)N * 4u));
					CHECK(kuMemcpyHtoD(dW, hW, wbytes)); CHECK(kuMemcpyHtoD(dSw, hSw, sbytes));
					CHECK(kuMemcpyHtoD(dX, hX, (size_t)K)); CHECK(kuMemcpyHtoD(dSx, hSx, (size_t)nb * 4u));
					CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_i8_scalar_block_gemv"));
					void *args[7] = { &dW, &dSw, &dX, &dSx, &dy, &N, &K };
					CHECK(kuLaunchKernel(fn, 32, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double t0 = now_ms();
					for (int it = 0; it < 20; it++)
						CHECK(kuLaunchKernel(fn, 32, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double ms = (now_ms() - t0) / 20.0;
					double gbs = (double)(wbytes + sbytes + (size_t)K) / (ms * 1e6);
					CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * 4u));
					float re = rel_err(hy, ref, N);
					printf("  %s: #44 i8_scalar_blk(1024x1024,IME2) : %7.3f ms  (%5.2f GB/s) rel=%.3e\n",
					       re < 1e-3f ? "OK" : "FAIL", ms, gbs, re);
					kuMemFree(dW); kuMemFree(dSw); kuMemFree(dX); kuMemFree(dSx); kuMemFree(dy);
					free(hW); free(hX); free(hSw); free(hSx); free(hy); free(ref);
					if (re >= 1e-3f) return 1;
				}
				/* #45: Manually unrolled 4x __dp4a -> IME2 kfe_spacemit_ime2_i8_q8x */
				{
					int nb16 = K / 16;
					size_t wbytes = (size_t)N * (size_t)K, sbytes = (size_t)N * nb16 * 4u;
					int8_t *hW = (int8_t *)malloc(wbytes), *hX = (int8_t *)malloc((size_t)K);
					float *hSw = (float *)malloc(sbytes), *hSx = (float *)malloc((size_t)nb16 * 4u);
					float *hy = (float *)malloc((size_t)N * 4u), *ref = (float *)malloc((size_t)N * 4u);
					for (int b = 0; b < nb16; b++) hSx[b] = 0.018f + 0.002f * (float)(b & 7);
					for (int k = 0; k < K; k++) hX[k] = (int8_t)(((k * 11 + 3) % 121) - 60);
					for (int r = 0; r < N; r++) {
						float acc = 0.0f;
						for (int b = 0; b < nb16; b++) {
							float dw = 0.015f + 0.005f * (float)((r * 3 + b) & 7);
							hSw[r * nb16 + b] = dw;
							int isum = 0;
							for (int l = 0; l < 16; l++) {
								int8_t q = (int8_t)(((r * 13 + b * 23 + l * 11) % 121) - 60);
								hW[(r * nb16 + b) * 16 + l] = q;
								isum += (int)q * (int)hX[b * 16 + l];
							}
							acc += dw * hSx[b] * (float)isum;
						}
						ref[r] = acc;
					}
					CUdeviceptr dW, dSw, dX, dSx, dy;
					CHECK(kuMemAlloc(&dW, wbytes)); CHECK(kuMemAlloc(&dSw, sbytes));
					CHECK(kuMemAlloc(&dX, (size_t)K)); CHECK(kuMemAlloc(&dSx, (size_t)nb16 * 4u));
					CHECK(kuMemAlloc(&dy, (size_t)N * 4u));
					CHECK(kuMemcpyHtoD(dW, hW, wbytes)); CHECK(kuMemcpyHtoD(dSw, hSw, sbytes));
					CHECK(kuMemcpyHtoD(dX, hX, (size_t)K)); CHECK(kuMemcpyHtoD(dSx, hSx, (size_t)nb16 * 4u));
					CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_dp4a_unrolled_gemv"));
					void *args[7] = { &dW, &dSw, &dX, &dSx, &dy, &N, &K };
					CHECK(kuLaunchKernel(fn, 32, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double t0 = now_ms();
					for (int it = 0; it < 20; it++)
						CHECK(kuLaunchKernel(fn, 32, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double ms = (now_ms() - t0) / 20.0;
					double gbs = (double)(wbytes + sbytes + (size_t)K) / (ms * 1e6);
					CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * 4u));
					float re = rel_err(hy, ref, N);
					printf("  %s: #45 dp4a_unrolled(1024x1024,IME2) : %7.3f ms  (%5.2f GB/s) rel=%.3e\n",
					       re < 1e-3f ? "OK" : "FAIL", ms, gbs, re);
					kuMemFree(dW); kuMemFree(dSw); kuMemFree(dX); kuMemFree(dSx); kuMemFree(dy);
					free(hW); free(hX); free(hSw); free(hSx); free(hy); free(ref);
					if (re >= 1e-3f) return 1;
				}
				/* #46: Single flat loop scalar int8_t x int8_t (K=1024 IME2 + K=500 fallback) */
				{
					size_t wbytes = (size_t)N * (size_t)K;
					float scale = 0.0025f;
					int8_t *hW = (int8_t *)malloc(wbytes), *hX = (int8_t *)malloc((size_t)K);
					float *hb = (float *)malloc((size_t)N * 4u), *hy = (float *)malloc((size_t)N * 4u);
					float *ref = (float *)malloc((size_t)N * 4u);
					for (int k = 0; k < K; k++) hX[k] = (int8_t)(((k * 17 + 7) % 121) - 60);
					for (int r = 0; r < N; r++) {
						hb[r] = 0.25f * (float)(r - 512);
						int isum = 0;
						for (int k = 0; k < K; k++) {
							int8_t q = (int8_t)(((r * 29 + k * 13) % 121) - 60);
							hW[(size_t)r * K + k] = q;
							isum += (int)q * (int)hX[k];
						}
						ref[r] = (float)isum * scale + hb[r];
					}
					CUdeviceptr dW, dX, db, dy;
					CHECK(kuMemAlloc(&dW, wbytes)); CHECK(kuMemAlloc(&dX, (size_t)K));
					CHECK(kuMemAlloc(&db, (size_t)N * 4u)); CHECK(kuMemAlloc(&dy, (size_t)N * 4u));
					CHECK(kuMemcpyHtoD(dW, hW, wbytes)); CHECK(kuMemcpyHtoD(dX, hX, (size_t)K));
					CHECK(kuMemcpyHtoD(db, hb, (size_t)N * 4u));
					CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_i8_flat_loop_gemv"));
					void *args[7] = { &dW, &dX, &db, &dy, &N, &K, &scale };
					CHECK(kuLaunchKernel(fn, 32, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double t0 = now_ms();
					for (int it = 0; it < 20; it++)
						CHECK(kuLaunchKernel(fn, 32, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double ms = (now_ms() - t0) / 20.0;
					double gbs = (double)(wbytes + (size_t)K) / (ms * 1e6);
					CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * 4u));
					float re1 = rel_err(hy, ref, N);
					/* Also test K=500 (not multiple of 16 -> safe scalar fallback) */
					int K500 = 500;
					for (int r = 0; r < N; r++) {
						int isum = 0;
						for (int k = 0; k < K500; k++)
							isum += (int)hW[(size_t)r * K500 + k] * (int)hX[k];
						ref[r] = (float)isum * scale + hb[r];
					}
					void *args500[7] = { &dW, &dX, &db, &dy, &N, &K500, &scale };
					CHECK(kuLaunchKernel(fn, 32, 1, 1, 32, 1, 1, 0, NULL, args500, NULL));
					CHECK(kuCtxSynchronize());
					CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * 4u));
					float re2 = rel_err(hy, ref, N);
					printf("  %s: #46 i8_flat_loop(1024x1024,IME2)  : %7.3f ms  (%5.2f GB/s) rel=%.3e/K500=%.3e\n",
					       (re1 < 1e-4f && re2 < 1e-5f) ? "OK" : "FAIL", ms, gbs, re1, re2);
					kuMemFree(dW); kuMemFree(dX); kuMemFree(db); kuMemFree(dy);
					free(hW); free(hX); free(hb); free(hy); free(ref);
					if (re1 >= 1e-4f || re2 >= 1e-5f) return 1;
				}
				/* #47: Single flat warp-per-row __dp4a GEMV -> IME2 kfe_spacemit_ime2_i8_q8x */
				{
					int K4 = K / 4;
					size_t wbytes = (size_t)N * (size_t)K;
					float scale = 0.0015f;
					int8_t *hW = (int8_t *)malloc(wbytes), *hX = (int8_t *)malloc((size_t)K);
					float *hy = (float *)malloc((size_t)N * 4u), *ref = (float *)malloc((size_t)N * 4u);
					for (int k = 0; k < K; k++) hX[k] = (int8_t)(((k * 23 + 11) % 121) - 60);
					for (int r = 0; r < N; r++) {
						int isum = 0;
						for (int k = 0; k < K; k++) {
							int8_t q = (int8_t)(((r * 31 + k * 7) % 121) - 60);
							hW[(size_t)r * K + k] = q;
							isum += (int)q * (int)hX[k];
						}
						ref[r] = (float)isum * scale;
					}
					CUdeviceptr dW, dX, dy;
					CHECK(kuMemAlloc(&dW, wbytes)); CHECK(kuMemAlloc(&dX, (size_t)K));
					CHECK(kuMemAlloc(&dy, (size_t)N * 4u));
					CHECK(kuMemcpyHtoD(dW, hW, wbytes)); CHECK(kuMemcpyHtoD(dX, hX, (size_t)K));
					CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_dp4a_flat_warp_gemv"));
					void *args[6] = { &dW, &dX, &dy, &N, &K4, &scale };
					CHECK(kuLaunchKernel(fn, 128, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double t0 = now_ms();
					for (int it = 0; it < 20; it++)
						CHECK(kuLaunchKernel(fn, 128, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double ms = (now_ms() - t0) / 20.0;
					double gbs = (double)(wbytes + (size_t)K) / (ms * 1e6);
					CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * 4u));
					float re = rel_err(hy, ref, N);
					printf("  %s: #47 dp4a_flat_warp(1024x1024,IME2): %7.3f ms  (%5.2f GB/s) rel=%.3e\n",
					       re < 1e-4f ? "OK" : "FAIL", ms, gbs, re);
					kuMemFree(dW); kuMemFree(dX); kuMemFree(dy);
					free(hW); free(hX); free(hy); free(ref);
					if (re >= 1e-4f) return 1;
				}
				/* #51: P0-4 unrolled __dp4a reusing single `int w` -> IME2 i8_q8x */
				{
					int nb16 = K / 16;
					size_t wbytes = (size_t)N * (size_t)K, sbytes = (size_t)N * nb16 * 4u;
					int8_t *hW = (int8_t *)malloc(wbytes), *hX = (int8_t *)malloc((size_t)K);
					float *hSw = (float *)malloc(sbytes), *hSx = (float *)malloc((size_t)nb16 * 4u);
					float *hy = (float *)malloc((size_t)N * 4u), *ref = (float *)malloc((size_t)N * 4u);
					for (int b = 0; b < nb16; b++) hSx[b] = 0.02f + 0.003f * (float)(b & 7);
					for (int k = 0; k < K; k++) hX[k] = (int8_t)(((k * 17 + 9) % 121) - 60);
					for (int r = 0; r < N; r++) {
						float acc = 0.0f;
						for (int b = 0; b < nb16; b++) {
							float dw = 0.014f + 0.004f * (float)((r + b * 3) & 7);
							hSw[r * nb16 + b] = dw;
							int isum = 0;
							for (int l = 0; l < 16; l++) {
								int8_t q = (int8_t)(((r * 23 + b * 13 + l * 7) % 121) - 60);
								hW[(r * nb16 + b) * 16 + l] = q;
								isum += (int)q * (int)hX[b * 16 + l];
							}
							acc += (dw * hSx[b]) * (float)isum;
						}
						ref[r] = acc;
					}
					CUdeviceptr dW, dSw, dX, dSx, dy;
					CHECK(kuMemAlloc(&dW, wbytes)); CHECK(kuMemAlloc(&dSw, sbytes));
					CHECK(kuMemAlloc(&dX, (size_t)K)); CHECK(kuMemAlloc(&dSx, (size_t)nb16 * 4u));
					CHECK(kuMemAlloc(&dy, (size_t)N * 4u));
					CHECK(kuMemcpyHtoD(dW, hW, wbytes)); CHECK(kuMemcpyHtoD(dSw, hSw, sbytes));
					CHECK(kuMemcpyHtoD(dX, hX, (size_t)K)); CHECK(kuMemcpyHtoD(dSx, hSx, (size_t)nb16 * 4u));
					CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_p0_4_unrolled_reuse_w"));
					void *args[7] = { &dW, &dSw, &dX, &dSx, &dy, &N, &K };
					CHECK(kuLaunchKernel(fn, 32, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double t0 = now_ms();
					for (int it = 0; it < 20; it++)
						CHECK(kuLaunchKernel(fn, 32, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double ms = (now_ms() - t0) / 20.0;
					double gbs = (double)(wbytes + sbytes + (size_t)K) / (ms * 1e6);
					CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * 4u));
					float re = rel_err(hy, ref, N);
					printf("  %s: #51 P0-4 unrolled_reuse_w(IME2)  : %7.3f ms  (%5.2f GB/s) rel=%.3e\n",
					       re < 1e-3f ? "OK" : "FAIL", ms, gbs, re);
					kuMemFree(dW); kuMemFree(dSw); kuMemFree(dX); kuMemFree(dSx); kuMemFree(dy);
					free(hW); free(hX); free(hSw); free(hSx); free(hy); free(ref);
					if (re >= 1e-3f) return 1;
				}
				/* #52: P0-5 __dp4a local sx/ds -> IME2 i8_q8x */
				{
					size_t wbytes = (size_t)N * (size_t)K, sbytes = (size_t)N * nb * 4u;
					int8_t *hW = (int8_t *)malloc(wbytes), *hX = (int8_t *)malloc((size_t)K);
					float *hSw = (float *)malloc(sbytes), *hSx = (float *)malloc((size_t)nb * 4u);
					float *hy = (float *)malloc((size_t)N * 4u), *ref = (float *)malloc((size_t)N * 4u);
					for (int b = 0; b < nb; b++) hSx[b] = 0.03f + 0.002f * (float)(b & 7);
					for (int k = 0; k < K; k++) hX[k] = (int8_t)(((k * 13 + 7) % 121) - 60);
					for (int r = 0; r < N; r++) {
						float acc = 0.0f;
						for (int b = 0; b < nb; b++) {
							float dw = 0.011f + 0.005f * (float)((r * 5 + b) & 7);
							hSw[r * nb + b] = dw;
							int isum = 0;
							for (int l = 0; l < 32; l++) {
								int8_t q = (int8_t)(((r * 19 + b * 29 + l * 3) % 121) - 60);
								hW[(r * nb + b) * 32 + l] = q;
								isum += (int)q * (int)hX[b * 32 + l];
							}
							acc += (dw * hSx[b]) * (float)isum;
						}
						ref[r] = acc;
					}
					CUdeviceptr dW, dSw, dX, dSx, dy;
					CHECK(kuMemAlloc(&dW, wbytes)); CHECK(kuMemAlloc(&dSw, sbytes));
					CHECK(kuMemAlloc(&dX, (size_t)K)); CHECK(kuMemAlloc(&dSx, (size_t)nb * 4u));
					CHECK(kuMemAlloc(&dy, (size_t)N * 4u));
					CHECK(kuMemcpyHtoD(dW, hW, wbytes)); CHECK(kuMemcpyHtoD(dSw, hSw, sbytes));
					CHECK(kuMemcpyHtoD(dX, hX, (size_t)K)); CHECK(kuMemcpyHtoD(dSx, hSx, (size_t)nb * 4u));
					CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_p0_5_dp4a_local_sx"));
					void *args[7] = { &dW, &dSw, &dX, &dSx, &dy, &N, &K };
					CHECK(kuLaunchKernel(fn, 32, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double t0 = now_ms();
					for (int it = 0; it < 20; it++)
						CHECK(kuLaunchKernel(fn, 32, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double ms = (now_ms() - t0) / 20.0;
					double gbs = (double)(wbytes + sbytes + (size_t)K) / (ms * 1e6);
					CHECK(kuMemcpyDtoH(hy, dy, (size_t)N * 4u));
					float re = rel_err(hy, ref, N);
					printf("  %s: #52 P0-5 dp4a_local_sx(IME2)     : %7.3f ms  (%5.2f GB/s) rel=%.3e\n",
					       re < 1e-3f ? "OK" : "FAIL", ms, gbs, re);
					kuMemFree(dW); kuMemFree(dSw); kuMemFree(dX); kuMemFree(dSx); kuMemFree(dy);
					free(hW); free(hX); free(hSw); free(hSx); free(hy); free(ref);
					if (re >= 1e-3f) return 1;
				}
				/* #55a: P1-2 exact >2^24 int32 flat dot (512B pure-int32 IME2, ZERO LSB loss!) */
				{
					int N2 = 400, K2 = 2048, base = 33032000;
					size_t wbytes = (size_t)N2 * (size_t)K2;
					int8_t *hW = (int8_t *)malloc(wbytes), *hX = (int8_t *)malloc((size_t)K2);
					float *hy = (float *)malloc((size_t)N2 * 4u), *ref = (float *)malloc((size_t)N2 * 4u);
					for (int k = 0; k < K2; k++) hX[k] = 127;
					for (int r = 0; r < N2; r++) {
						int isum = 0;
						for (int k = 0; k < K2; k++) {
							int8_t q = (k == 0) ? (int8_t)(127 - (r & 1)) : 127;
							hW[(size_t)r * K2 + k] = q;
							isum += (int)q * (int)hX[k];
						}
						ref[r] = (float)(isum - base);
					}
					CUdeviceptr dW, dX, dy;
					CHECK(kuMemAlloc(&dW, wbytes)); CHECK(kuMemAlloc(&dX, (size_t)K2));
					CHECK(kuMemAlloc(&dy, (size_t)N2 * 4u));
					CHECK(kuMemcpyHtoD(dW, hW, wbytes)); CHECK(kuMemcpyHtoD(dX, hX, (size_t)K2));
					CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_p1_2_i32_exact_gt24"));
					void *args[6] = { &dW, &dX, &dy, &N2, &K2, &base };
					/* N2=400 (non-32-aligned per core on 8 cores: tests BOTH P1-1 & P1-2!) */
					CHECK(kuLaunchKernel(fn, 13, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double t0 = now_ms();
					for (int it = 0; it < 20; it++)
						CHECK(kuLaunchKernel(fn, 13, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double ms = (now_ms() - t0) / 20.0;
					double gbs = (double)(wbytes + (size_t)K2) / (ms * 1e6);
					CHECK(kuMemcpyDtoH(hy, dy, (size_t)N2 * 4u));
					float me = max_err(hy, ref, N2);
					printf("  %s: #55a P1-1+P1-2 i32_gt24(400x2048): %7.3f ms  (%5.2f GB/s) max_err=%.3e\n",
					       me == 0.0f ? "OK" : "FAIL", ms, gbs, me);
					kuMemFree(dW); kuMemFree(dX); kuMemFree(dy);
					free(hW); free(hX); free(hy); free(ref);
					if (me != 0.0f) return 1;
				}
				/* #55b: P1-3 4-way factored bsum[4] + P1-1 non-32-per-core N=400 on 8x A100 */
				{
					int N4 = 400, nb4 = K / 128;
					size_t wbytes = (size_t)N4 * (size_t)K, sbytes = (size_t)N4 * nb4 * 4u * 4u;
					int8_t *hW = (int8_t *)malloc(wbytes);
					float *hS = (float *)malloc(sbytes), *hx = (float *)malloc((size_t)K * 4u);
					float *hy = (float *)malloc((size_t)N4 * 4u), *ref = (float *)malloc((size_t)N4 * 4u);
					for (int k = 0; k < K; k++) hx[k] = sinf((float)k * 0.07f) * 0.4f;
					for (int r = 0; r < N4; r++) {
						float acc = 0.0f;
						for (int b = 0; b < nb4; b++) {
							float *sb = hS + ((size_t)r * nb4 + b) * 4;
							for (int s = 0; s < 4; s++) sb[s] = 0.01f + 0.004f * (float)((r + b * 3 + s) & 7);
							float a[4] = { 0, 0, 0, 0 };
							for (int l = 0; l < 32; l++) {
								for (int s = 0; s < 4; s++) {
									int8_t q = (int8_t)(((r * 19 + b * 11 + s * 7 + l * 5) % 121) - 60);
									hW[((size_t)r * nb4 + b) * 128 + s * 32 + l] = q;
									a[s] += (float)q * hx[b * 128 + s * 32 + l];
								}
							}
							for (int s = 0; s < 4; s++) acc += sb[s] * a[s];
						}
						ref[r] = acc;
					}
					CUdeviceptr dW, dS, dx, dy;
					CHECK(kuMemAlloc(&dW, wbytes)); CHECK(kuMemAlloc(&dS, sbytes));
					CHECK(kuMemAlloc(&dx, (size_t)K * 4u)); CHECK(kuMemAlloc(&dy, (size_t)N4 * 4u));
					CHECK(kuMemcpyHtoD(dW, hW, wbytes)); CHECK(kuMemcpyHtoD(dS, hS, sbytes));
					CHECK(kuMemcpyHtoD(dx, hx, (size_t)K * 4u));
					CUfunction fn; CHECK(kuModuleGetFunction(&fn, cmod, "custom_p1_3_multi_bsum4"));
					void *args[6] = { &dW, &dS, &dx, &dy, &N4, &K };
					CHECK(kuLaunchKernel(fn, 13, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double t0 = now_ms();
					for (int it = 0; it < 20; it++)
						CHECK(kuLaunchKernel(fn, 13, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
					CHECK(kuCtxSynchronize());
					double ms = (now_ms() - t0) / 20.0;
					double gbs = (double)(wbytes + sbytes + (size_t)K * 4u) / (ms * 1e6);
					CHECK(kuMemcpyDtoH(hy, dy, (size_t)N4 * 4u));
					float re = rel_err(hy, ref, N4);
					printf("  %s: #55b P1-1+P1-3 bsum4(400x1024)   : %7.3f ms  (%5.2f GB/s) rel=%.3e\n",
					       re < 2e-2f ? "OK" : "FAIL", ms, gbs, re);
					kuMemFree(dW); kuMemFree(dS); kuMemFree(dx); kuMemFree(dy);
					free(hW); free(hS); free(hx); free(hy); free(ref);
					if (re >= 2e-2f) return 1;
				}
			}
		}
		CHECK(kuModuleUnload(cmod));
	}

	CHECK(kuCtxDestroy(ctx));
	printf("K3_RVK_CHECK_ALL_PASSED\n");
	return 0;
}
