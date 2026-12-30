/*
 * vec_add.c - apple/m4 Apple AGX (M4 G16G) KUDA BSP on-board test.
 * Exercises the kernels the kudacc-m4 Apple9 subset admits (no shared memory, no
 * warp shuffle, <= 7 package resources): elementwise ops, rope, gelu and the quantized
 * gemv/row families, each checked against an independent CPU reference.
 * Every launch rides the real agx_dispatch_kllm path (no CPU-sim downgrade).
 *
 * Build: make -C hardwares/apple/m4/system/libs/kuda ARCH=aarch64 HW=m4 test
 * Run on board: /bin/kuda_vec_add   (expects /lib/kuda/ops.m4)
 */
#include <kuda.h>
#include <ewoksys/klog.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* klog only reaches the UART console; this test is verified over ssh exec,
 * so mirror the test log to stdout (unbuffered in main, so a mid-run abort
 * still leaves the preceding lines in the ssh capture). */
#define klog(...) printf(__VA_ARGS__)

#define CHECK(call) do { \
	CUresult rc_ = (call); \
	if (rc_ != KUDA_SUCCESS) { \
		const char *s_ = NULL; \
		kuGetErrorString(rc_, &s_); \
		klog("%s:%d: %s (%d)\n", __FILE__, __LINE__, s_ ? s_ : "KUDA error", rc_); \
		return 1; \
	} \
} while (0)

static int run_vec_add(CUmodule mod, unsigned offset)
{
	const unsigned n = 1027;
	const size_t bytes = (n + 1) * sizeof(float);
	CUdeviceptr da, db, dc;
	CHECK(kuMemAlloc(&da, bytes));
	CHECK(kuMemAlloc(&db, bytes));
	CHECK(kuMemAlloc(&dc, bytes));
	float *a = malloc(bytes), *b = malloc(bytes), *out = malloc(bytes);
	if (!a || !b || !out)
		return 1;
	for (unsigned i = 0; i <= n; i++) {
		a[i] = (float)i * 0.25f;
		b[i] = (float)(n - i) * 0.5f;
	}
	memset(out, 0xa5, bytes);
	CHECK(kuMemcpyHtoD(da, a, bytes));
	CHECK(kuMemcpyHtoD(db, b, bytes));
	CHECK(kuMemcpyHtoD(dc, out, bytes));
	da += offset;
	db += offset;
	dc += offset;
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "vec_add"));
	int count = (int)n;
	void *args[] = { &da, &db, &dc, &count };
	CHECK(kuLaunchKernel(fn, (n + 255) / 256, 1, 1, 256, 1, 1,
	                     0, NULL, args, NULL));
	CHECK(kuCtxSynchronize());
	CHECK(kuMemcpyDtoH(out, dc, n * sizeof(float)));
	unsigned bad = n;
	unsigned input_offset = offset / (unsigned)sizeof(float);
	for (unsigned i = 0; i < n; i++) {
		if (out[i] != a[i + input_offset] + b[i + input_offset]) {
			bad = i;
			break;
		}
	}
	if (bad != n) {
		klog("vec_add offset=%u mismatch[%u]: got=%f expected=%f\n",
		       offset, bad, out[bad],
		       a[bad + input_offset] + b[bad + input_offset]);
		return 1;
	}
	klog("vec_add offset=%u: %u values OK\n", offset, n);
	return 0;
}

static int run_eltwise_chain(CUmodule mod)
{
	const int n = 4096;
	CUdeviceptr da, db, dc;
	CHECK(kuMemAlloc(&da, n * sizeof(float)));
	CHECK(kuMemAlloc(&db, n * sizeof(float)));
	CHECK(kuMemAlloc(&dc, n * sizeof(float)));
	float *a = malloc(n * sizeof(float));
	float *b = malloc(n * sizeof(float));
	float *out = malloc(n * sizeof(float));
	if (!a || !b || !out)
		return 1;
	for (int i = 0; i < n; i++) {
		a[i] = (float)((i * 13) % 127) * 0.01f - 0.6f;
		b[i] = (float)((i * 17) % 127) * 0.01f - 0.6f;
	}
	CHECK(kuMemcpyHtoD(da, a, n * sizeof(float)));
	CHECK(kuMemcpyHtoD(db, b, n * sizeof(float)));
	CUfunction add, silu, mul;
	CHECK(kuModuleGetFunction(&add, mod, "vec_add"));
	CHECK(kuModuleGetFunction(&silu, mod, "silu"));
	CHECK(kuModuleGetFunction(&mul, mod, "vec_mul"));
	void *aa[] = { &da, &db, &da, (void *)&n };
	CHECK(kuLaunchKernel(add, (n + 127) / 128, 1, 1, 128, 1, 1,
	                     0, NULL, aa, NULL));
	void *sa[] = { &da, (void *)&n };
	CHECK(kuLaunchKernel(silu, (n + 127) / 128, 1, 1, 128, 1, 1,
	                     0, NULL, sa, NULL));
	void *ma[] = { &da, &db, &dc, (void *)&n };
	CHECK(kuLaunchKernel(mul, (n + 127) / 128, 1, 1, 128, 1, 1,
	                     0, NULL, ma, NULL));
	CHECK(kuMemcpyDtoH(out, dc, n * sizeof(float)));
	for (int i = 0; i < n; i++) {
		double v = a[i] + b[i];
		double expected = v / (1.0 + exp(-v)) * b[i];
		if (fabs(out[i] - expected) > 3e-5) {
			klog("eltwise mismatch[%d]: got=%f expected=%f\n", i, out[i], expected);
			return 1;
		}
	}
	klog("eltwise inplace add/silu/mul n=%d: OK\n", n);
	return 0;
}

static int run_rope(CUmodule mod)
{
	const int rows = 32, cols = 64, heads = 4, pos0 = 0;
	size_t bytes = (size_t)rows * cols * sizeof(float);
	CUdeviceptr dx;
	CHECK(kuMemAlloc(&dx, bytes));
	float *x = malloc(bytes), *out = malloc(bytes);
	if (!x || !out)
		return 1;
	for (int i = 0; i < rows * cols; i++)
		x[i] = (float)((i * 13) % 127) * 0.01f - 0.6f;
	CHECK(kuMemcpyHtoD(dx, x, bytes));
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "rope_neox"));
	float base = 10000.0f;
	void *args[] = { &dx, (void *)&rows, (void *)&cols, (void *)&heads,
	                 (void *)&pos0, &base };
	unsigned threads = rows * (cols / 2);
	CHECK(kuLaunchKernel(fn, (threads + 63) / 64, 1, 1, 64, 1, 1,
	                     0, NULL, args, NULL));
	CHECK(kuMemcpyDtoH(out, dx, bytes));
	for (int r = 0; r < rows; r++) {
		int pos = pos0 + r / heads;
		for (int j = 0; j < cols / 2; j++) {
			double ang = pos * pow(base, -(double)(2 * j) / cols);
			double c = cos(ang), s = sin(ang);
			double x0 = x[r * cols + j], x1 = x[r * cols + j + cols / 2];
			double e0 = x0 * c - x1 * s, e1 = x0 * s + x1 * c;
			if (fabs(out[r * cols + j] - e0) > 5e-5 ||
			    fabs(out[r * cols + j + cols / 2] - e1) > 5e-5) {
				klog("rope rows=%d mismatch row=%d pair=%d: got=%f,%f expected=%f,%f\n",
				     rows, r, j, out[r * cols + j],
				     out[r * cols + j + cols / 2], e0, e1);
				return 1;
			}
		}
	}
	klog("rope rows=%d cols=%d: OK\n", rows, cols);
	return 0;
}

static int run_gelu(CUmodule mod)
{
	CUfunction fn;
	if (kuModuleGetFunction(&fn, mod, "gelu") != KUDA_SUCCESS)
		return 0;
	const int n = 1027;
	float *x = malloc((size_t)n * sizeof(*x));
	float *out = malloc((size_t)n * sizeof(*x));
	if (!x || !out)
		return 1;
	for (int i = 0; i < n; i++)
		x[i] = (float)(i % 251 - 125) * 0.05f;
	CUdeviceptr dx;
	CHECK(kuMemAlloc(&dx, (size_t)n * sizeof(float)));
	CHECK(kuMemcpyHtoD(dx, x, (size_t)n * sizeof(float)));
	void *args[] = { &dx, (void *)&n };
	CHECK(kuLaunchKernel(fn, (n + 127) / 128, 1, 1, 128, 1, 1, 0, NULL, args, NULL));
	CHECK(kuMemcpyDtoH(out, dx, (size_t)n * sizeof(float)));
	for (int i = 0; i < n; i++) {
		float v = x[i];
		float ref = 0.5f * v * (1.0f + tanhf(0.7978845608f * (v + 0.044715f * v * v * v)));
		if (fabsf(out[i] - ref) > 2e-5f * (1.0f + fabsf(ref))) {
			klog("gelu mismatch i=%d: got=%f expected=%f\n", i, out[i], ref);
			return 1;
		}
	}
	kuMemFree(dx);
	free(x); free(out);
	klog("gelu: OK\n");
	return 0;
}

static void q4k_reference(const uint8_t *w, const float *x, float *y, float *tol, int n, int k)
{
	int nb = k / 256;
	for (int row = 0; row < n; row++) {
		double sum = 0.0, mag = 0.0;
		for (int lane = 0; lane < 32; lane++) {
			double acc = 0.0;
			for (int b = 0; b < nb; b++) {
				const uint8_t *blk = w + ((size_t)row * nb + b) * 144;
				const uint8_t *sc = blk + 4;
				for (int j = 0; j < 8; j++) {
					float s, m;
					if (j < 4) {
						s = sc[j] & 63;
						m = sc[4 + j] & 63;
					} else {
						s = (sc[4 + j] & 15) | ((sc[j - 4] >> 6) << 4);
						m = (sc[4 + j] >> 4) | ((sc[j] >> 6) << 4);
					}
					uint8_t q = blk[16 + (j / 2) * 32 + lane];
					int v = (j & 1) ? (q >> 4) : (q & 15);
					double t = ((double)s * v - 0.5 * m) * x[b * 256 + j * 32 + lane];
					acc += t;
					mag += fabs(t);
				}
			}
			sum += acc;
		}
		y[row] = sum;
		tol[row] = (float)(1e-4 * (1.0 + fabs(sum)) + 4.0 * mag / 16777216.0);
	}
}

static int run_q4k_gemv(CUmodule mod)
{
	static const int cases[][2] = {
		{ 1, 256 }, { 2, 256 }, { 3, 2048 }, { 17, 2048 },
		{ 33, 256 }, { 257, 2048 }, { 130, 2048 },
		{ 33, 5632 }, { 2048, 5632 }, { 3, 8192 }, { 3, 8448 }
	};
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "q4k_gemv"));
	for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		int n = cases[c][0], k = cases[c][1];
		size_t wn = (size_t)n * (k / 256) * 144;
		uint8_t *w = malloc(wn);
		float *x = malloc((size_t)k * sizeof(*x));
		float *out = malloc((size_t)n * sizeof(*out));
		float *ref = malloc((size_t)n * sizeof(*ref));
		if (!w || !x || !out || !ref)
			return 1;
		for (size_t i = 0; i < wn; i++)
			w[i] = (uint8_t)(i * 37u + 11u);
		for (size_t i = 0; i < wn; i += 144) {
			w[i] = 0x00; w[i + 1] = 0x3c;
			w[i + 2] = 0x00; w[i + 3] = 0x38;
		}
		for (int i = 0; i < k; i++)
			x[i] = (float)(i % 251 - 125) * 0.005f;
		float *tols = malloc((size_t)n * sizeof(*tols));
		if (!tols)
			return 1;
		q4k_reference(w, x, ref, tols, n, k);
		CUdeviceptr dw, dx, dy;
		CHECK(kuMemAlloc(&dw, wn));
		CHECK(kuMemAlloc(&dx, (size_t)k * sizeof(float)));
		CHECK(kuMemAlloc(&dy, (size_t)n * sizeof(float)));
		CHECK(kuMemcpyHtoD(dw, w, wn));
		CHECK(kuMemcpyHtoD(dx, x, (size_t)k * sizeof(float)));
		void *args[] = { &dw, &dx, &dy, &n, &k };
		CHECK(kuLaunchKernel(fn, (n + 127) / 128, 1, 1,
		                     128, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(out, dy, (size_t)n * sizeof(float)));
		for (int i = 0; i < n; i++) {
			float tol = tols[i];
			if (fabs(out[i] - ref[i]) > tol) {
				klog("q4k_gemv mismatch N=%d K=%d row=%d: got=%f expected=%f tol=%f\n",
				     n, k, i, out[i], ref[i], tol);
				return 1;
			}
		}
		kuMemFree(dw);
		kuMemFree(dx);
		kuMemFree(dy);
		free(w); free(x); free(out); free(ref); free(tols);
		klog("q4k_gemv N=%d K=%d: OK\n", n, k);
	}
	return 0;
}

/* split-K wide-load twin + serial reduce: same N/K matrix plus an nb%S!=0
 * shape (K=2816, nb=11, S=8 -> 3 remainder blocks spread over the leading
 * chunks).  Chunk boundaries differ from the row dot, so the check is the
 * tolerance reference, and guard words past part/y must stay untouched. */
static int optional_fn(CUmodule mod, const char *name, CUfunction *fn);
static int run_q4k_gemv_sk_w(CUmodule mod)
{
	static const int cases[][2] = {
		{ 1, 256 }, { 2, 256 }, { 3, 2048 }, { 17, 2048 },
		{ 33, 256 }, { 257, 2048 }, { 130, 2048 },
		{ 33, 5632 }, { 2048, 5632 }, { 3, 8192 }, { 3, 8448 },
		{ 5, 2816 }
	};
	CUfunction fn, red;
	if (!optional_fn(mod, "q4k_gemv_sk_w", &fn))
		return 0;
	if (!optional_fn(mod, "gemv_sk_red", &red))
		return 0;
	for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		int n = cases[c][0], k = cases[c][1];
		int nb = k / 256, S = 1;
		while (S < 8 && S * 2 <= nb && n * S * 2 <= 1048576)
			S *= 2;
		size_t wn = (size_t)n * nb * 144;
		size_t pn = (size_t)n * S;
		uint8_t *w = malloc(wn);
		float *x = malloc((size_t)k * sizeof(*x));
		float *part = malloc((pn + 8) * sizeof(*part));
		float *out = malloc(((size_t)n + 8) * sizeof(*out));
		float *ref = malloc((size_t)n * sizeof(*ref));
		float *tols = malloc((size_t)n * sizeof(*tols));
		if (!w || !x || !part || !out || !ref || !tols)
			return 1;
		for (size_t i = 0; i < wn; i++)
			w[i] = (uint8_t)(i * 37u + 11u);
		for (size_t i = 0; i < wn; i += 144) {
			w[i] = 0x00; w[i + 1] = 0x3c;
			w[i + 2] = 0x00; w[i + 3] = 0x38;
		}
		for (int i = 0; i < k; i++)
			x[i] = (float)(i % 251 - 125) * 0.005f;
		q4k_reference(w, x, ref, tols, n, k);
		uint32_t gword = 0x7fc00123u;
		for (int i = 0; i < 8; i++) {
			memcpy(&part[pn + i], &gword, 4);
			memcpy(&out[n + i], &gword, 4);
		}
		CUdeviceptr dw, dx, dp, dy;
		CHECK(kuMemAlloc(&dw, wn));
		CHECK(kuMemAlloc(&dx, (size_t)k * sizeof(float)));
		CHECK(kuMemAlloc(&dp, (pn + 8) * sizeof(float)));
		CHECK(kuMemAlloc(&dy, ((size_t)n + 8) * sizeof(float)));
		CHECK(kuMemcpyHtoD(dw, w, wn));
		CHECK(kuMemcpyHtoD(dx, x, (size_t)k * sizeof(float)));
		CHECK(kuMemcpyHtoD(dp, part, (pn + 8) * sizeof(float)));
		CHECK(kuMemcpyHtoD(dy, out, ((size_t)n + 8) * sizeof(float)));
		void *args[] = { &dw, &dx, &dp, &n, &k, &S };
		CHECK(kuLaunchKernel(fn, (int)((pn + 255) / 256), 1, 1,
		                     256, 1, 1, 0, NULL, args, NULL));
		void *rargs[] = { &dp, &dy, &n, &S };
		CHECK(kuLaunchKernel(red, (n + 255) / 256, 1, 1,
		                     256, 1, 1, 0, NULL, rargs, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(part, dp, (pn + 8) * sizeof(float)));
		CHECK(kuMemcpyDtoH(out, dy, ((size_t)n + 8) * sizeof(float)));
		for (int i = 0; i < 8; i++) {
			uint32_t gp, gy;
			memcpy(&gp, &part[pn + i], 4);
			memcpy(&gy, &out[n + i], 4);
			if (gp != gword || gy != gword) {
				klog("q4k_gemv_sk_w guard N=%d K=%d S=%d i=%d: part=%x y=%x\n",
				     n, k, S, i, gp, gy);
				return 1;
			}
		}
		for (int i = 0; i < n; i++) {
			float tol = tols[i];
			if (fabs(out[i] - ref[i]) > tol) {
				klog("q4k_gemv_sk_w mismatch N=%d K=%d S=%d row=%d: got=%f expected=%f tol=%f\n",
				     n, k, S, i, out[i], ref[i], tol);
				return 1;
			}
		}
		kuMemFree(dw);
		kuMemFree(dx);
		kuMemFree(dp);
		kuMemFree(dy);
		free(w); free(x); free(part); free(out); free(ref); free(tols);
		klog("q4k_gemv_sk_w N=%d K=%d S=%d: OK\n", n, k, S);
	}
	return 0;
}

/* SIMD-reduced split-K twin: one 32-lane group per row, S=32 fixed, lane 0
 * stores y[row] (no part buffer / reduce launch).  Same N/K matrix and
 * tolerance reference as sk_w; tree association over 32 chunks is not
 * bit-exact to the serial reduce.  Guard words past y must stay untouched. */
static int run_q4k_gemv_sk_ws(CUmodule mod)
{
	static const int cases[][2] = {
		{ 1, 256 }, { 2, 256 }, { 3, 2048 }, { 17, 2048 },
		{ 33, 256 }, { 257, 2048 }, { 130, 2048 },
		{ 33, 5632 }, { 2048, 5632 }, { 3, 8192 }, { 3, 8448 },
		{ 5, 2816 }
	};
	CUfunction fn;
	if (!optional_fn(mod, "q4k_gemv_sk_ws", &fn))
		return 0;
	for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		int n = cases[c][0], k = cases[c][1];
		int nb = k / 256;
		size_t wn = (size_t)n * nb * 144;
		uint8_t *w = malloc(wn);
		float *x = malloc((size_t)k * sizeof(*x));
		float *out = malloc(((size_t)n + 8) * sizeof(*out));
		float *ref = malloc((size_t)n * sizeof(*ref));
		float *tols = malloc((size_t)n * sizeof(*tols));
		if (!w || !x || !out || !ref || !tols)
			return 1;
		for (size_t i = 0; i < wn; i++)
			w[i] = (uint8_t)(i * 37u + 11u);
		for (size_t i = 0; i < wn; i += 144) {
			w[i] = 0x00; w[i + 1] = 0x3c;
			w[i + 2] = 0x00; w[i + 3] = 0x38;
		}
		for (int i = 0; i < k; i++)
			x[i] = (float)(i % 251 - 125) * 0.005f;
		q4k_reference(w, x, ref, tols, n, k);
		uint32_t gword = 0x7fc00123u;
		for (int i = 0; i < 8; i++)
			memcpy(&out[n + i], &gword, 4);
		CUdeviceptr dw, dx, dy;
		CHECK(kuMemAlloc(&dw, wn));
		CHECK(kuMemAlloc(&dx, (size_t)k * sizeof(float)));
		CHECK(kuMemAlloc(&dy, ((size_t)n + 8) * sizeof(float)));
		CHECK(kuMemcpyHtoD(dw, w, wn));
		CHECK(kuMemcpyHtoD(dx, x, (size_t)k * sizeof(float)));
		CHECK(kuMemcpyHtoD(dy, out, ((size_t)n + 8) * sizeof(float)));
		void *args[] = { &dw, &dx, &dy, &n, &k };
		CHECK(kuLaunchKernel(fn, (n * 32 + 255) / 256, 1, 1,
		                     256, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(out, dy, ((size_t)n + 8) * sizeof(float)));
		for (int i = 0; i < 8; i++) {
			uint32_t gy;
			memcpy(&gy, &out[n + i], 4);
			if (gy != gword) {
				klog("q4k_gemv_sk_ws guard N=%d K=%d i=%d: y=%x\n",
				     n, k, i, gy);
				return 1;
			}
		}
		for (int i = 0; i < n; i++) {
			float tol = tols[i];
			if (fabs(out[i] - ref[i]) > tol) {
				klog("q4k_gemv_sk_ws mismatch N=%d K=%d row=%d: got=%f expected=%f tol=%f\n",
				     n, k, i, out[i], ref[i], tol);
				return 1;
			}
		}
		kuMemFree(dw);
		kuMemFree(dx);
		kuMemFree(dy);
		free(w); free(x); free(out); free(ref); free(tols);
		klog("q4k_gemv_sk_ws N=%d K=%d: OK\n", n, k);
	}
	return 0;
}

/* Shuffle lane-pattern probe: butterfly sum over each 32-lane SIMD group
 * and a single xor-1 exchange.  512 threads = 2 workgroups x 8 groups, so a
 * quad-window (4-lane) or workgroup-wide misinterpretation both fail. */
static int run_shuffle_probe(CUmodule mod)
{
	enum { N = 512 };
	CUfunction fn;
	if (!optional_fn(mod, "shuffle_probe", &fn))
		return 0;
	int a[N], y[N + 8], z[N + 8];
	uint32_t gword = 0x7fc00123u;
	for (int t = 0; t < N; t++)
		a[t] = t * 3 + 1;
	for (int i = 0; i < 8; i++) {
		memcpy(&y[N + i], &gword, 4);
		memcpy(&z[N + i], &gword, 4);
	}
	CUdeviceptr da, dy, dz;
	CHECK(kuMemAlloc(&da, sizeof(a)));
	CHECK(kuMemAlloc(&dy, sizeof(y)));
	CHECK(kuMemAlloc(&dz, sizeof(z)));
	CHECK(kuMemcpyHtoD(da, a, sizeof(a)));
	CHECK(kuMemcpyHtoD(dy, y, sizeof(y)));
	CHECK(kuMemcpyHtoD(dz, z, sizeof(z)));
	void *args[] = { &da, &dy, &dz };
	CHECK(kuLaunchKernel(fn, 2, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
	CHECK(kuCtxSynchronize());
	CHECK(kuMemcpyDtoH(y, dy, sizeof(y)));
	CHECK(kuMemcpyDtoH(z, dz, sizeof(z)));
	for (int i = 0; i < 8; i++) {
		uint32_t gy, gz;
		memcpy(&gy, &y[N + i], 4);
		memcpy(&gz, &z[N + i], 4);
		if (gy != gword || gz != gword) {
			klog("shuffle_probe guard i=%d: y=%x z=%x\n", i, gy, gz);
			return 1;
		}
	}
	for (int t = 0; t < N; t++) {
		int base = t & ~31, sum = 0;
		for (int l = 0; l < 32; l++)
			sum += a[base + l];
		int peer = a[base + ((t & 31) ^ 1)];
		if (y[t] != sum || z[t] != peer) {
			klog("shuffle_probe t=%d: y=%d want=%d z=%d want=%d\n",
			     t, y[t], sum, z[t], peer);
			return 1;
		}
	}
	kuMemFree(da);
	kuMemFree(dy);
	kuMemFree(dz);
	klog("shuffle_probe N=%d: OK\n", N);
	return 0;
}

static void q6k_reference(const uint8_t *w, const float *x, float *y, float *tol, int n, int k)
{
	int nb = k / 256;
	for (int row = 0; row < n; row++) {
		double sum = 0.0, mag = 0.0;
		for (int lane = 0; lane < 32; lane++) {
			double acc = 0.0;
			for (int b = 0; b < nb; b++) {
				const uint8_t *blk = w + ((size_t)row * nb + b) * 210;
				for (int kk = lane; kk < 256; kk += 32) {
					int nn = (kk / 128) * 128;
					int r = kk - nn;
					int slot = r / 32;
					int l = r - slot * 32;
					uint8_t qb = blk[nn / 2 + l + (slot & 1) * 32];
					uint8_t hb = blk[128 + nn / 4 + l];
					int v = slot >= 2 ? (qb >> 4) : (qb & 15);
					v |= ((hb >> (2 * slot)) & 3) << 4;
					int sc = (int8_t)blk[192 + nn / 16 + 2 * slot + l / 16];
					double t = (double)sc * (v - 32) * x[b * 256 + kk];
					acc += t;
					mag += fabs(t);
				}
			}
			sum += acc;
		}
		y[row] = sum;
		tol[row] = (float)(1e-4 * (1.0 + fabs(sum)) + 4.0 * mag / 16777216.0);
	}
}

static int run_q6k_gemv(CUmodule mod)
{
	static const int cases[][2] = {
		{ 1, 256 }, { 2, 256 }, { 3, 2048 }, { 17, 2048 },
		{ 33, 256 }, { 257, 2048 }, { 130, 2048 },
		{ 3, 768 }, { 130, 5632 }, { 3, 8192 }, { 3, 8448 }
	};
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "q6k_gemv"));
	for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		int n = cases[c][0], k = cases[c][1];
		size_t wn = (size_t)n * (k / 256) * 210;
		uint8_t *w = malloc(wn);
		float *x = malloc((size_t)k * sizeof(*x));
		float *out = malloc((size_t)n * sizeof(*out));
		float *ref = malloc((size_t)n * sizeof(*ref));
		if (!w || !x || !out || !ref)
			return 1;
		for (size_t i = 0; i < wn; i++)
			w[i] = (uint8_t)(i * 37u + 11u);
		for (size_t i = 0; i < wn; i += 210) {
			w[i + 208] = 0x00; w[i + 209] = 0x3c;
		}
		for (int i = 0; i < k; i++)
			x[i] = (float)(i % 251 - 125) * 0.005f;
		float *tols = malloc((size_t)n * sizeof(*tols));
		if (!tols)
			return 1;
		q6k_reference(w, x, ref, tols, n, k);
		CUdeviceptr dw, dx, dy;
		CHECK(kuMemAlloc(&dw, (wn + 3) & ~3u));
		CHECK(kuMemAlloc(&dx, (size_t)k * sizeof(float)));
		CHECK(kuMemAlloc(&dy, (size_t)n * sizeof(float)));
		CHECK(kuMemcpyHtoD(dw, w, wn));
		CHECK(kuMemcpyHtoD(dx, x, (size_t)k * sizeof(float)));
		void *args[] = { &dw, &dx, &dy, &n, &k };
		CHECK(kuLaunchKernel(fn, (n + 127) / 128, 1, 1,
		                     128, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(out, dy, (size_t)n * sizeof(float)));
		for (int i = 0; i < n; i++) {
			float tol = tols[i];
			if (!isfinite(out[i]) || fabs(out[i] - ref[i]) > tol) {
				klog("q6k_gemv mismatch N=%d K=%d row=%d: got=%f expected=%f tol=%f\n",
				     n, k, i, out[i], ref[i], tol);
				return 1;
			}
		}
		kuMemFree(dw);
		kuMemFree(dx);
		kuMemFree(dy);
		free(w); free(x); free(out); free(ref); free(tols);
		klog("q6k_gemv N=%d K=%d: OK\n", n, k);
	}
	return 0;
}

static int run_q6k_row(CUmodule mod)
{
	static const int cases[][3] = { { 5, 2048, 3 }, { 3, 256, 2 }, { 4, 4096, 0 }, { 2, 2048, 1 } };
	static const uint16_t halves[] = { 0x3c00, 0x3800, 0x4000, 0xbc00, 0x2e66 };
	static const float scales[] = { 1.0f, 0.5f, 2.0f, -1.0f, 0.099975586f };
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "q6k_row"));
	for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		int n = cases[c][0], k = cases[c][1], tok = cases[c][2], nb = k / 256;
		size_t wn = (size_t)n * nb * 210;
		uint8_t *w = malloc(wn);
		float *out = malloc((size_t)(k + 1) * sizeof(*out));
		if (!w || !out)
			return 1;
		for (size_t i = 0; i < wn; i++)
			w[i] = (uint8_t)(i * 37u + 11u + (i >> 8) * 5u);
		for (size_t i = 0, blk = 0; i < wn; i += 210, blk++) {
			w[i + 208] = (uint8_t)halves[blk % 5];
			w[i + 209] = (uint8_t)(halves[blk % 5] >> 8);
		}
		CUdeviceptr dw, dy;
		CHECK(kuMemAlloc(&dw, (wn + 3) & ~3u));
		CHECK(kuMemAlloc(&dy, (size_t)(k + 1) * sizeof(float)));
		CHECK(kuMemcpyHtoD(dw, w, wn));
		CHECK(kuMemsetD32(dy, 0x7fc00123u, (size_t)k + 1));
		void *args[] = { &dw, &dy, &tok, &k };
		CHECK(kuLaunchKernel(fn, (nb + 63) / 64, 1, 1, 64, 1, 1, 0, NULL, args, NULL));
		CHECK(kuMemcpyDtoH(out, dy, (size_t)(k + 1) * sizeof(float)));
		uint32_t guard;
		memcpy(&guard, &out[k], 4);
		if (guard != 0x7fc00123u) {
			klog("q6k_row K=%d: wrote past the row\n", k);
			return 1;
		}
		for (int b = 0; b < nb; b++) {
			size_t bi = (size_t)tok * nb + b;
			const uint8_t *blk = w + bi * 210;
			for (int kk = 0; kk < 256; kk++) {
				int nn = (kk / 128) * 128;
				int r = kk - nn;
				int slot = r / 32;
				int l = r - slot * 32;
				uint8_t qb = blk[nn / 2 + l + (slot & 1) * 32];
				uint8_t hb = blk[128 + nn / 4 + l];
				int v = slot >= 2 ? (qb >> 4) : (qb & 15);
				v |= ((hb >> (2 * slot)) & 3) << 4;
				int sc = (int8_t)blk[192 + nn / 16 + 2 * slot + l / 16];
				float ref = scales[bi % 5] * (float)sc * (float)(v - 32);
				float got = out[b * 256 + kk];
				if (!(fabsf(got - ref) <= 1e-5f * (1.0f + fabsf(ref)))) {
					klog("q6k_row mismatch K=%d tok=%d i=%d: got=%f expected=%f\n",
					     k, tok, b * 256 + kk, got, ref);
					return 1;
				}
			}
		}
		kuMemFree(dw);
		kuMemFree(dy);
		free(w); free(out);
		klog("q6k_row K=%d tok=%d: OK\n", k, tok);
	}
	return 0;
}

/* fused kernels are optional: older images do not carry them */
static int optional_fn(CUmodule mod, const char *name, CUfunction *fn)
{
	if (kuModuleGetFunction(fn, mod, name) == KUDA_SUCCESS)
		return 1;
	klog("%s: not in image, skipped\n", name);
	return 0;
}

/* 212-byte padded Q6_K layout (engine q6k_repack_pad): the word-load gemv/row
 * twins read aligned uint32 quads.  Same CPU reference as the 210-stride
 * kernels, so a mismatch here isolates the pad path on the real backend. */
static void q6k_pad_repack(uint8_t *dst, const uint8_t *src, size_t nblk)
{
	for (size_t b = 0; b < nblk; b++) {
		memcpy(dst + b * 212, src + b * 210, 210);
		dst[b * 212 + 210] = 0;
		dst[b * 212 + 211] = 0;
	}
}

static int run_q6k_gemvw(CUmodule mod)
{
	static const int cases[][2] = {
		{ 1, 256 }, { 2, 256 }, { 3, 2048 }, { 17, 2048 },
		{ 33, 256 }, { 257, 2048 }, { 130, 2048 },
		{ 3, 768 }, { 130, 5632 }, { 3, 8192 }, { 3, 8448 }
	};
	CUfunction fn;
	if (!optional_fn(mod, "q6k_gemvw", &fn))
		return 0;
	for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		int n = cases[c][0], k = cases[c][1], nb = k / 256;
		size_t wn = (size_t)n * nb * 210, pn = (size_t)n * nb * 212;
		uint8_t *w = malloc(wn), *wp = malloc(pn);
		float *x = malloc((size_t)k * sizeof(*x));
		float *out = malloc((size_t)n * sizeof(*out));
		float *ref = malloc((size_t)n * sizeof(*ref));
		float *tols = malloc((size_t)n * sizeof(*tols));
		if (!w || !wp || !x || !out || !ref || !tols)
			return 1;
		for (size_t i = 0; i < wn; i++)
			w[i] = (uint8_t)(i * 37u + 11u);
		for (size_t i = 0; i < wn; i += 210) {
			w[i + 208] = 0x00; w[i + 209] = 0x3c;
		}
		for (int i = 0; i < k; i++)
			x[i] = (float)(i % 251 - 125) * 0.005f;
		q6k_reference(w, x, ref, tols, n, k);
		q6k_pad_repack(wp, w, (size_t)n * nb);
		CUdeviceptr dw, dx, dy;
		CHECK(kuMemAlloc(&dw, pn));
		CHECK(kuMemAlloc(&dx, (size_t)k * sizeof(float)));
		CHECK(kuMemAlloc(&dy, (size_t)n * sizeof(float)));
		CHECK(kuMemcpyHtoD(dw, wp, pn));
		CHECK(kuMemcpyHtoD(dx, x, (size_t)k * sizeof(float)));
		void *args[] = { &dw, &dx, &dy, &n, &k };
		CHECK(kuLaunchKernel(fn, (n + 127) / 128, 1, 1,
		                     128, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(out, dy, (size_t)n * sizeof(float)));
		int bad = 0;
		for (int i = 0; i < n; i++) {
			if (!isfinite(out[i]) || fabs(out[i] - ref[i]) > tols[i]) {
				if (bad < 4)
					klog("q6k_gemvw mismatch N=%d K=%d row=%d: got=%f expected=%f tol=%f\n",
					     n, k, i, out[i], ref[i], tols[i]);
				bad++;
			}
		}
		kuMemFree(dw); kuMemFree(dx); kuMemFree(dy);
		free(w); free(wp); free(x); free(out); free(ref); free(tols);
		if (bad) {
			klog("q6k_gemvw N=%d K=%d: %d/%d rows wrong\n", n, k, bad, n);
			return 1;
		}
		klog("q6k_gemvw N=%d K=%d: OK\n", n, k);
	}
	return 0;
}

static int run_q6k_roww(CUmodule mod)
{
	static const int cases[][3] = { { 5, 2048, 3 }, { 3, 256, 2 }, { 4, 4096, 0 }, { 2, 2048, 1 } };
	static const uint16_t halves[] = { 0x3c00, 0x3800, 0x4000, 0xbc00, 0x2e66 };
	static const float scales[] = { 1.0f, 0.5f, 2.0f, -1.0f, 0.099975586f };
	CUfunction fn;
	if (!optional_fn(mod, "q6k_roww", &fn))
		return 0;
	for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		int n = cases[c][0], k = cases[c][1], tok = cases[c][2], nb = k / 256;
		size_t wn = (size_t)n * nb * 210, pn = (size_t)n * nb * 212;
		uint8_t *w = malloc(wn), *wp = malloc(pn);
		float *out = malloc((size_t)(k + 1) * sizeof(*out));
		if (!w || !wp || !out)
			return 1;
		for (size_t i = 0; i < wn; i++)
			w[i] = (uint8_t)(i * 37u + 11u + (i >> 8) * 5u);
		for (size_t i = 0, blk = 0; i < wn; i += 210, blk++) {
			w[i + 208] = (uint8_t)halves[blk % 5];
			w[i + 209] = (uint8_t)(halves[blk % 5] >> 8);
		}
		q6k_pad_repack(wp, w, (size_t)n * nb);
		CUdeviceptr dw, dy;
		CHECK(kuMemAlloc(&dw, pn));
		CHECK(kuMemAlloc(&dy, (size_t)(k + 1) * sizeof(float)));
		CHECK(kuMemcpyHtoD(dw, wp, pn));
		CHECK(kuMemsetD32(dy, 0x7fc00123u, (size_t)k + 1));
		void *args[] = { &dw, &dy, &tok, &k };
		CHECK(kuLaunchKernel(fn, (nb + 63) / 64, 1, 1, 64, 1, 1, 0, NULL, args, NULL));
		CHECK(kuMemcpyDtoH(out, dy, (size_t)(k + 1) * sizeof(float)));
		uint32_t guard;
		memcpy(&guard, &out[k], 4);
		if (guard != 0x7fc00123u) {
			klog("q6k_roww K=%d: wrote past the row\n", k);
			return 1;
		}
		int bad = 0;
		for (int b = 0; b < nb; b++) {
			size_t bi = (size_t)tok * nb + b;
			const uint8_t *blk = w + bi * 210;
			for (int kk = 0; kk < 256; kk++) {
				int nn = (kk / 128) * 128;
				int r = kk - nn;
				int slot = r / 32;
				int l = r - slot * 32;
				uint8_t qb = blk[nn / 2 + l + (slot & 1) * 32];
				uint8_t hb = blk[128 + nn / 4 + l];
				int v = slot >= 2 ? (qb >> 4) : (qb & 15);
				v |= ((hb >> (2 * slot)) & 3) << 4;
				int sc = (int8_t)blk[192 + nn / 16 + 2 * slot + l / 16];
				float ref = scales[bi % 5] * (float)sc * (float)(v - 32);
				float got = out[b * 256 + kk];
				if (!(fabsf(got - ref) <= 1e-5f * (1.0f + fabsf(ref)))) {
					if (bad < 4)
						klog("q6k_roww mismatch K=%d tok=%d i=%d: got=%f expected=%f\n",
						     k, tok, b * 256 + kk, got, ref);
					bad++;
				}
			}
		}
		kuMemFree(dw); kuMemFree(dy);
		free(w); free(wp); free(out);
		if (bad) {
			klog("q6k_roww K=%d tok=%d: %d/%d values wrong\n", k, tok, bad, k);
			return 1;
		}
		klog("q6k_roww K=%d tok=%d: OK\n", k, tok);
	}
	return 0;
}

/* Q5_K row dequant (gemma4 PLE): 176-byte super-blocks, one thread per
 * block.  The engine launches nb*64 threads in blocks of 64 (64x the block
 * count; the guard b >= nb drops the surplus), so mirror that exact shape
 * to exercise the launcher group sizing.  d/dmin cycle exact half values. */
static int run_q5k_row(CUmodule mod)
{
	static const int cases[][3] = { { 5, 2048, 3 }, { 3, 256, 2 }, { 4, 4096, 0 }, { 2, 2048, 1 } };
	static const uint16_t halves[] = { 0x3c00, 0x3800, 0x4000, 0x3400, 0x2e66 };
	static const float scales[] = { 1.0f, 0.5f, 2.0f, 0.25f, 0.099975586f };
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "q5k_row"));
	for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		int n = cases[c][0], k = cases[c][1], tok = cases[c][2], nb = k / 256;
		size_t wn = (size_t)n * nb * 176;
		uint8_t *w = malloc(wn);
		float *out = malloc((size_t)(k + 1) * sizeof(*out));
		if (!w || !out)
			return 1;
		for (size_t i = 0; i < wn; i++)
			w[i] = (uint8_t)(i * 37u + 11u + (i >> 8) * 5u);
		for (size_t i = 0, blk = 0; i < wn; i += 176, blk++) {
			w[i] = (uint8_t)halves[blk % 5];
			w[i + 1] = (uint8_t)(halves[blk % 5] >> 8);
			w[i + 2] = (uint8_t)halves[(blk + 2) % 5];
			w[i + 3] = (uint8_t)(halves[(blk + 2) % 5] >> 8);
		}
		CUdeviceptr dw, dy;
		CHECK(kuMemAlloc(&dw, (wn + 3) & ~3u));
		CHECK(kuMemAlloc(&dy, (size_t)(k + 1) * sizeof(float)));
		CHECK(kuMemcpyHtoD(dw, w, wn));
		CHECK(kuMemsetD32(dy, 0x7fc00123u, (size_t)k + 1));
		int row = tok;
		void *args[] = { &dw, &dy, &row, &k };
		/* engine shape: launch1d(f_q5k_row, (K/256)*64, 64); the kernel
		 * scales row by nb internally, so row == token index */
		CHECK(kuLaunchKernel(fn, nb, 1, 1, 64, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(out, dy, (size_t)(k + 1) * sizeof(float)));
		uint32_t guard;
		memcpy(&guard, &out[k], 4);
		if (guard != 0x7fc00123u) {
			klog("q5k_row K=%d: wrote past the row\n", k);
			return 1;
		}
		for (int b = 0; b < nb; b++) {
			size_t bi = (size_t)tok * nb + b;
			const uint8_t *blk = w + bi * 176;
			const uint8_t *sc = blk + 4;
			const uint8_t *qh = blk + 16;
			const uint8_t *ql = blk + 48;
			float d = scales[bi % 5], dmin = scales[(bi + 2) % 5];
			for (int j = 0; j < 8; j++) {
				int s, m;
				if (j < 4) {
					s = sc[j] & 63;
					m = sc[4 + j] & 63;
				} else {
					s = (sc[4 + j] & 15) | ((sc[j - 4] >> 6) << 4);
					m = (sc[4 + j] >> 4) | ((sc[j] >> 6) << 4);
				}
				for (int l = 0; l < 32; l++) {
					uint8_t byte = ql[(j / 2) * 32 + l];
					int v = (j & 1) ? (byte >> 4) : (byte & 0xF);
					v |= ((qh[l] >> j) & 1) << 4;
					float ref = d * (float)s * (float)v - dmin * (float)m;
					float got = out[b * 256 + j * 32 + l];
					if (!(fabsf(got - ref) <= 1e-5f * (1.0f + fabsf(ref)))) {
						klog("q5k_row mismatch K=%d tok=%d i=%d: got=%f expected=%f\n",
						     k, tok, b * 256 + j * 32 + l, got, ref);
						return 1;
					}
				}
			}
		}
		kuMemFree(dw);
		kuMemFree(dy);
		free(w); free(out);
		klog("q5k_row K=%d tok=%d: OK\n", k, tok);
	}
	return 0;
}

static int run_scale_f32(CUmodule mod)
{
	CUfunction fn;
	if (!optional_fn(mod, "scale_f32", &fn))
		return 0;
	const int n = 1027, guard = 8;
	size_t bytes = (size_t)(n + guard) * sizeof(float);
	CUdeviceptr dx, ds;
	CHECK(kuMemAlloc(&dx, bytes));
	CHECK(kuMemAlloc(&ds, sizeof(float)));
	float *x = malloc(bytes), *out = malloc(bytes);
	if (!x || !out)
		return 1;
	for (int i = 0; i < n + guard; i++)
		x[i] = (float)(i % 251 - 125) * 0.05f;
	float s = -0.375f;
	CHECK(kuMemcpyHtoD(dx, x, bytes));
	CHECK(kuMemcpyHtoD(ds, &s, sizeof(float)));
	void *args[] = { &dx, &ds, (void *)&n };
	CHECK(kuLaunchKernel(fn, (n + 127) / 128, 1, 1, 128, 1, 1, 0, NULL, args, NULL));
	CHECK(kuCtxSynchronize());
	CHECK(kuMemcpyDtoH(out, dx, bytes));
	for (int i = 0; i < n + guard; i++) {
		float ref = i < n ? x[i] * s : x[i];
		if (out[i] != ref) {
			klog("scale_f32 mismatch[%d]: got=%f expected=%f\n", i, out[i], ref);
			return 1;
		}
	}
	klog("scale_f32 n=%d: OK\n", n);
	kuMemFree(dx); kuMemFree(ds);
	free(x); free(out);
	return 0;
}

static int run_silu_mul(CUmodule mod)
{
	CUfunction fn;
	if (!optional_fn(mod, "silu_mul", &fn))
		return 0;
	const int n = 4099, guard = 8;
	size_t bytes = (size_t)(n + guard) * sizeof(float);
	CUdeviceptr dg, du, dh;
	CHECK(kuMemAlloc(&dg, bytes));
	CHECK(kuMemAlloc(&du, bytes));
	CHECK(kuMemAlloc(&dh, bytes));
	float *g = malloc(bytes), *u = malloc(bytes), *h = malloc(bytes);
	if (!g || !u || !h)
		return 1;
	for (int i = 0; i < n + guard; i++) {
		g[i] = (float)((i * 13) % 251) * 0.05f - 6.0f;
		u[i] = (float)((i * 17) % 127) * 0.01f - 0.6f;
		h[i] = 1234.5f;
	}
	CHECK(kuMemcpyHtoD(dg, g, bytes));
	CHECK(kuMemcpyHtoD(du, u, bytes));
	CHECK(kuMemcpyHtoD(dh, h, bytes));
	void *args[] = { &dg, &du, &dh, (void *)&n };
	CHECK(kuLaunchKernel(fn, (n + 127) / 128, 1, 1, 128, 1, 1, 0, NULL, args, NULL));
	CHECK(kuMemcpyDtoH(h, dh, bytes));
	for (int i = 0; i < n + guard; i++) {
		double v = g[i];
		double expected = i < n ? v / (1.0 + exp(-v)) * u[i] : 1234.5;
		if (fabs(h[i] - expected) > 3e-5) {
			klog("silu_mul mismatch[%d]: got=%f expected=%f\n", i, h[i], expected);
			return 1;
		}
	}
	klog("silu_mul n=%d: OK\n", n);
	kuMemFree(dg); kuMemFree(du); kuMemFree(dh);
	free(g); free(u); free(h);
	return 0;
}

static int run_rope_qk(CUmodule mod, int neox, int with_ff)
{
	CUfunction fn;
	if (!optional_fn(mod, "rope_qk", &fn))
		return 0;
	/* k sits in the middle of a larger buffer, like a KV-cache slot */
	const int hq = 8, hk = 4, cols = 64, pos0 = 5, kslot = 3, kslots = 6;
	const int qn = hq * cols, kn = kslots * hk * cols, koff = kslot * hk * cols;
	CUdeviceptr dq, dk, dff;
	CHECK(kuMemAlloc(&dq, qn * sizeof(float)));
	CHECK(kuMemAlloc(&dk, kn * sizeof(float)));
	CHECK(kuMemAlloc(&dff, (cols / 2) * sizeof(float)));
	float *q = malloc(qn * sizeof(float)), *k = malloc(kn * sizeof(float));
	float *oq = malloc(qn * sizeof(float)), *ok = malloc(kn * sizeof(float));
	float ff[32];
	if (!q || !k || !oq || !ok)
		return 1;
	for (int i = 0; i < qn; i++)
		q[i] = (float)((i * 13) % 127) * 0.01f - 0.6f;
	for (int i = 0; i < kn; i++)
		k[i] = (float)((i * 19) % 113) * 0.01f - 0.5f;
	for (int j = 0; j < cols / 2; j++)
		ff[j] = 1.0f + 0.03f * (float)j;
	CHECK(kuMemcpyHtoD(dq, q, qn * sizeof(float)));
	CHECK(kuMemcpyHtoD(dk, k, kn * sizeof(float)));
	CHECK(kuMemcpyHtoD(dff, ff, sizeof(ff)));
	CUdeviceptr kp = dk + (size_t)koff * sizeof(float), ffp = with_ff ? dff : 0;
	float base = 10000.0f;
	void *args[] = { &dq, (void *)&hq, (void *)&hq, &kp, (void *)&hk, (void *)&hk,
	                 (void *)&cols, (void *)&pos0, &base, &ffp, &neox };
	unsigned threads = (hq + hk) * (cols / 2);
	CHECK(kuLaunchKernel(fn, (threads + 63) / 64, 1, 1, 64, 1, 1, 0, NULL, args, NULL));
	CHECK(kuMemcpyDtoH(oq, dq, qn * sizeof(float)));
	CHECK(kuMemcpyDtoH(ok, dk, kn * sizeof(float)));
	for (int part = 0; part < 2; part++) {
		int rows = part ? hk : hq;
		float *x = part ? k + koff : q, *out = part ? ok + koff : oq;
		for (int r = 0; r < rows; r++) {
			for (int j = 0; j < cols / 2; j++) {
				double freq = pow(base, -(double)(2 * j) / cols);
				if (with_ff)
					freq /= ff[j];
				double ang = (pos0 + r / rows) * freq;
				double c = cos(ang), s = sin(ang);
				int i0 = r * cols + (neox ? j : 2 * j);
				int i1 = r * cols + (neox ? j + cols / 2 : 2 * j + 1);
				double e0 = x[i0] * c - x[i1] * s, e1 = x[i0] * s + x[i1] * c;
				if (fabs(out[i0] - e0) > 5e-5 || fabs(out[i1] - e1) > 5e-5) {
					klog("rope_qk neox=%d ff=%d part=%d row=%d pair=%d: got=%f,%f expected=%f,%f\n",
					     neox, with_ff, part, r, j, out[i0], out[i1], e0, e1);
					return 1;
				}
			}
		}
	}
	for (int i = 0; i < kn; i++) {
		if ((i < koff || i >= koff + hk * cols) && ok[i] != k[i]) {
			klog("rope_qk neox=%d ff=%d touched k[%d] outside its slot\n", neox, with_ff, i);
			return 1;
		}
	}
	klog("rope_qk neox=%d ff=%d: OK\n", neox, with_ff);
	kuMemFree(dq); kuMemFree(dk); kuMemFree(dff);
	free(q); free(k); free(oq); free(ok);
	return 0;
}

/* Q8_0 / Q4_0: 34 B / 18 B blocks = one half scale + 32 signed weights.
 * The d field cycles a small table of exact half values so the host
 * reference needs no half decoder. */
static const uint16_t q_halves[] = { 0x3c00, 0x3800, 0x4000, 0xbc00, 0x2e66 };
static const float q_scales[] = { 1.0f, 0.5f, 2.0f, -1.0f, 0.099975586f };

static int run_q8_0(CUmodule mod)
{
	static const int cases[][2] = {
		{ 1, 256 }, { 3, 2048 }, { 17, 2048 }, { 33, 256 }, { 130, 5632 }
	};
	CUfunction gemv, row;
	CHECK(kuModuleGetFunction(&gemv, mod, "q8_0_gemv"));
	CHECK(kuModuleGetFunction(&row, mod, "q8_0_row"));
	for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		int n = cases[c][0], k = cases[c][1], nb = k / 32;
		size_t wn = (size_t)n * nb * 34;
		uint8_t *w = malloc(wn);
		float *x = malloc((size_t)k * sizeof(*x));
		float *out = malloc((size_t)n * sizeof(*out));
		if (!w || !x || !out)
			return 1;
		for (size_t i = 0; i < wn; i++)
			w[i] = (uint8_t)(i * 37u + 11u);
		for (size_t i = 0, blk = 0; i < wn; i += 34, blk++) {
			w[i] = (uint8_t)q_halves[blk % 5];
			w[i + 1] = (uint8_t)(q_halves[blk % 5] >> 8);
		}
		for (int i = 0; i < k; i++)
			x[i] = (float)(i % 251 - 125) * 0.005f;
		CUdeviceptr dw, dx, dy;
		CHECK(kuMemAlloc(&dw, (wn + 3) & ~3u));
		CHECK(kuMemAlloc(&dx, (size_t)k * sizeof(float)));
		CHECK(kuMemAlloc(&dy, (size_t)n * sizeof(float)));
		CHECK(kuMemcpyHtoD(dw, w, wn));
		CHECK(kuMemcpyHtoD(dx, x, (size_t)k * sizeof(float)));
		void *args[] = { &dw, &dx, &dy, &n, &k };
		CHECK(kuLaunchKernel(gemv, (n + 127) / 128, 1, 1, 128, 1, 1,
		                     0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(out, dy, (size_t)n * sizeof(float)));
		for (int r = 0; r < n; r++) {
			double sum = 0.0, mag = 0.0;
			for (int b = 0; b < nb; b++) {
				size_t bi = (size_t)r * nb + b;
				const uint8_t *blk = w + bi * 34;
				const int8_t *qs = (const int8_t *)(blk + 2);
				float d = q_scales[bi % 5];
				for (int l = 0; l < 32; l++) {
					double t = (double)d * qs[l] * x[b * 32 + l];
					sum += t;
					mag += fabs(t);
				}
			}
			float tol = (float)(1e-4 * (1.0 + fabs(sum)) + 4.0 * mag / 16777216.0);
			if (!isfinite(out[r]) || fabs(out[r] - sum) > tol) {
				klog("q8_0_gemv N=%d K=%d row=%d: got=%f expected=%f tol=%f\n",
				     n, k, r, out[r], sum, tol);
				return 1;
			}
		}
		/* row dequantization with a guard word past the row */
		int tok = n > 1 ? 1 : 0;
		float *rout = malloc((size_t)(k + 1) * sizeof(float));
		if (!rout)
			return 1;
		CUdeviceptr dry;
		CHECK(kuMemAlloc(&dry, (size_t)(k + 1) * sizeof(float)));
		CHECK(kuMemsetD32(dry, 0x7fc00123u, (size_t)k + 1));
		void *rargs[] = { &dw, &dry, &tok, &k };
		CHECK(kuLaunchKernel(row, (nb + 63) / 64, 1, 1, 64, 1, 1,
		                     0, NULL, rargs, NULL));
		CHECK(kuMemcpyDtoH(rout, dry, (size_t)(k + 1) * sizeof(float)));
		uint32_t guard;
		memcpy(&guard, &rout[k], 4);
		if (guard != 0x7fc00123u) {
			klog("q8_0_row K=%d: wrote past the row\n", k);
			return 1;
		}
		for (int b = 0; b < nb; b++) {
			size_t bi = (size_t)tok * nb + b;
			const uint8_t *blk = w + bi * 34;
			const int8_t *qs = (const int8_t *)(blk + 2);
			float d = q_scales[bi % 5];
			for (int l = 0; l < 32; l++) {
				float ref = d * (float)qs[l];
				float got = rout[b * 32 + l];
				if (!(fabsf(got - ref) <= 1e-5f * (1.0f + fabsf(ref)))) {
					klog("q8_0_row K=%d tok=%d i=%d: got=%f expected=%f\n",
					     k, tok, b * 32 + l, got, ref);
					return 1;
				}
			}
		}
		kuMemFree(dw); kuMemFree(dx); kuMemFree(dy); kuMemFree(dry);
		free(w); free(x); free(out); free(rout);
		klog("q8_0 gemv+row N=%d K=%d: OK\n", n, k);
	}
	return 0;
}

static int run_q4_0(CUmodule mod)
{
	static const int cases[][2] = {
		{ 1, 256 }, { 3, 2048 }, { 17, 2048 }, { 33, 256 }, { 130, 5632 }
	};
	CUfunction gemv, row;
	CHECK(kuModuleGetFunction(&gemv, mod, "q4_0_gemv"));
	CHECK(kuModuleGetFunction(&row, mod, "q4_0_row"));
	for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		int n = cases[c][0], k = cases[c][1], nb = k / 32;
		size_t wn = (size_t)n * nb * 18;
		uint8_t *w = malloc(wn);
		float *x = malloc((size_t)k * sizeof(*x));
		float *out = malloc((size_t)n * sizeof(*out));
		if (!w || !x || !out)
			return 1;
		for (size_t i = 0; i < wn; i++)
			w[i] = (uint8_t)(i * 37u + 11u);
		for (size_t i = 0, blk = 0; i < wn; i += 18, blk++) {
			w[i] = (uint8_t)q_halves[blk % 5];
			w[i + 1] = (uint8_t)(q_halves[blk % 5] >> 8);
		}
		for (int i = 0; i < k; i++)
			x[i] = (float)(i % 251 - 125) * 0.005f;
		CUdeviceptr dw, dx, dy;
		CHECK(kuMemAlloc(&dw, (wn + 3) & ~3u));
		CHECK(kuMemAlloc(&dx, (size_t)k * sizeof(float)));
		CHECK(kuMemAlloc(&dy, (size_t)n * sizeof(float)));
		CHECK(kuMemcpyHtoD(dw, w, wn));
		CHECK(kuMemcpyHtoD(dx, x, (size_t)k * sizeof(float)));
		void *args[] = { &dw, &dx, &dy, &n, &k };
		CHECK(kuLaunchKernel(gemv, (n + 127) / 128, 1, 1, 128, 1, 1,
		                     0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuMemcpyDtoH(out, dy, (size_t)n * sizeof(float)));
		for (int r = 0; r < n; r++) {
			double sum = 0.0, mag = 0.0;
			for (int b = 0; b < nb; b++) {
				size_t bi = (size_t)r * nb + b;
				const uint8_t *blk = w + bi * 18;
				const uint8_t *qs = blk + 2;
				float d = q_scales[bi % 5];
				for (int l = 0; l < 16; l++) {
					uint8_t q = qs[l];
					double t0 = (double)d * ((int)(q & 0xFu) - 8) * x[b * 32 + l];
					double t1 = (double)d * ((int)(q >> 4) - 8) * x[b * 32 + l + 16];
					sum += t0 + t1;
					mag += fabs(t0) + fabs(t1);
				}
			}
			float tol = (float)(1e-4 * (1.0 + fabs(sum)) + 4.0 * mag / 16777216.0);
			if (!isfinite(out[r]) || fabs(out[r] - sum) > tol) {
				klog("q4_0_gemv N=%d K=%d row=%d: got=%f expected=%f tol=%f\n",
				     n, k, r, out[r], sum, tol);
				return 1;
			}
		}
		int tok = n > 1 ? 1 : 0;
		float *rout = malloc((size_t)(k + 1) * sizeof(float));
		if (!rout)
			return 1;
		CUdeviceptr dry;
		CHECK(kuMemAlloc(&dry, (size_t)(k + 1) * sizeof(float)));
		CHECK(kuMemsetD32(dry, 0x7fc00123u, (size_t)k + 1));
		void *rargs[] = { &dw, &dry, &tok, &k };
		CHECK(kuLaunchKernel(row, (nb + 63) / 64, 1, 1, 64, 1, 1,
		                     0, NULL, rargs, NULL));
		CHECK(kuMemcpyDtoH(rout, dry, (size_t)(k + 1) * sizeof(float)));
		uint32_t guard;
		memcpy(&guard, &rout[k], 4);
		if (guard != 0x7fc00123u) {
			klog("q4_0_row K=%d: wrote past the row\n", k);
			return 1;
		}
		for (int b = 0; b < nb; b++) {
			size_t bi = (size_t)tok * nb + b;
			const uint8_t *blk = w + bi * 18;
			const uint8_t *qs = blk + 2;
			float d = q_scales[bi % 5];
			for (int l = 0; l < 16; l++) {
				uint8_t q = qs[l];
				float ref0 = d * (float)((int)(q & 0xFu) - 8);
				float ref1 = d * (float)((int)(q >> 4) - 8);
				float got0 = rout[b * 32 + l], got1 = rout[b * 32 + l + 16];
				if (!(fabsf(got0 - ref0) <= 1e-5f * (1.0f + fabsf(ref0))) ||
				    !(fabsf(got1 - ref1) <= 1e-5f * (1.0f + fabsf(ref1)))) {
					klog("q4_0_row K=%d tok=%d i=%d: got=%f,%f expected=%f,%f\n",
					     k, tok, b * 32 + l, got0, got1, ref0, ref1);
					return 1;
				}
			}
		}
		kuMemFree(dw); kuMemFree(dx); kuMemFree(dy); kuMemFree(dry);
		free(w); free(x); free(out); free(rout);
		klog("q4_0 gemv+row N=%d K=%d: OK\n", n, k);
	}
	return 0;
}

/* ---- performance --------------------------------------------------------
 * Event-timed GPU launches (warmup + iters averaged).  The m4 backend runs
 * each dispatch to completion, so the elapsed time is the real per-launch
 * cost incl. the driver round trip.  Bandwidth figures are payload bytes
 * moved per launch; the q4k "weight GB/s" is the quantized weight stream
 * the kernel dequantizes on the fly. */
static int perf_vec_add(CUmodule mod)
{
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "vec_add"));
	const int n = 1 << 20;
	const size_t bytes = (size_t)n * sizeof(float);
	CUdeviceptr da, db, dc;
	CHECK(kuMemAlloc(&da, bytes));
	CHECK(kuMemAlloc(&db, bytes));
	CHECK(kuMemAlloc(&dc, bytes));
	CHECK(kuMemsetD32(da, 0x3f800000u, (size_t)n));
	CHECK(kuMemsetD32(db, 0x3f800000u, (size_t)n));
	int count = n;
	void *args[] = { &da, &db, &dc, &count };
	CUevent t0, t1;
	CHECK(kuEventCreate(&t0, 0));
	CHECK(kuEventCreate(&t1, 0));
	CHECK(kuLaunchKernel(fn, (n + 255) / 256, 1, 1, 256, 1, 1,
	                     0, NULL, args, NULL));
	CHECK(kuCtxSynchronize());
	const int iters = 50;
	CHECK(kuEventRecord(t0, NULL));
	for (int i = 0; i < iters; i++)
		CHECK(kuLaunchKernel(fn, (n + 255) / 256, 1, 1, 256, 1, 1,
		                     0, NULL, args, NULL));
	CHECK(kuEventRecord(t1, NULL));
	CHECK(kuEventSynchronize(t1));
	float ms;
	CHECK(kuEventElapsedTime(&ms, t0, t1));
	double per = ms / iters;
	klog("perf vec_add n=%d: %.3f ms/launch, %.2f GB/s (3 streams)\n",
	     n, per, 3.0 * bytes / (per * 1e6));
	/* Workgroup-count sweep: the kernel is grid-stride, so any grid covers
	   all n.  Isolates the fixed per-workgroup setup cost (few groups,
	   many elements/thread) from the streaming ceiling (many groups).
	   NOTE: local_size=128 and block=256, so dispatch groups = 2*grid.
	   The m4 launcher keeps the caller's full grid (no grid-stride
	   collapse), so every point probes exactly 2*grid workgroups. */
	static const int grids[] = { 3, 6, 12, 24, 48, 96, 192, 384, 1536, 4096 };
	for (unsigned g = 0; g < sizeof(grids) / sizeof(grids[0]); g++) {
		int grid = grids[g];
		CHECK(kuLaunchKernel(fn, grid, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		CHECK(kuEventRecord(t0, NULL));
		for (int i = 0; i < iters; i++)
			CHECK(kuLaunchKernel(fn, grid, 1, 1, 256, 1, 1,
			                     0, NULL, args, NULL));
		CHECK(kuEventRecord(t1, NULL));
		CHECK(kuEventSynchronize(t1));
		CHECK(kuEventElapsedTime(&ms, t0, t1));
		per = ms / iters;
		klog("perf vec_add sweep wg=%d: %.3f ms/launch, %.2f GB/s\n",
		     grid, per, 3.0 * bytes / (per * 1e6));
	}
	kuEventDestroy(t0); kuEventDestroy(t1);
	kuMemFree(da); kuMemFree(db); kuMemFree(dc);
	return 0;
}

static int perf_q4k_gemv(CUmodule mod)
{
	static const int cases[][2] = {
		{ 1, 4096 }, { 4096, 4096 }, { 14336, 4096 }, { 4096, 14336 }
	};
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "q4k_gemv"));
	CUevent t0, t1;
	CHECK(kuEventCreate(&t0, 0));
	CHECK(kuEventCreate(&t1, 0));
	for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		int n = cases[c][0], k = cases[c][1];
		size_t wn = (size_t)n * (k / 256) * 144;
		uint8_t *w = malloc(wn);
		float *x = malloc((size_t)k * sizeof(*x));
		float *ref = malloc((size_t)n * sizeof(*ref));
		float *tols = malloc((size_t)n * sizeof(*tols));
		if (!w || !x || !ref || !tols) {
			klog("perf q4k_gemv N=%d K=%d: host alloc failed (wn=%zu)\n",
			     n, k, wn);
			return 1;
		}
		for (size_t i = 0; i < wn; i++)
			w[i] = (uint8_t)(i * 37u + 11u);
		for (size_t i = 0; i < wn; i += 144) {
			w[i] = 0x00; w[i + 1] = 0x3c;
			w[i + 2] = 0x00; w[i + 3] = 0x38;
		}
		for (int i = 0; i < k; i++)
			x[i] = (float)(i % 251 - 125) * 0.005f;
		CUdeviceptr dw, dx, dy;
		CHECK(kuMemAlloc(&dw, wn));
		CHECK(kuMemAlloc(&dx, (size_t)k * sizeof(float)));
		CHECK(kuMemAlloc(&dy, (size_t)n * sizeof(float)));
		CHECK(kuMemcpyHtoD(dw, w, wn));
		CHECK(kuMemcpyHtoD(dx, x, (size_t)k * sizeof(float)));
		void *args[] = { &dw, &dx, &dy, &n, &k };
		CHECK(kuLaunchKernel(fn, (n + 127) / 128, 1, 1,
		                     128, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		const int iters = 20;
		CHECK(kuEventRecord(t0, NULL));
		for (int i = 0; i < iters; i++)
			CHECK(kuLaunchKernel(fn, (n + 127) / 128, 1, 1,
			                     128, 1, 1, 0, NULL, args, NULL));
		CHECK(kuEventRecord(t1, NULL));
		CHECK(kuEventSynchronize(t1));
		float ms;
		CHECK(kuEventElapsedTime(&ms, t0, t1));
		double per = ms / iters;
		/* CPU yardstick: the independent scalar reference for ONE row (the
		   same dequant-dot math the GPU kernel runs), timed on this A76 */
		struct timespec ca, cb;
		clock_gettime(CLOCK_MONOTONIC, &ca);
		q4k_reference(w, x, ref, tols, 1, k);
		clock_gettime(CLOCK_MONOTONIC, &cb);
		double cpu_row_ms = (cb.tv_sec - ca.tv_sec) * 1e3 +
		                    (cb.tv_nsec - ca.tv_nsec) / 1e6;
		if (n > 1)
			klog("perf q4k_gemv N=%d K=%d: %.3f ms/launch, %.2f GB/s weights, "
			     "CPU 1-row %.3f ms (%.1fx vs GPU per-row)\n",
			     n, k, per, wn / (per * 1e6), cpu_row_ms,
			     cpu_row_ms / (per / n));
		else
			klog("perf q4k_gemv N=%d K=%d: %.3f ms/launch (launch-floor "
			     "dominated), CPU 1-row %.3f ms\n", n, k, per, cpu_row_ms);
		kuMemFree(dw); kuMemFree(dx); kuMemFree(dy);
		free(w); free(x); free(ref); free(tols);
	}
	kuEventDestroy(t0); kuEventDestroy(t1);
	return 0;
}

static int perf_copy_latency(CUmodule mod)
{
	/* staged-copy bandwidth: 4 MB each direction, wall-clock timed */
	const size_t bytes = 4u << 20;
	uint8_t *h = malloc(bytes);
	if (!h)
		return 1;
	memset(h, 0x5a, bytes);
	CUdeviceptr d;
	CHECK(kuMemAlloc(&d, bytes));
	struct timespec a, b;
	clock_gettime(CLOCK_MONOTONIC, &a);
	CHECK(kuMemcpyHtoD(d, h, bytes));
	clock_gettime(CLOCK_MONOTONIC, &b);
	double up = (b.tv_sec - a.tv_sec) * 1e3 + (b.tv_nsec - a.tv_nsec) / 1e6;
	clock_gettime(CLOCK_MONOTONIC, &a);
	CHECK(kuMemcpyDtoH(h, d, bytes));
	clock_gettime(CLOCK_MONOTONIC, &b);
	double dn = (b.tv_sec - a.tv_sec) * 1e3 + (b.tv_nsec - a.tv_nsec) / 1e6;
	klog("perf memcpy 4MB: HtoD %.3f ms (%.2f GB/s), DtoH %.3f ms (%.2f GB/s)\n",
	     up, bytes / (up * 1e6), dn, bytes / (dn * 1e6));
	kuMemFree(d);
	free(h);
	/* small-launch floor: one 256-thread group, event-timed x100 */
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "vec_add"));
	CUdeviceptr da, db, dc;
	CHECK(kuMemAlloc(&da, 1024));
	CHECK(kuMemAlloc(&db, 1024));
	CHECK(kuMemAlloc(&dc, 1024));
	int count = 256;
	void *args[] = { &da, &db, &dc, &count };
	CUevent t0, t1;
	CHECK(kuEventCreate(&t0, 0));
	CHECK(kuEventCreate(&t1, 0));
	CHECK(kuLaunchKernel(fn, 1, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
	CHECK(kuCtxSynchronize());
	CHECK(kuEventRecord(t0, NULL));
	for (int i = 0; i < 100; i++)
		CHECK(kuLaunchKernel(fn, 1, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
	CHECK(kuEventRecord(t1, NULL));
	CHECK(kuEventSynchronize(t1));
	float ms;
	CHECK(kuEventElapsedTime(&ms, t0, t1));
	klog("perf launch floor (1 wg x 256): %.3f ms/launch\n", ms / 100.0);
	kuEventDestroy(t0); kuEventDestroy(t1);
	kuMemFree(da); kuMemFree(db); kuMemFree(dc);
	return 0;
}

int main(int argc, char **argv)
{
	const char *image = argc > 1 ? argv[1] : "/lib/kuda/ops.m4";
	setvbuf(stdout, NULL, _IONBF, 0);
	CHECK(kuInit(0));
	int count = 0;
	CHECK(kuDeviceGetCount(&count));
	if (count != 1) {
		klog("kuda: device count %d != 1 (AGX probe declined?)\n", count);
		return 1;
	}
	CUdevice dev;
	CUcontext ctx;
	char name[128];
	CHECK(kuDeviceGet(&dev, 0));
	CHECK(kuDeviceGetName(name, sizeof(name), dev));
	CHECK(kuCtxCreate(&ctx, 0, dev));
	klog("device: %s\n", name);
	CUmodule mod;
	CHECK(kuModuleLoad(&mod, image));
	if (run_vec_add(mod, 0) || run_vec_add(mod, 4) ||
	    run_eltwise_chain(mod) || run_rope(mod) || run_gelu(mod) ||
	    run_q4k_gemv(mod) || run_q4k_gemv_sk_w(mod) ||
	    run_shuffle_probe(mod) || run_q4k_gemv_sk_ws(mod) ||
	    run_q6k_gemv(mod) || run_q6k_row(mod) ||
	    run_q6k_roww(mod) || run_q6k_gemvw(mod) ||
	    run_q5k_row(mod) || run_scale_f32(mod) ||
	    run_q8_0(mod) || run_q4_0(mod) ||
	    run_silu_mul(mod) ||
	    run_rope_qk(mod, 0, 1) || run_rope_qk(mod, 0, 0) ||
	    run_rope_qk(mod, 1, 1) || run_rope_qk(mod, 1, 0))
		return 1;
	if (perf_vec_add(mod) || perf_q4k_gemv(mod) || perf_copy_latency(mod))
		return 1;
	CHECK(kuModuleUnload(mod));
	CHECK(kuCtxDestroy(ctx));
	klog("APPLE M4 AGX KUDA vec_add PASS\n");
	return 0;
}