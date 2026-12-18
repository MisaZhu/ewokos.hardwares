#include <kuda.h>
#include <g2dclient/g2dclient.h>
#include <ewoksys/klog.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define CHECK(call) do { \
	CUresult rc_ = (call); \
	if (rc_ != KUDA_SUCCESS) { \
		const char *s_ = NULL; \
		kuGetErrorString(rc_, &s_); \
		slog("%s:%d: %s (%d)\n", __FILE__, __LINE__, s_ ? s_ : "KUDA error", rc_); \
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
		slog("vec_add offset=%u mismatch[%u]: got=%f expected=%f\n",
		       offset, bad, out[bad],
		       a[bad + input_offset] + b[bad + input_offset]);
		return 1;
	}
	slog("vec_add offset=%u: %u values OK\n", offset, n);
	return 0;
}

static int run_rmsnorm(CUmodule mod, int rows, int cols, int inplace)
{
	size_t xbytes = (size_t)rows * cols * sizeof(float);
	CUdeviceptr dx, dg, dy;
	CHECK(kuMemAlloc(&dx, xbytes));
	CHECK(kuMemAlloc(&dg, (size_t)cols * sizeof(float)));
	CHECK(kuMemAlloc(&dy, xbytes));
	float *x = malloc(xbytes), *out = malloc(xbytes);
	if (!x || !out)
		return 1;
	for (int r = 0; r < rows; r++)
		for (int c = 0; c < cols; c++)
			x[r * cols + c] = (float)((r * 17 + c * 13) % 127) * 0.01f - 0.6f;
	float *gamma = malloc((size_t)cols * sizeof(float));
	if (!gamma)
		return 1;
	for (int c = 0; c < cols; c++)
		gamma[c] = 0.5f + (float)(c % 11) * 0.05f;
	CHECK(kuMemcpyHtoD(dx, x, xbytes));
	CHECK(kuMemcpyHtoD(dg, gamma, (size_t)cols * sizeof(float)));
	CHECK(kuMemcpyHtoD(dy, x, xbytes));
	CUdeviceptr input = inplace ? dy : dx;
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "rmsnorm"));
	float eps = 1e-5f;
	void *args[] = { &input, &dg, &dy, &rows, &cols, &eps };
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
				slog("rmsnorm rows=%d cols=%d inplace=%d mismatch[%d,%d]: got=%f expected=%f\n",
				     rows, cols, inplace, r, c, out[r * cols + c], expected);
				return 1;
			}
		}
	}
	slog("rmsnorm rows=%d cols=%d inplace=%d: OK\n", rows, cols, inplace);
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
				slog("rope rows=%d mismatch row=%d pair=%d: got=%f,%f expected=%f,%f\n",
				     rows, r, j, out[r * cols + j],
				     out[r * cols + j + cols / 2], e0, e1);
				return 1;
			}
		}
	}
	slog("rope rows=%d cols=%d: OK\n", rows, cols);
	return 0;
}

static int run_gemv_offset(CUmodule mod)
{
	const int n = 256, k = 256;
	size_t wbytes = (size_t)n * k * sizeof(float);
	size_t xbytes = (size_t)3 * k * sizeof(float);
	size_t ybytes = (size_t)3 * n * sizeof(float);
	CUdeviceptr dw, dx, dy, bias = 0;
	CHECK(kuMemAlloc(&dw, wbytes));
	CHECK(kuMemAlloc(&dx, xbytes));
	CHECK(kuMemAlloc(&dy, ybytes));
	float *w = malloc(wbytes), *x = malloc(xbytes), *out = malloc(ybytes);
	if (!w || !x || !out)
		return 1;
	for (int i = 0; i < n * k; i++)
		w[i] = (float)((i * 7) % 31) * 0.001f - 0.015f;
	for (int i = 0; i < 3 * k; i++)
		x[i] = (float)((i * 13) % 127) * 0.01f - 0.6f;
	CHECK(kuMemcpyHtoD(dw, w, wbytes));
	CHECK(kuMemcpyHtoD(dx, x, xbytes));
	dx += (size_t)2 * k * sizeof(float);
	dy += (size_t)2 * n * sizeof(float);
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "gemv"));
	void *args[] = { &dw, &dx, &bias, &dy, (void *)&n, (void *)&k };
	CHECK(kuLaunchKernel(fn, n / 8, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
	CHECK(kuMemcpyDtoH(out, dy, (size_t)n * sizeof(float)));
	for (int r = 0; r < n; r++) {
		double expected = 0;
		for (int c = 0; c < k; c++)
			expected += (double)w[r * k + c] * x[2 * k + c];
		if (fabs(out[r] - expected) > 2e-5) {
			slog("gemv offset mismatch row=%d: got=%f expected=%f\n",
			     r, out[r], expected);
			return 1;
		}
	}
	slog("gemv input/output offset: OK\n");
	return 0;
}

static int run_rms_gemv(CUmodule mod)
{
	const int rows = 8, n = 256, k = 256;
	size_t xbytes = (size_t)rows * k * sizeof(float);
	size_t wbytes = (size_t)n * k * sizeof(float);
	size_t ybytes = (size_t)rows * n * sizeof(float);
	CUdeviceptr dx, dg, dn, dw, dy, bias = 0;
	CHECK(kuMemAlloc(&dx, xbytes));
	CHECK(kuMemAlloc(&dg, (size_t)k * sizeof(float)));
	CHECK(kuMemAlloc(&dn, xbytes));
	CHECK(kuMemAlloc(&dw, wbytes));
	CHECK(kuMemAlloc(&dy, ybytes));
	float *x = malloc(xbytes), *gamma = malloc((size_t)k * sizeof(float));
	float *w = malloc(wbytes), *out = malloc(ybytes);
	if (!x || !gamma || !w || !out)
		return 1;
	for (int i = 0; i < rows * k; i++)
		x[i] = (float)((i * 13) % 127) * 0.01f - 0.6f;
	for (int i = 0; i < k; i++)
		gamma[i] = 0.5f + (float)(i % 11) * 0.05f;
	for (int i = 0; i < n * k; i++)
		w[i] = (float)((i * 7) % 31) * 0.001f - 0.015f;
	CHECK(kuMemcpyHtoD(dx, x, xbytes));
	CHECK(kuMemcpyHtoD(dg, gamma, (size_t)k * sizeof(float)));
	CHECK(kuMemcpyHtoD(dw, w, wbytes));
	CUfunction rms, gemv;
	CHECK(kuModuleGetFunction(&rms, mod, "rmsnorm"));
	CHECK(kuModuleGetFunction(&gemv, mod, "gemv"));
	float eps = 1e-5f;
	int cols = k;
	void *ra[] = { &dx, &dg, &dn, (void *)&rows, &cols, &eps };
	CHECK(kuLaunchKernel(rms, rows, 1, 1, 64, 1, 1, 0, NULL, ra, NULL));
	for (int t = 0; t < rows; t++) {
		CUdeviceptr xo = dn + (size_t)t * k * sizeof(float);
		CUdeviceptr yo = dy + (size_t)t * n * sizeof(float);
		void *ga[] = { &dw, &xo, &bias, &yo, (void *)&n, (void *)&k };
		CHECK(kuLaunchKernel(gemv, n / 8, 1, 1, 256, 1, 1,
		                     0, NULL, ga, NULL));
	}
	CHECK(kuMemcpyDtoH(out, dy, ybytes));
	for (int t = 0; t < rows; t++) {
		double ss = 0;
		for (int c = 0; c < k; c++)
			ss += (double)x[t * k + c] * x[t * k + c];
		double inv = 1.0 / sqrt(ss / k + eps);
		for (int r = 0; r < n; r++) {
			double expected = 0;
			for (int c = 0; c < k; c++)
				expected += (double)w[r * k + c] * gamma[c] *
				            x[t * k + c] * inv;
			if (fabs(out[t * n + r] - expected) > 3e-5) {
				slog("rms+gemv mismatch token=%d row=%d: got=%f expected=%f\n",
				     t, r, out[t * n + r], expected);
				return 1;
			}
		}
	}
	slog("rms+gemv rows=%d: OK\n", rows);
	return 0;
}

static int run_attention(CUmodule mod, int chained)
{
	const int heads = 4, kv_heads = 2, dim = 64, plen = 8;
	const int qn = heads * dim, kvn = plen * kv_heads * dim;
	CUdeviceptr dq, dk, dv, dy, dg;
	CHECK(kuMemAlloc(&dq, qn * sizeof(float)));
	CHECK(kuMemAlloc(&dk, kvn * sizeof(float)));
	CHECK(kuMemAlloc(&dv, kvn * sizeof(float)));
	CHECK(kuMemAlloc(&dy, qn * sizeof(float)));
	CHECK(kuMemAlloc(&dg, dim * sizeof(float)));
	float *q = malloc(qn * sizeof(float));
	float *k = malloc(kvn * sizeof(float));
	float *v = malloc(kvn * sizeof(float));
	float *gamma = malloc(dim * sizeof(float));
	float *out = malloc(qn * sizeof(float));
	if (!q || !k || !v || !gamma || !out)
		return 1;
	for (int i = 0; i < qn; i++)
		q[i] = (float)((i * 13) % 127) * 0.01f - 0.6f;
	for (int i = 0; i < kvn; i++) {
		k[i] = (float)((i * 17) % 127) * 0.01f - 0.6f;
		v[i] = (float)((i * 19) % 127) * 0.01f - 0.6f;
	}
	for (int i = 0; i < dim; i++)
		gamma[i] = 0.5f + (float)(i % 11) * 0.05f;
	CHECK(kuMemcpyHtoD(dq, q, qn * sizeof(float)));
	CHECK(kuMemcpyHtoD(dk, k, kvn * sizeof(float)));
	CHECK(kuMemcpyHtoD(dv, v, kvn * sizeof(float)));
	CHECK(kuMemcpyHtoD(dg, gamma, dim * sizeof(float)));
	if (chained) {
		CUfunction rms, rope;
		CHECK(kuModuleGetFunction(&rms, mod, "rmsnorm"));
		CHECK(kuModuleGetFunction(&rope, mod, "rope_neox"));
		float eps = 1e-5f, base = 10000.0f;
		int rows = heads, cols = dim, pos0 = 0;
		void *ra[] = { &dq, &dg, &dq, (void *)&rows, &cols, &eps };
		CHECK(kuLaunchKernel(rms, rows, 1, 1, 64, 1, 1, 0, NULL, ra, NULL));
		CHECK(kuMemcpyDtoH(out, dq, qn * sizeof(float)));
		for (int h = 0; h < heads; h++) {
			double ss = 0;
			for (int d = 0; d < dim; d++)
				ss += (double)q[h * dim + d] * q[h * dim + d];
			double inv = 1.0 / sqrt(ss / dim + eps);
			for (int d = 0; d < dim; d++) {
				double expected = gamma[d] * q[h * dim + d] * inv;
				if (fabs(out[h * dim + d] - expected) > 3e-5) {
					slog("chain rms mismatch head=%d dim=%d: got=%f expected=%f\n",
					     h, d, out[h * dim + d], expected);
					return 1;
				}
			}
		}
		void *pa[] = { &dq, (void *)&rows, &cols, &rows, &pos0, &base };
		unsigned threads = rows * (cols / 2);
		CHECK(kuLaunchKernel(rope, (threads + 63) / 64, 1, 1, 64, 1, 1,
		                     0, NULL, pa, NULL));
		CHECK(kuMemcpyDtoH(out, dq, qn * sizeof(float)));
		for (int h = 0; h < heads; h++) {
			double ss = 0;
			for (int d = 0; d < dim; d++)
				ss += (double)q[h * dim + d] * q[h * dim + d];
			double inv = 1.0 / sqrt(ss / dim + eps);
			for (int j = 0; j < dim / 2; j++) {
				double ang = (pos0 + h / rows) * pow(base, -(double)(2 * j) / dim);
				double c = cos(ang), s = sin(ang);
				double x0 = gamma[j] * q[h * dim + j] * inv;
				double x1 = gamma[j + dim / 2] * q[h * dim + j + dim / 2] * inv;
				q[h * dim + j] = x0 * c - x1 * s;
				q[h * dim + j + dim / 2] = x0 * s + x1 * c;
				if (fabs(out[h * dim + j] - q[h * dim + j]) > 3e-5 ||
				    fabs(out[h * dim + j + dim / 2] -
				         q[h * dim + j + dim / 2]) > 3e-5) {
					slog("chain rope mismatch head=%d pair=%d: got=%f,%f expected=%f,%f\n",
					     h, j, out[h * dim + j], out[h * dim + j + dim / 2],
					     q[h * dim + j], q[h * dim + j + dim / 2]);
					return 1;
				}
			}
		}
	}
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "attention_decode_gqa"));
	int n_heads = heads, n_kv = kv_heads, hd = dim, len = plen, start = 0;
	float scale = 1.0f / sqrt((double)dim);
	void *args[] = { &dq, &dk, &dv, &dy, &n_heads, &n_kv, &hd, &len,
	                 &start, &scale };
	CHECK(kuLaunchKernel(fn, heads, 1, 1, 64, 1, 1, 0, NULL, args, NULL));
	CHECK(kuMemcpyDtoH(out, dy, qn * sizeof(float)));
	for (int h = 0; h < heads; h++) {
		int kvh = h * kv_heads / heads;
		double scores[8], max = -1e300, sum = 0;
		for (int p = 0; p < plen; p++) {
			double s = 0;
			for (int d = 0; d < dim; d++)
				s += (double)q[h * dim + d] * k[(p * kv_heads + kvh) * dim + d];
			scores[p] = s * scale;
			if (scores[p] > max)
				max = scores[p];
		}
		for (int p = 0; p < plen; p++) {
			scores[p] = exp(scores[p] - max);
			sum += scores[p];
		}
		for (int d = 0; d < dim; d++) {
			double expected = 0;
			for (int p = 0; p < plen; p++)
				expected += scores[p] * v[(p * kv_heads + kvh) * dim + d];
			expected /= sum;
			if (fabs(out[h * dim + d] - expected) > 3e-5) {
				slog("attention chained=%d mismatch head=%d dim=%d: got=%f expected=%f\n",
				     chained, h, d, out[h * dim + d], expected);
				return 1;
			}
		}
	}
	slog("attention chained=%d heads=%d len=%d: OK\n", chained, heads, plen);
	return 0;
}

static int run_attention_offsets(CUmodule mod)
{
	const int heads = 4, kv_heads = 2, dim = 64, tokens = 8;
	const int qn = tokens * heads * dim;
	const int kvn = tokens * kv_heads * dim;
	CUdeviceptr dq, dk, dv, dy;
	CHECK(kuMemAlloc(&dq, qn * sizeof(float)));
	CHECK(kuMemAlloc(&dk, kvn * sizeof(float)));
	CHECK(kuMemAlloc(&dv, kvn * sizeof(float)));
	CHECK(kuMemAlloc(&dy, qn * sizeof(float)));
	float *q = malloc(qn * sizeof(float));
	float *k = malloc(kvn * sizeof(float));
	float *v = malloc(kvn * sizeof(float));
	float *out = malloc(qn * sizeof(float));
	if (!q || !k || !v || !out)
		return 1;
	for (int i = 0; i < qn; i++)
		q[i] = (float)((i * 13) % 127) * 0.01f - 0.6f;
	for (int i = 0; i < kvn; i++) {
		k[i] = (float)((i * 17) % 127) * 0.01f - 0.6f;
		v[i] = (float)((i * 19) % 127) * 0.01f - 0.6f;
	}
	CHECK(kuMemcpyHtoD(dq, q, qn * sizeof(float)));
	CHECK(kuMemcpyHtoD(dk, k, kvn * sizeof(float)));
	CHECK(kuMemcpyHtoD(dv, v, kvn * sizeof(float)));
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "attention_decode_gqa"));
	int n_heads = heads, n_kv = kv_heads, hd = dim, start = tokens;
	float scale = 1.0f / sqrt((double)dim);
	for (int t = 0; t < tokens; t++) {
		CUdeviceptr qo = dq + (size_t)t * heads * dim * sizeof(float);
		CUdeviceptr yo = dy + (size_t)t * heads * dim * sizeof(float);
		int len = t + 1;
		void *args[] = { &qo, &dk, &dv, &yo, &n_heads, &n_kv, &hd, &len,
		                 &start, &scale };
		CHECK(kuLaunchKernel(fn, heads, 1, 1, 64, 1, 1, 0, NULL, args, NULL));
	}
	CHECK(kuMemcpyDtoH(out, dy, qn * sizeof(float)));
	for (int t = 0; t < tokens; t++) {
		for (int h = 0; h < heads; h++) {
			int kvh = h * kv_heads / heads;
			double scores[8], max = -1e300, sum = 0;
			for (int p = 0; p <= t; p++) {
				double s = 0;
				for (int d = 0; d < dim; d++)
					s += (double)q[(t * heads + h) * dim + d] *
					     k[(p * kv_heads + kvh) * dim + d];
				scores[p] = s * scale;
				if (scores[p] > max)
					max = scores[p];
			}
			for (int p = 0; p <= t; p++) {
				scores[p] = exp(scores[p] - max);
				sum += scores[p];
			}
			for (int d = 0; d < dim; d++) {
				double expected = 0;
				for (int p = 0; p <= t; p++)
					expected += scores[p] * v[(p * kv_heads + kvh) * dim + d];
				expected /= sum;
				int oi = (t * heads + h) * dim + d;
				if (fabs(out[oi] - expected) > 3e-5) {
					slog("attention offset mismatch token=%d head=%d dim=%d: got=%f expected=%f\n",
					     t, h, d, out[oi], expected);
					return 1;
				}
			}
		}
	}
	slog("attention input/output offsets: OK\n");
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
			slog("eltwise mismatch[%d]: got=%f expected=%f\n", i, out[i], expected);
			return 1;
		}
	}
	slog("eltwise inplace add/silu/mul n=%d: OK\n", n);
	return 0;
}

static void host_qk_rope(float *x, int rows, int heads, int dim, int pos0,
                         const float *gamma)
{
	for (int r = 0; r < rows; r++) {
		double ss = 0;
		for (int d = 0; d < dim; d++)
			ss += (double)x[r * dim + d] * x[r * dim + d];
		double inv = 1.0 / sqrt(ss / dim + 1e-5);
		for (int d = 0; d < dim; d++)
			x[r * dim + d] *= gamma[d] * inv;
		int pos = pos0 + r / heads;
		for (int j = 0; j < dim / 2; j++) {
			double ang = pos * pow(10000.0, -(double)(2 * j) / dim);
			double c = cos(ang), s = sin(ang);
			double x0 = x[r * dim + j], x1 = x[r * dim + j + dim / 2];
			x[r * dim + j] = x0 * c - x1 * s;
			x[r * dim + j + dim / 2] = x0 * s + x1 * c;
		}
	}
}

static int run_qk_incremental(CUmodule mod)
{
	const int heads = 4, kv_heads = 2, dim = 64, plen = 8, pos = 7;
	const int qn = heads * dim, kvn = plen * kv_heads * dim;
	CUdeviceptr dq, dk, dv, dy, dg;
	CHECK(kuMemAlloc(&dq, qn * sizeof(float)));
	CHECK(kuMemAlloc(&dk, kvn * sizeof(float)));
	CHECK(kuMemAlloc(&dv, kvn * sizeof(float)));
	CHECK(kuMemAlloc(&dy, qn * sizeof(float)));
	CHECK(kuMemAlloc(&dg, dim * sizeof(float)));
	float *q = malloc(qn * sizeof(float));
	float *k = malloc(kvn * sizeof(float));
	float *kr = malloc(kvn * sizeof(float));
	float *kup = malloc(kvn * sizeof(float));
	float *v = malloc(kvn * sizeof(float));
	float *gamma = malloc(dim * sizeof(float));
	float *out = malloc(qn * sizeof(float));
	if (!q || !k || !kr || !kup || !v || !gamma || !out)
		return 1;
	for (int i = 0; i < qn; i++)
		q[i] = (float)((i * 13) % 127) * 0.01f - 0.6f;
	for (int i = 0; i < kvn; i++) {
		k[i] = (float)((i * 17) % 127) * 0.01f - 0.6f;
		v[i] = (float)((i * 19) % 127) * 0.01f - 0.6f;
	}
	for (int i = 0; i < dim; i++)
		gamma[i] = 0.5f + (float)(i % 11) * 0.05f;
	memcpy(kr, k, kvn * sizeof(float));
	CHECK(kuMemcpyHtoD(dq, q, qn * sizeof(float)));
	host_qk_rope(q, heads, heads, dim, pos, gamma);
	host_qk_rope(kr, plen * kv_heads, kv_heads, dim, 0, gamma);
	memcpy(kup, kr, kvn * sizeof(float));
	memcpy(kup + pos * kv_heads * dim, k + pos * kv_heads * dim,
	       kv_heads * dim * sizeof(float));
	CHECK(kuMemcpyHtoD(dk, kup, kvn * sizeof(float)));
	CHECK(kuMemcpyHtoD(dv, v, kvn * sizeof(float)));
	CHECK(kuMemcpyHtoD(dg, gamma, dim * sizeof(float)));
	CUfunction rms, rope, attn;
	CHECK(kuModuleGetFunction(&rms, mod, "rmsnorm"));
	CHECK(kuModuleGetFunction(&rope, mod, "rope_neox"));
	CHECK(kuModuleGetFunction(&attn, mod, "attention_decode_gqa"));
	float eps = 1e-5f, base = 10000.0f;
	int rows = heads, cols = dim, pos0 = pos;
	void *qa[] = { &dq, &dg, &dq, &rows, &cols, &eps };
	CHECK(kuLaunchKernel(rms, rows, 1, 1, 64, 1, 1, 0, NULL, qa, NULL));
	rows = kv_heads;
	CUdeviceptr kp = dk + (size_t)pos * kv_heads * dim * sizeof(float);
	void *ka[] = { &kp, &dg, &kp, &rows, &cols, &eps };
	CHECK(kuLaunchKernel(rms, rows, 1, 1, 64, 1, 1, 0, NULL, ka, NULL));
	rows = heads;
	void *qr[] = { &dq, &rows, &cols, &rows, &pos0, &base };
	unsigned threads = rows * (cols / 2);
	CHECK(kuLaunchKernel(rope, (threads + 63) / 64, 1, 1, 64, 1, 1,
	                     0, NULL, qr, NULL));
	rows = kv_heads;
	void *krargs[] = { &kp, &rows, &cols, &rows, &pos0, &base };
	threads = rows * (cols / 2);
	CHECK(kuLaunchKernel(rope, (threads + 63) / 64, 1, 1, 64, 1, 1,
	                     0, NULL, krargs, NULL));
	int n_heads = heads, n_kv = kv_heads, hd = dim, len = plen, start = plen;
	float scale = 1.0f / sqrt((double)dim);
	void *args[] = { &dq, &dk, &dv, &dy, &n_heads, &n_kv, &hd, &len,
	                 &start, &scale };
	CHECK(kuLaunchKernel(attn, heads, 1, 1, 64, 1, 1, 0, NULL, args, NULL));
	CHECK(kuMemcpyDtoH(out, dy, qn * sizeof(float)));
	for (int h = 0; h < heads; h++) {
		int kvh = h * kv_heads / heads;
		double scores[8], max = -1e300, sum = 0;
		for (int p = 0; p < plen; p++) {
			double s = 0;
			for (int d = 0; d < dim; d++)
				s += (double)q[h * dim + d] * kr[(p * kv_heads + kvh) * dim + d];
			scores[p] = s * scale;
			if (scores[p] > max)
				max = scores[p];
		}
		for (int p = 0; p < plen; p++) {
			scores[p] = exp(scores[p] - max);
			sum += scores[p];
		}
		for (int d = 0; d < dim; d++) {
			double expected = 0;
			for (int p = 0; p < plen; p++)
				expected += scores[p] * v[(p * kv_heads + kvh) * dim + d];
			expected /= sum;
			if (fabs(out[h * dim + d] - expected) > 3e-5) {
				slog("qk incremental mismatch head=%d dim=%d: got=%f expected=%f\n",
				     h, d, out[h * dim + d], expected);
				return 1;
			}
		}
	}
	slog("qk incremental norm/rope/attention: OK\n");
	return 0;
}

static int run_gemv_rms(CUmodule mod)
{
	const int n = 256, k = 256, rows = 4;
	CUdeviceptr dw, dx, dy, dk, dv, dg, bias = 0;
	CHECK(kuMemAlloc(&dw, (size_t)n * k * sizeof(float)));
	CHECK(kuMemAlloc(&dx, k * sizeof(float)));
	CHECK(kuMemAlloc(&dy, n * sizeof(float)));
	CHECK(kuMemAlloc(&dk, n / 2 * sizeof(float)));
	CHECK(kuMemAlloc(&dv, n / 2 * sizeof(float)));
	CHECK(kuMemAlloc(&dg, k * sizeof(float)));
	static float w[256 * 256], x[256], gamma[256], out[256];
	for (int i = 0; i < n * k; i++)
		w[i] = (float)((i * 7) % 31) * 0.001f - 0.015f;
	for (int i = 0; i < k; i++) {
		x[i] = (float)((i * 13) % 127) * 0.01f - 0.6f;
		gamma[i] = 0.5f + (float)(i % 11) * 0.05f;
	}
	CHECK(kuMemcpyHtoD(dw, w, (size_t)n * k * sizeof(float)));
	CHECK(kuMemcpyHtoD(dx, x, k * sizeof(float)));
	CHECK(kuMemcpyHtoD(dg, gamma, k * sizeof(float)));
	CUfunction gemv, rms;
	CHECK(kuModuleGetFunction(&gemv, mod, "gemv"));
	CHECK(kuModuleGetFunction(&rms, mod, "rmsnorm"));
	void *ga[] = { &dw, &dx, &bias, &dy, (void *)&n, (void *)&k };
	CHECK(kuLaunchKernel(gemv, n / 8, 1, 1, 256, 1, 1, 0, NULL, ga, NULL));
	int nk = n / 2;
	void *gka[] = { &dw, &dx, &bias, &dk, (void *)&nk, (void *)&k };
	CHECK(kuLaunchKernel(gemv, nk / 8, 1, 1, 256, 1, 1, 0, NULL, gka, NULL));
	void *gva[] = { &dw, &dx, &bias, &dv, (void *)&nk, (void *)&k };
	CHECK(kuLaunchKernel(gemv, nk / 8, 1, 1, 256, 1, 1, 0, NULL, gva, NULL));
	float eps = 1e-5f;
	void *ra[] = { &dy, &dg, &dy, (void *)&rows, (void *)&k, &eps };
	CHECK(kuLaunchKernel(rms, rows, 1, 1, 64, 1, 1, 0, NULL, ra, NULL));
	int krows = rows / 2;
	void *rka[] = { &dk, &dg, &dk, (void *)&krows, (void *)&k, &eps };
	CHECK(kuLaunchKernel(rms, krows, 1, 1, 64, 1, 1, 0, NULL, rka, NULL));
	CHECK(kuMemcpyDtoH(out, dy, n * sizeof(float)));
	for (int r = 0; r < rows; r++) {
		double raw[256], ss = 0;
		for (int c = 0; c < k; c++) {
			raw[c] = 0;
			for (int j = 0; j < k; j++)
				raw[c] += (double)w[(r * k + c) * k + j] * x[j];
			ss += raw[c] * raw[c];
		}
		double inv = 1.0 / sqrt(ss / k + eps);
		for (int c = 0; c < k; c++) {
			double expected = gamma[c] * raw[c] * inv;
			if (fabs(out[r * k + c] - expected) > 3e-5) {
				slog("gemv+rms mismatch row=%d col=%d: got=%f expected=%f\n",
				     r, c, out[r * k + c], expected);
				return 1;
			}
		}
	}
	slog("gemv+rms rows=%d: OK\n", rows);
	return 0;
}

static int run_attention_long(CUmodule mod, int heads, int kv_heads, int dim)
{
	int max_len = 2049;
	size_t qn = heads * dim, kvn = (size_t)max_len * kv_heads * dim;
	float *q = malloc(qn * sizeof(*q));
	float *k = malloc(kvn * sizeof(*k));
	float *v = malloc(kvn * sizeof(*v));
	float *out = malloc(qn * sizeof(*out));
	double *scores = malloc(max_len * sizeof(*scores));
	if (!q || !k || !v || !out || !scores)
		return 1;
	for (size_t i = 0; i < qn; i++)
		q[i] = (float)((int)(i % 127) - 63) * 0.01f;
	for (size_t i = 0; i < kvn; i++) {
		k[i] = (float)((int)(i % 131) - 65) * 0.008f;
		v[i] = (float)((int)(i % 137) - 68) * 0.01f;
	}
	CUdeviceptr dq, dk, dv, dy;
	CHECK(kuMemAlloc(&dq, qn * sizeof(float)));
	CHECK(kuMemAlloc(&dk, kvn * sizeof(float)));
	CHECK(kuMemAlloc(&dv, kvn * sizeof(float)));
	CHECK(kuMemAlloc(&dy, qn * sizeof(float)));
	CHECK(kuMemcpyHtoD(dq, q, qn * sizeof(float)));
	CHECK(kuMemcpyHtoD(dk, k, kvn * sizeof(float)));
	CHECK(kuMemcpyHtoD(dv, v, kvn * sizeof(float)));
	const int lens[] = { 30, 63, 64, 65, 127, 128, 512, 1203, 2048, 2049 };
	const float caps[] = { 0.0f, 20.0f };
	for (unsigned ci = 0; ci < 2; ci++) {
		float cap = caps[ci];
		CUfunction fn;
		CHECK(kuModuleGetFunction(&fn, mod, cap > 0 ?
		                          "attention_decode_gqa_sc" : "attention_decode_gqa"));
		for (unsigned li = 0; li < sizeof(lens) / sizeof(lens[0]); li++) {
			int plen = lens[li], start = 0;
			CHECK(kuMemsetD32(dy, 0x7fc00123u, qn));
			float scale = 1.0f / sqrt((double)dim);
			void *plain[] = { &dq, &dk, &dv, &dy, &heads, &kv_heads,
			                  &dim, &plen, &start, &scale };
			void *sc[] = { &dq, &dk, &dv, &dy, &heads, &kv_heads,
			               &dim, &plen, &start, &scale, &cap };
			CHECK(kuLaunchKernel(fn, heads, 1, 1, 64, 1, 1, 0, NULL,
			                     cap > 0 ? sc : plain, NULL));
			CHECK(kuMemcpyDtoH(out, dy, qn * sizeof(float)));
			for (int h = 0; h < heads; h++) {
				double max = -1e300, sum = 0;
				for (int p = 0; p < plen; p++) {
					double s = 0;
					for (int d = 0; d < dim; d++)
						s += (double)q[h * dim + d] *
						     k[(p * kv_heads + h * kv_heads / heads) * dim + d];
					s *= scale;
					if (cap > 0)
						s = cap * tanh(s / cap);
					scores[p] = s;
					if (s > max)
						max = s;
				}
				for (int p = 0; p < plen; p++) {
					scores[p] = exp(scores[p] - max);
					sum += scores[p];
				}
				for (int d = 0; d < dim; d++) {
					double expected = 0;
					for (int p = 0; p < plen; p++)
						expected += scores[p] *
						            v[(p * kv_heads + h * kv_heads / heads) * dim + d];
					expected /= sum;
					float tol = 1e-4f * (1.0f + fabs(expected));
					if (!isfinite(out[h * dim + d]) || fabs(out[h * dim + d] - expected) > tol) {
						slog("attention long mismatch len=%d cap=%g head=%d dim=%d got=%f expected=%f\n",
						     plen, cap, h, d, out[h * dim + d], expected);
						return 1;
					}
				}
			}
			slog("attention heads=%d kv=%d dim=%d len=%d cap=%g: OK\n",
			     heads, kv_heads, dim, plen, cap);
		}
	}
	kuMemFree(dq); kuMemFree(dk); kuMemFree(dv); kuMemFree(dy);
	free(q); free(k); free(v); free(out); free(scores);
	return 0;
}

/* tol[] is condition-aware: float32 summation in any order can be off by a
   few units of roundoff of sum|w*x|, far above 1e-4*|ref| when terms cancel. */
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

static void q6k_reference(const uint8_t *w, const float *x, float *y, float *tol, int n, int k);

/* Every column is checked against an independent double reference. */
static int run_gemv_cols(CUmodule mod, int kind, int cols, const char *name)
{
	static const int cases[][2] = {
		{ 1, 256 }, { 3, 2048 }, { 17, 2048 }, { 33, 256 },
		{ 257, 2048 }, { 130, 5632 }, { 3, 8192 }, { 3, 8448 },
		{ 8192, 2048 }, { 9728, 2560 }
	};
	int blk = kind ? 210 : 144;
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, name));
	int ncases = cols == 2 ? 8 : (int)(sizeof(cases) / sizeof(cases[0]));
	for (int c = 0; c < ncases; c++) {
		int n = cases[c][0], k = cases[c][1];
		size_t wn = (size_t)n * (k / 256) * blk;
		uint8_t *w = malloc(wn);
		float *x = malloc((size_t)cols * k * sizeof(*x));
		float *out = malloc((size_t)cols * n * sizeof(*out));
		float *ref = malloc((size_t)n * sizeof(*ref));
		float *tols = malloc((size_t)n * sizeof(*tols));
		if (!w || !x || !out || !ref || !tols)
			return 1;
		for (size_t i = 0; i < wn; i++)
			w[i] = (uint8_t)(i * 37u + 11u);
		for (size_t i = 0; i < wn; i += blk) {
			if (kind) {
				w[i + 208] = 0x00; w[i + 209] = 0x3c;
			} else {
				w[i] = 0x00; w[i + 1] = 0x3c;
				w[i + 2] = 0x00; w[i + 3] = 0x38;
			}
		}
		for (int i = 0; i < k; i++) {
			x[i] = (float)(i % 251 - 125) * 0.005f;
			x[k + i] = (float)((i * 7) % 199 - 99) * 0.004f;
		}
		if (cols > 2)
			for (int i = 0; i < k; i++)
				x[2 * k + i] = (float)((i * 13) % 223 - 111) * 0.003f;
		CUdeviceptr dw, dx, dy;
		CHECK(kuMemAlloc(&dw, (wn + 3) & ~(size_t)3));
		CHECK(kuMemAlloc(&dx, (size_t)cols * k * sizeof(float)));
		CHECK(kuMemAlloc(&dy, (size_t)cols * n * sizeof(float)));
		CHECK(kuMemcpyHtoD(dw, w, wn));
		CHECK(kuMemcpyHtoD(dx, x, (size_t)cols * k * sizeof(float)));
		int warps = (n + 15) / 16;
		if (warps > 128)
			warps = 128;
		int logical = warps * 32;
		void *args[] = { &dw, &dx, &dy, &n, &k };
		CHECK(kuLaunchKernel(fn, (logical + 255) / 256, 1, 1,
		                     256, 1, 1, 0, NULL, args, NULL));
		CHECK(kuMemcpyDtoH(out, dy, (size_t)cols * n * sizeof(float)));
		for (int col = 0; col < cols; col++) {
			if (kind)
				q6k_reference(w, x + (size_t)col * k, ref, tols, n, k);
			else
				q4k_reference(w, x + (size_t)col * k, ref, tols, n, k);
			for (int i = 0; i < n; i++) {
				float got = out[(size_t)col * n + i];
				if (!isfinite(got) || fabs(got - ref[i]) > tols[i]) {
					slog("%s col=%d N=%d K=%d row=%d: got=%f expected=%f tol=%f\n",
					     name, col, n, k, i, got, ref[i], tols[i]);
					return 1;
				}
			}
		}
		kuMemFree(dw); kuMemFree(dx); kuMemFree(dy);
		free(w); free(x); free(out); free(ref); free(tols);
		slog("%s N=%d K=%d: OK\n", name, n, k);
	}
	return 0;
}

static int run_gemv2(CUmodule mod)
{
	CUfunction fn;
	if (kuModuleGetFunction(&fn, mod, "q4k_gemv2") == KUDA_SUCCESS &&
	    run_gemv_cols(mod, 0, 2, "q4k_gemv2"))
		return 1;
	if (kuModuleGetFunction(&fn, mod, "q6k_gemv2") == KUDA_SUCCESS &&
	    run_gemv_cols(mod, 1, 2, "q6k_gemv2"))
		return 1;
	if (kuModuleGetFunction(&fn, mod, "q4k_gemvc3") == KUDA_SUCCESS &&
	    run_gemv_cols(mod, 0, 3, "q4k_gemvc3"))
		return 1;
	if (kuModuleGetFunction(&fn, mod, "q4k_gemvc3s1") == KUDA_SUCCESS &&
	    run_gemv_cols(mod, 0, 3, "q4k_gemvc3s1"))
		return 1;
	if (kuModuleGetFunction(&fn, mod, "q6k_gemvc3") == KUDA_SUCCESS &&
	    run_gemv_cols(mod, 1, 3, "q6k_gemvc3"))
		return 1;
	return 0;
}
static int run_q4k_gemv(CUmodule mod)
{
	static const int cases[][2] = {
		{ 1, 256 }, { 2, 256 }, { 3, 2048 }, { 17, 2048 },
		{ 33, 256 }, { 257, 2048 }, { 130, 2048 },
		{ 33, 5632 }, { 2048, 5632 }, { 3, 8192 }, { 3, 8448 }
	};
	static const int cases_r8s1[][2] = {
		{ 10240, 2560 }, { 4096, 2560 }, { 32768, 2048 },
		{ 4097, 2560 }, { 512, 2560 }
	};
	static const struct { const char *name; const int (*cs)[2]; unsigned n; } ks[] = {
		{ "q4k_gemv", cases, sizeof(cases) / sizeof(cases[0]) },
		{ "q4k_gemvr8s1", cases_r8s1, sizeof(cases_r8s1) / sizeof(cases_r8s1[0]) }
	};
	for (unsigned ki = 0; ki < sizeof(ks) / sizeof(ks[0]); ki++) {
	CUfunction fn;
	if (kuModuleGetFunction(&fn, mod, ks[ki].name) != KUDA_SUCCESS)
		continue;
	for (unsigned c = 0; c < ks[ki].n; c++) {
		int n = ks[ki].cs[c][0], k = ks[ki].cs[c][1];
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
		int warps = (n + 15) / 16;
		if (warps > 128)
			warps = 128;
		int logical = warps * 32;
		void *args[] = { &dw, &dx, &dy, &n, &k };
		CHECK(kuLaunchKernel(fn, (logical + 255) / 256, 1, 1,
		                     256, 1, 1, 0, NULL, args, NULL));
		CHECK(kuMemcpyDtoH(out, dy, (size_t)n * sizeof(float)));
		for (int i = 0; i < n; i++) {
			float tol = tols[i];
			if (fabs(out[i] - ref[i]) > tol) {
				slog("%s mismatch N=%d K=%d row=%d: got=%f expected=%f tol=%f\n",
				     ks[ki].name, n, k, i, out[i], ref[i], tol);
				return 1;
			}
		}
		kuMemFree(dw);
		kuMemFree(dx);
		kuMemFree(dy);
		free(w); free(x); free(out); free(ref); free(tols);
		slog("%s N=%d K=%d: OK\n", ks[ki].name, n, k);
	}
	}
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
		{ 3, 768 }, { 130, 5632 }, { 3, 8192 }, { 3, 8448 },
		{ 8193, 2048 }, { 32768, 2048 }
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
		int warps = (n + 15) / 16;
		if (warps > 128)
			warps = 128;
		int logical = warps * 32;
		void *args[] = { &dw, &dx, &dy, &n, &k };
		CHECK(kuLaunchKernel(fn, (logical + 255) / 256, 1, 1,
		                     256, 1, 1, 0, NULL, args, NULL));
		CHECK(kuMemcpyDtoH(out, dy, (size_t)n * sizeof(float)));
		for (int i = 0; i < n; i++) {
			float tol = tols[i];
			if (!isfinite(out[i]) || fabs(out[i] - ref[i]) > tol) {
				slog("q6k_gemv mismatch N=%d K=%d row=%d: got=%f expected=%f tol=%f\n",
				     n, k, i, out[i], ref[i], tol);
				return 1;
			}
		}
		kuMemFree(dw);
		kuMemFree(dx);
		kuMemFree(dy);
		free(w); free(x); free(out); free(ref); free(tols);
		slog("q6k_gemv N=%d K=%d: OK\n", n, k);
	}
	return 0;
}

static int run_q5k_row(CUmodule mod)
{
	static const int cases[][3] = { { 5, 2048, 3 }, { 3, 256, 2 }, { 4, 4096, 0 }, { 2, 2048, 1 } };
	static const uint16_t halves[] = { 0x3c00, 0x3800, 0x4000, 0xbc00, 0x2e66 };
	static const float scales[] = { 1.0f, 0.5f, 2.0f, -1.0f, 0.099975586f };
	CUfunction fn;
	if (kuModuleGetFunction(&fn, mod, "q5k_row") != KUDA_SUCCESS)
		return 0;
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
		void *args[] = { &dw, &dy, &tok, &k };
		CHECK(kuLaunchKernel(fn, (nb + 63) / 64, 1, 1, 64, 1, 1, 0, NULL, args, NULL));
		CHECK(kuMemcpyDtoH(out, dy, (size_t)(k + 1) * sizeof(float)));
		uint32_t guard;
		memcpy(&guard, &out[k], 4);
		if (guard != 0x7fc00123u) {
			slog("q5k_row K=%d: wrote past the row\n", k);
			return 1;
		}
		for (int b = 0; b < nb; b++) {
			size_t bi = (size_t)tok * nb + b;
			const uint8_t *blk = w + bi * 176;
			for (int j = 0; j < 8; j++) {
				uint32_t s, m;
				if (j < 4) {
					s = blk[4 + j] & 63;
					m = blk[8 + j] & 63;
				} else {
					s = (blk[8 + j] & 15) | ((blk[j] >> 6) << 4);
					m = (blk[8 + j] >> 4) | ((blk[4 + j] >> 6) << 4);
				}
				for (int l = 0; l < 32; l++) {
					uint8_t q = blk[48 + (j / 2) * 32 + l];
					uint32_t v = (j & 1) ? (q >> 4) : (q & 15);
					v |= ((blk[16 + l] >> j) & 1) << 4;
					float ref = scales[bi % 5] * (float)s * (float)v -
					            scales[(bi + 2) % 5] * (float)m;
					float got = out[b * 256 + j * 32 + l];
					if (!(fabsf(got - ref) <= 1e-5f * (1.0f + fabsf(ref)))) {
						slog("q5k_row mismatch K=%d tok=%d i=%d: got=%f expected=%f\n",
						     k, tok, b * 256 + j * 32 + l, got, ref);
						return 1;
					}
				}
			}
		}
		kuMemFree(dw); kuMemFree(dy);
		free(w); free(out);
		slog("q5k_row K=%d tok=%d: OK\n", k, tok);
	}
	return 0;
}

static int run_q5k_high(CUmodule mod)
{
	if (!getenv("KUDA_TEST_G4_HIGH"))
		return 0;
	const int tok = 236888, k = 10752, nb = k / 256;
	const size_t row = (size_t)nb * 176;
	const size_t wn = ((size_t)tok + 1) * row;
	static const uint16_t halves[] = { 0x3c00, 0x3800, 0x4000, 0xbc00, 0x2e66 };
	static const float scales[] = { 1.0f, 0.5f, 2.0f, -1.0f, 0.099975586f };
	uint8_t *w = malloc(row);
	float *out = malloc((size_t)(k + 1) * sizeof(*out));
	if (!w || !out)
		return 1;
	for (size_t i = 0; i < row; i++)
		w[i] = (uint8_t)(i * 37u + 11u + (i >> 8) * 5u);
	for (int b = 0; b < nb; b++) {
		size_t bi = (size_t)tok * nb + b, i = (size_t)b * 176;
		w[i] = (uint8_t)halves[bi % 5];
		w[i + 1] = (uint8_t)(halves[bi % 5] >> 8);
		w[i + 2] = (uint8_t)halves[(bi + 2) % 5];
		w[i + 3] = (uint8_t)(halves[(bi + 2) % 5] >> 8);
	}
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "q5k_row"));
	CUdeviceptr dw, dy;
	CHECK(kuMemAlloc(&dw, wn));
	CHECK(kuMemAlloc(&dy, (size_t)(k + 1) * sizeof(float)));
	CHECK(kuMemsetD32(dw, 0, wn / 4));
	CHECK(kuMemcpyHtoD(dw + (size_t)tok * row, w, row));
	for (int mode = 1; mode >= 0; mode--) {
		CUdeviceptr db = mode ? dw + (size_t)tok * row : dw;
		int t = mode ? 0 : tok;
		void *args[] = { &db, &dy, &t, (void *)&k };
		CHECK(kuLaunchKernel(fn, 1, 1, 1, 64, 1, 1, 0, NULL, args, NULL));
		CHECK(kuMemcpyDtoH(out, dy, (size_t)(k + 1) * sizeof(float)));
		for (int b = 0; b < nb; b++) {
		size_t bi = (size_t)tok * nb + b;
		const uint8_t *blk = w + (size_t)b * 176;
		for (int j = 0; j < 8; j++) {
			uint32_t s, m;
			if (j < 4) {
				s = blk[4 + j] & 63; m = blk[8 + j] & 63;
			} else {
				s = (blk[8 + j] & 15) | ((blk[j] >> 6) << 4);
				m = (blk[8 + j] >> 4) | ((blk[4 + j] >> 6) << 4);
			}
			for (int l = 0; l < 32; l++) {
				uint8_t q = blk[48 + (j / 2) * 32 + l];
				uint32_t v = (j & 1) ? (q >> 4) : (q & 15);
				v |= ((blk[16 + l] >> j) & 1) << 4;
				float ref = scales[bi % 5] * (float)s * (float)v -
				            scales[(bi + 2) % 5] * (float)m;
				float got = out[b * 256 + j * 32 + l];
				if (!(fabsf(got - ref) <= 1e-5f * (1.0f + fabsf(ref)))) {
					slog("q5k_high mismatch tok=%d i=%d got=%f expected=%f\n",
					     tok, b * 256 + j * 32 + l, got, ref);
					return 1;
				}
			}
		}
	}
	slog("q5k_high mode=%d tok=%d offset=%zu: OK\n",
	     mode, tok, mode ? 0 : (size_t)tok * row);
	}
	kuMemFree(dw); kuMemFree(dy);
	free(w); free(out);
	return 0;
}

static int run_gelu(CUmodule mod)
{
	CUfunction fn;
	if (kuModuleGetFunction(&fn, mod, "gelu") != KUDA_SUCCESS)
		return 0;
	const int n = 1027;
	float *x = malloc((size_t)n * sizeof(*x));
	float *out = malloc((size_t)n * sizeof(*out));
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
			slog("gelu mismatch i=%d: got=%f expected=%f\n", i, out[i], ref);
			return 1;
		}
	}
	kuMemFree(dx);
	free(x); free(out);
	slog("gelu: OK\n");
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
			slog("q6k_row K=%d: wrote past the row\n", k);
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
					slog("q6k_row mismatch K=%d tok=%d i=%d: got=%f expected=%f\n",
					     k, tok, b * 256 + kk, got, ref);
					return 1;
				}
			}
		}
		kuMemFree(dw);
		kuMemFree(dy);
		free(w); free(out);
		slog("q6k_row K=%d tok=%d: OK\n", k, tok);
	}
	return 0;
}

/* fused kernels are optional: older images do not carry them */
static int optional_fn(CUmodule mod, const char *name, CUfunction *fn)
{
	if (kuModuleGetFunction(fn, mod, name) == KUDA_SUCCESS)
		return 1;
	slog("%s: not in image, skipped\n", name);
	return 0;
}

static int run_add_rmsnorm(CUmodule mod, int cols)
{
	CUfunction fn;
	if (!optional_fn(mod, "add_rmsnorm", &fn))
		return 0;
	const int guard = 8;
	size_t bytes = (size_t)(cols + guard) * sizeof(float);
	CUdeviceptr da, db, ds, dg, dy;
	CHECK(kuMemAlloc(&da, bytes));
	CHECK(kuMemAlloc(&db, bytes));
	CHECK(kuMemAlloc(&ds, bytes));
	CHECK(kuMemAlloc(&dg, bytes));
	CHECK(kuMemAlloc(&dy, bytes));
	float *a = malloc(bytes), *b = malloc(bytes), *g = malloc(bytes);
	float *s = malloc(bytes), *y = malloc(bytes);
	if (!a || !b || !g || !s || !y)
		return 1;
	for (int i = 0; i < cols + guard; i++) {
		a[i] = (float)((i * 13) % 127) * 0.01f - 0.6f;
		b[i] = (float)((i * 29) % 113) * 0.02f - 1.1f;
		g[i] = 0.5f + (float)(i % 11) * 0.05f;
		s[i] = y[i] = 1234.5f;
	}
	CHECK(kuMemcpyHtoD(da, a, bytes));
	CHECK(kuMemcpyHtoD(db, b, bytes));
	CHECK(kuMemcpyHtoD(dg, g, bytes));
	CHECK(kuMemcpyHtoD(ds, s, bytes));
	CHECK(kuMemcpyHtoD(dy, y, bytes));
	float eps = 1e-5f;
	void *args[] = { &da, &db, &ds, &dg, &dy, &cols, &eps };
	CHECK(kuLaunchKernel(fn, 1, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
	CHECK(kuCtxSynchronize());
	CHECK(kuMemcpyDtoH(s, ds, bytes));
	CHECK(kuMemcpyDtoH(y, dy, bytes));
	double ss = 0;
	for (int i = 0; i < cols; i++) {
		float v = a[i] + b[i];
		ss += (double)v * v;
	}
	double inv = 1.0 / sqrt(ss / cols + eps);
	for (int i = 0; i < cols + guard; i++) {
		float v = a[i] + b[i];
		double es = i < cols ? v : 1234.5, ey = i < cols ? g[i] * v * inv : 1234.5;
		if (s[i] != (float)es || fabs(y[i] - ey) > 2e-5) {
			slog("add_rmsnorm cols=%d mismatch[%d]: s=%f/%f y=%f/%f\n",
			     cols, i, s[i], es, y[i], ey);
			return 1;
		}
	}
	slog("add_rmsnorm cols=%d: OK\n", cols);
	kuMemFree(da); kuMemFree(db); kuMemFree(ds); kuMemFree(dg); kuMemFree(dy);
	free(a); free(b); free(g); free(s); free(y);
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
			slog("silu_mul mismatch[%d]: got=%f expected=%f\n", i, h[i], expected);
			return 1;
		}
	}
	slog("silu_mul n=%d: OK\n", n);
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
					slog("rope_qk neox=%d ff=%d part=%d row=%d pair=%d: got=%f,%f expected=%f,%f\n",
					     neox, with_ff, part, r, j, out[i0], out[i1], e0, e1);
					return 1;
				}
			}
		}
	}
	for (int i = 0; i < kn; i++) {
		if ((i < koff || i >= koff + hk * cols) && ok[i] != k[i]) {
			slog("rope_qk neox=%d ff=%d touched k[%d] outside its slot\n", neox, with_ff, i);
			return 1;
		}
	}
	slog("rope_qk neox=%d ff=%d: OK\n", neox, with_ff);
	kuMemFree(dq); kuMemFree(dk); kuMemFree(dff);
	free(q); free(k); free(oq); free(ok);
	return 0;
}

static int run_argmax(CUmodule mod)
{
	CUfunction fn;
	if (!optional_fn(mod, "argmax_f32", &fn))
		return 0;
	static const struct { int n, at, tie; } cases[] = {
		{ 128256, 77777, -1 }, { 128256, 0, -1 }, { 128256, 128255, -1 },
		{ 128256, 2047, 2048 }, { 128256, 513, 100001 }, { 128256, 128250, 128253 },
		{ 1003, 1001, 1002 }, { 1003, 7, -1 }, { 7, 6, -1 }, { 8, 3, 5 }, { 1, 0, -1 }
	};
	const int nmax = 128256;
	CUdeviceptr dx, dout;
	CHECK(kuMemAlloc(&dx, (size_t)nmax * sizeof(float)));
	CHECK(kuMemAlloc(&dout, 2 * sizeof(int)));
	float *x = malloc((size_t)nmax * sizeof(float));
	if (!x)
		return 1;
	for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		int n = cases[c].n, out[2] = { -1, 0x5a5a5a5a };
		for (int i = 0; i < nmax; i++)
			x[i] = (float)((i * 7919u) % 10007u) * 0.001f - 5.0f;
		/* past-the-end values are larger and must not be seen */
		for (int i = n; i < nmax; i++)
			x[i] = 100.0f;
		x[cases[c].at] = 50.0f;
		if (cases[c].tie >= 0)
			x[cases[c].tie] = 50.0f;
		CHECK(kuMemcpyHtoD(dx, x, (size_t)nmax * sizeof(float)));
		CHECK(kuMemcpyHtoD(dout, out, sizeof(out)));
		void *args[] = { &dx, &n, &dout };
		CHECK(kuLaunchKernel(fn, 1, 1, 1, 1024, 1, 1, 0, NULL, args, NULL));
		CHECK(kuMemcpyDtoH(out, dout, sizeof(out)));
		int best = 0;
		for (int i = 1; i < n; i++)
			if (x[i] > x[best])
				best = i;
		if (out[0] != best || out[1] != 0x5a5a5a5a) {
			slog("argmax n=%d at=%d tie=%d: got=%d expected=%d guard=%x\n",
			     n, cases[c].at, cases[c].tie, out[0], best, out[1]);
			return 1;
		}
	}
	slog("argmax_f32: %u cases OK\n", (unsigned)(sizeof(cases) / sizeof(cases[0])));
	kuMemFree(dx); kuMemFree(dout);
	free(x);
	return 0;
}

/* three weights against one x in a single launch; a zero row count is a null slot */
static int run_gemv3(CUmodule mod, int q6)
{
	static const int cases[][4] = {
		{ 2048, 512, 512, 2048 }, { 17, 130, 257, 2048 }, { 1, 1, 1, 256 },
		{ 3, 33, 0, 5632 }, { 1024, 1030, 0, 2048 }, { 9, 0, 7, 256 },
		{ 40, 0, 0, 512 }
	};
	const char *name = q6 ? "q6k_gemv3" : "q4k_gemv3";
	const size_t blk = q6 ? 210 : 144;
	CUfunction fn;
	if (!optional_fn(mod, name, &fn))
		return 0;
	for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		int k = cases[c][3], n[3], warps = 0;
		CUdeviceptr dw[3] = { 0, 0, 0 }, dy[3] = { 0, 0, 0 }, dx;
		float *ref[3] = { NULL, NULL, NULL }, *tols[3] = { NULL, NULL, NULL };
		float *x = malloc((size_t)k * sizeof(*x));
		if (!x)
			return 1;
		for (int i = 0; i < k; i++)
			x[i] = (float)(i % 251 - 125) * 0.005f;
		CHECK(kuMemAlloc(&dx, (size_t)k * sizeof(float)));
		CHECK(kuMemcpyHtoD(dx, x, (size_t)k * sizeof(float)));
		for (int m = 0; m < 3; m++) {
			n[m] = cases[c][m];
			warps += (n[m] + 15) / 16;
			if (!n[m])
				continue;
			size_t wn = (size_t)n[m] * (k / 256) * blk;
			uint8_t *w = malloc(wn);
			ref[m] = malloc((size_t)n[m] * sizeof(float));
			tols[m] = malloc((size_t)n[m] * sizeof(float));
			if (!w || !ref[m] || !tols[m])
				return 1;
			for (size_t i = 0; i < wn; i++)
				w[i] = (uint8_t)(i * 37u + 11u + (unsigned)m * 101u);
			for (size_t i = 0; i < wn; i += blk) {
				if (q6) {
					w[i + 208] = 0x00; w[i + 209] = 0x3c;
				} else {
					w[i] = 0x00; w[i + 1] = 0x3c;
					w[i + 2] = 0x00; w[i + 3] = 0x38;
				}
			}
			if (q6)
				q6k_reference(w, x, ref[m], tols[m], n[m], k);
			else
				q4k_reference(w, x, ref[m], tols[m], n[m], k);
			CHECK(kuMemAlloc(&dw[m], (wn + 3) & ~(size_t)3));
			CHECK(kuMemcpyHtoD(dw[m], w, wn));
			/* one guard word past the rows */
			CHECK(kuMemAlloc(&dy[m], (size_t)(n[m] + 1) * sizeof(float)));
			CHECK(kuMemsetD32(dy[m], 0x7fc00123u, (size_t)n[m] + 1));
			free(w);
		}
		void *args[] = { &dw[0], &dy[0], &n[0], &dw[1], &dy[1], &n[1],
		                 &dw[2], &dy[2], &n[2], &dx, &k };
		CHECK(kuLaunchKernel(fn, (warps * 32 + 255) / 256, 1, 1,
		                     256, 1, 1, 0, NULL, args, NULL));
		for (int m = 0; m < 3; m++) {
			if (!n[m])
				continue;
			float *out = malloc((size_t)(n[m] + 1) * sizeof(*out));
			if (!out)
				return 1;
			CHECK(kuMemcpyDtoH(out, dy[m], (size_t)(n[m] + 1) * sizeof(float)));
			for (int i = 0; i < n[m]; i++) {
				if (!(fabs(out[i] - ref[m][i]) <= tols[m][i])) {
					slog("%s mismatch N=%d,%d,%d K=%d slot=%d row=%d: got=%f expected=%f tol=%f\n",
					     name, n[0], n[1], n[2], k, m, i, out[i], ref[m][i], tols[m][i]);
					return 1;
				}
			}
			uint32_t guard;
			memcpy(&guard, &out[n[m]], sizeof(guard));
			if (guard != 0x7fc00123u) {
				slog("%s N=%d,%d,%d K=%d slot=%d wrote past the rows\n",
				     name, n[0], n[1], n[2], k, m);
				return 1;
			}
			free(out); free(ref[m]); free(tols[m]);
			kuMemFree(dw[m]);
			kuMemFree(dy[m]);
		}
		kuMemFree(dx);
		free(x);
		slog("%s N=%d,%d,%d K=%d: OK\n", name, n[0], n[1], n[2], k);
	}
	return 0;
}

static double bench_now_ms(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (double)ts.tv_sec * 1e3 + (double)ts.tv_nsec * 1e-6;
}

static int run_bench_attention(CUmodule mod)
{
	int heads = 32, kv = 8, dim = 64, ctx = 2048;
	const int lens[] = { 30, 128, 512, 1203, 2048 };
	const int iters = 64;
	float scale = 0.125f;
	CUdeviceptr q, k, v, y;
	CHECK(kuMemAlloc(&q, (size_t)heads * dim * sizeof(float)));
	CHECK(kuMemAlloc(&k, (size_t)ctx * kv * dim * sizeof(float)));
	CHECK(kuMemAlloc(&v, (size_t)ctx * kv * dim * sizeof(float)));
	CHECK(kuMemAlloc(&y, (size_t)heads * dim * sizeof(float)));
	CHECK(kuMemsetD32(q, 0x3f000000u, (size_t)heads * dim));
	CHECK(kuMemsetD32(k, 0x3e800000u, (size_t)ctx * kv * dim));
	CHECK(kuMemsetD32(v, 0x3f000000u, (size_t)ctx * kv * dim));
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "attention_decode_gqa"));
	for (unsigned i = 0; i < sizeof(lens) / sizeof(lens[0]); i++) {
		int plen = lens[i];
		void *args[] = { &q, &k, &v, &y, &heads, &kv, &dim, &plen, &ctx, &scale };
		for (int j = 0; j < 2; j++)
			CHECK(kuLaunchKernel(fn, heads, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		double start = bench_now_ms();
		for (int j = 0; j < iters; j++)
			CHECK(kuLaunchKernel(fn, heads, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		slog("bench attention heads=%d kv=%d dim=%d plen=%d iterations=%d %.4f ms/iter\n",
		     heads, kv, dim, plen, iters, (bench_now_ms() - start) / iters);
	}
	kuMemFree(q); kuMemFree(k); kuMemFree(v); kuMemFree(y);
	return 0;
}

static int bench_warp_cap(void)
{
	const char *s = getenv("KUDA_GEMV_WARPS");
	if (!s || !*s)
		return 128;
	int v = atoi(s);
	return v >= 16 && v <= 1024 ? v : 128;
}

/* per-launch cost of the small decode-step operators at Llama-3.2-1B sizes */
static int run_bench_small(CUmodule mod)
{
	const int E = 2048, FF = 8192, V = 128256, hq = 32, hk = 8, hd = 64, iters = 64;
	const int one = 1, pos = 9, neox = 0, plen = 30, ctx_max = 2048, zero = 0;
	float eps = 1e-5f, base = 500000.0f, scale = 0.125f;
	CUdeviceptr d[5], dv, dout;
	for (int i = 0; i < 5; i++) {
		CHECK(kuMemAlloc(&d[i], (size_t)FF * sizeof(float)));
		CHECK(kuMemsetD32(d[i], 0x3f000000u, FF));
	}
	CHECK(kuMemAlloc(&dv, (size_t)V * sizeof(float)));
	CHECK(kuMemsetD32(dv, 0x3f000000u, V));
	CHECK(kuMemAlloc(&dout, sizeof(int)));
	struct { const char *name; int n, grid, block; void *args[11]; } ops[] = {
		{ "vec_add", E, (E + 127) / 128, 128, { &d[0], &d[1], &d[2], (void *)&E } },
		{ "rmsnorm", E, 1, 64, { &d[0], &d[1], &d[2], (void *)&one, (void *)&E, &eps } },
		{ "add_rmsnorm", E, 1, 256,
		  { &d[0], &d[1], &d[2], &d[3], &d[4], (void *)&E, &eps } },
		{ "silu", FF, (FF + 127) / 128, 128, { &d[0], (void *)&FF } },
		{ "vec_mul", FF, (FF + 127) / 128, 128, { &d[0], &d[1], &d[2], (void *)&FF } },
		{ "silu_mul", FF, (FF + 127) / 128, 128, { &d[0], &d[1], &d[2], (void *)&FF } },
		{ "rope_scaled", hq * hd, (hq * hd / 2 + 63) / 64, 64,
		  { &d[0], (void *)&hq, (void *)&hd, (void *)&hq, (void *)&pos, &base, &d[3] } },
		{ "rope_qk", (hq + hk) * hd, ((hq + hk) * hd / 2 + 63) / 64, 64,
		  { &d[0], (void *)&hq, (void *)&hq, &d[1], (void *)&hk, (void *)&hk,
		    (void *)&hd, (void *)&pos, &base, &d[3], (void *)&neox } },
		{ "argmax_f32", V, 1, 1024, { &dv, (void *)&V, &dout } },
		{ "q6k_row", E, 1, 64, { &d[0], &d[2], (void *)&zero, (void *)&E } },
		{ "attention_decode_gqa", plen, hq, 256,
		  { &d[0], &dv, &dv, &d[2], (void *)&hq, (void *)&hk, (void *)&hd,
		    (void *)&plen, (void *)&ctx_max, &scale } },
	};
	{
		/* empty driver round trip: the IPC share of a launch */
		const int n = 4096;
		CHECK(kuCtxSynchronize());
		double t0 = bench_now_ms();
		for (int i = 0; i < n; i++)
			g2d_cl_finish();
		slog("bench op_ipc_null n=0 k=0 iterations=%d %.4f ms/iter\n",
		     n, (bench_now_ms() - t0) / n);
	}
	for (unsigned o = 0; o < sizeof(ops) / sizeof(ops[0]); o++) {
		CUfunction fn;
		if (kuModuleGetFunction(&fn, mod, ops[o].name) != KUDA_SUCCESS)
			continue;
		for (int i = 0; i < 2; i++)
			CHECK(kuLaunchKernel(fn, ops[o].grid, 1, 1, ops[o].block, 1, 1,
			                     0, NULL, ops[o].args, NULL));
		CHECK(kuCtxSynchronize());
		double t0 = bench_now_ms();
		for (int i = 0; i < iters; i++)
			CHECK(kuLaunchKernel(fn, ops[o].grid, 1, 1, ops[o].block, 1, 1,
			                     0, NULL, ops[o].args, NULL));
		CHECK(kuCtxSynchronize());
		double elapsed = bench_now_ms() - t0;
		slog("bench op_%s n=%d k=0 iterations=%d %.4f ms/iter\n",
		     ops[o].name, ops[o].n, iters, elapsed / iters);
	}
	for (int i = 0; i < 5; i++)
		kuMemFree(d[i]);
	kuMemFree(dv);
	kuMemFree(dout);
	return 0;
}

static int run_bench(CUmodule mod)
{
	static const struct {
		const char *name;
		const char *kernel;
		int n, k, kind, iterations;
	} specs[] = {
		{ "vec_add", "vec_add", 4 * 1024 * 1024, 0, 0, 16 },
		{ "gemv_f32", "gemv", 4096, 2048, 1, 16 },
		{ "g4f_igate", "gemv", 256, 2560, 1, 16 },
		{ "g4f_proj", "gemv", 2560, 256, 1, 16 },
		{ "g4f_ple", "gemv", 10752, 2560, 1, 16 },
		{ "g4q_gate", "q4k_gemv", 10240, 2560, 2, 16 },
		{ "g4q_down", "q4k_gemv", 2560, 10240, 2, 16 },
		{ "g4q_q", "q4k_gemv", 4096, 2560, 2, 16 },
		{ "g4q_o", "q4k_gemv", 2560, 4096, 2, 16 },
		{ "g4q_down6", "q6k_gemv", 2560, 10240, 3, 16 },
		{ "g4q_v6", "q6k_gemv", 1024, 2560, 3, 16 },
		{ "q4k_gemv", "q4k_gemv", 32768, 2048, 2, 16 },
		{ "q6k_gemv", "q6k_gemv", 32768, 2048, 3, 16 },
		{ "q4k_qo", "q4k_gemv", 2048, 2048, 2, 16 },
		{ "q4k_kv", "q4k_gemv", 512, 2048, 2, 16 },
		{ "q4k_ffn_up", "q4k_gemv", 5632, 2048, 2, 16 },
		{ "q4k_ffn_down", "q4k_gemv", 2048, 5632, 2, 16 },
		{ "q6k_v", "q6k_gemv", 512, 2048, 3, 16 },
		{ "q4k_gate_8k", "q4k_gemv", 8192, 2048, 2, 16 },
		{ "q4k_down_8k", "q4k_gemv", 2048, 8192, 2, 16 },
		{ "q6k_down_8k", "q6k_gemv", 2048, 8192, 3, 16 },
		{ "q6k_qo", "q6k_gemv", 2048, 2048, 3, 16 },
		{ "q6k_lm_head", "q6k_gemv", 128256, 2048, 3, 16 },
		/* size scan (KUDA_BENCH_FILTER=scan): fits the per-launch floor and the
		   asymptotic rate of one GEMV kernel */
		{ "scan_q4k_512x2048", "q4k_gemv", 512, 2048, 2, 16 },
		{ "scan_q4k_1024x2048", "q4k_gemv", 1024, 2048, 2, 16 },
		{ "scan_q4k_2048x2048", "q4k_gemv", 2048, 2048, 2, 16 },
		{ "scan_q4k_4096x2048", "q4k_gemv", 4096, 2048, 2, 16 },
		{ "scan_q4k_8192x2048", "q4k_gemv", 8192, 2048, 2, 16 },
		{ "scan_q4k_16384x2048", "q4k_gemv", 16384, 2048, 2, 16 },
		{ "scan_q4k_32768x2048", "q4k_gemv", 32768, 2048, 2, 16 },
		{ "scan_q4k_512x8192", "q4k_gemv", 512, 8192, 2, 16 },
		{ "scan_q4k_2048x8192", "q4k_gemv", 2048, 8192, 2, 16 },
		{ "scan_q4k_8192x8192", "q4k_gemv", 8192, 8192, 2, 16 },
		{ "scan_q6k_512x2048", "q6k_gemv", 512, 2048, 3, 16 },
		{ "scan_q6k_1024x2048", "q6k_gemv", 1024, 2048, 3, 16 },
		{ "scan_q6k_2048x2048", "q6k_gemv", 2048, 2048, 3, 16 },
		{ "scan_q6k_4096x2048", "q6k_gemv", 4096, 2048, 3, 16 },
		{ "scan_q6k_8192x2048", "q6k_gemv", 8192, 2048, 3, 16 },
		{ "scan_q6k_16384x2048", "q6k_gemv", 16384, 2048, 3, 16 },
		{ "scan_q6k_32768x2048", "q6k_gemv", 32768, 2048, 3, 16 },
		{ "scan_q6k_512x8192", "q6k_gemv", 512, 8192, 3, 16 },
		{ "scan_q6k_2048x8192", "q6k_gemv", 2048, 8192, 3, 16 },
		{ "scan_q6k_8192x8192", "q6k_gemv", 8192, 8192, 3, 16 }
	};
	const char *filter = getenv("KUDA_BENCH_FILTER");
	for (unsigned s = 0; s < sizeof(specs) / sizeof(specs[0]); s++) {
		int n = specs[s].n, k = specs[s].k, kind = specs[s].kind;
		if (filter && *filter && !strstr(specs[s].name, filter))
			continue;
		if (!strncmp(specs[s].name, "scan", 4) && !(filter && strstr(filter, "scan")))
			continue;
		size_t wn = kind >= 2 ? (size_t)n * (k / 256) * (kind == 2 ? 144 : 210) :
		            (size_t)n * (kind == 0 ? 1 : k) * sizeof(float);
		size_t xn = (size_t)(kind == 0 ? n : k) * sizeof(float);
		size_t yn = (size_t)n * sizeof(float);
		uint8_t *w = malloc(wn);
		float *x = malloc(xn);
		if (!w || !x)
			return 1;
		for (size_t i = 0; i < wn; i++)
			w[i] = (uint8_t)(i * 37u + 11u);
		if (kind >= 2) {
			size_t stride = kind == 2 ? 144 : 210;
			size_t half_off = kind == 2 ? 0 : 208;
			for (size_t i = 0; i < wn; i += stride) {
				w[i + half_off] = 0x00; w[i + half_off + 1] = 0x3c;
				if (kind == 2) {
					w[i + 2] = 0x00; w[i + 3] = 0x38;
				}
			}
		} else {
			for (size_t i = 0; i < wn / sizeof(float); i++)
				((float *)w)[i] = (float)(i % 127) * 0.001f;
		}
		for (size_t i = 0; i < xn / sizeof(float); i++)
			x[i] = (float)(i % 251 - 125) * 0.005f;
		CUdeviceptr dw, dx, dy;
		CHECK(kuMemAlloc(&dw, wn));
		CHECK(kuMemAlloc(&dx, xn));
		CHECK(kuMemAlloc(&dy, yn));
		CHECK(kuMemcpyHtoD(dw, w, wn));
		CHECK(kuMemcpyHtoD(dx, x, xn));
		CUfunction fn;
		CHECK(kuModuleGetFunction(&fn, mod, specs[s].kernel));
		CUdeviceptr null_ptr = 0;
		void *args[6] = { &dw, &dx, &dy, &n, &k, NULL };
		unsigned grid = 1, block = 256;
		if (kind == 0) {
			grid = (n + 127) / 128;
			block = 128;
		} else if (kind == 1) {
			args[2] = &null_ptr;
			args[3] = &dy;
			args[4] = &n;
			args[5] = &k;
			grid = (n * 32 + 255) / 256;
		} else {
			int warps = (n + 15) / 16;
			int cap = bench_warp_cap();
			if (warps > cap)
				warps = cap;
			grid = (warps * 32 + 255) / 256;
			/* KUDA_GEMV_RPW: one 64-thread workgroup per <rpw> rows */
			const char *rpw = getenv("KUDA_GEMV_RPW");
			if (rpw && atoi(rpw) > 0)
				grid = ((n + atoi(rpw) - 1) / atoi(rpw) + 3) / 4;
		}
		for (int i = 0; i < 2; i++)
			CHECK(kuLaunchKernel(fn, grid, 1, 1, block, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		double t0 = bench_now_ms();
		for (int i = 0; i < specs[s].iterations; i++)
			CHECK(kuLaunchKernel(fn, grid, 1, 1, block, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		double elapsed = bench_now_ms() - t0;
		double bytes = (double)(wn + xn + yn) * specs[s].iterations;
		slog("bench %s n=%d k=%d iterations=%d %.3f ms/iter %.2f GB/s\n",
		     specs[s].name, n, k, specs[s].iterations,
		     elapsed / specs[s].iterations, bytes / elapsed * 1e-6);
		kuMemFree(dw);
		kuMemFree(dx);
		kuMemFree(dy);
		free(w); free(x);
	}
	return 0;
}

/* fused multi-weight GEMV at Llama-3.2-1B shapes */
/* real batched kernels against the single-column one at model shapes:
 * one weight read feeding two x columns should cost well under 2x */
/* single-allocation threshold scan: one buffer at a time, GPU-written then
 * read back, freed before the next size.  Pinpoints where large contiguous
 * device allocations start failing on a given unit. */
static int run_bench_alloc(CUmodule mod)
{
	static const int mb[] = { 32, 64, 96, 128, 160, 192, 208, 215, 224, 256 };
	CUfunction fn = NULL;
	int do_gemv = getenv("KUDA_BENCH_ALLOC_GEMV") != NULL;
	if (do_gemv)
		CHECK(kuModuleGetFunction(&fn, mod, "q6k_gemv"));
	const int k = 2048;
	for (unsigned i = 0; i < sizeof(mb) / sizeof(mb[0]); i++) {
		size_t bytes = (size_t)mb[i] * 1024 * 1024;
		CUdeviceptr d;
		if (getenv("KUDA_BENCH_ALLOC_HOST")) {
			slog("host %d MB: malloc\n", mb[i]);
			uint8_t *h = malloc(bytes);
			if (!h) { slog("host %d MB: MALLOC FAILED\n", mb[i]); continue; }
			slog("host %d MB: filling\n", mb[i]);
			for (size_t j = 0; j < bytes; j++) h[j] = (uint8_t)(j * 37u + 11u);
			slog("host %d MB: OK h0=%u\n", mb[i], h[0]);
			if (getenv("KUDA_BENCH_ALLOC_FULL")) {
				/* exact run_bench sequence, host buffer kept alive */
				int n = 128256, kk = 2048;
				size_t wn = (size_t)n * (kk / 256) * 210;
				if (bytes < wn) { free(h); continue; }
				CUdeviceptr dd, dxx, dyy;
				CHECK(kuMemAlloc(&dd, wn));
				CHECK(kuMemAlloc(&dxx, (size_t)kk * 4));
				CHECK(kuMemAlloc(&dyy, (size_t)n * 4));
				slog("full %d MB: h2d\n", mb[i]);
				CHECK(kuMemcpyHtoD(dd, h, wn));
				if (getenv("KUDA_BENCH_FULL_CLEANX"))
					CHECK(kuMemsetD32(dxx, 0x3f000000u, kk));
				else
					CHECK(kuMemcpyHtoD(dxx, h, (size_t)kk * 4));
				CUfunction f2;
				CHECK(kuModuleGetFunction(&f2, mod, "q6k_gemv"));
				void *ar[6] = { &dd, &dxx, &dyy, &n, &kk, NULL };
				int wp = (n + 15) / 16; if (wp > 128) wp = 128;
				unsigned gr = (wp * 32 + 255) / 256;
				slog("full %d MB: launch grid=%u\n", mb[i], gr);
				for (int t = 0; t < 16; t++)
					CHECK(kuLaunchKernel(f2, gr, 1, 1, 256, 1, 1, 0, NULL, ar, NULL));
				CHECK(kuCtxSynchronize());
				slog("full %d MB: OK\n", mb[i]);
				kuMemFree(dd); kuMemFree(dxx); kuMemFree(dyy);
				free(h);
				continue;
			}
			if (getenv("KUDA_BENCH_ALLOC_H2D")) {
				CUdeviceptr dd;
				slog("h2d %d MB: alloc\n", mb[i]);
				CHECK(kuMemAlloc(&dd, bytes));
				slog("h2d %d MB: copying\n", mb[i]);
				CHECK(kuMemcpyHtoD(dd, h, bytes));
				CHECK(kuCtxSynchronize());
				float vv = 0;
				CHECK(kuMemcpyDtoH(&vv, dd, sizeof(vv)));
				slog("h2d %d MB: OK\n", mb[i]);
				kuMemFree(dd);
			}
			free(h);
			continue;
		}
		slog("alloc %d MB: requesting\n", mb[i]);
		if (kuMemAlloc(&d, bytes) != KUDA_SUCCESS) {
			slog("alloc %d MB: ALLOC FAILED\n", mb[i]);
			continue;
		}
		slog("alloc %d MB: allocated, memset\n", mb[i]);
		CHECK(kuMemsetD32(d, 0x3f800000u, bytes / 4));
		CHECK(kuCtxSynchronize());
		float v = 0;
		CHECK(kuMemcpyDtoH(&v, d, sizeof(v)));
		slog("alloc %d MB: OK readback %.1f\n", mb[i], v);
		if (do_gemv) {
			int n = (int)(bytes / ((size_t)(k / 256) * 210));
			CUdeviceptr dx, dy;
			CHECK(kuMemAlloc(&dx, (size_t)k * sizeof(float)));
			CHECK(kuMemsetD32(dx, 0x3f000000u, k));
			CHECK(kuMemAlloc(&dy, (size_t)n * sizeof(float)));
			int warps = (n + 15) / 16;
			if (warps > 128) warps = 128;
			void *args[] = { &d, &dx, &dy, &n, &k };
			slog("alloc %d MB: gemv n=%d launching\n", mb[i], n);
			CHECK(kuLaunchKernel(fn, (warps * 32 + 255) / 256, 1, 1,
			                     256, 1, 1, 0, NULL, args, NULL));
			CHECK(kuCtxSynchronize());
			float o = 0;
			CHECK(kuMemcpyDtoH(&o, dy, sizeof(o)));
			slog("alloc %d MB: gemv OK y0=%.3f\n", mb[i], o);
			kuMemFree(dx); kuMemFree(dy);
		}
		kuMemFree(d);
	}
	return 0;
}
static int run_bench_gemv2(CUmodule mod)
{
	static const struct {
		const char *name, *one, *two;
		int n, k, blk;
	} specs[] = {
		{ "g2_q4k_o",    "q4k_gemv", "q4k_gemv2", 2048, 2048, 144 },
		{ "g2_q4k_gate", "q4k_gemv", "q4k_gemv2", 8192, 2048, 144 },
		{ "g2_q4k_down", "q4k_gemv", "q4k_gemv2", 2048, 8192, 144 },
		{ "g2_q6k_o",    "q6k_gemv", "q6k_gemv2", 2048, 2048, 210 },
		{ "g2_q6k_down", "q6k_gemv", "q6k_gemv2", 2048, 8192, 210 },
		{ "g2i_q4k_gate", "q4k_gemv", "q4k_gemv2", 8192, 2048, 144 },
		{ "g2i_q4k_big", "q4k_gemv", "q4k_gemv2", 32768, 2048, 144 }
	};
	const char *filter = getenv("KUDA_BENCH_FILTER");
	const int iters = 16;
	for (unsigned s = 0; s < sizeof(specs) / sizeof(specs[0]); s++) {
		if (filter && *filter && !strstr(specs[s].name, filter))
			continue;
		CUfunction f1, f2;
		if (kuModuleGetFunction(&f1, mod, specs[s].one) != KUDA_SUCCESS ||
		    kuModuleGetFunction(&f2, mod, specs[s].two) != KUDA_SUCCESS)
			continue;
		int n = specs[s].n, k = specs[s].k;
		size_t wn = ((size_t)n * (k / 256) * specs[s].blk + 3) & ~(size_t)3;
		CUdeviceptr dw, dx, dy;
		CHECK(kuMemAlloc(&dw, wn));
		CHECK(kuMemsetD32(dw, 0x3c003c00u, wn / 4));
		CHECK(kuMemAlloc(&dx, (size_t)2 * k * sizeof(float)));
		CHECK(kuMemsetD32(dx, 0x3f000000u, 2 * k));
		CHECK(kuMemAlloc(&dy, (size_t)2 * n * sizeof(float)));
		int warps = (n + 15) / 16;
		if (warps > 128)
			warps = 128;
		unsigned grid = (warps * 32 + 255) / 256;
		void *args[] = { &dw, &dx, &dy, &n, &k };
		double ms[2];
		for (int which = 0; which < 2; which++) {
			CUfunction f = which ? f2 : f1;
			for (int i = 0; i < 2; i++)
				CHECK(kuLaunchKernel(f, grid, 1, 1, 256, 1, 1, 0, NULL,
				                     args, NULL));
			CHECK(kuCtxSynchronize());
			double t0 = bench_now_ms();
			for (int i = 0; i < iters; i++)
				CHECK(kuLaunchKernel(f, grid, 1, 1, 256, 1, 1, 0, NULL,
				                     args, NULL));
			CHECK(kuCtxSynchronize());
			ms[which] = (bench_now_ms() - t0) / iters;
		}
		slog("bench %s n=%d k=%d 1col %.4f ms 2col %.4f ms ratio %.3f\n",
		     specs[s].name, n, k, ms[0], ms[1], ms[1] / ms[0]);
		kuMemFree(dw); kuMemFree(dx); kuMemFree(dy);
	}
	return 0;
}
static int run_bench_gemv3(CUmodule mod)
{
	static const struct {
		const char *name;
		const char *kernel;
		int n[3], k, blk;
	} specs[] = {
		{ "q4k3_qkv", "q4k_gemv3", { 2048, 512, 512 }, 2048, 144 },
		{ "q4k3_qk", "q4k_gemv3", { 2048, 512, 0 }, 2048, 144 },
		{ "q4k3_gateup", "q4k_gemv3", { 8192, 8192, 0 }, 2048, 144 },
		{ "q6k3_qkv", "q6k_gemv3", { 2048, 512, 512 }, 2048, 210 }
	};
	const char *filter = getenv("KUDA_BENCH_FILTER");
	const int iters = 16;
	for (unsigned s = 0; s < sizeof(specs) / sizeof(specs[0]); s++) {
		CUfunction fn;
		if (filter && *filter && !strstr(specs[s].name, filter))
			continue;
		if (kuModuleGetFunction(&fn, mod, specs[s].kernel) != KUDA_SUCCESS)
			continue;
		int k = specs[s].k, n[3], warps = 0;
		double bytes = 0;
		CUdeviceptr dw[3] = { 0, 0, 0 }, dy[3] = { 0, 0, 0 }, dx;
		CHECK(kuMemAlloc(&dx, (size_t)k * sizeof(float)));
		CHECK(kuMemsetD32(dx, 0x3f000000u, k));
		for (int m = 0; m < 3; m++) {
			n[m] = specs[s].n[m];
			warps += (n[m] + 15) / 16;
			if (!n[m])
				continue;
			size_t wn = ((size_t)n[m] * (k / 256) * specs[s].blk + 3) & ~(size_t)3;
			CHECK(kuMemAlloc(&dw[m], wn));
			CHECK(kuMemsetD32(dw[m], 0x3c003c00u, wn / 4));
			CHECK(kuMemAlloc(&dy[m], (size_t)n[m] * sizeof(float)));
			bytes += (double)wn;
		}
		void *args[] = { &dw[0], &dy[0], &n[0], &dw[1], &dy[1], &n[1],
		                 &dw[2], &dy[2], &n[2], &dx, &k };
		unsigned grid = (warps * 32 + 255) / 256;
		for (int i = 0; i < 2; i++)
			CHECK(kuLaunchKernel(fn, grid, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		double t0 = bench_now_ms();
		for (int i = 0; i < iters; i++)
			CHECK(kuLaunchKernel(fn, grid, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		double elapsed = bench_now_ms() - t0;
		slog("bench %s n=%d k=%d iterations=%d %.3f ms/iter %.2f GB/s\n",
		     specs[s].name, n[0] + n[1] + n[2], k, iters, elapsed / iters,
		     bytes * iters / elapsed * 1e-6);
		for (int m = 0; m < 3; m++) {
			if (!n[m])
				continue;
			kuMemFree(dw[m]);
			kuMemFree(dy[m]);
		}
		kuMemFree(dx);
	}
	return 0;
}
/* fused launch, one x column against N; KUDA_GEMV_COLS sets the buffer columns */
static int run_bench_gemv3x2(CUmodule mod)
{
	static const struct {
		const char *name, *one, *two;
		int n[3], k, blk;
	} specs[] = {
		{ "g3_q4k_qkv", "q4k_gemv3", "q4k_gemv3x2", { 2048, 512, 512 }, 2048, 144 },
		{ "g3_q4k_qk", "q4k_gemv3", "q4k_gemv3x2", { 2048, 512, 0 }, 2048, 144 },
		{ "g3_q4k_gateup", "q4k_gemv3", "q4k_gemv3x2", { 8192, 8192, 0 }, 2048, 144 },
		{ "g3_q4k_gateup4b", "q4k_gemv3", "q4k_gemv3x2", { 9728, 9728, 0 }, 2560, 144 },
		{ "g3_q6k_qkv", "q6k_gemv3", "q6k_gemv3x2", { 2048, 512, 512 }, 2048, 210 }
	};
	const char *filter = getenv("KUDA_BENCH_FILTER");
	const char *cs = getenv("KUDA_GEMV_COLS");
	int cols = cs ? atoi(cs) : 2;
	if (cols < 2 || cols > 8)
		return 0;
	const int iters = 16;
	for (unsigned s = 0; s < sizeof(specs) / sizeof(specs[0]); s++) {
		CUfunction f[2], fc;
		if (filter && *filter && !strstr(specs[s].name, filter))
			continue;
		if (kuModuleGetFunction(&f[0], mod, specs[s].one) != KUDA_SUCCESS ||
		    kuModuleGetFunction(&f[1], mod, specs[s].two) != KUDA_SUCCESS)
			continue;
		int have_c3 = cols == 3 && !strncmp(specs[s].one, "q4k", 3) &&
		              kuModuleGetFunction(&fc, mod, "q4k_gemvc3") == KUDA_SUCCESS;
		int k = specs[s].k, n[3], warps = 0;
		CUdeviceptr dw[3] = { 0, 0, 0 }, dy[3] = { 0, 0, 0 }, dx;
		CHECK(kuMemAlloc(&dx, (size_t)cols * k * sizeof(float)));
		CHECK(kuMemsetD32(dx, 0x3f000000u, cols * k));
		for (int m = 0; m < 3; m++) {
			n[m] = specs[s].n[m];
			warps += (n[m] + 15) / 16;
			if (!n[m])
				continue;
			size_t wn = ((size_t)n[m] * (k / 256) * specs[s].blk + 3) & ~(size_t)3;
			CHECK(kuMemAlloc(&dw[m], wn));
			CHECK(kuMemsetD32(dw[m], 0x3c003c00u, wn / 4));
			CHECK(kuMemAlloc(&dy[m], (size_t)cols * n[m] * sizeof(float)));
		}
		void *args[] = { &dw[0], &dy[0], &n[0], &dw[1], &dy[1], &n[1],
		                 &dw[2], &dy[2], &n[2], &dx, &k };
		unsigned grid = (warps * 32 + 255) / 256;
		double ms[2];
		for (int which = 0; which < 2; which++) {
			for (int i = 0; i < 2; i++)
				CHECK(kuLaunchKernel(f[which], grid, 1, 1, 256, 1, 1, 0, NULL,
				                     args, NULL));
			CHECK(kuCtxSynchronize());
			double t0 = bench_now_ms();
			for (int i = 0; i < iters; i++)
				CHECK(kuLaunchKernel(f[which], grid, 1, 1, 256, 1, 1, 0, NULL,
				                     args, NULL));
			CHECK(kuCtxSynchronize());
			ms[which] = (bench_now_ms() - t0) / iters;
		}
		double independent = 0;
		if (have_c3) {
			for (int m = 0; m < 3; m++) {
				if (!n[m])
					continue;
				int mw = (n[m] + 15) / 16;
				unsigned mg = (mw * 32 + 255) / 256;
				void *ma[] = { &dw[m], &dx, &dy[m], &n[m], &k };
				CHECK(kuLaunchKernel(fc, mg, 1, 1, 256, 1, 1, 0, NULL, ma, NULL));
			}
			CHECK(kuCtxSynchronize());
			double t0 = bench_now_ms();
			for (int i = 0; i < iters; i++) {
				for (int m = 0; m < 3; m++) {
					if (!n[m])
						continue;
					int mw = (n[m] + 15) / 16;
					unsigned mg = (mw * 32 + 255) / 256;
					void *ma[] = { &dw[m], &dx, &dy[m], &n[m], &k };
					CHECK(kuLaunchKernel(fc, mg, 1, 1, 256, 1, 1, 0, NULL, ma, NULL));
				}
			}
			CHECK(kuCtxSynchronize());
			independent = (bench_now_ms() - t0) / iters;
		}
		slog("bench %s n=%d k=%d 1col %.4f ms %dcol %.4f ms ratio %.3f",
		     specs[s].name, n[0] + n[1] + n[2], k, ms[0], cols, ms[1], ms[1] / ms[0]);
		if (have_c3)
			slog(" independent %.4f ms fused/indep %.3f", independent, ms[1] / independent);
		slog("\n");
		for (int m = 0; m < 3; m++) {
			if (!n[m])
				continue;
			kuMemFree(dw[m]);
			kuMemFree(dy[m]);
		}
		kuMemFree(dx);
	}
	return 0;
}

/* one column against N: the multi-column kernel is whatever q4k_gemv2 is in
 * the image; KUDA_GEMV_COLS sets how many x/y columns to allocate (default 2) */
static int run_bench_gemvnc(CUmodule mod)
{
	static const struct { const char *name, *one, *two; int n, k, blk; } specs[] = {
		{ "gnc_o", "q4k_gemv", "q4k_gemv2", 2048, 2048, 144 },
		{ "gnc_gate", "q4k_gemv", "q4k_gemv2", 8192, 2048, 144 },
		{ "gnc_down", "q4k_gemv", "q4k_gemv2", 2048, 8192, 144 },
		{ "gnc_big", "q4k_gemv", "q4k_gemv2", 32768, 2048, 144 },
		{ "gncq_o", "q4k_gemv", "q4k_gemv2", 2560, 2560, 144 },
		{ "gncq_gate", "q4k_gemv", "q4k_gemv2", 9728, 2560, 144 },
		{ "gncq_down", "q4k_gemv", "q4k_gemv2", 2560, 9728, 144 },
		{ "gnc_q6o", "q6k_gemv", "q6k_gemv2", 2048, 2048, 210 },
		{ "gnc_q6down", "q6k_gemv", "q6k_gemv2", 2048, 8192, 210 }
	};
	const char *filter = getenv("KUDA_BENCH_FILTER");
	const char *cs = getenv("KUDA_GEMV_COLS");
	int cols = cs ? atoi(cs) : 2;
	if (cols < 2 || cols > 8)
		return 0;
	const int iters = 16;
	for (unsigned s = 0; s < sizeof(specs) / sizeof(specs[0]); s++) {
		CUfunction f1, f2;
		if (filter && *filter && !strstr(specs[s].name, filter))
			continue;
		if (kuModuleGetFunction(&f1, mod, specs[s].one) != KUDA_SUCCESS ||
		    kuModuleGetFunction(&f2, mod, specs[s].two) != KUDA_SUCCESS)
			continue;
		int n = specs[s].n, k = specs[s].k;
		size_t wn = ((size_t)n * (k / 256) * specs[s].blk + 3) & ~(size_t)3;
		CUdeviceptr dw, dx, dy;
		CHECK(kuMemAlloc(&dw, wn));
		CHECK(kuMemsetD32(dw, 0x3c003c00u, wn / 4));
		CHECK(kuMemAlloc(&dx, (size_t)cols * k * sizeof(float)));
		CHECK(kuMemsetD32(dx, 0x3f000000u, cols * k));
		CHECK(kuMemAlloc(&dy, (size_t)cols * n * sizeof(float)));
		int warps = (n + 15) / 16;
		if (warps > 128)
			warps = 128;
		unsigned grid = (warps * 32 + 255) / 256;
		void *args[] = { &dw, &dx, &dy, &n, &k };
		double ms[2];
		for (int which = 0; which < 2; which++) {
			CUfunction f = which ? f2 : f1;
			for (int i = 0; i < 2; i++)
				CHECK(kuLaunchKernel(f, grid, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
			CHECK(kuCtxSynchronize());
			double t0 = bench_now_ms();
			for (int i = 0; i < iters; i++)
				CHECK(kuLaunchKernel(f, grid, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
			CHECK(kuCtxSynchronize());
			ms[which] = (bench_now_ms() - t0) / iters;
		}
		slog("bench %s n=%d k=%d cols=%d 1col %.4f ms %dcol %.4f ms ratio %.3f percol %.3f\n",
		     specs[s].name, n, k, cols, ms[0], cols, ms[1], ms[1] / ms[0],
		     ms[1] / ms[0] / cols);
		kuMemFree(dw); kuMemFree(dx); kuMemFree(dy);
	}
	return 0;
}

int main(int argc, char **argv)
{
	const char *image = argc > 1 ? argv[1] : "/lib/kuda/ops.q8b";
	CHECK(kuInit(0));
	int count = 0;
	CHECK(kuDeviceGetCount(&count));
	if (count != 1)
		return 1;
	CUdevice dev;
	CUcontext ctx;
	char name[128];
	CHECK(kuDeviceGet(&dev, 0));
	CHECK(kuDeviceGetName(name, sizeof(name), dev));
	CHECK(kuCtxCreate(&ctx, 0, dev));
	slog("device: %s\n", name);
	CUmodule mod;
	CHECK(kuModuleLoad(&mod, image));
	if (argc > 2 && strcmp(argv[2], "--bench") == 0) {
		const char *filter = getenv("KUDA_BENCH_FILTER");
		int small = !filter || !*filter || !strcmp(filter, "op_");
		int rc = (filter && !strcmp(filter, "attention") ? run_bench_attention(mod) : 0) ||
		         (small ? run_bench_small(mod) : 0) || run_bench(mod) ||
		         run_bench_gemv3(mod) || run_bench_gemv2(mod) ||
		         run_bench_gemv3x2(mod) || run_bench_gemvnc(mod) ||
		         (getenv("KUDA_BENCH_ALLOC") ? run_bench_alloc(mod) : 0);
		CHECK(kuModuleUnload(mod));
		CHECK(kuCtxDestroy(ctx));
		return rc;
	}
	if (run_gemv_rms(mod) || run_vec_add(mod, 0) || run_vec_add(mod, 4) ||
	    run_rmsnorm(mod, 4, 64, 0) || run_rmsnorm(mod, 4, 64, 1) ||
	    run_rmsnorm(mod, 8, 256, 0) || run_rope(mod) ||
	    run_gemv_offset(mod) || run_rms_gemv(mod) || run_q4k_gemv(mod) || run_gemv2(mod) ||
	    run_q6k_gemv(mod) ||
	    run_attention(mod, 0) || run_attention(mod, 1) ||
	    run_attention_offsets(mod) || run_attention_long(mod, 2, 1, 64) ||
	    run_attention_long(mod, 32, 8, 64) || run_attention_long(mod, 4, 2, 128) ||
	    run_attention_long(mod, 2, 2, 63) || run_eltwise_chain(mod) ||
	    run_qk_incremental(mod) ||
	    run_add_rmsnorm(mod, 2048) || run_add_rmsnorm(mod, 4100) ||
	    run_add_rmsnorm(mod, 203) || run_silu_mul(mod) ||
	    run_rope_qk(mod, 0, 1) || run_rope_qk(mod, 0, 0) ||
	    run_rope_qk(mod, 1, 1) || run_rope_qk(mod, 1, 0) || run_argmax(mod) ||
	    run_gemv3(mod, 0) || run_gemv3(mod, 1) || run_q5k_row(mod) || run_q5k_high(mod) ||
	    run_gelu(mod) || run_q6k_row(mod))
		return 1;
	CHECK(kuModuleUnload(mod));
	CHECK(kuCtxDestroy(ctx));
	slog("Q8B KUDA vec_add PASS\n");
	return 0;
}
