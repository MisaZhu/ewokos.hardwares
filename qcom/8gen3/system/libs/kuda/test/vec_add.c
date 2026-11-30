#include <kuda.h>
#include <ewoksys/klog.h>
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
				klog("rmsnorm rows=%d cols=%d inplace=%d mismatch[%d,%d]: got=%f expected=%f\n",
				     rows, cols, inplace, r, c, out[r * cols + c], expected);
				return 1;
			}
		}
	}
	klog("rmsnorm rows=%d cols=%d inplace=%d: OK\n", rows, cols, inplace);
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
			klog("gemv offset mismatch row=%d: got=%f expected=%f\n",
			     r, out[r], expected);
			return 1;
		}
	}
	klog("gemv input/output offset: OK\n");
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
				klog("rms+gemv mismatch token=%d row=%d: got=%f expected=%f\n",
				     t, r, out[t * n + r], expected);
				return 1;
			}
		}
	}
	klog("rms+gemv rows=%d: OK\n", rows);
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
					klog("chain rms mismatch head=%d dim=%d: got=%f expected=%f\n",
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
					klog("chain rope mismatch head=%d pair=%d: got=%f,%f expected=%f,%f\n",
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
				klog("attention chained=%d mismatch head=%d dim=%d: got=%f expected=%f\n",
				     chained, h, d, out[h * dim + d], expected);
				return 1;
			}
		}
	}
	klog("attention chained=%d heads=%d len=%d: OK\n", chained, heads, plen);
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
					klog("attention offset mismatch token=%d head=%d dim=%d: got=%f expected=%f\n",
					     t, h, d, out[oi], expected);
					return 1;
				}
			}
		}
	}
	klog("attention input/output offsets: OK\n");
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
				klog("qk incremental mismatch head=%d dim=%d: got=%f expected=%f\n",
				     h, d, out[h * dim + d], expected);
				return 1;
			}
		}
	}
	klog("qk incremental norm/rope/attention: OK\n");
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
				klog("gemv+rms mismatch row=%d col=%d: got=%f expected=%f\n",
				     r, c, out[r * k + c], expected);
				return 1;
			}
		}
	}
	klog("gemv+rms rows=%d: OK\n", rows);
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
	klog("device: %s\n", name);
	CUmodule mod;
	CHECK(kuModuleLoad(&mod, image));
	if (run_gemv_rms(mod) || run_vec_add(mod, 0) || run_vec_add(mod, 4) ||
	    run_rmsnorm(mod, 4, 64, 0) || run_rmsnorm(mod, 4, 64, 1) ||
	    run_rmsnorm(mod, 8, 256, 0) || run_rope(mod) ||
	    run_gemv_offset(mod) || run_rms_gemv(mod) ||
	    run_attention(mod, 0) || run_attention(mod, 1) ||
	    run_attention_offsets(mod) || run_eltwise_chain(mod) ||
	    run_qk_incremental(mod))
		return 1;
	CHECK(kuModuleUnload(mod));
	CHECK(kuCtxDestroy(ctx));
	klog("Q8B KUDA vec_add PASS\n");
	return 0;
}
