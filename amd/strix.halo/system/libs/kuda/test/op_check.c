#include <kuda.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>

#define CHECK(x) do { CUresult _r = (x); if (_r != KUDA_SUCCESS) { \
    printf("opcheck: FAIL %s rc=%d\n", #x, (int)_r); return 1; } } while (0)

static CUcontext ctx;
static CUmodule mod;

static int alloc_copy(CUdeviceptr *d, const void *h, size_t n)
{
    CUresult r = kuMemAlloc(d, n);
    if (r) { printf("opcheck: alloc %zu rc=%d\n", n, (int)r); return -1; }
    if (h) { r = kuMemcpyHtoD(*d, h, n); if (r) { printf("opcheck: h2d rc=%d\n", (int)r); return -1; } }
    return 0;
}

static int cmp_f32(const char *tag, const float *got, const float *want, int n,
                   float tol)
{
    int bad = 0;
    for (int i = 0; i < n; i++) {
        float d = fabsf(got[i] - want[i]);
        float sc = fabsf(want[i]);
        if (sc < 1.0f) sc = 1.0f;
        if (!(d <= tol * sc)) {
            if (bad < 5)
                printf("opcheck: %s mismatch[%d] got=%.7g want=%.7g\n",
                       tag, i, got[i], want[i]);
            bad++;
        }
    }
    printf("opcheck: %-20s %s bad=%d/%d\n", tag, bad ? "FAIL" : "PASS", bad, n);
    return bad;
}

static int test_silu(void)
{
    const int n = 256;
    float *g = malloc(n * sizeof(float)), *u = malloc(n * sizeof(float));
    float *h = malloc(n * sizeof(float)), *ref = malloc(n * sizeof(float));
    for (int i = 0; i < n; i++) {
        g[i] = (float)(i - 128) * 0.05f;
        u[i] = (float)((i * 7) % 31 - 15) * 0.1f;
        float v = g[i];
        ref[i] = (v / (1.0f + expf(-v))) * u[i];
    }
    CUdeviceptr dg, du, dh;
    if (alloc_copy(&dg, g, n * 4) || alloc_copy(&du, u, n * 4) ||
        alloc_copy(&dh, NULL, n * 4)) return 1;
    CUfunction f; CHECK(kuModuleGetFunction(&f, mod, "silu_mul"));
    int nn = n;
    void *p[4] = { &dg, &du, &dh, &nn };
    CHECK(kuLaunchKernel(f, (n + 127) / 128, 1, 1, 128, 1, 1, 0, 0, p, 0));
    CHECK(kuMemcpyDtoH(h, dh, n * 4));
    int bad = cmp_f32("silu_mul", h, ref, n, 1e-4f);
    kuMemFree(dg); kuMemFree(du); kuMemFree(dh);
    free(g); free(u); free(h); free(ref);
    return bad != 0;
}

static int test_rmsnorm(void)
{
    const int rows = 100, cols = 64;
    const float eps = 1e-5f;
    int n = rows * cols;
    float *x = malloc(n * 4), *g = malloc(cols * 4);
    float *y = malloc(n * 4), *ref = malloc(n * 4);
    for (int i = 0; i < cols; i++) g[i] = 0.5f + (float)(i % 7) * 0.1f;
    for (int i = 0; i < n; i++) x[i] = (float)((i * 13) % 29 - 14) * 0.1f;
    for (int r = 0; r < rows; r++) {
        float ss = 0.0f;
        for (int j = 0; j < cols; j++) ss += x[r*cols+j] * x[r*cols+j];
        float inv = 1.0f / sqrtf(ss / (float)cols + eps);
        for (int j = 0; j < cols; j++)
            ref[r*cols+j] = g[j] * x[r*cols+j] * inv;
    }
    CUdeviceptr dx, dg, dy;
    if (alloc_copy(&dx, x, n * 4) || alloc_copy(&dg, g, cols * 4) ||
        alloc_copy(&dy, NULL, n * 4)) return 1;
    CUfunction f; CHECK(kuModuleGetFunction(&f, mod, "rmsnorm"));
    int rr = rows, cc = cols; float ee = eps;
    void *p[6] = { &dx, &dg, &dy, &rr, &cc, &ee };
    CHECK(kuLaunchKernel(f, 2, 1, 1, 32, 1, 1, 0, 0, p, 0));
    CHECK(kuMemcpyDtoH(y, dy, n * 4));
    int bad = cmp_f32("rmsnorm", y, ref, n, 1e-4f);
    kuMemFree(dx); kuMemFree(dg); kuMemFree(dy);
    free(x); free(g); free(y); free(ref);
    return bad != 0;
}

static int test_add_rmsnorm_rows(void)
{
    const int rows = 2, cols = 64;
    const float eps = 1e-5f;
    int n = rows * cols;
    float *a = malloc(n * 4), *b = malloc(n * 4), *g = malloc(cols * 4);
    float *s = malloc(n * 4), *y = malloc(n * 4), *ref = malloc(n * 4);
    for (int i = 0; i < cols; i++) g[i] = 0.25f + (float)(i % 5) * 0.2f;
    for (int i = 0; i < n; i++) {
        a[i] = (float)((i * 5) % 17 - 8) * 0.1f;
        b[i] = (float)((i * 11) % 19 - 9) * 0.1f;
    }
    for (int r = 0; r < rows; r++) {
        float ss = 0.0f;
        for (int j = 0; j < cols; j++) {
            float v = a[r*cols+j] + b[r*cols+j];
            s[r*cols+j] = v;
            ss += v * v;
        }
        float inv = 1.0f / sqrtf(ss / (float)cols + eps);
        for (int j = 0; j < cols; j++)
            ref[r*cols+j] = g[j] * s[r*cols+j] * inv;
    }
    CUdeviceptr da, db, ds, dg, dy;
    if (alloc_copy(&da, a, n * 4) || alloc_copy(&db, b, n * 4) ||
        alloc_copy(&dg, g, cols * 4) || alloc_copy(&ds, NULL, n * 4) ||
        alloc_copy(&dy, NULL, n * 4)) return 1;
    CUfunction f; CHECK(kuModuleGetFunction(&f, mod, "add_rmsnorm_rows"));
    int cc = cols; float ee = eps;
    void *p[7] = { &da, &db, &ds, &dg, &dy, &cc, &ee };
    CHECK(kuLaunchKernel(f, rows, 1, 1, 256, 1, 1, 0, 0, p, 0));
    CHECK(kuMemcpyDtoH(y, dy, n * 4));
    int bad = cmp_f32("add_rmsnorm_rows", y, ref, n, 1e-4f);
    kuMemFree(da); kuMemFree(db); kuMemFree(ds); kuMemFree(dg); kuMemFree(dy);
    free(a); free(b); free(g); free(s); free(y); free(ref);
    return bad != 0;
}

static int test_gqa2(void)
{
    const int heads = 4, kv = 1, hd = 64, plen = 5;
    const float scale = 0.125f;
    float *q = malloc(heads * hd * 4), *K = malloc(plen * kv * hd * 4);
    float *V = malloc(plen * kv * hd * 4), *out = malloc(heads * hd * 4);
    float *ref = malloc(heads * hd * 4);
    for (int i = 0; i < heads * hd; i++) q[i] = (float)((i * 3) % 17 - 8) * 0.1f;
    for (int i = 0; i < plen * kv * hd; i++) {
        K[i] = (float)((i * 7) % 23 - 11) * 0.05f;
        V[i] = (float)((i * 5) % 19 - 9) * 0.1f;
    }
    for (int h = 0; h < heads; h++) {
        int kvh = h * kv / heads;
        float sc[plen], mx = -INFINITY;
        for (int p = 0; p < plen; p++) {
            float dot = 0.0f;
            for (int d = 0; d < hd; d++)
                dot += K[(p * kv + kvh) * hd + d] * q[h * hd + d];
            sc[p] = dot * scale;
            if (sc[p] > mx) mx = sc[p];
        }
        float sum = 0.0f;
        for (int p = 0; p < plen; p++) { sc[p] = expf(sc[p] - mx); sum += sc[p]; }
        for (int d = 0; d < hd; d++) {
            float acc = 0.0f;
            for (int p = 0; p < plen; p++)
                acc += sc[p] * V[(p * kv + kvh) * hd + d];
            ref[h * hd + d] = acc / sum;
        }
    }
    CUdeviceptr dq, dK, dV, dout;
    if (alloc_copy(&dq, q, heads * hd * 4) ||
        alloc_copy(&dK, K, plen * kv * hd * 4) ||
        alloc_copy(&dV, V, plen * kv * hd * 4) ||
        alloc_copy(&dout, NULL, heads * hd * 4)) return 1;
    CUfunction f; CHECK(kuModuleGetFunction(&f, mod, "attention_decode_gqa2"));
    int hh = heads, kk = kv, dd = hd, ll = plen, mp = 128; float ss = scale;
    void *p[10] = { &dq, &dK, &dV, &dout, &hh, &kk, &dd, &ll, &mp, &ss };
    CHECK(kuLaunchKernel(f, heads, 1, 1, 256, 1, 1, 0, 0, p, 0));
    CHECK(kuMemcpyDtoH(out, dout, heads * hd * 4));
    int bad = cmp_f32("attention_gqa2", out, ref, heads * hd, 1e-3f);
    kuMemFree(dq); kuMemFree(dK); kuMemFree(dV); kuMemFree(dout);
    free(q); free(K); free(V); free(out); free(ref);
    return bad != 0;
}

static int test_q4k(const char *kname)
{
    const int N = 2, K = 256, nb = K / 256;
    uint8_t *W = calloc((size_t)N * nb * 144, 1);
    float *x = malloc(K * 4), *y = malloc(N * 4), *ref = malloc(N * 4);
    for (int i = 0; i < K; i++) x[i] = 1.0f;
    for (int r = 0; r < N; r++) {
        for (int b = 0; b < nb; b++) {
            uint8_t *blk = W + ((size_t)r * nb + b) * 144;
            blk[0] = 0x00; blk[1] = 0x3c; /* d = 1.0 half */
            blk[2] = 0x00; blk[3] = 0x00; /* dmin = 0 */
            for (int j = 0; j < 4; j++) blk[4 + j] = 1;
            for (int j = 0; j < 4; j++) blk[8 + j] = 0;
            for (int j = 0; j < 4; j++) blk[12 + j] = 1;
            for (int j = 0; j < 128; j++) blk[16 + j] = 0x21;
        }
        ref[r] = 384.0f * (float)nb;
    }
    CUdeviceptr dW, dx, dy;
    if (alloc_copy(&dW, W, (size_t)N * nb * 144) ||
        alloc_copy(&dx, x, K * 4) || alloc_copy(&dy, NULL, N * 4)) return 1;
    CUfunction f;
    if (kuModuleGetFunction(&f, mod, kname) != KUDA_SUCCESS) {
        printf("opcheck: %-20s SKIP (absent)\n", kname);
        kuMemFree(dW); kuMemFree(dx); kuMemFree(dy);
        free(W); free(x); free(y); free(ref);
        return 0;
    }
    int nn = N, kk = K;
    void *p[5] = { &dW, &dx, &dy, &nn, &kk };
    if (!strcmp(kname, "q4k_gemv"))
        CHECK(kuLaunchKernel(f, 1, 1, 1, 32, 1, 1, 0, 0, p, 0));
    else
        CHECK(kuLaunchKernel(f, 1, 1, 1, 32, 1, 1, 0, 0, p, 0));
    CHECK(kuMemcpyDtoH(y, dy, N * 4));
    int bad = cmp_f32(kname, y, ref, N, 1e-4f);
    kuMemFree(dW); kuMemFree(dx); kuMemFree(dy);
    free(W); free(x); free(y); free(ref);
    return bad != 0;
}


/* Q6_K gemv against the ggml reference decode.  The kernel takes 16 weights
 * per lane out of 64-bit ql/qh loads, so this pins the lane mapping and the
 * odd-block-count guard; K=768 gives nb=3, which exercises both. */
static float half_to_float_test(uint16_t h)
{
    uint32_t sign = (uint32_t)(h >> 15) << 31;
    uint32_t exp = (h >> 10) & 0x1f;
    uint32_t man = h & 0x3ff;
    uint32_t bits;
    if (exp == 0) {
        if (man == 0) bits = sign;
        else {
            int e = -1;
            do { e++; man <<= 1; } while (!(man & 0x400));
            bits = sign | ((uint32_t)(127 - 15 - e) << 23) | ((man & 0x3ff) << 13);
        }
    } else if (exp == 31) {
        bits = sign | 0x7f800000u | (man << 13);
    } else {
        bits = sign | ((exp + 127 - 15) << 23) | (man << 13);
    }
    float f;
    memcpy(&f, &bits, 4);
    return f;
}

static int test_q6k(void)
{
    const int N = 3, K = 768, nb = K / 256;
    size_t wbytes = (size_t)N * nb * 210;
    uint8_t *W = malloc(wbytes);
    float *x = malloc((size_t)K * 4), *y = malloc((size_t)N * 4);
    float *ref = malloc((size_t)N * 4);
    if (!W || !x || !y || !ref) return 1;
    for (size_t i = 0; i < wbytes; i++)
        W[i] = (uint8_t)((i * 7u + 3u) & 0xFFu);
    /* a random d half can be NaN, which would hide the comparison */
    for (size_t b = 0; b < (size_t)N * nb; b++) {
        W[b * 210 + 208] = 0x00;
        W[b * 210 + 209] = 0x3c;
    }
    for (int i = 0; i < K; i++)
        x[i] = (float)((i % 11) - 5) * 0.25f;
    for (int r = 0; r < N; r++) {
        float acc = 0.0f;
        for (int b = 0; b < nb; b++) {
            const uint8_t *blk = W + ((size_t)r * nb + b) * 210;
            float d = half_to_float_test((uint16_t)(blk[208] | (blk[209] << 8)));
            for (int c = 0; c < 2; c++) {
                const uint8_t *ql = blk + c * 64;
                const uint8_t *qh = blk + 128 + c * 32;
                const int8_t *sc = (const int8_t *)(blk + 192) + c * 8;
                for (int l = 0; l < 32; l++) {
                    int is = l / 16;
                    float q1 = (float)(((ql[l] & 0xF) |
                               (((qh[l] >> 0) & 3) << 4)) - 32);
                    float q2 = (float)(((ql[l + 32] & 0xF) |
                               (((qh[l] >> 2) & 3) << 4)) - 32);
                    float q3 = (float)(((ql[l] >> 4) |
                               (((qh[l] >> 4) & 3) << 4)) - 32);
                    float q4 = (float)(((ql[l + 32] >> 4) |
                               (((qh[l] >> 6) & 3) << 4)) - 32);
                    acc += d * (float)sc[is] * q1 * x[b * 256 + c * 128 + l];
                    acc += d * (float)sc[is + 2] * q2 *
                           x[b * 256 + c * 128 + l + 32];
                    acc += d * (float)sc[is + 4] * q3 *
                           x[b * 256 + c * 128 + l + 64];
                    acc += d * (float)sc[is + 6] * q4 *
                           x[b * 256 + c * 128 + l + 96];
                }
            }
        }
        ref[r] = acc;
    }
    CUdeviceptr dW, dx, dy;
    if (alloc_copy(&dW, W, wbytes) || alloc_copy(&dx, x, (size_t)K * 4) ||
        alloc_copy(&dy, NULL, (size_t)N * 4)) return 1;
    CUfunction f;
    if (kuModuleGetFunction(&f, mod, "q6k_gemv") != KUDA_SUCCESS) {
        printf("opcheck: q6k_gemv SKIP (absent)\n");
        kuMemFree(dW); kuMemFree(dx); kuMemFree(dy);
        free(W); free(x); free(y); free(ref);
        return 0;
    }
    int nn = N, kk = K;
    void *p[5] = { &dW, &dx, &dy, &nn, &kk };
    CHECK(kuLaunchKernel(f, 1, 1, 1, 32, 1, 1, 0, 0, p, 0));
    CHECK(kuMemcpyDtoH(y, dy, (size_t)N * 4));
    int bad = cmp_f32("q6k_gemv", y, ref, N, 1e-3f);
    kuMemFree(dW); kuMemFree(dx); kuMemFree(dy);
    free(W); free(x); free(y); free(ref);
    return bad != 0;
}

static int test_argmax(void)
{
    const int n = 4096;
    float *x = malloc(n * 4); int *out = malloc(4), ref = 0;
    for (int i = 0; i < n; i++) x[i] = (float)((i * 37) % 101) * 0.01f - 1.0f;
    x[777] = 5.5f;
    for (int i = 0; i < n; i++) if (x[i] > x[ref]) ref = i;
    CUdeviceptr dx, dout;
    if (alloc_copy(&dx, x, n * 4) || alloc_copy(&dout, NULL, 4)) return 1;
    CUfunction f; CHECK(kuModuleGetFunction(&f, mod, "argmax_f32"));
    int nn = n;
    void *p[3] = { &dx, &nn, &dout };
    CHECK(kuLaunchKernel(f, 1, 1, 1, 1024, 1, 1, 0, 0, p, 0));
    CHECK(kuMemcpyDtoH(out, dout, 4));
    int bad = (out[0] != ref);
    printf("opcheck: %-20s %s got=%d want=%d\n", "argmax_f32",
           bad ? "FAIL" : "PASS", out[0], ref);
    kuMemFree(dx); kuMemFree(dout); free(x); free(out);
    return bad;
}

static int test_rope_qk(void)
{
    const int rq = 2, hq = 2, rk = 1, hk = 1, cols = 64, pos0 = 3;
    const float base = 10000.0f;
    int nq = rq * cols, nk = rk * cols;
    float *xq = malloc(nq * 4), *xk = malloc(nk * 4);
    float *rq_ref = malloc(nq * 4), *rk_ref = malloc(nk * 4);
    for (int i = 0; i < nq; i++) xq[i] = (float)((i * 7) % 23 - 11) * 0.1f;
    for (int i = 0; i < nk; i++) xk[i] = (float)((i * 5) % 19 - 9) * 0.1f;
    memcpy(rq_ref, xq, nq * 4); memcpy(rk_ref, xk, nk * 4);
    for (int row = 0; row < rq; row++) {
        int pos = pos0 + row / hq;
        for (int j = 0; j < cols / 2; j++) {
            float freq = powf(base, -(float)(2 * j) / (float)cols);
            float ang = (float)pos * freq, c = cosf(ang), s = sinf(ang);
            float *p = rq_ref + row * cols;
            float x0 = p[2*j], x1 = p[2*j+1];
            p[2*j] = x0*c - x1*s; p[2*j+1] = x0*s + x1*c;
        }
    }
    for (int row = 0; row < rk; row++) {
        int pos = pos0 + row / hk;
        for (int j = 0; j < cols / 2; j++) {
            float freq = powf(base, -(float)(2 * j) / (float)cols);
            float ang = (float)pos * freq, c = cosf(ang), s = sinf(ang);
            float *p = rk_ref + row * cols;
            float x0 = p[2*j], x1 = p[2*j+1];
            p[2*j] = x0*c - x1*s; p[2*j+1] = x0*s + x1*c;
        }
    }
    CUdeviceptr dq, dk;
    if (alloc_copy(&dq, xq, nq * 4) || alloc_copy(&dk, xk, nk * 4)) return 1;
    CUfunction f; CHECK(kuModuleGetFunction(&f, mod, "rope_qk"));
    CUdeviceptr ffn = 0;
    int a=rq,b=hq,c2=rk,d=hk,e=cols,fpos=pos0,neox=0; float ffbase=base;
    void *p[11] = { &dq,&a,&b,&dk,&c2,&d,&e,&fpos,&ffbase,&ffn,&neox };
    int pairs = (rq + rk) * (cols / 2);
    CHECK(kuLaunchKernel(f, (pairs + 63) / 64, 1, 1, 64, 1, 1, 0, 0, p, 0));
    CHECK(kuMemcpyDtoH(xq, dq, nq * 4));
    CHECK(kuMemcpyDtoH(xk, dk, nk * 4));
    int bad = 0;
    bad += cmp_f32("rope_qk.q", xq, rq_ref, nq, 1e-4f) != 0;
    bad += cmp_f32("rope_qk.k", xk, rk_ref, nk, 1e-4f) != 0;
    kuMemFree(dq); kuMemFree(dk);
    free(xq); free(xk); free(rq_ref); free(rk_ref);
    return bad != 0;
}


static double now_ms_test(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e3 + (double)ts.tv_nsec * 1e-6;
}

static int test_launch_bw(void)
{
    CUfunction f; CHECK(kuModuleGetFunction(&f, mod, "vec_add"));
    CUdeviceptr a, b, c;
    if (alloc_copy(&a, NULL, 128 * 4) || alloc_copy(&b, NULL, 128 * 4) ||
        alloc_copy(&c, NULL, 128 * 4)) return 1;
    int n = 128;
    void *p[4] = { &a, &b, &c, &n };
    double t0 = now_ms_test();
    for (int i = 0; i < 1000; i++)
        CHECK(kuLaunchKernel(f, 1, 1, 1, 128, 1, 1, 0, 0, p, 0));
    double tl = now_ms_test() - t0;
    printf("opcheck: launch_overhead %.2f us/call (1000 tiny vec_add)\n",
           1000.0 * tl / 1000.0);
    kuMemFree(a); kuMemFree(b); kuMemFree(c);

    const int N = 8 * 1024 * 1024;
    CUdeviceptr ba, bb, bc;
    if (alloc_copy(&ba, NULL, (size_t)N * 4) ||
        alloc_copy(&bb, NULL, (size_t)N * 4) ||
        alloc_copy(&bc, NULL, (size_t)N * 4)) return 1;
    int nn = N;
    void *q[4] = { &ba, &bb, &bc, &nn };
    int grid = (N + 127) / 128;
    /* warm-up */
    CHECK(kuLaunchKernel(f, grid, 1, 1, 128, 1, 1, 0, 0, q, 0));
    double best = 1e9;
    for (int r = 0; r < 3; r++) {
        double t = now_ms_test();
        CHECK(kuLaunchKernel(f, grid, 1, 1, 128, 1, 1, 0, 0, q, 0));
        t = now_ms_test() - t;
        if (t < best) best = t;
    }
    double gb = (double)N * 4.0 * 3.0 * 1e-9;
    printf("opcheck: vec_add_bw N=%d %.3f ms %.2f GB/s\n", N, best,
           gb / (best * 1e-3));
    kuMemFree(ba); kuMemFree(bb); kuMemFree(bc);
    return 0;
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    const char *image = argc > 1 ? argv[1] : "/lib/kuda/ops.gfx1151";
    printf("opcheck: start image=%s\n", image);
    CHECK(kuInit(0));
    CUdevice dev = 0;
    CHECK(kuDeviceGet(&dev, 0));
    CHECK(kuCtxCreate(&ctx, 0, dev));
    CHECK(kuModuleLoad(&mod, image));
    int fails = 0;
    printf("opcheck: RUN silu_mul\n");
    fails += test_silu();
    printf("opcheck: RUN rmsnorm\n");
    fails += test_rmsnorm();
    printf("opcheck: RUN add_rmsnorm_rows\n");
    fails += test_add_rmsnorm_rows();
    printf("opcheck: RUN attention_decode_gqa2\n");
    fails += test_gqa2();
    printf("opcheck: RUN q4k_gemv\n");
    fails += test_q4k("q4k_gemv");
    printf("opcheck: RUN q4k_gemvr8s1\n");
    fails += test_q4k("q4k_gemvr8s1");
    printf("opcheck: RUN q6k_gemv\n");
    fails += test_q6k();
    printf("opcheck: RUN argmax_f32\n");
    fails += test_argmax();
    printf("opcheck: RUN rope_qk\n");
    fails += test_rope_qk();
    printf("opcheck: RUN launch/bw probe\n");
    fails += test_launch_bw();
    printf("opcheck: DONE fails=%d\n", fails);
    kuModuleUnload(mod);
    kuCtxDestroy(ctx);
    return fails != 0;
}
