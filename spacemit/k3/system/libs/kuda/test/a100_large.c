/* a100_large.c - A100 非量化核真实大形状对拍:rmsnorm/silu/vec_add/gemv-f32。 */
#include <kuda.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK_CALL(call) do { \
    CUresult rc_ = (call); \
    if (rc_ != KUDA_SUCCESS) { \
        printf("a100_large: %s rc=%d\n", #call, (int)rc_); \
        return 1; \
    } \
} while (0)

static uint32_t rnd(uint32_t *s) { *s = *s * 1664525u + 1013904223u; return *s >> 24; }
static float frand(uint32_t *s) { return ((int)rnd(s) - 128) / 129.0f; }

static int check_rms(CUmodule mod, int rows, int cols) {
    size_t n = (size_t)rows * cols;
    float *x = malloc(n*4), *g = malloc(cols*4), *out = malloc(n*4), *ref = malloc(n*4);
    uint32_t st = 11;
    for (size_t i = 0; i < n; i++) x[i] = frand(&st);
    for (int i = 0; i < cols; i++) g[i] = 0.5f + frand(&st);
    float eps = 1e-5f;
    for (int r = 0; r < rows; r++) {
        double ss = 0;
        for (int c = 0; c < cols; c++) ss += (double)x[r*cols+c]*x[r*cols+c];
        double inv = 1.0/sqrt(ss/cols + eps);
        for (int c = 0; c < cols; c++) ref[r*cols+c] = (float)(g[c]*x[r*cols+c]*inv);
    }
    CUdeviceptr dx, dg, dy;
    CHECK_CALL(kuMemAlloc(&dx, n*4)); CHECK_CALL(kuMemAlloc(&dg, cols*4)); CHECK_CALL(kuMemAlloc(&dy, n*4));
    CHECK_CALL(kuMemcpyHtoD(dx, x, n*4)); CHECK_CALL(kuMemcpyHtoD(dg, g, cols*4));
    CUfunction fn; CHECK_CALL(kuModuleGetFunction(&fn, mod, "rmsnorm"));
    void *args[] = {&dx, &dg, &dy, &rows, &cols, &eps};
    CHECK_CALL(kuLaunchKernel(fn, rows, 1, 1, 64, 1, 1, 0, NULL, args, NULL));
    CHECK_CALL(kuCtxSynchronize()); CHECK_CALL(kuMemcpyDtoH(out, dy, n*4));
    double md = 0; for (size_t i = 0; i < n; i++) { double d = fabs(out[i]-ref[i]); if (d>md) md=d; }
    printf("a100_large rmsnorm rows=%d cols=%d maxdiff=%.6g %s\n", rows, cols, md, md<2e-4?"OK":"MISMATCH");
    free(x);free(g);free(out);free(ref); kuMemFree(dx);kuMemFree(dg);kuMemFree(dy);
    return md<2e-4?0:1;
}

static int check_silu(CUmodule mod, int n) {
    float *x = malloc(n*4), *out = malloc(n*4), *ref = malloc(n*4);
    uint32_t st = 22;
    for (int i = 0; i < n; i++) { x[i] = frand(&st)*8.0f; ref[i] = x[i]/(1.0f+expf(-x[i])); }
    CUdeviceptr dx; CHECK_CALL(kuMemAlloc(&dx, n*4)); CHECK_CALL(kuMemcpyHtoD(dx, x, n*4));
    CUfunction fn; CHECK_CALL(kuModuleGetFunction(&fn, mod, "silu"));
    void *args[] = {&dx, &n};
    CHECK_CALL(kuLaunchKernel(fn, (n+255)/256, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
    CHECK_CALL(kuCtxSynchronize()); CHECK_CALL(kuMemcpyDtoH(out, dx, n*4));
    double md = 0; for (int i = 0; i < n; i++) { double d = fabs(out[i]-ref[i]); if (d>md) md=d; }
    printf("a100_large silu n=%d maxdiff=%.6g %s\n", n, md, md<2e-4?"OK":"MISMATCH");
    free(x);free(out);free(ref); kuMemFree(dx);
    return md<2e-4?0:1;
}

static int check_gemv_f32(CUmodule mod, int rows, int cols) {
    size_t wn = (size_t)rows*cols;
    float *w = malloc(wn*4), *x = malloc(cols*4), *out = malloc(rows*4), *ref = malloc(rows*4);
    uint32_t st = 33;
    for (size_t i = 0; i < wn; i++) w[i] = frand(&st)*0.1f;
    for (int i = 0; i < cols; i++) x[i] = frand(&st);
    for (int r = 0; r < rows; r++) { double s=0; for (int c=0;c<cols;c++) s+=(double)w[r*cols+c]*x[c]; ref[r]=(float)s; }
    CUdeviceptr dw, dx, dy, db=0;
    CHECK_CALL(kuMemAlloc(&dw, wn*4)); CHECK_CALL(kuMemAlloc(&dx, cols*4)); CHECK_CALL(kuMemAlloc(&dy, rows*4));
    CHECK_CALL(kuMemcpyHtoD(dw, w, wn*4)); CHECK_CALL(kuMemcpyHtoD(dx, x, cols*4));
    CUfunction fn; CHECK_CALL(kuModuleGetFunction(&fn, mod, "gemv"));
    void *args[] = {&dw, &dx, &db, &dy, &rows, &cols};
    CHECK_CALL(kuLaunchKernel(fn, (rows+255)/256, 1, 1, 256, 1, 1, 0, NULL, args, NULL));
    CHECK_CALL(kuCtxSynchronize()); CHECK_CALL(kuMemcpyDtoH(out, dy, rows*4));
    double md = 0; for (int r = 0; r < rows; r++) { double d = fabs(out[r]-ref[r]); if (d>md) md=d; }
    printf("a100_large gemv_f32 rows=%d cols=%d maxdiff=%.6g %s\n", rows, cols, md, md<2e-3?"OK":"MISMATCH");
    free(w);free(x);free(out);free(ref); kuMemFree(dw);kuMemFree(dx);kuMemFree(dy);
    return md<2e-3?0:1;
}

int main(void) {
    CUdevice dev; CUcontext ctx; CUmodule mod;
    CHECK_CALL(kuInit(0)); CHECK_CALL(kuDeviceGet(&dev, 0)); CHECK_CALL(kuCtxCreate(&ctx, 0, dev));
    CHECK_CALL(kuModuleLoad(&mod, "/lib/kuda/ops.a100"));
    int rc = 0;
    rc |= check_rms(mod, 1, 2048);
    rc |= check_rms(mod, 6, 2048);
    rc |= check_silu(mod, 8192);
    rc |= check_gemv_f32(mod, 2048, 2048);
    if (!rc) printf("A100_LARGE_OK\n");
    kuCtxDestroy(ctx);
    return rc;
}