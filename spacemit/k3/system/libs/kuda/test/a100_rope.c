/* a100_rope.c - A100 rope_scaled(交错+llama3缩放)对拍 double 参考。 */
#include <kuda.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK_CALL(call) do { \
    CUresult rc_ = (call); \
    if (rc_ != KUDA_SUCCESS) { \
        printf("a100_rope: %s rc=%d\n", #call, (int)rc_); \
        return 1; \
    } \
} while (0)

static uint32_t rnd(uint32_t *s) { *s = *s * 1664525u + 1013904223u; return *s >> 24; }

static int check_rope(CUmodule mod, const char *name, int rows, int cols,
                      int heads, int pos0, float base, int scaled, int neox) {
    int half = cols / 2;
    size_t n = (size_t)rows * cols;
    float *x = malloc(n * 4), *ref = malloc(n * 4), *ff = malloc(half * 4);
    uint32_t st = 7;
    for (size_t i = 0; i < n; i++) x[i] = ((int)rnd(&st) - 128) / 129.0f;
    for (int j = 0; j < half; j++)
        ff[j] = scaled ? (j < half / 2 ? 1.0f : 8.0f) : 1.0f;
    memcpy(ref, x, n * 4);

    /* double 参考 */
    for (int r = 0; r < rows; r++) {
        double pos = pos0 + r / heads;
        for (int j = 0; j < half; j++) {
            double f = pow((double)base, -(double)(2 * j) / cols) / ff[j];
            double ang = pos * f;
            double c = cos(ang), s = sin(ang);
            int i0 = neox ? j : 2 * j;
            int i1 = neox ? j + half : 2 * j + 1;
            double a = ref[r * cols + i0], b = ref[r * cols + i1];
            ref[r * cols + i0] = (float)(a * c - b * s);
            ref[r * cols + i1] = (float)(a * s + b * c);
        }
    }

    CUdeviceptr dx, dff;
    CHECK_CALL(kuMemAlloc(&dx, n * 4));
    CHECK_CALL(kuMemAlloc(&dff, half * 4));
    CHECK_CALL(kuMemcpyHtoD(dx, x, n * 4));
    CHECK_CALL(kuMemcpyHtoD(dff, ff, half * 4));
    CUfunction fn;
    CHECK_CALL(kuModuleGetFunction(&fn, mod, name));
    void *args[] = {&dx, &rows, &cols, &heads, &pos0, &base, &dff};
    int threads = rows * half;
    CHECK_CALL(kuLaunchKernel(fn, (threads + 63) / 64, 1, 1, 64, 1, 1, 0, NULL, args, NULL));
    CHECK_CALL(kuCtxSynchronize());
    float *out = malloc(n * 4);
    CHECK_CALL(kuMemcpyDtoH(out, dx, n * 4));

    double maxdiff = 0;
    int shown = 0;
    for (size_t i = 0; i < n; i++) {
        double d = fabs((double)out[i] - ref[i]);
        if (d > maxdiff) maxdiff = d;
        if (d > 2e-4 && shown < 4) {
            printf("  [%zu] out=%.6g ref=%.6g orig=%.6g\n", i, out[i], ref[i], x[i]);
            shown++;
        }
    }
    printf("a100_rope %s rows=%d cols=%d scaled=%d maxdiff=%.6g %s\n",
           name, rows, cols, scaled, maxdiff, maxdiff < 2e-4 ? "OK" : "MISMATCH");
    free(x); free(ref); free(ff); free(out);
    kuMemFree(dx); kuMemFree(dff);
    return maxdiff < 2e-4 ? 0 : 1;
}

int main(void) {
    CUdevice dev; CUcontext ctx; CUmodule mod;
    CHECK_CALL(kuInit(0));
    CHECK_CALL(kuDeviceGet(&dev, 0));
    CHECK_CALL(kuCtxCreate(&ctx, 0, dev));
    CHECK_CALL(kuModuleLoad(&mod, "/lib/kuda/ops.a100"));
    int rc = 0;
    /* plain rope_neox(无 freq),base=500000,pos>0:验证基频本身 */
    rc |= check_rope(mod, "rope_neox", 32, 64, 8, 1, 500000.0f, 0, 1);
    /* llama: 交错(ROPE_PAIR), rope_scaled, head_dim=64, 带缩放 */
    rc |= check_rope(mod, "rope_scaled", 32, 64, 8, 0, 500000.0f, 1, 0);
    rc |= check_rope(mod, "rope_scaled", 6, 64, 32, 5, 500000.0f, 1, 0);
    rc |= check_rope(mod, "rope_neox_scaled", 32, 64, 8, 0, 10000.0f, 1, 1);
    if (!rc) printf("A100_ROPE_OK\n");
    kuCtxDestroy(ctx);
    return rc;
}