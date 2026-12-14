/* a100_gqa.c - A100 GQA 注意力对拍:随机 q/k/v,A100 结果对 double 标量参考。
 * 形状覆盖真实模型 heads=32 kv_heads=8 hd=64,plen 1..64。 */
#include <kuda.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK_CALL(call) do { \
    CUresult rc_ = (call); \
    if (rc_ != KUDA_SUCCESS) { \
        printf("a100_gqa: %s rc=%d\n", #call, (int)rc_); \
        return 1; \
    } \
} while (0)

static uint32_t rnd(uint32_t *s) { *s = *s * 1664525u + 1013904223u; return *s >> 24; }

static int check_gqa(CUmodule mod, int heads, int kv_heads, int hd, int plen) {
    int hpg = heads / kv_heads;
    size_t qn = (size_t)heads * hd;
    size_t kvn = (size_t)plen * kv_heads * hd;
    float *q = malloc(qn * 4), *k = malloc(kvn * 4), *v = malloc(kvn * 4);
    float *out = malloc(qn * 4), *ref = malloc(qn * 4);
    uint32_t st = 99;
    for (size_t i = 0; i < qn; i++) q[i] = ((int)rnd(&st) - 128) / 129.0f;
    for (size_t i = 0; i < kvn; i++) { k[i] = ((int)rnd(&st) - 128) / 129.0f; v[i] = ((int)rnd(&st) - 128) / 129.0f; }
    float scale = 1.0f / sqrtf((float)hd);

    /* double 参考 */
    for (int h = 0; h < heads; h++) {
        int kvh = h / hpg;
        double scores[256];
        double mx = -1e30;
        for (int p = 0; p < plen; p++) {
            double dot = 0;
            for (int d = 0; d < hd; d++)
                dot += (double)q[h * hd + d] * k[(p * kv_heads + kvh) * hd + d];
            scores[p] = scale * dot;
            if (scores[p] > mx) mx = scores[p];
        }
        double sum = 0;
        for (int p = 0; p < plen; p++) { scores[p] = exp(scores[p] - mx); sum += scores[p]; }
        for (int d = 0; d < hd; d++) {
            double acc = 0;
            for (int p = 0; p < plen; p++)
                acc += scores[p] * v[(p * kv_heads + kvh) * hd + d];
            ref[h * hd + d] = (float)(acc / sum);
        }
    }

    CUdeviceptr dq, dk, dv, dout;
    CHECK_CALL(kuMemAlloc(&dq, qn * 4));
    CHECK_CALL(kuMemAlloc(&dk, kvn * 4));
    CHECK_CALL(kuMemAlloc(&dv, kvn * 4));
    CHECK_CALL(kuMemAlloc(&dout, qn * 4));
    CHECK_CALL(kuMemcpyHtoD(dq, q, qn * 4));
    CHECK_CALL(kuMemcpyHtoD(dk, k, kvn * 4));
    CHECK_CALL(kuMemcpyHtoD(dv, v, kvn * 4));
    CUfunction fn;
    CHECK_CALL(kuModuleGetFunction(&fn, mod, "attention_decode_gqa"));
    int maxpos = plen;
    void *args[] = {&dq, &dk, &dv, &dout, &heads, &kv_heads, &hd, &plen, &maxpos, &scale};
    CHECK_CALL(kuLaunchKernel(fn, heads, 1, 1, 32, 1, 1, 0, NULL, args, NULL));
    CHECK_CALL(kuCtxSynchronize());
    CHECK_CALL(kuMemcpyDtoH(out, dout, qn * 4));

    double maxdiff = 0;
    for (size_t i = 0; i < qn; i++) {
        double d = fabs((double)out[i] - ref[i]);
        if (d > maxdiff) maxdiff = d;
    }
    printf("a100_gqa heads=%d kv=%d hd=%d plen=%d maxdiff=%.6g %s\n",
           heads, kv_heads, hd, plen, maxdiff, maxdiff < 2e-4 ? "OK" : "MISMATCH");
    free(q); free(k); free(v); free(out); free(ref);
    kuMemFree(dq); kuMemFree(dk); kuMemFree(dv); kuMemFree(dout);
    return maxdiff < 2e-4 ? 0 : 1;
}

int main(void) {
    CUdevice dev; CUcontext ctx; CUmodule mod;
    CHECK_CALL(kuInit(0));
    CHECK_CALL(kuDeviceGet(&dev, 0));
    CHECK_CALL(kuCtxCreate(&ctx, 0, dev));
    CHECK_CALL(kuModuleLoad(&mod, "/lib/kuda/ops.a100"));
    int rc = 0;
    rc |= check_gqa(mod, 32, 8, 64, 1);
    rc |= check_gqa(mod, 32, 8, 64, 4);
    rc |= check_gqa(mod, 32, 8, 64, 16);
    rc |= check_gqa(mod, 32, 8, 64, 64);
    if (!rc) printf("A100_GQA_OK\n");
    kuCtxDestroy(ctx);
    return rc;
}