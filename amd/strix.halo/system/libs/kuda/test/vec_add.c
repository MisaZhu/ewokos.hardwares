#include <kuda.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define N 4096
#define CHECK(x) do { CUresult _r = (x); if (_r != KUDA_SUCCESS) { \
    printf("kudatest: FAIL %s rc=%d\n", #x, (int)_r); return 1; } } while (0)

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    const char *image = argc > 1 ? argv[1] : "/lib/kuda/ops.gfx1151";
    printf("kudatest: start image=%s\n", image);
    unsigned flags = 0;
    CHECK(kuInit(0));
    printf("kudatest: kuInit ok\n");
    CHECK(kuDriverGetVersion((int *)&flags));
    int n = 0;
    CHECK(kuDeviceGetCount(&n));
    CUdevice dev = 0;
    CHECK(kuDeviceGet(&dev, 0));
    char name[128] = {0};
    CHECK(kuDeviceGetName(name, sizeof(name), dev));
    printf("kudatest: device 0: %s count=%d\n", name, n);
    CUcontext ctx;
    CHECK(kuCtxCreate(&ctx, 0, dev));
    CUmodule mod;
    CHECK(kuModuleLoad(&mod, image));
    printf("kudatest: module loaded\n");
    CUfunction f;
    CHECK(kuModuleGetFunction(&f, mod, "vec_add"));
    CUdeviceptr a, b, c;
    CHECK(kuMemAlloc(&a, N * sizeof(float)));
    CHECK(kuMemAlloc(&b, N * sizeof(float)));
    CHECK(kuMemAlloc(&c, N * sizeof(float)));
    float *ha = malloc(N * sizeof(float));
    float *hb = malloc(N * sizeof(float));
    float *hc = malloc(N * sizeof(float));
    for (int i = 0; i < N; i++) { ha[i] = (float)(i + 1); hb[i] = (float)(i * 3 + 2); hc[i] = -1.0f; }
    CHECK(kuMemcpyHtoD(a, ha, N * sizeof(float)));
    CHECK(kuMemcpyHtoD(b, hb, N * sizeof(float)));
    CHECK(kuMemcpyHtoD(c, hc, N * sizeof(float)));
    int nn = N;
    void *params[4] = { &a, &b, &c, &nn };
    int grid = (N + 127) / 128;
    printf("kudatest: launching grid=%d\n", grid); fflush(stdout);
    CHECK(kuLaunchKernel(f, grid, 1, 1, 128, 1, 1, 0, 0, params, 0));
    printf("kudatest: launch returned\n");
    CHECK(kuMemcpyDtoH(hc, c, N * sizeof(float)));
    int bad = 0;
    for (int i = 0; i < N; i++) {
        if (hc[i] != ha[i] + hb[i]) {
            if (bad < 4)
                printf("kudatest: mismatch i=%d got=%f want=%f\n", i, hc[i], ha[i] + hb[i]);
            bad++;
        }
    }
    printf("kudatest: %s bad=%d/%d\n", bad == 0 ? "PASS" : "FAIL", bad, N);
    kuMemFree(a); kuMemFree(b); kuMemFree(c);
    kuModuleUnload(mod);
    kuCtxDestroy(ctx);
    return bad == 0 ? 0 : 1;
}
