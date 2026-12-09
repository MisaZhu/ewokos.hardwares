// SPDX-License-Identifier: Apache-2.0
#include <kuda.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "toqr.h"

#define OK(call) do { \
    CUresult rc_ = (call); \
    if (rc_ != KUDA_SUCCESS) { \
        printf("TOQR check failed: %s returned %d\n", #call, (int)rc_); \
        return 1; \
    } \
} while (0)

int main(int argc, char **argv)
{
    enum { count = 259 };
    float a[count], b[count], result[count];
    CUdevice dev;
    CUcontext ctx;
    CUmodule module;
    CUfunction op;
    CUdeviceptr da, db, dc;
    char name[64];
    OK(kuInit(0));
    OK(kuDeviceGet(&dev, 0));
    OK(kuDeviceGetName(name, sizeof(name), dev));
    if (strcmp(name, TOQR_DEVICE_NAME) != 0) {
        printf("TOQR hardware path unavailable: %s\n", name);
        return 1;
    }
    OK(kuCtxCreate(&ctx, 0, dev));
    OK(kuModuleLoad(&module, argc > 1 ? argv[1] : "/etc/toqr/ops.toqr"));
    OK(kuModuleGetFunction(&op, module, "vec_add"));
    OK(kuMemAlloc(&da, sizeof(a)));
    OK(kuMemAlloc(&db, sizeof(b)));
    OK(kuMemAlloc(&dc, sizeof(result)));
    int n = count;
    void *p[] = { &da, &db, &dc, &n };
    unsigned long before = toqr_launches(TOQR_ADD);
    for (int round = 0; round < 2; ++round) {
        for (int i = 0; i < n; ++i) {
            a[i] = (float)(i - 81 + round);
            b[i] = (float)(13 - i % 23 + round * 7);
        }
        OK(kuMemcpyHtoD(da, a, sizeof(a)));
        OK(kuMemcpyHtoD(db, b, sizeof(b)));
        OK(kuLaunchKernel(op, 3, 1, 1, 128, 1, 1, 0, NULL, p, NULL));
        OK(kuCtxSynchronize());
        OK(kuMemcpyDtoH(result, dc, sizeof(result)));
        for (int i = 0; i < n; ++i)
            if (result[i] != a[i] + b[i]) {
                printf("TOQR output mismatch at %d\n", i);
                return 1;
            }
    }
    n++;
    if (kuLaunchKernel(op, 3, 1, 1, 128, 1, 1, 0, NULL, p, NULL) !=
        KUDA_ERROR_INVALID_VALUE || toqr_launches(TOQR_ADD) - before != 2) {
        puts("TOQR bounds or dispatch-count check failed");
        return 1;
    }
    OK(kuMemFree(dc));
    OK(kuMemFree(db));
    OK(kuMemFree(da));
    OK(kuModuleUnload(module));
    OK(kuCtxDestroy(ctx));
    puts("TOQR_TORQ_TILE_OK vec_add count=259 launches=2");
    return 0;
}
