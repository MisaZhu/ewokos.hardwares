// SPDX-License-Identifier: Apache-2.0
/* A210 TORQ graph test: the backend fills graph_exec over its own launch
 * dispatch, so kuGraphInstantiate/kuGraphLaunch must succeed (no
 * NOT_SUPPORTED degradation).  Covers an explicit dependency chain, cycle
 * refusal, an empty join node, replay, SetParams taking effect on the next
 * launch, and stream capture.  Build: compile_torq.py links a210-rvv-graph;
 * run on board: /bin/a210-rvv-graph  (expects /etc/toqr/ops.torq). */
#include <kuda.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "toqr.h"

#define OK(call) do { \
    CUresult rc_ = (call); \
    if (rc_ != KUDA_SUCCESS) { \
        printf("TORQ graph failed: %s returned %d\n", #call, (int)rc_); \
        return 1; \
    } \
} while (0)

#define N 1027u

static void fill_params(KUDA_KERNEL_NODE_PARAMS *p, CUfunction fn,
                        CUdeviceptr a, CUdeviceptr b, CUdeviceptr out, int n)
{
    /* Argument slots live for the whole test; the graph snapshots the
     * packed window at add/set-params time anyway. */
    static CUdeviceptr sa, sb, sout;
    static int sn;
    static void *args[4];
    sa = a; sb = b; sout = out; sn = n;
    args[0] = &sa; args[1] = &sb; args[2] = &sout; args[3] = &sn;
    memset(p, 0, sizeof(*p));
    p->func = fn;
    p->gridDimX = (N + 255) / 256; p->gridDimY = 1; p->gridDimZ = 1;
    p->blockDimX = 256; p->blockDimY = 1; p->blockDimZ = 1;
    p->kernelParams = args;
}

static int check_buf(CUdeviceptr d, const float *a, const float *b, float mul)
{
    float *out = malloc(N * sizeof(float));
    if (!out)
        return 1;
    OK(kuMemcpyDtoH(out, d, N * sizeof(float)));
    for (unsigned i = 0; i < N; i++) {
        float expect = a[i] + mul * b[i];
        if (out[i] != expect) {
            printf("TORQ graph mismatch[%u]: got=%f expected=%f\n",
                   i, (double)out[i], (double)expect);
            free(out);
            return 1;
        }
    }
    free(out);
    return 0;
}

/* Explicit build: t = a+b, c = t+b (so c == a+2b), plus an empty join
 * node; refuse a cycle; replay twice; SetParams redirects the second
 * node's output and must take effect on the next launch. */
static int run_explicit(CUfunction fn, CUdeviceptr da, CUdeviceptr db,
                        const float *a, const float *b)
{
    CUdeviceptr dt, dc, dc2;
    OK(kuMemAlloc(&dt, N * sizeof(float)));
    OK(kuMemAlloc(&dc, N * sizeof(float)));
    OK(kuMemAlloc(&dc2, N * sizeof(float)));

    CUgraph g;
    OK(kuGraphCreate(&g, 0));
    KUDA_KERNEL_NODE_PARAMS p;
    CUgraphNode n1, n2, n3;
    fill_params(&p, fn, da, db, dt, (int)N);
    OK(kuGraphAddKernelNode(&n1, g, NULL, 0, &p));
    fill_params(&p, fn, dt, db, dc, (int)N);
    OK(kuGraphAddKernelNode(&n2, g, &n1, 1, &p));
    OK(kuGraphAddEmptyNode(&n3, g, &n2, 1));

    size_t nn = 0;
    OK(kuGraphGetNodes(g, NULL, &nn));
    if (nn != 3) {
        printf("TORQ graph node count: got=%u expected=3\n", (unsigned)nn);
        return 1;
    }

    /* n2 -> n1 would close a cycle: must be refused. */
    CUresult rc = kuGraphAddDependencies(g, &n2, &n1, 1);
    if (rc != KUDA_ERROR_INVALID_VALUE) {
        printf("TORQ graph cycle not refused: rc=%d\n", (int)rc);
        return 1;
    }

    unsigned long before = toqr_launches(TOQR_ADD);
    CUgraphExec ge;
    OK(kuGraphInstantiate(&ge, g, 0));
    OK(kuGraphLaunch(ge, NULL));
    OK(kuCtxSynchronize());
    if (check_buf(dc, a, b, 2.0f))
        return 1;
    /* Replay the same exec: still correct, and each replay really
     * dispatched both kernel nodes through the TORQ launch path. */
    OK(kuGraphLaunch(ge, NULL));
    OK(kuCtxSynchronize());
    if (check_buf(dc, a, b, 2.0f))
        return 1;
    if (toqr_launches(TOQR_ADD) - before != 4) {
        puts("TORQ graph replay dispatch count wrong");
        return 1;
    }

    /* SetParams: new output buffer takes effect on the next launch
     * (documented deviation: no explicit exec update needed). */
    fill_params(&p, fn, dt, db, dc2, (int)N);
    OK(kuGraphKernelNodeSetParams(n2, &p));
    OK(kuGraphLaunch(ge, NULL));
    OK(kuCtxSynchronize());
    if (check_buf(dc2, a, b, 2.0f))
        return 1;

    OK(kuGraphExecDestroy(ge));
    OK(kuGraphDestroy(g));
    OK(kuMemFree(dt));
    OK(kuMemFree(dc));
    OK(kuMemFree(dc2));
    puts("TORQ graph explicit: chain/cycle-refusal/empty-node/replay/setparams OK");
    return 0;
}

/* Stream capture: record one vec_add launch, end capture, instantiate
 * and replay the captured graph. */
static int run_capture(CUfunction fn, CUdeviceptr da, CUdeviceptr db,
                       const float *a, const float *b)
{
    CUdeviceptr dt;
    OK(kuMemAlloc(&dt, N * sizeof(float)));
    CUstream s;
    OK(kuStreamCreate(&s, 0));
    OK(kuStreamBeginCapture(s, KU_STREAM_CAPTURE_MODE_GLOBAL));
    int count = (int)N;
    void *args[] = { &da, &db, &dt, &count };
    OK(kuLaunchKernel(fn, (N + 255) / 256, 1, 1, 256, 1, 1, 0, s, args, NULL));
    CUgraph g = NULL;
    OK(kuStreamEndCapture(s, &g));
    if (!g) {
        puts("TORQ capture handed out no graph");
        return 1;
    }
    CUgraphExec ge;
    OK(kuGraphInstantiate(&ge, g, 0));
    OK(kuGraphLaunch(ge, NULL));
    OK(kuCtxSynchronize());
    if (check_buf(dt, a, b, 1.0f))
        return 1;
    OK(kuGraphExecDestroy(ge));
    OK(kuGraphDestroy(g));
    OK(kuStreamDestroy(s));
    OK(kuMemFree(dt));
    puts("TORQ graph capture: record/instantiate/replay OK");
    return 0;
}

int main(int argc, char **argv)
{
    CUdevice dev;
    CUcontext ctx;
    CUmodule mod;
    CUfunction fn;
    char name[64];
    OK(kuInit(0));
    OK(kuDeviceGet(&dev, 0));
    OK(kuDeviceGetName(name, sizeof(name), dev));
    if (strcmp(name, TOQR_DEVICE_NAME) != 0) {
        printf("TORQ hardware path unavailable: %s\n", name);
        return 1;
    }
    OK(kuCtxCreate(&ctx, 0, dev));
    OK(kuModuleLoad(&mod, argc > 1 ? argv[1] : "/etc/toqr/ops.torq"));
    OK(kuModuleGetFunction(&fn, mod, "vec_add"));

    float *a = malloc(N * sizeof(float)), *b = malloc(N * sizeof(float));
    if (!a || !b)
        return 1;
    for (unsigned i = 0; i < N; i++) {
        a[i] = (float)i * 0.25f;
        b[i] = (float)(N - i) * 0.5f;
    }
    CUdeviceptr da, db;
    OK(kuMemAlloc(&da, N * sizeof(float)));
    OK(kuMemAlloc(&db, N * sizeof(float)));
    OK(kuMemcpyHtoD(da, a, N * sizeof(float)));
    OK(kuMemcpyHtoD(db, b, N * sizeof(float)));

    int rc = run_explicit(fn, da, db, a, b);
    if (rc == 0)
        rc = run_capture(fn, da, db, a, b);

    kuMemFree(da);
    kuMemFree(db);
    kuModuleUnload(mod);
    kuCtxDestroy(ctx);
    free(a);
    free(b);
    if (rc == 0)
        puts("TORQ_GRAPH_OK");
    return rc;
}