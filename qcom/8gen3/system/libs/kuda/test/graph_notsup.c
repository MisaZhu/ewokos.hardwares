/* The q8b backend has no graph callbacks, so this test pins the graceful
 * degradation contract: graphs and nodes still build and validate, every
 * instantiate path reports NOT_SUPPORTED, a captured launch never reaches the
 * GPU, and the rest of the runtime keeps working afterwards (a real vec_add
 * launch is verified at the end). */
#include <kuda.h>
#include <ewoksys/klog.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int checks, failures;

static void expect(CUresult actual, CUresult expected, const char *what)
{
        ++checks;
        if (actual == expected)
                return;
        ++failures;
        const char *s = NULL;
        kuGetErrorString(actual, &s);
        klog("FAIL %s: %s (%d), expected %d\n", what, s ? s : "?", (int)actual,
             (int)expected);
}

static void expect_true(int cond, const char *what)
{
        ++checks;
        if (cond)
                return;
        ++failures;
        klog("FAIL %s\n", what);
}

static int run_vec_add(CUmodule mod)
{
        const unsigned n = 1027;
        const size_t bytes = (n + 1) * sizeof(float);
        CUdeviceptr da = 0, db = 0, dc = 0;
        CUfunction fn = NULL;
        float *a = malloc(bytes), *b = malloc(bytes), *out = malloc(bytes);
        int rc = 1;

        if (!a || !b || !out)
                goto done;
        if (kuModuleGetFunction(&fn, mod, "vec_add") != KUDA_SUCCESS || !fn)
                goto done;
        if (kuMemAlloc(&da, bytes) || kuMemAlloc(&db, bytes) || kuMemAlloc(&dc, bytes))
                goto done;
        for (unsigned i = 0; i <= n; i++) {
                a[i] = (float)i * 0.25f;
                b[i] = (float)(n - i) * 0.5f;
        }
        memset(out, 0xa5, bytes);
        if (kuMemcpyHtoD(da, a, bytes) || kuMemcpyHtoD(db, b, bytes) ||
            kuMemcpyHtoD(dc, out, bytes))
                goto done;
        int count = (int)n;
        void *args[] = { &da, &db, &dc, &count };
        if (kuLaunchKernel(fn, (n + 255) / 256, 1, 1, 256, 1, 1, 0, NULL, args, NULL))
                goto done;
        if (kuCtxSynchronize())
                goto done;
        if (kuMemcpyDtoH(out, dc, n * sizeof(float)))
                goto done;
        for (unsigned i = 0; i < n; i++) {
                if (out[i] != a[i] + b[i]) {
                        klog("FAIL vec_add[%u]: got=%f expected=%f\n", i,
                             (double)out[i], (double)(a[i] + b[i]));
                        goto done;
                }
        }
        rc = 0;
done:
        if (da)
                kuMemFree(da);
        if (db)
                kuMemFree(db);
        if (dc)
                kuMemFree(dc);
        free(a);
        free(b);
        free(out);
        return rc;
}

int main(int argc, char **argv)
{
        const char *image = argc > 1 ? argv[1] : "/lib/kuda/ops.q8b";
        const unsigned n = 1027;
        const size_t bytes = (n + 1) * sizeof(float);

        expect(kuInit(0), KUDA_SUCCESS, "kuInit");
        int count = 0;
        expect(kuDeviceGetCount(&count), KUDA_SUCCESS, "kuDeviceGetCount");
        expect_true(count == 1, "device count == 1");
        if (count != 1)
                return 1;

        CUdevice dev = 0;
        CUcontext ctx = NULL;
        CUmodule mod = NULL;
        expect(kuDeviceGet(&dev, 0), KUDA_SUCCESS, "kuDeviceGet");
        expect(kuCtxCreate(&ctx, 0, dev), KUDA_SUCCESS, "kuCtxCreate");
        expect(kuModuleLoad(&mod, image), KUDA_SUCCESS, "kuModuleLoad");
        CUfunction fn = NULL;
        expect(kuModuleGetFunction(&fn, mod, "vec_add"), KUDA_SUCCESS,
               "kuModuleGetFunction");
        if (!fn) {
                klog("Q8B KUDA graph_notsup: no vec_add kernel\n");
                return 1;
        }

        /* Real device buffers, so the kernel node carries real arguments and
         * a captured launch can be proven inert by reading dc back. */
        CUdeviceptr da = 0, db = 0, dc = 0;
        unsigned char *seed = malloc(bytes);
        unsigned char *back = malloc(bytes);
        expect_true(seed != NULL && back != NULL, "host buffers allocated");
        if (!seed || !back)
                return 1;
        memset(seed, 0xa5, bytes);
        expect(kuMemAlloc(&da, bytes), KUDA_SUCCESS, "kuMemAlloc a");
        expect(kuMemAlloc(&db, bytes), KUDA_SUCCESS, "kuMemAlloc b");
        expect(kuMemAlloc(&dc, bytes), KUDA_SUCCESS, "kuMemAlloc c");
        expect(kuMemcpyHtoD(dc, seed, bytes), KUDA_SUCCESS, "seed dc");
        int kcount = (int)n;
        void *args[] = { &da, &db, &dc, &kcount };

        /* An explicit graph builds and validates without any backend help. */
        CUgraph g = NULL;
        expect(kuGraphCreate(&g, 0), KUDA_SUCCESS, "kuGraphCreate");
        CUgraphNode empty = NULL, kern = NULL;
        expect(kuGraphAddEmptyNode(&empty, g, NULL, 0), KUDA_SUCCESS,
               "kuGraphAddEmptyNode");
        KUDA_KERNEL_NODE_PARAMS np;
        memset(&np, 0, sizeof(np));
        np.func = fn;
        np.gridDimX = (n + 255) / 256;
        np.blockDimX = 256;
        np.kernelParams = args;
        expect(kuGraphAddKernelNode(&kern, g, NULL, 0, &np), KUDA_SUCCESS,
               "kuGraphAddKernelNode");
        expect(kuGraphAddDependencies(g, &empty, &kern, 1), KUDA_SUCCESS,
               "kuGraphAddDependencies");
        size_t nnodes = 0;
        expect(kuGraphGetNodes(g, NULL, &nnodes), KUDA_SUCCESS, "kuGraphGetNodes");
        expect_true(nnodes == 2, "graph holds two nodes");
        CUgraphNode nodes[2] = { NULL, NULL };
        size_t got = 2;
        expect(kuGraphGetNodes(g, nodes, &got), KUDA_SUCCESS, "kuGraphGetNodes(list)");
        expect_true(got == 2 && nodes[0] != NULL && nodes[1] != NULL,
                    "node list returned");

        /* No graph callbacks in this backend: instantiation must degrade. */
        CUgraphExec exec = NULL;
        expect(kuGraphInstantiate(&exec, g, 0), KUDA_ERROR_NOT_SUPPORTED,
               "kuGraphInstantiate");
        expect_true(exec == NULL, "instantiate returned no exec");
        expect(kuGraphExecDestroy(NULL), KUDA_ERROR_INVALID_HANDLE,
               "kuGraphExecDestroy(NULL)");
        expect(kuGraphLaunch(NULL, NULL), KUDA_ERROR_INVALID_HANDLE,
               "kuGraphLaunch(NULL)");
        expect(kuGraphDestroy(g), KUDA_SUCCESS, "kuGraphDestroy");

        /* Capture: the launch is intercepted, so nothing may reach the GPU. */
        CUstream s = NULL;
        expect(kuStreamCreate(&s, KU_STREAM_DEFAULT), KUDA_SUCCESS, "kuStreamCreate");
        expect(kuStreamBeginCapture(s, KU_STREAM_CAPTURE_MODE_GLOBAL), KUDA_SUCCESS,
               "kuStreamBeginCapture");
        CUstreamCaptureStatus status = KU_STREAM_CAPTURE_STATUS_NONE;
        expect(kuStreamIsCapturing(s, &status), KUDA_SUCCESS, "kuStreamIsCapturing");
        expect_true(status == KU_STREAM_CAPTURE_STATUS_ACTIVE, "stream is capturing");
        expect(kuLaunchKernel(fn, (n + 255) / 256, 1, 1, 256, 1, 1, 0, s, args, NULL),
               KUDA_SUCCESS, "captured kuLaunchKernel");
        CUgraph cg = NULL;
        expect(kuStreamEndCapture(s, &cg), KUDA_SUCCESS, "kuStreamEndCapture");
        expect_true(cg != NULL, "capture produced a graph");
        expect(kuStreamDestroy(s), KUDA_SUCCESS, "kuStreamDestroy");
        if (cg) {
                expect(kuGraphInstantiate(&exec, cg, 0), KUDA_ERROR_NOT_SUPPORTED,
                       "captured kuGraphInstantiate");
                expect(kuGraphDestroy(cg), KUDA_SUCCESS, "kuGraphDestroy(captured)");
        }

        expect(kuMemcpyDtoH(back, dc, bytes), KUDA_SUCCESS, "read back dc");
        expect_true(memcmp(back, seed, bytes) == 0,
                    "captured launch left device memory untouched");

        /* The runtime must be unaffected by the degraded graph paths. */
        expect_true(run_vec_add(mod) == 0, "post-graph vec_add launch");

        expect(kuMemFree(da), KUDA_SUCCESS, "kuMemFree a");
        expect(kuMemFree(db), KUDA_SUCCESS, "kuMemFree b");
        expect(kuMemFree(dc), KUDA_SUCCESS, "kuMemFree c");
        free(seed);
        free(back);
        expect(kuModuleUnload(mod), KUDA_SUCCESS, "kuModuleUnload");
        expect(kuCtxDestroy(ctx), KUDA_SUCCESS, "kuCtxDestroy");

        klog("Q8B KUDA graph_notsup: %d checks, %d failures\n", checks, failures);
        if (failures) {
                klog("Q8B KUDA graph_notsup FAIL\n");
                return 1;
        }
        klog("Q8B KUDA graph_notsup PASS\n");
        return 0;
}
