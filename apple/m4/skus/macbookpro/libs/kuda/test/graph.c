/*
 * graph.c - apple/m4 Apple AGX (M4 G16G) KUDA BSP on-board graph test: the
 * m4 backend fills the graph callbacks, so kuGraphInstantiate/kuGraphLaunch
 * must succeed (no NOT_SUPPORTED degradation).  Covers explicit build with a
 * dependency chain, cycle refusal, an empty join node, replay, SetParams
 * taking effect on the next launch, and stream capture.  Replay rides the
 * same m4_launch dispatch as ordinary launches (driver batching/deferred
 * paths included); kuCtxSynchronize drains the batch before each check.
 *
 * Build: make -C hardwares/apple/macbookpro.m4/system/libs/kuda ARCH=aarch64 HW=macbookpro.m4 test
 * Run on board: /bin/kuda_graph   (expects /lib/kuda/ops.m4)
 */
#include <kuda.h>
#include <ewoksys/klog.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* klog only reaches the UART console; this test is verified over ssh exec,
 * so mirror the test log to stdout (unbuffered in main). */
#define klog(...) printf(__VA_ARGS__)

#define CHECK(call) do { \
	CUresult rc_ = (call); \
	if (rc_ != KUDA_SUCCESS) { \
		const char *s_ = NULL; \
		kuGetErrorString(rc_, &s_); \
		klog("%s:%d: %s (%d)\n", __FILE__, __LINE__, s_ ? s_ : "KUDA error", rc_); \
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
	CHECK(kuMemcpyDtoH(out, d, N * sizeof(float)));
	for (unsigned i = 0; i < N; i++) {
		float expect = a[i] + mul * b[i];
		if (out[i] != expect) {
			klog("graph mismatch[%u]: got=%f expected=%f\n",
			     i, out[i], expect);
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
	CHECK(kuMemAlloc(&dt, N * sizeof(float)));
	CHECK(kuMemAlloc(&dc, N * sizeof(float)));
	CHECK(kuMemAlloc(&dc2, N * sizeof(float)));

	CUgraph g;
	CHECK(kuGraphCreate(&g, 0));
	KUDA_KERNEL_NODE_PARAMS p;
	CUgraphNode n1, n2, n3;
	fill_params(&p, fn, da, db, dt, (int)N);
	CHECK(kuGraphAddKernelNode(&n1, g, NULL, 0, &p));
	fill_params(&p, fn, dt, db, dc, (int)N);
	CHECK(kuGraphAddKernelNode(&n2, g, &n1, 1, &p));
	CHECK(kuGraphAddEmptyNode(&n3, g, &n2, 1));

	size_t nn = 0;
	CHECK(kuGraphGetNodes(g, NULL, &nn));
	if (nn != 3) {
		klog("graph node count: got=%u expected=3\n", (unsigned)nn);
		return 1;
	}

	/* n2 -> n1 would close a cycle: must be refused. */
	CUresult rc = kuGraphAddDependencies(g, &n2, &n1, 1);
	if (rc != KUDA_ERROR_INVALID_VALUE) {
		klog("cycle not refused: rc=%d\n", rc);
		return 1;
	}

	CUgraphExec ge;
	CHECK(kuGraphInstantiate(&ge, g, 0));
	CHECK(kuGraphLaunch(ge, NULL));
	CHECK(kuCtxSynchronize());
	if (check_buf(dc, a, b, 2.0f))
		return 1;
	/* Replay the same exec: still correct. */
	CHECK(kuGraphLaunch(ge, NULL));
	CHECK(kuCtxSynchronize());
	if (check_buf(dc, a, b, 2.0f))
		return 1;

	/* SetParams: new output buffer takes effect on the next launch
	 * (documented deviation: no explicit exec update needed). */
	fill_params(&p, fn, dt, db, dc2, (int)N);
	CHECK(kuGraphKernelNodeSetParams(n2, &p));
	CHECK(kuGraphLaunch(ge, NULL));
	CHECK(kuCtxSynchronize());
	if (check_buf(dc2, a, b, 2.0f))
		return 1;

	CHECK(kuGraphExecDestroy(ge));
	CHECK(kuGraphDestroy(g));
	CHECK(kuMemFree(dt));
	CHECK(kuMemFree(dc));
	CHECK(kuMemFree(dc2));
	klog("graph explicit: chain/cycle-refusal/empty-node/replay/setparams OK\n");
	return 0;
}

/* Stream capture: record one vec_add launch, end capture, instantiate
 * and replay the captured graph. */
static int run_capture(CUfunction fn, CUdeviceptr da, CUdeviceptr db,
		       const float *a, const float *b)
{
	CUdeviceptr dt;
	CHECK(kuMemAlloc(&dt, N * sizeof(float)));
	CUstream s;
	CHECK(kuStreamCreate(&s, 0));
	CHECK(kuStreamBeginCapture(s, KU_STREAM_CAPTURE_MODE_GLOBAL));
	int count = (int)N;
	void *args[] = { &da, &db, &dt, &count };
	CHECK(kuLaunchKernel(fn, (N + 255) / 256, 1, 1, 256, 1, 1,
			     0, s, args, NULL));
	CUgraph g = NULL;
	CHECK(kuStreamEndCapture(s, &g));
	if (!g) {
		klog("capture handed out no graph\n");
		return 1;
	}
	CUgraphExec ge;
	CHECK(kuGraphInstantiate(&ge, g, 0));
	CHECK(kuGraphLaunch(ge, NULL));
	CHECK(kuCtxSynchronize());
	if (check_buf(dt, a, b, 1.0f))
		return 1;
	CHECK(kuGraphExecDestroy(ge));
	CHECK(kuGraphDestroy(g));
	CHECK(kuStreamDestroy(s));
	CHECK(kuMemFree(dt));
	klog("graph capture: record/instantiate/replay OK\n");
	return 0;
}

int main(int argc, char **argv)
{
	const char *image = argc > 1 ? argv[1] : "/lib/kuda/ops.m4";
	setvbuf(stdout, NULL, _IONBF, 0);
	CHECK(kuInit(0));
	CUdevice dev;
	CHECK(kuDeviceGet(&dev, 0));
	CUcontext ctx;
	CHECK(kuCtxCreate(&ctx, 0, dev));
	CUmodule mod;
	CHECK(kuModuleLoad(&mod, image));
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "vec_add"));

	float *a = malloc(N * sizeof(float)), *b = malloc(N * sizeof(float));
	if (!a || !b)
		return 1;
	for (unsigned i = 0; i < N; i++) {
		a[i] = (float)i * 0.25f;
		b[i] = (float)(N - i) * 0.5f;
	}
	CUdeviceptr da, db;
	CHECK(kuMemAlloc(&da, N * sizeof(float)));
	CHECK(kuMemAlloc(&db, N * sizeof(float)));
	CHECK(kuMemcpyHtoD(da, a, N * sizeof(float)));
	CHECK(kuMemcpyHtoD(db, b, N * sizeof(float)));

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
		klog("APPLE_M4_AGX_GRAPH_OK\n");
	return rc;
}