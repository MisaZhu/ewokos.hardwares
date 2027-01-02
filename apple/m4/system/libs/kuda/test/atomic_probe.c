/*
 * atomic_probe.c - Apple M4 (AGX Apple9) atomic return-path discriminator.
 *
 * Runs the ap_* kernels from atomic_probe.cu on NOCACHE dma buffers through
 * the default g2d kllm transport (coexists with desktop GPU offload) and checks
 * the linearization invariants of result-RETURNING atomics against the
 * result-DISCARDED controls.  Purpose: pin the cooperative-raster tear to the
 * returning-atomic path (compiler DEVICE_ATOMIC_RESULT lowering / firmware
 * atomic-return) versus the daemon's geom dispatch specifically.
 *
 * Build: make -C hardwares/apple/m4/system/libs/kuda ARCH=aarch64 HW=macbookpro.m4 atomic_probe
 * Run on board: /bin/kuda_atomic_probe /tmp/aprobe.m4
 */
#include <kuda.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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

#define N      4096
#define BLOCK  128
#define GRID   ((N + BLOCK - 1) / BLOCK)
#define INIT   0xFFFFFFFFu

static unsigned grid(unsigned n) { return (n + BLOCK - 1) / BLOCK; }

/* ap_add_ret: olds[] must be a permutation of 0..n-1; final == n. */
static int run_add_ret(CUmodule mod)
{
	CUdeviceptr dout, dolds;
	CHECK(kuMemAlloc(&dout, sizeof(unsigned)));
	CHECK(kuMemAlloc(&dolds, N * sizeof(unsigned)));
	unsigned zero = 0;
	CHECK(kuMemcpyHtoD(dout, &zero, sizeof(unsigned)));
	unsigned *olds = malloc(N * sizeof(unsigned));
	memset(olds, 0xa5, N * sizeof(unsigned));
	CHECK(kuMemcpyHtoD(dolds, olds, N * sizeof(unsigned)));
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "ap_add_ret"));
	int n = N;
	void *args[] = { &dout, &dolds, &n };
	CHECK(kuLaunchKernel(fn, grid(N), 1, 1, BLOCK, 1, 1, 0, NULL, args, NULL));
	CHECK(kuCtxSynchronize());
	unsigned final = 0;
	CHECK(kuMemcpyDtoH(&final, dout, sizeof(unsigned)));
	CHECK(kuMemcpyDtoH(olds, dolds, N * sizeof(unsigned)));
	unsigned char *seen = calloc(N, 1);
	unsigned dup = 0, oor = 0, first_bad = N;
	for (int i = 0; i < N; i++) {
		if (olds[i] >= N) { oor++; if (first_bad == N) first_bad = i; }
		else if (seen[olds[i]]) { dup++; if (first_bad == N) first_bad = i; }
		else seen[olds[i]] = 1;
	}
	int fail = (final != N) || dup || oor;
	klog("ap_add_ret: final=%u (want %u) dup=%u out_of_range=%u first_bad=%u olds[0..3]=%u,%u,%u,%u -> %s\n",
	     final, N, dup, oor, first_bad, olds[0], olds[1], olds[2], olds[3],
	     fail ? "FAIL" : "PASS");
	free(seen); free(olds);
	kuMemFree(dout); kuMemFree(dolds);
	return fail;
}

/* ap_add_disc: final == n (control: discarded result). */
static int run_add_disc(CUmodule mod)
{
	CUdeviceptr dout;
	CHECK(kuMemAlloc(&dout, sizeof(unsigned)));
	unsigned zero = 0;
	CHECK(kuMemcpyHtoD(dout, &zero, sizeof(unsigned)));
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "ap_add_disc"));
	int n = N;
	void *args[] = { &dout, &n };
	CHECK(kuLaunchKernel(fn, grid(N), 1, 1, BLOCK, 1, 1, 0, NULL, args, NULL));
	CHECK(kuCtxSynchronize());
	unsigned final = 0;
	CHECK(kuMemcpyDtoH(&final, dout, sizeof(unsigned)));
	int fail = (final != N);
	klog("ap_add_disc: final=%u (want %u) -> %s\n", final, N, fail ? "FAIL" : "PASS");
	kuMemFree(dout);
	return fail;
}

/* ap_min_ret: d[i]=n-i (distinct, min=1), out init INIT.
 * Invariants: exactly one lane sees INIT; every non-INIT old equals some
 * winner's written value; final == 1. */
static int run_min_ret(CUmodule mod)
{
	CUdeviceptr dd, dout, dolds;
	CHECK(kuMemAlloc(&dd, N * sizeof(unsigned)));
	CHECK(kuMemAlloc(&dout, sizeof(unsigned)));
	CHECK(kuMemAlloc(&dolds, N * sizeof(unsigned)));
	unsigned *d = malloc(N * sizeof(unsigned));
	unsigned *olds = malloc(N * sizeof(unsigned));
	for (int i = 0; i < N; i++) d[i] = (unsigned)(N - i);   /* n..1 */
	unsigned init = INIT;
	CHECK(kuMemcpyHtoD(dd, d, N * sizeof(unsigned)));
	CHECK(kuMemcpyHtoD(dout, &init, sizeof(unsigned)));
	memset(olds, 0xa5, N * sizeof(unsigned));
	CHECK(kuMemcpyHtoD(dolds, olds, N * sizeof(unsigned)));
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "ap_min_ret"));
	int n = N;
	void *args[] = { &dd, &dout, &dolds, &n };
	CHECK(kuLaunchKernel(fn, grid(N), 1, 1, BLOCK, 1, 1, 0, NULL, args, NULL));
	CHECK(kuCtxSynchronize());
	unsigned final = 0;
	CHECK(kuMemcpyDtoH(&final, dout, sizeof(unsigned)));
	CHECK(kuMemcpyDtoH(olds, dolds, N * sizeof(unsigned)));
	/* winner: old > d[i] (its value became the new min).  Mark written values. */
	unsigned char *wval = calloc(N + 1, 1);
	unsigned init_seen = 0, winners = 0;
	for (int i = 0; i < N; i++) {
		if (olds[i] == INIT) init_seen++;
		if (olds[i] > d[i]) { winners++; if (d[i] <= N) wval[d[i]] = 1; }
	}
	unsigned bad_old = 0, first_bad = N;
	for (int i = 0; i < N; i++) {
		if (olds[i] == INIT) continue;
		if (olds[i] > N || !wval[olds[i]]) { bad_old++; if (first_bad == N) first_bad = i; }
	}
	int fail = (final != 1) || (init_seen != 1) || bad_old;
	klog("ap_min_ret: final=%u (want 1) init_seen=%u (want 1) winners=%u bad_old=%u first_bad=%u olds[0..3]=%u,%u,%u,%u -> %s\n",
	     final, init_seen, winners, bad_old, first_bad,
	     olds[0], olds[1], olds[2], olds[3], fail ? "FAIL" : "PASS");
	free(wval); free(d); free(olds);
	kuMemFree(dd); kuMemFree(dout); kuMemFree(dolds);
	return fail;
}

/* ap_min_disc: final == 1 (control). */
static int run_min_disc(CUmodule mod)
{
	CUdeviceptr dd, dout;
	CHECK(kuMemAlloc(&dd, N * sizeof(unsigned)));
	CHECK(kuMemAlloc(&dout, sizeof(unsigned)));
	unsigned *d = malloc(N * sizeof(unsigned));
	for (int i = 0; i < N; i++) d[i] = (unsigned)(N - i);
	unsigned init = INIT;
	CHECK(kuMemcpyHtoD(dd, d, N * sizeof(unsigned)));
	CHECK(kuMemcpyHtoD(dout, &init, sizeof(unsigned)));
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "ap_min_disc"));
	int n = N;
	void *args[] = { &dd, &dout, &n };
	CHECK(kuLaunchKernel(fn, grid(N), 1, 1, BLOCK, 1, 1, 0, NULL, args, NULL));
	CHECK(kuCtxSynchronize());
	unsigned final = 0;
	CHECK(kuMemcpyDtoH(&final, dout, sizeof(unsigned)));
	int fail = (final != 1);
	klog("ap_min_disc: final=%u (want 1) -> %s\n", final, fail ? "FAIL" : "PASS");
	free(d);
	kuMemFree(dd); kuMemFree(dout);
	return fail;
}

/* ap_race: the cooperative opaque protocol (atomicMin + plain fb store).
 * depth[0] must end at 1 (nearest lane n-1); fb[0] must end at n.  A result
 * depth==1 && fb!=n proves the plain store raced ahead of a nearer winner —
 * the tear mechanism — while the atomic itself stayed correct.  Iterated to
 * catch the nondeterministic scheduling. */
static int run_race(CUmodule mod)
{
	CUdeviceptr ddepth, dfb;
	CHECK(kuMemAlloc(&ddepth, sizeof(unsigned)));
	CHECK(kuMemAlloc(&dfb, sizeof(unsigned)));
	CUfunction fn;
	CHECK(kuModuleGetFunction(&fn, mod, "ap_race"));
	int n = N;
	void *args[] = { &ddepth, &dfb, &n };
	unsigned races = 0, depth_bad = 0, sample_fb = 0, sample_depth = 0;
	for (int it = 0; it < 40; it++) {
		unsigned init = INIT, zero = 0;
		CHECK(kuMemcpyHtoD(ddepth, &init, sizeof(unsigned)));
		CHECK(kuMemcpyHtoD(dfb, &zero, sizeof(unsigned)));
		CHECK(kuLaunchKernel(fn, grid(N), 1, 1, BLOCK, 1, 1, 0, NULL, args, NULL));
		CHECK(kuCtxSynchronize());
		unsigned depth = 0, fb = 0;
		CHECK(kuMemcpyDtoH(&depth, ddepth, sizeof(unsigned)));
		CHECK(kuMemcpyDtoH(&fb, dfb, sizeof(unsigned)));
		if (depth != 1) depth_bad++;
		if (depth == 1 && fb != (unsigned)N) {
			races++;
			if (!sample_fb) { sample_fb = fb; sample_depth = depth; }
		}
	}
	klog("ap_race: 40 iters, plain-store races=%u depth_bad=%u (sample fb=%u want %u, depth=%u) -> %s\n",
	     races, depth_bad, sample_fb, N, sample_depth,
	     races ? "RACE CONFIRMED (tear is the plain-store-after-min, not the atomic)"
	           : "no race observed this run");
	kuMemFree(ddepth); kuMemFree(dfb);
	return 0;
}

int main(int argc, char **argv)
{
	const char *image = argc > 1 ? argv[1] : "/lib/kuda/ops.m4";
	setvbuf(stdout, NULL, _IONBF, 0);
	CHECK(kuInit(0));
	int count = 0;
	CHECK(kuDeviceGetCount(&count));
	if (count != 1) {
		klog("kuda: device count %d != 1 (AGX probe declined?)\n", count);
		return 1;
	}
	CUdevice dev;
	CUcontext ctx;
	char name[128];
	CHECK(kuDeviceGet(&dev, 0));
	CHECK(kuDeviceGetName(name, sizeof(name), dev));
	CHECK(kuCtxCreate(&ctx, 0, dev));
	klog("device: %s\n", name);
	CUmodule mod;
	CHECK(kuModuleLoad(&mod, image));
	int fails = 0;
	fails += run_add_disc(mod);
	fails += run_add_ret(mod);
	fails += run_min_disc(mod);
	fails += run_min_ret(mod);
	run_race(mod);
	CHECK(kuModuleUnload(mod));
	CHECK(kuCtxDestroy(ctx));
	klog("ATOMIC PROBE: %s (%d failing kernels)\n", fails ? "FAIL" : "ALL PASS", fails);
	return fails ? 1 : 0;
}