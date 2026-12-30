/*
 * bsp_g2d.c - M4 Apple AGX compute-based 2D backend.
 *
 * Dispatch happens through libagx (hardware-specific <agx/agx.h>); this file
 * owns argument validation, rect clipping and buffer-slot mapping.  All GPU
 * jobs are serialized here because libagx reuses a single firmware queue and
 * one set of GPU buffer windows.
 */

#include <bsp/bsp_g2d.h>
#include <g2dclient/g2dclient.h>
#include <agx/agx.h>
#include <m4_pgl.h>
#include <ewoksys/klog.h>
#include <ewoksys/dma.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/sys.h>
#include <ewoksys/syscall.h>
#include <pthread.h>
#include <unistd.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bsp_m4_gpu.h"

static int32_t g2d_sin_fp(int32_t degree);
static int32_t g2d_cos_fp(int32_t degree);

/* Also exported to g2dd via its weak symbol reference. */
int32_t bsp_g2d_clean(uint32_t* argb, ewokos_addr_t argb_phy,
		int32_t argb_w, int32_t argb_h,
		int32_t x, int32_t y, int32_t w, int32_t h, uint32_t color);

#ifndef G2D_PACK_ROWS
#define G2D_PACK_ROWS 4
#endif
static pthread_mutex_t g_g2d_lock = PTHREAD_MUTEX_INITIALIZER;
static int g_g2d_state; /* 0 = unprobed, 1 = ready, -1 = unavailable */

static int g2d_ensure_ready(void) {
	if(g_g2d_state == 0) {
		int rc = agx_init();
		g_g2d_state = (rc == 0 && agx_ready()) ? 1 : -1;
		slog("m4 g2d: AGX backend %s\n",
				g_g2d_state == 1 ? "ready" : "unavailable");
	}
	if(g_g2d_state == 1 && !agx_ready()) {
		g_g2d_state = -1;
		slog("m4 g2d: AGX backend stopped - 2D offload disabled\n");
	}
	return g_g2d_state == 1;
}

int bsp_m4_gpu_lock(void) {
	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		return 0;
	}
	return 1;
}

void bsp_m4_gpu_unlock(void) {
	pthread_mutex_unlock(&g_g2d_lock);
}


struct g2d_vec_params {
	uint32_t src_base, src_stride, dst_base, dst_stride;
	uint32_t sx, sy, dx, dy, w, h, mode, color;
};

static int g2d_vec_copy_ok(int src_base, int src_stride, int sx, int sy,
		int dst_base, int dst_stride, int dx, int dy, int w, int h) {
	return (w & 3) == 0 && (h & 3) == 0 &&
		(src_stride & 3) == 0 && (dst_stride & 3) == 0 &&
		((src_base + sy * src_stride + sx) & 3) == 0 &&
		((dst_base + dy * dst_stride + dx) & 3) == 0;
}

static int g2d_vec_fill_ok(int dst_base, int dst_stride, int dx, int dy,
		int w, int h) {
	return (w & 3) == 0 && (h & 3) == 0 && (dst_stride & 3) == 0 &&
		((dst_base + dy * dst_stride + dx) & 3) == 0;
}

static struct g2d_vec_params g2d_vec_copy_params(int src_base, int src_stride,
		int sx, int sy, int dst_base, int dst_stride, int dx, int dy,
		int w, int h) {
	struct g2d_vec_params v = {
		(uint32_t)src_base, (uint32_t)src_stride,
		(uint32_t)dst_base, (uint32_t)dst_stride,
		(uint32_t)sx, (uint32_t)sy, (uint32_t)dx, (uint32_t)dy,
		(uint32_t)w, (uint32_t)h, 0u, 0u
	};
	return v;
}
static int32_t g2d_result(int rc) {
	if(rc == AGX_OK)
		return G2D_OK;
	if(rc == AGX_ERR_TIMEOUT)
		return G2D_ERR_TIMEOUT;
	if(rc == AGX_ERR_UNSUPPORTED)
		return G2D_ERR_NOT_SUPPORTED;
	return G2D_ERR_FAILED;
}

static int32_t g2d_clip_rect(int32_t w, int32_t h,
		int32_t* x, int32_t* y, int32_t* rw, int32_t* rh) {
	if(*x < 0) { *rw += *x; *x = 0; }
	if(*y < 0) { *rh += *y; *y = 0; }
	if(*x + *rw > w) *rw = w - *x;
	if(*y + *rh > h) *rh = h - *y;
	return (*rw > 0 && *rh > 0);
}

static int32_t g2d_clip_dst(int32_t dst_w, int32_t dst_h,
		int32_t* sx, int32_t* sy, int32_t* sw, int32_t* sh,
		int32_t* dx, int32_t* dy, int32_t* dw, int32_t* dh) {
	if(*dx < 0) {
		int32_t cut = (int32_t)((int64_t)(-*dx) * *sw / *dw);
		*sx += cut; *sw -= cut;
		*dw += *dx; *dx = 0;
	}
	if(*dy < 0) {
		int32_t cut = (int32_t)((int64_t)(-*dy) * *sh / *dh);
		*sy += cut; *sh -= cut;
		*dh += *dy; *dy = 0;
	}
	if(*dx + *dw > dst_w) {
		int32_t over = *dx + *dw - dst_w;
		int32_t cut = (int32_t)((int64_t)over * *sw / *dw);
		*dw -= over; *sw -= cut;
	}
	if(*dy + *dh > dst_h) {
		int32_t over = *dy + *dh - dst_h;
		int32_t cut = (int32_t)((int64_t)over * *sh / *dh);
		*dh -= over; *sh -= cut;
	}
	return (*sw > 0 && *sh > 0 && *dw > 0 && *dh > 0);
}

static int32_t g2d_fill_raw(uint32_t* argb, ewokos_addr_t argb_phy,
		int32_t argb_w, int32_t argb_h,
		int32_t x, int32_t y, int32_t w, int32_t h,
		uint32_t color, int shader) {
	uint64_t bytes;
	int base, rc;

	if(argb == NULL || argb_w <= 0 || argb_h <= 0)
		return G2D_ERR_FAILED;
	x = x < 0 ? 0 : x; /* g2dd already clips; stay defensive */
	if(!g2d_clip_rect(argb_w, argb_h, &x, &y, &w, &h))
		return G2D_OK;
	bytes = (uint64_t)argb_w * (uint64_t)argb_h * 4u;
	if(bytes > 0xffffffffULL)
		return G2D_ERR_FAILED;
	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	if(argb_phy == 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	base = agx_buf_map(AGX_BUF_DST, argb_phy, (uint32_t)bytes, 1);
	if(base < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	struct agx_fill_params p = {
		.dst_base = (uint32_t)base,
		.dst_stride = (uint32_t)argb_w,
		.x = (uint32_t)x, .y = (uint32_t)y,
		.w = (uint32_t)w, .h = (uint32_t)h,
		.color = color
	};
	if(shader == AGX_SHADER_FILL_ALPHA && ((color >> 24) & 0xffu) == 0xffu &&
			g2d_vec_fill_ok(base, argb_w, x, y, w, h)) {
		struct g2d_vec_params v = {
			0u, 0u, (uint32_t)base, (uint32_t)argb_w,
			0u, 0u, (uint32_t)x, (uint32_t)y,
			(uint32_t)w, (uint32_t)h, 1u, color
		};
		rc = agx_dispatch(AGX_SHADER_COPY_VEC, &v, sizeof(v),
				(uint32_t)(w / 4), (uint32_t)(h / 4), 1);
	} else {
		rc = agx_dispatch(shader, &p, sizeof(p), (uint32_t)w,
				(uint32_t)((h + G2D_PACK_ROWS - 1) / G2D_PACK_ROWS), 1);
	}
	pthread_mutex_unlock(&g_g2d_lock);
	return g2d_result(rc);
}

int32_t bsp_g2d_init(void) {
	pthread_mutex_lock(&g_g2d_lock);
	(void)g2d_ensure_ready();
	pthread_mutex_unlock(&g_g2d_lock);
	return G2D_OK;
}

uint32_t bsp_g2d_clock_hz(void) {
	return 0;
}

uint32_t bsp_g2d_version(void) {
	return M4_PGL_VERSION;
}

struct m4_bench_fma_params {
	uint32_t width;
	uint32_t height;
	uint32_t stride;
	uint32_t iters;
	float mul;
	float add;
	float mul2;
	float add2;
};

struct m4_bench_bw_params {
	uint32_t width;
	uint32_t height;
	uint32_t stride;
	uint32_t iters;
	uint32_t mode;
	uint32_t pad0;
	uint32_t pad1;
	uint32_t pad2;
};

static uint64_t m4_bench_now_ns(void) {
	uint64_t t = 0;
	if(kernel_tic_nsec(&t) != 0)
		t = (uint64_t)kernel_tic_ms(0) * 1000000ULL;
	return t;
}

static int32_t m4_bench_fma(int argc, char** argv, char* buf, uint32_t len,
		int dispatch_only) {
	uint32_t w = 4096, h = 4096, reps = 5;
	const uint32_t fma_per_iter = 4096;
	uint64_t alloc_bytes, min_ns = ~0ULL, sum_ns = 0;
	int rc = AGX_OK;
	ewokos_addr_t va;
	ewokos_addr_t phy;
	int dst_base;
	uint32_t rep, out_word;
	struct m4_bench_fma_params p;

	if(dispatch_only) {
		w = 16; h = 16;
		reps = (argc > 2) ? (uint32_t)strtoul(argv[2], NULL, 0) : 5;
	}
	else {
		if(argc > 2) w = (uint32_t)strtoul(argv[2], NULL, 0);
		if(argc > 3) h = (uint32_t)strtoul(argv[3], NULL, 0);
		if(argc > 4) reps = (uint32_t)strtoul(argv[4], NULL, 0);
	}
	if(w == 0 || h == 0 || reps == 0 || w > 16384 || h > 16384 ||
			(uint64_t)w * (uint64_t)h > 0x1000000ULL)
		return -1;
	alloc_bytes = (uint64_t)w * (uint64_t)h * 4u;
	if(alloc_bytes == 0 || alloc_bytes > 0x4000000ULL)
		return -1;

	va = dma_alloc((uint32_t)alloc_bytes);
	if(va == 0) {
		snprintf(buf, len, "bench fma: dma_alloc(%u) failed\n",
				(unsigned)alloc_bytes);
		return 0;
	}
	phy = dma_phy_addr(va);
	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready() || phy == 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		dma_free(va);
		snprintf(buf, len, "bench fma: AGX unavailable\n");
		return 0;
	}
	dst_base = agx_buf_map(AGX_BUF_DST, phy, (uint32_t)alloc_bytes, 1);
	if(dst_base < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		dma_free(va);
		snprintf(buf, len, "bench fma: agx_buf_map failed\n");
		return 0;
	}
	p.width = w; p.height = h; p.stride = w; p.iters = 1;
	p.mul = 1.0001f; p.add = 0.0001f;
	p.mul2 = 0.9999f; p.add2 = 0.0002f;

	rc = agx_dispatch(AGX_SHADER_BENCH_FMA, &p, sizeof(p), w, h, 1);
	for(rep = 0; rc == AGX_OK && rep < reps; rep++) {
		uint64_t t0 = m4_bench_now_ns();
		uint64_t t1, dt;
		rc = agx_dispatch(AGX_SHADER_BENCH_FMA, &p, sizeof(p), w, h, 1);
		t1 = m4_bench_now_ns();
		if(rc != AGX_OK)
			break;
		dt = t1 - t0;
		sum_ns += dt;
		if(dt < min_ns) min_ns = dt;
	}
	out_word = *((volatile uint32_t*)va);
	agx_buf_unmap(AGX_BUF_DST);
	pthread_mutex_unlock(&g_g2d_lock);
	dma_free(va);

	if(dispatch_only) {
		if(rc != AGX_OK) {
			snprintf(buf, len, "bench dispatch: agx rc=%d\n", rc);
			return 0;
		}
		snprintf(buf, len,
				"bench dispatch reps=%u avg=%lluus best=%lluus\n",
				(unsigned)reps,
				(unsigned long long)(sum_ns / reps / 1000u),
				(unsigned long long)(min_ns / 1000u));
		return 0;
	}
	if(rc != AGX_OK || min_ns == 0) {
		snprintf(buf, len, "bench fma: agx rc=%d\n", rc);
		return 0;
	}
	{
		double flops = (double)w * (double)h * (double)fma_per_iter * 2.0;
		double tflops = flops / (double)min_ns / 1000.0;
		uint32_t ps_active = agx_fw_bundle_read32(0x5f40u);
		uint32_t ps_base = agx_fw_bundle_read32(0x5ef8u);
		uint32_t ps_max = agx_fw_bundle_read32(0x5efcu);
		uint32_t ps_target = agx_fw_bundle_read32(0x5f00u);
		snprintf(buf, len,
				"bench fma %ux%u fma_per_thread=%u reps=%u avg=%lluus best=%lluus tflops=%.3f out=%08x ps=%u/%u/%u/%u\n",
				(unsigned)w, (unsigned)h, (unsigned)fma_per_iter,
				(unsigned)reps,
				(unsigned long long)(sum_ns / reps / 1000u),
				(unsigned long long)(min_ns / 1000u), tflops,
				(unsigned)out_word, (unsigned)ps_active,
				(unsigned)ps_base, (unsigned)ps_max, (unsigned)ps_target);
	}
	return 0;
}

static int32_t m4_bench_bw(int argc, char** argv, char* buf, uint32_t len) {
	uint32_t mb = 32, iters = 4, reps = 3, mode = 0, work_mode = 0;
	int cpu_fill = 0;
	uint32_t width = 2048, height, bytes, rep;
	uint64_t alloc_bytes, min_ns = ~0ULL, sum_ns = 0;
	int rc = AGX_OK;
	ewokos_addr_t dst_va, src_va, tmp_va, dst_phy, src_phy, tmp_phy;
	int dst_base, src_base, tmp_base;
	struct m4_bench_bw_params p;
	const char* mode_name = "copy";
	int chk = -1;
	uint32_t sentinel_rows[4];
	uint32_t sentinel_vals[4] = { 0x11112222u, 0x33334444u,
			0x55556666u, 0x77778888u };

	if(argc > 2) mb = (uint32_t)strtoul(argv[2], NULL, 0);
	if(argc > 3) {
		char* endp = NULL;
		long v = strtol(argv[3], &endp, 0);
		if(endp == argv[3] || *endp != '\0') {
			if(strcmp(argv[3], "read") == 0) mode = 1;
			else if(strcmp(argv[3], "write") == 0) mode = 2;
			else if(strcmp(argv[3], "rand") == 0) mode = 3;
			else if(strcmp(argv[3], "randw") == 0) mode = 4;
			else if(strcmp(argv[3], "readcpu") == 0) mode = 5;
			else if(strcmp(argv[3], "copycpu") == 0) mode = 6;
			else if(strcmp(argv[3], "read2cpu") == 0) mode = 7;
			else if(strcmp(argv[3], "copy") == 0) mode = 0;
			else return -1;
		}
		else mode = (uint32_t)v;
	}
	if(argc > 4) iters = (uint32_t)strtoul(argv[4], NULL, 0);
	if(argc > 5) reps = (uint32_t)strtoul(argv[5], NULL, 0);
	if(mode > 7) return -1;
	if(mb == 0 || mb > 64 || iters == 0 || reps == 0)
		return -1;
	alloc_bytes = (uint64_t)mb * 1024ULL * 1024ULL;
	if(alloc_bytes > 0x4000000ULL)
		return -1;
	bytes = (uint32_t)alloc_bytes;
	height = (uint32_t)((uint64_t)bytes / (4ULL * width));
	if(height == 0 || (uint64_t)height * width * 4ULL != alloc_bytes ||
			(alloc_bytes & (alloc_bytes - 1ULL)) != 0)
		return -1;
	if(mode == 0) mode_name = "copy";
	else if(mode == 1) mode_name = "read";
	else if(mode == 2) mode_name = "write";
	else if(mode == 3) mode_name = "rand";
	else if(mode == 4) mode_name = "randw";
	else if(mode == 5) mode_name = "readcpu";
	else if(mode == 6) mode_name = "copycpu";
	else mode_name = "read2cpu";

	dst_va = dma_alloc(bytes);
	src_va = dma_alloc(bytes);
	tmp_va = (mode == 7) ? dma_alloc(bytes) : 0;
	if(dst_va == 0 || src_va == 0 || (mode == 7 && tmp_va == 0)) {
		if(dst_va) dma_free(dst_va);
		if(src_va) dma_free(src_va);
		if(tmp_va) dma_free(tmp_va);
		snprintf(buf, len, "bench bw: dma_alloc(%u MB) failed\n", (unsigned)mb);
		return 0;
	}
	dst_phy = dma_phy_addr(dst_va);
	src_phy = dma_phy_addr(src_va);
	tmp_phy = tmp_va ? dma_phy_addr(tmp_va) : 0;
	if(dst_phy == 0 || src_phy == 0 || (mode == 7 && tmp_phy == 0)) {
		dma_free(dst_va); dma_free(src_va);
		if(tmp_va) dma_free(tmp_va);
		snprintf(buf, len, "bench bw: dma_phy_addr failed\n");
		return 0;
	}
	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		dma_free(dst_va); dma_free(src_va);
		snprintf(buf, len, "bench bw: AGX unavailable\n");
		return 0;
	}
	dst_base = agx_buf_map(AGX_BUF_DST, dst_phy, bytes, 1);
	src_base = agx_buf_map(AGX_BUF_SRC, src_phy, bytes, 1);
	tmp_base = (mode == 7) ? agx_buf_map(AGX_BUF_TMP, tmp_phy, bytes, 1) : 0;
	if(dst_base < 0 || src_base < 0 || (mode == 7 && tmp_base < 0)) {
		agx_buf_unmap(AGX_BUF_DST);
		agx_buf_unmap(AGX_BUF_SRC);
		if(mode == 7) agx_buf_unmap(AGX_BUF_TMP);
		pthread_mutex_unlock(&g_g2d_lock);
		dma_free(dst_va); dma_free(src_va);
		if(tmp_va) dma_free(tmp_va);
		snprintf(buf, len, "bench bw: agx_buf_map failed\n");
		return 0;
	}
	p.width = width; p.height = height; p.stride = width;
	p.iters = iters; p.pad0 = p.pad1 = p.pad2 = 0;

	/* Copy/read operate on incompressible pseudo-random data so Apple's
	   memory compression cannot inflate DRAM throughput readings. */
	if(mode == 5) { cpu_fill = 1; work_mode = 1; }
	else if(mode == 6) { cpu_fill = 1; work_mode = 0; }
	else if(mode == 7) { cpu_fill = 1; work_mode = 7; }
	else if(mode == 4) work_mode = 4;
	else work_mode = mode;
	sentinel_rows[0] = 0;
	sentinel_rows[1] = height / 4u;
	sentinel_rows[2] = height / 2u;
	sentinel_rows[3] = height - 1u;
	if(cpu_fill) {
		volatile uint32_t* sp = (volatile uint32_t*)src_va;
		uint64_t st = 0x9e3779b97f4a7c15ULL ^ m4_bench_now_ns() ^
				(uint64_t)(uintptr_t)src_va;
		uint32_t words = bytes / 4u;
		volatile uint32_t* tp = tmp_va ? (volatile uint32_t*)tmp_va : NULL;
		uint64_t st2 = st ^ 0xd1b54a32d192ed03ULL;
		for(uint32_t wi = 0; wi < words; wi++) {
			st += 0x9e3779b97f4a7c15ULL;
			uint64_t z = st;
			z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
			z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
			z ^= z >> 31;
			sp[wi] = (uint32_t)(z >> 32);
			if(tp) {
				st2 += 0x9e3779b97f4a7c15ULL;
				uint64_t y = st2;
				y = (y ^ (y >> 30)) * 0xbf58476d1ce4e5b9ULL;
				y = (y ^ (y >> 27)) * 0x94d049bb133111ebULL;
				y ^= y >> 31;
				tp[wi] = (uint32_t)(y >> 32);
			}
		}
		if(mode == 6) {
			for(uint32_t k = 0; k < 4; k++)
				sp[sentinel_rows[k] * width] = sentinel_vals[k];
		}
		__sync_synchronize();
	}
	else if(mode == 0 || mode == 1) {
		struct m4_bench_bw_params f = p;
		f.mode = 3;
		f.iters = 1;
		rc = agx_dispatch(AGX_SHADER_BENCH_BW, &f, sizeof(f), width, height, 1);
		if(rc == AGX_OK && mode == 0) {
			volatile uint32_t* sp = (volatile uint32_t*)src_va;
			for(uint32_t k = 0; k < 4; k++)
				sp[sentinel_rows[k] * width] = sentinel_vals[k];
			__sync_synchronize();
		}
		if(rc == AGX_OK && mode == 1)
			__sync_synchronize();
	}
	p.mode = work_mode;

	if(rc == AGX_OK)
		rc = agx_dispatch(AGX_SHADER_BENCH_BW, &p, sizeof(p), width, height, 1);
	for(rep = 0; rc == AGX_OK && rep < reps; rep++) {
		uint64_t t0 = m4_bench_now_ns();
		uint64_t t1, dt;
		rc = agx_dispatch(AGX_SHADER_BENCH_BW, &p, sizeof(p), width, height, 1);
		t1 = m4_bench_now_ns();
		if(rc != AGX_OK)
			break;
		dt = t1 - t0;
		sum_ns += dt;
		if(dt < min_ns) min_ns = dt;
	}
	if((mode == 0 || mode == 6) && rc == AGX_OK) {
		volatile uint32_t* dp = (volatile uint32_t*)dst_va;
		chk = 1;
		for(uint32_t k = 0; k < 4; k++)
			if(dp[sentinel_rows[k] * width] != sentinel_vals[k])
				chk = 0;
	}
	else if((mode == 1 || mode == 5) && rc == AGX_OK) {
		volatile uint32_t* dp = (volatile uint32_t*)dst_va;
		volatile uint32_t* sp = (volatile uint32_t*)src_va;
		uint32_t total_words = width * height;
		uint32_t mask = total_words - 1u;
		uint32_t step4 = width * 8u;
		uint32_t tests[4][2] = {
			{0, 0}, {width - 1u, height - 1u},
			{width / 2u, height / 3u}, {width - 1u, 0}
		};
		chk = 1;
		__sync_synchronize();
		for(uint32_t t = 0; t < 4; t++) {
			uint32_t ix = tests[t][0], iy = tests[t][1];
			uint32_t idx = iy * width + ix;
			uint32_t exp = 0;
			for(uint32_t it = 0; it < iters; it++) {
				exp ^= sp[idx];
				idx = (idx + step4) & mask;
			}
			if(dp[iy * width + ix] != exp)
				chk = 0;
		}
	}
	else if(mode == 7 && rc == AGX_OK) {
		volatile uint32_t* dp = (volatile uint32_t*)dst_va;
		volatile uint32_t* sp = (volatile uint32_t*)src_va;
		volatile uint32_t* tp = (volatile uint32_t*)tmp_va;
		uint32_t mask = width * height - 1u;
		uint32_t step4 = width * 8u;
		uint32_t tests[4][2] = {
			{0, 0}, {width - 1u, height - 1u},
			{width / 2u, height / 3u}, {width - 1u, 0}
		};
		chk = 1;
		__sync_synchronize();
		for(uint32_t t = 0; t < 4; t++) {
			uint32_t ix = tests[t][0], iy = tests[t][1];
			uint32_t idx = iy * width + ix;
			uint32_t exp = 0;
			for(uint32_t it = 0; it < iters; it++) {
				exp ^= sp[idx] ^ tp[idx];
				idx = (idx + step4) & mask;
			}
			if(dp[iy * width + ix] != exp)
				chk = 0;
		}
	}
	uint32_t w0 = ((volatile uint32_t*)src_va)[0];
	agx_buf_unmap(AGX_BUF_DST);
	agx_buf_unmap(AGX_BUF_SRC);
	if(mode == 7) agx_buf_unmap(AGX_BUF_TMP);
	pthread_mutex_unlock(&g_g2d_lock);
	dma_free(dst_va); dma_free(src_va);
	if(tmp_va) dma_free(tmp_va);

	if(rc != AGX_OK || min_ns == 0) {
		snprintf(buf, len, "bench bw: agx rc=%d\n", rc);
		return 0;
	}
	{
		double traffic = (double)bytes * (double)iters *
				((mode == 0 || mode == 6 || mode == 7) ? 2.0 : 1.0);
		double gbs = traffic / (double)min_ns;
		snprintf(buf, len,
				"bench bw %uMB mode=%s iters=%u reps=%u avg=%lluus best=%lluus gbs=%.1f chk=%s w0=%08x\n",
				(unsigned)mb, mode_name, (unsigned)iters, (unsigned)reps,
				(unsigned long long)(sum_ns / reps / 1000u),
				(unsigned long long)(min_ns / 1000u), gbs,
				chk < 0 ? "-" : (chk ? "ok" : "bad"),
				(unsigned)w0);
	}
	return 0;
}

#define M4_PMP_REPORT_VA 0x58800000ULL
#define M4_PMP_EVENT_VA  0x58840000ULL
#define M4_PMP_VOTE_VA   0x58880000ULL
#define M4_PMP_REPORT_PHYS 0x3803c0000ULL
#define M4_PMP_EVENT_PHYS  0x3828ac000ULL
#define M4_PMP_VOTE_PHYS   0x382804000ULL

static volatile uint8_t* g_pmp_report;
static volatile uint8_t* g_pmp_event;
static volatile uint8_t* g_pmp_vote;
static int g_pmp_mapped;
static int g_pmp_init_done;

static uint32_t m4_pmp_r32(volatile uint8_t* b, uint32_t off) {
	return *(volatile uint32_t*)(b + off);
}
static void m4_pmp_w32(volatile uint8_t* b, uint32_t off, uint32_t v) {
	*(volatile uint32_t*)(b + off) = v;
	__sync_synchronize();
}
static uint64_t m4_pmp_r64(volatile uint8_t* b, uint32_t off) {
	return *(volatile uint64_t*)(b + off);
}
static void m4_pmp_w64(volatile uint8_t* b, uint32_t off, uint64_t v) {
	*(volatile uint64_t*)(b + off) = v;
	__sync_synchronize();
}
static int m4_pmp_map(void) {
	if(g_pmp_mapped) return 0;
	if(syscall3(SYS_MEM_MAP, (ewokos_addr_t)M4_PMP_REPORT_VA,
			(ewokos_addr_t)M4_PMP_REPORT_PHYS, 0x20000) != (ewokos_addr_t)M4_PMP_REPORT_VA ||
		syscall3(SYS_MEM_MAP, (ewokos_addr_t)M4_PMP_EVENT_VA,
			(ewokos_addr_t)M4_PMP_EVENT_PHYS, 0x4000) != (ewokos_addr_t)M4_PMP_EVENT_VA ||
		syscall3(SYS_MEM_MAP, (ewokos_addr_t)M4_PMP_VOTE_VA,
			(ewokos_addr_t)M4_PMP_VOTE_PHYS, 0x4000) != (ewokos_addr_t)M4_PMP_VOTE_VA)
		return -1;
	g_pmp_report = (volatile uint8_t*)(uintptr_t)M4_PMP_REPORT_VA;
	g_pmp_event = (volatile uint8_t*)(uintptr_t)M4_PMP_EVENT_VA;
	g_pmp_vote = (volatile uint8_t*)(uintptr_t)M4_PMP_VOTE_VA;
	g_pmp_mapped = 1;
	return 0;
}

static int m4_pmp_init(void) {
	if(g_pmp_init_done) return 0;
	if(m4_pmp_map() != 0) return -1;
	uint64_t status = m4_pmp_r64(g_pmp_report, 0x10);
	if((status & 1u) == 0) return -2;
	uint64_t tgt = m4_pmp_r64(g_pmp_report, 0x1880);
	uint64_t act = m4_pmp_r64(g_pmp_report, 0x1900);
	/* Assert the GPU report domain (pmp-agx, id 4) if not already requested. */
	if((tgt & (1ULL << 4)) == 0) {
		tgt |= (1ULL << 4);
		m4_pmp_w64(g_pmp_report, 0x10c40, tgt);
	}
	/* Event config: enable DCS/SoC request enables (+0/+4/+8) around handshake. */
	uint32_t ev20 = m4_pmp_r32(g_pmp_event, 0x20);
	m4_pmp_w32(g_pmp_event, 0x20, ev20 | 4u);
	tgt |= (1ULL << 12);
	m4_pmp_w64(g_pmp_report, 0x10c40, tgt);
	for(int i = 0; i < 50; i++) {
		act = m4_pmp_r64(g_pmp_report, 0x1900);
		if(act & (1ULL << 12)) break;
		usleep(1000);
	}
	for(int off = 0; off <= 8; off += 4)
		m4_pmp_w32(g_pmp_event, (uint32_t)off, m4_pmp_r32(g_pmp_event, (uint32_t)off) | 4u);
	tgt &= ~(1ULL << 18);
	m4_pmp_w64(g_pmp_report, 0x10c40, tgt);
	for(int i = 0; i < 50; i++) {
		act = m4_pmp_r64(g_pmp_report, 0x1900);
		if((act & (1ULL << 18)) == 0) break;
		usleep(1000);
	}
	m4_pmp_w32(g_pmp_event, 0x20, m4_pmp_r32(g_pmp_event, 0x20) & ~4u);
	/* Vote setup: clear vote and enable event channel bits 1. */
	m4_pmp_w32(g_pmp_vote, 0, 0);
	for(int off = 0; off < 8; off += 4)
		m4_pmp_w32(g_pmp_event, (uint32_t)off, m4_pmp_r32(g_pmp_event, (uint32_t)off) | 2u);
	g_pmp_init_done = 1;
	return 0;
}

static int32_t m4_pmp_cmd(int argc, char** argv, char* buf, uint32_t len) {
	const char* sub = (argc > 2 && argv[2] != NULL) ? argv[2] : "status";
	if(m4_pmp_map() != 0) {
		snprintf(buf, len, "pmp: map failed\n");
		return 0;
	}
	if(strcmp(sub, "init") == 0) {
		int r = m4_pmp_init();
		if(r == -2) {
			snprintf(buf, len, "pmp: not ready status=%llx\n",
					(unsigned long long)m4_pmp_r64(g_pmp_report, 0x10));
			return 0;
		}
	}
	if(strcmp(sub, "on") == 0) {
		int r = m4_pmp_init();
		if(r != 0) {
			snprintf(buf, len, "pmp on: not ready status=%llx\n",
					(unsigned long long)m4_pmp_r64(g_pmp_report, 0x10));
			return 0;
		}
		m4_pmp_w32(g_pmp_vote, 0, 0x35u);
	}
	else if(strcmp(sub, "off") == 0) {
		m4_pmp_w32(g_pmp_vote, 0, 0u);
	}
	uint64_t status = m4_pmp_r64(g_pmp_report, 0x10);
	uint64_t tgt = m4_pmp_r64(g_pmp_report, 0x1880);
	uint64_t act = m4_pmp_r64(g_pmp_report, 0x1900);
	uint32_t vote = m4_pmp_r32(g_pmp_vote, 0);
	uint32_t ev0 = m4_pmp_r32(g_pmp_event, 0);
	uint32_t ev1 = m4_pmp_r32(g_pmp_event, 4);
	uint32_t ev2 = m4_pmp_r32(g_pmp_event, 8);
	uint32_t ev20 = m4_pmp_r32(g_pmp_event, 0x20);
	snprintf(buf, len,
			"pmp %s rd=%d status=%llx tgt=%llx act=%llx vote=%x ev=%x/%x/%x/%x\n",
			sub, g_pmp_init_done, (unsigned long long)status,
			(unsigned long long)tgt, (unsigned long long)act,
			(unsigned)vote, (unsigned)ev0, (unsigned)ev1,
			(unsigned)ev2, (unsigned)ev20);
	return 0;
}


struct m4_kllm_q4k_params {
	int32_t p3;
	int32_t p4;
	uint32_t gdimx, gdimy, gdimz;
	uint32_t bdimx, bdimy, bdimz;
	uint32_t null_mask;
};

static float m4_half_to_f32(uint16_t h) {
	uint32_t s = (uint32_t)(h >> 15) << 31;
	uint32_t e = (uint32_t)(h >> 10) & 0x1fu;
	uint32_t m = (uint32_t)h & 0x3ffu;
	uint32_t bits;
	if(e == 0) {
		if(m == 0) bits = s;
		else {
			int exp = -1;
			uint32_t mm = m;
			do { exp++; mm <<= 1; } while((mm & 0x400u) == 0);
			bits = s | ((uint32_t)(127 - 15 - exp) << 23) | ((mm & 0x3ffu) << 13);
		}
	} else if(e == 0x1fu) {
		bits = s | 0x7f800000u | (m << 13);
	} else {
		bits = s | ((e + 127u - 15u) << 23) | (m << 13);
	}
	float f;
	memcpy(&f, &bits, sizeof(f));
	return f;
}

static float m4_q4k_ref_dot(const uint8_t* row, const float* x, uint32_t nb) {
	float acc = 0.0f;
	for(uint32_t b = 0; b < nb; b++) {
		const uint8_t* blk = row + (size_t)b * 144u;
		const float d = m4_half_to_f32((uint16_t)(blk[0] | (blk[1] << 8)));
		const float dmin = m4_half_to_f32((uint16_t)(blk[2] | (blk[3] << 8)));
		uint32_t a, bb, c;
		memcpy(&a, blk + 4, 4);
		memcpy(&bb, blk + 8, 4);
		memcpy(&c, blk + 12, 4);
		uint8_t sc[8], mn[8];
		for(int i = 0; i < 4; i++) {
			sc[i] = (uint8_t)((a >> (8 * i)) & 0x3fu);
			mn[i] = (uint8_t)((bb >> (8 * i)) & 0x3fu);
			sc[4 + i] = (uint8_t)(((c >> (8 * i)) & 0x0fu) |
					(((a >> (8 * i + 6)) & 0x03u) << 4));
			mn[4 + i] = (uint8_t)(((c >> (8 * i + 4)) & 0x0fu) |
					(((bb >> (8 * i + 6)) & 0x03u) << 4));
		}
		const float* xb = x + (size_t)b * 256u;
		const uint8_t* q = blk + 16;
		for(int p = 0; p < 4; p++) {
			const float ds0 = d * (float)sc[2 * p];
			const float mm0 = dmin * (float)mn[2 * p];
			const float ds1 = d * (float)sc[2 * p + 1];
			const float mm1 = dmin * (float)mn[2 * p + 1];
			for(int l = 0; l < 32; l++) {
				const uint8_t qb = q[p * 32 + l];
				const float w0 = ds0 * (float)(qb & 0x0fu) - mm0;
				const float w1 = ds1 * (float)(qb >> 4) - mm1;
				acc += w0 * xb[64 * p + l] + w1 * xb[64 * p + 32 + l];
			}
		}
	}
	return acc;
}


static float m4_q6k_ref_dot(const uint8_t* row, const float* x, uint32_t nb, uint32_t stride) {
	float acc = 0.0f;
	for(uint32_t b = 0; b < nb; b++) {
		const uint8_t* blk = row + (size_t)b * stride;
		const float d = m4_half_to_f32((uint16_t)(blk[208] | (blk[209] << 8)));
		const float* xb = x + (size_t)b * 256u;
		const uint8_t* ql = blk;
		const uint8_t* qh = blk + 128;
		const int8_t* sc = (const int8_t*)(blk + 192);
		for(int n0 = 0; n0 < 256; n0 += 128) {
			for(int l = 0; l < 32; l++) {
				const int is = l / 16;
				const int q1 = (int)((ql[l] & 0x0fu) | (((qh[l] >> 0) & 3) << 4)) - 32;
				const int q2 = (int)((ql[l + 32] & 0x0fu) | (((qh[l] >> 2) & 3) << 4)) - 32;
				const int q3 = (int)((ql[l] >> 4) | (((qh[l] >> 4) & 3) << 4)) - 32;
				const int q4 = (int)((ql[l + 32] >> 4) | (((qh[l] >> 6) & 3) << 4)) - 32;
				acc += d * (float)sc[is + 0] * (float)q1 * xb[n0 + l];
				acc += d * (float)sc[is + 2] * (float)q2 * xb[n0 + l + 32];
				acc += d * (float)sc[is + 4] * (float)q3 * xb[n0 + l + 64];
				acc += d * (float)sc[is + 6] * (float)q4 * xb[n0 + l + 96];
			}
			ql += 64; qh += 32; sc += 8;
		}
	}
	return acc;
}
static int32_t m4_bench_kllm(int argc, char** argv, char* buf, uint32_t len) {
	const char* sub = (argc > 2 && argv[2] != NULL) ? argv[2] : "q4k";
	uint32_t rows = (argc > 3) ? (uint32_t)strtoul(argv[3], NULL, 0) : 1024;
	uint32_t cols = (argc > 4) ? (uint32_t)strtoul(argv[4], NULL, 0) : 2048;
	uint32_t reps = (argc > 5) ? (uint32_t)strtoul(argv[5], NULL, 0) : 1;
	int is_q6 = (strcmp(sub, "q6k") == 0);
	int is_w4 = (strcmp(sub, "q6w4") == 0);
	int is_t4 = (strcmp(sub, "q6t4") == 0);
	int is_r2 = (strcmp(sub, "q4k2") == 0);
	int is_r4 = (strcmp(sub, "q4k4") == 0);
	int is_s2 = (strcmp(sub, "q4s2") == 0);
	if(!is_q6 && !is_w4 && !is_t4 && !is_r2 && !is_r4 && !is_s2 &&
			strcmp(sub, "q4k") != 0)
		return -1;
	if(rows == 0 || cols == 0 || (cols & 255u) != 0 || reps == 0)
		return -1;
	if(((is_r2 || is_s2) && (rows & 1u)) || (is_r4 && (rows & 3u)) ||
			((is_w4 || is_t4) && (rows & 3u)))
		return -1;
	uint32_t nb = cols / 256u;
	uint32_t blk_bytes = (is_w4 || is_t4) ? 212u : (is_q6 ? 210u : 144u);
	uint64_t w_bytes = (uint64_t)rows * nb * blk_bytes;
	uint64_t x_bytes = (uint64_t)cols * 4u;
	uint64_t y_bytes = (uint64_t)rows * 4u;
	if(w_bytes == 0 || w_bytes > 0x4000000ULL || y_bytes > 0x4000000ULL)
		return -1;
	uint32_t gdimx = (rows + 3u) / 4u;
	uint32_t shader = is_q6 ? AGX_SHADER_KLLM_Q6K : AGX_SHADER_KLLM_Q4K;
	if(is_r2) { gdimx = (rows + 7u) / 8u; shader = AGX_SHADER_KLLM_Q4K_R2; }
	if(is_r4) { gdimx = (rows + 15u) / 16u; shader = AGX_SHADER_KLLM_Q4K_R4; }
	if(is_w4) { gdimx = (rows + 15u) / 16u; shader = AGX_SHADER_KLLM_Q6K_W4; }
	if(is_t4) { gdimx = (rows + 15u) / 16u; shader = AGX_SHADER_KLLM_Q6K_T4; }
	if(is_s2) { gdimx = (rows + 7u) / 8u; shader = AGX_SHADER_KLLM_Q4K_S2; }
	ewokos_addr_t w_va = dma_alloc((uint32_t)w_bytes);
	ewokos_addr_t x_va = dma_alloc((uint32_t)x_bytes);
	ewokos_addr_t y_va = dma_alloc((uint32_t)y_bytes);
	ewokos_addr_t p_va = dma_alloc(0x1000u);
	if(!w_va || !x_va || !y_va || !p_va) {
		snprintf(buf, len, "bench kllm q4k: dma_alloc failed\n");
		return 0;
	}
	uint8_t* w = (uint8_t*)(uintptr_t)w_va;
	float* x = (float*)(uintptr_t)x_va;
	float* y = (float*)(uintptr_t)y_va;
	/* deterministic pseudo-random Q4_K blocks: d=0.25, dmin=0.125 */
	uint32_t st = 0x12345678u;
	if(is_t4) {
		uint32_t wtmp[4][53];
		for(uint32_t rg = 0; rg < rows / 4u; rg++) {
			for(uint32_t b = 0; b < nb; b++) {
				for(uint32_t rr = 0; rr < 4u; rr++) {
					uint8_t* blk = (uint8_t*)wtmp[rr];
					for(int i = 0; i < 192; i++) {
						st = st * 1664525u + 1013904223u;
						blk[i] = (uint8_t)(st >> 24);
					}
					for(int i = 192; i < 208; i++) {
						st = st * 1664525u + 1013904223u;
						blk[i] = (uint8_t)((st >> 24) & 0x1fu);
					}
					blk[208] = 0x00; blk[209] = 0x34;
					blk[210] = 0; blk[211] = 0;
				}
				uint32_t* dst = (uint32_t*)(w + ((size_t)rg * nb + b) * 212u * 4u);
				for(uint32_t j = 0; j < 53u; j++)
					for(uint32_t rr = 0; rr < 4u; rr++)
						dst[j * 4u + rr] = wtmp[rr][j];
			}
		}
	} else
	for(uint32_t r = 0; r < rows; r++) {
		uint8_t* row = w + (size_t)r * nb * blk_bytes;
		for(uint32_t b = 0; b < nb; b++) {
			uint8_t* blk = row + (size_t)b * blk_bytes;
			if(is_q6 || is_w4) {
				for(int i = 0; i < 192; i++) {
					st = st * 1664525u + 1013904223u;
					blk[i] = (uint8_t)(st >> 24);
				}
				for(int i = 192; i < 208; i++) {
					st = st * 1664525u + 1013904223u;
					blk[i] = (uint8_t)((st >> 24) & 0x1fu);
				}
				blk[208] = 0x00; blk[209] = 0x34; /* half 0.25 */
			} else {
				blk[0] = 0x00; blk[1] = 0x34; /* half 0.25 */
				blk[2] = 0x00; blk[3] = 0x30; /* half 0.125 */
				for(int i = 4; i < 16; i++) {
					st = st * 1664525u + 1013904223u;
					blk[i] = (uint8_t)(st >> 24);
				}
				for(int i = 16; i < 144; i++) {
					st = st * 1664525u + 1013904223u;
					blk[i] = (uint8_t)(st >> 24);
				}
			}
		}
	}
	for(uint32_t i = 0; i < cols; i++) {
		st = st * 1664525u + 1013904223u;
		x[i] = ((float)(int32_t)(st >> 8) / 16777216.0f) - 0.5f;
	}
	for(uint32_t i = 0; i < rows; i++)
		y[i] = 1234.5f;
	struct m4_kllm_q4k_params p;
	memset(&p, 0, sizeof(p));
	p.p3 = (int32_t)rows;
	p.p4 = (int32_t)cols;
	p.gdimx = gdimx; p.gdimy = 1; p.gdimz = 1;
	p.bdimx = 128; p.bdimy = 1; p.bdimz = 1;
	p.null_mask = 0;
	/* flush cacheable CPU writes if any; dma_alloc is uncached */
	__sync_synchronize();
	int rc = AGX_OK;
	uint64_t sum_ns = 0, min_ns = ~0ULL;
	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		dma_free(w_va); dma_free(x_va); dma_free(y_va); dma_free(p_va);
		snprintf(buf, len, "bench kllm q4k: AGX unavailable\n");
		return 0;
	}
	ewokos_addr_t w_phy = dma_phy_addr(w_va);
	ewokos_addr_t x_phy = dma_phy_addr(x_va);
	ewokos_addr_t y_phy = dma_phy_addr(y_va);
	ewokos_addr_t p_phy = dma_phy_addr(p_va);
	memcpy((void*)(uintptr_t)p_va, &p, sizeof(p));
	int wb = agx_buf_map(AGX_BUF_VOUT, w_phy, (uint32_t)w_bytes, 0);
	int xb = agx_buf_map(AGX_BUF_POS, x_phy, (uint32_t)x_bytes, 0);
	int yb = agx_buf_map(AGX_BUF_ATTR2, y_phy, (uint32_t)y_bytes, 1);
	int pb = agx_buf_map(AGX_BUF_UNIFORM_X, p_phy, 0x1000u, 1);
	if(wb != 0 || xb != 0 || yb != 0 || pb != 0) {
		agx_buf_unmap(AGX_BUF_VOUT);
		agx_buf_unmap(AGX_BUF_POS);
		agx_buf_unmap(AGX_BUF_ATTR2);
		agx_buf_unmap(AGX_BUF_UNIFORM_X);
		pthread_mutex_unlock(&g_g2d_lock);
		dma_free(w_va); dma_free(x_va); dma_free(y_va); dma_free(p_va);
		snprintf(buf, len, "bench kllm q4k: map failed wb=%d xb=%d yb=%d pb=%d\n",
				wb, xb, yb, pb);
		return 0;
	}
	for(uint32_t rep = 0; rep < reps && rc == AGX_OK; rep++) {
		uint64_t t0 = m4_bench_now_ns();
		rc = agx_dispatch(shader, NULL, 0, gdimx * 128u, 1, 1);
		uint64_t t1 = m4_bench_now_ns();
		if(rc != AGX_OK) break;
		sum_ns += t1 - t0;
		if(t1 - t0 < min_ns) min_ns = t1 - t0;
	}
	agx_buf_unmap(AGX_BUF_VOUT);
	agx_buf_unmap(AGX_BUF_POS);
	agx_buf_unmap(AGX_BUF_ATTR2);
	agx_buf_unmap(AGX_BUF_UNIFORM_X);
	pthread_mutex_unlock(&g_g2d_lock);
	float maxdiff = 0.0f, ref0 = 0.0f, got0 = 0.0f;
	uint32_t check = rows < 64 ? rows : 64;
	for(uint32_t r = 0; r < check; r++) {
		float ref;
		if(is_t4) {
			uint8_t* rb = (uint8_t*)malloc((size_t)nb * 212u);
			uint32_t rg = r >> 2u, rr = r & 3u;
			for(uint32_t b = 0; b < nb; b++) {
				const uint8_t* src = w + ((size_t)rg * nb + b) * 212u * 4u;
				for(uint32_t j = 0; j < 53u; j++) {
					uint32_t v;
					memcpy(&v, src + (j * 4u + rr) * 4u, 4);
					memcpy(rb + (size_t)b * 212u + j * 4u, &v, 4);
				}
			}
			ref = m4_q6k_ref_dot(rb, x, nb, 212u);
			free(rb);
		} else if(is_q6 || is_w4) {
			ref = m4_q6k_ref_dot(w + (size_t)r * nb * blk_bytes, x, nb, blk_bytes);
		} else {
			ref = m4_q4k_ref_dot(w + (size_t)r * nb * blk_bytes, x, nb);
		}
		float d = y[r] - ref;
		if(d < 0) d = -d;
		if(r == 0) { ref0 = ref; got0 = y[r]; }
		if(d > maxdiff) maxdiff = d;
	}
	float last = y[rows - 1];
	last = last; /* keep value visible */
	dma_free(w_va); dma_free(x_va); dma_free(y_va); dma_free(p_va);
	if(rc != AGX_OK) {
		snprintf(buf, len, "bench kllm %s: agx rc=%d\n", sub, rc);
		return 0;
	}
	double ms = (double)min_ns / 1e6;
	double gbs = ms > 0.0 ? (double)w_bytes / (ms * 1e6) : 0.0;
	snprintf(buf, len,
			"bench kllm %s %ux%u reps=%u min=%.3fms avg=%.3fms gbs=%.1f maxdiff=%.6f y0=%.5f ref0=%.5f %s\n",
			sub, (unsigned)rows, (unsigned)cols, (unsigned)reps,
			ms, (double)sum_ns / (double)reps / 1e6, gbs, maxdiff,
			got0, ref0,
			maxdiff < 0.02f * (((ref0 < 0 ? -ref0 : ref0) + 1.0f)) ? "PASS" : "FAIL");
	return 0;
}



int32_t bsp_g2d_kllm_map(uint64_t gpu_va, uint64_t phy, uint32_t bytes) {
	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	int rc = agx_kllm_map(gpu_va, phy, bytes);
	pthread_mutex_unlock(&g_g2d_lock);
	return rc == AGX_OK ? G2D_OK : G2D_ERR_FAILED;
}

int32_t bsp_g2d_kllm_submit(const void* cmd, uint32_t bytes) {
	if(cmd == NULL || bytes < sizeof(g2d_kllm_cmd_hdr_t))
		return G2D_ERR_FAILED;
	const uint8_t* base = (const uint8_t*)cmd;
	g2d_kllm_cmd_hdr_t hdr;
	memcpy(&hdr, base, sizeof(hdr));
	if(hdr.magic != G2D_KLLM_CMD_MAGIC || hdr.count == 0 || hdr.count > 195 ||
			hdr.total_bytes > bytes ||
			sizeof(hdr) + (size_t)hdr.count * sizeof(g2d_kllm_job_t) > hdr.total_bytes)
		return G2D_ERR_FAILED;
	static struct agx_kjob jobs[195];
	memset(jobs, 0, sizeof(jobs[0]) * hdr.count);
	for(uint32_t i = 0; i < hdr.count; i++) {
		g2d_kllm_job_t j;
		memcpy(&j, base + sizeof(hdr) + (size_t)i * sizeof(j),
				sizeof(j));
		if(j.params_size > 256u || j.params_off > hdr.total_bytes ||
				j.params_size > hdr.total_bytes - j.params_off)
			return G2D_ERR_FAILED;
		jobs[i].shader_id = (int)j.shader_id;
		jobs[i].gx = j.gx; jobs[i].gy = j.gy; jobs[i].gz = j.gz;
		jobs[i].params = base + j.params_off;
		jobs[i].params_size = j.params_size;
		for(int b = 0; b < 8; b++)
			jobs[i].res_va[b] = j.res_va[b];
	}
	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	int rc = agx_dispatch_kllm(jobs, hdr.count);
	pthread_mutex_unlock(&g_g2d_lock);
	if(rc == AGX_OK)
		return G2D_OK;
	return rc == AGX_ERR_TIMEOUT ? G2D_ERR_TIMEOUT : G2D_ERR_FAILED;
}

/* kuda m4k dynamic shader registration: the client's dma command buffer
   carries the ABI header plus main/launch blobs; agx_shader_register copies
   them into free code slots (the caller's buffer need not stay alive). */
int32_t bsp_g2d_kllm_register(const void* cmd, uint32_t bytes, int32_t* shader_id) {
	if(cmd == NULL || shader_id == NULL || bytes < sizeof(g2d_kllm_reg_cmd_t))
		return G2D_ERR_FAILED;
	const uint8_t* base = (const uint8_t*)cmd;
	g2d_kllm_reg_cmd_t reg;
	memcpy(&reg, base, sizeof(reg));
	if(reg.magic != G2D_KLLM_REG_CMD_MAGIC || reg.total_bytes > bytes ||
			reg.main_size == 0 || reg.launch_size == 0 ||
			reg.code_entry == 0 || reg.code_entry >= reg.main_size ||
			reg.launch_size > 256u ||
			reg.resource_count == 0 || reg.resource_count > 7u ||
			(reg.main_off & 7u) != 0 || (reg.launch_off & 7u) != 0 ||
			reg.main_off > reg.total_bytes ||
			reg.main_size > reg.total_bytes - reg.main_off ||
			reg.launch_off > reg.total_bytes ||
			reg.launch_size > reg.total_bytes - reg.launch_off ||
			reg.name[sizeof(reg.name) - 1] != '\0')
		return G2D_ERR_FAILED;
	if(reg.local[0] == 0 || reg.local[1] == 0 || reg.local[2] == 0 ||
			(uint32_t)reg.local[0] * reg.local[1] * reg.local[2] > 1024u)
		return G2D_ERR_FAILED;
	struct agx_compute_shader cs;
	memset(&cs, 0, sizeof(cs));
	cs.name = reg.name;
	cs.main = base + reg.main_off;
	cs.main_size = reg.main_size;
	cs.launch = base + reg.launch_off;
	cs.launch_size = reg.launch_size;
	cs.code_entry = reg.code_entry;
	cs.local[0] = reg.local[0];
	cs.local[1] = reg.local[1];
	cs.local[2] = reg.local[2];
	cs.resource_count = reg.resource_count;
	memcpy(cs.resource_binding, reg.resource_binding, reg.resource_count);
	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	int id = agx_shader_register(&cs);
	pthread_mutex_unlock(&g_g2d_lock);
	if(id < 0) {
		slog("m4 g2d: kllm register %s failed (code region full?)\n", reg.name);
		return G2D_ERR_FAILED;
	}
	*shader_id = id;
	return G2D_OK;
}


static int32_t m4_bench_kllm_unit(int argc, char** argv, char* buf, uint32_t len) {
	(void)argc; (void)argv;
	ewokos_addr_t va = dma_alloc(0x10000u);
	if(!va) { snprintf(buf, len, "unit: dma_alloc failed\n"); return 0; }
	float* mem = (float*)(uintptr_t)va;
	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		dma_free(va);
		snprintf(buf, len, "unit: AGX unavailable\n");
		return 0;
	}
	int mb = agx_buf_map(AGX_BUF_VOUT, dma_phy_addr(va), 0x10000u, 1);
	if(mb != 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		dma_free(va);
		snprintf(buf, len, "unit: map failed %d\n", mb);
		return 0;
	}
	const uint64_t base_va = 0x3030000000ULL;
	struct agx_kjob job;
	int rc = AGX_OK;
	float maxerr = 0.0f;
	float er[5] = {0,0,0,0,0};
	int pass = 1;

	/* rmsnorm_add: n=64, add_en=1 */
	float rx[64], ra[64], rg[64];
	for(int i=0;i<64;i++) { rx[i]=0.01f*(i-30); ra[i]=0.02f*(i-10); rg[i]=0.5f+0.01f*i; mem[i]=rx[i]; mem[64+i]=ra[i]; mem[128+i]=rg[i]; }
	struct { uint32_t n; float eps; uint32_t add_en,ox,oa,og,oo,pad; } np =
		{64, 1e-5f, 1, 0, 64, 128, 192, 0};
	memset(&job,0,sizeof(job));
	job.shader_id = AGX_SHADER_KLLM_RMSNORM_ADD; job.gx=1; job.gy=1; job.gz=1;
	job.params=&np; job.params_size=sizeof(np); job.res_va[0]=base_va;
	rc = agx_dispatch_kllm(&job,1);
	if(rc != AGX_OK) { pass=0; goto done; }
	{
		double ss=0; for(int i=0;i<64;i++){ double x=(double)rx[i]+(double)ra[i]; ss+=x*x; }
		double inv=1.0/sqrt(ss/64.0+1e-5);
		for(int i=0;i<64;i++){ double x=(double)rx[i]+(double)ra[i]; double ref=x*inv*(double)rg[i]; float e=fabsf(mem[192+i]-(float)ref); if(e>er[0])er[0]=e; float xe=fabsf(mem[i]-(float)x); if(xe>er[0])er[0]=xe; }
	}

	/* silu_mul: n=64 at g=0,u=64,o=128 */
	for(int i=0;i<64;i++){ mem[i]=0.1f*(i-32); mem[64+i]=0.5f+0.01f*i; }
	struct { uint32_t n,og,ou,oo; } sp = {64,0,64,128};
	memset(&job,0,sizeof(job));
	job.shader_id=AGX_SHADER_KLLM_SILU_MUL; job.gx=1;job.gy=1;job.gz=1;
	job.params=&sp; job.params_size=sizeof(sp); job.res_va[0]=base_va;
	rc=agx_dispatch_kllm(&job,1); if(rc!=AGX_OK){pass=0;goto done;}
	for(int i=0;i<64;i++){ double gx=0.1*(i-32),u=0.5+0.01*i; double ref=gx/(1.0+exp(-gx))*u; float e=fabsf(mem[128+i]-(float)ref); if(e>er[1])er[1]=e; }

	/* rope64: q 2x64, k 1x64, table at 512 */
	for(int i=0;i<128;i++) mem[i]=0.01f*(i-60);
	for(int i=0;i<64;i++) mem[256+i]=0.02f*(i-30);
	float ctab[32], stab[32];
	for(int j=0;j<32;j++){ double ang=0.1*j; ctab[j]=(float)cos(ang); stab[j]=(float)sin(ang); mem[512+j]=ctab[j]; mem[512+32+j]=stab[j]; }
	struct { uint32_t pos,nq,nk,oq,ok,of; } rp={0,2,1,0,256,512};
	memset(&job,0,sizeof(job)); job.shader_id=AGX_SHADER_KLLM_ROPE64; job.gx=10;job.gy=1;job.gz=1;
	job.params=&rp; job.params_size=sizeof(rp); job.res_va[0]=base_va;
	/* recompute q/k references after dispatch using originals */
	float qref[128], kref[64];
	for(int i=0;i<128;i++) qref[i]=0.01f*(i-60);
	for(int i=0;i<64;i++) kref[i]=0.02f*(i-30);
	for(int r=0;r<2;r++) for(int j=0;j<32;j++){ int idx=r*64+2*j; float x0=qref[idx],x1=qref[idx+1]; qref[idx]=x0*ctab[j]-x1*stab[j]; qref[idx+1]=x0*stab[j]+x1*ctab[j]; }
	for(int j=0;j<32;j++){ int idx=2*j; float x0=kref[idx],x1=kref[idx+1]; kref[idx]=x0*ctab[j]-x1*stab[j]; kref[idx+1]=x0*stab[j]+x1*ctab[j]; }
	rc=agx_dispatch_kllm(&job,1); if(rc!=AGX_OK){pass=0;goto done;}
	for(int i=0;i<128;i++){ float e=fabsf(mem[i]-qref[i]); if(e>er[2])er[2]=e; }
	for(int i=0;i<64;i++){ float e=fabsf(mem[256+i]-kref[i]); if(e>er[2])er[2]=e; }

	/* attention gqa: 4 heads, 2 kv heads, hd64, kv_dim128, pos=2 */
	for(int i=0;i<4*64;i++) mem[i]=0.02f*(i-100);
	for(int i=0;i<3*128;i++) mem[256+i]=0.01f*(i-90);
	for(int i=0;i<3*128;i++) mem[640+i]=0.015f*(i-40);
	struct { uint32_t pos,nh,nkv,kvd,oq,ok,ov,oo; float scale,p0,p1,p2; } ap =
		{2,4,2,128,0,256,640,1024,0.125f,0,0,0};
	memset(&job,0,sizeof(job)); job.shader_id=AGX_SHADER_KLLM_ATTN_GQA64; job.gx=1;job.gy=1;job.gz=1;
	job.params=&ap; job.params_size=sizeof(ap); job.res_va[0]=base_va;
	rc=agx_dispatch_kllm(&job,1); if(rc!=AGX_OK){pass=0;goto done;}
	for(int h=0;h<4;h++){
		int kvh=h/(4/2);
		float o0[64]={0}, o1[64]={0}; double m=-1e30,l=0;
		for(int j=0;j<3;j++){
			double d=0; for(int d0=0;d0<64;d0++) d += (double)mem[h*64+d0]*(double)mem[256+j*128+kvh*64+d0];
			double score=d*0.125; double nm=m>score?m:score; double alpha=exp(m-nm), beta=exp(score-nm);
			l=l*alpha+beta;
			for(int d0=0;d0<64;d0++){ double vv=mem[640+j*128+kvh*64+d0]; o0[d0]=(float)(o0[d0]*alpha+beta*vv); }
			m=nm;
		}
		/* o0 accumulation used float array incorrectly initialized; redo properly */
		for(int d0=0;d0<64;d0++){ o0[d0]=0; }
		m=-1e30; l=0;
		for(int j=0;j<3;j++){
			double d=0; for(int d0=0;d0<64;d0++) d += (double)mem[h*64+d0]*(double)mem[256+j*128+kvh*64+d0];
			double score=d*0.125; double nm=m>score?m:score; double alpha=exp(m-nm), beta=exp(score-nm);
			l=l*alpha+beta;
			for(int d0=0;d0<64;d0++){ double vv=mem[640+j*128+kvh*64+d0]; o0[d0]=(float)(o0[d0]*alpha+beta*vv); }
			m=nm;
		}
		for(int d0=0;d0<64;d0++){ float ref=(float)(o0[d0]/l); float e=fabsf(mem[1024+h*64+d0]-ref); if(e>er[3])er[3]=e; }
	}

	/* argmax: n=256, partials at float offsets 2048(v), 2176(idx=uint) */
	for(int i=0;i<256;i++) mem[i]=0.001f*((i*37)%101) - 0.05f;
	mem[173]=1.0f;
	uint32_t expected=173; /* ensure max */
	memset(&job,0,sizeof(job)); job.shader_id=AGX_SHADER_KLLM_ARGMAX; job.gx=1;job.gy=1;job.gz=1;
	struct { uint32_t n,p0,p1,p2; } am={256,0,0,0};
	job.params=&am; job.params_size=sizeof(am);
	job.res_va[0]=base_va; job.res_va[1]=base_va+2048u*4u; job.res_va[2]=base_va+2176u*4u;
	rc=agx_dispatch_kllm(&job,1); if(rc!=AGX_OK){pass=0;goto done;}
	{
		float* pv=(float*)(mem+2048); uint32_t* pi=(uint32_t*)(mem+2176);
		float bv=pv[0]; uint32_t bi=pi[0];
		for(int i=1;i<128;i++) if(pv[i]>bv || (pv[i]==bv && pi[i]<bi)){bv=pv[i];bi=pi[i];}
		if(bi!=expected){ pass=0; er[4]=999.0f; } else er[4]=0.0f;
	}

done:
	agx_buf_unmap(AGX_BUF_VOUT);
	pthread_mutex_unlock(&g_g2d_lock);
	dma_free(va);
	if(rc != AGX_OK) { snprintf(buf, len, "unit: agx rc=%d\n", rc); return 0; }
	for(int i=0;i<5;i++) if(er[i]>maxerr) maxerr=er[i];
	snprintf(buf, len, "kllm unit: rms=%.4f silu=%.4f rope=%.4f attn=%.4f arg=%.1f max=%.4f %s\n",
			er[0],er[1],er[2],er[3],er[4],maxerr,
			(pass && maxerr < 0.02f) ? "PASS" : "FAIL");
	return 0;
}

/* Isolation diagnostic: dispatch the proven reference silu_mul both statically
   (control) and through the dynamic registration path (agx_shader_register).
   Same main/launch bytes, same params/geometry. If static retires but dynamic
   times out, the dynamic machinery is at fault; if both retire, the machinery
   is sound and the tiny-main content is the suspect. */
static int32_t m4_bench_kllm_dyn(int argc, char** argv, char* buf, uint32_t len) {
	(void)argc; (void)argv;
	ewokos_addr_t va = dma_alloc(0x10000u);
	if(!va) { snprintf(buf, len, "dyn: dma_alloc failed\n"); return 0; }
	float* mem = (float*)(uintptr_t)va;
	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		dma_free(va);
		snprintf(buf, len, "dyn: AGX unavailable\n");
		return 0;
	}
	int mb = agx_buf_map(AGX_BUF_VOUT, dma_phy_addr(va), 0x10000u, 1);
	if(mb != 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		dma_free(va);
		snprintf(buf, len, "dyn: map failed %d\n", mb);
		return 0;
	}
	const uint64_t base_va = 0x3030000000ULL;
	struct { uint32_t n,og,ou,oo; } sp = {64,0,64,128};
	struct agx_kjob job;
	float serr = 0.0f, derr = 0.0f;
	int src = AGX_OK, drc = AGX_OK;
	int dyn_id = agx_shader_register_reference(AGX_SHADER_KLLM_SILU_MUL);
	/* static control */
	for(int i=0;i<64;i++){ mem[i]=0.1f*(i-32); mem[64+i]=0.5f+0.01f*i; mem[128+i]=0.0f; }
	memset(&job,0,sizeof(job));
	job.shader_id=AGX_SHADER_KLLM_SILU_MUL; job.gx=1;job.gy=1;job.gz=1;
	job.params=&sp; job.params_size=sizeof(sp); job.res_va[0]=base_va;
	src=agx_dispatch_kllm(&job,1);
	if(src==AGX_OK)
		for(int i=0;i<64;i++){ double gx=0.1*(i-32),u=0.5+0.01*i; double ref=gx/(1.0+exp(-gx))*u; float e=fabsf(mem[128+i]-(float)ref); if(e>serr)serr=e; }
	/* dynamic: same proven bytes, registered through agx_shader_register */
	if(dyn_id >= 0) {
		for(int i=0;i<64;i++){ mem[i]=0.1f*(i-32); mem[64+i]=0.5f+0.01f*i; mem[128+i]=0.0f; }
		memset(&job,0,sizeof(job));
		job.shader_id=dyn_id; job.gx=1;job.gy=1;job.gz=1;
		job.params=&sp; job.params_size=sizeof(sp); job.res_va[0]=base_va;
		drc=agx_dispatch_kllm(&job,1);
		if(drc==AGX_OK)
			for(int i=0;i<64;i++){ double gx=0.1*(i-32),u=0.5+0.01*i; double ref=gx/(1.0+exp(-gx))*u; float e=fabsf(mem[128+i]-(float)ref); if(e>derr)derr=e; }
	}
	agx_buf_unmap(AGX_BUF_VOUT);
	pthread_mutex_unlock(&g_g2d_lock);
	dma_free(va);
	snprintf(buf, len,
		"kllm dyn: id=%d static rc=%d err=%.6f | dynamic rc=%d err=%.6f %s\n",
		dyn_id, src, serr, drc, derr,
		(src==AGX_OK && drc==AGX_OK && serr<0.02f && derr<0.02f) ? "PASS" : "FAIL");
	return 0;
}

static int32_t m4_bench_kllm_batch(int argc, char** argv, char* buf, uint32_t len) {
	/* bench kllm batch <count> <rows> <cols> <reps> */
	uint32_t count = (argc > 3) ? (uint32_t)strtoul(argv[3], NULL, 0) : 16;
	uint32_t rows = (argc > 4) ? (uint32_t)strtoul(argv[4], NULL, 0) : 1024;
	uint32_t cols = (argc > 5) ? (uint32_t)strtoul(argv[5], NULL, 0) : 2048;
	uint32_t reps = (argc > 6) ? (uint32_t)strtoul(argv[6], NULL, 0) : 3;
	if(count == 0 || count > 200 || rows == 0 || cols == 0 ||
			(cols & 255u) != 0 || reps == 0 || (rows & 1u))
		return -1;
	uint32_t nb = cols / 256u;
	uint32_t blk_bytes = 144u;
	uint64_t w_bytes = (uint64_t)rows * nb * blk_bytes;
	uint64_t x_bytes = (uint64_t)cols * 4u;
	uint64_t y_bytes = (uint64_t)count * rows * 4u;
	if(w_bytes == 0 || w_bytes > 0x4000000ULL || y_bytes > 0x4000000ULL)
		return -1;
	uint32_t gdimx = (rows + 7u) / 8u;
	ewokos_addr_t w_va = dma_alloc((uint32_t)w_bytes);
	ewokos_addr_t x_va = dma_alloc((uint32_t)x_bytes);
	ewokos_addr_t y_va = dma_alloc((uint32_t)y_bytes);
	if(!w_va || !x_va || !y_va) {
		snprintf(buf, len, "bench kllm batch: dma_alloc failed\n");
		return 0;
	}
	uint8_t* w = (uint8_t*)(uintptr_t)w_va;
	float* x = (float*)(uintptr_t)x_va;
	float* y = (float*)(uintptr_t)y_va;
	uint32_t st = 0x12345678u;
	for(uint32_t b = 0; b < rows * nb; b++) {
		uint8_t* blk = w + (size_t)b * 144u;
		blk[0] = 0x00; blk[1] = 0x34;
		blk[2] = 0x00; blk[3] = 0x30;
		for(int i = 4; i < 16; i++) {
			st = st * 1664525u + 1013904223u;
			blk[i] = (uint8_t)(st >> 24);
		}
		for(int i = 16; i < 144; i++) {
			st = st * 1664525u + 1013904223u;
			blk[i] = (uint8_t)(st >> 24);
		}
	}
	for(uint32_t i = 0; i < cols; i++) {
		st = st * 1664525u + 1013904223u;
		x[i] = ((float)(int32_t)(st >> 8) / 16777216.0f) - 0.5f;
	}
	for(uint64_t i = 0; i < (uint64_t)count * rows; i++)
		y[i] = 1234.5f;
	struct m4_kllm_q4k_params p;
	memset(&p, 0, sizeof(p));
	p.p3 = (int32_t)rows;
	p.p4 = (int32_t)cols;
	p.gdimx = gdimx; p.gdimy = 1; p.gdimz = 1;
	p.bdimx = 128; p.bdimy = 1; p.bdimz = 1;
	__sync_synchronize();
	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		dma_free(w_va); dma_free(x_va); dma_free(y_va);
		snprintf(buf, len, "bench kllm batch: AGX unavailable\n");
		return 0;
	}
	int wb = agx_buf_map(AGX_BUF_VOUT, dma_phy_addr(w_va), (uint32_t)w_bytes, 0);
	int xb = agx_buf_map(AGX_BUF_POS, dma_phy_addr(x_va), (uint32_t)x_bytes, 0);
	int yb = agx_buf_map(AGX_BUF_ATTR2, dma_phy_addr(y_va), (uint32_t)y_bytes, 1);
	if(wb != 0 || xb != 0 || yb != 0) {
		agx_buf_unmap(AGX_BUF_VOUT);
		agx_buf_unmap(AGX_BUF_POS);
		agx_buf_unmap(AGX_BUF_ATTR2);
		pthread_mutex_unlock(&g_g2d_lock);
		dma_free(w_va); dma_free(x_va); dma_free(y_va);
		snprintf(buf, len, "bench kllm batch: map failed %d/%d/%d\n", wb, xb, yb);
		return 0;
	}
	struct agx_kjob jobs[200];
	memset(jobs, 0, sizeof(jobs));
	for(uint32_t j = 0; j < count; j++) {
		jobs[j].shader_id = AGX_SHADER_KLLM_Q4K_S2;
		jobs[j].gx = gdimx; jobs[j].gy = 1; jobs[j].gz = 1;
		jobs[j].params = &p;
		jobs[j].params_size = sizeof(p);
		jobs[j].res_va[0] = 0x3030000000ULL; /* VOUT: weights */
		jobs[j].res_va[1] = 0x3048000000ULL; /* POS: x */
		jobs[j].res_va[2] = 0x3050000000ULL + (uint64_t)j * rows * 4u;
	}
	int rc = AGX_OK;
	uint64_t sum_ns = 0, min_ns = ~0ULL;
	for(uint32_t rep = 0; rep < reps && rc == AGX_OK; rep++) {
		uint64_t t0 = m4_bench_now_ns();
		rc = agx_dispatch_kllm(jobs, count);
		uint64_t t1 = m4_bench_now_ns();
		if(rc != AGX_OK) break;
		sum_ns += t1 - t0;
		if(t1 - t0 < min_ns) min_ns = t1 - t0;
	}
	agx_buf_unmap(AGX_BUF_VOUT);
	agx_buf_unmap(AGX_BUF_POS);
	agx_buf_unmap(AGX_BUF_ATTR2);
	pthread_mutex_unlock(&g_g2d_lock);
	float maxdiff = 0.0f, ref0 = 0.0f, got0 = 0.0f, got_first = 0.0f;
	uint32_t check = rows < 16 ? rows : 16;
	float* ylast = y + (uint64_t)(count - 1) * rows;
	for(uint32_t r = 0; r < check; r++) {
		float ref = m4_q4k_ref_dot(w + (size_t)r * nb * 144u, x, nb);
		float d = ylast[r] - ref;
		if(d < 0) d = -d;
		if(r == 0) { ref0 = ref; got0 = ylast[r]; got_first = y[0]; }
		if(d > maxdiff) maxdiff = d;
	}
	dma_free(w_va); dma_free(x_va); dma_free(y_va);
	if(rc != AGX_OK) {
		snprintf(buf, len, "bench kllm batch: agx rc=%d\n", rc);
		return 0;
	}
	double total_us = (double)min_ns / 1000.0; /* min per batch */
	double per_gemv_us = total_us / (double)count;
	double gbs = (double)w_bytes * (double)count / (total_us * 1000.0);
	snprintf(buf, len,
			"bench kllm batch count=%u %ux%u reps=%u batch=%.1fus per_gemv=%.1fus eff_gbs=%.1f maxdiff=%.6f yl0=%.4f y00=%.4f ref0=%.4f %s\n",
			(unsigned)count, (unsigned)rows, (unsigned)cols, (unsigned)reps,
			total_us, per_gemv_us, gbs, maxdiff, got0, got_first, ref0,
			maxdiff < 0.02f * (((ref0 < 0 ? -ref0 : ref0) + 1.0f)) ? "PASS" : "FAIL");
	return 0;
}

int32_t bsp_g2d_cmd(int argc, char** argv, char* buf, uint32_t len) {
	if(argc < 1 || argv == NULL || argv[0] == NULL || buf == NULL || len == 0)
		return -1;
	if(strcmp(argv[0], "bench") == 0) {
		if(argc < 2 || argv[1] == NULL)
			return -1;
		if(strcmp(argv[1], "fma") == 0)
			return m4_bench_fma(argc, argv, buf, len, 0);
		if(strcmp(argv[1], "state") == 0) {
			snprintf(buf, len,
					"state ps=%u/%u/%u/%u tgt=%u boost=%u sgx=%08x counts=%08x/%08x clusters=%08x mask=%08x/%08x/%08x mhz=%u\n",
					(unsigned)agx_fw_bundle_read32(0x5f40u),
					(unsigned)agx_fw_bundle_read32(0x5ef8u),
					(unsigned)agx_fw_bundle_read32(0x5efcu),
					(unsigned)agx_fw_bundle_read32(0x5f00u),
					(unsigned)agx_fw_bundle_read32(0x5ea8u),
					(unsigned)agx_fw_bundle_read32(0x5eb0u),
					(unsigned)agx_sgx_read32(0xd04000u),
					(unsigned)agx_sgx_read32(0xd04010u),
					(unsigned)agx_sgx_read32(0xd04014u),
					(unsigned)agx_sgx_read32(0xd0401cu),
					(unsigned)agx_sgx_read32(0xe01500u),
					(unsigned)agx_sgx_read32(0xe01504u),
					(unsigned)agx_sgx_read32(0xe01508u),
					(unsigned)agx_fw_bundle_read32(0x757cu));
			return 0;
		}
		if(strcmp(argv[1], "dispatch") == 0)
			return m4_bench_fma(argc, argv, buf, len, 1);
		if(strcmp(argv[1], "bw") == 0)
			return m4_bench_bw(argc, argv, buf, len);
		if(strcmp(argv[1], "pmp") == 0)
			return m4_pmp_cmd(argc, argv, buf, len);
		if(strcmp(argv[1], "kllm") == 0) {
			if(argc > 2 && argv[2] != NULL && strcmp(argv[2], "unit") == 0)
				return m4_bench_kllm_unit(argc, argv, buf, len);
			if(argc > 2 && argv[2] != NULL && strcmp(argv[2], "dyn") == 0)
				return m4_bench_kllm_dyn(argc, argv, buf, len);
			if(argc > 2 && argv[2] != NULL && strcmp(argv[2], "batch") == 0)
				return m4_bench_kllm_batch(argc, argv, buf, len);
			return m4_bench_kllm(argc, argv, buf, len);
		}
	}
	return -1;
}

#define G2D_SOLID_DIM 16
static uint32_t* g_solid_va;
static ewokos_addr_t g_solid_phy;
static int g_solid_failed;

/* Raw solid fill/clean through the verified scale kernel.  AGX_SHADER_FILL
   returns G2D_OK without storing anything on Apple9 (the silent no-op that
   left opaque widget backgrounds black); AGX_SHADER_FILL_ALPHA/SCALE both
   store exact 32-bit pixels, and scaling a solid G2D_SOLID_DIM square keeps
   arbitrary alpha bytes intact (fill_alpha can only produce alpha=0xff). */
static int32_t g2d_fill_solid(uint32_t* argb, ewokos_addr_t argb_phy,
		int32_t argb_w, int32_t argb_h,
		int32_t x, int32_t y, int32_t w, int32_t h, uint32_t color) {
	uint64_t bytes;
	int sb, db, rc;
	const uint32_t solid_px = (uint32_t)(G2D_SOLID_DIM * G2D_SOLID_DIM);

	if(argb == NULL || argb_w <= 0 || argb_h <= 0)
		return G2D_ERR_FAILED;
	if(!g2d_clip_rect(argb_w, argb_h, &x, &y, &w, &h))
		return G2D_OK;
	bytes = (uint64_t)argb_w * (uint64_t)argb_h * 4u;
	if(bytes > 0xffffffffULL)
		return G2D_ERR_FAILED;
	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	if(argb_phy == 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	if(g_solid_va == NULL && !g_solid_failed) {
		ewokos_addr_t va = dma_alloc(solid_px * 4u);
		ewokos_addr_t phy = va ? dma_phy_addr(va) : 0;
		if(va != 0 && phy != 0) {
			g_solid_va = (uint32_t*)(uintptr_t)va;
			g_solid_phy = phy;
		}
		else {
			if(va != 0)
				dma_free(va);
			g_solid_failed = 1;
		}
	}
	if(g_solid_va == NULL) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	for(uint32_t i = 0; i < solid_px; i++)
		g_solid_va[i] = color;
	__asm__ volatile("dsb sy" ::: "memory");
	sb = agx_buf_map(AGX_BUF_SRC, g_solid_phy, solid_px * 4u, 0);
	if(sb < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	db = agx_buf_map(AGX_BUF_DST, argb_phy, (uint32_t)bytes, 1);
	if(db < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	struct agx_scale_params p = {
		.src_base = (uint32_t)sb,
		.src_stride = G2D_SOLID_DIM,
		.dst_base = (uint32_t)db,
		.dst_stride = (uint32_t)argb_w,
		.pu = 0, .pv = 0,
		.w = (uint32_t)w, .h = (uint32_t)h,
		.dx = (uint32_t)x, .dy = (uint32_t)y
	};
	rc = agx_dispatch(AGX_SHADER_SCALE, &p, sizeof(p),
			(uint32_t)w, (uint32_t)((h + G2D_PACK_ROWS - 1) / G2D_PACK_ROWS), 1);
	pthread_mutex_unlock(&g_g2d_lock);
	return g2d_result(rc);
}

int32_t bsp_g2d_fill(uint32_t* argb, ewokos_addr_t argb_phy,
		int32_t argb_w, int32_t argb_h,
		int32_t x, int32_t y, int32_t w, int32_t h, uint32_t color) {
	if(((color >> 24) & 0xffu) == 0xffu)
		return g2d_fill_raw(argb, argb_phy, argb_w, argb_h, x, y, w, h,
				color, AGX_SHADER_FILL_ALPHA);
	return g2d_fill_solid(argb, argb_phy, argb_w, argb_h, x, y, w, h, color);
}

int32_t bsp_g2d_clean(uint32_t* argb, ewokos_addr_t argb_phy,
		int32_t argb_w, int32_t argb_h,
		int32_t x, int32_t y, int32_t w, int32_t h, uint32_t color) {
	if(((color >> 24) & 0xffu) == 0xffu)
		return g2d_fill_raw(argb, argb_phy, argb_w, argb_h, x, y, w, h,
				color, AGX_SHADER_FILL_ALPHA);
	return g2d_fill_solid(argb, argb_phy, argb_w, argb_h, x, y, w, h, color);
}

int32_t bsp_g2d_fill_alpha(uint32_t* argb, ewokos_addr_t argb_phy,
		int32_t argb_w, int32_t argb_h,
		int32_t x, int32_t y, int32_t w, int32_t h, uint32_t color) {
	if(((color >> 24) & 0xffu) == 0)
		return G2D_OK;
	return g2d_fill_raw(argb, argb_phy, argb_w, argb_h, x, y, w, h,
			color, AGX_SHADER_FILL_ALPHA);
}

int32_t bsp_g2d_fill_triangle(uint32_t* argb, ewokos_addr_t argb_phy,
		int32_t argb_w, int32_t argb_h,
		int32_t x1, int32_t y1, int32_t x2, int32_t y2,
		int32_t x3, int32_t y3, uint32_t color) {
	uint64_t bytes;
	int x0 = x1, y0 = y1, xa = x2, ya = y2, xb = x3, yb = y3;
	int t;
	int minx, maxx, miny, maxy, bw, bh;
	int base, rc;
	struct agx_triangle_params p;

	if(argb == NULL || argb_w <= 0 || argb_h <= 0)
		return G2D_ERR_FAILED;
	if(((color >> 24) & 0xffu) == 0)
		return G2D_OK;
	if(y0 > ya) { t = x0; x0 = xa; xa = t; t = y0; y0 = ya; ya = t; }
	if(y0 > yb) { t = x0; x0 = xb; xb = t; t = y0; y0 = yb; yb = t; }
	if(ya > yb) { t = xa; xa = xb; xb = t; t = ya; ya = yb; yb = t; }
	if(yb == y0)
		return G2D_OK;
	minx = x0 < xa ? x0 : xa;
	if(xb < minx) minx = xb;
	maxx = x0 > xa ? x0 : xa;
	if(xb > maxx) maxx = xb;
	miny = y0 > 0 ? y0 : 0;
	maxy = yb < argb_h - 1 ? yb : argb_h - 1;
	if(minx < 0) minx = 0;
	if(maxx > argb_w - 1) maxx = argb_w - 1;
	if(minx > maxx || miny > maxy)
		return G2D_OK;
	bw = maxx - minx + 1;
	bh = maxy - miny + 1;
	bytes = (uint64_t)argb_w * (uint64_t)argb_h * 4u;
	if(bytes > 0xffffffffULL || argb_phy == 0)
		return G2D_ERR_FAILED;

	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	base = agx_buf_map(AGX_BUF_DST, argb_phy, (uint32_t)bytes, 1);
	if(base < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	p.dst_base = (uint32_t)base;
	p.dst_stride = (uint32_t)argb_w;
	p.bx = minx; p.by = miny;
	p.bw = bw; p.bh = bh;
	p.color = color;
	p.x0 = x0; p.y0 = y0;
	p.x1 = xa; p.y1 = ya;
	p.x2 = xb; p.y2 = yb;
	rc = agx_dispatch(AGX_SHADER_TRIANGLE, &p, sizeof(p),
			(uint32_t)bw, (uint32_t)bh, 1);
	pthread_mutex_unlock(&g_g2d_lock);
	return g2d_result(rc);
}

static int32_t g2d_blt_common(uint32_t* argb_src, ewokos_addr_t src_phy,
		int32_t src_w, int32_t src_h,
		int32_t sx, int32_t sy, int32_t sw, int32_t sh,
		uint32_t* argb_dst, ewokos_addr_t dst_phy,
		int32_t dst_w, int32_t dst_h,
		int32_t dx, int32_t dy, int32_t dw, int32_t dh,
		uint8_t alpha, int use_alpha) {
	uint64_t src_span, dst_span;
	int sb, db, rc;
	int shader = use_alpha ? AGX_SHADER_BLEND : AGX_SHADER_COPY;

	if(argb_src == NULL || argb_dst == NULL ||
			src_w <= 0 || src_h <= 0 || dst_w <= 0 || dst_h <= 0 ||
			sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0)
		return G2D_ERR_FAILED;
	if(use_alpha && alpha == 0)
		return G2D_OK;
	if(argb_src == argb_dst)
		return G2D_ERR_FAILED;
	if(!g2d_clip_dst(dst_w, dst_h, &sx, &sy, &sw, &sh, &dx, &dy, &dw, &dh))
		return G2D_OK;
	if(sx < 0 || sy < 0 || sx + sw > src_w || sy + sh > src_h)
		return G2D_ERR_FAILED;
	src_span = (uint64_t)src_w * (uint64_t)src_h * 4u;
	dst_span = (uint64_t)dst_w * (uint64_t)dst_h * 4u;
	if(src_span > 0xffffffffULL || dst_span > 0xffffffffULL)
		return G2D_ERR_FAILED;
	if(src_phy < dst_phy + dst_span && dst_phy < src_phy + src_span)
		return G2D_ERR_FAILED; /* overlap: let the client order the copy */

	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	if(src_phy == 0 || dst_phy == 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	sb = agx_buf_map(AGX_BUF_SRC, src_phy, (uint32_t)src_span, 0);
	if(sb < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	db = agx_buf_map(AGX_BUF_DST, dst_phy, (uint32_t)dst_span, 1);
	if(db < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	if(sw != dw || sh != dh) {
		/* Q15 nearest-neighbour scale with source crop in src_base and
		   destination offset dx/dy; alpha path fuses global alpha blend.
		   Scaled blits use the shared x*sw/dw mapping, unlike scale_to's
		   corner-preserving map. */
		uint32_t pu = (dw > 0) ? (uint32_t)((((uint64_t)sw << 15) + dw - 1) / dw) : 0u;
		uint32_t pv = (dh > 0) ? (uint32_t)((((uint64_t)sh << 15) + dh - 1) / dh) : 0u;
		uint32_t ga = (alpha == 0xffu) ? 256u : (uint32_t)alpha;
		if(use_alpha) {
			struct agx_scale_alpha_params p = {
				.src_base = (uint32_t)(sb + sy * src_w + sx),
				.src_stride = (uint32_t)src_w,
				.dst_base = (uint32_t)db,
				.dst_stride = (uint32_t)dst_w,
				.pu = pu, .pv = pv,
				.w = (uint32_t)dw, .h = (uint32_t)dh,
				.dx = (uint32_t)dx, .dy = (uint32_t)dy,
				.alpha = ga
			};
			rc = agx_dispatch(AGX_SHADER_SCALE_ALPHA, &p, sizeof(p),
					(uint32_t)dw, (uint32_t)((dh + G2D_PACK_ROWS - 1) / G2D_PACK_ROWS), 1);
		} else {
			struct agx_scale_params p = {
				.src_base = (uint32_t)(sb + sy * src_w + sx),
				.src_stride = (uint32_t)src_w,
				.dst_base = (uint32_t)db,
				.dst_stride = (uint32_t)dst_w,
				.pu = pu, .pv = pv,
				.w = (uint32_t)dw, .h = (uint32_t)dh,
				.dx = (uint32_t)dx, .dy = (uint32_t)dy
			};
			rc = agx_dispatch(AGX_SHADER_SCALE, &p, sizeof(p),
					(uint32_t)dw, (uint32_t)((dh + G2D_PACK_ROWS - 1) / G2D_PACK_ROWS), 1);
		}
	}
	else {
		/* shader scales source alpha as (src_a * alpha) >> 8; 256 makes
		   global alpha 0xff an exact identity instead of 255/256. */
		uint32_t ga = use_alpha ? ((alpha == 0xffu) ? 256u : (uint32_t)alpha) : 0xffu;
		struct agx_blt_params p = {
			.src_base = (uint32_t)sb,
			.src_stride = (uint32_t)src_w,
			.dst_base = (uint32_t)db,
			.dst_stride = (uint32_t)dst_w,
			.sx = (uint32_t)sx, .sy = (uint32_t)sy,
			.dx = (uint32_t)dx, .dy = (uint32_t)dy,
			.w = (uint32_t)dw, .h = (uint32_t)dh,
			.alpha = ga
		};
		if(shader == AGX_SHADER_COPY && g2d_vec_copy_ok(sb, src_w, sx, sy,
				db, dst_w, dx, dy, dw, dh)) {
			struct g2d_vec_params v = g2d_vec_copy_params(sb, src_w, sx, sy,
					db, dst_w, dx, dy, dw, dh);
			rc = agx_dispatch(AGX_SHADER_COPY_VEC, &v, sizeof(v),
				(uint32_t)(dw / 4), (uint32_t)(dh / 4), 1);
		} else
			rc = agx_dispatch(shader, &p, sizeof(p), (uint32_t)dw,
				(uint32_t)((dh + G2D_PACK_ROWS - 1) / G2D_PACK_ROWS), 1);
	}
	pthread_mutex_unlock(&g_g2d_lock);
	return g2d_result(rc);
}

int32_t bsp_g2d_blt(uint32_t* argb_src, ewokos_addr_t src_phy,
		int32_t src_w, int32_t src_h,
		int32_t sx, int32_t sy, int32_t sw, int32_t sh,
		uint32_t* argb_dst, ewokos_addr_t dst_phy,
		int32_t dst_w, int32_t dst_h,
		int32_t dx, int32_t dy, int32_t dw, int32_t dh) {
	return g2d_blt_common(argb_src, src_phy, src_w, src_h,
			sx, sy, sw, sh, argb_dst, dst_phy, dst_w, dst_h,
			dx, dy, dw, dh, 0xff, 0);
}

int32_t bsp_g2d_blt_alpha(uint32_t* argb_src, ewokos_addr_t src_phy,
		int32_t src_w, int32_t src_h,
		int32_t sx, int32_t sy, int32_t sw, int32_t sh,
		uint32_t* argb_dst, ewokos_addr_t dst_phy,
		int32_t dst_w, int32_t dst_h,
		int32_t dx, int32_t dy, int32_t dw, int32_t dh, uint8_t alpha) {
	return g2d_blt_common(argb_src, src_phy, src_w, src_h,
			sx, sy, sw, sh, argb_dst, dst_phy, dst_w, dst_h,
			dx, dy, dw, dh, alpha, 1);
}

int32_t bsp_g2d_blt_phy(uint32_t* argb_src, ewokos_addr_t src_phy,
		int32_t src_w, int32_t src_h,
		int32_t sx, int32_t sy, int32_t sw, int32_t sh,
		ewokos_addr_t dst_phy, uint32_t dst_size,
		int32_t dst_w, int32_t dst_h, uint32_t dst_pitch,
		int32_t dx, int32_t dy, int32_t dw, int32_t dh) {
	uint64_t src_span;
	uint64_t dst_need;
	int sb, db, rc;

	if(argb_src == NULL || src_w <= 0 || src_h <= 0 ||
			dst_w <= 0 || dst_h <= 0 || sw <= 0 || sh <= 0 ||
			dw <= 0 || dh <= 0)
		return G2D_ERR_FAILED;
	if(dst_pitch < (uint32_t)dst_w * 4u || (dst_pitch & 3u) != 0 ||
			dst_size == 0 || dst_phy == 0)
		return G2D_ERR_FAILED;
	dst_need = (uint64_t)(dst_h - 1) * dst_pitch + (uint64_t)dst_w * 4u;
	if(dst_need > dst_size)
		return G2D_ERR_FAILED;
	if(!g2d_clip_dst(dst_w, dst_h, &sx, &sy, &sw, &sh, &dx, &dy, &dw, &dh))
		return G2D_OK;
	if(sx < 0 || sy < 0 || sx + sw > src_w || sy + sh > src_h)
		return G2D_ERR_FAILED;
	src_span = (uint64_t)src_w * (uint64_t)src_h * 4u;
	if(src_span > 0xffffffffULL || src_phy == 0)
		return G2D_ERR_FAILED;

	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	sb = agx_buf_map(AGX_BUF_SRC, src_phy, (uint32_t)src_span, 0);
	if(sb < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	db = agx_buf_map(AGX_BUF_DST, dst_phy, dst_size, 1);
	if(db < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	struct agx_blt_params p = {
		.src_base = (uint32_t)sb,
		.src_stride = (uint32_t)src_w,
		.dst_base = (uint32_t)db,
		.dst_stride = (dst_pitch / 4u),
		.sx = (uint32_t)sx, .sy = (uint32_t)sy,
		.dx = (uint32_t)dx, .dy = (uint32_t)dy,
		.w = (uint32_t)dw, .h = (uint32_t)dh,
		.alpha = 0xffu
	};
	if(g2d_vec_copy_ok(sb, src_w, sx, sy, db, (int32_t)(dst_pitch / 4u),
			dx, dy, dw, dh)) {
		struct g2d_vec_params v = g2d_vec_copy_params(sb, src_w, sx, sy,
				db, (int32_t)(dst_pitch / 4u), dx, dy, dw, dh);
		rc = agx_dispatch(AGX_SHADER_COPY_VEC, &v, sizeof(v),
				(uint32_t)(dw / 4), (uint32_t)(dh / 4), 1);
	} else
		rc = agx_dispatch(AGX_SHADER_COPY, &p, sizeof(p),
				(uint32_t)dw, (uint32_t)((dh + G2D_PACK_ROWS - 1) / G2D_PACK_ROWS), 1);
	pthread_mutex_unlock(&g_g2d_lock);
	return g2d_result(rc);
}
int32_t bsp_g2d_rotate_phy(uint32_t* argb_src, ewokos_addr_t src_phy,
		int32_t src_w, int32_t src_h,
		int32_t sx, int32_t sy, int32_t sw, int32_t sh,
		ewokos_addr_t dst_phy, uint32_t dst_size,
		int32_t dst_w, int32_t dst_h, uint32_t dst_pitch,
		int32_t dx, int32_t dy, int32_t degree) {
	uint64_t src_span, dst_need;
	int rw = 0, rh = 0, sb, db, rc;
	struct agx_rotate_params p;

	if(argb_src == NULL || src_w <= 0 || src_h <= 0 ||
			sw <= 0 || sh <= 0 || dst_w <= 0 || dst_h <= 0 ||
			dst_phy == 0 || dst_size == 0 || dst_pitch < (uint32_t)dst_w * 4u ||
			(dst_pitch & 3u) != 0 || dx < 0 || dy < 0)
		return G2D_ERR_FAILED;
	if(sx < 0 || sy < 0 || sx > src_w - sw || sy > src_h - sh)
		return G2D_ERR_FAILED;
	degree = ((degree % 360) + 360) % 360;
	if(degree != 90 && degree != 180 && degree != 270)
		return G2D_ERR_FAILED;
	bsp_g2d_rotated_size(sw, sh, degree, &rw, &rh);
	if(rw <= 0 || rh <= 0 || dx > dst_w - rw || dy > dst_h - rh)
		return G2D_ERR_FAILED;
	dst_need = (uint64_t)(dst_h - 1) * dst_pitch + (uint64_t)dst_w * 4u;
	if(dst_need > dst_size)
		return G2D_ERR_FAILED;
	src_span = (uint64_t)src_w * (uint64_t)src_h * 4u;
	if(src_span > 0xffffffffULL || src_phy == 0)
		return G2D_ERR_FAILED;

	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	sb = agx_buf_map(AGX_BUF_SRC, src_phy, (uint32_t)src_span, 0);
	if(sb < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	db = agx_buf_map(AGX_BUF_DST, dst_phy, dst_size, 1);
	if(db < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	p.src_base = (uint32_t)(sb + sy * src_w + sx);
	p.src_stride = (uint32_t)src_w;
	p.sw = (uint32_t)sw; p.sh = (uint32_t)sh;
	p.dst_base = (uint32_t)db;
	p.dst_stride = dst_pitch / 4u;
	p.dx = dx; p.dy = dy;
	p.dw = rw; p.dh = rh;
	p.degree = degree;
	p.cos_fp = g2d_cos_fp(degree);
	p.sin_fp = g2d_sin_fp(degree);
	p.w30r = 0u;
	rc = agx_dispatch(AGX_SHADER_ROTATE, &p, sizeof(p),
			(uint32_t)rw, (uint32_t)rh, 1);
	pthread_mutex_unlock(&g_g2d_lock);
	return g2d_result(rc);
}

int32_t bsp_g2d_scale_to(uint32_t* argb_src, ewokos_addr_t src_phy,
		int32_t src_w, int32_t src_h,
		uint32_t* argb_dst, ewokos_addr_t dst_phy,
		int32_t dst_w, int32_t dst_h) {
	uint64_t src_span, dst_span;
	uint32_t pu, pv;
	int sb, db, rc;

	if(argb_src == NULL || argb_dst == NULL ||
			src_w <= 0 || src_h <= 0 || dst_w <= 0 || dst_h <= 0)
		return G2D_ERR_FAILED;
	if(argb_src == argb_dst)
		return G2D_ERR_FAILED;
	src_span = (uint64_t)src_w * (uint64_t)src_h * 4u;
	dst_span = (uint64_t)dst_w * (uint64_t)dst_h * 4u;
	if(src_span > 0xffffffffULL || dst_span > 0xffffffffULL)
		return G2D_ERR_FAILED;
	if(src_phy < dst_phy + dst_span && dst_phy < src_phy + src_span)
		return G2D_ERR_FAILED;
	pu = dst_w > 1 ? (uint32_t)((((int64_t)(src_w - 1) << 15) + dst_w - 2) / (dst_w - 1)) : 0u;
	pv = dst_h > 1 ? (uint32_t)((((int64_t)(src_h - 1) << 15) + dst_h - 2) / (dst_h - 1)) : 0u;

	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	if(src_phy == 0 || dst_phy == 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	sb = agx_buf_map(AGX_BUF_SRC, src_phy, (uint32_t)src_span, 0);
	if(sb < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	db = agx_buf_map(AGX_BUF_DST, dst_phy, (uint32_t)dst_span, 1);
	if(db < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	if(src_w == dst_w && src_h == dst_h) {
		struct agx_blt_params cp = {
			.src_base = (uint32_t)sb,
			.src_stride = (uint32_t)src_w,
			.dst_base = (uint32_t)db,
			.dst_stride = (uint32_t)dst_w,
			.sx = 0, .sy = 0, .dx = 0, .dy = 0,
			.w = (uint32_t)dst_w, .h = (uint32_t)dst_h,
			.alpha = 0xffu
		};
		if(g2d_vec_copy_ok(sb, src_w, 0, 0, db, dst_w, 0, 0, dst_w, dst_h)) {
			struct g2d_vec_params v = g2d_vec_copy_params(sb, src_w, 0, 0,
					db, dst_w, 0, 0, dst_w, dst_h);
			rc = agx_dispatch(AGX_SHADER_COPY_VEC, &v, sizeof(v),
					(uint32_t)(dst_w / 4), (uint32_t)(dst_h / 4), 1);
		} else
			rc = agx_dispatch(AGX_SHADER_COPY, &cp, sizeof(cp),
					(uint32_t)dst_w,
					(uint32_t)((dst_h + G2D_PACK_ROWS - 1) / G2D_PACK_ROWS), 1);
	} else {
		struct agx_scale_params p = {
			.src_base = (uint32_t)sb,
			.src_stride = (uint32_t)src_w,
			.dst_base = (uint32_t)db,
			.dst_stride = (uint32_t)dst_w,
			.pu = pu, .pv = pv,
			.w = (uint32_t)dst_w, .h = (uint32_t)dst_h,
			.dx = 0, .dy = 0
		};
		rc = agx_dispatch(AGX_SHADER_SCALE, &p, sizeof(p),
				(uint32_t)dst_w, (uint32_t)((dst_h + G2D_PACK_ROWS - 1) / G2D_PACK_ROWS), 1);
	}
	pthread_mutex_unlock(&g_g2d_lock);
	return g2d_result(rc);
}

int32_t bsp_g2d_rotate(uint32_t* argb_src, ewokos_addr_t src_phy,
		int32_t src_w, int32_t src_h,
		uint32_t* argb_dst, ewokos_addr_t dst_phy,
		int32_t dst_w, int32_t dst_h, int32_t degree) {
	uint64_t src_span, dst_span;
	int rw = 0, rh = 0, sb, db, rc;
	struct agx_rotate_params p;

	if(argb_src == NULL || argb_dst == NULL ||
			src_w <= 0 || src_h <= 0 || dst_w <= 0 || dst_h <= 0)
		return G2D_ERR_FAILED;
	degree = ((degree % 360) + 360) % 360;
	bsp_g2d_rotated_size(src_w, src_h, degree, &rw, &rh);
	if(rw != dst_w || rh != dst_h)
		return G2D_ERR_FAILED;
	if(argb_src == argb_dst || src_phy == dst_phy)
		return G2D_ERR_FAILED;
	src_span = (uint64_t)src_w * (uint64_t)src_h * 4u;
	dst_span = (uint64_t)dst_w * (uint64_t)dst_h * 4u;
	if(src_span > 0xffffffffULL || dst_span > 0xffffffffULL ||
			src_phy == 0 || dst_phy == 0)
		return G2D_ERR_FAILED;
	if(src_phy < dst_phy + dst_span && dst_phy < src_phy + src_span)
		return G2D_ERR_FAILED;

	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	sb = agx_buf_map(AGX_BUF_SRC, src_phy, (uint32_t)src_span, 0);
	if(sb < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	db = agx_buf_map(AGX_BUF_DST, dst_phy, (uint32_t)dst_span, 1);
	if(db < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	p.src_base = (uint32_t)sb;
	p.src_stride = (uint32_t)src_w;
	p.sw = (uint32_t)src_w; p.sh = (uint32_t)src_h;
	p.dst_base = (uint32_t)db;
	p.dst_stride = (uint32_t)dst_w;
	p.dx = 0; p.dy = 0;
	p.dw = dst_w; p.dh = dst_h;
	p.degree = degree;
	p.cos_fp = g2d_cos_fp(degree);
	p.sin_fp = g2d_sin_fp(degree);
	p.w30r = 0;
	rc = agx_dispatch(AGX_SHADER_ROTATE, &p, sizeof(p),
			(uint32_t)dst_w, (uint32_t)dst_h, 1);
	pthread_mutex_unlock(&g_g2d_lock);
	return g2d_result(rc);
}

int32_t bsp_g2d_gaussian_blur(uint32_t* argb, ewokos_addr_t argb_phy,
		uint32_t* tmp, ewokos_addr_t tmp_phy,
		int32_t argb_w, int32_t argb_h,
		int32_t rect_x, int32_t rect_y,
		int32_t rect_w, int32_t rect_h, int32_t radius) {
	static const uint32_t wk[5][9] = {
		{0},
		{6980, 51576, 6980},
		{3571, 16004, 26386, 16004, 3571},
		{2401, 7293, 14205, 17738, 14205, 7293, 2401},
		{1811, 4344, 8115, 11808, 13380, 11808, 8115, 4344, 1811}
	};
	int stages[32], ns = 0, rem, k;
	uint64_t canvas_bytes, tmp_bytes;
	int sb, tb, stage, rc;

	if(argb == NULL || tmp == NULL || argb_w <= 0 || argb_h <= 0 ||
			rect_w <= 0 || rect_h <= 0 || radius <= 0)
		return G2D_ERR_FAILED;
	if(rect_x < 0) { rect_w += rect_x; rect_x = 0; }
	if(rect_y < 0) { rect_h += rect_y; rect_y = 0; }
	if(rect_x + rect_w > argb_w) rect_w = argb_w - rect_x;
	if(rect_y + rect_h > argb_h) rect_h = argb_h - rect_y;
	if(rect_w <= 0 || rect_h <= 0 || argb_phy == 0 || tmp_phy == 0)
		return G2D_ERR_FAILED;
	rem = radius * radius;
	if(rem <= 0)
		return G2D_ERR_FAILED;
	while(rem > 0) {
		if(ns >= (int)(sizeof(stages) / sizeof(stages[0])))
			return G2D_ERR_FAILED;
		k = 4;
		while(k * k > rem) k--;
		/* greedy integer radius decomposition: r4+r4+r2 for r=6 */
		while(rem - k * k > 0 && k < 4) k++;
		while(k * k > rem) k--;
		stages[ns++] = k;
		rem -= k * k;
	}
	canvas_bytes = (uint64_t)argb_w * (uint64_t)argb_h * 4u;
	tmp_bytes = (uint64_t)(rect_h - 1) * (uint64_t)argb_w * 4u +
			(uint64_t)rect_w * 4u;
	if(canvas_bytes > 0xffffffffULL || tmp_bytes > 0xffffffffULL)
		return G2D_ERR_FAILED;

	pthread_mutex_lock(&g_g2d_lock);
	if(!g2d_ensure_ready()) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	sb = agx_buf_map(AGX_BUF_DST, argb_phy, (uint32_t)canvas_bytes, 1);
	if(sb < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	tb = agx_buf_map(AGX_BUF_TMP, tmp_phy, (uint32_t)tmp_bytes, 1);
	if(tb < 0) {
		pthread_mutex_unlock(&g_g2d_lock);
		return G2D_ERR_FAILED;
	}
	rc = AGX_OK;
	for(stage = 0; stage < ns && rc == AGX_OK; stage++) {
		int dir;
		for(dir = 0; dir < 2; dir++) {
			struct agx_blur_params p;
			memset(&p, 0, sizeof(p));
			p.dst_base = (uint32_t)sb;
			p.dst_stride = (uint32_t)argb_w;
			p.tmp_base = (uint32_t)tb;
			p.tmp_stride = (uint32_t)argb_w;
			p.rx = rect_x; p.ry = rect_y;
			p.w = rect_w; p.h = rect_h;
			p.dir = (uint32_t)dir;
			p.radius = (uint32_t)stages[stage];
			{
				unsigned i;
				for(i = 0; i < 9; i++)
					p.weights[i] = wk[stages[stage]][i];
			}
			rc = agx_dispatch(AGX_SHADER_BLUR, &p, sizeof(p),
					(uint32_t)rect_w, (uint32_t)rect_h, 1);
			if(rc != AGX_OK)
				break;
		}
	}
	pthread_mutex_unlock(&g_g2d_lock);
	return g2d_result(rc);
}

/* Fixed-point trig table copied from system/platform/aarch64/src/g2d_arch.c;
   kept here so the geometry helper matches the CPU reference bit-for-bit. */
#define G2D_FP_BITS 14
#define G2D_FP_ONE  (1 << G2D_FP_BITS)
static const int16_t g2d_sin_table[91] = {
	0, 286, 572, 857, 1143, 1428, 1713, 1997,
	2280, 2563, 2845, 3126, 3406, 3686, 3964, 4240,
	4516, 4790, 5063, 5334, 5604, 5872, 6138, 6402,
	6664, 6924, 7182, 7438, 7692, 7943, 8192, 8438,
	8682, 8923, 9162, 9397, 9630, 9860, 10087, 10311,
	10531, 10749, 10963, 11174, 11381, 11585, 11786, 11982,
	12176, 12365, 12551, 12733, 12911, 13085, 13255, 13421,
	13583, 13741, 13894, 14044, 14189, 14330, 14466, 14598,
	14726, 14849, 14968, 15082, 15191, 15296, 15396, 15491,
	15582, 15668, 15749, 15826, 15897, 15964, 16026, 16083,
	16135, 16182, 16225, 16262, 16294, 16322, 16344, 16362,
	16374, 16382, 16384
};

static int32_t g2d_norm_degree(int32_t degree) {
	return ((degree % 360) + 360) % 360;
}

static int32_t g2d_sin_fp(int32_t degree) {
	degree = g2d_norm_degree(degree);
	if(degree <= 90)
		return g2d_sin_table[degree];
	if(degree <= 180)
		return g2d_sin_table[180 - degree];
	if(degree <= 270)
		return -g2d_sin_table[degree - 180];
	return -g2d_sin_table[360 - degree];
}

static int32_t g2d_cos_fp(int32_t degree) {
	return g2d_sin_fp(degree + 90);
}

int32_t bsp_g2d_rotated_size(int32_t src_w, int32_t src_h, int32_t degree,
		int32_t* dst_w, int32_t* dst_h) {
	int32_t c, s, w, h;
	if(dst_w == NULL || dst_h == NULL)
		return 0;
	*dst_w = 0;
	*dst_h = 0;
	if(src_w <= 0 || src_h <= 0)
		return 0;
	degree = g2d_norm_degree(degree);
	if(degree % 90 == 0) {
		if(degree == 90 || degree == 270) {
			*dst_w = src_h;
			*dst_h = src_w;
		}
		else {
			*dst_w = src_w;
			*dst_h = src_h;
		}
		return 0;
	}
	c = g2d_cos_fp(degree);
	s = g2d_sin_fp(degree);
	if(c < 0) c = -c;
	if(s < 0) s = -s;
	w = (int32_t)(((int64_t)src_w * c + (int64_t)src_h * s + G2D_FP_ONE - 1) >> G2D_FP_BITS);
	h = (int32_t)(((int64_t)src_w * s + (int64_t)src_h * c + G2D_FP_ONE - 1) >> G2D_FP_BITS);
	*dst_w = (w < 1) ? 1 : w;
	*dst_h = (h < 1) ? 1 : h;
	return 0;
}
