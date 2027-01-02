/*
 * bsp_g3d.c - Apple M4 (T8132/G16G) portablegl 3D backend.
 *
 * portablegl's fixed geometry kernels are precompiled into libagx; this
 * backend turns a compiled program blob into two compute dispatches:
 *   pass 1: vertex transform into a private vout buffer
 *   pass 2: per-triangle raster into the framebuffer + depth buffer
 * Texture variants sample a linear RGBA8 image; instanced variants read the
 * per-instance matrix stream from ctex unit 0.  Per-draw uniforms are staged
 * into a small DMA buffer bound as the kernel's UBO.
 */

#include <bsp/bsp_g3d.h>
#include <g2dclient/g2dclient.h>
#include <agx/agx.h>
#include <m4_pgl.h>
#include <ewoksys/klog.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/dma.h>
#include <ewoksys/sys.h>
#include <ewoksys/syscall.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "bsp_m4_gpu.h"
#include "bsp_m4_kllm.h"

#define M4_G3D_MAX_PROGS 32
#define M4_G3D_VOUT_BYTES (8u * 1024u * 1024u)
#define M4_G3D_UNIF_BYTES 0x2000u
/* Low-poly large triangles: the precompiled raster kernel assigns one GPU
   lane per triangle and that lane walks the whole screen-space bbox serially.
   A 12-triangle cube therefore spends ~60ms in a few long-running lanes while
   the high-poly teapot runs ~220 FPS.  Split such triangles on the CPU into
   a barycentric grid before the xform pass; the GPU then rasterises many
   small triangles in parallel.  Only active for the colour xform with a
   small triangle count, so normal meshes are untouched. */
#define M4_G3D_SUB_MAX_TRIS 256u
#define M4_G3D_SUB_MAX_VERTS 65536u
#define M4_G3D_SUB_TILE 16.0f
/* MacBook Pro splits larger sub-batches (48) than the mini (16). */
#ifdef APPLE_M4_MACBOOKPRO
#define M4_G3D_SUB_MAX_SPLIT 48u
#else
#define M4_G3D_SUB_MAX_SPLIT 16u
#endif
#define M4_G3D_SUB_PAGE 16384ULL
#define M4_G3D_SUB_POS_VA 0x78000000ULL
#define M4_G3D_SUB_COL_VA 0x78200000ULL
/* queue attr-snapshot window: separate from the legacy sub-split maps so
   the two NOCACHE caches never unmap each other's live mapping */
#define M4_G3D_Q_POS_VA 0x78400000ULL

/* Daemon-owned candidate-bin buffer for the GLES scatter pixord kernel
   (kind 7, uPass last uniform).  The client depth slot only fits 4 chunks
   of masks, which silently forced the full-walk fallback on large particle
   draws; this cached buffer grows on demand up to M4_G3D_BIN_MAX.  Layout:
   tiles*binStride mask words followed by tiles per-tile summary words. */
#define M4_G3D_BIN_MAX (32u * 1024u * 1024u)
static uint8_t* g_bin_cpu;
static ewokos_addr_t g_bin_phy;
static uint32_t g_bin_cap;

/* Daemon-owned CACHED packed-key canvas for the race-free two-pass colour
   tile kernel (kind 8).  pass 0 atomicMin's (depth16<<16|tri16) per covered
   pixel; pass 1 writes fb only for the unique winning workgroup.  CACHED so
   the per-draw FAR (0xFFFFFFFF) memset + clean is cheap and the atomics hit
   cache; grows on demand like the bin buffer.  w*h words, 4-byte pitch. */
#define M4_G3D_KEY_MAX (32u * 1024u * 1024u)
static uint8_t* g_key_cpu;
static ewokos_addr_t g_key_phy;
static uint32_t g_key_cap;

typedef struct {
	int used;
	int v2;              /* VERSION 2: real compiled kind-5 pair (Vulkan) */
	m4_pgl_blob_t b;
	m4_pgl_blob2_t b2;   /* v2 header (payloads live in the agx code slots) */
	int sid[2];          /* v2 registered shader ids: xform, raster */
} g3d_prog_t;

static g3d_prog_t g_progs[M4_G3D_MAX_PROGS];
static uint8_t *g_vout_cpu;
static ewokos_addr_t g_vout_phy;
static uint8_t *g_xunif_cpu;
static ewokos_addr_t g_xunif_phy;
static uint8_t *g_runif_cpu;
static ewokos_addr_t g_runif_phy;
static uint8_t *g_cunif_cpu;
static ewokos_addr_t g_cunif_phy;
static uint8_t *g_funif_cpu;
static ewokos_addr_t g_funif_phy;
static float *g_sub_pos_cpu;
static float *g_sub_col_cpu;
static ewokos_addr_t g_sub_pos_phy;
static ewokos_addr_t g_sub_col_phy;
static int g_bufs_ready;
static int g_align_warned;

typedef struct {
	ewokos_addr_t va;
	ewokos_addr_t pbase;
	uint32_t map_size;
	int mapped;
} m4_sub_map_t;
static m4_sub_map_t g_sub_map_pos;
static m4_sub_map_t g_sub_map_col;
static int g3d_ensure_buffers(void)
{
	if(g_bufs_ready)
		return 1;
	/* vout is pure GPU producer/consumer: the xform kernel (jobs[0]) writes
	   every transformed vertex and the raster kernel (jobs[2]) reads them
	   back in the SAME agx_dispatch_kllm batch; the CPU never touches it
	   (g_vout_cpu is mapped but unused).  That is exactly the bin buffer's
	   access pattern (scatter writes -> walk reads, dma_alloc_cached), so
	   vout lives in the same CACHED L2 coherence domain: the per-pixel
	   candidate walk hits L2 instead of paying a NOCACHE DRAM round-trip
	   per vertex float (the mesh draw's dominant cost).  No clean/inval is
	   needed - no CPU writes, and xform rewrites all entries each draw. */
	ewokos_addr_t va = dma_alloc_cached(M4_G3D_VOUT_BYTES);
	if(!va)
		return 0;
	ewokos_addr_t phy = dma_phy_addr(va);
	if(!phy)
		return 0;
	g_vout_cpu = (uint8_t *)(uintptr_t)va;
	g_vout_phy = phy;
	va = dma_alloc_cached(M4_G3D_UNIF_BYTES);
	if(!va) return 0;
	phy = dma_phy_addr(va);
	if(!phy) return 0;
	g_xunif_cpu = (uint8_t *)(uintptr_t)va; g_xunif_phy = phy;
	va = dma_alloc_cached(M4_G3D_UNIF_BYTES);
	if(!va) return 0;
	phy = dma_phy_addr(va);
	if(!phy) return 0;
	g_runif_cpu = (uint8_t *)(uintptr_t)va; g_runif_phy = phy;
	va = dma_alloc_cached(M4_G3D_UNIF_BYTES);
	if(!va) return 0;
	phy = dma_phy_addr(va);
	if(!phy) return 0;
	g_cunif_cpu = (uint8_t *)(uintptr_t)va; g_cunif_phy = phy;
	va = dma_alloc_cached(M4_G3D_UNIF_BYTES);
	if(!va) return 0;
	phy = dma_phy_addr(va);
	if(!phy) return 0;
	g_funif_cpu = (uint8_t *)(uintptr_t)va; g_funif_phy = phy;
	va = dma_alloc_cached((uint32_t)M4_G3D_SUB_MAX_VERTS * 12u);
	if(va) {
		phy = dma_phy_addr(va);
		if(phy) {
			g_sub_pos_cpu = (float *)(uintptr_t)va;
			g_sub_pos_phy = phy;
		}
	}
	va = dma_alloc_cached((uint32_t)M4_G3D_SUB_MAX_VERTS * 16u);
	if(va) {
		phy = dma_phy_addr(va);
		if(phy) {
			g_sub_col_cpu = (float *)(uintptr_t)va;
			g_sub_col_phy = phy;
		}
	}
	g_bufs_ready = 1;
	return 1;
}

/* Map a buffer to its fixed role VA slot.  The geometry kernels index from
   the buffer base, so a non-page-aligned physical base would need an offset
   the fixed root pointer cannot express: decline that case. */
static void g3d_unif_publish(void* p)
{
	(void)sys_cache_op(p, M4_G3D_UNIF_BYTES, SYS_CACHE_OP_CLEAN);
}

static int bind_buf(int slot, uint64_t phy, uint32_t bytes)
{
	int base = agx_buf_map(slot, phy, bytes, 1);
	if(base != 0) {
		if(!g_align_warned) {
			klog("m4 g3d: unaligned buffer phy=0x%llx base=%d\n",
					(unsigned long long)phy, base);
			g_align_warned = 1;
		}
		return 0;
	}
	return 1;
}

static int32_t g3d_result(int rc)
{
	if(rc == AGX_OK)
		return G2D_OK;
	if(rc == AGX_ERR_UNSUPPORTED)
		return G2D_ERR_NOT_SUPPORTED;
	if(rc == AGX_ERR_TIMEOUT)
		return G2D_ERR_TIMEOUT;
	return G2D_ERR_FAILED;
}

/* ---- deferred dispatch queue (frame aggregation) -------------------------
   Every kllm Work pays a fixed ~2.2ms firmware completion latency, so a
   4-draw frame burned ~9ms in per-draw waits.  Queue the frame's v2 draws
   and dispatch them as ONE Work at the next sync point (present blit, 2D
   op, frame clear, target change or queue full).  The client reuses its
   pos/unif staging canvases every draw, so their contents are snapshotted
   into daemon-owned storage at queue time; the key/bin scratch arenas give
   each pending draw its own region so queued draws never clobber each
   other.  All queue state lives under bsp_m4_gpu_lock(). */
#define M4_G3D_QMAX 4
typedef struct {
	struct agx_kjob jobs[3];
	uint32_t njobs;
	uint32_t ublob[128];   /* xform+raster uniform snapshot (<=64+64 dw) */
	uint32_t p0[64], p1[64];
} g3d_qentry_t;
static g3d_qentry_t g_q[M4_G3D_QMAX];
static uint32_t g_qn;
static ewokos_addr_t g_qfb, g_qz;
/* frame-boundary CLEAR2 staged as job 0 of the batch: a separate legacy
   Work would pay its own ~340us dispatch latency every frame.  first_frame
   flushes the pending queue at entry, so the clear always leads the batch. */
static struct agx_kjob g_qclear;
static int g_qclear_on;
/* CL-slot texture phys held by pending jobs: a rebind to a different base
   would remap the slot VA out from under them, so it flushes first */
static ewokos_addr_t g_qtex[4];
/* attr snapshot arena (client pos staging copied per queued draw) */
static uint8_t* g_attr_cpu;
static ewokos_addr_t g_attr_phy;
static uint32_t g_attr_cap, g_attr_used;
static m4_sub_map_t g_q_map;
/* per-draw regions inside the shared key/bin arenas */
static uint32_t g_key_used, g_bin_used;

/* Land every pending draw as one kllm Work.  Caller holds the GPU lock. */
static int32_t g3d_q_flush_locked(void)
{
	if(g_qn == 0)
		return G2D_OK;
	struct agx_kjob jobs[M4_G3D_QMAX * 3 + 1];
	uint32_t n = 0;
	if(g_qclear_on) {
		jobs[n++] = g_qclear;
		g_qclear_on = 0;
	}
	for(uint32_t i = 0; i < g_qn; i++)
		for(uint32_t j = 0; j < g_q[i].njobs; j++)
			jobs[n++] = g_q[i].jobs[j];
	int rc = agx_dispatch_kllm(jobs, n);
	g_qn = 0;
	g_qfb = g_qz = 0;
	memset(g_qtex, 0, sizeof(g_qtex));
	g_attr_used = g_key_used = g_bin_used = 0;
	if(rc != AGX_OK) {
		klog("m4 g3d: queue flush fail jobs=%u rc=%d\n", n, rc);
		return g3d_result(rc);
	}
	return G2D_OK;
}

int32_t bsp_g3d_flush_locked(void)
{
	return g3d_q_flush_locked();
}

int32_t bsp_g3d_flush(void)
{
	if(!bsp_m4_gpu_lock())
		return G2D_ERR_NOT_SUPPORTED;
	int32_t r = g3d_q_flush_locked();
	bsp_m4_gpu_unlock();
	return r;
}

int32_t bsp_g3d_flush_target(ewokos_addr_t a, ewokos_addr_t b)
{
	if(!bsp_m4_gpu_lock())
		return G2D_ERR_NOT_SUPPORTED;
	int hit = 0;
	if(g_qn != 0) {
		if(a == 0 && b == 0)
			hit = 1;   /* no target info: stay conservative */
		else if(a == g_qfb || a == g_qz || b == g_qfb || b == g_qz)
			hit = 1;
		for(uint32_t i = 0; i < 4u && !hit; i++)
			if(g_qtex[i] != 0 &&
					(a == g_qtex[i] || b == g_qtex[i]))
				hit = 1;
	}
	int32_t r = G2D_OK;
	if(hit)
		r = g3d_q_flush_locked();
	bsp_m4_gpu_unlock();
	return r;
}

/* Grow a daemon scratch arena.  Pending jobs reference the old mapping, so
   the caller must have drained the queue first when g_qn != 0. */
static int g3d_arena_grow(uint8_t** cpu, ewokos_addr_t* phy, uint32_t* cap,
		uint32_t need)
{
	if(*cap >= need)
		return 1;
	if(g_qn != 0)
		return 0;
	if(*cpu != NULL) {
		dma_free((ewokos_addr_t)(uintptr_t)*cpu);
		*cpu = NULL;
		*phy = 0;
		*cap = 0;
	}
	uint32_t want = (need + 0x1fffffu) & ~0x1fffffu;
	ewokos_addr_t va = dma_alloc_cached(want);
	if(!va)
		return 0;
	*cpu = (uint8_t*)(uintptr_t)va;
	*phy = dma_phy_addr(va);
	*cap = want;
	return *phy != 0;
}

int32_t bsp_g3d_init(void)
{
	if(bsp_m4_gpu_lock()) {
		(void)g3d_ensure_buffers();
		bsp_m4_gpu_unlock();
	}
	return 0;
}

int32_t bsp_g3d_clear(uint32_t *fb, ewokos_addr_t fb_phy, int32_t w,
		int32_t h, uint32_t stride, uint32_t fmt, uint32_t color,
		int32_t rb_swap)
{
	uint64_t bytes;
	int rc, base;
	(void)fb;
	if(fmt != G2D_PGL_FMT_RGBA8)
		return G2D_ERR_NOT_SUPPORTED;
	if(fb_phy == 0 || w <= 0 || h <= 0 || stride < (uint32_t)w * 4u)
		return G2D_ERR_FAILED;
	if(rb_swap) {
		uint32_t t = (color >> 16) & 0xffu;
		color = (color & 0xff00ff00u) | ((color & 0xffu) << 16) | t;
	}
	bytes = (uint64_t)(h - 1) * stride + (uint64_t)w * 4u;
	if(bytes > 0xffffffffULL || (stride & 3u))
		return G2D_ERR_FAILED;
	if(!bsp_m4_gpu_lock())
		return G2D_ERR_NOT_SUPPORTED;
	/* legacy fill writes the target directly: land pending v2 draws first */
	if(g3d_q_flush_locked() != G2D_OK) {
		bsp_m4_gpu_unlock();
		return G2D_ERR_FAILED;
	}
	base = agx_buf_map(AGX_BUF_DST, fb_phy, (uint32_t)bytes, 1);
	if(base != 0) {
		bsp_m4_gpu_unlock();
		return G2D_ERR_FAILED;
	}
	struct agx_fill_params p = {
		.dst_base = 0, .dst_stride = stride / 4u,
		.x = 0, .y = 0, .w = (uint32_t)w, .h = (uint32_t)h,
		.color = color
	};
	rc = agx_dispatch(AGX_SHADER_FILL, &p, sizeof(p),
			(uint32_t)w, (uint32_t)h, 1);
	bsp_m4_gpu_unlock();
	return g3d_result(rc);
}

/* ---- VERSION 2: real compiled kind-5 pair (Vulkan GPU route) -------------
 * Both kernels are registered through the shared kllm cache; the draw path
 * dispatches them with agx_dispatch_kllm over the fixed-role VA bindings.
 * The SSBO contract mirrors the generated kernels: xform 0=vout 1=attr,
 * raster 0=fb 1=vout with 2=depth OPTIONAL (the compiler's buffer map only
 * records accessed bindings, so a no-depth imgui texcol raster carries only
 * {0,1,4}), params SSBO at binding 3 (dword params route), plus optional
 * soft-texture SSBOs at bindings 4..7. */

static int g3d_v2_ssbo_set(const m4_pgl_kernel2_t *k, uint32_t nssbo)
{
	uint32_t seen = 0;
	for(uint32_t i = 0; i < k->resource_count; i++) {
		uint32_t b = k->resource_binding[i];
		if(b == 3u || k->resource_kind[i] == 1u)
			continue;   /* params page at binding 3, not a buffer SSBO */
		if(b >= 8u)
			return 0;
		if(b < nssbo) {
			if(seen & (1u << b))
				return 0;
			seen |= 1u << b;
		}
		/* bindings 4..7: extra buffer SSBOs (soft textures); uniqueness
		   is enforced by the compiler */
	}
	/* fb + vout are mandatory; depth (bit 2) may be absent when the
	   kernel never accesses it.  Bits 4..7 never enter seen, so for the
	   xform (nssbo 2) this still demands exactly {0,1}. */
	return (seen & 3u) == 3u;
}

static int32_t g3d_program_v2(const void *blob, uint32_t size)
{
	if(size < sizeof(m4_pgl_blob2_t))
		return G2D_ERR_NOT_SUPPORTED;
	m4_pgl_blob2_t b;
	memcpy(&b, blob, sizeof(b));
	if((b.hdr.geom_kind != 5u && b.hdr.geom_kind != 6u &&
			b.hdr.geom_kind != 7u && b.hdr.geom_kind != 8u) ||
			b.nkernels != 2 ||
			b.vout_stride < 8u || b.vout_stride > 32u ||
			b.attr_stride == 0 || b.attr_stride > 64u ||
			b.hdr.xform_unif_dwords != b.kern[0].unif_dwords ||
			b.hdr.raster_unif_dwords != b.kern[1].unif_dwords ||
			b.kern[0].unif_dwords > 64u ||
			b.kern[1].unif_dwords > 64u)
		return G2D_ERR_NOT_SUPPORTED;
	/* xform is 8x8x1 in every shape.  kind 5: raster is lane-per-triangle
	   16x16 (tpw 256) or cooperative one-workgroup-per-triangle 8x8 (tpw 0);
	   kind 6 (ordered depth/colour passes): 16x16 lane-per-triangle with the
	   uPass uniform offset in reserved; kind 7 (pixel-ordered): 16x16 with
	   geom_tpw 0, the daemon launches the pixel grid. */
	const m4_pgl_kernel2_t *x = &b.kern[0];
	const m4_pgl_kernel2_t *r = &b.kern[1];
	if(x->local[0] != 8u || x->local[1] != 8u || x->local[2] != 1u)
		return G2D_ERR_NOT_SUPPORTED;
	int shape_ok = 0;
	if(b.hdr.geom_kind == 6u) {
		shape_ok = b.hdr.geom_tpw == 256u &&
			r->local[0] == 16u && r->local[1] == 16u &&
			r->local[2] == 1u &&
			b.reserved < b.hdr.raster_unif_dwords;
	} else if(b.hdr.geom_kind == 7u) {
		/* tpw 0 = one lane per pixel (16x16 pixel tiles); tpw 2/4 =
		   block-per-lane: each lane owns a tpw x tpw pixel block, so a
		   16x16-lane workgroup covers (16*tpw)^2 pixels and bins into
		   (16*tpw)-sized tiles. */
		shape_ok = (b.hdr.geom_tpw == 0u || b.hdr.geom_tpw == 2u ||
			b.hdr.geom_tpw == 4u) &&
			r->local[0] == 16u && r->local[1] == 16u &&
			r->local[2] == 1u &&
			b.reserved < b.hdr.raster_unif_dwords;
	} else if(b.hdr.geom_kind == 8u) {
		/* race-free two-pass colour tile: cooperative 8x8 one-workgroup-
		   per-triangle (tpw 0); the daemon patches uPass at reserved and
		   uBands at reserved+1, so BOTH dwords must fit the raster
		   uniform region. */
		shape_ok = b.hdr.geom_tpw == 0u &&
			r->local[0] == 8u && r->local[1] == 8u &&
			r->local[2] == 1u &&
			b.reserved + 1u < b.hdr.raster_unif_dwords;
	} else {
		shape_ok = (b.hdr.geom_tpw == 256u && r->local[0] == 16u &&
			r->local[1] == 16u && r->local[2] == 1u) ||
			(b.hdr.geom_tpw == 0u && r->local[0] == 8u &&
			r->local[1] == 8u && r->local[2] == 1u) ||
			(b.hdr.geom_tpw == 0u && r->local[0] == 16u &&
			r->local[1] == 16u && r->local[2] == 1u);
	}
	if(!shape_ok)
		return G2D_ERR_NOT_SUPPORTED;
	if(!g3d_v2_ssbo_set(x, 2u) || !g3d_v2_ssbo_set(r, 3u))
		return G2D_ERR_NOT_SUPPORTED;
	if(!bsp_m4_gpu_lock())
		return G2D_ERR_NOT_SUPPORTED;
	int sx = m4_kllm_register(x, (const uint8_t *)blob, size, "vk_g3d_x");
	int sr = sx >= 0 ?
			m4_kllm_register(r, (const uint8_t *)blob, size, "vk_g3d_r") : -1;
	int slot = -1;
	if(sx >= 0 && sr >= 0) {
		for(int i = 0; i < M4_G3D_MAX_PROGS; i++) {
			if(!g_progs[i].used) {
				slot = i;
				break;
			}
		}
		if(slot >= 0) {
			g_progs[slot].used = 1;
			g_progs[slot].v2 = 1;
			g_progs[slot].b2 = b;
			g_progs[slot].sid[0] = sx;
			g_progs[slot].sid[1] = sr;
		}
	}
	bsp_m4_gpu_unlock();
	if(sx < 0 || sr < 0) {
		klog("m4 g3d: v2 register failed x=%d r=%d\n", sx, sr);
		return G2D_ERR_NOT_SUPPORTED;
	}
	return slot >= 0 ? slot : G2D_ERR_FAILED;
}

int32_t bsp_g3d_program(const void *blob, uint32_t size)
{
	if(!blob || size < sizeof(m4_pgl_blob_t))
		return G2D_ERR_NOT_SUPPORTED;
	m4_pgl_blob_t b;
	memcpy(&b, blob, sizeof(b));
	if(b.magic != M4_PROG_MAGIC)
		return G2D_ERR_NOT_SUPPORTED;
	if(b.version == M4_PROG_VERSION2)
		return g3d_program_v2(blob, size);
	if(b.version != M4_PROG_VERSION)
		return G2D_ERR_NOT_SUPPORTED;
	if(b.geom_kind == 0) {
		if(b.xform_shader < M4_PGL_SHADER_FS_BASE ||
				b.xform_shader >= M4_PGL_SHADER_FS_BASE +
					M4_PGL_SHADER_FS_COUNT ||
				b.xform_local[0] == 0 || b.xform_local[1] == 0 ||
				b.xform_unif_dwords == 0 ||
				b.xform_unif_dwords > M4_G3D_UNIF_BYTES / 4u ||
				(b.raster_shader & ~0x7u) != 0)
			return G2D_ERR_NOT_SUPPORTED;
	} else if(b.geom_tpw > M4_PGL_MAX_VERTS ||
			b.xform_local[0] == 0 || b.xform_local[1] == 0 ||
			b.raster_local[0] == 0 || b.raster_local[1] == 0 ||
			b.xform_shader < M4_PGL_SHADER_XFORM_COLOR ||
			b.xform_shader > M4_PGL_SHADER_XFORM_INSTLIT ||
			b.raster_shader < M4_PGL_SHADER_RASTER ||
			b.raster_shader > M4_PGL_SHADER_RASTER_TEXCOL)
		return G2D_ERR_NOT_SUPPORTED;
	if(!bsp_m4_gpu_lock())
		return G2D_ERR_NOT_SUPPORTED;
	if(!g3d_ensure_buffers()) {
		bsp_m4_gpu_unlock();
		return G2D_ERR_NOT_SUPPORTED;
	}
	int slot = -1;
	for(int i = 0; i < M4_G3D_MAX_PROGS; i++) {
		if(!g_progs[i].used) {
			slot = i;
			break;
		}
	}
	if(slot >= 0) {
		g_progs[slot].used = 1;
		g_progs[slot].b = b;
	}
	bsp_m4_gpu_unlock();
	return slot >= 0 ? slot : G2D_ERR_FAILED;
}

int32_t bsp_g3d_program_free(int32_t handle)
{
	if(handle < 0 || handle >= M4_G3D_MAX_PROGS ||
			!g_progs[handle].used)
		return G2D_ERR_NOT_SUPPORTED;
	g_progs[handle].used = 0;
	g_progs[handle].v2 = 0;
	/* v2 shader ids stay in the shared registration cache: agx has no
	   unregister, and a re-upload of the same source reuses the id. */
	return G2D_OK;
}

int32_t bsp_g3d_sleep(int32_t sleep)
{
	(void)sleep;
	return G2D_ERR_NOT_SUPPORTED;
}


static void* m4_g3d_map_phy_cached(m4_sub_map_t* cache,
		ewokos_addr_t va, ewokos_addr_t phy,
		uint32_t bytes, uint32_t* map_size)
{
	uint64_t off = (uint64_t)phy & (M4_G3D_SUB_PAGE - 1u);
	uint64_t pbase = (uint64_t)phy - off;
	uint64_t msize = ((uint64_t)bytes + off + M4_G3D_SUB_PAGE - 1u) &
			~(M4_G3D_SUB_PAGE - 1u);
	if(msize == 0 || msize > 0x200000ULL)
		return NULL;
	if(cache->mapped && cache->va == va &&
			cache->pbase == pbase && cache->map_size == (uint32_t)msize) {
		*map_size = cache->map_size;
		return (void*)(uintptr_t)(va + off);
	}
	if(cache->mapped) {
		(void)syscall2(SYS_MEM_UNMAP, cache->va, cache->map_size);
		cache->mapped = 0;
	}
	ewokos_addr_t r = syscall3(SYS_MEM_MAP_NOCACHE, va,
			(ewokos_addr_t)pbase, (ewokos_addr_t)msize);
	if(r != va)
		return NULL;
	cache->va = va;
	cache->pbase = pbase;
	cache->map_size = (uint32_t)msize;
	cache->mapped = 1;
	*map_size = cache->map_size;
	return (void*)(uintptr_t)(va + off);
}

static int m4_g3d_project(const float* m, float vw, float vh,
		const float* p, float* sx, float* sy)
{
	float x = p[0], y = p[1], z = p[2];
	float c0 = m[0] * x + m[4] * y + m[8] * z + m[12];
	float c1 = m[1] * x + m[5] * y + m[9] * z + m[13];
	float c3 = m[3] * x + m[7] * y + m[11] * z + m[15];
	if(c3 <= 0.0f)
		return 0;
	float iw = 1.0f / c3;
	*sx = (c0 * iw * 0.5f + 0.5f) * vw;
	*sy = (0.5f - c1 * iw * 0.5f) * vh;
	return 1;
}

static void m4_g3d_sub_vertex(const float* p0, const float* p1,
		const float* p2, const float* c0, const float* c1,
		const float* c2, uint32_t cs, uint32_t u, uint32_t v,
		uint32_t s, uint32_t* outv)
{
	float fu = (float)u / (float)s;
	float fv = (float)v / (float)s;
	float fw = 1.0f - fu - fv;
	float* dp = g_sub_pos_cpu + (size_t)(*outv) * 3u;
	float* dc = g_sub_col_cpu + (size_t)(*outv) * (size_t)cs;
	dp[0] = fw * p0[0] + fu * p1[0] + fv * p2[0];
	dp[1] = fw * p0[1] + fu * p1[1] + fv * p2[1];
	dp[2] = fw * p0[2] + fu * p1[2] + fv * p2[2];
	for(uint32_t k = 0; k < cs; k++)
		dc[k] = fw * c0[k] + fu * c1[k] + fv * c2[k];
	(*outv)++;
}

static int32_t bsp_g3d_draw_fs(const m4_pgl_blob_t *bp,
		ewokos_addr_t fb_phy, int32_t w, int32_t h, uint32_t stride,
		uint32_t fmt, uint32_t mode, const void *unif,
		uint32_t num_uniforms, const void *ctex)
{
	if(fmt != G2D_PGL_FMT_RGBA8 || mode != G2D_PGL_MODE_TRIANGLES)
		return G2D_ERR_NOT_SUPPORTED;
	if(fb_phy == 0 || w <= 0 || h <= 0 ||
			stride < (uint32_t)w * 4u || (stride & 3u) != 0)
		return G2D_ERR_FAILED;
	uint64_t fb_bytes = (uint64_t)(h - 1) * stride + (uint64_t)w * 4u;
	if(fb_bytes > 0xffffffffULL)
		return G2D_ERR_FAILED;
	if(!unif || num_uniforms < bp->xform_unif_dwords)
		return G2D_ERR_NOT_SUPPORTED;
	uint32_t tex_mask = bp->raster_shader;
	const g2d_pgl_ctex_t *c = (const g2d_pgl_ctex_t *)ctex;
	if(tex_mask) {
		if(!c)
			return G2D_ERR_NOT_SUPPORTED;
		for(uint32_t i = 0; i < 3u; i++) {
			if(!(tex_mask & (1u << i)))
				continue;
			if(c->ctex_phy[i] == 0 || c->ctex_w[i] == 0 ||
					c->ctex_h[i] == 0 || c->ctex_tiling[i] != 0)
				return G2D_ERR_NOT_SUPPORTED;
			if(c->ctex_depth[i] > 1 && c->ctex_depth[i] != 6)
				return G2D_ERR_NOT_SUPPORTED;
			uint32_t sw = c->ctex_stride[i] ? c->ctex_stride[i] :
					c->ctex_w[i] * 4u;
			if(sw < c->ctex_w[i] * 4u || (sw & 3u) != 0)
				return G2D_ERR_NOT_SUPPORTED;
			uint32_t depth = c->ctex_depth[i] ? c->ctex_depth[i] : 1u;
			uint64_t layer = (uint64_t)sw * c->ctex_h[i];
			if(depth > 1u)
				layer = (layer + 63u) & ~63ULL;
			if(layer == 0 || layer * depth > 0xffffffffULL)
				return G2D_ERR_NOT_SUPPORTED;
		}
	}
	if(!bsp_m4_gpu_lock())
		return G2D_ERR_NOT_SUPPORTED;
	if(!g3d_ensure_buffers()) {
		bsp_m4_gpu_unlock();
		return G2D_ERR_NOT_SUPPORTED;
	}
	/* fullscreen fixed-shader pass: land pending v2 draws first */
	if(g3d_q_flush_locked() != G2D_OK) {
		bsp_m4_gpu_unlock();
		return G2D_ERR_FAILED;
	}
	memset(g_runif_cpu, 0, M4_G3D_UNIF_BYTES);
	uint32_t copy = num_uniforms;
	if(copy > M4_G3D_UNIF_BYTES / 4u)
		copy = M4_G3D_UNIF_BYTES / 4u;
	memcpy(g_runif_cpu, unif, (size_t)copy * 4u);
	uint32_t *u = (uint32_t *)g_runif_cpu;
	u[0] = stride / 4u;
	for(uint32_t i = 0; i < 4u; i++) {
		uint32_t *m = &u[M4_PGL_FS_TEXMETA_DWORD + i * 4u];
		if(c && c->ctex_phy[i] != 0) {
			uint32_t sw = c->ctex_stride[i] ? c->ctex_stride[i] :
					c->ctex_w[i] * 4u;
			uint32_t lin = (G2D_PGL_CTEX_FILTER_OF(c->ctex_ub_pad[i]) ==
					G2D_PGL_CTEX_FILTER_LINEAR) ? 1u : 0u;
			m[0] = c->ctex_w[i];
			m[1] = c->ctex_h[i];
			m[2] = sw;
			m[3] = lin;
		} else {
			m[0] = m[1] = m[2] = m[3] = 0;
		}
	}
	g3d_unif_publish(g_runif_cpu);
	__asm__ volatile("dsb sy" ::: "memory");
	int ok = 1;
	ok &= bind_buf(AGX_BUF_FB, fb_phy, (uint32_t)fb_bytes);
	for(uint32_t i = 0; i < 3u; i++) {
		if(!(tex_mask & (1u << i)))
			continue;
		int slot = (i == 0) ? AGX_BUF_VOUT :
				(i == 1) ? AGX_BUF_DEPTH : AGX_BUF_TEX;
		uint32_t sw = c->ctex_stride[i] ? c->ctex_stride[i] :
				c->ctex_w[i] * 4u;
		uint32_t depth = c->ctex_depth[i] ? c->ctex_depth[i] : 1u;
		uint64_t layer = (uint64_t)sw * c->ctex_h[i];
		if(depth > 1u)
			layer = (layer + 63u) & ~63ULL;
		ok &= bind_buf(slot, c->ctex_phy[i], (uint32_t)(layer * depth));
	}
	ok &= bind_buf(AGX_BUF_UNIFORM_R, (uint64_t)g_runif_phy,
			M4_G3D_UNIF_BYTES);
	if(!ok) {
		bsp_m4_gpu_unlock();
		return G2D_ERR_NOT_SUPPORTED;
	}
	struct agx_job job;
	job.shader_id = (int)bp->xform_shader;
	job.gx = (uint32_t)w;
	job.gy = (uint32_t)h;
	job.gz = 1;
	job.lx = bp->xform_local[0];
	job.ly = bp->xform_local[1];
	job.lz = bp->xform_local[2];
	int rc = agx_dispatch_batch(&job, 1);
	bsp_m4_gpu_unlock();
	if(rc != AGX_OK) {
		klog("m4 g3d: fs fail shader=%u %dx%d rc=%d\n",
				bp->xform_shader, w, h, rc);
		return g3d_result(rc);
	}
	return G2D_OK;
}

/* Kind-5 draw: the Vulkan backend's generated xform/raster pair.  Mirrors
   the raspi5 v3d contract: xform grid = ceil(nverts / lanes), one invocation
   per vertex; raster grid = ceil(ntris / tpw) (tpw 0 -> one workgroup per
   triangle); the uniform blob splits at xform_unif_dwords.  first_frame
   clears fb + depth through the fixed-slot CLEAR2 kernel, then both passes
   ride one kllm batch over the fixed-role VA bindings. */

static int32_t bsp_g3d_draw_v2(int32_t prog_handle, ewokos_addr_t fb_phy,
		int32_t w, int32_t h, uint32_t stride, uint32_t fmt, uint32_t mode,
		uint32_t nverts, ewokos_addr_t pos_phy, ewokos_addr_t z_phy,
		uint32_t z_stride, uint8_t first_frame, uint32_t clear_rgba,
		const void *unif, uint32_t num_uniforms, const void *ctex,
		const void *ext)
{
	const g3d_prog_t *p = &g_progs[prog_handle];
	const m4_pgl_blob2_t *b = &p->b2;
	if(fmt != G2D_PGL_FMT_RGBA8 || mode != G2D_PGL_MODE_TRIANGLES)
		return G2D_ERR_NOT_SUPPORTED;
	if(nverts == 0 || (nverts % 3u) != 0 || nverts > M4_PGL_MAX_VERTS)
		return G2D_ERR_NOT_SUPPORTED;
	if(fb_phy == 0 || pos_phy == 0 || z_phy == 0 || w <= 0 || h <= 0 ||
			stride < (uint32_t)w * 4u || (stride & 3u) != 0 ||
			z_stride < (uint32_t)w * 4u || (z_stride & 3u) != 0)
		return G2D_ERR_FAILED;
	uint32_t split = b->hdr.xform_unif_dwords;
	uint32_t runif = b->hdr.raster_unif_dwords;
	if(!unif || num_uniforms < split + runif)
		return G2D_ERR_NOT_SUPPORTED;
	uint64_t vout_bytes = (uint64_t)nverts * b->vout_stride * 4u;
	uint64_t attr_bytes = (uint64_t)nverts * b->attr_stride * 4u;
	uint64_t fb_bytes = (uint64_t)(h - 1) * stride + (uint64_t)w * 4u;
	uint64_t z_bytes = (uint64_t)(h - 1) * z_stride + (uint64_t)w * 4u;
	if(vout_bytes > M4_G3D_VOUT_BYTES || attr_bytes > 0xffffffffULL ||
			fb_bytes > 0xffffffffULL || z_bytes > 0xffffffffULL)
		return G2D_ERR_NOT_SUPPORTED;

	if(!bsp_m4_gpu_lock())
		return G2D_ERR_NOT_SUPPORTED;
	if(!g3d_ensure_buffers()) {
		bsp_m4_gpu_unlock();
		return G2D_ERR_NOT_SUPPORTED;
	}
	int32_t result = G2D_ERR_NOT_SUPPORTED;
	/* sync fences: a frame-boundary clear, a different target or a full
	   queue must land the pending draws before this one is built */
	if(g_qn != 0 && (first_frame || fb_phy != g_qfb || z_phy != g_qz ||
			g_qn >= M4_G3D_QMAX)) {
		int32_t fr = g3d_q_flush_locked();
		if(fr != G2D_OK) {
			bsp_m4_gpu_unlock();
			return fr;
		}
	}
	uint64_t vout_va = m4_kllm_bind(M4_KLLM_VA_VOUT,
			(uint64_t)g_vout_phy, (uint32_t)vout_bytes);
	/* the client reuses its pos staging canvas every draw: snapshot the
	   attributes into the daemon arena so pending draws keep their own
	   copy.  Oversized/unmappable staging falls back to a synchronous
	   direct bind (immediate). */
	uint64_t attr_va = 0;
	uint32_t attr_off = 0;
	int immediate = 0;
	if(attr_bytes <= 0x200000u - M4_G3D_SUB_PAGE) {
		if(g_qn != 0 &&
				g_attr_used + (uint32_t)attr_bytes > g_attr_cap) {
			int32_t fr = g3d_q_flush_locked();
			if(fr != G2D_OK) {
				result = fr;
				goto done;
			}
		}
		if(g3d_arena_grow(&g_attr_cpu, &g_attr_phy, &g_attr_cap,
				g_attr_used + (uint32_t)attr_bytes)) {
			uint32_t msz = 0;
			void* src = m4_g3d_map_phy_cached(&g_q_map,
					M4_G3D_Q_POS_VA, pos_phy,
					(uint32_t)attr_bytes, &msz);
			if(src != NULL) {
				memcpy(g_attr_cpu + g_attr_used, src,
						(size_t)attr_bytes);
				(void)sys_cache_op(g_attr_cpu + g_attr_used,
						(uint32_t)attr_bytes, SYS_CACHE_OP_CLEAN);
				__asm__ volatile("dsb sy" ::: "memory");
				uint64_t base = m4_kllm_bind(M4_KLLM_VA_ATTR,
						(uint64_t)g_attr_phy, g_attr_cap);
				if(base != 0) {
					attr_off = g_attr_used;
					attr_va = base + attr_off;
				}
			}
		}
	}
	if(attr_va == 0) {
		if(g_qn != 0) {
			int32_t fr = g3d_q_flush_locked();
			if(fr != G2D_OK) {
				result = fr;
				goto done;
			}
		}
		immediate = 1;
		attr_va = m4_kllm_bind(M4_KLLM_VA_ATTR,
				(uint64_t)pos_phy, (uint32_t)attr_bytes);
	}
	uint64_t fb_va = m4_kllm_bind(M4_KLLM_VA_FB,
			(uint64_t)fb_phy, (uint32_t)fb_bytes);
	uint64_t z_va = m4_kllm_bind(M4_KLLM_VA_DEPTH,
			(uint64_t)z_phy, (uint32_t)z_bytes);
	if(!vout_va || !attr_va || !fb_va || !z_va)
		goto done;

	/* soft-texture raster: the raster kernel reads RGBA8 texels from SSBOs at
	   bindings 4+unit; bind each referenced unit into its CL VA slot. */
	uint64_t tex_va[4] = {0, 0, 0, 0};
	uint32_t key_off = 0, bin_off = 0;
	uint32_t key_resv = 0, bin_resv = 0;
	const m4_pgl_kernel2_t *rk = &b->kern[1];
	const g2d_pgl_ctex_t *c = (const g2d_pgl_ctex_t *)ctex;
	for(uint32_t i = 0; i < rk->resource_count; i++) {
		uint32_t rb = rk->resource_binding[i];
		if(rb < 4u)
			continue;   /* fixed SSBOs / params page */
		uint32_t unit = rb - 4u;
		if(unit >= 4u || !c || c->ctex_phy[unit] == 0 ||
				c->ctex_w[unit] == 0 || c->ctex_h[unit] == 0 ||
				c->ctex_tiling[unit] != 0)
			goto done;
		uint32_t sw = c->ctex_stride[unit] ? c->ctex_stride[unit] :
				c->ctex_w[unit] * 4u;
		if(sw < c->ctex_w[unit] * 4u || (sw & 3u) != 0)
			goto done;
		uint64_t bytes = (uint64_t)sw * c->ctex_h[unit];
		if(bytes == 0 || bytes > 0xffffffffULL)
			goto done;
		if(g_qn != 0 && g_qtex[unit] != 0 &&
				g_qtex[unit] != c->ctex_phy[unit]) {
			/* pending jobs hold this slot's old VA: land them before
			   the remap; this draw then runs synchronously because
			   its arena regions were reserved pre-flush */
			int32_t fr = g3d_q_flush_locked();
			if(fr != G2D_OK) {
				result = fr;
				goto done;
			}
			immediate = 1;
		}
		tex_va[unit] = m4_kllm_bind(M4_KLLM_VA_CL0 + unit,
				(uint64_t)c->ctex_phy[unit], (uint32_t)bytes);
		if(!tex_va[unit])
			goto done;
		if(!immediate)
			g_qtex[unit] = c->ctex_phy[unit];
	}
	/* frame-boundary clear rides the batch as job 0 (CLEAR2's bindings are
	   1=fb 2=depth 0=clear-uniform buffer, so the params struct stays in
	   g_cunif and only its VA is bound; CL0+10 is free of g3d's tex/key/bin
	   slots).  Staged here, attached at enqueue/dispatch below. */
	struct agx_kjob cj;
	int hasclear = 0;
	if(first_frame) {
		uint32_t c = clear_rgba;
		uint32_t px = (c & 0xff000000u) | ((c & 0x000000ffu) << 16) |
				(c & 0x0000ff00u) | ((c & 0x00ff0000u) >> 16);
		struct agx_clear2_params cp = {
			.w = (uint32_t)w, .h = (uint32_t)h,
			.fb_stride = stride / 4u,
			.z_stride = z_stride / 4u,
			.fb_color = px, .z_color = 0xffffffffu,
			.flags = 3u
		};
		memset(g_cunif_cpu, 0, M4_G3D_UNIF_BYTES);
		memcpy(g_cunif_cpu, &cp, sizeof(cp));
		g3d_unif_publish(g_cunif_cpu);
		uint64_t cu_va = m4_kllm_bind(M4_KLLM_VA_CL0 + 10,
				(uint64_t)g_cunif_phy, M4_G3D_UNIF_BYTES);
		if(!cu_va)
			goto done;
		memset(&cj, 0, sizeof(cj));
		cj.shader_id = AGX_SHADER_CLEAR2;
		cj.gx = ((uint32_t)w + 7u) / 8u;
		cj.gy = ((uint32_t)h + 7u) / 8u;
		cj.gz = 1;
		cj.res_va[0] = cu_va;
		cj.res_va[1] = fb_va;
		cj.res_va[2] = z_va;
		hasclear = 1;
	}

	struct agx_kjob jobs[3];
	memset(jobs, 0, sizeof(jobs));
	uint32_t lanes = b->kern[0].local[0] * b->kern[0].local[1] *
			b->kern[0].local[2];
	jobs[0].shader_id = p->sid[0];
	jobs[0].gx = (nverts + lanes - 1u) / lanes;
	jobs[0].gy = 1;
	jobs[0].gz = 1;
	jobs[0].params = unif;
	jobs[0].params_size = split * 4u;
	jobs[0].res_va[0] = vout_va;
	jobs[0].res_va[1] = attr_va;
	uint32_t ntris = nverts / 3u;
	uint32_t kind = b->hdr.geom_kind;
	jobs[1].shader_id = p->sid[1];
	if(kind == 7u) {
		/* pixel-ordered: one lane per pixel (tpw 0) or per tpw x tpw
		   pixel block (tpw 2/4); a 16x16-lane workgroup covers a
		   (16*tpw)-sized tile.  When the client supplies a valid
		   dispatch window the grid covers only that sub-rectangle
		   (the kernel maps window coordinates back via uDispatchOffset). */
		uint32_t dw = (uint32_t)w, dh = (uint32_t)h;
		if(ext != NULL) {
			const g2d_pgl_ext_t *e = (const g2d_pgl_ext_t *)ext;
			if(e->dispatch_w > 0 && e->dispatch_h > 0 &&
					e->dispatch_x >= 0 && e->dispatch_y >= 0 &&
					e->dispatch_x <= w && e->dispatch_y <= h &&
					e->dispatch_w <= w - e->dispatch_x &&
					e->dispatch_h <= h - e->dispatch_y) {
				dw = (uint32_t)e->dispatch_w;
				dh = (uint32_t)e->dispatch_h;
			}
		}
		uint32_t blk = b->hdr.geom_tpw ? b->hdr.geom_tpw : 1u;
		uint32_t span = 16u * blk;
		jobs[1].gx = (dw + span - 1u) / span;
		jobs[1].gy = (dh + span - 1u) / span;
	} else {
		uint32_t tpw = b->hdr.geom_tpw ? b->hdr.geom_tpw : 1u;
		jobs[1].gx = (ntris + tpw - 1u) / tpw;
		jobs[1].gy = 1;
	}
	jobs[1].gz = 1;
	/* kind 6: one raster kernel, dispatched twice with the daemon-patched
	   uPass uniform (0 = depth prepass, 1 = colour pass).  kind 7: the same
	   double-dispatch rides the pixel-ordered binning (0 = scatter bin pass,
	   one lane per triangle on a ceil(ntris/256) grid, atomicOr'ing candidate
	   bits into the bin buffer; 1 = ordered colour walk on the pixel-tile
	   grid); when the bin buffer would not fit or could not be allocated, a
	   single dispatch with uPass 2 walks every triangle instead. */
	uint32_t p0[64], p1[64];
	const uint32_t *rparams = (const uint32_t *)unif + split;
	int dual = 0;
	/* Scatter binning applies ONLY to the GLES pixel-ordered texcol kernel,
	   identified by the uScatter marker uniform right after uPass (runif ==
	   reserved+2; the serializer guarantees that layout): that kernel never
	   depth-tests, so binding 2 is pure bin storage and the daemon substitutes
	   its own zeroed bin buffer.  Older GLES builds (uPass last, runif ==
	   reserved+1) keep the legacy per-tile GATHER bin pass on the pixel grid
	   in the client depth slot, and the Vulkan pix_ord kernel (uDispatchOffset
	   after uPass, runif == reserved+3) does too — a depth-tested Vulkan draw
	   must NOT lose its depth. */
	int scatter = (kind == 7u && runif == b->reserved + 2u);
	if(kind == 6u || kind == 7u || kind == 8u) {
		if(runif == 0 || b->reserved >= runif)
			goto done;
		memset(p0, 0, sizeof(p0));
		memset(p1, 0, sizeof(p1));
		memcpy(p0, rparams, (size_t)runif * 4u);
		memcpy(p1, rparams, (size_t)runif * 4u);
		if(kind == 6u) {
			p0[b->reserved] = 0u;
			p1[b->reserved] = 1u;
			dual = 1;
		} else if(kind == 8u) {
			/* Race-free two-pass colour tile: a daemon-owned CACHED key
			   canvas cleared to FAR (0xFFFFFFFF) each draw; pass 0
			   atomicMin's packed (depth16|tri16) keys, pass 1 writes fb
			   only for the unique winning workgroup.  Few-triangle draws
			   get gy row bands (uBands) so a screen-filling triangle
			   keeps full pixel parallelism instead of serialising across
			   64 lanes in ntris workgroups. */
			uint64_t key_bytes = (uint64_t)w * (uint64_t)h * 4u;
			uint32_t bands = (ntris < 64u) ?
				(uint32_t)((h + 7) / 8) : 1u;
			if(key_bytes > M4_G3D_KEY_MAX) {
				result = G2D_ERR_FAILED;
				goto done;
			}
			/* per-draw region in the shared key arena: a grow must land
			   pending draws first, and this draw then runs synchronously
			   (its attr region was reserved pre-flush) */
			if(g_qn != 0 &&
					g_key_used + (uint32_t)key_bytes > g_key_cap) {
				int32_t fr = g3d_q_flush_locked();
				if(fr != G2D_OK) {
					result = fr;
					goto done;
				}
				immediate = 1;
			}
			/* pre-reserve a whole queue's worth of regions on the first
			   grow so a mid-batch grow never breaks frame aggregation */
			if(!g3d_arena_grow(&g_key_cpu, &g_key_phy, &g_key_cap,
					g_key_used == 0 ?
					(uint32_t)key_bytes * M4_G3D_QMAX :
					g_key_used + (uint32_t)key_bytes) ||
					g_key_cpu == NULL) {
				result = G2D_ERR_FAILED;
				goto done;
			}
			key_off = g_key_used;
			key_resv = (uint32_t)key_bytes;
			memset(g_key_cpu + key_off, 0xFF, (size_t)key_bytes);
			(void)sys_cache_op(g_key_cpu + key_off, (uint32_t)key_bytes,
					SYS_CACHE_OP_CLEAN);
			__asm__ volatile("dsb sy" ::: "memory");
			jobs[1].gy = bands;
			p0[b->reserved] = 0u;
			p1[b->reserved] = 1u;
			p0[b->reserved + 1u] = bands;
			p1[b->reserved + 1u] = bands;
			dual = 1;
		} else {
			uint64_t tiles = (uint64_t)((w + 15) / 16) *
				(uint64_t)((h + 15) / 16);
			uint64_t chunks = (ntris + 2047u) / 2048u;
			int bin_ready;
			if(scatter) {
				/* Scatter bin pass only SETS bits (atomicOr), so the
				   daemon-owned bin buffer starts zeroed every draw:
				   cached memset + clean + dsb ahead of the batch.
				   Layout: tiles*(64*chunks) mask words + tiles
				   summary words; chunks capped at 32 (one summary
				   bit each).  Too big / alloc failure -> uPass 2. */
				bin_ready = 0;
				if(chunks <= 32u) {
					uint64_t bin_bytes = tiles * (64u * chunks + 1u) * 4u;
					if(bin_bytes <= M4_G3D_BIN_MAX) {
						if(g_qn != 0 &&
								g_bin_used + (uint32_t)bin_bytes > g_bin_cap) {
							int32_t fr = g3d_q_flush_locked();
							if(fr != G2D_OK) {
								result = fr;
								goto done;
							}
							immediate = 1;
						}
						/* pre-reserve a whole queue's worth of regions on
						   the first grow: a mid-batch grow would land the
						   pending draws and break frame aggregation */
						if(g3d_arena_grow(&g_bin_cpu, &g_bin_phy, &g_bin_cap,
								g_bin_used == 0 ?
								(uint32_t)bin_bytes * M4_G3D_QMAX :
								g_bin_used + (uint32_t)bin_bytes) &&
								g_bin_cpu != NULL) {
							bin_off = g_bin_used;
							bin_resv = (uint32_t)bin_bytes;
							memset(g_bin_cpu + bin_off, 0, (size_t)bin_bytes);
							(void)sys_cache_op(g_bin_cpu + bin_off,
									(uint32_t)bin_bytes, SYS_CACHE_OP_CLEAN);
							__asm__ volatile("dsb sy" ::: "memory");
							bin_ready = 1;
						}
					}
				}
			} else {
				/* Legacy gather bin pass (old GLES builds and Vulkan
				   pix_ord) in the client depth slot: it publishes every
				   word, so no zeroing is needed there. */
				bin_ready = (tiles * 64u * chunks * 4u <= z_bytes);
			}
			if(bin_ready) {
				p0[b->reserved] = 0u;
				p1[b->reserved] = 1u;
				if(scatter) {
					/* uScatter marker (reserved+1): enables the colour
					   pass's per-tile summary skip. */
					p0[b->reserved + 1u] = 1u;
					p1[b->reserved + 1u] = 1u;
				}
				dual = 1;
			} else {
				p0[b->reserved] = 2u;
			}
		}
		jobs[1].params = p0;
	} else {
		jobs[1].params = rparams;
	}
	jobs[1].params_size = runif * 4u;
	jobs[1].res_va[0] = fb_va;
	jobs[1].res_va[1] = vout_va;
	jobs[1].res_va[2] = z_va;
	if(dual && kind == 8u) {
		/* The two-pass tile resolves into this draw's region of the
		   daemon-owned CACHED key arena, not the client depth slot;
		   jobs[2] inherits the binding through the copy below. */
		uint64_t key_va = m4_kllm_bind(M4_KLLM_VA_BIN, g_key_phy, g_key_cap);
		if(!key_va) {
			result = G2D_ERR_FAILED;
			goto done;
		}
		jobs[1].res_va[2] = key_va + key_off;
	}
	if(dual && scatter) {
		/* The scatter kernel bins into this draw's region of the daemon
		   bin arena, not the client depth slot (too small for large
		   draws).  CL0+9 keeps it distinct from the key arena's BIN slot
		   so a mixed queued frame can hold both mappings at once; g3d
		   textures only use CL0..CL0+3 and bsp_cl flushes before binding
		   CL slots.  jobs[2] inherits the binding through the copy. */
		uint64_t bin_va = m4_kllm_bind(M4_KLLM_VA_CL0 + 9,
				g_bin_phy, g_bin_cap);
		if(!bin_va)
			goto done;
		jobs[1].res_va[2] = bin_va + bin_off;
	}
	for(uint32_t i = 0; i < rk->resource_count; i++) {
		uint32_t rb = rk->resource_binding[i];
		if(rb >= 4u)
			jobs[1].res_va[rb] = tex_va[rb - 4u];
	}
	uint32_t njobs = 2;
	if(dual) {
		jobs[2] = jobs[1];
		jobs[2].params = p1;
		njobs = 3;
		if(scatter) {
			/* Scatter bin pass runs one lane per triangle: its grid
			   is ceil(ntris/256) x 1 while the colour pass (jobs[2])
			   keeps the pixel-tile grid copied above. */
			jobs[1].gx = (ntris + 255u) / 256u;
			jobs[1].gy = 1;
		}
	}
	if(!immediate) {
		/* Queue the draw for the frame's single Work.  The client reuses
		   its uniform canvas next draw, so snapshot the blob and repoint
		   the jobs at the entry-owned copies (the arena VAs baked above
		   stay mapped until flush). */
		g3d_qentry_t* e = &g_q[g_qn];
		memcpy(e->ublob, unif, (size_t)(split + runif) * 4u);
		memcpy(e->p0, p0, sizeof(p0));
		memcpy(e->p1, p1, sizeof(p1));
		e->jobs[0] = jobs[0];
		e->jobs[0].params = e->ublob;
		e->jobs[1] = jobs[1];
		e->jobs[1].params = dual ? (const void*)e->p0 :
				(const void*)(e->ublob + split);
		e->njobs = 2;
		if(dual) {
			e->jobs[2] = jobs[2];
			e->jobs[2].params = e->p1;
			e->njobs = 3;
		}
		g_qn++;
		g_qfb = fb_phy;
		g_qz = z_phy;
		if(hasclear) {
			g_qclear = cj;
			g_qclear_on = 1;
		}
		g_attr_used += (uint32_t)attr_bytes;
		g_key_used += key_resv;
		g_bin_used += bin_resv;
	} else {
		struct agx_kjob ij[4];
		uint32_t in = 0;
		if(hasclear)
			ij[in++] = cj;
		for(uint32_t j = 0; j < njobs; j++)
			ij[in++] = jobs[j];
		int rc = agx_dispatch_kllm(ij, in);
		g_attr_used = g_key_used = g_bin_used = 0;
		if(rc != AGX_OK) {
			klog("m4 g3d: v2 batch fail n=%u rc=%d\n", nverts, rc);
			result = g3d_result(rc);
			goto done;
		}
	}
	result = G2D_OK;
done:
	bsp_m4_gpu_unlock();
	return result;
}

int32_t bsp_g3d_draw(ewokos_addr_t fb_phy, int32_t w, int32_t h,
		uint32_t stride, uint32_t fmt, uint32_t mode, uint32_t nverts,
		ewokos_addr_t pos_phy, ewokos_addr_t col_phy, uint32_t fs_id,
		uint32_t color, int32_t rb_swap, uint32_t depth_func,
		int32_t depth_mask, int32_t blend_en, int32_t cull_en,
		ewokos_addr_t z_phy, uint32_t z_stride, uint8_t first_frame,
		uint32_t clear_rgba, float clear_z, const void *ext,
		const void *tex, int32_t prog_handle, const void *unif,
		uint32_t num_uniforms, const void *ctex)
{
	(void)fs_id; (void)color; (void)rb_swap; (void)depth_func;
	(void)depth_mask; (void)blend_en; (void)cull_en; (void)clear_z;
	(void)tex;

	if(fmt != G2D_PGL_FMT_RGBA8 || mode != G2D_PGL_MODE_TRIANGLES ||
			prog_handle < 0 || prog_handle >= M4_G3D_MAX_PROGS ||
			!g_progs[prog_handle].used)
		return G2D_ERR_NOT_SUPPORTED;
	if(g_progs[prog_handle].v2)
		return bsp_g3d_draw_v2(prog_handle, fb_phy, w, h, stride, fmt,
				mode, nverts, pos_phy, z_phy, z_stride, first_frame,
				clear_rgba, unif, num_uniforms, ctex, ext);
	const m4_pgl_blob_t b = g_progs[prog_handle].b;
	if(b.geom_kind == 0)
		return bsp_g3d_draw_fs(&b, fb_phy, w, h, stride, fmt, mode,
				unif, num_uniforms, ctex);
	if(nverts == 0 || (nverts % 3u) != 0 || nverts > M4_PGL_MAX_VERTS)
		return G2D_ERR_NOT_SUPPORTED;
	if(fb_phy == 0 || pos_phy == 0 || w <= 0 || h <= 0 ||
			stride < (uint32_t)w * 4u || (stride & 3u) != 0)
		return G2D_ERR_FAILED;

	uint32_t xk = b.xform_shader;
	uint32_t rk = b.raster_shader;
	int fused_kind = 0;
	if(xk == M4_PGL_SHADER_XFORM_COLOR &&
			rk == M4_PGL_SHADER_RASTER)
		fused_kind = 1;
	/* Texcol (ImGui) uses the standalone xform_texcol + raster_texcol blobs.
	 * NOTE: both the fused and standalone vendored texcol blobs render the
	 * HUD too dark (framebuffer-verified); their codegen diverges from the
	 * live geom_raster_texcol source the CPU interpreter runs correctly.
	 * Do NOT decline texcol here: a backend G2D_ERR_NOT_SUPPORTED latches
	 * the GPU off process-wide in pgl_g3d and crashes mixed GPU/CPU frames.
	 * The brightness fix belongs client-side (engine per-draw CPU decline). */
	int use_depth = (rk != M4_PGL_SHADER_RASTER_TEXCOL);
	int textured = (rk == M4_PGL_SHADER_RASTER_TEX ||
			rk == M4_PGL_SHADER_RASTER_TEXCOL);
	int instanced = (xk == M4_PGL_SHADER_XFORM_INST ||
			xk == M4_PGL_SHADER_XFORM_INSTLIT);
	int texcol = (xk == M4_PGL_SHADER_XFORM_TEXCOL);

	if(use_depth && (z_phy == 0 || z_stride != stride))
		return G2D_ERR_NOT_SUPPORTED;
	if(xk == M4_PGL_SHADER_XFORM_COLOR ||
			xk == M4_PGL_SHADER_XFORM_LIT ||
			instanced) {
		if(col_phy == 0)
			return G2D_ERR_NOT_SUPPORTED;
	}
	if((textured || instanced) && ctex == NULL)
		return G2D_ERR_NOT_SUPPORTED;
	if(!unif || num_uniforms < b.xform_unif_dwords ||
			b.xform_unif_dwords + b.raster_unif_dwords > num_uniforms)
		return G2D_ERR_NOT_SUPPORTED;

	uint32_t pos_bytes;
	if(xk == M4_PGL_SHADER_XFORM_TEX)
		pos_bytes = nverts * 24u;
	else if(texcol)
		pos_bytes = nverts * 40u;
	else if(instanced)
		pos_bytes = nverts * 16u;
	else
		pos_bytes = nverts * 12u;
	uint32_t col_bytes = nverts * 12u;
	if(xk == M4_PGL_SHADER_XFORM_COLOR &&
			b.xform_unif_dwords > 19u &&
			((const uint32_t *)unif)[19] != 0u)
		col_bytes = nverts * 16u;
	uint32_t vout_bytes = nverts * (texcol ? 48u : 32u);
	uint32_t fb_bytes = (uint32_t)((uint64_t)(h - 1) * stride +
			(uint64_t)w * 4u);
	uint32_t z_bytes = (uint32_t)((uint64_t)(h - 1) * z_stride +
			(uint64_t)w * 4u);
	if(vout_bytes > M4_G3D_VOUT_BYTES)
		return G2D_ERR_NOT_SUPPORTED;

	uint64_t tex_phy = 0;
	uint32_t tex_bytes = 0;
	if(ctex) {
		const g2d_pgl_ctex_t *c = (const g2d_pgl_ctex_t *)ctex;
		tex_phy = (uint64_t)c->ctex_phy[0];
		uint32_t s = c->ctex_stride[0] ? c->ctex_stride[0] :
				c->ctex_w[0] * 4u;
		tex_bytes = s * (c->ctex_h[0] ? c->ctex_h[0] : 1u);
		if((textured || instanced) &&
				(tex_phy == 0 || tex_bytes == 0 ||
				 c->ctex_tiling[0] != 0))
			return G2D_ERR_NOT_SUPPORTED;
	}

	if(!bsp_m4_gpu_lock())
		return G2D_ERR_NOT_SUPPORTED;
	if(!g3d_ensure_buffers()) {
		bsp_m4_gpu_unlock();
		return G2D_ERR_NOT_SUPPORTED;
	}

	/* v1/fused dispatches run synchronously on the legacy slots: land
	   pending v2 draws first so the target ordering stays intact */
	if(g3d_q_flush_locked() != G2D_OK) {
		bsp_m4_gpu_unlock();
		return G2D_ERR_FAILED;
	}
	int32_t result = G2D_ERR_NOT_SUPPORTED;
	uint32_t split = b.xform_unif_dwords;
	uint32_t xunif = b.xform_unif_dwords;
	uint32_t runif = b.raster_unif_dwords;
	uint8_t *xucp = g_xunif_cpu;
	uint8_t *rucp = g_runif_cpu;

	/* Stage the xform/raster uniform regions into separate DMA buffers so a
	   fused batch can run both launches without overwriting shared state; the
	   fused kernels consume the concatenated blob from one buffer. */
	if(fused_kind) {
		xucp = g_funif_cpu;
		rucp = g_funif_cpu + split * 4u;
		memset(xucp, 0, M4_G3D_UNIF_BYTES);
		if(xunif + runif > M4_G3D_UNIF_BYTES / 4u)
			goto done;
		memcpy(xucp, unif, (xunif + runif) * 4u);
	} else {
		memset(g_xunif_cpu, 0, M4_G3D_UNIF_BYTES);
		if(xunif > 0)
			memcpy(g_xunif_cpu, unif, xunif * 4u);
		memset(g_runif_cpu, 0, M4_G3D_UNIF_BYTES);
		if(runif > 0)
			memcpy(g_runif_cpu, (const uint32_t *)unif + split, runif * 4u);
	}

	/* Parallelise large low-poly triangles (see M4_G3D_SUB_* above). */
	if(xk == M4_PGL_SHADER_XFORM_COLOR && !textured && !instanced &&
			!texcol && b.xform_unif_dwords >= 20u &&
			b.raster_unif_dwords >= 5u &&
			(nverts / 3u) < M4_G3D_SUB_MAX_TRIS &&
			g_sub_pos_phy != 0 && g_sub_col_phy != 0) {
		const uint32_t ntris = nverts / 3u;
		const uint32_t cs = ((const uint32_t *)unif)[19] ? 4u : 3u;
		uint32_t pmap_size = 0, cmap_size = 0;
		void* pmap = m4_g3d_map_phy_cached(&g_sub_map_pos,
				M4_G3D_SUB_POS_VA, pos_phy,
				nverts * 12u, &pmap_size);
		void* cmap = pmap ? m4_g3d_map_phy_cached(&g_sub_map_col,
				M4_G3D_SUB_COL_VA, col_phy,
				nverts * cs * 4u, &cmap_size) : NULL;
		if(pmap && cmap) {
			const float* sp = (const float*)pmap;
			const float* sc = (const float*)cmap;
			const float* m = (const float*)unif;
			uint8_t splits[M4_G3D_SUB_MAX_TRIS];
			uint32_t total = 0;
			int any = 0;
			for(uint32_t t = 0; t < ntris; t++) {
				const float* p0 = sp + (size_t)(t * 3u + 0u) * 3u;
				const float* p1 = sp + (size_t)(t * 3u + 1u) * 3u;
				const float* p2 = sp + (size_t)(t * 3u + 2u) * 3u;
				float x0, y0, x1, y1, x2, y2;
				uint32_t s = 1u;
				if(m4_g3d_project(m, (float)w, (float)h, p0, &x0, &y0) &&
				   m4_g3d_project(m, (float)w, (float)h, p1, &x1, &y1) &&
				   m4_g3d_project(m, (float)w, (float)h, p2, &x2, &y2)) {
					float minx = x0 < x1 ? (x0 < x2 ? x0 : x2) : (x1 < x2 ? x1 : x2);
					float maxx = x0 > x1 ? (x0 > x2 ? x0 : x2) : (x1 > x2 ? x1 : x2);
					float miny = y0 < y1 ? (y0 < y2 ? y0 : y2) : (y1 < y2 ? y1 : y2);
					float maxy = y0 > y1 ? (y0 > y2 ? y0 : y2) : (y1 > y2 ? y1 : y2);
					float dx = maxx - minx, dy = maxy - miny;
					float d = dx > dy ? dx : dy;
					if(d > M4_G3D_SUB_TILE) {
						s = (uint32_t)((d + M4_G3D_SUB_TILE - 1.0f) /
								M4_G3D_SUB_TILE);
						if(s < 2u) s = 2u;
						if(s > M4_G3D_SUB_MAX_SPLIT) s = M4_G3D_SUB_MAX_SPLIT;
					}
				}
				while(s > 1u && total + 3u * s * s > M4_G3D_SUB_MAX_VERTS)
					s--;
				if(s == 1u && total + 3u > M4_G3D_SUB_MAX_VERTS)
					s = 1u; /* cannot exceed with ntris < 256 */
				splits[t] = (uint8_t)s;
				total += 3u * s * s;
				if(s > 1u) any = 1;
			}
			if(any && total <= M4_G3D_SUB_MAX_VERTS) {
				uint32_t outv = 0;
				for(uint32_t t = 0; t < ntris; t++) {
					const float* p0 = sp + (size_t)(t * 3u + 0u) * 3u;
					const float* p1 = sp + (size_t)(t * 3u + 1u) * 3u;
					const float* p2 = sp + (size_t)(t * 3u + 2u) * 3u;
					const float* c0 = sc + (size_t)(t * 3u + 0u) * cs;
					const float* c1 = sc + (size_t)(t * 3u + 1u) * cs;
					const float* c2 = sc + (size_t)(t * 3u + 2u) * cs;
					uint32_t s = splits[t];
					for(uint32_t i = 0; i < s; i++) {
						for(uint32_t j = 0; j < s - i; j++) {
							m4_g3d_sub_vertex(p0, p1, p2, c0, c1, c2,
									cs, i, j, s, &outv);
							m4_g3d_sub_vertex(p0, p1, p2, c0, c1, c2,
									cs, i + 1u, j, s, &outv);
							m4_g3d_sub_vertex(p0, p1, p2, c0, c1, c2,
									cs, i, j + 1u, s, &outv);
							if(i + j + 2u <= s) {
								m4_g3d_sub_vertex(p0, p1, p2, c0, c1, c2,
										cs, i + 1u, j, s, &outv);
								m4_g3d_sub_vertex(p0, p1, p2, c0, c1, c2,
										cs, i + 1u, j + 1u, s, &outv);
								m4_g3d_sub_vertex(p0, p1, p2, c0, c1, c2,
										cs, i, j + 1u, s, &outv);
							}
						}
					}
				}
				if(outv == total) {
					sys_cache_op(g_sub_pos_cpu, outv * 12u,
							SYS_CACHE_OP_CLEAN);
					sys_cache_op(g_sub_col_cpu, outv * cs * 4u,
							SYS_CACHE_OP_CLEAN);
					__asm__ volatile("dsb sy" ::: "memory");
					((uint32_t *)xucp)[18] = outv; /* uVertCount */
					((uint32_t *)rucp)[3] = 0u;     /* uTriFirst */
					((uint32_t *)rucp)[4] = outv / 3u; /* uTriCount */
					nverts = outv;
					pos_bytes = nverts * 12u;
					col_bytes = nverts * cs * 4u;
					vout_bytes = nverts * 32u;
					pos_phy = g_sub_pos_phy;
					col_phy = g_sub_col_phy;
				}
			}
		}
	}

	int ok = 1;
	if(fused_kind == 1) {
		/* fused color kernel: binding1=pos (VOUT), binding3=col (TEX) */
		ok &= bind_buf(AGX_BUF_VOUT, (uint64_t)pos_phy, pos_bytes);
		ok &= bind_buf(AGX_BUF_TEX, (uint64_t)col_phy, col_bytes);
		ok &= bind_buf(AGX_BUF_FB, fb_phy, fb_bytes);
		ok &= bind_buf(AGX_BUF_DEPTH, z_phy, z_bytes);
		ok &= bind_buf(AGX_BUF_UNIFORM_R, (uint64_t)g_funif_phy,
				M4_G3D_UNIF_BYTES);
	} else if(fused_kind == 2) {
		/* fused texcol kernel: binding1=attr (VOUT slot), binding3=tex */
		ok &= bind_buf(AGX_BUF_VOUT, (uint64_t)pos_phy, pos_bytes);
		ok &= bind_buf(AGX_BUF_TEX, tex_phy, tex_bytes);
		ok &= bind_buf(AGX_BUF_FB, fb_phy, fb_bytes);
		ok &= bind_buf(AGX_BUF_UNIFORM_R, (uint64_t)g_funif_phy,
				M4_G3D_UNIF_BYTES);
	} else {
		ok &= bind_buf(AGX_BUF_VOUT, (uint64_t)g_vout_phy, vout_bytes);
		ok &= bind_buf(AGX_BUF_POS, (uint64_t)pos_phy, pos_bytes);
		if(xk == M4_PGL_SHADER_XFORM_COLOR ||
				xk == M4_PGL_SHADER_XFORM_LIT ||
				instanced)
			ok &= bind_buf(AGX_BUF_ATTR2, (uint64_t)col_phy, col_bytes);
		if(instanced)
			ok &= bind_buf(AGX_BUF_GEAR, tex_phy, tex_bytes);
		ok &= bind_buf(AGX_BUF_FB, fb_phy, fb_bytes);
		if(use_depth)
			ok &= bind_buf(AGX_BUF_DEPTH, z_phy, z_bytes);
		if(textured)
			ok &= bind_buf(AGX_BUF_TEX, tex_phy, tex_bytes);
		ok &= bind_buf(AGX_BUF_UNIFORM_X, (uint64_t)g_xunif_phy,
				M4_G3D_UNIF_BYTES);
		ok &= bind_buf(AGX_BUF_UNIFORM_R, (uint64_t)g_runif_phy,
				M4_G3D_UNIF_BYTES);
	}
	if(first_frame) {
		uint32_t c = clear_rgba;
		uint32_t px = (c & 0xff000000u) | ((c & 0x000000ffu) << 16) |
				(c & 0x0000ff00u) | ((c & 0x00ff0000u) >> 16);
		struct agx_clear2_params p = {
			.w = (uint32_t)w, .h = (uint32_t)h,
			.fb_stride = stride / 4u,
			.z_stride = z_stride / 4u,
			.fb_color = px, .z_color = 0xffffffffu,
			.flags = use_depth ? 3u : 1u
		};
		memset(g_cunif_cpu, 0, M4_G3D_UNIF_BYTES);
		memcpy(g_cunif_cpu, &p, sizeof(p));
		ok &= bind_buf(AGX_BUF_UNIFORM_C, (uint64_t)g_cunif_phy,
				M4_G3D_UNIF_BYTES);
	}
	if(!ok)
		goto done;

	if(fused_kind) {
		g3d_unif_publish(g_funif_cpu);
	} else {
		g3d_unif_publish(g_xunif_cpu);
		g3d_unif_publish(g_runif_cpu);
	}
	if(first_frame)
		g3d_unif_publish(g_cunif_cpu);

	if(fused_kind) {
		struct agx_job fjobs[2];
		uint32_t fnj = 0;
		memset(fjobs, 0, sizeof(fjobs));
		if(first_frame) {
			fjobs[fnj].shader_id = AGX_SHADER_CLEAR2;
			fjobs[fnj].gx = (uint32_t)w;
			fjobs[fnj].gy = (uint32_t)h;
			fjobs[fnj].gz = 1;
			fnj++;
		}
		fjobs[fnj].shader_id = (fused_kind == 1) ?
				AGX_SHADER_FUSED_COLOR : AGX_SHADER_FUSED_TEXCOL;
		uint32_t ntris = nverts / 3u;
		if(fused_kind == 1) {
			uint32_t groups = (ntris + 255u) / 256u;
			fjobs[fnj].gx = groups * 16u;
		} else {
			fjobs[fnj].gx = ntris * 16u;
		}
		fjobs[fnj].gy = 16u;
		fjobs[fnj].gz = 1u;
		fjobs[fnj].lx = 16u;
		fjobs[fnj].ly = 16u;
		fjobs[fnj].lz = 1u;
		fnj++;
		int rc = agx_dispatch_batch(fjobs, fnj);
		if(rc != AGX_OK) {
			klog("m4 g3d: fused fail kind=%d xk=%u rk=%u rc=%d\n",
					fused_kind, xk, rk, rc);
			result = g3d_result(rc);
			goto done;
		}
		result = G2D_OK;
		goto done;
	}

	struct agx_job jobs[3];
	uint32_t nj = 0;
	memset(jobs, 0, sizeof(jobs));
	if(first_frame) {
		jobs[nj].shader_id = AGX_SHADER_CLEAR2;
		jobs[nj].gx = (uint32_t)w;
		jobs[nj].gy = (uint32_t)h;
		jobs[nj].gz = 1;
		nj++;
	}
	{
		uint32_t lx = b.xform_local[0], ly = b.xform_local[1],
				lz = b.xform_local[2];
		uint32_t lanes = lx * ly * lz;
		uint32_t groups = (nverts + lanes - 1u) / lanes;
		jobs[nj].shader_id = (int)xk;
		jobs[nj].gx = groups * lx;
		jobs[nj].gy = ly;
		jobs[nj].gz = lz;
		nj++;
	}
	{
		uint32_t lx = b.raster_local[0], ly = b.raster_local[1],
				lz = b.raster_local[2];
		uint32_t ntris = nverts / 3u;
		uint32_t groups = (rk == M4_PGL_SHADER_RASTER)
				? (ntris + lx * ly - 1u) / (lx * ly)
				: ntris;
		jobs[nj].shader_id = (int)rk;
		jobs[nj].gx = groups * lx;
		jobs[nj].gy = ly;
		jobs[nj].gz = lz;
		nj++;
	}
	{
		int rc = agx_dispatch_batch(jobs, nj);
		if(rc != AGX_OK) {
			klog("m4 g3d: batch fail n=%u xk=%u rk=%u rc=%d\n",
					nj, xk, rk, rc);
			result = g3d_result(rc);
			goto done;
		}
	}
	result = G2D_OK;
done:
	bsp_m4_gpu_unlock();
	return result;
}
