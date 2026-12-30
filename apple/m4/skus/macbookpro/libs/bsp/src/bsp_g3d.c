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
#include <ewoksys/dma.h>
#include <ewoksys/sys.h>
#include <ewoksys/syscall.h>
#include <pthread.h>
#include <stdint.h>
#include <string.h>
#include "bsp_m4_gpu.h"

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
#define M4_G3D_SUB_MAX_SPLIT 48u
#define M4_G3D_SUB_PAGE 16384ULL
#define M4_G3D_SUB_POS_VA 0x78000000ULL
#define M4_G3D_SUB_COL_VA 0x78200000ULL

typedef struct {
	int used;
	m4_pgl_blob_t b;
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
	ewokos_addr_t va = dma_alloc(M4_G3D_VOUT_BYTES);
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
static void g3d_unif_publish(void* p, uint32_t bytes)
{
	bytes = (bytes + 63u) & ~63u;
	if(bytes > 0 && bytes <= M4_G3D_UNIF_BYTES)
		(void)sys_cache_op(p, bytes, SYS_CACHE_OP_CLEAN);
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
	return G2D_ERR_FAILED;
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

int32_t bsp_g3d_program(const void *blob, uint32_t size)
{
	if(!blob || size < sizeof(m4_pgl_blob_t))
		return G2D_ERR_NOT_SUPPORTED;
	m4_pgl_blob_t b;
	memcpy(&b, blob, sizeof(b));
	if(b.magic != M4_PROG_MAGIC || b.version != M4_PROG_VERSION)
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
		const float* c2, uint32_t cs, float fu, float fv,
		uint32_t* outv)
{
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
	uint32_t copy = num_uniforms;
	if(copy > M4_G3D_UNIF_BYTES / 4u)
		copy = M4_G3D_UNIF_BYTES / 4u;
	uint32_t copy_pad = copy > M4_PGL_FS_TEXMETA_DWORD + 16u ?
			copy : M4_PGL_FS_TEXMETA_DWORD + 16u;
	memset(g_runif_cpu, 0, (size_t)copy_pad * 4u);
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
	g3d_unif_publish(g_runif_cpu, copy_pad * 4u);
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
	(void)ext; (void)tex;

	if(fmt != G2D_PGL_FMT_RGBA8 || mode != G2D_PGL_MODE_TRIANGLES ||
			prog_handle < 0 || prog_handle >= M4_G3D_MAX_PROGS ||
			!g_progs[prog_handle].used)
		return G2D_ERR_NOT_SUPPORTED;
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
	else if(xk == M4_PGL_SHADER_XFORM_TEXCOL &&
			rk == M4_PGL_SHADER_RASTER_TEXCOL)
		fused_kind = 2;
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
		if(xunif + runif > M4_G3D_UNIF_BYTES / 4u)
			goto done;
		memset(xucp, 0, (size_t)(xunif + runif) * 4u);
		memcpy(xucp, unif, (xunif + runif) * 4u);
	} else {
		if(xunif > 0) {
			memset(g_xunif_cpu, 0, (size_t)xunif * 4u);
			memcpy(g_xunif_cpu, unif, xunif * 4u);
		}
		if(runif > 0) {
			memset(g_runif_cpu, 0, (size_t)runif * 4u);
			memcpy(g_runif_cpu, (const uint32_t *)unif + split, runif * 4u);
		}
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
					float inv_s = 1.0f / (float)s;
					for(uint32_t i = 0; i < s; i++) {
						float fu0 = (float)i * inv_s;
						float fu1 = (float)(i + 1u) * inv_s;
						for(uint32_t j = 0; j < s - i; j++) {
							float fv0 = (float)j * inv_s;
							float fv1 = (float)(j + 1u) * inv_s;
							m4_g3d_sub_vertex(p0, p1, p2, c0, c1, c2,
									cs, fu0, fv0, &outv);
							m4_g3d_sub_vertex(p0, p1, p2, c0, c1, c2,
									cs, fu1, fv0, &outv);
							m4_g3d_sub_vertex(p0, p1, p2, c0, c1, c2,
									cs, fu0, fv1, &outv);
							if(i + j + 2u <= s) {
								m4_g3d_sub_vertex(p0, p1, p2, c0, c1, c2,
										cs, fu1, fv0, &outv);
								m4_g3d_sub_vertex(p0, p1, p2, c0, c1, c2,
										cs, fu1, fv1, &outv);
								m4_g3d_sub_vertex(p0, p1, p2, c0, c1, c2,
										cs, fu0, fv1, &outv);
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
		memset(g_cunif_cpu, 0, sizeof(p));
		memcpy(g_cunif_cpu, &p, sizeof(p));
		ok &= bind_buf(AGX_BUF_UNIFORM_C, (uint64_t)g_cunif_phy,
				M4_G3D_UNIF_BYTES);
	}
	if(!ok)
		goto done;

	if(fused_kind) {
		g3d_unif_publish(g_funif_cpu, (xunif + runif) * 4u);
	} else {
		g3d_unif_publish(g_xunif_cpu, xunif * 4u);
		g3d_unif_publish(g_runif_cpu, runif * 4u);
	}
	if(first_frame)
		g3d_unif_publish(g_cunif_cpu, sizeof(struct agx_clear2_params));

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
