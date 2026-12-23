/*
 * bsp_g3d.c - portablegl 3D offload for Strix Halo (gfx1151 compute).
 *
 * Supports both the fixed two-pass geometry kernels (xform + raster) and
 * fullscreen per-pixel compute shaders.  The wire blob is a standard
 * g2d_pgl_program_blob_t followed by [main code][xform code][trailer v2].
 */
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <ewoksys/dma.h>
#include <bsp/bsp_g3d.h>
#include <bsp/bsp_amdgpu_gpu.h>
#include <g2dclient/g2dclient.h>

#define BSP_G3D_MAX_PROGS 64
#define GFX1151_BLOB_TRAILER_MAGIC 0x35313147u
#define GFX1151_BLOB_TRAILER_VER   2u
#define GFX1151_KARG_BYTES         512u
#define GFX1151_MAX_UNIF_DWORDS    256u
#define GFX1151_MAX_VERTS          131072u

/* xform_texcol writes 12 floats per vertex (pos xy, z, w, uv, rgba4, pad2);
 * other geometry variants use 8 floats.  Size the scratch for the widest
 * layout so a full-size batch can never overflow the shared vout buffer. */
#define SCRATCH_VOUT_BYTES (GFX1151_MAX_VERTS * 64u)
#define SCRATCH_UNIF_BYTES 4096u

typedef struct __attribute__((packed)) {
	uint32_t magic;
	uint32_t version;
	uint32_t main_rsrc1;
	uint32_t main_rsrc2;
	uint32_t main_rsrc3;
	uint32_t xform_rsrc1;
	uint32_t xform_rsrc2;
	uint32_t xform_rsrc3;
	uint32_t main_kind;
	uint32_t xform_kind;
	uint32_t karg_bytes;
	uint32_t main_local[3];
	uint32_t xform_local[3];
	uint32_t main_unif_span;
	uint32_t xform_unif_span;
} gfx1151_blob_trailer_t;

typedef struct {
	uint64_t bufs[16];
	uint64_t unif;
	uint32_t tex_w[8];
	uint32_t tex_h[8];
	uint32_t tex_stride[8];
	uint32_t tex_filter[8];
	uint32_t tex_flags[8];
	uint32_t dim[16];
	uint32_t extra[38];
} __attribute__((packed)) pgl_karg_t;

typedef struct {
	int used;
	uint32_t* main_code;
	uint32_t main_words;
	uint32_t* xform_code;
	uint32_t xform_words;
	uint32_t main_rsrc[3];
	uint32_t xform_rsrc[3];
	uint32_t main_local[3];
	uint32_t xform_local[3];
	uint32_t geom_kind;
	uint32_t geom_tpw;
	uint32_t split_dwords;
	uint32_t main_unif_span;
	uint32_t xform_unif_span;
	uint32_t vout_stride;
	uint32_t attr_stride;
} g3d_prog_t;

static g3d_prog_t _progs[BSP_G3D_MAX_PROGS];
static pthread_mutex_t _g3d_lock = PTHREAD_MUTEX_INITIALIZER;

static int _scratch_ready;
static uint64_t _vout_gva;
static uint64_t _unif_gva;
static uint8_t* _unif_cpu;

static int32_t ensure_scratch(void) {
	if(_scratch_ready)
		return 0;
	ewokos_addr_t vv = dma_alloc(SCRATCH_VOUT_BYTES);
	if(vv == 0)
		return -1;
	ewokos_addr_t vp = dma_phy_addr(vv);
	if(vp == 0)
		return -1;
	uint64_t vg = bsp_amdgpu_gpu_map_phys((uint64_t)vp, SCRATCH_VOUT_BYTES);
	if(vg == 0)
		return -1;
	ewokos_addr_t uv = dma_alloc_cached(SCRATCH_UNIF_BYTES);
	if(uv == 0) {
		bsp_amdgpu_gpu_unmap_phys(vg);
		return -1;
	}
	ewokos_addr_t up = dma_phy_addr(uv);
	if(up == 0) {
		bsp_amdgpu_gpu_unmap_phys(vg);
		return -1;
	}
	uint64_t ug = bsp_amdgpu_gpu_map_phys((uint64_t)up, SCRATCH_UNIF_BYTES);
	if(ug == 0) {
		bsp_amdgpu_gpu_unmap_phys(vg);
		return -1;
	}
	_vout_gva = vg;
	_unif_gva = ug;
	_unif_cpu = (uint8_t*)(uintptr_t)uv;
	_scratch_ready = 1;
	return 0;
}

static void unif_writeback(void) {
#if defined(__x86_64__)
	unsigned long a = ((unsigned long)(uintptr_t)_unif_cpu) & ~63ul;
	unsigned long e = (((unsigned long)(uintptr_t)_unif_cpu) +
			GFX1151_MAX_UNIF_DWORDS * 4u + 63ul) & ~63ul;
	while(a < e) {
		__asm__ __volatile__("clflush (%0)" :: "r"((void*)a) : "memory");
		a += 64ul;
	}
	__asm__ __volatile__("mfence" ::: "memory");
#endif
}

int32_t bsp_g3d_init(void) {
	return bsp_amdgpu_gpu_init() == 0 ? 0 : -1;
}

int32_t bsp_g3d_clear(uint32_t* fb, ewokos_addr_t fb_phy, int32_t w, int32_t h, uint32_t stride, uint32_t fmt,
		uint32_t color, int32_t rb_swap) {
	(void)fb;
	if(fmt != G2D_PGL_FMT_RGBA8)
		return G2D_ERR_NOT_SUPPORTED;
	if(fb_phy == 0 || w <= 0 || h <= 0 || stride < (uint32_t)w * 4u)
		return G2D_ERR_FAILED;
	uint32_t px = color;
	if(!rb_swap)
		px = (color & 0xff00ff00u) | ((color & 0xffu) << 16) | ((color >> 16) & 0xffu);
	uint32_t bytes = stride * (uint32_t)h;
	int32_t rc = bsp_amdgpu_gpu_fill_phys((uint64_t)fb_phy, bytes, px);
	if(rc == 0)
		return G2D_OK;
	return G2D_ERR_FAILED;
}

static int32_t rc_to_g2d(int32_t rc) {
	if(rc == 0) return G2D_OK;
	if(rc == -3) return G2D_ERR_TIMEOUT;
	return G2D_ERR_FAILED;
}

static int32_t draw_fullscreen(const g3d_prog_t* p,
		ewokos_addr_t fb_phy, int32_t w, int32_t h, uint32_t stride,
		int32_t prog_handle, const void* unif, uint32_t num_uniforms,
		const void* ctex_ptr) {
	const g2d_pgl_ctex_t* ctex = (const g2d_pgl_ctex_t*)ctex_ptr;
	if(fb_phy == 0 || w <= 0 || h <= 0 || stride < (uint32_t)w * 4u)
		return G2D_ERR_FAILED;
	uint64_t fb_bytes = (uint64_t)stride * (uint64_t)h;
	if(fb_bytes == 0 || fb_bytes > 0xffffffffULL)
		return G2D_ERR_FAILED;
	if(ensure_scratch() != 0)
		return G2D_ERR_FAILED;
	uint64_t out_gva = bsp_amdgpu_gpu_map_phys((uint64_t)fb_phy, (uint32_t)fb_bytes);
	if(out_gva == 0)
		return G2D_ERR_FAILED;
	uint64_t tex_gva[4] = {0,0,0,0};
	int32_t ret = G2D_ERR_FAILED;
	for(uint32_t i = 0; i < 4u; i++) {
		if(!ctex || ctex->ctex_phy[i] == 0)
			continue;
		uint64_t sz;
		uint32_t depth = ctex->ctex_depth[i];
		if(depth > 1u && ctex->ctex_arrstride64[i])
			sz = (uint64_t)ctex->ctex_arrstride64[i] * 64ULL * (uint64_t)depth;
		else {
			uint32_t st = ctex->ctex_stride[i] ? ctex->ctex_stride[i] : ctex->ctex_w[i] * 4u;
			sz = (uint64_t)st * (uint64_t)ctex->ctex_h[i];
		}
		if(sz == 0 || sz > 0xffffffffULL)
			goto out;
		tex_gva[i] = bsp_amdgpu_gpu_map_phys((uint64_t)ctex->ctex_phy[i], (uint32_t)sz);
		if(tex_gva[i] == 0)
			goto out;
	}
	memset(_unif_cpu, 0, GFX1151_MAX_UNIF_DWORDS * 4u);
	if(unif && num_uniforms > 0u) {
		uint32_t n = num_uniforms;
		if(n > GFX1151_MAX_UNIF_DWORDS)
			n = GFX1151_MAX_UNIF_DWORDS;
		memcpy(_unif_cpu, unif, (size_t)n * 4u);
	}
	unif_writeback();
	pgl_karg_t K;
	memset(&K, 0, sizeof(K));
	K.bufs[0] = out_gva;
	for(uint32_t i = 0; i < 4u; i++)
		K.bufs[1u + i] = tex_gva[i];
	K.unif = _unif_gva;
	K.dim[0] = stride / 4u;
	K.dim[1] = (uint32_t)w;
	K.dim[2] = (uint32_t)h;
	if(ctex) {
		for(uint32_t i = 0; i < 4u; i++) {
			if(ctex->ctex_phy[i] == 0)
				continue;
			K.tex_w[i] = ctex->ctex_w[i];
			K.tex_h[i] = ctex->ctex_h[i];
			K.tex_stride[i] = ctex->ctex_stride[i] ? ctex->ctex_stride[i] : ctex->ctex_w[i] * 4u;
			uint32_t lin = (ctex->ctex_ub_pad[i] >> 4) & 0xfu;
			if(ctex->ctex_sampler[i] & 1u)
				lin = 1u;
			K.tex_filter[i] = lin ? 1u : 0u;
			if(ctex->ctex_depth[i] > 1u && ctex->ctex_arrstride64[i])
				K.tex_flags[i] = ctex->ctex_arrstride64[i] * 16u;
		}
	}
	uint32_t lx = p->main_local[0] ? p->main_local[0] : 64u;
	uint32_t ly = p->main_local[1] ? p->main_local[1] : 1u;
	uint32_t gx = ((uint32_t)w + lx - 1u) / lx;
	uint32_t gy = ((uint32_t)h + ly - 1u) / ly;
	int32_t rc = bsp_amdgpu_gpu_launch_lsize(p->main_code, p->main_words,
			p->main_rsrc[0], p->main_rsrc[1], p->main_rsrc[2],
			lx, ly, p->main_local[2] ? p->main_local[2] : 1u,
			gx, gy, 1u, &K, sizeof(K));
	ret = rc_to_g2d(rc);
out:
	for(uint32_t i = 0; i < 4u; i++)
		if(tex_gva[i])
			bsp_amdgpu_gpu_unmap_phys(tex_gva[i]);
	bsp_amdgpu_gpu_unmap_phys(out_gva);
	return ret;
}

static int32_t draw_geom(const g3d_prog_t* p,
		ewokos_addr_t fb_phy, int32_t w, int32_t h, uint32_t stride,
		uint32_t nverts, ewokos_addr_t pos_phy, ewokos_addr_t col_phy,
		int32_t rb_swap, ewokos_addr_t z_phy, uint32_t z_stride,
		uint8_t first_frame, uint32_t clear_rgba,
		const void* unif, uint32_t num_uniforms, const void* ctex_ptr,
		const void* ext_ptr) {
	const g2d_pgl_ctex_t* ctex = (const g2d_pgl_ctex_t*)ctex_ptr;
	const g2d_pgl_ext_t* ext = (const g2d_pgl_ext_t*)ext_ptr;
	(void)z_stride;
	(void)rb_swap;
	if(fb_phy == 0 || w <= 0 || h <= 0 || stride < (uint32_t)w * 4u)
		return G2D_ERR_FAILED;
	if(nverts < 3u || nverts > GFX1151_MAX_VERTS || (nverts % 3u) != 0u)
		return G2D_ERR_FAILED;
	if(p->xform_code == NULL || p->xform_words == 0)
		return G2D_ERR_NOT_SUPPORTED;
	uint32_t kind = p->geom_kind;
	if(kind < 1u || kind > 5u)
		return G2D_ERR_NOT_SUPPORTED;
	if(ensure_scratch() != 0)
		return G2D_ERR_FAILED;
	uint64_t fb_bytes = (uint64_t)stride * (uint64_t)h;
	uint64_t pos_bytes = 0, col_bytes = 0, z_bytes = 0, tex0_bytes = 0;
	switch(kind) {
	case 1: pos_bytes = (uint64_t)nverts * 12u; col_bytes = (uint64_t)nverts * 16u; break;
	case 2: pos_bytes = (uint64_t)nverts * 24u; break;
	case 3: pos_bytes = (uint64_t)nverts * 16u; col_bytes = (uint64_t)nverts * 12u; break;
	case 4: pos_bytes = (uint64_t)nverts * 40u; break;
	case 5: pos_bytes = (uint64_t)nverts * (p->attr_stride ? p->attr_stride : 1u) * 4u; break;
	}
	if(fb_bytes == 0 || fb_bytes > 0xffffffffULL || pos_bytes > 0xffffffffULL)
		return G2D_ERR_FAILED;
	uint64_t fb_gva = 0, pos_gva = 0, col_gva = 0, z_gva = 0, tex0_gva = 0;
	uint64_t tex_gva[4] = {0, 0, 0, 0};
	uint32_t tex_w[4] = {0, 0, 0, 0}, tex_h[4] = {0, 0, 0, 0};
	uint32_t tex_st[4] = {0, 0, 0, 0}, tex_filt[4] = {0, 0, 0, 0};
	uint32_t tex_flag[4] = {0, 0, 0, 0};
	int32_t ret = G2D_ERR_FAILED;

	fb_gva = bsp_amdgpu_gpu_map_phys((uint64_t)fb_phy, (uint32_t)fb_bytes);
	if(fb_gva == 0)
		goto out;
	if(pos_phy != 0) {
		pos_gva = bsp_amdgpu_gpu_map_phys((uint64_t)pos_phy, (uint32_t)pos_bytes);
		if(pos_gva == 0) goto out;
	}
	if(col_phy != 0 && col_bytes > 0) {
		col_gva = bsp_amdgpu_gpu_map_phys((uint64_t)col_phy, (uint32_t)col_bytes);
		if(col_gva == 0) goto out;
	}
	if(z_phy != 0) {
		z_bytes = (uint64_t)w * 4u * (uint64_t)h;
		z_gva = bsp_amdgpu_gpu_map_phys((uint64_t)z_phy, (uint32_t)z_bytes);
		if(z_gva == 0) goto out;
	}
	if((kind == 2u || kind == 4u) && ctex && ctex->ctex_phy[0] != 0) {
		uint32_t st = ctex->ctex_stride[0] ? ctex->ctex_stride[0] : ctex->ctex_w[0] * 4u;
		tex0_bytes = (uint64_t)st * (uint64_t)ctex->ctex_h[0];
		if(tex0_bytes == 0 || tex0_bytes > 0xffffffffULL) goto out;
		tex0_gva = bsp_amdgpu_gpu_map_phys((uint64_t)ctex->ctex_phy[0], (uint32_t)tex0_bytes);
		if(tex0_gva == 0) goto out;
	} else if(kind == 3u && ctex && ctex->ctex_phy[0] != 0) {
		uint32_t sz = ctex->ctex_stride[0] ? ctex->ctex_stride[0] : ctex->ctex_w[0] * 4u;
		if(sz != 0) {
			tex0_gva = bsp_amdgpu_gpu_map_phys((uint64_t)ctex->ctex_phy[0], sz);
			if(tex0_gva == 0) goto out;
		}
	} else if(kind == 5u && ctex) {
		for(uint32_t i = 0; i < 4u; i++) {
			if(ctex->ctex_phy[i] == 0)
				continue;
			uint32_t tw = ctex->ctex_w[i], th = ctex->ctex_h[i];
			if(tw == 0u || th == 0u)
				continue;
			uint32_t ts = ctex->ctex_stride[i] ? ctex->ctex_stride[i] : tw * 4u;
			uint64_t sz = (uint64_t)ts * (uint64_t)th;
			if(ctex->ctex_depth[i] > 1u && ctex->ctex_arrstride64[i])
				sz = (uint64_t)ctex->ctex_arrstride64[i] * 64ULL * ctex->ctex_depth[i];
			if(sz == 0 || sz > 0xffffffffULL) goto out;
			tex_gva[i] = bsp_amdgpu_gpu_map_phys((uint64_t)ctex->ctex_phy[i], (uint32_t)sz);
			if(tex_gva[i] == 0) goto out;
			tex_w[i] = tw; tex_h[i] = th; tex_st[i] = ts;
			uint32_t lin = (ctex->ctex_ub_pad[i] >> 4) & 0xfu;
			if(ctex->ctex_sampler[i] & 1u)
				lin = 1u;
			tex_filt[i] = lin ? 1u : 0u;
			if(ctex->ctex_depth[i] > 1u && ctex->ctex_arrstride64[i])
				tex_flag[i] = ctex->ctex_arrstride64[i] * 16u;
		}
	}
	memset(_unif_cpu, 0, GFX1151_MAX_UNIF_DWORDS * 4u);
	if(unif && num_uniforms > 0u) {
		uint32_t n = num_uniforms;
		if(n > GFX1151_MAX_UNIF_DWORDS)
			n = GFX1151_MAX_UNIF_DWORDS;
		memcpy(_unif_cpu, unif, (size_t)n * 4u);
	}
	unif_writeback();
	uint32_t split = p->split_dwords;
	if(split > GFX1151_MAX_UNIF_DWORDS)
		split = GFX1151_MAX_UNIF_DWORDS;
	pgl_karg_t Kx __attribute__((aligned(16)));
	pgl_karg_t Kr __attribute__((aligned(16)));
	memset(&Kx, 0, sizeof(Kx));
	if(kind == 5u) {
		Kx.bufs[0] = _vout_gva;
		Kx.bufs[1] = pos_gva;
	} else {
		Kx.bufs[0] = _vout_gva;
		if(kind == 1u || kind == 3u) {
			Kx.bufs[1] = pos_gva;
			Kx.bufs[2] = col_gva;
			if(kind == 3u)
				Kx.bufs[3] = tex0_gva;
		} else {
			Kx.bufs[1] = pos_gva;
		}
	}
	Kx.unif = _unif_gva;
	uint32_t xl = p->xform_local[0] ? p->xform_local[0] : 8u;
	uint32_t xly = p->xform_local[1] ? p->xform_local[1] : 8u;
	uint32_t xthreads = xl * xly * (p->xform_local[2] ? p->xform_local[2] : 1u);
	if(xthreads == 0u) xthreads = 64u;
	uint32_t gx = (nverts + xthreads - 1u) / xthreads;

	memset(&Kr, 0, sizeof(Kr));
	Kr.bufs[0] = fb_gva;
	Kr.bufs[1] = _vout_gva;
	Kr.bufs[2] = z_gva;
	if(kind == 5u) {
		for(uint32_t i = 0; i < 4u; i++) {
			Kr.bufs[3u + i] = tex_gva[i];
			Kr.tex_w[i] = tex_w[i];
			Kr.tex_h[i] = tex_h[i];
			Kr.tex_stride[i] = tex_st[i];
			Kr.tex_filter[i] = tex_filt[i];
			Kr.tex_flags[i] = tex_flag[i];
		}
	} else if(kind == 2u || kind == 4u) {
		Kr.bufs[3] = tex0_gva;
	}
	Kr.unif = _unif_gva + (uint64_t)split * 4ULL;
	uint32_t ntris = nverts / 3u;
	uint32_t rgx, rgy = 1u;
	if(p->geom_tpw == 32u) {
		/* 32x32-pixel screen-tile raster: one workgroup per tile.  The
		 * client passes the scissor rectangle in ext->dispatch_*; launch
		 * only the 32-pixel-aligned tile rows/cols that cover it. */
		int32_t dx = 0, dy = 0, dw = w, dh = h;
		if(ext != NULL && ext->dispatch_w > 0 && ext->dispatch_h > 0) {
			dx = ext->dispatch_x; dy = ext->dispatch_y;
			dw = ext->dispatch_w; dh = ext->dispatch_h;
			if(dx < 0) { dw += dx; dx = 0; }
			if(dy < 0) { dh += dy; dy = 0; }
			if(dx + dw > w) dw = w - dx;
			if(dy + dh > h) dh = h - dy;
		}
		if(dw <= 0 || dh <= 0) {
			dx = 0; dy = 0; dw = w; dh = h;
		}
		uint32_t gx0 = (uint32_t)dx / 32u;
		uint32_t gx1 = ((uint32_t)(dx + dw) + 31u) / 32u;
		uint32_t gy0 = (uint32_t)dy / 32u;
		uint32_t gy1 = ((uint32_t)(dy + dh) + 31u) / 32u;
		rgx = gx1 > gx0 ? gx1 - gx0 : 1u;
		rgy = gy1 > gy0 ? gy1 - gy0 : 1u;
	} else if(p->geom_tpw == 256u) {
		rgx = (ntris + 255u) / 256u;
	} else {
		rgx = ntris;
	}

	(void)clear_rgba;
	bsp_amdgpu_gpu_launch_t ops[2];
	memset(ops, 0, sizeof(ops));
	ops[0].code = p->xform_code;
	ops[0].code_words = p->xform_words;
	ops[0].rsrc1 = p->xform_rsrc[0];
	ops[0].rsrc2 = p->xform_rsrc[1];
	ops[0].rsrc3 = p->xform_rsrc[2];
	ops[0].local_x = xl; ops[0].local_y = xly;
	ops[0].local_z = p->xform_local[2] ? p->xform_local[2] : 1u;
	ops[0].groups_x = gx; ops[0].groups_y = 1u; ops[0].groups_z = 1u;
	ops[0].karg = &Kx;
	ops[0].karg_bytes = sizeof(Kx);
	ops[1].code = p->main_code;
	ops[1].code_words = p->main_words;
	ops[1].rsrc1 = p->main_rsrc[0];
	ops[1].rsrc2 = p->main_rsrc[1];
	ops[1].rsrc3 = p->main_rsrc[2];
	ops[1].local_x = p->main_local[0] ? p->main_local[0] : 8u;
	ops[1].local_y = p->main_local[1] ? p->main_local[1] : 8u;
	ops[1].local_z = p->main_local[2] ? p->main_local[2] : 1u;
	ops[1].groups_x = rgx; ops[1].groups_y = rgy; ops[1].groups_z = 1u;
	ops[1].karg = &Kr;
	ops[1].karg_bytes = sizeof(Kr);
	int32_t rc = 0;
	if(first_frame && ext != NULL && (ext->color_mask & G2D_PGL_EXT_MASK_FILL_FB) != 0u) {
		uint32_t c = clear_rgba;
		uint32_t px = (c & 0xFF000000u) | ((c & 0x000000FFu) << 16) |
				(c & 0x0000FF00u) | ((c & 0x00FF0000u) >> 16);
		rc = bsp_amdgpu_gpu_fill_phys((uint64_t)fb_phy, (uint32_t)fb_bytes, px);
	}
	if(rc == 0 && first_frame && z_phy != 0 && z_bytes >= 4u)
		rc = bsp_amdgpu_gpu_fill_phys((uint64_t)z_phy, (uint32_t)z_bytes, 0xFFFFFFFFu);
	if(rc == 0)
		rc = bsp_amdgpu_gpu_launch_lsize(ops[0].code, ops[0].code_words,
				ops[0].rsrc1, ops[0].rsrc2, ops[0].rsrc3,
				ops[0].local_x, ops[0].local_y, ops[0].local_z,
				ops[0].groups_x, ops[0].groups_y, ops[0].groups_z,
				ops[0].karg, ops[0].karg_bytes);
	if(rc == 0)
		rc = bsp_amdgpu_gpu_launch_lsize(ops[1].code, ops[1].code_words,
				ops[1].rsrc1, ops[1].rsrc2, ops[1].rsrc3,
				ops[1].local_x, ops[1].local_y, ops[1].local_z,
				ops[1].groups_x, ops[1].groups_y, ops[1].groups_z,
				ops[1].karg, ops[1].karg_bytes);
	ret = rc_to_g2d(rc);
out:
	for(uint32_t i = 0; i < 4u; i++)
		if(tex_gva[i]) bsp_amdgpu_gpu_unmap_phys(tex_gva[i]);
	if(tex0_gva) bsp_amdgpu_gpu_unmap_phys(tex0_gva);
	if(z_gva) bsp_amdgpu_gpu_unmap_phys(z_gva);
	if(col_gva) bsp_amdgpu_gpu_unmap_phys(col_gva);
	if(pos_gva) bsp_amdgpu_gpu_unmap_phys(pos_gva);
	if(fb_gva) bsp_amdgpu_gpu_unmap_phys(fb_gva);
	return ret;
}

int32_t bsp_g3d_draw(ewokos_addr_t fb_phy, int32_t w, int32_t h, uint32_t stride, uint32_t fmt,
		uint32_t mode, uint32_t nverts,
		ewokos_addr_t pos_phy, ewokos_addr_t col_phy, uint32_t fs_id, uint32_t color, int32_t rb_swap,
		uint32_t depth_func, int32_t depth_mask,
		int32_t blend_en, int32_t cull_en,
		ewokos_addr_t z_phy, uint32_t z_stride, uint8_t first_frame,
		uint32_t clear_rgba, float clear_z, const void* ext, const void* tex,
		int32_t prog_handle, const void* unif, uint32_t num_uniforms,
		const void* ctex) {
	(void)mode; (void)fs_id; (void)color; (void)depth_func; (void)depth_mask;
	(void)blend_en; (void)cull_en; (void)clear_z; (void)ext; (void)tex;
	if(prog_handle < 0 || prog_handle >= BSP_G3D_MAX_PROGS)
		return G2D_ERR_NOT_SUPPORTED;
	if(fmt != G2D_PGL_FMT_RGBA8)
		return G2D_ERR_FAILED;
	pthread_mutex_lock(&_g3d_lock);
	g3d_prog_t* p = &_progs[prog_handle];
	if(!p->used || p->main_code == NULL || p->main_words == 0) {
		pthread_mutex_unlock(&_g3d_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	int32_t rc;
	if(p->geom_kind != 0) {
		rc = draw_geom(p, fb_phy, w, h, stride, nverts, pos_phy, col_phy,
				rb_swap, z_phy, z_stride, first_frame, clear_rgba,
				unif, num_uniforms, ctex, ext);
	} else {
		rc = draw_fullscreen(p, fb_phy, w, h, stride, prog_handle,
				unif, num_uniforms, ctex);
	}
	pthread_mutex_unlock(&_g3d_lock);
	return rc;
}

int32_t bsp_g3d_program(const void* blob, uint32_t size) {
	if(blob == NULL || size < sizeof(g2d_pgl_program_blob_t))
		return G2D_ERR_NOT_SUPPORTED;
	const g2d_pgl_program_blob_t* hdr = (const g2d_pgl_program_blob_t*)blob;
	if(hdr->magic != G2D_PGL_PROGRAM_MAGIC ||
			hdr->version != G2D_PGL_PROGRAM_VERSION)
		return G2D_ERR_NOT_SUPPORTED;
	if(hdr->cs_qpu_words == 0 || hdr->vs_qpu_words != 0 ||
			hdr->fs_qpu_words != 0 || hdr->coord_qpu_words != 0)
		return G2D_ERR_NOT_SUPPORTED;
	uint64_t main_bytes = (uint64_t)hdr->cs_qpu_words * 4ULL;
	uint64_t xform_bytes = (uint64_t)hdr->cs2_qpu_words * 4ULL;
	if(main_bytes + xform_bytes + sizeof(gfx1151_blob_trailer_t) > hdr->payload_bytes ||
			sizeof(g2d_pgl_program_blob_t) + (uint64_t)hdr->payload_bytes > size)
		return G2D_ERR_NOT_SUPPORTED;
	const uint8_t* payload = (const uint8_t*)blob + sizeof(g2d_pgl_program_blob_t);
	const gfx1151_blob_trailer_t* tr = (const gfx1151_blob_trailer_t*)
			(payload + main_bytes + xform_bytes);
	if(tr->magic != GFX1151_BLOB_TRAILER_MAGIC ||
			tr->version != GFX1151_BLOB_TRAILER_VER ||
			tr->karg_bytes != GFX1151_KARG_BYTES)
		return G2D_ERR_NOT_SUPPORTED;
	if(hdr->cs_is_geom != 0 && xform_bytes == 0)
		return G2D_ERR_NOT_SUPPORTED;
	if(hdr->cs_is_geom == 5u &&
			(hdr->cs2_vout_stride < 8u || hdr->cs2_vout_stride > 64u ||
			 hdr->vk_attr_stride == 0u || hdr->vk_attr_stride > 64u))
		return G2D_ERR_NOT_SUPPORTED;
	pthread_mutex_lock(&_g3d_lock);
	int slot = -1;
	for(int i = 0; i < BSP_G3D_MAX_PROGS; i++) {
		if(!_progs[i].used) { slot = i; break; }
	}
	if(slot < 0) {
		pthread_mutex_unlock(&_g3d_lock);
		return G2D_ERR_FAILED;
	}
	g3d_prog_t* p = &_progs[slot];
	memset(p, 0, sizeof(*p));
	p->main_code = (uint32_t*)malloc((size_t)main_bytes);
	if(p->main_code == NULL) {
		pthread_mutex_unlock(&_g3d_lock);
		return G2D_ERR_FAILED;
	}
	memcpy(p->main_code, payload, (size_t)main_bytes);
	p->main_words = hdr->cs_qpu_words;
	if(xform_bytes > 0) {
		p->xform_code = (uint32_t*)malloc((size_t)xform_bytes);
		if(p->xform_code == NULL) {
			free(p->main_code);
			pthread_mutex_unlock(&_g3d_lock);
			return G2D_ERR_FAILED;
		}
		memcpy(p->xform_code, payload + main_bytes, (size_t)xform_bytes);
		p->xform_words = hdr->cs2_qpu_words;
	}
	p->main_rsrc[0] = tr->main_rsrc1;
	p->main_rsrc[1] = tr->main_rsrc2;
	p->main_rsrc[2] = tr->main_rsrc3;
	p->xform_rsrc[0] = tr->xform_rsrc1;
	p->xform_rsrc[1] = tr->xform_rsrc2;
	p->xform_rsrc[2] = tr->xform_rsrc3;
	for(int i = 0; i < 3; i++) {
		p->main_local[i] = tr->main_local[i] ? tr->main_local[i] : hdr->cs_local_size[i];
		p->xform_local[i] = tr->xform_local[i] ? tr->xform_local[i] : hdr->cs2_local_size[i];
	}
	if(p->main_local[0] == 0) p->main_local[0] = (hdr->cs_is_geom ? 8u : 64u);
	if(p->main_local[1] == 0) p->main_local[1] = (hdr->cs_is_geom ? 8u : 1u);
	if(p->main_local[2] == 0) p->main_local[2] = 1u;
	if(p->xform_local[0] == 0) p->xform_local[0] = 8u;
	if(p->xform_local[1] == 0) p->xform_local[1] = 8u;
	if(p->xform_local[2] == 0) p->xform_local[2] = 1u;
	p->geom_kind = hdr->cs_is_geom;
	p->geom_tpw = hdr->cs_geom_tpw;
	p->split_dwords = hdr->cs2_uniform_blob_dwords ? hdr->cs2_uniform_blob_dwords : tr->xform_unif_span;
	p->main_unif_span = tr->main_unif_span;
	p->xform_unif_span = tr->xform_unif_span;
	p->vout_stride = hdr->cs2_vout_stride;
	p->attr_stride = hdr->vk_attr_stride;
	p->used = 1;
	pthread_mutex_unlock(&_g3d_lock);
	return slot;
}

int32_t bsp_g3d_program_free(int32_t handle) {
	if(handle < 0 || handle >= BSP_G3D_MAX_PROGS)
		return G2D_ERR_NOT_SUPPORTED;
	pthread_mutex_lock(&_g3d_lock);
	if(!_progs[handle].used) {
		pthread_mutex_unlock(&_g3d_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	free(_progs[handle].main_code);
	free(_progs[handle].xform_code);
	memset(&_progs[handle], 0, sizeof(_progs[handle]));
	pthread_mutex_unlock(&_g3d_lock);
	return 0;
}
