/*
 * bsp_cl.c - OpenCL/Vulkan compute offload for Strix Halo (gfx1151 compute).
 *
 * Parses the standard g2d_pgl_program_blob_t followed by the gfx1151 compute
 * trailer, uploads the kernel words once per handle and dispatches an NDRange
 * grid over the same MES/compute HQD path bsp_g3d uses.
 */
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <ewoksys/dma.h>
#include <bsp/bsp_cl.h>
#include <bsp/bsp_amdgpu_gpu.h>
#include <g2dclient/g2dclient.h>

#define BSP_CL_MAX_PROGS 64
#define GFX1151_BLOB_TRAILER_MAGIC 0x35313147u
#define GFX1151_BLOB_TRAILER_VER   2u
#define GFX1151_KARG_BYTES         512u
#define GFX1151_MAX_UNIF_DWORDS    256u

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
	uint32_t* code;
	uint32_t words;
	uint32_t rsrc[3];
	uint32_t local[3];
} cl_prog_t;

static cl_prog_t _progs[BSP_CL_MAX_PROGS];
static pthread_mutex_t _cl_lock = PTHREAD_MUTEX_INITIALIZER;

static int _unif_ready;
static uint64_t _unif_gva;
static ewokos_addr_t _unif_va;
static uint8_t* _unif_cpu;

static int32_t ensure_unif(void) {
	if(_unif_ready)
		return 0;
	_unif_va = dma_alloc(GFX1151_MAX_UNIF_DWORDS * 4u);
	if(_unif_va == 0)
		return -1;
	ewokos_addr_t up = dma_phy_addr(_unif_va);
	if(up == 0)
		return -1;
	uint64_t ug = bsp_amdgpu_gpu_map_phys((uint64_t)up, GFX1151_MAX_UNIF_DWORDS * 4u);
	if(ug == 0)
		return -1;
	_unif_gva = ug;
	_unif_cpu = (uint8_t*)(uintptr_t)_unif_va;
	_unif_ready = 1;
	return 0;
}

int32_t bsp_cl_init(void) {
	return 0;
}

int32_t bsp_cl_program(const void* blob, uint32_t size) {
	if(blob == NULL || size < sizeof(g2d_pgl_program_blob_t))
		return G2D_ERR_NOT_SUPPORTED;
	const g2d_pgl_program_blob_t* hdr = (const g2d_pgl_program_blob_t*)blob;
	if(hdr->magic != G2D_PGL_PROGRAM_MAGIC ||
			hdr->version != G2D_PGL_PROGRAM_VERSION)
		return G2D_ERR_NOT_SUPPORTED;
	if(hdr->cs_qpu_words == 0 || hdr->vs_qpu_words != 0 ||
			hdr->fs_qpu_words != 0 || hdr->coord_qpu_words != 0 ||
			hdr->cs2_qpu_words != 0 || hdr->cs_is_geom != 0)
		return G2D_ERR_NOT_SUPPORTED;
	uint64_t main_bytes = (uint64_t)hdr->cs_qpu_words * 4ULL;
	if(main_bytes + sizeof(gfx1151_blob_trailer_t) > hdr->payload_bytes ||
			sizeof(g2d_pgl_program_blob_t) + (uint64_t)hdr->payload_bytes > size)
		return G2D_ERR_NOT_SUPPORTED;
	const uint8_t* payload = (const uint8_t*)blob + sizeof(g2d_pgl_program_blob_t);
	const gfx1151_blob_trailer_t* tr = (const gfx1151_blob_trailer_t*)
			(payload + main_bytes);
	if(tr->magic != GFX1151_BLOB_TRAILER_MAGIC ||
			tr->version != GFX1151_BLOB_TRAILER_VER ||
			tr->karg_bytes != GFX1151_KARG_BYTES)
		return G2D_ERR_NOT_SUPPORTED;
	pthread_mutex_lock(&_cl_lock);
	int slot = -1;
	for(int i = 0; i < BSP_CL_MAX_PROGS; i++) {
		if(!_progs[i].used) { slot = i; break; }
	}
	if(slot < 0) {
		pthread_mutex_unlock(&_cl_lock);
		return G2D_ERR_FAILED;
	}
	cl_prog_t* p = &_progs[slot];
	memset(p, 0, sizeof(*p));
	p->code = (uint32_t*)malloc((size_t)main_bytes);
	if(p->code == NULL) {
		pthread_mutex_unlock(&_cl_lock);
		return G2D_ERR_FAILED;
	}
	memcpy(p->code, payload, (size_t)main_bytes);
	p->words = hdr->cs_qpu_words;
	p->rsrc[0] = tr->main_rsrc1;
	p->rsrc[1] = tr->main_rsrc2;
	p->rsrc[2] = tr->main_rsrc3;
	for(int i = 0; i < 3; i++)
		p->local[i] = tr->main_local[i] ? tr->main_local[i] : hdr->cs_local_size[i];
	if(p->local[0] == 0) p->local[0] = 64u;
	if(p->local[1] == 0) p->local[1] = 1u;
	if(p->local[2] == 0) p->local[2] = 1u;
	if(p->local[0] * p->local[1] * p->local[2] > 256u) {
		free(p->code);
		memset(p, 0, sizeof(*p));
		pthread_mutex_unlock(&_cl_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	p->used = 1;
	pthread_mutex_unlock(&_cl_lock);
	return slot;
}

int32_t bsp_cl_dispatch(int32_t handle, const bsp_cl_dispatch_t* d) {
	if(handle < 0 || handle >= BSP_CL_MAX_PROGS || d == NULL)
		return G2D_ERR_NOT_SUPPORTED;
	if(d->num_args > BSP_CL_MAX_ARGS || d->num_uniforms > GFX1151_MAX_UNIF_DWORDS)
		return G2D_ERR_FAILED;
	if(d->wg_count[0] == 0 || d->wg_count[1] == 0 || d->wg_count[2] == 0)
		return G2D_ERR_FAILED;
	if(ensure_unif() != 0)
		return G2D_ERR_FAILED;
	pthread_mutex_lock(&_cl_lock);
	cl_prog_t* p = &_progs[handle];
	if(!p->used || p->code == NULL || p->words == 0) {
		pthread_mutex_unlock(&_cl_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	uint64_t arg_gva[BSP_CL_MAX_ARGS];
	memset(arg_gva, 0, sizeof(arg_gva));
	for(uint32_t i = 0; i < d->num_args; i++) {
		if(d->arg_phy[i] == 0 || d->arg_size[i] == 0)
			continue;
		arg_gva[i] = bsp_amdgpu_gpu_map_phys((uint64_t)d->arg_phy[i], d->arg_size[i]);
		if(arg_gva[i] == 0) {
			for(uint32_t j = 0; j < i; j++)
				if(arg_gva[j]) bsp_amdgpu_gpu_unmap_phys(arg_gva[j]);
			pthread_mutex_unlock(&_cl_lock);
			return G2D_ERR_FAILED;
		}
	}
	memset(_unif_cpu, 0, GFX1151_MAX_UNIF_DWORDS * 4u);
	if(d->unif && d->num_uniforms > 0)
		memcpy(_unif_cpu, d->unif, (size_t)d->num_uniforms * 4u);
	pgl_karg_t K;
	memset(&K, 0, sizeof(K));
	for(uint32_t i = 0; i < d->num_args && i < 16u; i++)
		K.bufs[i] = arg_gva[i];
	K.unif = _unif_gva;
	int32_t rc = bsp_amdgpu_gpu_launch_lsize(p->code, p->words,
			p->rsrc[0], p->rsrc[1], p->rsrc[2],
			p->local[0], p->local[1], p->local[2],
			d->wg_count[0], d->wg_count[1], d->wg_count[2],
			&K, sizeof(K));
	for(uint32_t i = 0; i < d->num_args; i++)
		if(arg_gva[i]) bsp_amdgpu_gpu_unmap_phys(arg_gva[i]);
	pthread_mutex_unlock(&_cl_lock);
	if(rc == 0) return G2D_OK;
	if(rc == -3) return G2D_ERR_TIMEOUT;
	return G2D_ERR_FAILED;
}

int32_t bsp_cl_program_free(int32_t handle) {
	if(handle < 0 || handle >= BSP_CL_MAX_PROGS)
		return G2D_ERR_NOT_SUPPORTED;
	pthread_mutex_lock(&_cl_lock);
	if(!_progs[handle].used) {
		pthread_mutex_unlock(&_cl_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	free(_progs[handle].code);
	memset(&_progs[handle], 0, sizeof(_progs[handle]));
	pthread_mutex_unlock(&_cl_lock);
	return 0;
}

/* KUDA raw-kernarg dispatch (G2D_DEV_CNTL_CL_DISPATCH_KARG).  g2dd wires
   this as a weak extern, so the canonical bsp_cl.h stays byte-identical
   across machines: only this back end defines it.  Unlike bsp_cl_dispatch
   (mesa pgl_karg ABI), the caller's native 512-byte kernarg block is used
   verbatim; ptr_offsets/ptr_sizes name the 8-byte pointer slots holding
   physical bases, which are mapped into the GPU GART, patched in place,
   and unmapped after the launch retires.  local_size is per-dispatch (the
   CUDA block shape varies per launch); the program's uploaded local shape
   is only a default for bsp_cl_dispatch. */
int32_t bsp_cl_dispatch_karg(int32_t handle, const uint8_t* karg,
		uint32_t karg_bytes, const uint32_t* ptr_offsets,
		const uint32_t* ptr_sizes, uint32_t num_ptrs,
		const uint32_t* wg_count, const uint32_t* local_size) {
	if(handle < 0 || handle >= BSP_CL_MAX_PROGS || karg == NULL ||
			karg_bytes == 0 || karg_bytes > GFX1151_KARG_BYTES ||
			num_ptrs > BSP_CL_MAX_ARGS || wg_count == NULL ||
			local_size == NULL)
		return G2D_ERR_NOT_SUPPORTED;
	if(wg_count[0] == 0 || wg_count[1] == 0 || wg_count[2] == 0)
		return G2D_ERR_FAILED;
	uint32_t lx = local_size[0] ? local_size[0] : 1u;
	uint32_t ly = local_size[1] ? local_size[1] : 1u;
	uint32_t lz = local_size[2] ? local_size[2] : 1u;
	if(lx * ly * lz > 1024u)
		return G2D_ERR_NOT_SUPPORTED;
	pthread_mutex_lock(&_cl_lock);
	cl_prog_t* p = &_progs[handle];
	if(!p->used || p->code == NULL || p->words == 0) {
		pthread_mutex_unlock(&_cl_lock);
		return G2D_ERR_NOT_SUPPORTED;
	}
	uint8_t K[GFX1151_KARG_BYTES];
	memset(K, 0, sizeof(K));
	memcpy(K, karg, karg_bytes);
	uint64_t gva[BSP_CL_MAX_ARGS];
	memset(gva, 0, sizeof(gva));
	for(uint32_t i = 0; i < num_ptrs; i++) {
		uint32_t off = ptr_offsets[i];
		uint32_t sz = ptr_sizes[i];
		if((uint32_t)off + 8u > karg_bytes || sz == 0)
			continue;
		uint64_t phy = 0;
		memcpy(&phy, K + off, 8);
		if(phy == 0)
			continue;
		gva[i] = bsp_amdgpu_gpu_map_phys(phy, sz);
		if(gva[i] == 0) {
			for(uint32_t j = 0; j < i; j++)
				if(gva[j]) bsp_amdgpu_gpu_unmap_phys(gva[j]);
			pthread_mutex_unlock(&_cl_lock);
			return G2D_ERR_FAILED;
		}
		memcpy(K + off, &gva[i], 8);
	}
	int32_t rc = bsp_amdgpu_gpu_launch_lsize(p->code, p->words,
			p->rsrc[0], p->rsrc[1], p->rsrc[2],
			lx, ly, lz,
			wg_count[0], wg_count[1], wg_count[2],
			K, karg_bytes);
	for(uint32_t i = 0; i < num_ptrs; i++)
		if(gva[i]) bsp_amdgpu_gpu_unmap_phys(gva[i]);
	pthread_mutex_unlock(&_cl_lock);
	if(rc == 0) return G2D_OK;
	if(rc == -3) return G2D_ERR_TIMEOUT;
	return G2D_ERR_FAILED;
}
