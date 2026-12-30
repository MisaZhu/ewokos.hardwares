/*
 * bsp_m4_kllm.c - shared kllm plumbing for the Vulkan GPU route.
 *
 * The VERSION 2 blob (m4_pgl.h) carries real FE+Apple9-compiled shader
 * packages.  Registration goes through agx_shader_register, which has no
 * unregister API, so identical packages are cached by content hash and
 * re-uploads reuse the same shader id.  Buffer binding maps the caller's
 * physical bases into fixed per-role VA ranges of the AGX user UAT; the
 * kllm dispatch flushes the TLB itself when a map changed.
 */

#include <string.h>
#include <agx/agx.h>
#include <ewoksys/klog.h>
#include "bsp_m4_kllm.h"

#define M4_KLLM_VA_BASE 0x5000000000ULL
#define M4_KLLM_VA_STEP 0x10000000ULL   /* 256 MiB per role slot */
#define M4_KLLM_PAGE    0x4000ULL       /* AGX UAT page (16 KiB) */

typedef struct {
	uint64_t pbase;
	uint32_t map_size;
	int mapped;
} m4_kllm_map_t;
static m4_kllm_map_t g_maps[M4_KLLM_VA_SLOTS];

uint64_t m4_kllm_bind(int slot, uint64_t phy, uint32_t bytes)
{
	if(slot < 0 || slot >= M4_KLLM_VA_SLOTS || phy == 0 || bytes == 0)
		return 0;
	uint64_t off = phy & (M4_KLLM_PAGE - 1u);
	uint64_t pbase = phy - off;
	uint64_t msize = ((uint64_t)bytes + off + M4_KLLM_PAGE - 1u) &
			~(M4_KLLM_PAGE - 1u);
	if(msize > M4_KLLM_VA_STEP)
		return 0;
	uint64_t va = M4_KLLM_VA_BASE + (uint64_t)slot * M4_KLLM_VA_STEP;
	m4_kllm_map_t *m = &g_maps[slot];
	if(m->mapped && m->pbase == pbase && msize <= m->map_size)
		return va + off;
	if(agx_kllm_map(va, pbase, (uint32_t)msize) != AGX_OK) {
		klog("m4 kllm: map slot %d phy=0x%llx bytes=%u failed\n",
				slot, (unsigned long long)phy, bytes);
		return 0;
	}
	m->pbase = pbase;
	m->map_size = (uint32_t)msize;
	m->mapped = 1;
	return va + off;
}

/* ---- shader registration cache ----------------------------------------- */

#define M4_KLLM_SHADER_CACHE 64   /* matches AGX_DYN_SHADER_MAX */
typedef struct {
	uint64_t hash;
	int id;
} m4_kllm_shader_t;
static m4_kllm_shader_t g_shaders[M4_KLLM_SHADER_CACHE];

static uint64_t m4_kllm_hash_bytes(uint64_t h, const uint8_t *p, uint32_t n)
{
	for(uint32_t i = 0; i < n; i++) {
		h ^= (uint64_t)p[i];
		h *= 0x100000001b3ULL;
	}
	return h;
}

static uint64_t m4_kllm_hash(const m4_pgl_kernel2_t *k,
		const uint8_t *main, const uint8_t *launch)
{
	uint64_t h = 0xcbf29ce484222325ULL;
	h = m4_kllm_hash_bytes(h, (const uint8_t *)k, sizeof(*k));
	h = m4_kllm_hash_bytes(h, main, k->main_size);
	h = m4_kllm_hash_bytes(h, launch, k->launch_size);
	return h ? h : 1;
}

/* Validate one kernel header against the dynamic registration contract
 * (agx_shader_register) plus the params-page ABI: binding 3 is the per-job
 * params page (an SSBO on the dword-indexed params route), every other
 * resource a buffer SSBO addressed through res_va. */
static int m4_kllm_valid(const m4_pgl_kernel2_t *k, uint32_t size)
{
	if(k->main_size == 0 || k->launch_size == 0 || k->launch_size > 256u ||
			k->code_entry == 0 || k->code_entry >= k->main_size ||
			k->unif_dwords > 64u ||
			k->resource_count == 0 || k->resource_count > 7u)
		return 0;
	if(k->local[0] == 0 || k->local[1] == 0 || k->local[2] == 0 ||
			k->local[0] * k->local[1] * k->local[2] > 1024u)
		return 0;
	if(k->main_off < sizeof(m4_pgl_blob2_t) ||
			k->main_off > size || k->main_size > size - k->main_off ||
			k->launch_off < sizeof(m4_pgl_blob2_t) ||
			k->launch_off > size || k->launch_size > size - k->launch_off)
		return 0;
	uint32_t seen = 0;
	for(uint32_t i = 0; i < k->resource_count; i++) {
		uint32_t b = k->resource_binding[i];
		if(b > 7u || (seen & (1u << b)))
			return 0;
		seen |= 1u << b;
		if(k->resource_kind[i] == 1u) {
			if(b != 3u)   /* UBO only at the params binding */
				return 0;
		}
		/* An SSBO at binding 3 is the params page (dword-indexed
		 * params route); buffer SSBOs occupy the other bindings. */
	}
	return 1;
}

int m4_kllm_register(const m4_pgl_kernel2_t *k, const uint8_t *blob,
		uint32_t size, const char *name)
{
	if(!m4_kllm_valid(k, size)) {
		slog("m4 kllm: invalid kernel (size=%u main=%u launch=%u entry=%u "
				"unif=%u rc=%u local=%u,%u,%u)\n",
				size, k->main_size, k->launch_size, k->code_entry,
				k->unif_dwords, k->resource_count,
				k->local[0], k->local[1], k->local[2]);
		return -1;
	}
	const uint8_t *main = blob + k->main_off;
	const uint8_t *launch = blob + k->launch_off;
	uint64_t hash = m4_kllm_hash(k, main, launch);
	int free_slot = -1;
	for(int i = 0; i < M4_KLLM_SHADER_CACHE; i++) {
		if(g_shaders[i].hash == hash)
			return g_shaders[i].id;
		if(free_slot < 0 && g_shaders[i].hash == 0)
			free_slot = i;
	}
	if(free_slot < 0) {
		slog("m4 kllm: shader cache full (%d)\n", M4_KLLM_SHADER_CACHE);
		return -1;
	}
	struct agx_compute_shader cs;
	memset(&cs, 0, sizeof(cs));
	cs.name = name;
	cs.main = main;
	cs.main_size = k->main_size;
	cs.launch = launch;
	cs.launch_size = k->launch_size;
	cs.code_entry = k->code_entry;
	cs.local[0] = (uint16_t)k->local[0];
	cs.local[1] = (uint16_t)k->local[1];
	cs.local[2] = (uint16_t)k->local[2];
	cs.resource_count = (uint8_t)k->resource_count;
	for(uint32_t i = 0; i < k->resource_count; i++)
		cs.resource_binding[i] = (uint8_t)k->resource_binding[i];
	int id = agx_shader_register(&cs);
	if(id < 0) {
		slog("m4 kllm: agx register '%s' failed (main=%u launch=%u entry=%u)\n",
				name, k->main_size, k->launch_size, k->code_entry);
		return -1;
	}
	g_shaders[free_slot].hash = hash;
	g_shaders[free_slot].id = id;
	return id;
}