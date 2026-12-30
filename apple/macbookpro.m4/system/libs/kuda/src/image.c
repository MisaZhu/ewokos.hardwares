/*
 * image.c - apple/m4 m4k image parser (kudacc-m4 output).
 *
 * Validates the m4_kuda_header + records + main/launch payloads and fills
 * the core's format-neutral kernel table.  Shaders register LAZILY on first
 * launch (the backend's register seam): the 1MB AGX code region is mostly
 * occupied by the static graphics/kllm shaders, so eagerly registering a
 * whole 51-kernel ops image (~810KB of mains) would overflow it, while a
 * client's actual working set fits.  Registration copies main/launch into
 * free code slots and patches the launch entry word; launches then only
 * carry the returned shader id.  This parser is transport-neutral: the
 * in-process backend registers through agx_shader_register, the g2d
 * backend through g2d_kllm_register inside g2dd.  The sim path parses
 * without registering (no GPU touched).
 */
#include "internal.h"
#include "m4_kuda_image.h"
#include <stdlib.h>
#include <string.h>

struct m4_module_state {
    uint32_t count;
    int ids[];   /* agx shader ids, -1 when not registered (sim) */
};

static int range_ok(size_t size, uint32_t off, uint32_t bytes)
{
    return off <= size && bytes <= size - off;
}

CUresult m4_module_parse(CUmodule mod, const void *image, size_t size_hint)
{
    struct m4_kuda_header hdr;
    /* size_hint is (size_t)-1 when the caller has no size (kuModuleLoadData) */
    if (size_hint < sizeof(hdr))
        return KUDA_ERROR_INVALID_IMAGE;
    memcpy(&hdr, image, sizeof(hdr));
    if (hdr.magic != M4_KUDA_MAGIC || hdr.version != M4_KUDA_VERSION ||
        hdr.header_bytes != sizeof(hdr) ||
        hdr.total_bytes < sizeof(hdr) || hdr.kernel_count == 0 ||
        hdr.kernel_count > KUDA_MAX_KERNELS)
        return KUDA_ERROR_INVALID_IMAGE;
    size_t size = hdr.total_bytes;
    if (size_hint != (size_t)-1 && size_hint < size)
        return KUDA_ERROR_INVALID_IMAGE;
    size_t records_bytes = (size_t)hdr.kernel_count * sizeof(struct m4_kuda_record);
    if (records_bytes / sizeof(struct m4_kuda_record) != hdr.kernel_count ||
        records_bytes > size - sizeof(hdr))
        return KUDA_ERROR_INVALID_IMAGE;

    uint8_t *copy = (uint8_t *)malloc(size);
    struct m4_module_state *state = (struct m4_module_state *)calloc(1,
        sizeof(*state) + hdr.kernel_count * sizeof(int));
    if (!copy || !state) {
        free(copy);
        free(state);
        return KUDA_ERROR_OUT_OF_MEMORY;
    }
    memcpy(copy, image, size);
    state->count = hdr.kernel_count;
    for (uint32_t i = 0; i < hdr.kernel_count; i++)
        state->ids[i] = -1;

    const uint8_t *records = copy + sizeof(hdr);
    for (uint32_t i = 0; i < hdr.kernel_count; i++) {
        struct m4_kuda_record rec;
        memcpy(&rec, records + i * sizeof(rec), sizeof(rec));
        if (rec.name[M4_KUDA_NAME_MAX - 1] != '\0' || rec.nparams == 0 ||
            rec.nparams > M4_KUDA_MAX_PARAMS ||
            rec.pointer_count > M4_KUDA_MAX_RESOURCES ||
            rec.scalar_count > M4_KUDA_MAX_PARAMS ||
            rec.local_size[0] == 0 || rec.local_size[1] == 0 ||
            rec.local_size[2] == 0 ||
            rec.local_size[0] * rec.local_size[1] * rec.local_size[2] > 1024u ||
            rec.uniform_dwords > 64u ||   /* 256-byte params page */
            rec.entry_offset != 0 ||      /* assigned at registration */
            rec.code_entry == 0 || rec.code_entry >= rec.main_bytes ||
            rec.resource_count == 0 || rec.resource_count > 7u ||
            (rec.main_offset & 7u) != 0 || rec.main_bytes == 0 ||
            !range_ok(size, rec.main_offset, rec.main_bytes) ||
            (rec.launch_offset & 7u) != 0 ||
            rec.launch_bytes != 82u + 24u * rec.resource_count ||
            rec.launch_bytes > M4_KUDA_MAX_LAUNCH ||
            !range_ok(size, rec.launch_offset, rec.launch_bytes))
            goto invalid;

        /* native package arguments: the params UBO takes the reserved AGX
           binding 3; SSBOs take dense pointer bindings with 3 skipped
           (m4_kuda_ssbo_binding), so no resource can collide with the page */
        unsigned ssbo_seen = 0;
        for (unsigned r = 0; r < rec.resource_count; r++) {
            unsigned b = rec.resource_binding[r];
            if (rec.resource_kind[r] == M4_KUDA_RESOURCE_UBO) {
                if (b != 3u)
                    goto invalid;
            } else if (rec.resource_kind[r] == M4_KUDA_RESOURCE_SSBO) {
                if (b == 3u || b >= 8u)
                    goto invalid;
                unsigned ptr = m4_kuda_binding_pointer(b);
                if (ptr >= rec.pointer_count || (ssbo_seen & (1u << ptr)))
                    goto invalid;
                ssbo_seen |= 1u << ptr;
            } else {
                goto invalid;
            }
        }

        unsigned scalar_count = 0;
        for (unsigned p = 0; p < rec.nparams; p++) {
            /* the core packs each argument at params[p].offset inside a
               param_total-byte window: keep every parameter inside it */
            if (rec.params[p].ordinal != p ||
                (rec.params[p].size != 4 && rec.params[p].size != 8) ||
                (uint32_t)rec.params[p].offset + rec.params[p].size >
                    rec.param_total)
                goto invalid;
            if (rec.params[p].size == 4)
                scalar_count++;
        }
        if (rec.scalar_count > scalar_count)
            goto invalid;
        for (unsigned p = 0; p < rec.pointer_count; p++) {
            unsigned ordinal = rec.pointer_ordinals[p];
            if (ordinal >= rec.nparams || rec.params[ordinal].size != 8)
                goto invalid;
        }
        for (unsigned p = 0; p < rec.scalar_count; p++) {
            unsigned ordinal = rec.scalars[p].ordinal;
            if (ordinal >= rec.nparams || rec.params[ordinal].size != 4 ||
                rec.scalars[p].uniform_dword >= rec.uniform_dwords)
                goto invalid;
        }
        if (rec.null_mask_present &&
            rec.null_mask_dword >= rec.uniform_dwords)
            goto invalid;
        for (unsigned a = 0; a < 3; a++) {
            if ((rec.gdim_dwords[a] != M4_KUDA_NO_DWORD &&
                 rec.gdim_dwords[a] >= rec.uniform_dwords) ||
                (rec.bdim_dwords[a] != M4_KUDA_NO_DWORD &&
                 rec.bdim_dwords[a] >= rec.uniform_dwords))
                goto invalid;
        }

        struct kuda_kernel_info *k = &mod->kernels[i];
        memcpy(k->name, rec.name, sizeof(k->name));
        k->nparams = rec.nparams;
        k->param_base = rec.param_base;
        k->param_total = rec.param_total;
        k->shared_size = 0;   /* the Apple9 compute subset declines shared mem */
        k->frame_size = rec.scratch_size;
        k->reg_count = 0;
        k->cbank0_size = rec.param_total + rec.uniform_dwords * 4u;
        for (unsigned p = 0; p < rec.nparams; p++) {
            k->params[p].ordinal = rec.params[p].ordinal;
            k->params[p].offset = rec.params[p].offset;
            k->params[p].size = rec.params[p].size;
        }
    }

    mod->image_copy = copy;
    mod->image_size = size;
    mod->arch = M4_KUDA_ARCH;
    mod->nkernels = (int)hdr.kernel_count;
    mod->be_priv = state;
    return KUDA_SUCCESS;

invalid:
    free(copy);
    free(state);
    return KUDA_ERROR_INVALID_IMAGE;
}

/* Record accessor for the backends' first-launch registration seam. */
const struct m4_kuda_record *m4_module_record(CUmodule mod, unsigned index)
{
    const struct m4_module_state *state =
        (const struct m4_module_state *)mod->be_priv;
    if (!state || index >= state->count)
        return NULL;
    const uint8_t *records = mod->image_copy + sizeof(struct m4_kuda_header);
    return (const struct m4_kuda_record *)(records + index *
        sizeof(struct m4_kuda_record));
}

CUresult kuda_sim_module_load_image(CUmodule mod, const void *image,
                                    size_t size_hint)
{
    return m4_module_parse(mod, image, size_hint);
}

int kuda_sim_arch_ok(int arch)
{
    return arch == M4_KUDA_ARCH;
}