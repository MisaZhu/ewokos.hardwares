#include "internal.h"
#include "q8b_kuda_image.h"
#include <adreno/adreno_prog.h>
#include <g2dclient/g2dclient.h>
#include <stdlib.h>
#include <string.h>

struct q8b_module_state {
    uint32_t count;
    int handles[];
};

static int range_ok(size_t size, uint32_t off, uint32_t bytes)
{
    return off <= size && bytes <= size - off;
}

static int upload_program(const void *data, uint32_t bytes)
{
    int shm_id = -1;
    uint32_t *va = NULL;
    ewokos_addr_t phy = 0;
    if (g2d_shm_alloc_phy(bytes, &shm_id, &va, &phy) != 0)
        return -1;
    memcpy(va, data, bytes);
    g2d_cl_program_req_t req;
    req.blob = g2d_canvas(shm_id, bytes, bytes / 4u, 1);
    req.blob.phy = phy;
    int handle = g2d_cl_program(&req);
    g2d_shm_free(va);
    return handle;
}

CUresult q8b_module_parse(CUmodule mod, const void *image, size_t size_hint,
                          int upload)
{
    struct q8b_kuda_header hdr;
    /* size_hint is (size_t)-1 when the caller has no size (kuModuleLoadData) */
    if (size_hint < sizeof(hdr))
        return KUDA_ERROR_INVALID_IMAGE;
    memcpy(&hdr, image, sizeof(hdr));
    if (hdr.magic != Q8B_KUDA_MAGIC || hdr.version != Q8B_KUDA_VERSION ||
        hdr.header_bytes != sizeof(hdr) ||
        hdr.total_bytes < sizeof(hdr) || hdr.kernel_count == 0 ||
        hdr.kernel_count > KUDA_MAX_KERNELS)
        return KUDA_ERROR_INVALID_IMAGE;
    size_t size = hdr.total_bytes;
    if (size_hint != (size_t)-1 && size_hint < size)
        return KUDA_ERROR_INVALID_IMAGE;
    size_t records_bytes = (size_t)hdr.kernel_count * sizeof(struct q8b_kuda_record);
    if (records_bytes / sizeof(struct q8b_kuda_record) != hdr.kernel_count ||
        records_bytes > size - sizeof(hdr))
        return KUDA_ERROR_INVALID_IMAGE;

    uint8_t *copy = (uint8_t *)malloc(size);
    struct q8b_module_state *state = (struct q8b_module_state *)calloc(1,
        sizeof(*state) + hdr.kernel_count * sizeof(int));
    if (!copy || !state) {
        free(copy);
        free(state);
        return KUDA_ERROR_OUT_OF_MEMORY;
    }
    memcpy(copy, image, size);
    state->count = hdr.kernel_count;
    for (uint32_t i = 0; i < hdr.kernel_count; i++)
        state->handles[i] = -1;

    const uint8_t *records = copy + sizeof(hdr);
    for (uint32_t i = 0; i < hdr.kernel_count; i++) {
        struct q8b_kuda_record rec;
        memcpy(&rec, records + i * sizeof(rec), sizeof(rec));
        if (rec.name[Q8B_KUDA_NAME_MAX - 1] != '\0' || rec.nparams == 0 ||
            rec.nparams > Q8B_KUDA_MAX_PARAMS ||
            rec.pointer_count > Q8B_KUDA_MAX_SSBO ||
            rec.scalar_count > Q8B_KUDA_MAX_PARAMS ||
            rec.local_size[0] == 0 || rec.local_size[1] == 0 ||
            rec.local_size[2] == 0 ||
            rec.local_size[0] * rec.local_size[1] * rec.local_size[2] > 256u ||
            (rec.blob_offset & 7u) != 0 ||
            !range_ok(size, rec.blob_offset, rec.blob_bytes) ||
            rec.blob_bytes < sizeof(adreno_prog_blob_t))
            goto invalid;

        adreno_prog_blob_t blob;
        memcpy(&blob, copy + rec.blob_offset, sizeof(blob));
        if (blob.magic != ADRENO_PROG_MAGIC ||
            blob.version != ADRENO_PROG_VERSION || blob.is_geom != 0 ||
            rec.blob_bytes != sizeof(blob) + blob.payload_bytes ||
            blob.kern[0].binary_words == 0 ||
            blob.kern[1].binary_words != 0 ||
            blob.kern[0].num_ssbo != rec.pointer_count ||
            blob.kern[0].uniform_blob_dwords != rec.uniform_dwords ||
            memcmp(blob.kern[0].local_size, rec.local_size,
                   sizeof(rec.local_size)) != 0)
            goto invalid;

        unsigned scalar_count = 0;
        for (unsigned p = 0; p < rec.nparams; p++) {
            /* the core packs each argument at params[p].offset inside a
               param_total-byte window: keep every parameter inside it, as
               the cubin parser does for KPARAM_INFO */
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
        /* the null mask is one more uniform dword: same bound as a scalar */
        if (rec.null_mask_present &&
            rec.null_mask_dword >= rec.uniform_dwords)
            goto invalid;

        struct kuda_kernel_info *k = &mod->kernels[i];
        memcpy(k->name, rec.name, sizeof(k->name));
        k->nparams = rec.nparams;
        k->param_base = rec.param_base;
        k->param_total = rec.param_total;
        k->shared_size = rec.shared_size;
        k->frame_size = rec.frame_size;
        k->reg_count = rec.reg_count;
        k->cbank0_size = rec.cbank0_size;
        for (unsigned p = 0; p < rec.nparams; p++) {
            k->params[p].ordinal = rec.params[p].ordinal;
            k->params[p].offset = rec.params[p].offset;
            k->params[p].size = rec.params[p].size;
        }
        if (upload) {
            state->handles[i] = upload_program(copy + rec.blob_offset,
                                               rec.blob_bytes);
            if (state->handles[i] < 0)
                goto upload_failed;
        }
    }

    mod->image_copy = copy;
    mod->image_size = size;
    mod->arch = Q8B_KUDA_ARCH;
    mod->nkernels = (int)hdr.kernel_count;
    mod->be_priv = state;
    return KUDA_SUCCESS;

upload_failed:
    for (uint32_t i = 0; i < hdr.kernel_count; i++) {
        if (state->handles[i] >= 0) {
            g2d_cl_program_free_req_t req = { state->handles[i] };
            g2d_cl_program_free(&req);
        }
    }
    free(copy);
    free(state);
    return KUDA_ERROR_LAUNCH_FAILED;
invalid:
    free(copy);
    free(state);
    return KUDA_ERROR_INVALID_IMAGE;
}

CUresult kuda_sim_module_load_image(CUmodule mod, const void *image,
                                    size_t size_hint)
{
    return q8b_module_parse(mod, image, size_hint, 0);
}

int kuda_sim_arch_ok(int arch)
{
    return arch == Q8B_KUDA_ARCH;
}
