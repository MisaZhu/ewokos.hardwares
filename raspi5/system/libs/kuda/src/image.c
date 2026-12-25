#include "internal.h"
#include "v3d_kuda_image.h"
#include <g2dclient/g2dclient.h>
#include <ewoksys/klog.h>
#include <ewoksys/dma.h>
#include <stdlib.h>
#include <string.h>

struct v3d_module_state {
    uint32_t count;
    int handles[];
};

static int range_ok(size_t size, uint32_t off, uint32_t bytes)
{
    return off <= size && bytes <= size - off;
}

int v3d_upload_program(const void *data, uint32_t bytes)
{
    /* transient dma run: the daemon attaches the dma canvas, copies the
       QPU into its own GPU dma inside bsp_cl_program and detaches before
       answering, so the run can go back as soon as the verb returns */
    ewokos_addr_t va = dma_alloc(bytes);
    if (!va) {
        slog("kuda-v3d: dma_alloc %u bytes failed\n", bytes);
        return -1;
    }
    memcpy((void *)(uintptr_t)va, data, bytes);
    g2d_cl_program_req_t req;
    req.blob = g2d_canvas_dma(va, bytes, bytes / 4u, 1);
    int handle = g2d_cl_program(&req);
    if (handle < 0)
        slog("kuda-v3d: cl_program %u bytes failed rc=%d\n", bytes, handle);
    dma_free(va);
    return handle;
}

CUresult v3d_module_parse(CUmodule mod, const void *image, size_t size_hint,
                          int upload)
{
    struct v3d_kuda_header hdr;
    /* size_hint is (size_t)-1 when the caller has no size (kuModuleLoadData) */
    if (size_hint < sizeof(hdr))
        return KUDA_ERROR_INVALID_IMAGE;
    memcpy(&hdr, image, sizeof(hdr));
    if (hdr.magic != V3D_KUDA_MAGIC || hdr.version != V3D_KUDA_VERSION ||
        hdr.header_bytes != sizeof(hdr) ||
        hdr.total_bytes < sizeof(hdr) || hdr.kernel_count == 0 ||
        hdr.kernel_count > KUDA_MAX_KERNELS)
        return KUDA_ERROR_INVALID_IMAGE;
    size_t size = hdr.total_bytes;
    if (size_hint != (size_t)-1 && size_hint < size)
        return KUDA_ERROR_INVALID_IMAGE;
    size_t records_bytes = (size_t)hdr.kernel_count * sizeof(struct v3d_kuda_record);
    if (records_bytes / sizeof(struct v3d_kuda_record) != hdr.kernel_count ||
        records_bytes > size - sizeof(hdr))
        return KUDA_ERROR_INVALID_IMAGE;

    uint8_t *copy = (uint8_t *)malloc(size);
    struct v3d_module_state *state = (struct v3d_module_state *)calloc(1,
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
        struct v3d_kuda_record rec;
        memcpy(&rec, records + i * sizeof(rec), sizeof(rec));
        if (rec.name[V3D_KUDA_NAME_MAX - 1] != '\0' || rec.nparams == 0 ||
            rec.nparams > V3D_KUDA_MAX_PARAMS ||
            rec.pointer_count > V3D_KUDA_MAX_SSBO ||
            rec.scalar_count > V3D_KUDA_MAX_PARAMS ||
            rec.local_size[0] == 0 || rec.local_size[1] == 0 ||
            rec.local_size[2] == 0 ||
            rec.local_size[0] * rec.local_size[1] * rec.local_size[2] > 256u ||
            rec.shared_size != 0 ||
            rec.uniform_dwords > G2D_CL_BATCH_UNIFORMS ||
            (rec.blob_offset & 7u) != 0 ||
            !range_ok(size, rec.blob_offset, rec.blob_bytes) ||
            rec.blob_bytes < sizeof(g2d_pgl_program_blob_t))
            goto invalid;

        /* compute-only g2d_pgl_program_blob_t: the same wire format the
           daemon's vc_cl_program validates before v3d_3d_program uploads it */
        g2d_pgl_program_blob_t blob;
        memcpy(&blob, copy + rec.blob_offset, sizeof(blob));
        if (blob.magic != G2D_PGL_PROGRAM_MAGIC ||
            blob.version != G2D_PGL_PROGRAM_VERSION ||
            rec.blob_bytes != sizeof(blob) + blob.payload_bytes ||
            blob.vs_qpu_words != 0 || blob.fs_qpu_words != 0 ||
            blob.coord_qpu_words != 0 || blob.cs2_qpu_words != 0 ||
            blob.cs_qpu_words == 0 || blob.cs_is_geom != 0 ||
            blob.cs_shared_size != 0 ||
            blob.cs_num_uniforms > 16384u || /* V3D_3D_PROG_MAX_UNIF */
            blob.payload_bytes != (blob.cs_qpu_words +
                                   blob.cs_num_uniforms * 2u) * 4u ||
            blob.cs_spill_size != rec.spill_size ||
            memcmp(blob.cs_local_size, rec.local_size,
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
        /* gridDim/blockDim launcher-packed uniforms: same bound, or absent */
        for (unsigned a = 0; a < 3; a++) {
            if ((rec.gdim_dwords[a] != V3D_KUDA_NO_DWORD &&
                 rec.gdim_dwords[a] >= rec.uniform_dwords) ||
                (rec.bdim_dwords[a] != V3D_KUDA_NO_DWORD &&
                 rec.bdim_dwords[a] >= rec.uniform_dwords))
                goto invalid;
        }

        struct kuda_kernel_info *k = &mod->kernels[i];
        memcpy(k->name, rec.name, sizeof(k->name));
        k->nparams = rec.nparams;
        k->param_base = rec.param_base;
        k->param_total = rec.param_total;
        k->shared_size = rec.shared_size;
        k->frame_size = rec.spill_size;
        k->reg_count = 0;
        k->cbank0_size = rec.param_total + rec.uniform_dwords * 4u;
        for (unsigned p = 0; p < rec.nparams; p++) {
            k->params[p].ordinal = rec.params[p].ordinal;
            k->params[p].offset = rec.params[p].offset;
            k->params[p].size = rec.params[p].size;
        }
        if (upload) {
            state->handles[i] = v3d_upload_program(copy + rec.blob_offset,
                                                   rec.blob_bytes);
            if (state->handles[i] < 0)
                goto upload_failed;
        }
    }

    mod->image_copy = copy;
    mod->image_size = size;
    mod->arch = V3D_KUDA_ARCH;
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
    return v3d_module_parse(mod, image, size_hint, 0);
}

int kuda_sim_arch_ok(int arch)
{
    return arch == V3D_KUDA_ARCH;
}