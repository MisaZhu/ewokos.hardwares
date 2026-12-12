/*
 * image.c - cubin image loading for the K3 CPU BSP (parse only, no upload).
 *
 * Fills the core's format-neutral kernel table from the machine-independent
 * cubin parser so real sm_8x images bind to the C twins by kernel name.
 */
#include "internal.h"
#include "cubin.h"
#include "k3_kuda_bsp.h"
#include <stdlib.h>
#include <string.h>

CUresult kuda_sim_module_load_image(CUmodule mod, const void *image,
                                    size_t size_hint)
{
    size_t size = cubin_image_size(image, size_hint);
    if (size == 0)
        return KUDA_ERROR_INVALID_IMAGE;
    uint8_t *copy = (uint8_t *)malloc(size);
    if (!copy)
        return KUDA_ERROR_OUT_OF_MEMORY;
    memcpy(copy, image, size);

    struct cubin_image img;
    memset(&img, 0, sizeof(img));
    img.data = copy;
    img.size = size;
    if (cubin_parse(&img, copy, size) != KUBIN_OK) {
        free(copy);
        return KUDA_ERROR_INVALID_IMAGE;
    }
    if (img.sm / 10 != K3_KUDA_SM_MAJOR) {
        free(copy);
        return KUDA_ERROR_NO_BINARY_FOR_GPU;
    }
    /* Module-scope device globals need relocation the loader does not do. */
    if (cubin_needs_relocation(&img)) {
        free(copy);
        return KUDA_ERROR_NOT_SUPPORTED;
    }
    if (img.nkernels > KUDA_MAX_KERNELS) {
        free(copy);
        return KUDA_ERROR_INVALID_IMAGE;
    }

    mod->image_copy = copy;
    mod->image_size = size;
    mod->arch = img.sm;
    mod->nkernels = img.nkernels;
    for (int i = 0; i < img.nkernels; i++) {
        const struct cubin_kernel *k = &img.kernels[i];
        struct kuda_kernel_info *ki = &mod->kernels[i];
        strncpy(ki->name, k->name, KUDA_NAME_MAX - 1);
        ki->name[KUDA_NAME_MAX - 1] = '\0';
        ki->nparams = k->nparams;
        for (unsigned p = 0; p < k->nparams; p++) {
            ki->params[p].ordinal = k->params[p].ordinal;
            ki->params[p].offset = k->params[p].offset;
            ki->params[p].size = k->params[p].size;
        }
        ki->param_base = k->param_base;
        ki->param_total = k->param_total;
        ki->shared_size = k->shared_size;
        ki->frame_size = k->frame_size;
        ki->reg_count = k->reg_count;
        ki->cbank0_size = k->cbank[0].size;
    }
    return KUDA_SUCCESS;
}

int kuda_sim_arch_ok(int arch)
{
    return arch / 10 == K3_KUDA_SM_MAJOR;
}