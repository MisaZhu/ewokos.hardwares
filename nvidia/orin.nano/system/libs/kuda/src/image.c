/*
 * image.c - cubin (KUDA ELF) image loading for the Orin GA10B BSP.
 *
 * Fills the core's format-neutral kernel table from the machine-independent
 * cubin parser (projects/kuda core).  The hardware path additionally uploads
 * code/constant banks through libga10b, which keeps them for the process
 * lifetime (the g2dd model); the host-side image copy stays owned by the
 * core.  KUDA_SIM builds compile the upload out and serve the sim backend's
 * binary-image hook with the same parse.
 */
#include "internal.h"
#include <stdio.h>
#include "cubin.h"
#include "orin_kuda_bsp.h"
#include <stdlib.h>
#include <string.h>
#ifndef KUDA_SIM
#include <ga10b/ga10b_dev.h>
#endif

CUresult orin_module_parse(CUmodule mod, const void *image, size_t size_hint,
                           int upload)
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
    /* Cubins are forward-compatible within a major compute capability:
     * sm_80..sm_89 images run on sm_87.  sm_90+ (Hopper QMD v4) does not. */
    if (img.sm / 10 != KUDA_GA10B_SM / 10) {
        free(copy);
        return KUDA_ERROR_NO_BINARY_FOR_GPU;
    }
    /* Module-scope device globals need .nv.global storage plus relocation
     * of the bank-4 address table.  The GA10B upload implements the bank-4
     * R_CUDA_64 pattern (cubin_reloc_supported); refuse anything else
     * rather than run code that reads unrelocated addresses. */
    if (cubin_needs_relocation(&img) && !cubin_reloc_supported(&img)) {
        printf("DBG reloc nrelocs=%u ginit=%u gbss=%u nk=%u sm=%u size=%u\n",
               img.nrelocs, img.global_init_size, img.global_bss_size,
               img.nkernels, img.sm, img.size);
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

#ifndef KUDA_SIM
    if (upload) {
        ga10b_module_t *m = ga10b_dev_module(copy, (uint32_t)size);
        if (!m) {
            free(copy);
            mod->image_copy = NULL;
            return KUDA_ERROR_UNKNOWN;
        }
        mod->be_priv = m;
    }
#else
    (void)upload;
#endif
    return KUDA_SUCCESS;
}

CUresult kuda_sim_module_load_image(CUmodule mod, const void *image,
                                    size_t size_hint)
{
    return orin_module_parse(mod, image, size_hint, 0);
}

int kuda_sim_arch_ok(int arch)
{
    return arch / 10 == KUDA_GA10B_SM / 10;
}