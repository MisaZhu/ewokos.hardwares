// SPDX-License-Identifier: Apache-2.0
#include "internal.h"
#include "toqr.h"
#include <kuda_sim.h>
#include <ewoksys/sys.h>
#include <ewoksys/syscall.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/* All allocations live in the address space of the invoking process. Keep
 * the core's synchronous host allocator, copies, streams and event timing.
 * Track its extents so a native launch can check the entire tensor range. */
struct span {
    struct span *next;
    CUcontext owner;
    CUdeviceptr base;
    size_t bytes;
};

static struct span *spans;
static unsigned long shl_launches;
static const char module_image[] = TOQR_MODULE_IMAGE;

static CUresult memory_info(CUcontext ctx, size_t *available, size_t *total)
{
    (void)ctx;
    sys_state_t state = {0};
    if (syscall1(SYS_GET_SYS_STATE, (ewokos_addr_t)&state) < 0)
        return KUDA_ERROR_NOT_SUPPORTED;
    *total = state.allocable_ram;
    *available = state.mem.free;
    return KUDA_SUCCESS;
}

static CUresult total_memory(CUdevice dev, size_t *total)
{
    (void)dev;
    size_t available;
    return memory_info(NULL, &available, total);
}

static CUresult alloc_span(CUcontext ctx, CUdeviceptr *address, size_t bytes)
{
    struct span *span = malloc(sizeof(*span));
    if (!span)
        return KUDA_ERROR_OUT_OF_MEMORY;
    CUresult r = kuda_backend_sim()->mem_alloc(ctx, address, bytes);
    if (r != KUDA_SUCCESS) {
        free(span);
        return r;
    }
    *span = (struct span){spans, ctx, *address, bytes};
    spans = span;
    return KUDA_SUCCESS;
}

static CUresult free_span(CUcontext ctx, CUdeviceptr address)
{
    for (struct span **p = &spans; *p; p = &(*p)->next) {
        struct span *s = *p;
        if (s->owner == ctx && s->base == address) {
            CUresult r = kuda_backend_sim()->mem_free(ctx, address);
            if (r == KUDA_SUCCESS) {
                *p = s->next;
                free(s);
            }
            return r;
        }
    }
    return KUDA_ERROR_INVALID_VALUE;
}

static CUresult destroy_ctx(CUcontext ctx)
{
    for (struct span **p = &spans; *p;) {
        struct span *s = *p;
        if (s->owner == ctx) {
            *p = s->next;
            free(s);
        } else {
            p = &s->next;
        }
    }
    return kuda_backend_sim()->ctx_destroy(ctx);
}

static int contains(CUcontext ctx, CUdeviceptr address, size_t bytes)
{
    if (address % _Alignof(float))
        return 0;
    for (const struct span *s = spans; s; s = s->next) {
        if (s->owner == ctx && bytes <= s->bytes && address >= s->base &&
            address - s->base <= s->bytes - bytes)
            return 1;
    }
    return 0;
}

static CUresult device_name(CUdevice dev, char *dest, int len)
{
    (void)dev;
    strncpy(dest, "TOQR / SHL RVV", (size_t)len - 1);
    dest[len - 1] = 0;
    return KUDA_SUCCESS;
}

/* Restrict the model module to the operators used by this Llama engine.
 * Only vec_add has an SHL route. Keep the same portable implementation
 * for every other operator in both arms of the comparison. */
static const char *const llama_ops[] = {
    "vec_add", "rmsnorm", "gemv", "silu", "vec_mul", "rope_scaled",
    "rope_neox", "rope_neox_scaled", "attention_decode_gqa",
    "q4k_gemv", "q6k_gemv", "q4k_row", "q6k_row"
};
static const unsigned short add_sizes[] = {8, 8, 8, 4};
enum { TOQR_SHL = 1, TOQR_SCALAR = 2 };

static void describe(struct kuda_kernel_info *k, const char *name,
                     unsigned n, const unsigned short *sizes)
{
    strcpy(k->name, name);
    k->nparams = n;
    unsigned off = 0;
    for (unsigned i = 0; i < n; ++i) {
        unsigned width = sizes[i];
        off = (off + width - 1) & ~(width - 1);
        k->params[i] = (struct kuda_param){i, off, width};
        off += width;
    }
    k->param_total = (off + 3) & ~3u;
}

static CUresult load_image(CUmodule mod, const void *image, size_t length)
{
    if (length == sizeof(module_image) - 1 &&
        memcmp(image, module_image, length) == 0) {
        describe(&mod->kernels[0], "vec_add", 4, add_sizes);
        mod->nkernels = 1;
        mod->arch = TOQR_SHL;
        return KUDA_SUCCESS;
    }
    const char *rvv = TOQR_LLAMA_SHL, *scalar = TOQR_LLAMA_SCALAR;
    if (length == strlen(rvv) && !memcmp(image, rvv, length))
        mod->arch = TOQR_SHL;
    else if (length == strlen(scalar) && !memcmp(image, scalar, length))
        mod->arch = TOQR_SCALAR;
    else
        return KUDA_ERROR_INVALID_IMAGE;
    const struct kuda_sim_module *registry = &kuda_sim_module_ops;
    for (unsigned i = 0; i < sizeof(llama_ops) / sizeof(*llama_ops); ++i) {
        unsigned j = 0;
        while (j < registry->nkernels && strcmp(llama_ops[i], registry->kernels[j].name))
            ++j;
        if (j == registry->nkernels)
            return KUDA_ERROR_NOT_SUPPORTED;
        const struct kuda_sim_kernel *op = &registry->kernels[j];
        if (i == 0 && (op->nparams != 4 || memcmp(op->param_size, add_sizes, sizeof(add_sizes))))
            return KUDA_ERROR_INVALID_IMAGE;
        describe(&mod->kernels[i], op->name, op->nparams, op->param_size);
        ++mod->nkernels;
    }
    mod->be_priv = (void *)registry;
    return KUDA_SUCCESS;
}

static CUresult refuse_sim_module(CUmodule mod)
{
    (void)mod;
    return KUDA_ERROR_NOT_SUPPORTED;
}

static CUresult launch(CUcontext ctx, CUfunction f, const struct kuda_launch_cfg *cfg)
{
    if (f->mod->arch == TOQR_SCALAR || f->kernel != &f->mod->kernels[0])
        return kuda_backend_sim()->launch(ctx, f, cfg);
    if (cfg->params_size != 28 ||
        cfg->smem || cfg->block[1] != 1 || cfg->block[2] != 1 ||
        cfg->grid[1] != 1 || cfg->grid[2] != 1)
        return KUDA_ERROR_NOT_SUPPORTED;
    const uint8_t *args = cfg->params;
    CUdeviceptr a, b, c;
    int32_t n;
    memcpy(&a, args, 8);
    memcpy(&b, args + 8, 8);
    memcpy(&c, args + 16, 8);
    memcpy(&n, args + 24, 4);
    if (n < 0)
        return KUDA_ERROR_INVALID_VALUE;
    if (n == 0)
        return KUDA_SUCCESS;
    size_t bytes = (size_t)n * sizeof(float);
    if (!contains(ctx, a, bytes) || !contains(ctx, b, bytes) || !contains(ctx, c, bytes))
        return KUDA_ERROR_INVALID_VALUE;
    uint64_t threads = (uint64_t)cfg->grid[0] * cfg->block[0];
    if (threads < (unsigned)n)
        n = (int)threads;
    if (!toqr_shl_add((const float *)(uintptr_t)a, (const float *)(uintptr_t)b,
                      (float *)(uintptr_t)c, n))
        return KUDA_ERROR_LAUNCH_FAILED;
    ++shl_launches;
    return KUDA_SUCCESS;
}

unsigned long toqr_shl_launches(void)
{
    return shl_launches;
}

const struct kuda_backend *kuda_backend_bsp(void)
{
    static struct kuda_backend ops;
    ops = *kuda_backend_sim();
    ops.name = "toqr";
    ops.probe = toqr_rvv_available;
    ops.device_name = device_name;
    ops.device_total_mem = total_memory;
    ops.mem_info = memory_info;
    ops.module_load_image = load_image;
    ops.module_load = refuse_sim_module;
    ops.mem_alloc = alloc_span;
    ops.mem_free = free_span;
    ops.ctx_destroy = destroy_ctx;
    ops.launch = launch;
    return &ops;
}
