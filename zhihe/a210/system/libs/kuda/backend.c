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
static unsigned long quant_launches[TOQR_Q6_K + 1];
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

static int contains(CUcontext ctx, CUdeviceptr address, size_t bytes, size_t alignment)
{
    if (address % alignment)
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

/* The module exposes the operators used by this Llama engine. Other
 * operators continue to use the scalar KUDA implementations. */
static const char *const llama_ops[] = {
    "vec_add", "rmsnorm", "gemv", "silu", "vec_mul", "rope_scaled",
    "rope_neox", "rope_neox_scaled", "attention_decode_gqa",
    "q4k_gemv", "q6k_gemv", "q4k_row", "q6k_row"
};
static const unsigned short add_sizes[] = {8, 8, 8, 4};
static const unsigned short gemv_sizes[] = {8, 8, 8, 4, 4};
enum { TOQR_SHL = 1, TOQR_SCALAR = 2, TOQR_RVV = 3 };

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
    const char *shl = TOQR_LLAMA_SHL, *scalar = TOQR_LLAMA_SCALAR, *rvv = TOQR_LLAMA_RVV;
    if (length == strlen(rvv) && !memcmp(image, rvv, length))
        mod->arch = TOQR_RVV;
    else if (length == strlen(shl) && !memcmp(image, shl, length))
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
        if (mod->arch == TOQR_RVV &&
            (!strcmp(op->name, "q4k_gemv") || !strcmp(op->name, "q6k_gemv")) &&
            (op->nparams != 5 || memcmp(op->param_size, gemv_sizes, sizeof(gemv_sizes))))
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

static int is_1d(const struct kuda_launch_cfg *cfg)
{
    return !cfg->smem && cfg->block[1] == 1 && cfg->block[2] == 1 &&
           cfg->grid[1] == 1 && cfg->grid[2] == 1;
}

static CUresult launch_add(CUcontext ctx, const struct kuda_launch_cfg *cfg)
{
    if (cfg->params_size != 28 || !is_1d(cfg))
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
    if (!contains(ctx, a, bytes, _Alignof(float)) ||
        !contains(ctx, b, bytes, _Alignof(float)) ||
        !contains(ctx, c, bytes, _Alignof(float)))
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

static int overlaps(CUdeviceptr a, size_t a_bytes, CUdeviceptr b, size_t b_bytes)
{
    return a <= b ? b - a < a_bytes : a - b < b_bytes;
}

static CUresult launch_gemv(CUcontext ctx, const struct kuda_launch_cfg *cfg,
                           enum toqr_quant_format format)
{
    /* The portable GPU twin always grid-strides over all rows with a
     * positive number of warps. A native launch executes that same work. */
    const unsigned warp_size = 32;
    if (cfg->params_size != 32 || !is_1d(cfg) || cfg->block[0] % warp_size)
        return KUDA_ERROR_NOT_SUPPORTED;

    const uint8_t *args = cfg->params;
    CUdeviceptr w, x, y;
    int32_t rows, cols;
    memcpy(&w, args, 8);
    memcpy(&x, args + 8, 8);
    memcpy(&y, args + 16, 8);
    memcpy(&rows, args + 24, 4);
    memcpy(&cols, args + 28, 4);
    if (rows < 0 || cols <= 0 || cols % TOQR_K_BLOCK)
        return KUDA_ERROR_INVALID_VALUE;
    if (rows == 0)
        return KUDA_SUCCESS;

    const size_t block_bytes = format == TOQR_Q4_K ? TOQR_Q4_K_BYTES : TOQR_Q6_K_BYTES;
    const size_t row_bytes = (size_t)(cols / TOQR_K_BLOCK) * block_bytes;
    /* rows and cols are int32_t and the BSP is RV64. These spans fit size_t. */
    const size_t w_bytes = (size_t)rows * row_bytes;
    const size_t x_bytes = (size_t)cols * sizeof(float);
    const size_t y_bytes = (size_t)rows * sizeof(float);
    if (!contains(ctx, w, w_bytes, 1) ||
        !contains(ctx, x, x_bytes, _Alignof(float)) ||
        !contains(ctx, y, y_bytes, _Alignof(float)) ||
        overlaps(y, y_bytes, w, w_bytes) || overlaps(y, y_bytes, x, x_bytes))
        return KUDA_ERROR_INVALID_VALUE;

    const void *weights = (const void *)(uintptr_t)w;
    const float *input = (const float *)(uintptr_t)x;
    float *output = (float *)(uintptr_t)y;
    if (format == TOQR_Q4_K)
        toqr_rvv_q4k_gemv(weights, input, output, rows, cols);
    else
        toqr_rvv_q6k_gemv(weights, input, output, rows, cols);
    ++quant_launches[format];
    return KUDA_SUCCESS;
}

static CUresult launch(CUcontext ctx, CUfunction f, const struct kuda_launch_cfg *cfg)
{
    if (f->mod->arch != TOQR_SCALAR && f->kernel == &f->mod->kernels[0])
        return launch_add(ctx, cfg);
    if (f->mod->arch == TOQR_RVV) {
        if (!strcmp(f->kernel->name, "q4k_gemv"))
            return launch_gemv(ctx, cfg, TOQR_Q4_K);
        if (!strcmp(f->kernel->name, "q6k_gemv"))
            return launch_gemv(ctx, cfg, TOQR_Q6_K);
    }
    return kuda_backend_sim()->launch(ctx, f, cfg);
}

unsigned long toqr_quant_launches(enum toqr_quant_format format)
{
    return quant_launches[format];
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
