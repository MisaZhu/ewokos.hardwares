// SPDX-License-Identifier: Apache-2.0
#include "internal.h"
#include "toqr.h"
#include "tile_attention_rvv.h"
#include "llama_ops_rvv.h"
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
static unsigned long launches[TOQR_OP_COUNT];

/* Use KUDA's synchronous host services without its compute dispatch. */
const struct kuda_backend *toqr_host_services(void);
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
    CUresult r = toqr_host_services()->mem_alloc(ctx, address, bytes);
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
            CUresult r = toqr_host_services()->mem_free(ctx, address);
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
    return toqr_host_services()->ctx_destroy(ctx);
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
    strncpy(dest, TOQR_DEVICE_NAME, (size_t)len - 1);
    dest[len - 1] = 0;
    return KUDA_SUCCESS;
}

struct operator_abi {
    const char *name;
    unsigned nparams;
    unsigned short widths[10];
};

static const struct operator_abi operators[TOQR_OP_COUNT] = {
    [TOQR_ADD]        = {"vec_add",              4, {8, 8, 8, 4}},
    [TOQR_MUL]        = {"vec_mul",              4, {8, 8, 8, 4}},
    [TOQR_SILU]       = {"silu",                 2, {8, 4}},
    [TOQR_RMS]        = {"rmsnorm",              6, {8, 8, 8, 4, 4, 4}},
    [TOQR_FP32_GEMV]  = {"gemv",                 6, {8, 8, 8, 8, 4, 4}},
    [TOQR_Q4_GEMV]    = {"q4k_gemv",             5, {8, 8, 8, 4, 4}},
    [TOQR_Q6_GEMV]    = {"q6k_gemv",             5, {8, 8, 8, 4, 4}},
    [TOQR_Q4_ROW]     = {"q4k_row",              4, {8, 8, 4, 4}},
    [TOQR_Q6_ROW]     = {"q6k_row",              4, {8, 8, 4, 4}},
    [TOQR_ROPE]       = {"rope_scaled",          7, {8, 4, 4, 4, 4, 4, 8}},
    [TOQR_NEOX]       = {"rope_neox",            6, {8, 4, 4, 4, 4, 4}},
    [TOQR_NEOX_SCALE] = {"rope_neox_scaled",     7, {8, 4, 4, 4, 4, 4, 8}},
    [TOQR_GQA]        = {"attention_decode_gqa", 10, {8, 8, 8, 8, 4, 4, 4, 4, 4, 4}},
};

static void describe(struct kuda_kernel_info *kernel, const struct operator_abi *op)
{
    strcpy(kernel->name, op->name);
    kernel->nparams = op->nparams;
    unsigned off = 0;
    for (unsigned i = 0; i < op->nparams; ++i) {
        unsigned width = op->widths[i];
        off = (off + width - 1) & ~(width - 1);
        kernel->params[i] = (struct kuda_param){i, off, width};
        off += width;
    }
    kernel->param_total = (off + 3) & ~3u;
}

static CUresult load_image(CUmodule mod, const void *image, size_t length)
{
    size_t count;
    if (length == sizeof(module_image) - 1 && !memcmp(image, module_image, length))
        count = 1;
    else if (length == sizeof(TOQR_LLAMA_TILE) - 1 && !memcmp(image, TOQR_LLAMA_TILE, length))
        count = TOQR_OP_COUNT;
    else
        return KUDA_ERROR_INVALID_IMAGE;

    for (size_t i = 0; i < count; ++i)
        describe(&mod->kernels[i], &operators[i]);
    mod->nkernels = count;
    return KUDA_SUCCESS;
}

static CUresult refuse_sim_module(CUmodule mod)
{
    (void)mod;
    return KUDA_ERROR_NOT_SUPPORTED;
}

static int32_t read_int(const uint8_t *args, size_t offset)
{
    int32_t value;
    memcpy(&value, args + offset, sizeof(value));
    return value;
}

static float read_float(const uint8_t *args, size_t offset)
{
    float value;
    memcpy(&value, args + offset, sizeof(value));
    return value;
}

static CUdeviceptr read_ptr(const uint8_t *args, size_t offset)
{
    CUdeviceptr value;
    memcpy(&value, args + offset, sizeof(value));
    return value;
}

static int overlaps(CUdeviceptr a, size_t a_bytes, CUdeviceptr b, size_t b_bytes)
{
    return a <= b ? b - a < a_bytes : a - b < b_bytes;
}

static int float_span(CUcontext ctx, CUdeviceptr addr, size_t count)
{
    return count <= SIZE_MAX / sizeof(float) &&
           contains(ctx, addr, count * sizeof(float), _Alignof(float));
}

static const float *input(CUdeviceptr address)
{
    return (const float *)(uintptr_t)address;
}

static float *output(CUdeviceptr address)
{
    return (float *)(uintptr_t)address;
}

static CUresult launch_elementwise(CUcontext ctx, enum toqr_op op,
                                   const uint8_t *args, uint64_t threads)
{
    CUdeviceptr a = read_ptr(args, 0);
    int n = read_int(args, op == TOQR_SILU ? 8 : 24);
    if (n < 0)
        return KUDA_ERROR_INVALID_VALUE;
    if (!n)
        return KUDA_SUCCESS;
    /* Validate all declared elements, including when the grid is shorter. */
    if (!float_span(ctx, a, n))
        return KUDA_ERROR_INVALID_VALUE;
    size_t count = threads < (uint64_t)n ? threads : (uint64_t)n;
    if (op == TOQR_SILU) {
        toqr_rvv_silu(output(a), count);
        return KUDA_SUCCESS;
    }

    CUdeviceptr b = read_ptr(args, 8), c = read_ptr(args, 16);
    size_t bytes = (size_t)n * sizeof(float);
    if (!float_span(ctx, b, n) || !float_span(ctx, c, n) ||
        (a != c && overlaps(a, bytes, c, bytes)) ||
        (b != c && overlaps(b, bytes, c, bytes)))
        return KUDA_ERROR_INVALID_VALUE;
    if (op == TOQR_ADD)
        toqr_rvv_vec_add(input(a), input(b), output(c), count);
    else
        toqr_rvv_vec_mul(input(a), input(b), output(c), count);
    return KUDA_SUCCESS;
}

static CUresult launch_rms(CUcontext ctx, const uint8_t *args, uint64_t threads)
{
    CUdeviceptr x = read_ptr(args, 0), gamma = read_ptr(args, 8), y = read_ptr(args, 16);
    int rows = read_int(args, 24), cols = read_int(args, 28);
    float eps = read_float(args, 32);
    if (rows <= 0 || cols <= 0 || !(eps >= 0.0f))
        return KUDA_ERROR_INVALID_VALUE;
    size_t elements = (size_t)rows * cols;
    size_t bytes = elements * sizeof(float);
    if (!float_span(ctx, x, elements) || !float_span(ctx, y, elements) ||
        !float_span(ctx, gamma, cols) ||
        (x != y && overlaps(x, bytes, y, bytes)) ||
        overlaps(y, bytes, gamma, (size_t)cols * sizeof(float)))
        return KUDA_ERROR_INVALID_VALUE;

    int active_rows = threads < (uint64_t)rows ? (int)threads : rows;
    toqr_rvv_rmsnorm(input(x), input(gamma), output(y), active_rows, cols, eps);
    return KUDA_SUCCESS;
}

static size_t quant_row_bytes(enum toqr_op op, int cols)
{
    const size_t bytes = op == TOQR_Q4_GEMV || op == TOQR_Q4_ROW ? TOQR_Q4_K_BYTES : TOQR_Q6_K_BYTES;
    return (size_t)(cols / TOQR_K_BLOCK) * bytes;
}

static CUresult launch_gemv(CUcontext ctx, enum toqr_op op, const uint8_t *args)
{
    const int fp32 = op == TOQR_FP32_GEMV;
    CUdeviceptr w = read_ptr(args, 0), x = read_ptr(args, 8);
    CUdeviceptr y = read_ptr(args, fp32 ? 24 : 16);
    int rows = read_int(args, fp32 ? 32 : 24), cols = read_int(args, fp32 ? 36 : 28);
    if (rows < 0 || cols <= 0 || (!fp32 && cols % TOQR_K_BLOCK))
        return KUDA_ERROR_INVALID_VALUE;
    if (!rows)
        return KUDA_SUCCESS;
    size_t row_bytes = fp32 ? (size_t)cols * sizeof(float) : quant_row_bytes(op, cols);
    size_t w_bytes = (size_t)rows * row_bytes;
    size_t x_bytes = (size_t)cols * sizeof(float);
    size_t y_bytes = (size_t)rows * sizeof(float);
    if (!contains(ctx, w, w_bytes, fp32 ? _Alignof(float) : 1) ||
        !float_span(ctx, x, cols) || !float_span(ctx, y, rows) ||
        overlaps(y, y_bytes, w, w_bytes) || overlaps(y, y_bytes, x, x_bytes))
        return KUDA_ERROR_INVALID_VALUE;

    if (fp32) {
        CUdeviceptr bias = read_ptr(args, 16);
        if (bias && (!float_span(ctx, bias, rows) ||
                     (bias != y && overlaps(y, y_bytes, bias, y_bytes))))
            return KUDA_ERROR_INVALID_VALUE;
        toqr_rvv_gemv(input(w), input(x), input(bias), output(y), rows, cols);
    } else if (op == TOQR_Q4_GEMV) {
        toqr_rvv_q4k_gemv((const void *)(uintptr_t)w, input(x), output(y), rows, cols);
    } else {
        toqr_rvv_q6k_gemv((const void *)(uintptr_t)w, input(x), output(y), rows, cols);
    }
    return KUDA_SUCCESS;
}

static CUresult launch_row(CUcontext ctx, enum toqr_op op,
                           const uint8_t *args, uint64_t threads)
{
    CUdeviceptr w = read_ptr(args, 0), y = read_ptr(args, 8);
    int row = read_int(args, 16), cols = read_int(args, 20);
    if (row < 0 || cols <= 0 || cols % TOQR_K_BLOCK)
        return KUDA_ERROR_INVALID_VALUE;
    size_t row_bytes = quant_row_bytes(op, cols);
    size_t end = ((size_t)row + 1) * row_bytes;
    if (!contains(ctx, w, end, 1) || !float_span(ctx, y, cols) ||
        overlaps(y, (size_t)cols * sizeof(float), w + end - row_bytes, row_bytes))
        return KUDA_ERROR_INVALID_VALUE;
    const uint8_t *packed = (const uint8_t *)(uintptr_t)(w + end - row_bytes);
    size_t blocks = (size_t)cols / TOQR_K_BLOCK;
    int active_cols = threads < blocks ? (int)threads * TOQR_K_BLOCK : cols;
    if (op == TOQR_Q4_ROW)
        toqr_rvv_q4k_row(packed, output(y), active_cols);
    else
        toqr_rvv_q6k_row(packed, output(y), active_cols);
    return KUDA_SUCCESS;
}

static CUresult launch_rope(CUcontext ctx, enum toqr_op op,
                            const uint8_t *args, uint64_t threads)
{
    CUdeviceptr x = read_ptr(args, 0);
    CUdeviceptr freq = op == TOQR_NEOX ? 0 : read_ptr(args, 32);
    int rows = read_int(args, 8), cols = read_int(args, 12);
    int heads = read_int(args, 16), pos0 = read_int(args, 20);
    float base = read_float(args, 24);
    if (rows <= 0 || cols <= 0 || cols % 2 || heads <= 0 || pos0 < 0 ||
        (int64_t)pos0 + (rows - 1) / heads > INT32_MAX || !(base > 0.0f) ||
        (op != TOQR_NEOX && !freq))
        return KUDA_ERROR_INVALID_VALUE;
    size_t count = (size_t)rows * cols;
    if (!float_span(ctx, x, count) ||
        (freq && (!float_span(ctx, freq, cols / 2) ||
                  overlaps(x, count * sizeof(float), freq, (size_t)cols / 2 * sizeof(float)))))
        return KUDA_ERROR_INVALID_VALUE;

    size_t pairs = threads < count / 2 ? threads : count / 2;
    return toqr_tile_rope(output(x), rows, cols, heads, pos0, base, input(freq),
                         pairs, op != TOQR_ROPE) ? KUDA_SUCCESS : KUDA_ERROR_OUT_OF_MEMORY;
}

static CUresult launch_gqa(CUcontext ctx, const uint8_t *args, uint64_t threads)
{
    CUdeviceptr q = read_ptr(args, 0), k = read_ptr(args, 8);
    CUdeviceptr v = read_ptr(args, 16), out = read_ptr(args, 24);
    int heads = read_int(args, 32), kv_heads = read_int(args, 36);
    int hd = read_int(args, 40), plen = read_int(args, 44), maxpos = read_int(args, 48);
    if (heads <= 0 || kv_heads <= 0 || heads % kv_heads || hd <= 0 ||
        plen <= 0 || plen > maxpos)
        return KUDA_ERROR_INVALID_VALUE;
    size_t per_token = (size_t)kv_heads * hd;
    if ((size_t)plen > SIZE_MAX / per_token)
        return KUDA_ERROR_INVALID_VALUE;
    size_t kv = (size_t)plen * per_token, query = (size_t)heads * hd;
    if (!float_span(ctx, q, query) || !float_span(ctx, out, query) ||
        !float_span(ctx, k, kv) || !float_span(ctx, v, kv))
        return KUDA_ERROR_INVALID_VALUE;
    size_t bytes = query * sizeof(float), kv_bytes = kv * sizeof(float);
    if (overlaps(out, bytes, q, bytes) || overlaps(out, bytes, k, kv_bytes) ||
        overlaps(out, bytes, v, kv_bytes))
        return KUDA_ERROR_INVALID_VALUE;

    int active = threads < (uint64_t)heads ? (int)threads : heads;
    return toqr_tile_attention_gqa(input(q), input(k), input(v), output(out),
                                   heads, active, kv_heads, hd, plen, read_float(args, 52))
        ? KUDA_SUCCESS : KUDA_ERROR_OUT_OF_MEMORY;
}

static CUresult launch(CUcontext ctx, CUfunction f, const struct kuda_launch_cfg *cfg)
{
    if (cfg->smem || cfg->block[1] != 1 || cfg->block[2] != 1 ||
        cfg->grid[1] != 1 || cfg->grid[2] != 1 || cfg->params_size != f->kernel->param_total)
        return KUDA_ERROR_NOT_SUPPORTED;

    enum toqr_op op = f->kernel - f->mod->kernels;
    uint64_t threads = (uint64_t)cfg->grid[0] * cfg->block[0];
    CUresult result;
    switch (op) {
    case TOQR_ADD:
    case TOQR_MUL:
    case TOQR_SILU:
        result = launch_elementwise(ctx, op, cfg->params, threads);
        break;
    case TOQR_RMS:
        result = launch_rms(ctx, cfg->params, threads);
        break;
    case TOQR_FP32_GEMV:
    case TOQR_Q4_GEMV:
    case TOQR_Q6_GEMV:
        if (cfg->block[0] % 32)
            return KUDA_ERROR_NOT_SUPPORTED;
        result = launch_gemv(ctx, op, cfg->params);
        break;
    case TOQR_Q4_ROW:
    case TOQR_Q6_ROW:
        result = launch_row(ctx, op, cfg->params, threads);
        break;
    case TOQR_ROPE:
    case TOQR_NEOX:
    case TOQR_NEOX_SCALE:
        result = launch_rope(ctx, op, cfg->params, threads);
        break;
    case TOQR_GQA:
        result = launch_gqa(ctx, cfg->params, threads);
        break;
    default:
        return KUDA_ERROR_NOT_SUPPORTED;
    }
    if (result == KUDA_SUCCESS)
        ++launches[op];
    return result;
}

unsigned long toqr_launches(enum toqr_op op)
{
    return launches[op];
}

static int no_device(void)
{
    return 0;
}

/* Graph replay must go through the TORQ launch override above, not the sim
 * launch the inherited host-services graph_exec would call.  Instantiate and
 * exec destroy stay the host-services no-ops: nothing to pre-build here. */
static CUresult graph_exec(CUcontext ctx, struct CUgraphExec_st *exec,
                           const struct kuda_launch_cfg *launches, size_t n)
{
    (void)exec;
    for (size_t i = 0; i < n; i++) {
        if (!launches[i].func)
            continue; /* empty join node */
        CUresult r = launch(ctx, launches[i].func, &launches[i]);
        if (r)
            return r;
    }
    return KUDA_SUCCESS;
}

const struct kuda_backend *kuda_backend_sim(void)
{
    /* KUDA's automatic fallback reports no device on this board. */
    static const struct kuda_backend unavailable = {.probe = no_device};
    return &unavailable;
}

const struct kuda_backend *kuda_backend_bsp(void)
{
    static struct kuda_backend ops;
    ops = *toqr_host_services();
    ops.name = "TORQ";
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
    ops.graph_exec = graph_exec;
    return &ops;
}
