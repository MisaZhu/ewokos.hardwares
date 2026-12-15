/*
 * backend_a100.c - K3 A100 AI 域 kuda 硬件后端。
 *
 * X100 用户态库:设备内存 = dma_alloc(nocache DRAM,A100 向量 load/store
 * 经 L1 旁路直达);kernel 代码 = ops.a100 镜像里的 RVV blob,上传到内核
 * 代码窗;launch = 打包参数 → mailbox 提交 → A100 hart8 执行 → 轮询完成。
 * 算子名/参数 ABI 与 a210 TOQR 一致(libllm 兼容)。
 */
#include "internal.h"
#include <k3_a100.h>
#include <k3_platform.h>
#include <ewoksys/syscall.h>
#include <ewoksys/dma.h>
#include <ewoksys/sys.h>
#include <ewoksys/klog.h>
#include <syscalls.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <stdio.h>

#define MBOX_VA 0x54010000ULL
#define CODE_VA 0x54011000ULL

/* 实际物理地址由内核经平台数据发布(BSS 符号会漂移);常量仅作旧内核回退 */
static uint64_t a100_mbox_pa = K3_A100_MBOX_PA_DEFAULT;
static uint64_t a100_code_pa = K3_A100_CODE_PA_DEFAULT;

static void a100_load_pa(void) {
    sys_info_t info;
    k3_platform_data_t plat;
    if (sys_get_sys_info(&info) != 0)
        return;
    memcpy(&plat, info.platform_data, sizeof(plat));
    if (plat.magic == K3_PLATFORM_DATA_MAGIC && plat.a100_mbox_paddr != 0) {
        a100_mbox_pa = plat.a100_mbox_paddr;
        a100_code_pa = plat.a100_code_paddr;
    }
}

static volatile struct k3_a100_mailbox *mbox;
static int code_mapped;
static int a100_cores = 1;      /* probe 时按就绪槽位数确定 */
static uint32_t job_seq[K3_A100_MAX_CORES];
/* 每槽独立参数缓冲(128B 间隔,不共缓存行),并发提交互不覆盖 */
static uint64_t *job_args[K3_A100_MAX_CORES];
static uint64_t job_args_pa[K3_A100_MAX_CORES];

static CUresult dispatch_slot(int slot, enum k3_a100_op op, const uint64_t *p);

/* ---- 设备内存跨度跟踪(launch 校验用,同 a210) ---- */
struct span {
    struct span *next;
    CUcontext owner;
    CUdeviceptr base;
    size_t bytes;
};
static struct span *spans;

static CUresult alloc_span(CUcontext ctx, CUdeviceptr *address, size_t bytes) {
    struct span *s = malloc(sizeof(*s));
    if (!s)
        return KUDA_ERROR_OUT_OF_MEMORY;
    /* A100 向量 load/store 旁路 L1 仅缓存于 L2,且 cbo.flush 的 PoC 是 L2
       而非 DRAM。X100 若用 NC 映射直读 DRAM 会绕过 L2 拿到旧值。故设备
       内存用 cacheable 映射,由本后端在 H2D 后 clean、D2H 前 inval,经
       共享 L2 与 A100 交换数据。 */
    ewokos_addr_t va = dma_alloc_cached((uint32_t)bytes);
    if (!va) {
        free(s);
        return KUDA_ERROR_OUT_OF_MEMORY;
    }
    *s = (struct span){spans, ctx, (CUdeviceptr)va, bytes};
    spans = s;
    *address = (CUdeviceptr)va;
    return KUDA_SUCCESS;
}

static CUresult free_span(CUcontext ctx, CUdeviceptr address) {
    for (struct span **p = &spans; *p; p = &(*p)->next) {
        struct span *s = *p;
        if (s->owner == ctx && s->base == address) {
            dma_free((ewokos_addr_t)address);
            *p = s->next;
            free(s);
            return KUDA_SUCCESS;
        }
    }
    return KUDA_ERROR_INVALID_VALUE;
}

static CUresult destroy_ctx(CUcontext ctx) {
    for (struct span **p = &spans; *p;) {
        struct span *s = *p;
        if (s->owner == ctx) {
            dma_free((ewokos_addr_t)s->base);
            *p = s->next;
            free(s);
        } else {
            p = &s->next;
        }
    }
    return kuda_backend_sim()->ctx_destroy(ctx);
}

static int contains(CUcontext ctx, CUdeviceptr address, size_t bytes,
                    size_t alignment) {
    if (address % alignment)
        return 0;
    for (const struct span *s = spans; s; s = s->next)
        if (s->owner == ctx && bytes <= s->bytes && address >= s->base &&
            address - s->base <= s->bytes - bytes)
            return 1;
    return 0;
}

static int float_span(CUcontext ctx, CUdeviceptr addr, size_t count) {
    return count <= SIZE_MAX / sizeof(float) &&
           contains(ctx, addr, count * sizeof(float), _Alignof(float));
}

static int overlaps(CUdeviceptr a, size_t a_bytes, CUdeviceptr b, size_t b_bytes) {
    return a <= b ? b - a < a_bytes : a - b < b_bytes;
}

/* ---- probe / 设备模型 ---- */
static int map_mbox(void) {
    if (mbox)
        return 1;
    a100_load_pa();
    if (syscall3(SYS_MEM_MAP_NOCACHE, MBOX_VA, a100_mbox_pa,
                 4096) != MBOX_VA)
        return 0;
    mbox = (volatile struct k3_a100_mailbox *)(uintptr_t)MBOX_VA;
    return 1;
}

static int probe(void) {
    const char *fs = getenv("A100_FORCE_SIM");
    if (fs && fs[0] && fs[0] != '0')
        return 0; /* 调试:强制回退 CPU sim(C 孪生),隔离 A100 算子正确性 */
    if (!map_mbox())
        return 0;
    if (mbox->vlenb == 0 || mbox->selftest != 0)
        return 0;
    a100_cores = 0;
    for (int i = 0; i < K3_A100_MAX_CORES; i++) {
        volatile struct k3_a100_mailbox *m = mbox + i;
        if (m->vlenb != 0 && m->selftest == 0)
            a100_cores++;
    }
    klog("a100: probe cores=%d mbox_pa=%llx code_pa=%llx\n",
         a100_cores, (unsigned long long)a100_mbox_pa,
         (unsigned long long)a100_code_pa);
    return 1;
}

static CUresult device_name(CUdevice dev, char *dest, int len) {
    (void)dev;
    strncpy(dest, "SpacemiT A100 RVV (K3 AI domain)", (size_t)len - 1);
    dest[len - 1] = 0;
    return KUDA_SUCCESS;
}

static CUresult device_attr(CUdevice dev, CUdevice_attribute attrib, int *pi) {
    (void)dev;
    switch (attrib) {
    case KU_DEVICE_ATTRIBUTE_MULTIPROCESSOR_COUNT: *pi = 8; break; /* 8 A100 */
    case KU_DEVICE_ATTRIBUTE_CLOCK_RATE:           *pi = 2100000; break; /* kHz */
    case KU_DEVICE_ATTRIBUTE_L2_CACHE_SIZE:        *pi = 2 * 1024 * 1024; break;
    case KU_DEVICE_ATTRIBUTE_WARP_SIZE:            *pi = 32; break;
    default:
        return kuda_sim_device_attr(attrib, pi);
    }
    return KUDA_SUCCESS;
}

static CUresult memory_info(CUcontext ctx, size_t *available, size_t *total) {
    (void)ctx;
    sys_state_t state = {0};
    if (syscall1(SYS_GET_SYS_STATE, (ewokos_addr_t)&state) < 0)
        return KUDA_ERROR_NOT_SUPPORTED;
    *total = state.allocable_ram;
    *available = state.mem.free;
    return KUDA_SUCCESS;
}

static CUresult total_memory(CUdevice dev, size_t *total) {
    (void)dev;
    size_t available;
    return memory_info(NULL, &available, total);
}

/* ---- 模块:K3A1 镜像(头 + RVV blob),算子 ABI 同 a210 TOQR ---- */
struct operator_abi {
    const char *name;
    unsigned nparams;
    unsigned short widths[10];
};

static const struct operator_abi operators[K3_OP_COUNT] = {
    [K3_OP_ADD]        = {"vec_add",              4, {8, 8, 8, 4}},
    [K3_OP_MUL]        = {"vec_mul",              4, {8, 8, 8, 4}},
    [K3_OP_SILU]       = {"silu",                 2, {8, 4}},
    [K3_OP_RMS]        = {"rmsnorm",              6, {8, 8, 8, 4, 4, 4}},
    [K3_OP_FP32_GEMV]  = {"gemv",                 6, {8, 8, 8, 8, 4, 4}},
    [K3_OP_Q4_GEMV]    = {"q4k_gemv",             5, {8, 8, 8, 4, 4}},
    [K3_OP_Q6_GEMV]    = {"q6k_gemv",             5, {8, 8, 8, 4, 4}},
    [K3_OP_Q4_ROW]     = {"q4k_row",              4, {8, 8, 4, 4}},
    [K3_OP_Q6_ROW]     = {"q6k_row",              4, {8, 8, 4, 4}},
    [K3_OP_ROPE]       = {"rope_scaled",          7, {8, 4, 4, 4, 4, 4, 8}},
    [K3_OP_NEOX]       = {"rope_neox",            6, {8, 4, 4, 4, 4, 4}},
    [K3_OP_NEOX_SCALE] = {"rope_neox_scaled",     7, {8, 4, 4, 4, 4, 4, 8}},
    [K3_OP_GQA]        = {"attention_decode_gqa", 10, {8, 8, 8, 8, 4, 4, 4, 4, 4, 4}},
};

static void describe(struct kuda_kernel_info *kernel,
                     const struct operator_abi *op) {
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

static CUresult load_image(CUmodule mod, const void *image, size_t size_hint) {
    (void)size_hint;
    const struct k3_a100_image_hdr *hdr = image;
    if (!hdr || hdr->magic != K3_A100_IMAGE_MAGIC ||
        hdr->nkernels != K3_OP_COUNT ||
        hdr->blob_size > K3_A100_CODE_SIZE - 0x10000)
        return KUDA_ERROR_INVALID_IMAGE;
    if (!map_mbox())
        return KUDA_ERROR_NO_DEVICE;
    if (!code_mapped) {
        if (syscall3(SYS_MEM_MAP_NOCACHE, CODE_VA, a100_code_pa,
                     K3_A100_CODE_SIZE) != CODE_VA)
            return KUDA_ERROR_UNKNOWN;
        code_mapped = 1;
    }
    /* 代码窗清零(blob 的 .bss 依赖),再写入 blob。 */
    memset((void *)(uintptr_t)CODE_VA, 0, K3_A100_CODE_SIZE);
    memcpy((void *)(uintptr_t)CODE_VA, (const uint8_t *)image + sizeof(*hdr),
           hdr->blob_size);
    __asm__ volatile("fence w, w" ::: "memory");

    /* warmup:让 hart8 先完成 blob .data.rel.ro 重定位(relro_done 置位),
       避免首个并行作业多 hart 并发重定位竞争。n=0 的 vec_add 不访存。 */
    {
        uint64_t noop[10] = {0};
        CUresult r = dispatch_slot(0, K3_OP_ADD, noop);
        if (r != KUDA_SUCCESS)
            return r;
    }

    for (unsigned i = 0; i < K3_OP_COUNT; ++i)
        describe(&mod->kernels[i], &operators[i]);
    mod->nkernels = K3_OP_COUNT;
    mod->arch = 100;
    return KUDA_SUCCESS;
}

static CUresult refuse_sim_module(CUmodule mod) {
    (void)mod;
    return KUDA_ERROR_NOT_SUPPORTED;
}

/* ---- launch:校验(同 a210)→ 打包 → mailbox 分发 ---- */
static int32_t read_int(const uint8_t *args, size_t offset) {
    int32_t v;
    memcpy(&v, args + offset, sizeof(v));
    return v;
}

static float read_float(const uint8_t *args, size_t offset) {
    float v;
    memcpy(&v, args + offset, sizeof(v));
    return v;
}

static CUdeviceptr read_ptr(const uint8_t *args, size_t offset) {
    CUdeviceptr v;
    memcpy(&v, args + offset, sizeof(v));
    return v;
}

static uint64_t pa(CUdeviceptr addr) {
    return addr ? dma_phy_addr((ewokos_addr_t)addr) : 0;
}

static uint64_t f32bits(float f) {
    uint32_t u;
    memcpy(&u, &f, 4);
    return u;
}

static size_t quant_row_bytes(enum k3_a100_op op, int cols) {
    const size_t bytes = op == K3_OP_Q4_GEMV || op == K3_OP_Q4_ROW ?
                         K3_Q4_K_BYTES : K3_Q6_K_BYTES;
    return (size_t)(cols / K3_K_BLOCK) * bytes;
}

/* 向槽 slot 打包 p[10] 并提交(不等待)。并行算子先提交全部槽再统一等。 */
static CUresult submit_slot(int slot, enum k3_a100_op op, const uint64_t *p) {
    if (!job_args[slot]) {
        job_args[slot] = (uint64_t *)(uintptr_t)dma_alloc_cached(128);
        if (!job_args[slot])
            return KUDA_ERROR_OUT_OF_MEMORY;
        job_args_pa[slot] = dma_phy_addr((ewokos_addr_t)job_args[slot]);
    }
    volatile struct k3_a100_mailbox *m = mbox + slot;
    memcpy(job_args[slot], p, 10 * sizeof(uint64_t));
    sys_cache_op(job_args[slot], 128, SYS_CACHE_OP_CLEAN);
    m->status = K3_A100_STATUS_IDLE;
    m->fn_pa = a100_code_pa; /* dispatch 入口在 blob 偏移 0 */
    m->arg[0] = op;
    m->arg[1] = job_args_pa[slot];
    /* blob 调试回写用本槽物理地址 */
    m->arg[2] = a100_mbox_pa +
                (uint64_t)slot * sizeof(struct k3_a100_mailbox);
    __asm__ volatile("fence w, w" ::: "memory");
    m->magic = ++job_seq[slot];
    __asm__ volatile("fence w, w" ::: "memory");
    if (getenv("A100_DBG"))
        printf("a100: submit slot=%d seq=%u op=%u args=%llx\n",
               slot, job_seq[slot], op,
               (unsigned long long)m->arg[1]);
    return KUDA_SUCCESS;
}

/* 忙等槽 slot 完成(nocache DMA 直读):usleep 粒度太粗,每 launch
   数十 ms 会把 decode 拖慢。A100 worker 也在忙轮询。 */
static CUresult wait_slot(int slot) {
    volatile struct k3_a100_mailbox *m = mbox + slot;
    unsigned long wait = 0;
    while (m->status != K3_A100_STATUS_DONE &&
           m->status != K3_A100_STATUS_ERROR && wait < 200000000UL) {
        __asm__ volatile(".long 0x0100000F" ::: "memory"); /* RISC-V pause */
        wait++;
    }
    if (m->status != K3_A100_STATUS_DONE) {
        printf("a100: job fail slot=%d status=%u state=%u op=%u cause=0x%llx epc=0x%llx tval=0x%llx\n",
               slot, m->status, m->dbg_state, m->dbg_op,
               (unsigned long long)m->dbg_cause,
               (unsigned long long)m->dbg_epc,
               (unsigned long long)m->dbg_tval);
        return KUDA_ERROR_UNKNOWN;
    }
    return m->ret == 0 ? KUDA_SUCCESS : KUDA_ERROR_UNKNOWN;
}

static CUresult dispatch_slot(int slot, enum k3_a100_op op, const uint64_t *p) {
    CUresult r = submit_slot(slot, op, p);
    return r != KUDA_SUCCESS ? r : wait_slot(slot);
}

static CUresult dispatch(enum k3_a100_op op, const uint64_t *p) {
    return dispatch_slot(0, op, p);
}

/* 把 total 切成至多 ncores 块,块边界按 align 对齐(避免跨核共缓存行),
   返回块数。块过大/总量过小时退化为更少的块。 */
static int chunk_plan(int total, int align, int *starts, int *counts) {
    int ncores = a100_cores;
    int chunk = (total / ncores + align - 1) / align * align;
    if (chunk < align)
        chunk = align;
    int n = 0;
    for (int off = 0; off < total && n < ncores;) {
        int cnt = total - off < chunk ? total - off : chunk;
        starts[n] = off;
        counts[n] = cnt;
        off += cnt;
        n++;
    }
    return n;
}

static CUresult launch_elementwise(CUcontext ctx, enum k3_a100_op op,
                                   const uint8_t *args, uint64_t threads) {
    CUdeviceptr a = read_ptr(args, 0);
    int n = read_int(args, op == K3_OP_SILU ? 8 : 24);
    if (n < 0)
        return KUDA_ERROR_INVALID_VALUE;
    if (!n)
        return KUDA_SUCCESS;
    if (!float_span(ctx, a, n))
        return KUDA_ERROR_INVALID_VALUE;
    size_t count = threads < (uint64_t)n ? threads : (uint64_t)n;
    uint64_t p[10] = {0};
    if (op == K3_OP_SILU) {
        p[0] = pa(a);
        p[1] = count;
    } else {
        CUdeviceptr b = read_ptr(args, 8), c = read_ptr(args, 16);
        size_t bytes = (size_t)n * sizeof(float);
        if (!float_span(ctx, b, n) || !float_span(ctx, c, n) ||
            (a != c && overlaps(a, bytes, c, bytes)) ||
            (b != c && overlaps(b, bytes, c, bytes)))
            return KUDA_ERROR_INVALID_VALUE;
        p[0] = pa(a);
        p[1] = pa(b);
        p[2] = pa(c);
        p[3] = count;
    }
    /* 元素切块多核并行(16 元素=64B 对齐,不相交段) */
    if (a100_cores > 1 && count >= 256) {
        int starts[K3_A100_MAX_CORES], counts[K3_A100_MAX_CORES];
        int nch = chunk_plan((int)count, 16, starts, counts);
        if (nch > 1) {
            for (int i = 0; i < nch; i++) {
                uint64_t q[10];
                memcpy(q, p, sizeof(q));
                uint64_t off = (uint64_t)starts[i] * sizeof(float);
                if (op == K3_OP_SILU) {
                    q[0] = p[0] + off;
                    q[1] = (uint64_t)counts[i];
                } else {
                    q[0] = p[0] + off;
                    q[1] = p[1] + off;
                    q[2] = p[2] + off;
                    q[3] = (uint64_t)counts[i];
                }
                CUresult r = submit_slot(i, op, q);
                if (r != KUDA_SUCCESS)
                    return r;
            }
            CUresult res = KUDA_SUCCESS;
            for (int i = 0; i < nch; i++) {
                CUresult r = wait_slot(i);
                if (r != KUDA_SUCCESS)
                    res = r;
            }
            return res;
        }
    }
    return dispatch(op, p);
}

static CUresult launch_rms(CUcontext ctx, const uint8_t *args, uint64_t threads) {
    CUdeviceptr x = read_ptr(args, 0), gamma = read_ptr(args, 8),
                y = read_ptr(args, 16);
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
    uint64_t p[10] = {pa(x), pa(gamma), pa(y), (uint64_t)active_rows,
                      (uint64_t)cols, f32bits(eps)};
    return dispatch(K3_OP_RMS, p);
}

static CUresult launch_gemv(CUcontext ctx, enum k3_a100_op op,
                            const uint8_t *args) {
    const int fp32 = op == K3_OP_FP32_GEMV;
    CUdeviceptr w = read_ptr(args, 0), x = read_ptr(args, 8);
    CUdeviceptr y = read_ptr(args, fp32 ? 24 : 16);
    int rows = read_int(args, fp32 ? 32 : 24),
        cols = read_int(args, fp32 ? 36 : 28);
    if (rows < 0 || cols <= 0 || (!fp32 && cols % K3_K_BLOCK))
        return KUDA_ERROR_INVALID_VALUE;
    if (!rows)
        return KUDA_SUCCESS;
    size_t row_bytes = fp32 ? (size_t)cols * sizeof(float) :
                       quant_row_bytes(op, cols);
    size_t w_bytes = (size_t)rows * row_bytes;
    if (!contains(ctx, w, w_bytes, fp32 ? _Alignof(float) : 1) ||
        !float_span(ctx, x, cols) || !float_span(ctx, y, rows) ||
        overlaps(y, (size_t)rows * sizeof(float), w, w_bytes) ||
        overlaps(y, (size_t)rows * sizeof(float), x, (size_t)cols * sizeof(float)))
        return KUDA_ERROR_INVALID_VALUE;
    uint64_t p[10] = {0};
    if (fp32) {
        CUdeviceptr bias = read_ptr(args, 16);
        if (bias && (!float_span(ctx, bias, rows) ||
            (bias != y && overlaps(y, (size_t)rows * sizeof(float), bias,
                                   (size_t)rows * sizeof(float)))))
            return KUDA_ERROR_INVALID_VALUE;
        p[0] = pa(w); p[1] = pa(x); p[2] = pa(bias); p[3] = pa(y);
        p[4] = (uint64_t)rows; p[5] = (uint64_t)cols;
    } else {
        p[0] = pa(w); p[1] = pa(x); p[2] = pa(y);
        p[3] = (uint64_t)rows; p[4] = (uint64_t)cols;
    }
    /* 行切块多核并行:各 hart 写不相交的 y 行段(16 行=64B 对齐,
       不共缓存行),quant 激励量化各核独立重算(INT8 精确,结果一致)。 */
    if (a100_cores > 1 && rows >= 128) {
        int starts[K3_A100_MAX_CORES], counts[K3_A100_MAX_CORES];
        int n = chunk_plan(rows, 16, starts, counts);
        if (n > 1) {
            for (int i = 0; i < n; i++) {
                uint64_t q[10];
                memcpy(q, p, sizeof(q));
                uint64_t off = (uint64_t)starts[i];
                if (fp32) {
                    q[0] = p[0] + off * row_bytes;
                    if (p[2])
                        q[2] = p[2] + off * sizeof(float);
                    q[3] = p[3] + off * sizeof(float);
                    q[4] = (uint64_t)counts[i];
                } else {
                    q[0] = p[0] + off * row_bytes;
                    q[2] = p[2] + off * sizeof(float);
                    q[3] = (uint64_t)counts[i];
                }
                CUresult r = submit_slot(i, op, q);
                if (r != KUDA_SUCCESS)
                    return r;
            }
            CUresult res = KUDA_SUCCESS;
            for (int i = 0; i < n; i++) {
                CUresult r = wait_slot(i);
                if (r != KUDA_SUCCESS)
                    res = r;
            }
            return res;
        }
    }
    return dispatch(op, p);
}

static CUresult launch_row(CUcontext ctx, enum k3_a100_op op,
                           const uint8_t *args, uint64_t threads) {
    CUdeviceptr w = read_ptr(args, 0), y = read_ptr(args, 8);
    int row = read_int(args, 16), cols = read_int(args, 20);
    if (row < 0 || cols <= 0 || cols % K3_K_BLOCK)
        return KUDA_ERROR_INVALID_VALUE;
    size_t row_bytes = quant_row_bytes(op, cols);
    size_t end = ((size_t)row + 1) * row_bytes;
    if (!contains(ctx, w, end, 1) || !float_span(ctx, y, cols) ||
        overlaps(y, (size_t)cols * sizeof(float), w + end - row_bytes, row_bytes))
        return KUDA_ERROR_INVALID_VALUE;
    CUdeviceptr packed = w + end - row_bytes;
    size_t blocks = (size_t)cols / K3_K_BLOCK;
    int active_cols = threads < blocks ? (int)threads * K3_K_BLOCK : cols;
    uint64_t p[10] = {pa(packed), pa(y), (uint64_t)active_cols};
    return dispatch(op, p);
}

static CUresult launch_rope(CUcontext ctx, enum k3_a100_op op,
                            const uint8_t *args, uint64_t threads) {
    CUdeviceptr x = read_ptr(args, 0);
    CUdeviceptr freq = op == K3_OP_NEOX ? 0 : read_ptr(args, 32);
    int rows = read_int(args, 8), cols = read_int(args, 12);
    int heads = read_int(args, 16), pos0 = read_int(args, 20);
    float base = read_float(args, 24);
    if (rows <= 0 || cols <= 0 || cols % 2 || heads <= 0 || pos0 < 0 ||
        !(base > 0.0f) || (op != K3_OP_NEOX && !freq))
        return KUDA_ERROR_INVALID_VALUE;
    size_t count = (size_t)rows * cols;
    if (!float_span(ctx, x, count) ||
        (freq && (!float_span(ctx, freq, cols / 2) ||
                  overlaps(x, count * sizeof(float), freq,
                           (size_t)cols / 2 * sizeof(float)))))
        return KUDA_ERROR_INVALID_VALUE;
    size_t pairs = threads < count / 2 ? threads : count / 2;
    uint64_t p[10] = {pa(x), (uint64_t)rows, (uint64_t)cols, (uint64_t)heads,
                      (uint64_t)pos0, f32bits(base), pa(freq), pairs,
                      op != K3_OP_ROPE};
    return dispatch(op, p);
}

static CUresult launch_gqa(CUcontext ctx, const uint8_t *args, uint64_t threads) {
    CUdeviceptr q = read_ptr(args, 0), k = read_ptr(args, 8);
    CUdeviceptr v = read_ptr(args, 16), out = read_ptr(args, 24);
    int heads = read_int(args, 32), kv_heads = read_int(args, 36);
    int hd = read_int(args, 40), plen = read_int(args, 44),
        maxpos = read_int(args, 48);
    if (heads <= 0 || kv_heads <= 0 || heads % kv_heads || hd <= 0 ||
        plen <= 0 || plen > maxpos)
        return KUDA_ERROR_INVALID_VALUE;
    size_t per_token = (size_t)kv_heads * hd;
    size_t kv = (size_t)plen * per_token, query = (size_t)heads * hd;
    if (!float_span(ctx, q, query) || !float_span(ctx, out, query) ||
        !float_span(ctx, k, kv) || !float_span(ctx, v, kv))
        return KUDA_ERROR_INVALID_VALUE;
    size_t bytes = query * sizeof(float), kv_bytes = kv * sizeof(float);
    if (overlaps(out, bytes, q, bytes) || overlaps(out, bytes, k, kv_bytes) ||
        overlaps(out, bytes, v, kv_bytes))
        return KUDA_ERROR_INVALID_VALUE;
    int active = threads < (uint64_t)heads ? (int)threads : heads;
    uint64_t p[10] = {pa(q), pa(k), pa(v), pa(out), (uint64_t)heads,
                      (uint64_t)active, (uint64_t)kv_heads, (uint64_t)hd,
                      (uint64_t)plen, f32bits(read_float(args, 52))};
    return dispatch(K3_OP_GQA, p);
}

static CUresult launch(CUcontext ctx, CUfunction f,
                       const struct kuda_launch_cfg *cfg) {
    if (cfg->smem || cfg->block[1] != 1 || cfg->block[2] != 1 ||
        cfg->grid[1] != 1 || cfg->grid[2] != 1 ||
        cfg->params_size != f->kernel->param_total)
        return KUDA_ERROR_NOT_SUPPORTED;
    enum k3_a100_op op = (enum k3_a100_op)(f->kernel - f->mod->kernels);
    uint64_t threads = (uint64_t)cfg->grid[0] * cfg->block[0];
    switch (op) {
    case K3_OP_ADD:
    case K3_OP_MUL:
    case K3_OP_SILU:
        return launch_elementwise(ctx, op, cfg->params, threads);
    case K3_OP_RMS:
        return launch_rms(ctx, cfg->params, threads);
    case K3_OP_FP32_GEMV:
    case K3_OP_Q4_GEMV:
    case K3_OP_Q6_GEMV:
        if (cfg->block[0] % 32)
            return KUDA_ERROR_NOT_SUPPORTED;
        return launch_gemv(ctx, op, cfg->params);
    case K3_OP_Q4_ROW:
    case K3_OP_Q6_ROW:
        return launch_row(ctx, op, cfg->params, threads);
    case K3_OP_ROPE:
    case K3_OP_NEOX:
    case K3_OP_NEOX_SCALE:
        return launch_rope(ctx, op, cfg->params, threads);
    case K3_OP_GQA:
        return launch_gqa(ctx, cfg->params, threads);
    default:
        return KUDA_ERROR_NOT_SUPPORTED;
    }
}

/* ---- 设备内存拷贝(DMA 缓冲 X100 侧可直接访问) ---- */
static CUresult memcpy_h2d(CUcontext ctx, CUdeviceptr dst, const void *src,
                           size_t n) {
    (void)ctx;
    memcpy((void *)(uintptr_t)dst, src, n);
    sys_cache_op((void *)(uintptr_t)dst, (unsigned)n, SYS_CACHE_OP_CLEAN);
    return KUDA_SUCCESS;
}

static CUresult memcpy_d2h(CUcontext ctx, void *dst, CUdeviceptr src, size_t n) {
    (void)ctx;
    sys_cache_op((void *)(uintptr_t)src, (unsigned)n, SYS_CACHE_OP_INVAL);
    memcpy(dst, (const void *)(uintptr_t)src, n);
    return KUDA_SUCCESS;
}

static CUresult memcpy_d2d(CUcontext ctx, CUdeviceptr dst, CUdeviceptr src,
                           size_t n) {
    (void)ctx;
    sys_cache_op((void *)(uintptr_t)src, (unsigned)n, SYS_CACHE_OP_INVAL);
    memcpy((void *)(uintptr_t)dst, (const void *)(uintptr_t)src, n);
    sys_cache_op((void *)(uintptr_t)dst, (unsigned)n, SYS_CACHE_OP_CLEAN);
    return KUDA_SUCCESS;
}

static CUresult memset_d8(CUcontext ctx, CUdeviceptr dst, unsigned char v,
                          size_t n) {
    (void)ctx;
    memset((void *)(uintptr_t)dst, v, n);
    sys_cache_op((void *)(uintptr_t)dst, (unsigned)n, SYS_CACHE_OP_CLEAN);
    return KUDA_SUCCESS;
}

static CUresult memset_d32(CUcontext ctx, CUdeviceptr dst, unsigned int v,
                           size_t n) {
    (void)ctx;
    uint32_t *p = (uint32_t *)(uintptr_t)dst;
    for (size_t i = 0; i < n / 4; i++)
        p[i] = v;
    sys_cache_op((void *)(uintptr_t)dst, (unsigned)n, SYS_CACHE_OP_CLEAN);
    return KUDA_SUCCESS;
}

/* Graph replay must go through the A100 launch override above, not the
 * sim launch the inherited sim graph_exec would call.  Instantiate and
 * exec destroy stay the sim no-ops: nothing to pre-build on this path. */
static CUresult graph_exec(CUcontext ctx, struct CUgraphExec_st *exec,
                           const struct kuda_launch_cfg *launches, size_t n) {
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

const struct kuda_backend *kuda_backend_bsp(void) {
    static struct kuda_backend ops;
    ops = *kuda_backend_sim();
    ops.name = "K3-A100";
    ops.probe = probe;
    ops.device_name = device_name;
    ops.device_attr = device_attr;
    ops.device_total_mem = total_memory;
    ops.mem_info = memory_info;
    ops.module_load_image = load_image;
    ops.module_load = refuse_sim_module;
    ops.mem_alloc = alloc_span;
    ops.mem_free = free_span;
    ops.ctx_destroy = destroy_ctx;
    ops.memcpy_h2d = memcpy_h2d;
    ops.memcpy_d2h = memcpy_d2h;
    ops.memcpy_d2d = memcpy_d2d;
    ops.memset_d8 = memset_d8;
    ops.memset_d32 = memset_d32;
    ops.launch = launch;
    ops.graph_exec = graph_exec;
    return &ops;
}