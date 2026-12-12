/*
 * a100_dispatch.c - A100 代码 blob 的统一入口(链接在 blob 偏移 0)。
 * 内核分发器以 fn(a0=op, a1=args_pa) 调用;args 为 uint64_t[10],
 * 指针均为物理地址(A100 恒等映射),float 以 u32 位模式传递。
 */
#include <stdint.h>
#include <stddef.h>

#include "k3_a100_ops.h"
#include "llama_ops_rvv.h"
#include "tile_attention_rvv.h"

void toqr_rvv_q4k_gemv(const void *weights, const float *x, float *y,
                       int rows, int cols);
void toqr_rvv_q6k_gemv(const void *weights, const float *x, float *y,
                       int rows, int cols);

static float f32(uint64_t bits) {
    uint32_t u = (uint32_t)bits;
    float f;
    __builtin_memcpy(&f, &u, 4);
    return f;
}

/* A100 向量 load/store 旁路 L1 仅缓存于 L2,且对 Svpbmt NC 位不敏感:
   向量 store 落 L2 而非 DRAM。X100 以 NC 映射直读 DRAM,若不在算子结束后
   cbo.flush 输出区,L2 结果写不回 DRAM,X100 读到旧值(哨兵/垃圾)。
   每个算子返回前把输出缓存行 flush 到 DRAM。cbo.flush=0x0025200f(rs1=a0),
   块 64B(cbom-block-size)。 */
static void flush_range(const void *ptr, size_t bytes) {
    if (ptr == NULL || bytes == 0)
        return;
    uintptr_t a = (uintptr_t)ptr & ~(uintptr_t)63;
    uintptr_t end = (uintptr_t)ptr + bytes;
    for (; a < end; a += 64) {
        register uintptr_t a0 __asm__("a0") = a;
        __asm__ volatile(".long 0x0025200f" :: "r"(a0) : "memory");
    }
    __asm__ volatile("fence w, w" ::: "memory");
}

/* args 缓冲由 X100 cacheable 写入并 clean 到 L2;A100 标量读 args 走 L1,
   读前 inval 丢弃本核 L1 旧副本(上一作业残留),才能 miss 到 L2 拿新参数。 */
static void inval_range(const void *ptr, size_t bytes) {
    if (ptr == NULL || bytes == 0)
        return;
    uintptr_t a = (uintptr_t)ptr & ~(uintptr_t)63;
    uintptr_t end = (uintptr_t)ptr + bytes;
    for (; a < end; a += 64) {
        register uintptr_t a0 __asm__("a0") = a;
        __asm__ volatile(".long 0x0005200f" :: "r"(a0) : "memory");
    }
    __asm__ volatile("fence rw, rw" ::: "memory");
}

/* blob 链接基址 0,.data.rel.ro 里的函数指针表是绝对偏移;
   首次入口按实际加载基址重定位一次。 */
/* hidden:链接脚本绝对符号若走 GOT 会被 blob 的 /DISCARD/ .got* 丢掉,
   必须强制 PC 相对直取。 */
extern char __relro_start[] __attribute__((visibility("hidden")));
extern char __relro_end[] __attribute__((visibility("hidden")));
static int relro_done;

static void relocate(uint64_t base, uint64_t mbox_pa) {
    if (relro_done)
        return;
    /* volatile 强制标量循环:编译器向量化后 vle64/vse64 走 L1 旁路,
       与后续标量读表之间无序保证。 */
    volatile uint64_t *p = (volatile uint64_t *)(uintptr_t)__relro_start;
    volatile uint64_t *end = (volatile uint64_t *)(uintptr_t)__relro_end;
    for (; p < end; p++)
        *p += base;
    /* flush 重定位后的函数指针表到 DRAM:多核派发时其余 hart 标量读表
       须看到本 hart 写入的重定位值,而非各自 L1 残留。 */
    flush_range((void *)(uintptr_t)__relro_start,
                (size_t)((uintptr_t)__relro_end - (uintptr_t)__relro_start));
    __asm__ volatile("fence rw, rw" ::: "memory");
    relro_done = 1;
    if (mbox_pa) {
        volatile uint64_t *dbg = (volatile uint64_t *)(uintptr_t)(mbox_pa + 104);
        dbg[0] = base;                    /* dbg_epc */
        dbg[1] = (uint64_t)(end - p);     /* dbg_tval: 重定位条目数 */
    }
}

__attribute__((section(".text.dispatch"), used))
uint64_t a100_dispatch(uint64_t op, uint64_t args_pa, uint64_t mbox_pa) {
    relocate((uint64_t)(uintptr_t)&a100_dispatch, mbox_pa);
    inval_range((const void *)(uintptr_t)args_pa, 10 * sizeof(uint64_t));
    const uint64_t *p = (const uint64_t *)(uintptr_t)args_pa;
    switch(op) {
    case K3_OP_ADD:
        toqr_rvv_vec_add((const float *)(uintptr_t)p[0],
                         (const float *)(uintptr_t)p[1],
                         (float *)(uintptr_t)p[2], (int)p[3]);
        flush_range((void *)(uintptr_t)p[2], (size_t)p[3] * 4);
        return 0;
    case K3_OP_MUL:
        toqr_rvv_vec_mul((const float *)(uintptr_t)p[0],
                         (const float *)(uintptr_t)p[1],
                         (float *)(uintptr_t)p[2], (int)p[3]);
        flush_range((void *)(uintptr_t)p[2], (size_t)p[3] * 4);
        return 0;
    case K3_OP_SILU:
        toqr_rvv_silu((float *)(uintptr_t)p[0], (int)p[1]);
        flush_range((void *)(uintptr_t)p[0], (size_t)p[1] * 4);
        return 0;
    case K3_OP_RMS:
        toqr_rvv_rmsnorm((const float *)(uintptr_t)p[0],
                         (const float *)(uintptr_t)p[1],
                         (float *)(uintptr_t)p[2],
                         (int)p[3], (int)p[4], f32(p[5]));
        flush_range((void *)(uintptr_t)p[2], (size_t)p[3] * (size_t)p[4] * 4);
        return 0;
    case K3_OP_FP32_GEMV:
        toqr_rvv_gemv((const float *)(uintptr_t)p[0],
                      (const float *)(uintptr_t)p[1],
                      (const float *)(uintptr_t)p[2],
                      (float *)(uintptr_t)p[3], (int)p[4], (int)p[5]);
        flush_range((void *)(uintptr_t)p[3], (size_t)p[4] * 4);
        return 0;
    case K3_OP_Q4_GEMV:
        toqr_rvv_q4k_gemv((const void *)(uintptr_t)p[0],
                          (const float *)(uintptr_t)p[1],
                          (float *)(uintptr_t)p[2], (int)p[3], (int)p[4]);
        flush_range((void *)(uintptr_t)p[2], (size_t)p[3] * 4);
        return 0;
    case K3_OP_Q6_GEMV:
        toqr_rvv_q6k_gemv((const void *)(uintptr_t)p[0],
                          (const float *)(uintptr_t)p[1],
                          (float *)(uintptr_t)p[2], (int)p[3], (int)p[4]);
        flush_range((void *)(uintptr_t)p[2], (size_t)p[3] * 4);
        return 0;
    case K3_OP_Q4_ROW:
        toqr_rvv_q4k_row((const uint8_t *)(uintptr_t)p[0],
                         (float *)(uintptr_t)p[1], (int)p[2]);
        flush_range((void *)(uintptr_t)p[1], (size_t)p[2] * 4);
        return 0;
    case K3_OP_Q6_ROW:
        toqr_rvv_q6k_row((const uint8_t *)(uintptr_t)p[0],
                         (float *)(uintptr_t)p[1], (int)p[2]);
        flush_range((void *)(uintptr_t)p[1], (size_t)p[2] * 4);
        return 0;
    case K3_OP_ROPE:
    case K3_OP_NEOX:
    case K3_OP_NEOX_SCALE: {
        int r = toqr_tile_rope((float *)(uintptr_t)p[0],
                               (int)p[1], (int)p[2], (int)p[3], (int)p[4],
                               f32(p[5]), (const float *)(uintptr_t)p[6],
                               (size_t)p[7], op != K3_OP_ROPE);
        flush_range((void *)(uintptr_t)p[0], (size_t)p[1] * (size_t)p[2] * 4);
        return r ? 0 : 1;
    }
    case K3_OP_GQA: {
        int r = toqr_tile_attention_gqa((const float *)(uintptr_t)p[0],
                                        (const float *)(uintptr_t)p[1],
                                        (const float *)(uintptr_t)p[2],
                                        (float *)(uintptr_t)p[3],
                                        (int)p[4], (int)p[5], (int)p[6],
                                        (int)p[7], (int)p[8], f32(p[9]));
        flush_range((void *)(uintptr_t)p[3], (size_t)p[4] * (size_t)p[7] * 4);
        return r ? 0 : 1;
    }
    default:
        return 1;
    }
}