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
    const uint64_t *p = (const uint64_t *)(uintptr_t)args_pa;
    switch(op) {
    case K3_OP_ADD:
        toqr_rvv_vec_add((const float *)(uintptr_t)p[0],
                         (const float *)(uintptr_t)p[1],
                         (float *)(uintptr_t)p[2], (int)p[3]);
        return 0;
    case K3_OP_MUL:
        toqr_rvv_vec_mul((const float *)(uintptr_t)p[0],
                         (const float *)(uintptr_t)p[1],
                         (float *)(uintptr_t)p[2], (int)p[3]);
        return 0;
    case K3_OP_SILU:
        toqr_rvv_silu((float *)(uintptr_t)p[0], (int)p[1]);
        return 0;
    case K3_OP_RMS:
        toqr_rvv_rmsnorm((const float *)(uintptr_t)p[0],
                         (const float *)(uintptr_t)p[1],
                         (float *)(uintptr_t)p[2],
                         (int)p[3], (int)p[4], f32(p[5]));
        return 0;
    case K3_OP_FP32_GEMV:
        toqr_rvv_gemv((const float *)(uintptr_t)p[0],
                      (const float *)(uintptr_t)p[1],
                      (const float *)(uintptr_t)p[2],
                      (float *)(uintptr_t)p[3], (int)p[4], (int)p[5]);
        return 0;
    case K3_OP_Q4_GEMV:
        toqr_rvv_q4k_gemv((const void *)(uintptr_t)p[0],
                          (const float *)(uintptr_t)p[1],
                          (float *)(uintptr_t)p[2], (int)p[3], (int)p[4]);
        return 0;
    case K3_OP_Q6_GEMV:
        toqr_rvv_q6k_gemv((const void *)(uintptr_t)p[0],
                          (const float *)(uintptr_t)p[1],
                          (float *)(uintptr_t)p[2], (int)p[3], (int)p[4]);
        return 0;
    case K3_OP_Q4_ROW:
        toqr_rvv_q4k_row((const uint8_t *)(uintptr_t)p[0],
                         (float *)(uintptr_t)p[1], (int)p[2]);
        return 0;
    case K3_OP_Q6_ROW:
        toqr_rvv_q6k_row((const uint8_t *)(uintptr_t)p[0],
                         (float *)(uintptr_t)p[1], (int)p[2]);
        return 0;
    case K3_OP_ROPE:
    case K3_OP_NEOX:
    case K3_OP_NEOX_SCALE:
        return toqr_tile_rope((float *)(uintptr_t)p[0],
                              (int)p[1], (int)p[2], (int)p[3], (int)p[4],
                              f32(p[5]), (const float *)(uintptr_t)p[6],
                              (size_t)p[7], op != K3_OP_ROPE) ? 0 : 1;
    case K3_OP_GQA:
        return toqr_tile_attention_gqa((const float *)(uintptr_t)p[0],
                                       (const float *)(uintptr_t)p[1],
                                       (const float *)(uintptr_t)p[2],
                                       (float *)(uintptr_t)p[3],
                                       (int)p[4], (int)p[5], (int)p[6],
                                       (int)p[7], (int)p[8], f32(p[9])) ? 0 : 1;
    default:
        return 1;
    }
}