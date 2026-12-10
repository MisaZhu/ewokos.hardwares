/*
 * k3_a100.h - K3 A100 AI 域 mailbox 契约(内核 bsp/a100.c 与用户态共用)。
 *
 * 提交/完成分属两条缓存行,单向写:
 *   line0(magic/fn_pa/arg):只由 X100 用户态写(nocache 映射),A100 只读,
 *     每轮 poll 前 cbo.inval 丢弃本核副本——A100 从不写回,不会覆盖提交。
 *   line1(status/ret/vlenb/selftest):只由 A100 写,写后 cbo.flush 到 DRAM,
 *     X100 以 nocache 读。
 * magic 是递增序号(非 0),A100 记住已处理序号防重复执行;用户态收完
 * 结果把 magic 清 0。数据缓冲用 dma_alloc(nocache),两侧经 DRAM 交换
 * (A100 向量 load/store 走 L1 旁路)。
 */
#ifndef K3_A100_H
#define K3_A100_H

#include <stdint.h>

#define K3_A100_STATUS_IDLE 0U
#define K3_A100_STATUS_DONE 2U
#define K3_A100_STATUS_ERROR 3U

/* RVV 算子集(移植自 a210 TOQR,算子名/参数 ABI 与 libllm 一致) */
enum k3_a100_op {
    K3_OP_ADD, K3_OP_MUL, K3_OP_SILU, K3_OP_RMS, K3_OP_FP32_GEMV,
    K3_OP_Q4_GEMV, K3_OP_Q6_GEMV, K3_OP_Q4_ROW, K3_OP_Q6_ROW,
    K3_OP_ROPE, K3_OP_NEOX, K3_OP_NEOX_SCALE, K3_OP_GQA, K3_OP_COUNT
};

enum { K3_K_BLOCK = 256, K3_Q4_K_BYTES = 144, K3_Q6_K_BYTES = 210 };

struct k3_a100_mailbox {
    /* line0: 用户态写,A100 读 */
    volatile uint32_t magic;
    volatile uint32_t pad0;
    volatile uint64_t fn_pa;
    volatile uint64_t arg[6];
    /* line1: A100 写,用户态读 */
    volatile uint32_t status;
    volatile uint32_t pad1;
    volatile uint64_t ret;
    volatile uint32_t vlenb;
    volatile uint32_t selftest;
    volatile uint32_t dbg_state;   /* 0=polling 1=running */
    volatile uint32_t dbg_op;
    volatile uint64_t dbg_cause;
    volatile uint64_t dbg_epc;
    volatile uint64_t dbg_tval;
};

/* 内核 BSS 固定布局,启动日志打印 mbox-pa/code-pa 核对。
   mailbox 共 K3_A100_MAX_CORES 槽(每槽 128B),hart 8+i 消费槽 i,
   全部落在同一 nocache 页内;槽 0 地址即 MBOX_PA_DEFAULT。 */
#define K3_A100_MAX_CORES 8
#define K3_A100_MBOX_PA_DEFAULT 0x10410a000ULL
#define K3_A100_CODE_PA_DEFAULT 0x10410b000ULL
#define K3_A100_CODE_SIZE (128 * 1024)

/* ops.a100 模块镜像头(后接 RVV 代码 blob) */
#define K3_A100_IMAGE_MAGIC 0x3141334bU /* "K3A1" LE */
struct k3_a100_image_hdr {
    uint32_t magic;
    uint32_t nkernels;
    uint32_t blob_size;
    uint32_t dispatch_off;
};

#endif /* K3_A100_H */