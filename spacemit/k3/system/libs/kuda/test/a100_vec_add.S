/*
 * a100_vec_add.S - 上传到 A100 执行的 RVV 1.0 kernel:
 *   uint64_t vec_add_u32(uint32_t *a, uint32_t *b, uint32_t *c, uint32_t n)
 * 位置无关(无 gp/绝对寻址)。输入输出缓冲由用户态以 nocache(DMA)提供,
 * 向量 load/store 经 L2/DRAM 直达,无需核内缓存维护。
 */
.section .text
.global vec_add_u32
vec_add_u32:
1:
    vsetvli t2, a3, e32, m1, ta, ma
    vle32.v v0, (a0)
    vle32.v v1, (a1)
    vadd.vv v2, v0, v1
    vse32.v v2, (a2)
    slli    t3, t2, 2
    add     a0, a0, t3
    add     a1, a1, t3
    add     a2, a2, t3
    sub     a3, a3, t2
    bnez    a3, 1b
    fence   w, w
    li      a0, 0
    ret