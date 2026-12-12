/*
 * a100_job.c - K3 A100 AI 域用户态冒烟测试(X100 上运行):
 * 上传 RVV vec_add kernel 到内核代码页,经 mailbox 提交 job 给 A100 hart8,
 * 校验结果。数据缓冲用 dma_alloc(nocache),两侧经 DRAM 交换。
 */
#include <ewoksys/syscall.h>
#include <ewoksys/dma.h>
#include <ewoksys/klog.h>
#include <syscalls.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

#include "k3_a100.h"
#include "a100_vec_add_blob.h"

#define MBOX_VA 0x54010000ULL
#define CODE_VA 0x54011000ULL
#define N 1027u

int main(void) {
    if(syscall3(SYS_MEM_MAP_NOCACHE, MBOX_VA, K3_A100_MBOX_PA_DEFAULT,
                4096) != MBOX_VA) {
        klog("a100: mbox map failed\n");
        return 1;
    }
    if(syscall3(SYS_MEM_MAP_NOCACHE, CODE_VA, K3_A100_CODE_PA_DEFAULT,
                4096) != CODE_VA) {
        klog("a100: code map failed\n");
        return 1;
    }
    volatile struct k3_a100_mailbox *mbox =
        (volatile struct k3_a100_mailbox *)(uintptr_t)MBOX_VA;
    klog("a100: vlenb=%u selftest=%d\n", mbox->vlenb, (int)mbox->selftest);
    if(mbox->selftest != 0) {
        klog("a100: kernel selftest failed\n");
        return 1;
    }

    memcpy((void *)(uintptr_t)CODE_VA, a100_vec_add_blob,
           a100_vec_add_blob_len);

    uint32_t *a = (uint32_t *)dma_alloc(N * sizeof(uint32_t));
    uint32_t *b = (uint32_t *)dma_alloc(N * sizeof(uint32_t));
    uint32_t *c = (uint32_t *)dma_alloc(N * sizeof(uint32_t));
    if(!a || !b || !c) {
        klog("a100: dma alloc failed\n");
        return 1;
    }
    for(unsigned i = 0; i < N; i++) {
        a[i] = i * 3 + 1;
        b[i] = i * 5 + 2;
        c[i] = 0xdeadbeef;
    }
    uint64_t a_pa = dma_phy_addr((ewokos_addr_t)a);
    uint64_t b_pa = dma_phy_addr((ewokos_addr_t)b);
    uint64_t c_pa = dma_phy_addr((ewokos_addr_t)c);

    mbox->fn_pa = K3_A100_CODE_PA_DEFAULT;
    mbox->arg[0] = a_pa;
    mbox->arg[1] = b_pa;
    mbox->arg[2] = c_pa;
    mbox->arg[3] = N;
    mbox->status = K3_A100_STATUS_IDLE;
    __asm__ volatile("fence w, w" ::: "memory");
    mbox->magic = 1; /* 递增序号,非 0 */

    unsigned wait = 0;
    while(mbox->status != K3_A100_STATUS_DONE &&
          mbox->status != K3_A100_STATUS_ERROR && wait < 2000) {
        usleep(1000);
        wait++;
    }
    if(mbox->status != K3_A100_STATUS_DONE) {
        klog("a100: job timeout/status=%u\n", mbox->status);
        return 1;
    }
    for(unsigned i = 0; i < N; i++) {
        if(c[i] != a[i] + b[i]) {
            klog("a100: mismatch[%u] got=%u want=%u\n",
                 i, c[i], a[i] + b[i]);
            return 1;
        }
    }
    klog("A100_JOB_OK n=%u ret=%llu\n", N,
         (unsigned long long)mbox->ret);
    mbox->magic = 0;
    return 0;
}