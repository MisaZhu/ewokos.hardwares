/*
 * a100.c - SpacemiT K3 A100 AI domain (hart 8-15) 最小内核侧分发器。
 *
 * 架构约定:内核/驱动/应用全部跑在 X100;A100 是纯 AI 协处理器,通过
 * kuda BSP(用户态)暴露给 llm。内核只做两件事:
 *   1. 启动 A100 hart,保持 S-mode 向量上下文使能;
 *   2. 轮询 DRAM mailbox,把用户态上传的 RVV kernel 入口+参数分发执行。
 * 算子代码不进内核:由用户态 kuda BSP 编译/上传(与 GPU 加载 cubin 同构)。
 *
 * A100 实测要点(2026-12-10 真机):
 *   1. 向量 load/store 走 L1 旁路(OpenSBI 置 VEC_L1BYPASS),数据经 L2;
 *      本核标量写要先 cbo.flush 才能被向量 load 看到;向量 store 后标量
 *      读要先 cbo.flush 掉 L1 旧副本。缓存维护用标准 Zicbom(A100 不支持
 *      XuanTie th.dcache.iall,实测非法指令)。
 *   2. mailbox 提交/完成分两条缓存行单向写(见 k3_a100.h):A100 对提交行
 *      只 inval 不写回,完成行写后 flush;用户态两侧 nocache 映射。
 *   3. 内联汇编 vsetvli 的 vl 输出必须 "=&r"(early-clobber),否则与输入
 *      寄存器重叠,load 会从被覆盖的地址读(曾误判为硬件 ALU→store 坑)。
 */
#include <csr.h>
#include <sbi.h>
#include <kstring.h>
#include <mm/mmu.h>
#include <mm/mmudef.h>
#include <kernel/boot.h>
#include <kernel/system.h>

#include "k3_hart.h"
#include <k3_a100.h>

#define CSR_VLENB 0xc22
#define SSTATUS_VS 0x600UL

static struct k3_a100_mailbox k3_a100_mbox[K3_A100_MAX_CORES]
        __attribute__((aligned(4096)));

/* 用户态上传的 RVV kernel 代码缓冲(128KB,含 blob 的 .bss 区);
   经 SYS_MEM_MAP_NOCACHE 写入,fn_pa 指向其中入口。数据缓冲由用户态
   自备(dma_alloc,同样 nocache)。 */
static uint8_t k3_a100_code[128 * 1024] __attribute__((aligned(4096)));

volatile uint32_t k3_a100_ready_flags[K3_HART_MAX];

/* 发布实际物理地址给用户态(BSS 符号地址随内核布局漂移,不可硬编码) */
uint64_t k3_a100_mbox_paddr(void) {
    return V2P((ewokos_addr_t)k3_a100_mbox);
}

uint64_t k3_a100_code_paddr(void) {
    return V2P((ewokos_addr_t)k3_a100_code);
}

extern void k3_early_puts(const char *s);
extern void k3_early_hex(uint64_t value);
extern void k3_a100_trap_vector(void);

static void a100_report(uint32_t hart, const char *tag, uint64_t v) {
    k3_early_puts("[K3] A100 hart");
    k3_early_hex(hart);
    k3_early_puts(" ");
    k3_early_puts(tag);
    k3_early_hex(v);
    k3_early_puts("\n");
}

void k3_a100_trap(uint64_t cause, uint64_t epc, uint64_t tval, uint64_t hart) {
    uint32_t slot = hart >= K3_X100_CORES ? hart - K3_X100_CORES : 0;
    if(slot >= K3_A100_MAX_CORES)
        slot = 0;
    volatile struct k3_a100_mailbox *m = &k3_a100_mbox[slot];
    m->dbg_cause = cause;
    m->dbg_epc = epc;
    m->dbg_tval = tval;
    m->status = K3_A100_STATUS_ERROR;
    a100_report(hart, "TRAP cause=", cause);
    a100_report(hart, "TRAP epc=", epc);
    a100_report(hart, "TRAP tval=", tval);
    __asm__ volatile("cbo.flush (%0)" :: "r"(&m->status) : "memory");
    while(1)
        __asm__ volatile("wfi");
}

/* RVV 1.0 自检:验证向量上下文与 ALU→store 中转约束,结果进 mailbox。
   缓冲在栈上:8 个 hart 并发自检,共享静态缓冲会互踩。 */
static int a100_rvv_selftest(void) {
    uint32_t st_a[8] __attribute__((aligned(64)));
    uint32_t st_b[8] __attribute__((aligned(64)));
    uint32_t st_c[8] __attribute__((aligned(64)));
    unsigned long vl = 0;
    for(int i = 0; i < 8; i++) {
        st_a[i] = (uint32_t)(i + 1);
        st_b[i] = (uint32_t)(10 * (i + 1));
        st_c[i] = 0xdeadbeef;
    }
    __asm__ volatile("cbo.flush (%0)" :: "r"(st_a) : "memory");
    __asm__ volatile("cbo.flush (%0)" :: "r"(st_b) : "memory");
    /* st_c 的标量写在 L1;向量 store 旁路 L1 落 L2,先 flush 掉 L1 副本,
       读回才能 miss 到 L2 拿向量结果。 */
    __asm__ volatile("cbo.flush (%0)" :: "r"(st_c) : "memory");
    __asm__ volatile("fence rw, rw" ::: "memory");
    __asm__ volatile(
        "vsetvli %0, %4, e32, m1, ta, ma\n"
        "vle32.v v0, (%1)\n"
        "vle32.v v1, (%2)\n"
        "vadd.vv v2, v0, v1\n"
        "vse32.v v2, (%3)\n"
        : "=&r"(vl)
        : "r"(st_a), "r"(st_b), "r"(st_c), "r"(8UL)
        : "memory");
    if(vl != 8)
        return -1;
    /* 向量 store 落 L2(旁路 L1);上面已 flush st_c,标量读回 miss 到 L2。 */
    for(int i = 0; i < 8; i++) {
        if(st_c[i] != st_a[i] + st_b[i])
            return -2;
    }
    return 0;
}

typedef uint64_t (*a100_fn_t)(uint64_t, uint64_t, uint64_t,
                              uint64_t, uint64_t, uint64_t);

/* mailbox 页在内核页表里也改 nocache(A100 现在用内核页表):两侧都
   直达 DRAM,不依赖 cbo.inval 的失效行为。须在启动 A100 前调用。 */
void k3_a100_mbox_nocache(void) {
    page_dir_entry_t* vm = (page_dir_entry_t*)KERNEL_PAGE_DIR_BASE;
    ewokos_addr_t va = (ewokos_addr_t)k3_a100_mbox;
    map_pages(vm, va, V2P(va), V2P(va) + PAGE_SIZE, AP_RW_D, PTE_ATTR_NOCACHE);
    flush_tlb_addr(va);
}

static void a100_run_job(uint32_t slot) {
    volatile struct k3_a100_mailbox *m = &k3_a100_mbox[slot];
    a100_fn_t fn = (a100_fn_t)(uintptr_t)m->fn_pa;
    uint64_t a0 = m->arg[0];
    uint64_t a1 = m->arg[1];
    uint64_t a2 = m->arg[2];
    uint64_t a3 = m->arg[3];
    uint64_t a4 = m->arg[4];
    uint64_t a5 = m->arg[5];
    m->dbg_op = a0;
    m->dbg_state = 1;
    __asm__ volatile("cbo.flush (%0)" :: "r"(&m->status) : "memory");
    uint64_t ret = fn(a0, a1, a2, a3, a4, a5);
    m->ret = ret;
    m->dbg_state = 0;
    m->status = K3_A100_STATUS_DONE;
    /* line1 写回 DRAM,供 X100 nocache 读。 */
    __asm__ volatile("cbo.flush (%0)" :: "r"(&m->status) : "memory");
    __asm__ volatile("fence w, w" ::: "memory");
}

void k3_a100_entry(uint32_t hart) {
    uint32_t slot = hart - K3_X100_CORES;
    if(slot >= K3_A100_MAX_CORES)
        while(1)
            __asm__ volatile("wfi");
    volatile struct k3_a100_mailbox *m = &k3_a100_mbox[slot];

    /* A100 不接通用中断路径:专用 trap 报告并把 job 置错。
       sscratch 存 hartid,trap 入口据此定位本核 mailbox 槽。 */
    csr_write(CSR_STVEC, (ewokos_addr_t)&k3_a100_trap_vector);
    csr_write(CSR_SIE, 0);
    csr_write(CSR_SSCRATCH, hart);

    /* 切到内核页表:DMA 池页在内核直映射里已被 dma_pages_set_attr 翻成
       nocache,A100 的标量/向量访问直达 DRAM,不会命中本核 L1/L2 里
       上一任会话的残留行(boot 页表是 1GB WRBACK 大页,做不到这点)。 */
    {
        uint64_t satp = (V2P(KERNEL_PAGE_DIR_BASE) >> 12) |
                        (8ULL << 60) | (0xFFFFULL << 44);
        csr_write(CSR_SATP, satp);
        __asm__ volatile("sfence.vma" ::: "memory");
    }

    /* 使能 S-mode 向量与浮点上下文(依赖 OpenSBI 已开 mstatus.VS/FS)。
       整数向量不依赖 FS,浮点向量(vfmacc 等)必须 FS!=Off。 */
    csr_set(CSR_SSTATUS, SSTATUS_VS | 0x2000UL);
    uint64_t sstatus = csr_read(CSR_SSTATUS);
    uint64_t vlenb = 0;
    int test = -3;
    if((sstatus & SSTATUS_VS) != 0) {
        vlenb = csr_read(CSR_VLENB);
        test = a100_rvv_selftest();
    }

    /* 每 hart 初始化自己的槽:两条线都 flush——memset 使 line0 变脏,
       而 SpacemiT 的 cbo.inval 对脏行先写回,init 写回一次后 line0 恒
       clean。各槽互不重叠,并发初始化安全。 */
    memset((void *)m, 0, sizeof(*m));
    m->vlenb = (uint32_t)vlenb;
    m->selftest = (uint32_t)test;
    __asm__ volatile("cbo.flush (%0)" :: "r"(&m->magic) : "memory");
    __asm__ volatile("cbo.flush (%0)" :: "r"(&m->status) : "memory");
    if(hart == K3_X100_CORES) {
        a100_report(hart, "vlenb=", vlenb);
        a100_report(hart, "sstatus=", sstatus);
        a100_report(hart, "rvv-selftest=", (uint64_t)(int64_t)test);
        a100_report(hart, "mbox-pa=", V2P((ewokos_addr_t)k3_a100_mbox));
        a100_report(hart, "code-pa=", V2P((ewokos_addr_t)k3_a100_code));
    } else {
        a100_report(hart, "vlenb=", vlenb);
        a100_report(hart, "rvv-selftest=", (uint64_t)(int64_t)test);
    }
    k3_a100_ready_flags[hart] = 1;
    __asm__ volatile("fence w, w" ::: "memory");

    uint32_t last_seq = 0;
    while(1) {
        /* 每 hart 消费自己的 mailbox 槽,两侧均 nocache,经 DRAM 交换。
           用户态把可并行算子切块后同时提交多槽。 */
        uint32_t seq = m->magic;
        if(seq != 0 && seq != last_seq) {
            last_seq = seq;
            a100_run_job(slot);
        }
    }
}