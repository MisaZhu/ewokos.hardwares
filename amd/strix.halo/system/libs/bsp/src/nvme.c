/*
 * x86 用户态 NVMe HCD。
 *
 * PCI(class 0108) -> BAR0 经 SYS_MEM_MAP_NOCACHE 映射 -> admin/IO 队列对(dma 池)
 * -> 轮询完成队列。实现: 控制器使能、IDENTIFY(控制器/namespace)、
 * CREATE_IO_SQ/CQ、READ/WRITE(PRP 单页, 每命令最多 8 扇区)。
 */

#include <bsp/bsp_nvme.h>
#include <bsp/x86_pio.h>
#include <bsp/x86_pci_walk.h>
#include <sd/sd.h>
#include <unistd.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <sysinfo.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <ewoksys/dma.h>
#include <ewoksys/klog.h>
#include <ewoksys/proc.h>
#include <ewoksys/kernel_tic.h>
#include <pthread.h>

static int32_t bsp_nvme_controller_init(void);
static int nvme_rw_segments(const bsp_nvme_sg_t *segs, uint32_t nseg, bool write);

/* Queue/identify buffers live in uncached dma_alloc() memory; libc memset
   in the 4KB..1MiB band is byte-wise rep stosb (~7MB/s there), so use
   16-byte SSE stores for bulk fill. */
static void nvme_fill(uint8_t *dst, uint32_t bytes, uint8_t val) {
#if defined(__x86_64__)
    if (bytes >= 16) {
        uint64_t w = val;
        w |= w << 8;
        w |= w << 16;
        w |= w << 32;
        void *p = dst;
        uint64_t n = bytes >> 4;
        __asm__ __volatile__(
            "movq %0, %%xmm0\n\t"
            "punpcklqdq %%xmm0, %%xmm0\n\t"
            "1:\n\t"
            "movdqu %%xmm0, (%1)\n\t"
            "add $16, %1\n\t"
            "dec %2\n\t"
            "jnz 1b\n\t"
            : "+r"(w), "+r"(p), "+r"(n)
            :: "xmm0", "memory");
        uint32_t tail = bytes & 15u;
        if (tail)
            memset((uint8_t *)p, val, tail);
        return;
    }
#endif
    memset(dst, val, bytes);
}

static uint32_t pci_cfg_read32(uint8_t bus, uint8_t dev, uint8_t func, uint8_t offset) {
    return x86_pci_read32(bus, dev, func, offset);
}

static uint16_t pci_cfg_read16(uint8_t bus, uint8_t dev, uint8_t func, uint8_t offset) {
    uint32_t v = pci_cfg_read32(bus, dev, func, offset);
    return (uint16_t)((v >> ((offset & 0x2) * 8)) & 0xFFFF);
}

static uint32_t pci_cfg_read32_stable(uint8_t bus, uint8_t dev, uint8_t func,
        uint8_t offset) {
    return pci_cfg_read32(bus, dev, func, offset);
}

static void pci_cfg_write16(uint8_t bus, uint8_t dev, uint8_t func, uint8_t offset, uint16_t value) {
    x86_pci_write16(bus, dev, func, offset, value);
}

/* ---- NVMe 控制器寄存器 (stride = 1 << CAP.DSTRD) ---- */
#define NVME_CAP   0x00
#define NVME_VS    0x08
#define NVME_CC    0x14
#define NVME_CSTS  0x1C
#define NVME_AQA   0x24
#define NVME_ASQ   0x28
#define NVME_ACQ   0x30

#define CAP_MQES(x)   ((x) & 0xFFFF)
#define CAP_DSTRD(x)  (((x) >> 32) & 0xF)
#define CAP_MPSMIN(x) (((x) >> 48) & 0xF)
#define CC_EN     (1u << 0)
#define CC_IOSQES (6u << 16)   /* SQ entry 64B -> log2 = 6 */
#define CC_IOCQES (4u << 20)   /* CQ entry 16B -> log2 = 4 */
#define CC_MPS(x) ((uint32_t)(x) << 7)   /* NVME_CC_MPS_SHIFT, 2^(12+x) pages */
#define CC_SHN_MASK   (3u << 14)
#define CC_SHN_NORMAL (1u << 14)
#define CSTS_RDY  (1u << 0)
#define CSTS_SHST_MASK     (3u << 2)
#define CSTS_SHST_COMPLETE (2u << 2)

#define ASQ_SIZE  4    /* admin SQ: 4 entries (初始化流程不回绕) */
#define ACQ_SIZE  4    /* admin CQ: 4 entries */
#define IOQ_SIZE  64     /* IO SQ/CQ: 64 entries (one 4K SQ page) */
#define IO_BATCH_MAX 32  /* commands in flight per doorbell */
#define BOUNCE_PAGES 1024 /* bounce pages for virtual-buffer read/write */
#define PRP_PAGES_MAX 32 /* data pages per command when MDTS allows */
#define PRP_LIST_STRIDE 256 /* bytes reserved per command's PRP list */

/* admin 命令码 */
/* Per-command/CQE traces: bring-up aid, off for anything but a debugging
 * build. Every completion costs a slog(), which is a failed open("/dev/log")
 * when no logd runs and a write into logd's 64KB drop-oldest ring when one
 * does -- a handful of mount-time reads already filled the ring with CQE
 * lines and pushed the real diagnostics out. */
#define NVME_CQE_DEBUG 0

#define NVME_ADM_DEL_IO_SQ   0x00
#define NVME_ADM_CREATE_IO_SQ 0x01
#define NVME_ADM_CREATE_IO_CQ 0x05
#define NVME_ADM_IDENTIFY    0x06
#define NVME_ADM_GET_LOG_PAGE 0x02
#define NVME_LOG_SMART       0x02

/* IO 命令码 */
#define NVME_IO_FLUSH 0x00
#define NVME_IO_WRITE 0x01
#define NVME_IO_READ  0x02

typedef struct {
    uint8_t  opcode;
    uint8_t  flags;
    uint16_t cid;
    uint32_t nsid;
    uint32_t reserved0[2];
    uint64_t mptr;
    uint64_t prp1;
    uint64_t prp2;
    uint32_t cdw10;
    uint32_t cdw11;
    uint32_t cdw12;
    uint32_t cdw13;
    uint32_t cdw14;
    uint32_t cdw15;
} nvme_cmd_t;   /* 64B */

typedef struct {
    uint32_t dw0, dw1, dw2, dw3;
} nvme_cq_entry_t;  /* 16B, dw3: P(bit16) SF>>17 */

typedef struct {
    volatile uint8_t *regs;
    uint32_t stride;

    uint8_t *qmem;           /* 队列内存 (dma 池) */
    ewokos_addr_t qmem_phys;
    uint8_t *bounce;         /* page-aligned DMA bounce for virt-buffer IO */
    ewokos_addr_t bounce_phys;

    /* admin */
    nvme_cmd_t *asq;
    nvme_cq_entry_t *acq;
    uint32_t asq_tail, acq_head;
    uint16_t asq_phase, acq_phase;

    /* IO */
    nvme_cmd_t *iosq;
    nvme_cq_entry_t *iocq;
    uint32_t iosq_tail, iocq_head;
    uint16_t iosq_phase, iocq_phase;

    uint64_t nsze;           /* namespace 大小(块) */
    uint8_t  lba_shift;
    uint32_t xfer_pages;     /* PRP-list pages per IO command (MDTS-capped) */
    bool     ready;
} nvme_state_t;

static nvme_state_t _nv;
/* sdfsd serves the NVMe rootfs with concurrent reader threads; the shared
 * admin/IO queues and the global DMA bounce buffer are single-owner, so all
 * queue access (submit + completion poll) is serialised here. */
static pthread_mutex_t _nv_io_lock = PTHREAD_MUTEX_INITIALIZER;

/* Interrupt-free completion polling.  usleep(>200us) is tick-quantized in
 * EwokOS, so calling it after a token spin turns every 4K IO into a ~1ms
 * wait (measured ~26MB/s).  Busy-spin for a short window first so normal
 * completions finish without yielding; only stall into usleep for a slow
 * device or QEMU TCG (where completions need the vCPU to yield). */
#define NVME_POLL_TIMEOUT_NS 5000000000ULL
#define NVME_POLL_BUSY_NS    4000000ULL
#define NVME_POLL_SLEEP_US   500

static uint64_t nvme_now_ns(void) {
    uint64_t t = 0;
    if(kernel_tic_nsec(&t) != 0)
        return 0;
    return t;
}

typedef struct {
    uint64_t start;
    uint64_t next_sleep;
    uint64_t spins;
} nvme_poll_t;

static void nvme_poll_init(nvme_poll_t* p) {
    p->start = nvme_now_ns();
    p->next_sleep = p->start + NVME_POLL_BUSY_NS;
    p->spins = 0;
}

/* Returns 0 to keep polling, -1 on timeout. */
static int nvme_poll_yield(nvme_poll_t* p) {
    p->spins++;
    if((p->spins & 0x3F) != 0)
        return 0;
    if(p->start != 0) {
        uint64_t now = nvme_now_ns();
        if(now - p->start >= NVME_POLL_TIMEOUT_NS)
            return -1;
        if(now >= p->next_sleep) {
            usleep(NVME_POLL_SLEEP_US);
            now = nvme_now_ns();
            p->next_sleep = now + NVME_POLL_BUSY_NS;
        }
        return 0;
    }
    if((p->spins & 0x3FFF) == 0)
        usleep(NVME_POLL_SLEEP_US);
    return p->spins < 64000000ULL ? 0 : -1;
}

#define QMEM_SIZE (128 * 1024)
/* 布局(队列结构必须按 MPS 页对齐, 偏移由 mps_min 动态计算):
   ASQ | page | ACQ | page | IOSQ | page | IOCQ | page | IDBUF(4K) | DATA(4K) */
#define ASQ_OFF   0
#define ACQ_OFF   (qmem_page)
#define IOSQ_OFF  (qmem_page * 2)
#define IOCQ_OFF  (qmem_page * 3)
#define IDBUF_OFF (qmem_page * 4)
/* PRP1 must be aligned to the controller page (MPS), so the data buffer
 * starts on the next page rather than right behind the 4096-byte Identify
 * buffer: at MPS=4096 this is the same 5*page as before, at larger MPS the
 * old 4*page+4096 left it half a page in and the controller would reject or
 * misread every IO. */
#define DATA_OFF  (qmem_page * 5)
#define DATA_SIZE 4096
#define PRP_OFF   (qmem_page * 6)
#define PRP_AREA_SIZE (IO_BATCH_MAX * PRP_LIST_STRIDE)
static uint32_t qmem_page = 4096;

/* BAR0 映射 VA: 用户地址空间(< 0x80000000)内的空闲位置 */
#define NVME_BAR_VA   0x51000000

static inline uint32_t nvreg_read(uint32_t off) {
    return get32((ewokos_addr_t)(_nv.regs + off));
}
static inline void nvreg_write(uint32_t off, uint32_t val) {
    put32((ewokos_addr_t)(_nv.regs + off), val);
}
static inline uint64_t nvreg_read64(uint32_t off) {
    uint64_t lo = nvreg_read(off);
    uint64_t hi = nvreg_read(off + 4);
    return lo | (hi << 32);
}
static inline void nvreg_write64(uint32_t off, uint64_t v) {
    nvreg_write(off, (uint32_t)v);
    nvreg_write(off + 4, (uint32_t)(v >> 32));
}
/* doorbell: SQ0TDBL = 0x1000 + qid*2*stride; CQ0IHBL = 0x1000 + (qid*2+1)*stride */
static inline void sq_doorbell(uint32_t qid, uint32_t tail) {
    ewokos_addr_t dba = (ewokos_addr_t)(_nv.regs + 0x1000 + (qid * 2) * _nv.stride);
    put32(dba, tail);
}
static inline void cq_doorbell(uint32_t qid, uint32_t head) {
    nvreg_write(0x1000 + (qid * 2 + 1) * _nv.stride, head);
}

/* 提交一条 admin 命令并轮询完成; 返回 0 = 成功(status==0) */
static int admin_submit(nvme_cmd_t *cmd, uint16_t *status_out) {
    uint32_t my_tail = _nv.asq_tail;
    volatile nvme_cq_entry_t *cq = _nv.acq;

    _nv.asq[my_tail] = *cmd;
#if NVME_CQE_DEBUG
    {
        const uint32_t *w = (const uint32_t *)cmd;
        slog("nvme: submit cid=%u op=%x w10=%x w11=%x w12=%x w13=%x\n",
             cmd->cid, cmd->opcode, w[10], w[11], w[12], w[13]);
    }
#endif
    __asm__ volatile("mfence" ::: "memory");
    _nv.asq_tail = (my_tail + 1) % ASQ_SIZE;
    sq_doorbell(0, _nv.asq_tail);

    nvme_poll_t poll;
    nvme_poll_init(&poll);
    for (;;) {
        volatile nvme_cq_entry_t *e = &cq[_nv.acq_head];
        uint32_t dw3 = e->dw3;
        uint16_t p = (dw3 >> 16) & 1;
        if (p == _nv.acq_phase) {
            /* dw3: [15:0]=CID [16]=P(phase) [31:17]=SF(status) */
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            uint16_t st = (dw3 >> 17) & 0x7FFF;
            uint32_t cid = dw3 & 0xFFFF;
            if (cid != cmd->cid) {
                klog("nvme: admin completion cid=%u expected=%u\n", cid, cmd->cid);
                return -1;
            }
#if NVME_CQE_DEBUG
            slog("nvme: cqe dw2=%x dw3=%x st=%x cid=%u\n",
                 e->dw2, e->dw3, st, cid);
#endif
            _nv.acq_head = (_nv.acq_head + 1) % ACQ_SIZE;
            if (_nv.acq_head == 0) {
                _nv.acq_phase ^= 1;
            }
            cq_doorbell(0, _nv.acq_head);
            (void)cid;
            if (status_out) {
                *status_out = st;
            }
            return st ? -1 : 0;
        }
        if(nvme_poll_yield(&poll) != 0)
            break;
    }
    slog("nvme: admin cmd %x timeout csts=%x cc=%x cq_dw3=%x\n",
         cmd->opcode, nvreg_read(NVME_CSTS), nvreg_read(NVME_CC),
         cq[_nv.acq_head].dw3);
    return -1;
}

/* IO 命令: 提交后轮询 IO 完成队列 */
static int io_submit(nvme_cmd_t *cmd) {
    if (!_nv.ready)
        return -1;
    uint32_t my_tail = _nv.iosq_tail;
    volatile nvme_cq_entry_t *cq = _nv.iocq;

    _nv.iosq[my_tail] = *cmd;
    __asm__ volatile("mfence" ::: "memory");
    _nv.iosq_tail = (my_tail + 1) % IOQ_SIZE;
    sq_doorbell(1, _nv.iosq_tail);

    /* bounded ~5s: an NVMe IO completes in us; keep the CPU on the CQ for
       that window instead of paying a 1ms tick sleep per 4K command */
    nvme_poll_t poll;
    nvme_poll_init(&poll);
    for (;;) {
        volatile nvme_cq_entry_t *e = &cq[_nv.iocq_head];
        uint32_t dw3 = e->dw3;
        uint16_t p = (dw3 >> 16) & 1;
        if (p == _nv.iocq_phase) {
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            if ((dw3 & 0xFFFF) != cmd->cid) {
                klog("nvme: io completion cid=%u expected=%u\n", dw3 & 0xFFFF, cmd->cid);
                _nv.ready = false;
                return -1;
            }
            uint16_t st = (dw3 >> 17) & 0x7FFF;
            _nv.iocq_head = (_nv.iocq_head + 1) % IOQ_SIZE;
            if (_nv.iocq_head == 0) {
                _nv.iocq_phase ^= 1;
            }
            cq_doorbell(1, _nv.iocq_head);
#if NVME_CQE_DEBUG
            slog("nvme: io cqe dw2=%x dw3=%x st=%x\n", e->dw2, e->dw3, st);
#endif
            return st ? -1 : 0;
        }
        if(nvme_poll_yield(&poll) != 0)
            break;
    }
    slog("nvme: io cmd %x cid=%u timeout\n", cmd->opcode, cmd->cid);
    /* A late DMA completion must not alias a subsequent command or buffer. */
    _nv.ready = false;
    return -1;
}

static uint16_t next_cid = 1;
#if NVME_CQE_DEBUG
static uint32_t _diag_reads = 0;
#endif

/* ≤4KB 单页传输: 缓冲必须页对齐(dma 池保证) */
static int nvme_rw_blocks(uint64_t lba, uint32_t count, void *buf, bool write) {
    if (!_nv.ready || count == 0 || lba >= _nv.nsze ||
            count > _nv.nsze - lba ||
            count > ((uint32_t)DATA_SIZE >> _nv.lba_shift)) {
        return -1;
    }
    uint8_t *dma_data = _nv.qmem + DATA_OFF;
    ewokos_addr_t data_pa = _nv.qmem_phys + DATA_OFF;
    uint32_t bytes = count << _nv.lba_shift;

    if (write) {
        memcpy(dma_data, buf, bytes);
        __asm__ volatile("mfence" ::: "memory");
    }

    nvme_cmd_t c;
    memset(&c, 0, sizeof(c));
    c.opcode = write ? NVME_IO_WRITE : NVME_IO_READ;
    c.flags = 0;
    c.cid = next_cid++;
    c.nsid = 1;
    c.prp1 = data_pa;
    c.cdw10 = (uint32_t)lba;
    c.cdw11 = (uint32_t)(lba >> 32);
    c.cdw12 = count - 1;
    if (io_submit(&c) != 0) {
        return -1;
    }
    if (!write) {
        memcpy(buf, dma_data, bytes);
#if NVME_CQE_DEBUG
        if (_diag_reads < 3) {
            _diag_reads++;
            const uint32_t *w = (const uint32_t *)buf;
            slog("nvme: read lba=%llu n=%u d0..3=%x %x %x %x\n",
                 (unsigned long long)lba, count, w[0], w[1], w[2], w[3]);
        }
#endif
    }
    return 0;
}

static int32_t bsp_nvme_sd_read_sector(int32_t sector, void *buf) {
    if (sector < 0)
        return -1;
    return bsp_nvme_read((uint64_t)(uint32_t)sector, buf, 1) == 1 ? 0 : -1;
}

static int32_t bsp_nvme_sd_read_sectors(int32_t sector, void *buf,
                    uint32_t count) {
    if (sector < 0)
        return -1;
    return bsp_nvme_read((uint64_t)(uint32_t)sector, buf, count)
        == (int32_t)count ? 0 : -1;
}

static int32_t bsp_nvme_sd_write_sector(int32_t sector, const void *buf) {
    if (sector < 0)
        return -1;
    return bsp_nvme_write((uint64_t)(uint32_t)sector, buf, 1) == 1 ? 0 : -1;
}

int bsp_nvme_init(void) {
    return sd_init_ex(bsp_nvme_controller_init,
                 bsp_nvme_sd_read_sector,
                 bsp_nvme_sd_read_sectors,
                 bsp_nvme_sd_write_sector,
                 NULL, bsp_nvme_flush);
}

typedef struct { uint32_t *lo; uint32_t *hi; } nvme_pci_ctx_t;

static int nvme_pci_match(const x86_pci_dev_t* d, void* p) {
    if(d->vendor == 0xffffu)
        return 0;
    uint32_t cls = pci_cfg_read32_stable(d->bus, d->dev, d->fn, 8);
    if((cls >> 16) != 0x0108)
        return 0;
    uint32_t lo = pci_cfg_read32_stable(d->bus, d->dev, d->fn, 0x10);
    if(lo == 0xFFFFFFFFu || (lo & 0x1u) != 0)
        return 0;
    uint16_t cmd = pci_cfg_read16(d->bus, d->dev, d->fn, 0x04);
    pci_cfg_write16(d->bus, d->dev, d->fn, 0x04, (uint16_t)(cmd | 0x0006));
    nvme_pci_ctx_t* c = (nvme_pci_ctx_t*)p;
    *c->lo = lo;
    *c->hi = ((lo & 0x6) == 0x4) ?
            pci_cfg_read32_stable(d->bus, d->dev, d->fn, 0x14) : 0;
    return 1;
}

static int32_t bsp_nvme_controller_init(void) {
    uint64_t cap;
    uint16_t st;
    if (_nv.ready) {
        return 0;
    }
    memset(&_nv, 0, sizeof(_nv));


    uint32_t bar_lo = 0, bar_hi = 0;
    for (int pass = 0; pass < 4 && bar_lo == 0; pass++) {
        nvme_pci_ctx_t c = { &bar_lo, &bar_hi };
        x86_pci_walk(nvme_pci_match, &c);
    }
    if (bar_lo == 0) {
        klog("nvme: no NVMe controller found\n");
        return -1;
    }
    ewokos_addr_t bar = ((ewokos_addr_t)bar_hi << 32) | (bar_lo & ~0xFUL);
    if (bar == 0) {
        return -1;
    }
    _nv.regs = (volatile uint8_t *)NVME_BAR_VA;
    {
        ewokos_addr_t ret = syscall3(SYS_MEM_MAP_NOCACHE, NVME_BAR_VA, bar, 0x4000);
        klog("nvme: map bar0 phy=%llx va=%llx ret=%llx\n",
             (unsigned long long)bar, (unsigned long long)NVME_BAR_VA,
             (unsigned long long)ret);
        if (ret != (ewokos_addr_t)NVME_BAR_VA) {
            return -1;
        }
    }

    cap = nvreg_read64(NVME_CAP);
    _nv.stride = 4u << CAP_DSTRD(cap);   /* 门铃间距 = 1 << (2 + DSTRD) 字节 */
    qmem_page = 4096u << CAP_MPSMIN(cap);   /* MPS = 2^(12+mpsmin) */

    /* 队列内存 (dma 池, 按 MPS 页对齐; dma_alloc 返回页对齐 VA,
     * qmem_page 为 4K 的倍数, 偏移后仍保持对齐) */
    /* dma 池起始物理不保证页对齐(如 0x6c1640), 而 NVMe 要求队列按
     * MPS 页对齐 — 在分配内部向上对齐, VA/PHY 线性偏移保持一致 */
    /* Reserve a full MPS page for the physical-alignment bump. */
    uint32_t qmem_size = qmem_page * 6 + PRP_AREA_SIZE + qmem_page;
    uint8_t *raw = (uint8_t *)dma_alloc(qmem_size);
    if (raw == NULL) {
        klog("nvme: dma alloc failed\n");
        return -1;
    }
    ewokos_addr_t raw_phys = dma_phy_addr((ewokos_addr_t)raw);
    uint32_t bump = (uint32_t)((0 - (uint32_t)(raw_phys & (qmem_page - 1))) & (qmem_page - 1));
    _nv.qmem = raw + bump;
    _nv.qmem_phys = raw_phys + bump;
    nvme_fill((uint8_t *)_nv.qmem, qmem_size - bump, 0);
    klog("nvme: qmem va=%p phys=%llx page=%u\n", _nv.qmem,
         (unsigned long long)_nv.qmem_phys, qmem_page);
    _nv.asq = (nvme_cmd_t *)(_nv.qmem + ASQ_OFF);
    _nv.acq = (nvme_cq_entry_t *)(_nv.qmem + ACQ_OFF);
    _nv.iosq = (nvme_cmd_t *)(_nv.qmem + IOSQ_OFF);
    _nv.iocq = (nvme_cq_entry_t *)(_nv.qmem + IOCQ_OFF);
    _nv.asq_phase = _nv.acq_phase = 1;
    _nv.iosq_phase = _nv.iocq_phase = 1;
    {
        uint32_t bsize = qmem_page * (BOUNCE_PAGES + 1);
        /* cached bounce: CPU copies 128KB windows here per batch; the uncached
         * dma_alloc mapping turned those memcpys into the throughput limit. */
        uint8_t *braw = (uint8_t *)dma_alloc_cached(bsize);
        if(braw == NULL) {
            klog("nvme: bounce dma alloc failed\n");
            return -1;
        }
        ewokos_addr_t braw_phys = dma_phy_addr((ewokos_addr_t)braw);
        uint32_t bbump = (uint32_t)((0 - (uint32_t)(braw_phys & (qmem_page - 1))) &
                (qmem_page - 1));
        _nv.bounce = braw + bbump;
        _nv.bounce_phys = braw_phys + bbump;
        memset(_nv.bounce, 0, (size_t)qmem_page * BOUNCE_PAGES);
    }

    /* ---- 控制器使能序列 ---- */
    nvreg_write(NVME_CC, 0);   /* EN=0 */
    for (uint64_t s = 0; s < 1000000ull; s++) {
        if (!(nvreg_read(NVME_CSTS) & CSTS_RDY)) break;
    }
    nvreg_write(NVME_AQA, ((ASQ_SIZE - 1) & 0xFFF) | (((ACQ_SIZE - 1) & 0xFFF) << 16));
    nvreg_write64(NVME_ASQ, _nv.qmem_phys + ASQ_OFF);
    nvreg_write64(NVME_ACQ, _nv.qmem_phys + ACQ_OFF);
    nvreg_write(NVME_CC, CC_EN | CC_IOSQES | CC_IOCQES | CC_MPS(CAP_MPSMIN(cap)));
    klog("nvme: cc written, cc=%x aqa=%x asq=%llx acq=%llx cap=%llx\n",
         nvreg_read(NVME_CC), nvreg_read(NVME_AQA),
         (unsigned long long)nvreg_read64(NVME_ASQ),
         (unsigned long long)nvreg_read64(NVME_ACQ),
         (unsigned long long)cap);
    {
        /* QEMU 按 CAP.TO 用定时器延迟置 RDY(TO=15 -> ~8s)。MMIO 读在
         * TCG 下很贵(~15us/次), 改为本地自旋推进时间 + 低频读 CSTS */
        uint32_t csts = 0;
        for (uint32_t round = 0; round < 400; round++) {
            csts = nvreg_read(NVME_CSTS);
            if (csts & CSTS_RDY) break;
            for (volatile uint32_t d = 0; d < 2000000u; d++) {
                __asm__ volatile("pause");
            }
        }
        if (!(csts & CSTS_RDY)) {
            klog("nvme: controller enable timeout csts=%x cc=%x cap=%llx\n",
                 csts, nvreg_read(NVME_CC), (unsigned long long)cap);
            return -1;
        }
    }

    /* ---- IDENTIFY controller (CNS=1, 顺手校验通路) ---- */
    {
        nvme_cmd_t c;
        memset(&c, 0, sizeof(c));
        c.opcode = NVME_ADM_IDENTIFY;
        c.cid = next_cid++;
        c.prp1 = _nv.qmem_phys + IDBUF_OFF;
        c.cdw10 = 1;
        st = 0;
        if (admin_submit(&c, &st) != 0) {
            klog("nvme: identify ctrl failed st=%x\n", st);
            return -1;
        }
        {
            /* MDTS @byte 77: max transfer = 2^MDTS * page_size (0 = no limit). */
            uint8_t mdts = ((uint8_t *)(_nv.qmem + IDBUF_OFF))[77];
            uint32_t pages = PRP_PAGES_MAX;
            if(mdts != 0) {
                uint32_t lim = (mdts >= 31) ? PRP_PAGES_MAX : (1u << mdts);
                if(lim < pages)
                    pages = lim;
            }
            if(pages == 0)
                pages = 1;
            _nv.xfer_pages = pages;
            klog("nvme: identify ctrl ok mdts=%u xfer_pages=%u\n",
                 (unsigned)mdts, (unsigned)pages);
        }
    }

    /* ---- IDENTIFY namespace 1 (CNS=0): NSZE/LBAF ---- */
    {
        nvme_cmd_t c;
        uint32_t *id = (uint32_t *)(_nv.qmem + IDBUF_OFF);
        memset(&c, 0, sizeof(c));
        c.opcode = NVME_ADM_IDENTIFY;
        c.cid = next_cid++;
        c.nsid = 1;
        c.prp1 = _nv.qmem_phys + IDBUF_OFF;
        c.cdw10 = 0;
        nvme_fill((uint8_t *)id, 4096, 0xAA);
        __asm__ volatile("mfence" ::: "memory");
        st = 0;
        if (admin_submit(&c, &st) != 0) {
            klog("nvme: identify ns failed st=%x\n", st);
            return -1;
        }
        _nv.nsze = id[0] | ((uint64_t)id[1] << 32);   /* NSZE @bytes 0..7 */
        /* nvme_lbaf_index(): FLBAS bits[3:0] plus bits[6:5] shifted down one;
         * LBAF[] starts at byte 128 with one 4-byte entry per index, so the
         * dword index is 32 + idx (NOT 32 + idx/4). DS is log2 of the LBA
         * data size (9 = 512B, 12 = 4096B). */
        uint8_t flbas = ((uint8_t *)id)[26];
        uint8_t lbaf_idx = (uint8_t)((flbas & 0xF) | ((flbas & 0x60) >> 1));
        uint32_t lbaf = id[32 + lbaf_idx];           /* LBAF[] @bytes 128.. */
        /* LBAF 项: bytes 0-1 = MS, byte 2 = DS (data size, log2), byte 3 = RP */
        uint8_t ds = (lbaf >> 16) & 0xFF;
        if (_nv.nsze == 0) {
            klog("nvme: no namespace capacity, give up\n");
            return -1;
        }
        if (ds != 9) {
            /* the block layer above is 512B-sector indexed (bsp_nvme_sd_*),
             * so anything else would be read at the wrong offsets */
            klog("nvme: unsupported LBA size 2^%u (only 512B supported)\n", ds);
            return -1;
        }
        _nv.lba_shift = ds;
    }

    /* ---- 创建 IO CQ/SQ (qid=1) ---- */
    {
        nvme_cmd_t c;
        memset(&c, 0, sizeof(c));
        c.opcode = NVME_ADM_CREATE_IO_CQ;
        c.cid = next_cid++;
        c.prp1 = _nv.qmem_phys + IOCQ_OFF;
        /* 16 位字段两两打包: CDW10 = CQID | (QSIZE<<16), CDW11 = FLAGS | (VECTOR<<16) */
        c.cdw10 = 1u | ((uint32_t)(IOQ_SIZE - 1) << 16);   /* CQID=1, size-1 */
        c.cdw11 = 1u;                         /* flags: PC=1(bit0), IEN=0(bit1); vector=0 */
        st = 0;
        if (admin_submit(&c, &st) != 0) {
            klog("nvme: create io cq failed st=%x\n", st);
            return -1;
        }
        memset(&c, 0, sizeof(c));
        c.opcode = NVME_ADM_CREATE_IO_SQ;
        c.cid = next_cid++;
        c.prp1 = _nv.qmem_phys + IOSQ_OFF;
        c.cdw10 = 1u | ((uint32_t)(IOQ_SIZE - 1) << 16);   /* SQID=1, size-1 */
        c.cdw11 = 1u | (1u << 16);            /* flags: PC=1; 关联 CQID=1 */
        if (admin_submit(&c, &st) != 0) {
            klog("nvme: create io sq failed st=%x\n", st);
            return -1;
        }
    }

    _nv.ready = true;
    {
        uint32_t probe[128];
        if (nvme_rw_blocks(0, 1, probe, false) != 0) {
            _nv.ready = false;
            klog("nvme: initial IO failed\n");
            return -1;
        }
    }

    klog("nvme: nvme ready, nsze=%llu blocks (%llu MB), lba=%u\n",
         (unsigned long long)_nv.nsze,
         (unsigned long long)(_nv.nsze >> (20 - _nv.lba_shift)),
         1u << _nv.lba_shift);
    return 0;
}

/* Virtual-buffer IO: stitch caller data through a pool of page-aligned DMA
 * bounce pages and submit the whole window as one batched PRP pipeline.  The
 * old single-4K io_submit loop could not keep the device queue busy. */
static int32_t nvme_rw_virt(uint64_t start_lba, void *buf, uint32_t count,
        bool write) {
    pthread_mutex_lock(&_nv_io_lock);
    if (!_nv.ready || _nv.bounce == NULL || buf == NULL ||
            start_lba > _nv.nsze || count > _nv.nsze - start_lba) {
        pthread_mutex_unlock(&_nv_io_lock);
        return -1;
    }
    uint32_t max_chunk = qmem_page >> _nv.lba_shift;
    if (max_chunk == 0 || max_chunk > BOUNCE_PAGES) {
        pthread_mutex_unlock(&_nv_io_lock);
        return -1;
    }
    uint32_t max_sectors = max_chunk * BOUNCE_PAGES;
    uint8_t *p = (uint8_t *)buf;
    uint32_t total = count;
    int rc = 0;
    while (count != 0) {
        uint32_t secs = count > max_sectors ? max_sectors : count;
        uint32_t bytes = secs << _nv.lba_shift;
        if (write) {
            memcpy(_nv.bounce, p, (size_t)bytes);
            __asm__ volatile("mfence" ::: "memory");
        }
        bsp_nvme_sg_t seg = {
            .start_lba = start_lba,
            .buf_phys = _nv.bounce_phys,
            .bytes = (uint64_t)bytes,
        };
        if (nvme_rw_segments(&seg, 1, write) != (int32_t)bytes) {
            rc = -1;
            break;
        }
        if (!write) {
            __asm__ volatile("mfence" ::: "memory");
            memcpy(p, _nv.bounce, (size_t)bytes);
        }
        p += bytes;
        start_lba += secs;
        count -= secs;
    }
    pthread_mutex_unlock(&_nv_io_lock);
    return rc == 0 ? (int32_t)total : -1;
}

int32_t bsp_nvme_read(uint64_t start_lba, void *buf, uint32_t count) {
    return nvme_rw_virt(start_lba, buf, count, false);
}

int32_t bsp_nvme_write(uint64_t start_lba, const void *buf, uint32_t count) {
    return nvme_rw_virt(start_lba, (void *)buf, count, true);
}

uint64_t bsp_nvme_get_block_count(void) {
    return _nv.nsze;
}

uint32_t bsp_nvme_get_block_size(void) {
    return 1u << _nv.lba_shift;
}

int32_t bsp_nvme_flush(void) {
    pthread_mutex_lock(&_nv_io_lock);
    nvme_cmd_t c;
    memset(&c, 0, sizeof(c));
    c.opcode = NVME_IO_FLUSH;
    c.cid = next_cid++;
    c.nsid = 1;
    int rc = io_submit(&c);
    pthread_mutex_unlock(&_nv_io_lock);
    return rc;
}

int32_t bsp_nvme_shutdown(void) {
    if (!_nv.ready)
        return 0;

    /* Flush first, then request a normal shutdown and wait for the
     * controller to report shutdown complete so the drive does not count
     * this reset as an unsafe power loss. */
    (void)bsp_nvme_flush();
    pthread_mutex_lock(&_nv_io_lock);
    uint32_t cc = nvreg_read(NVME_CC);
    nvreg_write(NVME_CC, (cc & ~CC_SHN_MASK) | CC_SHN_NORMAL);

    int done = 0;
    for (int i = 0; i < 50; i++) {
        uint32_t csts = nvreg_read(NVME_CSTS);
        if ((csts & CSTS_SHST_MASK) == CSTS_SHST_COMPLETE) {
            done = 1;
            break;
        }
        usleep(100000);
    }
    if (!done) {
        klog("nvme: shutdown notification timeout csts=%x cc=%x\n",
             nvreg_read(NVME_CSTS), nvreg_read(NVME_CC));
    }

    /* Leave the controller disabled, matching a cold boot. A warm CPU-only
     * reset does not necessarily reset the PCIe endpoint; firmware cannot
     * boot from a controller left in the shutdown state. */
    uint32_t cc_off = nvreg_read(NVME_CC) & ~(CC_EN | CC_SHN_MASK);
    nvreg_write(NVME_CC, cc_off);
    for (int i = 0; i < 50; i++) {
        if ((nvreg_read(NVME_CSTS) & CSTS_RDY) == 0)
            break;
        usleep(20000);
    }
    _nv.ready = false;
    pthread_mutex_unlock(&_nv_io_lock);
    return done ? 0 : -1;
}

int32_t bsp_nvme_get_temp_mc(void) {
    pthread_mutex_lock(&_nv_io_lock);
    if (!_nv.ready) {
        pthread_mutex_unlock(&_nv_io_lock);
        return -1;
    }
    uint8_t *buf = _nv.qmem + IDBUF_OFF;
    nvme_fill(buf, 512, 0);
    nvme_cmd_t c;
    memset(&c, 0, sizeof(c));
    c.opcode = NVME_ADM_GET_LOG_PAGE;
    c.cid = next_cid++;
    c.nsid = 0xffffffffu;
    c.prp1 = _nv.qmem_phys + IDBUF_OFF;
    c.cdw10 = (127u << 16) | NVME_LOG_SMART; /* 512 bytes = 128 dwords - 1 */
    uint16_t st = 0;
    if (admin_submit(&c, &st) != 0) {
        pthread_mutex_unlock(&_nv_io_lock);
        return -1;
    }
    __asm__ volatile("mfence" ::: "memory");
    uint16_t kelvin = (uint16_t)((uint16_t)buf[1] | ((uint16_t)buf[2] << 8));
    pthread_mutex_unlock(&_nv_io_lock);
    if (kelvin == 0 || kelvin == 0xffffu)
        return -1;
    return (int32_t)kelvin * 1000 - 273150;
}

static uint16_t io_sq_enqueue(nvme_cmd_t *cmd) {
    uint32_t my_tail = _nv.iosq_tail;
    _nv.iosq[my_tail] = *cmd;
    _nv.iosq_tail = (my_tail + 1) % IOQ_SIZE;
    return cmd->cid;
}

static int io_wait_batch(const uint16_t *cids, uint32_t n) {
    volatile nvme_cq_entry_t *cq = _nv.iocq;
    uint8_t done[IO_BATCH_MAX];
    for (uint32_t i = 0; i < n; i++)
        done[i] = 0;
    uint32_t left = n;
    int error = 0;
    nvme_poll_t poll;
    nvme_poll_init(&poll);
    for (;;) {
        volatile nvme_cq_entry_t *e = &cq[_nv.iocq_head];
        uint32_t dw3 = e->dw3;
        uint16_t p = (dw3 >> 16) & 1;
        if (p == _nv.iocq_phase) {
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            uint32_t cid = dw3 & 0xFFFF;
            int found = -1;
            for (uint32_t i = 0; i < n; i++) {
                if (!done[i] && cids[i] == cid) {
                    found = (int)i;
                    break;
                }
            }
            if (found < 0) {
                klog("nvme: io batch unexpected cid=%u\n", cid);
                _nv.ready = false;
                return -1;
            }
            uint16_t st = (dw3 >> 17) & 0x7FFF;
            if (st != 0 && error == 0)
                error = -1;
            done[found] = 1;
            left--;
            _nv.iocq_head = (_nv.iocq_head + 1) % IOQ_SIZE;
            if (_nv.iocq_head == 0)
                _nv.iocq_phase ^= 1;
            cq_doorbell(1, _nv.iocq_head);
            if (left == 0)
                return error;
            continue;
        }
        if(nvme_poll_yield(&poll) != 0)
            break;
    }
    slog("nvme: io batch timeout pending=%u cq_dw3=%08x\n",
            (unsigned)left, (unsigned)cq[_nv.iocq_head].dw3);
    _nv.ready = false;
    return -1;
}

/* Queue up to IO_BATCH_MAX commands per doorbell, preserving the caller's
 * segment order while keeping the SQ/CQ pipeline non-empty.  Commands may
 * carry multiple pages via PRP1/PRP2/PRP-list up to MDTS, so a 4KiB-page
 * bounce window (or a caller zero-copy DMA range) turns into large transfers
 * instead of one 4KiB command per page. */
static int nvme_rw_segments(const bsp_nvme_sg_t *segs, uint32_t nseg, bool write) {
    if (!_nv.ready || segs == NULL || nseg == 0)
        return -1;
    uint64_t block = (uint64_t)1u << _nv.lba_shift;
    uint32_t max_chunk = qmem_page >> _nv.lba_shift;
    if (max_chunk == 0)
        return -1;
    uint32_t xfer_pages = _nv.xfer_pages;
    if(xfer_pages == 0 || xfer_pages > PRP_PAGES_MAX)
        xfer_pages = PRP_PAGES_MAX;
    uint32_t max_cmd_blocks = max_chunk * xfer_pages;
    uint64_t total = 0;
    for (uint32_t i = 0; i < nseg; i++) {
        if ((segs[i].bytes % block) != 0 || segs[i].bytes == 0 ||
                (segs[i].buf_phys & (qmem_page - 1u)) != 0)
            return -1;
        uint64_t blocks = segs[i].bytes / block;
        if (blocks > UINT32_MAX ||
                segs[i].start_lba > _nv.nsze ||
                blocks > _nv.nsze - segs[i].start_lba)
            return -1;
        if (total > UINT32_MAX - segs[i].bytes)
            return -1;
        total += segs[i].bytes;
    }
    uint32_t seg = 0;
    uint64_t lba = segs[0].start_lba;
    uint64_t phys = segs[0].buf_phys;
    uint64_t blocks_left = segs[0].bytes / block;
    while (seg < nseg) {
        uint16_t cids[IO_BATCH_MAX];
        uint32_t nbatch = 0;
        while (nbatch < IO_BATCH_MAX && seg < nseg) {
            uint32_t n = blocks_left > max_cmd_blocks ? max_cmd_blocks
                                                      : (uint32_t)blocks_left;
            uint32_t pages = (n + max_chunk - 1) / max_chunk;
            nvme_cmd_t c;
            memset(&c, 0, sizeof(c));
            c.opcode = write ? NVME_IO_WRITE : NVME_IO_READ;
            c.cid = next_cid++;
            c.nsid = 1;
            c.prp1 = phys;
            if(pages > 1) {
                if(pages == 2) {
                    c.prp2 = phys + qmem_page;
                } else {
                    uint64_t list_phys = _nv.qmem_phys + PRP_OFF +
                            (uint64_t)nbatch * PRP_LIST_STRIDE;
                    uint64_t *list = (uint64_t *)(_nv.qmem + PRP_OFF +
                            (size_t)nbatch * PRP_LIST_STRIDE);
                    for(uint32_t i = 0; i < pages - 1; i++)
                        list[i] = phys + (uint64_t)(i + 1) * qmem_page;
                    c.prp2 = list_phys;
                }
            }
            c.cdw10 = (uint32_t)lba;
            c.cdw11 = (uint32_t)(lba >> 32);
            c.cdw12 = n - 1;
            cids[nbatch++] = io_sq_enqueue(&c);
            uint64_t step = (uint64_t)n << _nv.lba_shift;
            lba += n;
            phys += step;
            blocks_left -= n;
            if (blocks_left == 0) {
                seg++;
                if (seg < nseg) {
                    lba = segs[seg].start_lba;
                    phys = segs[seg].buf_phys;
                    blocks_left = segs[seg].bytes / block;
                }
            }
        }
        __asm__ volatile("mfence" ::: "memory");
        sq_doorbell(1, _nv.iosq_tail);
        if (io_wait_batch(cids, nbatch) != 0)
            return -1;
    }
    return (int32_t)total;
}

static int nvme_rw_phys_blocks(uint64_t lba, uint32_t count,
        uint64_t buf_phys, bool write) {
    if (!_nv.ready || count == 0 || lba >= _nv.nsze ||
            count > _nv.nsze - lba)
        return -1;
    if ((buf_phys & (qmem_page - 1u)) != 0)
        return -1;
    bsp_nvme_sg_t seg = {
        .start_lba = lba,
        .buf_phys = buf_phys,
        .bytes = (uint64_t)count << _nv.lba_shift,
    };
    int32_t rc = nvme_rw_segments(&seg, 1, write);
    if (rc < 0)
        return -1;
    return (int32_t)count;
}

int32_t bsp_nvme_read_phys(uint64_t start_lba, void* buf, uint64_t buf_phys,
        uint32_t count) {
    (void)buf;
    pthread_mutex_lock(&_nv_io_lock);
    int32_t rc = nvme_rw_phys_blocks(start_lba, count, buf_phys, false);
    pthread_mutex_unlock(&_nv_io_lock);
    return rc;
}

int32_t bsp_nvme_read_sg(const bsp_nvme_sg_t* segs, uint32_t nseg) {
    pthread_mutex_lock(&_nv_io_lock);
    int32_t rc = nvme_rw_segments(segs, nseg, false);
    pthread_mutex_unlock(&_nv_io_lock);
    return rc;
}

int32_t bsp_nvme_write_phys(uint64_t start_lba, const void* buf,
        uint64_t buf_phys, uint32_t count) {
    (void)buf;
    pthread_mutex_lock(&_nv_io_lock);
    int32_t rc = nvme_rw_phys_blocks(start_lba, count, buf_phys, true);
    pthread_mutex_unlock(&_nv_io_lock);
    return rc;
}

uint32_t bsp_nvme_caps(void) {
    return _nv.ready ? (BSP_NVME_CAP_PHYS | BSP_NVME_CAP_SG) : 0;
}

/* sdfsd write chunk cap: 4MB lets one ext3_write call fill the NVMe write
 * pipeline (32 x 128KB commands) instead of the shared 32KB default, keeping
 * the filesystem lock fair while letting file writes approach the block rate. */
uint32_t bsp_sdfsd_write_chunk(void) {
    return 4u * 1024u * 1024u;
}
