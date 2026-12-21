#include <bsp/bsp_nvme.h>
#include <ewoksys/dma.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/klog.h>
#include <ewoksys/sys.h>
#include <ewoksys/syscall.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

/*
 * MTT E300 NVMe backend (M.2 slot on PCIe1).
 *
 * U-Boot has already brought up the PCIe1 root complex/link and assigned
 * BAR0 (physical 0x50000000).  This driver only walks the ECAM window,
 * maps BAR0, and runs a polled admin + I/O queue pair.  Queue and bounce
 * memory come from the sys_dma pool (physically contiguous, uncached).
 */

#define NVME_ECAM_PHYS   0x34000000ULL
#define NVME_ECAM_VA     0x62000000ULL
#define NVME_ECAM_SIZE   0x00400000u
#define NVME_BAR_VA      0x68000000ULL
#define NVME_BAR_SIZE    0x00004000u

#define NVME_REG_CAP     0x0000
#define NVME_REG_VS      0x0008
#define NVME_REG_INTMS   0x000c
#define NVME_REG_INTMC   0x0010
#define NVME_REG_CC      0x0014
#define NVME_REG_CSTS    0x001c
#define NVME_REG_AQA     0x0024
#define NVME_REG_ASQ     0x0028
#define NVME_REG_ACQ     0x0030
#define NVME_REG_DBS     0x1000

#define NVME_CC_EN        (1u << 0)
#define NVME_CC_CSS_SHIFT 4
#define NVME_CC_MPS_SHIFT 7
#define NVME_CC_IOSQES_SHIFT 16
#define NVME_CC_IOCQES_SHIFT 20
#define NVME_CSTS_RDY     (1u << 0)
#define NVME_CSTS_CFS     (1u << 1)

#define NVME_ADMIN_QSIZE  16u
#define NVME_IO_QSIZE     32u
#define NVME_MAX_XFER     (512u * 1024u)

#define NVME_ADMIN_GET_LOG    0x02
#define NVME_ADMIN_CREATE_SQ  0x01
#define NVME_ADMIN_CREATE_CQ  0x05
#define NVME_ADMIN_IDENTIFY   0x06
#define NVME_ADMIN_SET_FEATURES 0x09

#define NVME_NVM_FLUSH  0x00
#define NVME_NVM_WRITE  0x01
#define NVME_NVM_READ   0x02

#define NVME_IDENTIFY_NS   0x00
#define NVME_IDENTIFY_CTRL 0x01
#define NVME_FEAT_NUM_QUEUES 0x07

#define NVME_ADMIN_SQID 0
#define NVME_ADMIN_CQID 0
#define NVME_IO_SQID    1
#define NVME_IO_CQID    1

typedef struct {
    uint8_t  opcode;
    uint8_t  flags;
    uint16_t cid;
    uint32_t nsid;
    uint64_t rsvd;
    uint64_t mptr;
    uint64_t prp1;
    uint64_t prp2;
    uint32_t cdw10, cdw11, cdw12, cdw13, cdw14, cdw15;
} __attribute__((packed)) nvme_sqe_t;

typedef struct {
    uint64_t result;
    uint16_t sq_head;
    uint16_t sq_id;
    uint16_t cid;
    uint16_t status;
} __attribute__((packed)) nvme_cqe_t;

#define NVME_CQE_PHASE 1u
#define NVME_CQE_STATUS_MASK 0xfffeu

static struct {
    bool opened;
    volatile uint8_t* bar;
    uint64_t bar_phys;
    uint32_t dstrd;
    uint32_t mqes;
    uint32_t block_size;
    uint64_t nsze;
    uint32_t max_xfer;
    uint8_t  mdts;
    uint16_t nn;

    uint8_t* ctrl;
    uint64_t ctrl_phys;
    uint8_t* prp;
    uint64_t prp_phys;
    uint8_t* data;
    uint64_t data_phys;
    bool data_cached;
    uint8_t* idbuf;
    uint64_t idbuf_phys;

    nvme_sqe_t* asq;
    nvme_cqe_t* acq;
    nvme_sqe_t* iosq;
    nvme_cqe_t* iocq;
    uint16_t asq_tail, acq_head;
    uint8_t  acq_phase;
    uint16_t iosq_tail, iocq_head;
    uint8_t  iocq_phase;
    uint16_t cid;
} _c;

static int _init_stage;
static uint32_t _last_cc;
static uint32_t _last_csts;
static char _model[41];

static inline uint32_t nvme_rd32(uint32_t off) {
    return *(volatile uint32_t*)(_c.bar + off);
}
static inline void nvme_wr32(uint32_t off, uint32_t v) {
    *(volatile uint32_t*)(_c.bar + off) = v;
}
static inline uint64_t nvme_rd64(uint32_t off) {
    uint64_t lo = nvme_rd32(off);
    uint64_t hi = nvme_rd32(off + 4);
    return lo | (hi << 32);
}
static inline void nvme_wr64(uint32_t off, uint64_t v) {
    nvme_wr32(off, (uint32_t)v);
    nvme_wr32(off + 4, (uint32_t)(v >> 32));
}
#define nvme_dmb() __asm__ volatile("dmb sy" ::: "memory")

static void nvme_db(uint32_t qid, bool cq, uint16_t val) {
    uint32_t stride = 4u << _c.dstrd;
    uint32_t off = NVME_REG_DBS + (qid * 2u + (cq ? 1u : 0u)) * stride;
    *(volatile uint32_t*)(_c.bar + off) = val;
    nvme_dmb();
}

static int nvme_wait_ready(bool ready, uint32_t timeout_ms) {
    uint32_t to = timeout_ms ? timeout_ms : 60000u;
    for (uint32_t ms = 0; ms < to; ms++) {
        uint32_t csts = nvme_rd32(NVME_REG_CSTS);
        if (!!(csts & NVME_CSTS_RDY) == ready)
            return 0;
        if (csts & NVME_CSTS_CFS)
            return -1;
        usleep(1000);
    }
    return -1;
}

static int nvme_submit(nvme_sqe_t* sq, uint16_t* tail, nvme_cqe_t* cq,
        uint16_t* head, uint8_t* phase, uint16_t qid, uint16_t qsize,
        uint32_t timeout_ms, uint32_t* result) {
    uint16_t t = *tail;
    uint8_t opcode = sq[t].opcode;
    uint16_t cid = sq[t].cid;
    uint64_t start = kernel_tic_ms(0);

    t++;
    if (t >= qsize)
        t = 0;
    nvme_dmb();
    nvme_db(qid, false, t);
    *tail = t;

    for (uint32_t spins = 0; ; spins++) {
        nvme_cqe_t* rsp = &cq[*head];
        if ((rsp->status & NVME_CQE_PHASE) == *phase) {
            uint16_t status = (rsp->status & NVME_CQE_STATUS_MASK) >> 1;
            uint64_t res = rsp->result;
            uint16_t h = (uint16_t)(*head + 1);
            if (h >= qsize) {
                h = 0;
                *phase ^= 1;
            }
            *head = h;
            nvme_dmb();
            nvme_db(qid, true, h);
            if (result != NULL)
                *result = (uint32_t)res;
            if (status != 0) {
                klog("nvme: cmd 0x%02x cid=%u status=0x%04x\n",
                        opcode, cid, status);
                return -1;
            }
            return 0;
        }
        if ((spins & 0xfffffu) == 0 &&
                kernel_tic_ms(0) - start > timeout_ms) {
            klog("nvme: cmd 0x%02x timeout CSTS=0x%08x\n",
                    opcode, nvme_rd32(NVME_REG_CSTS));
            return -1;
        }
    }
}

static int nvme_admin(nvme_sqe_t* sqe) {
    memcpy(&_c.asq[_c.asq_tail], sqe, sizeof(*sqe));
    return nvme_submit(_c.asq, &_c.asq_tail, _c.acq, &_c.acq_head,
            &_c.acq_phase, NVME_ADMIN_SQID, NVME_ADMIN_QSIZE, 5000, NULL);
}

static int nvme_identify(uint32_t nsid, uint32_t cns, void* out, uint32_t len) {
    uint8_t* buf = _c.idbuf;
    memset(buf, 0, 4096);
    nvme_sqe_t sqe;
    memset(&sqe, 0, sizeof(sqe));
    sqe.opcode = NVME_ADMIN_IDENTIFY;
    sqe.cid = _c.cid++;
    sqe.nsid = nsid;
    sqe.prp1 = _c.idbuf_phys;
    sqe.cdw10 = cns;
    if (nvme_admin(&sqe) != 0)
        return -1;
    if (out != NULL && len != 0)
        memcpy(out, buf, len);
    return 0;
}

static void nvme_prp(nvme_sqe_t* sqe, uint64_t phys, uint32_t bytes) {
    uint32_t pages = (bytes + 4095u) / 4096u;
    sqe->prp1 = phys;
    sqe->prp2 = 0;
    if (pages <= 1)
        return;
    if (pages == 2) {
        sqe->prp2 = phys + 4096u;
        return;
    }
    sqe->prp2 = _c.prp_phys;
    uint64_t* list = (uint64_t*)(uintptr_t)_c.prp;
    for (uint32_t i = 0; i < pages - 1; i++)
        list[i] = phys + (uint64_t)(i + 1) * 4096u;
    nvme_dmb();
}

static int nvme_io_single(uint8_t opcode, uint64_t lba, uint32_t bytes,
        uint64_t phys) {
    nvme_sqe_t* sqe = &_c.iosq[_c.iosq_tail];
    memset(sqe, 0, sizeof(*sqe));
    sqe->opcode = opcode;
    sqe->cid = _c.cid++;
    sqe->nsid = 1;
    nvme_prp(sqe, phys, bytes);
    uint32_t blocks = bytes / _c.block_size;
    if (blocks == 0)
        blocks = 1;
    sqe->cdw10 = (uint32_t)lba;
    sqe->cdw11 = (uint32_t)(lba >> 32);
    sqe->cdw12 = blocks - 1u;
    return nvme_submit(_c.iosq, &_c.iosq_tail, _c.iocq, &_c.iocq_head,
            &_c.iocq_phase, NVME_IO_SQID, NVME_IO_QSIZE, 5000, NULL);
}

static void nvme_unmap_window(ewokos_addr_t va, uint32_t size) {
    (void)syscall3(SYS_MEM_UNMAP, va, (ewokos_addr_t)size, 0);
}

static int nvme_pci_scan(uint64_t* bar_phys, uint16_t* vid, uint16_t* did) {
    ewokos_addr_t r = syscall3(SYS_MEM_MAP, (ewokos_addr_t)NVME_ECAM_VA,
            (ewokos_addr_t)NVME_ECAM_PHYS, (ewokos_addr_t)NVME_ECAM_SIZE);
    if (r != (ewokos_addr_t)NVME_ECAM_VA)
        return -1;
    volatile uint8_t* ecam = (volatile uint8_t*)(uintptr_t)NVME_ECAM_VA;
    int found = 0;
    for (uint32_t bus = 0; bus < 4 && !found; bus++) {
        for (uint32_t dev = 0; dev < 32 && !found; dev++) {
            volatile uint8_t* base = ecam + (bus << 20) + (dev << 15);
            uint32_t id = *(volatile uint32_t*)base;
            if (id == 0xffffffffu || id == 0)
                continue;
            uint32_t cls = *(volatile uint32_t*)(base + 8);
            if (((cls >> 24) & 0xff) != 0x01 || ((cls >> 16) & 0xff) != 0x08)
                continue;
            uint16_t cmd = *(volatile uint16_t*)(base + 4);
            if ((cmd & 0x6u) != 0x6u)
                *(volatile uint16_t*)(base + 4) = cmd | 0x6u;
            uint32_t bar0 = *(volatile uint32_t*)(base + 0x10);
            uint32_t bar1 = *(volatile uint32_t*)(base + 0x14);
            if (bar0 & 1u || (bar0 & 0x6u) != 0x4u)
                continue;
            *bar_phys = ((uint64_t)(bar0 & ~0xfu)) | ((uint64_t)bar1 << 32);
            *vid = (uint16_t)id;
            *did = (uint16_t)(id >> 16);
            found = 1;
        }
    }
    nvme_unmap_window((ewokos_addr_t)NVME_ECAM_VA, NVME_ECAM_SIZE);
    return found ? 0 : -1;
}

static int nvme_controller_init(void) {
    uint64_t cap = nvme_rd64(NVME_REG_CAP);
    _c.dstrd = (uint32_t)((cap >> 32) & 0xfu);
    _c.mqes = (uint32_t)(cap & 0xffffu);
    uint32_t mpsmin = (uint32_t)((cap >> 48) & 0xfu);
    uint32_t mpsmax = (uint32_t)((cap >> 52) & 0xfu);
    if (cap == 0 || cap == ~0ULL || _c.dstrd > 7 ||
            _c.mqes + 1u < NVME_IO_QSIZE || mpsmin > mpsmax || mpsmin != 0)
        return -1;
    if (nvme_rd32(NVME_REG_CSTS) & NVME_CSTS_CFS)
        return -1;
    nvme_wr32(NVME_REG_CC, nvme_rd32(NVME_REG_CC) & ~NVME_CC_EN);
    nvme_dmb();
    if (nvme_wait_ready(false, 10000) != 0)
        return -1;
    nvme_wr32(NVME_REG_INTMS, 0xffffffffu);
    nvme_dmb();
    uint32_t aqa = ((NVME_ADMIN_QSIZE - 1u) << 16) | (NVME_ADMIN_QSIZE - 1u);
    nvme_wr32(NVME_REG_AQA, aqa);
    nvme_wr64(NVME_REG_ASQ, _c.ctrl_phys);
    nvme_wr64(NVME_REG_ACQ, _c.ctrl_phys + 0x1000u);
    nvme_dmb();
    uint32_t cc = NVME_CC_EN | (6u << NVME_CC_IOSQES_SHIFT) |
            (4u << NVME_CC_IOCQES_SHIFT);
    nvme_wr32(NVME_REG_CC, cc);
    nvme_dmb();
    if (nvme_wait_ready(true, 30000) != 0)
        return -1;
    return 0;
}

static int nvme_create_io_queues(void) {
    nvme_sqe_t sqe;
    memset(&sqe, 0, sizeof(sqe));
    sqe.opcode = NVME_ADMIN_SET_FEATURES;
    sqe.cid = _c.cid++;
    sqe.cdw10 = NVME_FEAT_NUM_QUEUES;
    sqe.cdw11 = 0;
    if (nvme_admin(&sqe) != 0)
        return -1;

    memset(&sqe, 0, sizeof(sqe));
    sqe.opcode = NVME_ADMIN_CREATE_CQ;
    sqe.cid = _c.cid++;
    sqe.prp1 = _c.ctrl_phys + 0x2000u;
    sqe.cdw10 = ((NVME_IO_QSIZE - 1u) << 16) | NVME_IO_CQID;
    sqe.cdw11 = 1u;
    if (nvme_admin(&sqe) != 0)
        return -1;

    memset(&sqe, 0, sizeof(sqe));
    sqe.opcode = NVME_ADMIN_CREATE_SQ;
    sqe.cid = _c.cid++;
    sqe.prp1 = _c.ctrl_phys + 0x3000u;
    sqe.cdw10 = ((NVME_IO_QSIZE - 1u) << 16) | NVME_IO_SQID;
    sqe.cdw11 = 1u | ((uint32_t)NVME_IO_CQID << 16);
    if (nvme_admin(&sqe) != 0)
        return -1;
    return 0;
}

int bsp_nvme_init(void) {
    uint64_t bar_phys = 0;
    uint16_t vid = 0, did = 0;

    if (_c.opened)
        return 0;
    memset(&_c, 0, sizeof(_c));
    _init_stage = 1;
    _last_cc = 0;
    _last_csts = 0;
    if (nvme_pci_scan(&bar_phys, &vid, &did) != 0) {
        klog("bsp_nvme: no NVMe controller on pcie1\n");
        return -1;
    }
    _init_stage = 2;
    ewokos_addr_t r = syscall3(SYS_MEM_MAP, (ewokos_addr_t)NVME_BAR_VA,
            (ewokos_addr_t)bar_phys, (ewokos_addr_t)NVME_BAR_SIZE);
    if (r != (ewokos_addr_t)NVME_BAR_VA) {
        klog("bsp_nvme: BAR map failed phys=0x%llx\n",
                (unsigned long long)bar_phys);
        return -1;
    }
    _c.bar = (volatile uint8_t*)(uintptr_t)NVME_BAR_VA;
    _c.bar_phys = bar_phys;
    _init_stage = 3;
    _c.ctrl = (uint8_t*)(uintptr_t)dma_alloc(0x4000u);
    _c.prp = (uint8_t*)(uintptr_t)dma_alloc(0x1000u);
    _c.idbuf = (uint8_t*)(uintptr_t)dma_alloc(0x1000u);
    _c.data = (uint8_t*)(uintptr_t)dma_alloc_cached(NVME_MAX_XFER);
    _c.data_cached = _c.data != NULL;
    if (_c.data == NULL)
        _c.data = (uint8_t*)(uintptr_t)dma_alloc(NVME_MAX_XFER);
    if (_c.ctrl == NULL || _c.prp == NULL || _c.idbuf == NULL ||
            _c.data == NULL) {
        klog("bsp_nvme: dma alloc failed\n");
        return -1;
    }
    _c.ctrl_phys = dma_phy_addr((ewokos_addr_t)_c.ctrl);
    _c.prp_phys = dma_phy_addr((ewokos_addr_t)_c.prp);
    _c.data_phys = dma_phy_addr((ewokos_addr_t)_c.data);
    _c.idbuf_phys = dma_phy_addr((ewokos_addr_t)_c.idbuf);
    memset(_c.ctrl, 0, 0x4000u);
    memset(_c.prp, 0, 0x1000u);
    _c.asq = (nvme_sqe_t*)_c.ctrl;
    _c.acq = (nvme_cqe_t*)(_c.ctrl + 0x1000u);
    _c.iocq = (nvme_cqe_t*)(_c.ctrl + 0x2000u);
    _c.iosq = (nvme_sqe_t*)(_c.ctrl + 0x3000u);
    _c.acq_phase = 1;
    _c.iocq_phase = 1;
    _init_stage = 4;
    if (nvme_controller_init() != 0) {
        _last_cc = nvme_rd32(NVME_REG_CC);
        _last_csts = nvme_rd32(NVME_REG_CSTS);
        klog("bsp_nvme: controller init failed cc=0x%08x csts=0x%08x\n",
                _last_cc, _last_csts);
        return -1;
    }
    _init_stage = 5;
    if (nvme_identify(0, NVME_IDENTIFY_CTRL, _c.idbuf, 4096) != 0) {
        _last_cc = nvme_rd32(NVME_REG_CC);
        _last_csts = nvme_rd32(NVME_REG_CSTS);
        return -1;
    }
    uint8_t* id = _c.idbuf;
    _c.nn = (uint16_t)(id[0x204] | ((uint16_t)id[0x205] << 8));
    _c.mdts = id[0x4d];
    memcpy(_model, id + 0x18, 40);
    _model[40] = 0;
    for (int i = 39; i >= 0 && (_model[i] == ' ' || _model[i] == 0); i--)
        _model[i] = 0;
    if (_c.nn == 0)
        return -1;
    _init_stage = 6;
    if (nvme_identify(1, NVME_IDENTIFY_NS, _c.idbuf, 4096) != 0) {
        _last_cc = nvme_rd32(NVME_REG_CC);
        _last_csts = nvme_rd32(NVME_REG_CSTS);
        return -1;
    }
    id = _c.idbuf;
    _c.nsze = 0;
    for (int i = 7; i >= 0; i--)
        _c.nsze = (_c.nsze << 8) | id[i];
    uint8_t flbas = (uint8_t)(id[0x1a] & 0x0fu);
    uint8_t lbads = id[0x80 + flbas * 4 + 2];
    if (lbads < 9 || lbads > 12 || _c.nsze == 0)
        return -1;
    _c.block_size = 1u << lbads;
    _c.max_xfer = NVME_MAX_XFER;
    if (_c.mdts != 0) {
        uint32_t pages = 1u << (_c.mdts > 7 ? 7 : _c.mdts);
        if (pages * 4096u < _c.max_xfer)
            _c.max_xfer = pages * 4096u;
    }
    if (_c.max_xfer > NVME_MAX_XFER)
        _c.max_xfer = NVME_MAX_XFER;
    _c.max_xfer = (_c.max_xfer / _c.block_size) * _c.block_size;
    if (_c.max_xfer < _c.block_size)
        _c.max_xfer = _c.block_size;
    _init_stage = 7;
    if (nvme_create_io_queues() != 0) {
        _last_cc = nvme_rd32(NVME_REG_CC);
        _last_csts = nvme_rd32(NVME_REG_CSTS);
        return -1;
    }
    _c.opened = true;
    _last_cc = nvme_rd32(NVME_REG_CC);
    _last_csts = nvme_rd32(NVME_REG_CSTS);
    _init_stage = 8;
    klog("bsp_nvme: ready %04x:%04x %s nsze=%llu bs=%u max_xfer=%u\n",
            vid, did, _model, (unsigned long long)_c.nsze,
            _c.block_size, _c.max_xfer);
    return 0;
}

int bsp_nvme_last_init_stage(void) { return _init_stage; }
uint32_t bsp_nvme_last_cc(void) { return _last_cc; }
uint32_t bsp_nvme_last_csts(void) { return _last_csts; }

int32_t bsp_nvme_read(uint64_t start_lba, void* buf, uint32_t count) {
    if (!_c.opened || buf == NULL || count == 0 ||
            start_lba > _c.nsze || (uint64_t)count > _c.nsze - start_lba)
        return -1;
    uint64_t bytes = (uint64_t)count * _c.block_size;
    uint64_t done = 0;
    uint8_t* out = (uint8_t*)buf;
    while (done < bytes) {
        uint32_t chunk = _c.max_xfer;
        if (chunk > bytes - done)
            chunk = (uint32_t)(bytes - done);
        chunk = (chunk / _c.block_size) * _c.block_size;
        if (_c.data_cached)
            sys_cache_op(_c.data, chunk, SYS_CACHE_OP_INVAL);
        if (nvme_io_single(NVME_NVM_READ, start_lba + done / _c.block_size,
                chunk, _c.data_phys) != 0)
            return -1;
        if (_c.data_cached)
            sys_cache_op(_c.data, chunk, SYS_CACHE_OP_INVAL);
        memcpy(out + done, _c.data, chunk);
        done += chunk;
    }
    return (int32_t)count;
}

int32_t bsp_nvme_write(uint64_t start_lba, const void* buf, uint32_t count) {
    if (!_c.opened || buf == NULL || count == 0 ||
            start_lba > _c.nsze || (uint64_t)count > _c.nsze - start_lba)
        return -1;
    uint64_t bytes = (uint64_t)count * _c.block_size;
    uint64_t done = 0;
    const uint8_t* in = (const uint8_t*)buf;
    while (done < bytes) {
        uint32_t chunk = _c.max_xfer;
        if (chunk > bytes - done)
            chunk = (uint32_t)(bytes - done);
        chunk = (chunk / _c.block_size) * _c.block_size;
        memcpy(_c.data, in + done, chunk);
        if (_c.data_cached)
            sys_cache_op(_c.data, chunk, SYS_CACHE_OP_CLEAN);
        nvme_dmb();
        if (nvme_io_single(NVME_NVM_WRITE, start_lba + done / _c.block_size,
                chunk, _c.data_phys) != 0)
            return -1;
        done += chunk;
    }
    return (int32_t)count;
}

uint64_t bsp_nvme_get_block_count(void) {
    return _c.opened ? _c.nsze : 0;
}

uint32_t bsp_nvme_get_block_size(void) {
    return _c.opened ? _c.block_size : 0;
}

int32_t bsp_nvme_flush(void) {
    if (!_c.opened)
        return -1;
    nvme_sqe_t* sqe = &_c.iosq[_c.iosq_tail];
    memset(sqe, 0, sizeof(*sqe));
    sqe->opcode = NVME_NVM_FLUSH;
    sqe->cid = _c.cid++;
    sqe->nsid = 1;
    return nvme_submit(_c.iosq, &_c.iosq_tail, _c.iocq, &_c.iocq_head,
            &_c.iocq_phase, NVME_IO_SQID, NVME_IO_QSIZE, 5000, NULL);
}

int32_t bsp_nvme_read_phys(uint64_t start_lba, void* buf, uint64_t buf_phys,
        uint32_t count) {
    (void)start_lba; (void)buf; (void)buf_phys; (void)count;
    return -1;
}

int32_t bsp_nvme_write_phys(uint64_t start_lba, const void* buf,
        uint64_t buf_phys, uint32_t count) {
    (void)start_lba; (void)buf; (void)buf_phys; (void)count;
    return -1;
}

int32_t bsp_nvme_read_sg(const bsp_nvme_sg_t* segs, uint32_t nseg) {
    (void)segs; (void)nseg;
    return -1;
}

uint32_t bsp_nvme_caps(void) { return 0; }
