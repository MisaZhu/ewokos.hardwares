/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Apple M4 (T8132) ANS2 NVMe user-space block driver.
 *
 * Minimal polled implementation: RTKit boot of the ANS co-processor with
 * SART-protected shared memory, one admin queue and one I/O queue with the
 * Apple linear-SQ / NVMMU TCB transport, synchronous identify and 128 KiB
 * bounce-buffer block transfers.
 */
#include <bsp/bsp_nvme.h>
#include <bsp/bsp_sart.h>
#include <ewoksys/syscall.h>
#include <ewoksys/klog.h>
#include <ewoksys/dma.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/sys.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <unistd.h>
#include <pthread.h>

#include "types.h"
#include "asc.h"
#include "rtkit.h"
#include "sart.h"
#include "m4_plat.h"

#define NVME_PHYS       0x4c5cc0000ULL   /* ANS reg[9]: NVMe controller regs */
#define NVME_SIZE       0x60000u
#define NVMMU_PHYS      0x485cc0000ULL   /* ANS reg[3]: NVMMU regs */
#define NVMMU_SIZE      0x60000u
#define NVME_VA         0x53a00000ULL
#define NVMMU_VA        0x53a80000ULL

#define PMGR_PHYS       0x380700000ULL
#define PMGR_SIZE       0x14000u
#define PMGR_VA         0x53b00000ULL
#define PMGR_ANS_OFF    0x538u
#define PMGR_APCIE_ST   0x540u
#define PMGR_APCIE_SYS  0x548u
#define PMGR_PS_ACTIVE  0xfu
#define PMGR_PS_TARGET  0xfu
#define PMGR_PS_ACTUAL_SHIFT 4
#define PMGR_WAS_PWRGATED (1u << 8)
#define PMGR_WAS_CLKGATED (1u << 9)
#define PMGR_DEV_DISABLE  (1u << 10)
#define PMGR_AUTO_ENABLE  (1u << 28)
#define PMGR_RESET        (1u << 31)

#define ANS_BOOT_STATUS      0x1300u
#define ANS_BOOT_STATUS_OK   0xde71ce55u
#define ANS_CPU_CONTROL      0x44u
#define ANS_CPU_RUN          (1u << 4)

#define NVME_REG_CAP     0x0000u
#define NVME_REG_CC      0x0014u
#define NVME_REG_CSTS    0x001cu
#define NVME_REG_AQA     0x0024u
#define NVME_REG_ASQ     0x0028u
#define NVME_REG_ACQ     0x0030u

#define NVME_CC_ENABLE   (1u << 0)
#define NVME_CC_IOSQES_6 (6u << 16)
#define NVME_CC_IOCQES_4 (4u << 20)
#define NVME_CSTS_RDY    (1u << 0)
#define NVME_CSTS_CFS    (1u << 1)

#define ANS_ACQ_DB       0x1004u
#define ANS_IOCQ_DB      0x100cu
#define NVME_IOQ_CMDS    0x1200u
#define NVME_IOQ_CQES    0x1208u
#define ANS_MAX_PEND_CMDS_CTRL 0x1210u
#define ANS_LINEAR_SQ_CTRL     0x24908u
#define ANS_LINEAR_ASQ_DB      0x2490cu
#define ANS_LINEAR_IOSQ_DB     0x24910u
#define NVMMU_NUM_TCBS         0x28100u
#define NVMMU_ASQ_TCB_BASE     0x28108u
#define NVMMU_IOSQ_TCB_BASE    0x28110u
#define NVMMU_TCB_INVAL        0x28118u
#define NVMMU_TCB_STAT         0x29120u

#define NVME_ADMIN_DEPTH 64u
#define NVME_IO_DEPTH    64u
#define NVME_BOUNCE_MAX  (1024u * 1024u)
#define NVME_BOUNCE_SLOTS 4u
#define NVME_CHUNK_MIN   (128u * 1024u)
#define NVME_PAGE        4096u
/* Single IO queue depth 64 shared with admin; pipeline up to 16 zero-copy
 * commands at a time.  Each command gets its own 2 KiB PRP-list slice
 * (256 entries = 257 pages, above MDTS's 1 MiB = 256 pages). */
#define NVME_PIPE_DEPTH  16u
#define NVME_PRP_STRIDE  2048u
#define NVME_PRP_ENTRIES (NVME_PRP_STRIDE / sizeof(u64))
#define NVME_PRP_MAX_PAGES (NVME_PRP_ENTRIES + 1u)

#define NVME_ADMIN_CREATE_SQ 0x01u
#define NVME_ADMIN_CREATE_CQ 0x05u
#define NVME_ADMIN_IDENTIFY  0x06u
#define NVME_ADMIN_SET_FEATURES 0x09u
#define NVME_ADMIN_GET_FEATURES 0x0au
#define NVME_ADMIN_GET_LOG_PAGE 0x02u
#define NVME_LOG_SMART        0x02u
#define NVME_NVM_FLUSH       0x00u
#define NVME_NVM_WRITE       0x01u
#define NVME_NVM_READ        0x02u
#define NVME_IDENTIFY_NS     0x00u
#define NVME_IDENTIFY_CTRL   0x01u
#define NVME_FEAT_NUM_QUEUES 0x07u
#define NVME_FEAT_POWER_MGMT  0x02u
#define NVME_FEAT_APST        0x0cu
#define NVME_ID_NPSS          263u
#define NVME_ID_APSTA         265u
#define NVME_ID_PSD           2048u
#define NVME_PSD_MPS          (1u << 0)
#define NVME_PSD_NOPS         (1u << 1)
#define NVME_SLEEP_MAX_LAT_US 100000u

#define NVME_CQE_PHASE 1u
#define NVME_CQE_STATUS_MASK 0xfffeu

/* Completion-wait pacing (see nvme_submit): busy-spin this long to catch
 * fast completions at full latency, then park in ~one-tick usleep slices.
 * The timeout is wall-clock so the park tail cannot stretch hang detection. */
#define NVME_POLL_SPIN_US    1000u
#define NVME_POLL_TIMEOUT_MS 5000u

typedef struct {
    u8 opcode;
    u8 flags;
    u16 cid;
    u32 nsid;
    u64 rsvd;
    u64 mptr;
    u64 prp1;
    u64 prp2;
    u32 cdw10, cdw11, cdw12, cdw13, cdw14, cdw15;
} PACKED nvme_sqe_t;

typedef struct {
    u64 result;
    u16 sq_head;
    u16 sq_id;
    u16 cid;
    u16 status;
} PACKED nvme_cqe_t;

typedef struct {
    u8 opcode;
    u8 dma_flags;
    u8 command_id;
    u8 unk0;
    u32 length;
    u8 unk1[16];
    u64 prp1;
    u64 prp2;
    u8 unk2[16];
    u8 aes_iv[8];
    u8 aes_unk[64];
} PACKED nvmmu_tcb_t;

typedef char nvmmu_tcb_size_check[(sizeof(nvmmu_tcb_t) == 128) ? 1 : -1];
typedef char nvme_sqe_size_check[(sizeof(nvme_sqe_t) == 64) ? 1 : -1];

static volatile u8* _nvme;
static volatile u8* _nvmmu;
static volatile u8* _pmgr;
static rtkit_dev_t* _rtk;
static asc_dev_t* _asc;
static char _sart_token;

static nvme_sqe_t* _asq;
static nvme_cqe_t* _acq;
static nvme_sqe_t* _iosq;
static nvme_cqe_t* _iocq;
static nvmmu_tcb_t* _atcb;
static nvmmu_tcb_t* _itcb;
static u64 _asq_phys, _acq_phys, _iosq_phys, _iocq_phys;
static u64 _atcb_phys, _itcb_phys;

static u8* _bounce[NVME_BOUNCE_SLOTS];
static u64 _bounce_phys[NVME_BOUNCE_SLOTS];
static u32 _bounce_slots;
static u32 _chunk_bytes;
static u8* _abounce;
static u64 _abounce_phys;
static u8* _prp_list;
static u64 _prp_list_phys;

static u16 _acq_head;
static u8 _acq_phase = 1;
static u16 _iocq_head;
static u8 _iocq_phase = 1;
static u16 _cid;
static u32 _block_size = 512;
static u64 _block_count;
/* MDTS in 4 KiB (CAP.MPSMIN) units, from identify controller byte 77.
 * ANS2 rejects single commands larger than this (1 MiB on M4). */
static u32 _mdts_pages;
static int _opened;
static int _failed;
static pthread_mutex_t _lock = PTHREAD_MUTEX_INITIALIZER;
static int _last_stage;
static uint32_t _last_cc;
static uint32_t _last_csts;

#define APST_NONE        0
#define APST_DISABLED    1
#define APST_UNSUPPORTED 2
#define APST_SET_FAILED  3
static struct {
    int apst;
    uint32_t feat;
    int verified;
    int sleep_ps;
    uint32_t lat_us;
    uint32_t power_mw;
    uint8_t npss;
    uint8_t apsta;
} _pm = { .apst = APST_NONE, .sleep_ps = -1 };

static inline u32 nrd32(u32 off) {
    return *(volatile u32*)(_nvmmu + off);
}
static inline void nwr32(u32 off, u32 v) {
    *(volatile u32*)(_nvmmu + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}
static inline void nwr64(u32 off, u64 v) {
    nwr32(off, (u32)v);
    nwr32(off + 4, (u32)(v >> 32));
}
static inline u32 rd32(u32 off) {
    return *(volatile u32*)(_nvme + off);
}
static inline void wr32(u32 off, u32 v) {
    *(volatile u32*)(_nvme + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}
static inline u64 rd64(u32 off) {
    u32 lo = rd32(off), hi = rd32(off + 4);
    return (u64)lo | ((u64)hi << 32);
}
static inline void wr64(u32 off, u64 v) {
    wr32(off, (u32)v);
    wr32(off + 4, (u32)(v >> 32));
}

static void nvme_poll_rtkit(void) {
    if (_rtk == NULL)
        return;
    struct rtkit_message msg;
    (void)rtkit_recv(_rtk, &msg);
}

static int pmgr_domain_on(u32 off) {
    volatile u32* r = (volatile u32*)(_pmgr + off);
    u32 v = *r;
    v &= ~(PMGR_AUTO_ENABLE | PMGR_WAS_PWRGATED | PMGR_WAS_CLKGATED |
            PMGR_PS_TARGET);
    v |= PMGR_PS_TARGET;
    *r = v;
    __asm__ volatile("dsb sy" ::: "memory");
    for (int i = 0; i < 1000; i++) {
        if (((*r >> PMGR_PS_ACTUAL_SHIFT) & 0xf) == PMGR_PS_ACTIVE)
            return 0;
        usleep(100);
    }
    return -1;
}

static int pmgr_prepare(void) {
    if (_pmgr == NULL) {
        if (syscall3(SYS_MEM_MAP, PMGR_VA, PMGR_PHYS, PMGR_SIZE) != PMGR_VA)
            return -1;
        _pmgr = (volatile u8*)(uintptr_t)PMGR_VA;
    }
    if (pmgr_domain_on(PMGR_ANS_OFF) != 0 ||
            pmgr_domain_on(PMGR_APCIE_ST) != 0 ||
            pmgr_domain_on(PMGR_APCIE_SYS) != 0)
        return -1;
    volatile u32* ans = (volatile u32*)(_pmgr + PMGR_ANS_OFF);
    u32 v = *ans;
    *ans = v | PMGR_DEV_DISABLE | PMGR_RESET;
    __asm__ volatile("dsb sy" ::: "memory");
    usleep(10000);
    v = *ans;
    *ans = v & ~(PMGR_RESET | PMGR_DEV_DISABLE);
    __asm__ volatile("dsb sy" ::: "memory");
    usleep(10000);
    return 0;
}

static int nvme_wait_ready(int want, u32 timeout_ms) {
    for (u32 i = 0; i < timeout_ms * 10u; i++) {
        u32 csts = rd32(NVME_REG_CSTS);
        if (want) {
            if (csts & NVME_CSTS_CFS)
                return -1;
            if (csts & NVME_CSTS_RDY)
                return 0;
        } else if (!(csts & NVME_CSTS_RDY)) {
            return 0;
        }
        nvme_poll_rtkit();
        usleep(100);
    }
    return -1;
}

static void nvme_ring_sq(bool admin, u32 tag) {
    wr32(admin ? ANS_LINEAR_ASQ_DB : ANS_LINEAR_IOSQ_DB, tag);
}

static void nvme_ring_cq(bool admin, u16 head) {
    wr32(admin ? ANS_ACQ_DB : ANS_IOCQ_DB, head);
}

static int nvme_submit(bool admin, nvme_sqe_t* sqe, u32* result) {
    if (_failed)
        return -1;
    nvmmu_tcb_t* tcbs = admin ? _atcb : _itcb;
    nvme_sqe_t* sqes = admin ? _asq : _iosq;
    nvme_cqe_t* cqes = admin ? _acq : _iocq;
    u16* headp = admin ? &_acq_head : &_iocq_head;
    u8* phasep = admin ? &_acq_phase : &_iocq_phase;
    u16 depth = admin ? NVME_ADMIN_DEPTH : NVME_IO_DEPTH;

    u32 tag = 0;
    sqe->cid = (u16)tag;
    nvmmu_tcb_t* tcb = &tcbs[tag];
    memset(tcb, 0, sizeof(*tcb));
    tcb->command_id = (u8)tag;
    tcb->length = sqe->cdw12;
    tcb->prp1 = sqe->prp1;
    tcb->prp2 = sqe->prp2;
    if (sqe->prp1 == 0)
        tcb->dma_flags = 0;
    else if (sqe->opcode & 1u)
        tcb->dma_flags = 2;
    else
        tcb->dma_flags = 1;
    memcpy(&sqes[tag], sqe, sizeof(*sqe));
    __asm__ volatile("dsb sy" ::: "memory");
    nvme_poll_rtkit();
    nvme_ring_sq(admin, tag);
    nvme_poll_rtkit();

    /*
     * Completion wait: spin-then-park. A tight busy-spin window covers the
     * fast-completion case (small ANS2 reads finish in tens of microseconds)
     * at full latency; past the window we park in usleep(500) slices (~one
     * scheduler tick, CPU 0%) instead of holding a core. The old loop spun
     * the ENTIRE wait with a dsb sy every iteration and only relaxed every
     * 65536 spins -- and that relax was usleep(10), which libc routes to a
     * precise busy-spin (<=200us), so it never actually parked. Any burst of
     * rootfs I/O therefore pinned a core in here for the whole completion
     * latency. The outer bound is wall-clock so the park tail cannot stretch
     * hang detection.
     */
    u64 start = kernel_tic_ms(0);
    uint64_t spin_ns0 = 0;
    bool spin_done = (kernel_tic_nsec(&spin_ns0) != 0);
    u32 spins = 0;
    for (;;) {
        /* CQ entries are written by ANS DMA; order all loads after dsb. */
        __asm__ volatile("dsb sy" ::: "memory");
        nvme_cqe_t* cqe = &cqes[*headp];
        u16 raw_status = *(volatile u16*)&cqe->status;
        if ((raw_status & NVME_CQE_PHASE) == *phasep) {
            /* Order the remaining CQE fields after the phase observation. */
            __asm__ volatile("dmb ishld" ::: "memory");
            u16 st = (raw_status & NVME_CQE_STATUS_MASK) >> 1;
            u64 res = cqe->result;
            u16 cid = cqe->cid;
            nwr32(NVMMU_TCB_INVAL, cid);
            for (int k = 0; k < 100; k++) {
                u32 sts = nrd32(NVMMU_TCB_STAT + (cid / 4u) * 4u);
                if (((sts >> ((cid % 4u) * 5u)) & 0xfu) == 0)
                    break;
                usleep(1);
            }
            u32 h = (u32)*headp + 1u;
            if (h >= depth) {
                h = 0;
                *phasep ^= 1u;
            }
            *headp = (u16)h;
            nvme_ring_cq(admin, (u16)h);
            if (result != NULL)
                *result = (u32)res;
            if (st != 0) {
                klog("nvme: cmd op=%02x status=0x%x\n", sqe->opcode, st);
                _failed = 1;
                return -1;
            }
            return 0;
        }
        if (!spin_done) {
            /* bounded tight spin; re-read the clock every 64 iterations so
             * the hot path stays a bare dsb + status load */
            if ((++spins & 0x3fu) == 0) {
                uint64_t now;
                if (kernel_tic_nsec(&now) != 0 ||
                        now - spin_ns0 >= (uint64_t)NVME_POLL_SPIN_US * 1000ULL)
                    spin_done = true;
            }
            if (!spin_done)
                continue;
        }
        /* park phase: drain RTKit, verify the controller is still enabled,
         * and enforce the wall-clock timeout once per ~tick slice */
        nvme_poll_rtkit();
        u32 cc = rd32(NVME_REG_CC);
        if ((cc & NVME_CC_ENABLE) == 0) {
            _last_cc = cc;
            _last_csts = rd32(NVME_REG_CSTS);
            return -1;
        }
        if (kernel_tic_ms(0) - start > NVME_POLL_TIMEOUT_MS) {
            klog("nvme: cmd op=%02x timeout CC=0x%08x CSTS=0x%08x\n",
                    sqe->opcode, rd32(NVME_REG_CC), rd32(NVME_REG_CSTS));
            _failed = 1;
            return -1;
        }
        usleep(500);
    }
    return -1;
}

static int nvme_identify(u32 nsid, u32 cns, u8* out, u32 len) {
    memset(_abounce, 0, NVME_PAGE);
    nvme_sqe_t sqe;
    memset(&sqe, 0, sizeof(sqe));
    sqe.opcode = NVME_ADMIN_IDENTIFY;
    sqe.nsid = nsid;
    sqe.prp1 = _abounce_phys;
    sqe.cdw10 = cns;
    if (nvme_submit(true, &sqe, NULL) != 0)
        return -1;
    if (len > NVME_PAGE)
        len = NVME_PAGE;
    memcpy(out, _abounce, len);
    return 0;
}

static int nvme_controller_init(void) {
    _last_cc = rd32(NVME_REG_CC);
    _last_csts = rd32(NVME_REG_CSTS);
    if (rd32(NVME_REG_CAP) == 0 || rd32(NVME_REG_CAP) == 0xffffffffu)
        return -1;
    if (_last_cc & NVME_CC_ENABLE) {
        wr32(NVME_REG_CC, _last_cc & ~NVME_CC_ENABLE);
        if (nvme_wait_ready(0, 5000) != 0)
            return -1;
    }
    wr32(NVME_REG_CC, 0);
    wr32(ANS_LINEAR_SQ_CTRL, rd32(ANS_LINEAR_SQ_CTRL) | 1u);
    wr32(ANS_MAX_PEND_CMDS_CTRL,
            (NVME_IO_DEPTH - 1u) | ((NVME_IO_DEPTH - 1u) << 16));
    nwr32(NVMMU_NUM_TCBS, NVME_IO_DEPTH - 1u);
    nwr64(NVMMU_ASQ_TCB_BASE, _atcb_phys);
    nwr64(NVMMU_IOSQ_TCB_BASE, _itcb_phys);

    u32 aqa = (NVME_ADMIN_DEPTH - 1u) | ((NVME_ADMIN_DEPTH - 1u) << 16);
    wr64(NVME_REG_ASQ, _asq_phys);
    wr64(NVME_REG_ACQ, _acq_phys);
    wr32(NVME_REG_AQA, aqa);

    usleep(10000);
    u32 cc = NVME_CC_ENABLE | NVME_CC_IOSQES_6 | NVME_CC_IOCQES_4;
    wr32(NVME_REG_CC, cc);
    if (nvme_wait_ready(1, 5000) != 0) {
        _last_cc = rd32(NVME_REG_CC);
        _last_csts = rd32(NVME_REG_CSTS);
        return -1;
    }
    return 0;
}

static int nvme_create_io_queues(void) {
    nvme_sqe_t sqe;

    memset(&sqe, 0, sizeof(sqe));
    sqe.opcode = NVME_ADMIN_CREATE_CQ;
    sqe.prp1 = _iocq_phys;
    sqe.cdw10 = ((NVME_IO_DEPTH - 1u) << 16) | 1u;
    sqe.cdw11 = 1u; /* PC=1, IEN=0 (polled) */
    if (nvme_submit(true, &sqe, NULL) != 0)
        return -1;

    memset(&sqe, 0, sizeof(sqe));
    sqe.opcode = NVME_ADMIN_CREATE_SQ;
    sqe.prp1 = _iosq_phys;
    sqe.cdw10 = ((NVME_IO_DEPTH - 1u) << 16) | 1u;
    sqe.cdw11 = 1u | (1u << 16); /* PC=1, CQID=1 */
    if (nvme_submit(true, &sqe, NULL) != 0)
        return -1;

    /* T8132 needs explicit I/O queue register programming after creation. */
    wr64(NVME_IOQ_CQES, _iocq_phys);
    wr64(NVME_IOQ_CMDS, _iosq_phys);
    return 0;
}

static int nvme_dma_setup(void) {
    _asq = m4_dma_alloc(64u * NVME_ADMIN_DEPTH, &_asq_phys);
    _acq = m4_dma_alloc(16u * NVME_ADMIN_DEPTH, &_acq_phys);
    _iosq = m4_dma_alloc(64u * NVME_IO_DEPTH, &_iosq_phys);
    _iocq = m4_dma_alloc(16u * NVME_IO_DEPTH, &_iocq_phys);
    _atcb = m4_dma_alloc(sizeof(nvmmu_tcb_t) * NVME_IO_DEPTH, &_atcb_phys);
    _itcb = m4_dma_alloc(sizeof(nvmmu_tcb_t) * NVME_IO_DEPTH, &_itcb_phys);
    _abounce = m4_dma_alloc(NVME_PAGE, &_abounce_phys);
    {
        static const u32 sizes[] = {
            NVME_BOUNCE_MAX, 512u * 1024u, NVME_CHUNK_MIN
        };
        for (u32 i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
            u32 got = 0;
            for (u32 s = 0; s < NVME_BOUNCE_SLOTS; s++) {
                ewokos_addr_t va = dma_alloc_cached(sizes[i]);
                if (!va)
                    break;
                u64 pa = dma_phy_addr(va);
                if (!pa) {
                    dma_free(va);
                    break;
                }
                _bounce[s] = (u8*)(uintptr_t)va;
                _bounce_phys[s] = pa;
                got++;
            }
            if (got == NVME_BOUNCE_SLOTS) {
                _chunk_bytes = sizes[i];
                _bounce_slots = got;
                break;
            }
            for (u32 s = 0; s < got; s++) {
                dma_free((ewokos_addr_t)(uintptr_t)_bounce[s]);
                _bounce[s] = NULL;
                _bounce_phys[s] = 0;
            }
        }
    }
    _prp_list = m4_dma_alloc(NVME_PRP_STRIDE * NVME_PIPE_DEPTH, &_prp_list_phys);
    if (!_asq || !_acq || !_iosq || !_iocq || !_atcb || !_itcb ||
            _bounce_slots == 0 || !_abounce || !_prp_list)
        return -1;
    _acq_head = 0;
    _acq_phase = 1;
    _iocq_head = 0;
    _iocq_phase = 1;
    _cid = 1;
    return 0;
}

static int nvme_power_and_rtkit(void) {
    if (pmgr_prepare() != 0) {
        klog("nvme: PMGR power/reset failed\n");
        return -1;
    }
    klog("nvme: PMGR ready\n");
    if (bsp_sart_init() != 0)
        return -1;
    klog("nvme: SART ready\n");
    _asc = asc_init("/arm-io/ans");
    if (_asc == NULL) {
        klog("nvme: ASC init failed\n");
        return -1;
    }
    if (asc_cpu_running(_asc))
        asc_cpu_stop(_asc);
    klog("nvme: booting ANS RTKit\n");
    _rtk = rtkit_init("ans", _asc, NULL, NULL, (sart_dev_t*)&_sart_token, false);
    if (_rtk == NULL) {
        klog("nvme: RTKit init failed\n");
        return -1;
    }
    rtkit_set_deadline(_rtk, 30ull * 1000000ull);
    if (!rtkit_boot(_rtk)) {
        klog("nvme: RTKit boot failed\n");
        return -1;
    }
    for (u32 i = 0; i < 1000; i++) {
        nvme_poll_rtkit();
        if (rd32(ANS_BOOT_STATUS) == ANS_BOOT_STATUS_OK) {
            rtkit_set_deadline(_rtk, 0);
            klog("nvme: ANS boot status OK\n");
            return 0;
        }
        usleep(1000);
    }
    klog("nvme: ANS boot status timeout=0x%x\n", rd32(ANS_BOOT_STATUS));
    return -1;
}

static void nvme_power_init(const u8* id);
static int nvme_recover(void);

int bsp_nvme_init(void) {
    pthread_mutex_lock(&_lock);
    if (_opened) {
        pthread_mutex_unlock(&_lock);
        return 0;
    }
    _last_stage = 1;
    if (syscall3(SYS_MEM_MAP, NVME_VA, NVME_PHYS, NVME_SIZE) != NVME_VA ||
            syscall3(SYS_MEM_MAP, NVMMU_VA, NVMMU_PHYS, NVMMU_SIZE) != NVMMU_VA) {
        _last_stage = 2;
        goto fail;
    }
    _nvme = (volatile u8*)(uintptr_t)NVME_VA;
    _nvmmu = (volatile u8*)(uintptr_t)NVMMU_VA;
    if (nvme_power_and_rtkit() != 0) {
        _last_stage = 3;
        goto fail;
    }
    _last_stage = 4;
    if (nvme_dma_setup() != 0) {
        _last_stage = 5;
        goto fail;
    }
    _last_stage = 6;
    if (nvme_controller_init() != 0) {
        _last_stage = 7;
        goto fail;
    }
    _last_stage = 8;
    u8 id[4096];
    if (nvme_identify(0, NVME_IDENTIFY_CTRL, id, sizeof(id)) != 0) {
        _last_stage = 9;
        goto fail;
    }
    nvme_power_init(id);
    _mdts_pages = id[77];
    if (_mdts_pages == 0) /* unreported: use the allocated bounce chunk */
        _mdts_pages = (_chunk_bytes ? _chunk_bytes : NVME_CHUNK_MIN) / NVME_PAGE;
    if (nvme_identify(1, NVME_IDENTIFY_NS, id, sizeof(id)) != 0) {
        _last_stage = 10;
        goto fail;
    }
    u64 nsze = 0;
    for (int i = 7; i >= 0; i--)
        nsze = (nsze << 8) | id[i];
    u8 flbas = (u8)(id[0x1a] & 0x0fu);
    u8 lbads = (u8)id[0x80 + flbas * 4 + 2];
    if (lbads < 9 || lbads > 12) {
        _last_stage = 11;
        goto fail;
    }
    _block_count = nsze;
    _block_size = 1u << lbads;
    if (nvme_create_io_queues() != 0) {
        _last_stage = 12;
        goto fail;
    }
    _opened = 1;
    _last_stage = 0;
    klog("nvme: ready nsze=%llu bs=%u mdts=%uK\n",
            (unsigned long long)_block_count, _block_size,
            _mdts_pages * (NVME_PAGE / 1024u));
    pthread_mutex_unlock(&_lock);
    return 0;
fail:
    pthread_mutex_unlock(&_lock);
    return -1;
}

int bsp_nvme_last_init_stage(void) { return _last_stage; }
uint32_t bsp_nvme_last_cc(void) { return _last_cc; }
uint32_t bsp_nvme_last_csts(void) { return _last_csts; }

static uint16_t nvme_id_le16(const u8* p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t nvme_id_le32(const u8* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
            ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint64_t nvme_id_le64(const u8* p) {
    return (uint64_t)nvme_id_le32(p) | ((uint64_t)nvme_id_le32(p + 4) << 32);
}

static void nvme_power_init(const u8* id) {
    memset(&_pm, 0, sizeof(_pm));
    _pm.sleep_ps = -1;
    _pm.npss = id[NVME_ID_NPSS];
    _pm.apsta = id[NVME_ID_APSTA] & 1u;
    uint8_t npss = _pm.npss;
    if (npss > 31u)
        npss = 31u;
    for (int ps = 1; ps <= (int)npss; ps++) {
        const u8* psd = id + NVME_ID_PSD + (u32)ps * 32u;
        if (!(psd[3] & NVME_PSD_NOPS))
            continue;
        uint32_t en = nvme_id_le32(psd + 4);
        uint32_t ex = nvme_id_le32(psd + 8);
        if (ex > NVME_SLEEP_MAX_LAT_US ||
                en > NVME_SLEEP_MAX_LAT_US - ex)
            continue;
        uint16_t mp = nvme_id_le16(psd);
        _pm.sleep_ps = ps;
        _pm.lat_us = en + ex;
        _pm.power_mw = (psd[3] & NVME_PSD_MPS) ? (uint32_t)mp / 10u :
                (uint32_t)mp * 10u;
    }
    if (!(id[NVME_ID_APSTA] & 1u)) {
        _pm.apst = APST_UNSUPPORTED;
        return;
    }
    int saved_failed = _failed;
    nvme_sqe_t sqe;
    memset(&sqe, 0, sizeof(sqe));
    sqe.opcode = NVME_ADMIN_SET_FEATURES;
    sqe.cdw10 = NVME_FEAT_APST;
    sqe.cdw11 = 0; /* APSTE: disable autonomous power state transitions */
    _pm.apst = nvme_submit(true, &sqe, NULL) == 0 ?
            APST_DISABLED : APST_SET_FAILED;
    _failed = saved_failed;

    memset(_abounce, 0, NVME_PAGE);
    memset(&sqe, 0, sizeof(sqe));
    sqe.opcode = NVME_ADMIN_GET_FEATURES;
    sqe.prp1 = _abounce_phys;
    sqe.cdw10 = NVME_FEAT_APST;
    uint32_t feat = 0;
    if (nvme_submit(true, &sqe, &feat) == 0) {
        _pm.feat = feat;
        _pm.verified = (feat & 1u) == 0;
    }
    _failed = saved_failed;
    klog("nvme: apst %s readback=0x%08x sleep=PS%d %umW lat=%uus\n",
            _pm.apst == APST_DISABLED ? "disabled" : "disable failed",
            (unsigned)_pm.feat, _pm.sleep_ps, (unsigned)_pm.power_mw,
            (unsigned)_pm.lat_us);
}

static int nvme_smart_log(u8* out) {
    if (!_opened || out == NULL)
        return -1;
    memset(_abounce, 0, NVME_PAGE);
    int saved_failed = _failed;
    nvme_sqe_t sqe;
    memset(&sqe, 0, sizeof(sqe));
    sqe.opcode = NVME_ADMIN_GET_LOG_PAGE;
    sqe.nsid = 0xffffffffu;
    sqe.prp1 = _abounce_phys;
    sqe.cdw10 = (127u << 16) | NVME_LOG_SMART; /* 128 dwords = 512 bytes */
    int rc = nvme_submit(true, &sqe, NULL);
    _failed = saved_failed;
    if (rc == 0)
        memcpy(out, _abounce, 512);
    return rc;
}

void bsp_nvme_smart_report(char* buf, size_t n) {
    if (buf == NULL || n == 0)
        return;
    if (!_opened) {
        snprintf(buf, n, "nvme smart: not opened\n");
        return;
    }
    pthread_mutex_lock(&_lock);
    if (_failed && nvme_recover() != 0) {
        pthread_mutex_unlock(&_lock);
        snprintf(buf, n, "nvme smart: controller unavailable\n");
        return;
    }
    u8 log[512];
    int rc = nvme_smart_log(log);
    pthread_mutex_unlock(&_lock);
    if (rc != 0) {
        snprintf(buf, n, "nvme smart: command failed\n");
        return;
    }
    unsigned crit = log[0];
    int kelvin = (int)nvme_id_le16(log + 1);
    int c100 = kelvin * 100 - 27315;
    unsigned used = log[5];
    unsigned spare = log[3];
    unsigned spare_thr = log[4];
    uint64_t read_units = nvme_id_le64(log + 32);
    uint64_t write_units = nvme_id_le64(log + 48);
    uint64_t read_cmds = nvme_id_le64(log + 64);
    uint64_t write_cmds = nvme_id_le64(log + 80);
    uint64_t busy_min = nvme_id_le64(log + 96);
    uint64_t power_cycles = nvme_id_le64(log + 112);
    uint64_t power_hours = nvme_id_le64(log + 128);
    uint64_t unsafe = nvme_id_le64(log + 144);
    uint64_t media_err = nvme_id_le64(log + 160);
    uint64_t err_log = nvme_id_le64(log + 176);
    snprintf(buf, n,
            "nvme smart: crit=0x%02x temp=%d.%02d C used=%u%% spare=%u%% "
            "(thr=%u%%) power_cycles=%llu power_hours=%llu unsafe=%llu "
            "media_err=%llu err_log=%llu busy_min=%llu read_units=%llu "
            "write_units=%llu read_cmds=%llu write_cmds=%llu\n",
            crit, c100 / 100, (c100 < 0 ? -c100 : c100) % 100, used,
            spare, spare_thr,
            (unsigned long long)power_cycles,
            (unsigned long long)power_hours,
            (unsigned long long)unsafe,
            (unsigned long long)media_err,
            (unsigned long long)err_log,
            (unsigned long long)busy_min,
            (unsigned long long)read_units,
            (unsigned long long)write_units,
            (unsigned long long)read_cmds,
            (unsigned long long)write_cmds);
}

void bsp_nvme_power_report(char* buf, size_t n) {
    if (buf == NULL || n == 0)
        return;
    const char* st = "not initialized";
    if (_pm.apst == APST_DISABLED)
        st = "disabled";
    else if (_pm.apst == APST_UNSUPPORTED)
        st = "unsupported";
    else if (_pm.apst == APST_SET_FAILED)
        st = "disable failed";
    snprintf(buf, n,
            "nvme: apst=%s apsta=%u npss=%u readback=0x%08x verified=%d "
            "sleep=PS%d power=%umW lat=%uus\n",
            st, (unsigned)_pm.apsta, (unsigned)_pm.npss,
            (unsigned)_pm.feat, _pm.verified, _pm.sleep_ps,
            (unsigned)_pm.power_mw, (unsigned)_pm.lat_us);
}

char* bsp_sdfsd_cmd(int argc, char** argv) {
    if (argc <= 0 || argv == NULL || argv[0] == NULL)
        return NULL;
    if (strcmp(argv[0], "help") == 0)
        return strdup("sdfsd bsp commands: apst smart\n");
    if (strcmp(argv[0], "apst") == 0) {
        char buf[192];
        bsp_nvme_power_report(buf, sizeof(buf));
        return strdup(buf);
    }
    if (strcmp(argv[0], "smart") == 0) {
        char buf[512];
        bsp_nvme_smart_report(buf, sizeof(buf));
        return strdup(buf);
    }
    return NULL;
}

static int nvme_recover(void) {
    if (!_opened || _nvme == NULL)
        return -1;
    klog("nvme: recovery reset\n");
    u32 cc = rd32(NVME_REG_CC);
    if (cc & NVME_CC_ENABLE) {
        wr32(NVME_REG_CC, cc & ~NVME_CC_ENABLE);
        if (nvme_wait_ready(0, 5000) != 0) {
            klog("nvme: recovery disable timeout CSTS=0x%08x\n",
                    rd32(NVME_REG_CSTS));
            return -1;
        }
    }
    memset(_asq, 0, 64u * NVME_ADMIN_DEPTH);
    memset(_acq, 0, 16u * NVME_ADMIN_DEPTH);
    memset(_iosq, 0, 64u * NVME_IO_DEPTH);
    memset(_iocq, 0, 16u * NVME_IO_DEPTH);
    memset(_atcb, 0, sizeof(nvmmu_tcb_t) * NVME_IO_DEPTH);
    memset(_itcb, 0, sizeof(nvmmu_tcb_t) * NVME_IO_DEPTH);
    _acq_head = 0;
    _acq_phase = 1;
    _iocq_head = 0;
    _iocq_phase = 1;
    _cid = 1;
    _failed = 0;
    if (nvme_controller_init() != 0 || nvme_create_io_queues() != 0) {
        klog("nvme: recovery failed stage CC=0x%08x CSTS=0x%08x\n",
                rd32(NVME_REG_CC), rd32(NVME_REG_CSTS));
        _failed = 1;
        return -1;
    }
    klog("nvme: recovery complete\n");
    return 0;
}

static int nvme_submit_pipe(nvme_sqe_t* sqes, u32 n);
static int nvme_make_rw_cmd(nvme_sqe_t* sqe, u64 lba, uint64_t buf_phys,
        u32 blocks, bool write, u32 slot);

static int nvme_rw(u64 lba, void* buf, u32 count, bool write) {
    if (!_opened || buf == NULL || count == 0 || _block_size == 0 ||
            _bounce_slots == 0)
        return -1;
    u32 chunk = _chunk_bytes ? _chunk_bytes : NVME_CHUNK_MIN;
    u32 max_blocks = chunk / _block_size;
    u32 mdts_pages = _mdts_pages ? _mdts_pages : chunk / NVME_PAGE;
    u32 mdts_blocks = (mdts_pages * NVME_PAGE) / _block_size;
    if (max_blocks > mdts_blocks)
        max_blocks = mdts_blocks;
    if (max_blocks == 0)
        max_blocks = 1;
    u8* p = (u8*)buf;
    u32 done = 0;
    u32 submitted = 0;
    while (done < count) {
        nvme_sqe_t batch[NVME_BOUNCE_SLOTS];
        u32 offs[NVME_BOUNCE_SLOTS];
        u32 lens[NVME_BOUNCE_SLOTS];
        u32 nb = 0;
        u32 batch_blocks = 0;
        u32 rel = 0;
        u64 batch_lba = lba;
        u8* bp = p;
        while (nb < _bounce_slots && done < count) {
            u32 n = count - done;
            if (n > max_blocks)
                n = max_blocks;
            u32 bytes = n * _block_size;
            if (nvme_make_rw_cmd(&batch[nb], batch_lba, _bounce_phys[nb],
                    n, write, nb) != 0)
                return submitted > 0 ? (int32_t)submitted : -1;
            offs[nb] = rel;
            lens[nb] = bytes;
            batch_lba += n;
            rel += bytes;
            batch_blocks += n;
            nb++;
            done += n;
        }
        if (nb == 0)
            break;
        if (write) {
            for (u32 i = 0; i < nb; i++) {
                memcpy(_bounce[i], bp + offs[i], lens[i]);
                sys_cache_op(_bounce[i], lens[i], SYS_CACHE_OP_CLEAN);
            }
        } else {
            /* Drop stale/clean lines so the device fills DRAM, then the
             * CPU copy below fetches fresh lines from the cached window. */
            for (u32 i = 0; i < nb; i++)
                sys_cache_op(_bounce[i], lens[i], SYS_CACHE_OP_CLEAN_INVAL);
        }
        if (nvme_submit_pipe(batch, nb) != 0)
            return submitted > 0 ? (int32_t)submitted : -1;
        if (!write) {
            for (u32 i = 0; i < nb; i++) {
                sys_cache_op(_bounce[i], lens[i], SYS_CACHE_OP_INVAL);
                memcpy(bp + offs[i], _bounce[i], lens[i]);
            }
        }
        lba += batch_blocks;
        p = bp + rel;
        submitted = done;
    }
    return (int32_t)done;
}

int32_t bsp_nvme_read(uint64_t start_lba, void* buf, uint32_t count) {
    pthread_mutex_lock(&_lock);
    if (_failed && nvme_recover() != 0) {
        pthread_mutex_unlock(&_lock);
        return -1;
    }
    int32_t r = nvme_rw(start_lba, buf, count, false);
    pthread_mutex_unlock(&_lock);
    return r;
}
int32_t bsp_nvme_write(uint64_t start_lba, const void* buf, uint32_t count) {
    pthread_mutex_lock(&_lock);
    if (_failed && nvme_recover() != 0) {
        pthread_mutex_unlock(&_lock);
        return -1;
    }
    int32_t r = nvme_rw(start_lba, (void*)buf, count, true);
    pthread_mutex_unlock(&_lock);
    return r;
}
uint64_t bsp_nvme_get_block_count(void) { return _block_count; }
uint32_t bsp_nvme_get_block_size(void) { return _block_size; }
int32_t bsp_nvme_flush(void) {
    pthread_mutex_lock(&_lock);
    if (!_opened) {
        pthread_mutex_unlock(&_lock);
        return -1;
    }
    if (_failed && nvme_recover() != 0) {
        pthread_mutex_unlock(&_lock);
        return -1;
    }
    nvme_sqe_t sqe;
    memset(&sqe, 0, sizeof(sqe));
    sqe.opcode = NVME_NVM_FLUSH;
    sqe.nsid = 1;
    int32_t r = nvme_submit(false, &sqe, NULL) == 0 ? 0 : -1;
    pthread_mutex_unlock(&_lock);
    return r;
}
/* Wait for n IO-queue completions, draining CQ entries in completion order. */
static int nvme_wait_io_cq(u32 n) {
    if (_failed)
        return -1;
    u32 got = 0;
    int err = 0;
    u64 start = kernel_tic_ms(0);
    uint64_t spin_ns0 = 0;
    bool spin_done = (kernel_tic_nsec(&spin_ns0) != 0);
    u32 spins = 0;
    for (;;) {
        while (got < n) {
            __asm__ volatile("dsb sy" ::: "memory");
            nvme_cqe_t* cqe = &_iocq[_iocq_head];
            u16 raw_status = *(volatile u16*)&cqe->status;
            if ((raw_status & NVME_CQE_PHASE) != _iocq_phase)
                break;
            /* Do not let cid/status loads float above the phase check. */
            __asm__ volatile("dmb ishld" ::: "memory");
            u16 st = (raw_status & NVME_CQE_STATUS_MASK) >> 1;
            u16 cid = cqe->cid;
            nwr32(NVMMU_TCB_INVAL, cid);
            for (int k = 0; k < 100; k++) {
                u32 sts = nrd32(NVMMU_TCB_STAT + (cid / 4u) * 4u);
                if (((sts >> ((cid % 4u) * 5u)) & 0xfu) == 0)
                    break;
                usleep(1);
            }
            u32 h = (u32)_iocq_head + 1u;
            if (h >= NVME_IO_DEPTH) {
                h = 0;
                _iocq_phase ^= 1u;
            }
            _iocq_head = (u16)h;
            nvme_ring_cq(false, (u16)h);
            if (st != 0) {
                klog("nvme: pipe cid=%u status=0x%x\n", (unsigned)cid, st);
                err = 1;
            }
            got++;
        }
        if (got >= n) {
            if (err)
                _failed = 1;
            return err ? -1 : 0;
        }
        if (!spin_done) {
            if ((++spins & 0x3fu) == 0) {
                uint64_t now;
                if (kernel_tic_nsec(&now) != 0 ||
                        now - spin_ns0 >= (uint64_t)NVME_POLL_SPIN_US * 1000ULL)
                    spin_done = true;
            }
            if (!spin_done)
                continue;
        }
        nvme_poll_rtkit();
        u32 cc = rd32(NVME_REG_CC);
        if ((cc & NVME_CC_ENABLE) == 0) {
            _last_cc = cc;
            _last_csts = rd32(NVME_REG_CSTS);
            return -1;
        }
        if (kernel_tic_ms(0) - start > NVME_POLL_TIMEOUT_MS) {
            klog("nvme: pipe timeout done=%u/%u CC=0x%08x CSTS=0x%08x\n",
                    (unsigned)got, (unsigned)n, rd32(NVME_REG_CC),
                    rd32(NVME_REG_CSTS));
            _failed = 1;
            return -1;
        }
        usleep(500);
    }
}

/* Submit up to NVME_PIPE_DEPTH IO commands: tags 0..n-1, one doorbell write
 * per tag, then collect all completions. */
static int nvme_submit_pipe(nvme_sqe_t* sqes, u32 n) {
    if (_failed)
        return -1;
    if (n == 0)
        return 0;
    if (n > NVME_PIPE_DEPTH)
        return -1;
    for (u32 i = 0; i < n; i++) {
        nvme_sqe_t* sqe = &sqes[i];
        u32 tag = i;
        sqe->cid = (u16)tag;
        nvmmu_tcb_t* tcb = &_itcb[tag];
        memset(tcb, 0, sizeof(*tcb));
        tcb->command_id = (u8)tag;
        tcb->length = sqe->cdw12;
        tcb->prp1 = sqe->prp1;
        tcb->prp2 = sqe->prp2;
        if (sqe->prp1 == 0)
            tcb->dma_flags = 0;
        else if (sqe->opcode & 1u)
            tcb->dma_flags = 2;
        else
            tcb->dma_flags = 1;
        memcpy(&_iosq[tag], sqe, sizeof(*sqe));
    }
    __asm__ volatile("dsb sy" ::: "memory");
    nvme_poll_rtkit();
    for (u32 i = 0; i < n; i++)
        nvme_ring_sq(false, i);
    nvme_poll_rtkit();
    return nvme_wait_io_cq(n);
}

static u32 nvme_phys_max_blocks(void) {
    if (_block_size == 0)
        return 0;
    u32 mdts_pages = _mdts_pages;
    if (mdts_pages == 0)
        mdts_pages = (_chunk_bytes ? _chunk_bytes / NVME_PAGE :
                NVME_CHUNK_MIN / NVME_PAGE);
    u32 max_blocks = (mdts_pages * NVME_PAGE) / _block_size;
    u32 prp_limit = ((NVME_PRP_ENTRIES + 1u) * NVME_PAGE) / _block_size;
    if (max_blocks == 0 || max_blocks > prp_limit)
        max_blocks = prp_limit;
    if (max_blocks == 0)
        max_blocks = 1;
    if (max_blocks > 65536u)
        max_blocks = 65536u;
    return max_blocks;
}

static int nvme_make_rw_cmd(nvme_sqe_t* sqe, u64 lba, uint64_t buf_phys,
        u32 blocks, bool write, u32 slot) {
    if (blocks == 0 || blocks > 65536u || slot >= NVME_PIPE_DEPTH)
        return -1;
    u32 bytes = blocks * _block_size;
    u32 pages = (bytes + NVME_PAGE - 1u) / NVME_PAGE;
    if (pages == 0 || pages > NVME_PRP_MAX_PAGES)
        return -1;
    u64 prp2 = 0;
    if (pages == 2) {
        prp2 = buf_phys + NVME_PAGE;
    } else if (pages > 2) {
        if ((pages - 1u) > NVME_PRP_ENTRIES)
            return -1;
        u64* list = (u64*)(void*)(_prp_list + (size_t)slot * NVME_PRP_STRIDE);
        for (u32 i = 1; i < pages; i++)
            list[i - 1] = buf_phys + (u64)i * NVME_PAGE;
        prp2 = _prp_list_phys + (u64)slot * NVME_PRP_STRIDE;
    }
    memset(sqe, 0, sizeof(*sqe));
    sqe->opcode = write ? NVME_NVM_WRITE : NVME_NVM_READ;
    sqe->nsid = 1;
    sqe->prp1 = buf_phys;
    sqe->prp2 = prp2;
    sqe->cdw10 = (u32)lba;
    sqe->cdw11 = (u32)(lba >> 32);
    sqe->cdw12 = (blocks - 1u) & 0xffffu;
    return 0;
}

/*
 * Zero-copy block I/O: MPU/DMA directly from/to a caller-provided,
 * physically contiguous buffer.  Caller owns cache-coherency maintenance on
 * cached DMA buffers (see dma.h); the buffer must be 4 KiB aligned for PRP.
 */
static int nvme_rw_phys(u64 lba, uint64_t buf_phys, u32 count, bool write) {
    if (!_opened || buf_phys == 0 || count == 0)
        return -1;
    if ((buf_phys & (NVME_PAGE - 1u)) != 0)
        return -1;
    if (lba > _block_count || (u64)count > _block_count - lba)
        return -1;
    u32 max_blocks = nvme_phys_max_blocks();
    if (max_blocks == 0)
        return -1;
    u32 done = 0;
    u32 submitted = 0;
    while (done < count) {
        nvme_sqe_t batch[NVME_PIPE_DEPTH];
        u32 nb = 0;
        while (nb < NVME_PIPE_DEPTH && done < count) {
            u32 n = count - done;
            if (n > max_blocks)
                n = max_blocks;
            if (nvme_make_rw_cmd(&batch[nb], lba, buf_phys, n, write, nb) != 0)
                return submitted > 0 ? (int32_t)submitted : -1;
            lba += n;
            buf_phys += (u64)n * _block_size;
            done += n;
            nb++;
        }
        if (nb == 0)
            break;
        if (nvme_submit_pipe(batch, nb) != 0)
            return submitted > 0 ? (int32_t)submitted : -1;
        submitted = done;
    }
    return (int32_t)done;
}

int32_t bsp_nvme_read_phys(uint64_t start_lba, void* buf, uint64_t buf_phys,
        uint32_t count) {
    (void)buf;
    pthread_mutex_lock(&_lock);
    if (_failed && nvme_recover() != 0) {
        pthread_mutex_unlock(&_lock);
        return -1;
    }
    int32_t r = nvme_rw_phys(start_lba, buf_phys, count, false);
    pthread_mutex_unlock(&_lock);
    return r;
}
int32_t bsp_nvme_write_phys(uint64_t start_lba, const void* buf,
        uint64_t buf_phys, uint32_t count) {
    (void)buf;
    pthread_mutex_lock(&_lock);
    if (_failed && nvme_recover() != 0) {
        pthread_mutex_unlock(&_lock);
        return -1;
    }
    int32_t r = nvme_rw_phys(start_lba, buf_phys, count, true);
    pthread_mutex_unlock(&_lock);
    return r;
}
int32_t bsp_nvme_read_sg(const bsp_nvme_sg_t* segs, uint32_t nseg) {
    if (!_opened || segs == NULL || nseg == 0 || nseg > 64 || _block_size == 0)
        return -1;
    pthread_mutex_lock(&_lock);
    if (_failed && nvme_recover() != 0) {
        pthread_mutex_unlock(&_lock);
        return -1;
    }
    uint64_t total = 0;
    for (uint32_t i = 0; i < nseg; i++) {
        if (segs[i].bytes == 0 || segs[i].buf_phys == 0 ||
                (segs[i].buf_phys & (NVME_PAGE - 1u)) != 0 ||
                (segs[i].bytes % _block_size) != 0) {
            pthread_mutex_unlock(&_lock);
            return -1;
        }
        uint64_t blocks = segs[i].bytes / _block_size;
        if (blocks > 0xffffffffULL ||
                segs[i].start_lba > _block_count ||
                blocks > _block_count - segs[i].start_lba ||
                total > 0x7fffffffULL - segs[i].bytes) {
            pthread_mutex_unlock(&_lock);
            return -1;
        }
        total += segs[i].bytes;
    }
    u32 max_blocks = nvme_phys_max_blocks();
    if (max_blocks == 0) {
        pthread_mutex_unlock(&_lock);
        return -1;
    }
    uint32_t segi = 0;
    u64 cur_lba = segs[0].start_lba;
    u64 cur_phys = segs[0].buf_phys;
    u64 cur_blocks = segs[0].bytes / _block_size;
    int rc = 0;
    while (segi < nseg) {
        nvme_sqe_t batch[NVME_PIPE_DEPTH];
        u32 nb = 0;
        while (nb < NVME_PIPE_DEPTH && segi < nseg) {
            if (cur_blocks == 0) {
                segi++;
                if (segi < nseg) {
                    cur_lba = segs[segi].start_lba;
                    cur_phys = segs[segi].buf_phys;
                    cur_blocks = segs[segi].bytes / _block_size;
                }
                continue;
            }
            u32 n = cur_blocks > max_blocks ? max_blocks : (u32)cur_blocks;
            if (nvme_make_rw_cmd(&batch[nb], cur_lba, cur_phys, n, false, nb) != 0) {
                rc = -1;
                break;
            }
            cur_lba += n;
            cur_phys += (u64)n * _block_size;
            cur_blocks -= n;
            nb++;
        }
        if (rc != 0)
            break;
        if (nb != 0 && nvme_submit_pipe(batch, nb) != 0) {
            rc = -1;
            break;
        }
    }
    pthread_mutex_unlock(&_lock);
    return rc == 0 ? (int32_t)total : -1;
}
uint32_t bsp_nvme_caps(void) {
    return _opened ? (BSP_NVME_CAP_PHYS | BSP_NVME_CAP_SG) : 0;
}

int bsp_nvme_shutdown(void) {
    pthread_mutex_lock(&_lock);
    if (!_opened) {
        pthread_mutex_unlock(&_lock);
        return 0;
    }
    if (_failed && nvme_recover() != 0) {
        pthread_mutex_unlock(&_lock);
        return -1;
    }
    nvme_sqe_t sqe;
    memset(&sqe, 0, sizeof(sqe));
    sqe.opcode = NVME_NVM_FLUSH;
    sqe.nsid = 1;
    int flush_rc = nvme_submit(false, &sqe, NULL);

    /* CC.SHN = normal shutdown (bits 15:14 = 01); wait CSTS.SHST = complete
     * (bits 9:8 = 10) before disabling the controller. */
    uint32_t cc = rd32(NVME_REG_CC);
    wr32(NVME_REG_CC, (cc & ~(3u << 14)) | (1u << 14));
    int complete = 0;
    for (int i = 0; i < 5000; i++) {
        uint32_t csts = rd32(NVME_REG_CSTS);
        if (((csts >> 8) & 3u) == 2u) {
            complete = 1;
            break;
        }
        nvme_poll_rtkit();
        usleep(1000);
    }
    cc = rd32(NVME_REG_CC);
    wr32(NVME_REG_CC, cc & ~(NVME_CC_ENABLE | (3u << 14)));
    int disabled = nvme_wait_ready(0, 5000) == 0;
    _last_csts = rd32(NVME_REG_CSTS);
    _last_cc = rd32(NVME_REG_CC);
    _opened = 0;
    klog("nvme: shutdown flush=%d shst=%d disabled=%d CSTS=0x%08x CC=0x%08x\n",
            flush_rc, complete, disabled, _last_csts, _last_cc);
    pthread_mutex_unlock(&_lock);
    return (flush_rc == 0 && disabled) ? 0 : -1;
}
