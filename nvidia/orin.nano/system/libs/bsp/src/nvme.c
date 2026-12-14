/*
 * User-space NVMe driver for the Jetson Orin Nano M.2 Key-M slot (PCIe C4).
 *
 * This machine has no PCI bus service, so the driver owns the root complex:
 * orin_nvme_scan() cold-owns C4 through BPMP, trains the link, assigns BAR0
 * and enables memory space + bus master, and nvme_open() then drives polled
 * admin + I/O queue pairs against the mapped BAR.
 *
 * All queue/doorbell/PRP memory comes from the sys_dma pool, which
 * arch_dma_range() caps below 4GB, so the controller addresses it with
 * 32-bit PRPs and no cache maintenance is needed around doorbells or
 * completions.  The read arena prefers the cacheable pool so the copy-out
 * is an ordinary memcpy instead of a non-cacheable read stream.
 */
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <stdlib.h>

#include <ewoksys/mmio.h>
#include <ewoksys/dma.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/klog.h>
#include <ewoksys/sys.h>
#include <ewoksys/syscall.h>
#include <bsp/nvme.h>

int nvme_read_stream_ext(uint64_t lba, void* dst, uint64_t dst_phys,
		uint64_t bytes, uint32_t chunk, uint32_t depth, bool copy_out);
int nvme_write_stream(uint64_t lba, const void* src, uint64_t bytes,
		uint32_t chunk, uint32_t depth);

#include <bsp/bsp_pcie.h>
#include <orin_net.h>

#define nvme_dmb() __asm__ volatile("dmb sy" ::: "memory")

/* The BAR is mapped into the calling process, whose sbrk heap grows from 0
 * up to the loader window and can therefore cover any user-half address.  A
 * 2 GiB malloc reaches 0x54800000 and silently replaced the doorbell
 * registers with heap RAM, so the drive never saw a submission and every
 * read timed out.  Keep the BAR above the user half, next to the kernel's
 * own device windows. */
#define NVME_BAR_VA()       0x5400000000ULL
#define NVME_BAR_MAP_SIZE  0x4000u

/* ------------------------------------------------------------------ */
/*  NVMe register / command definitions                                */
/* ------------------------------------------------------------------ */

#define NVME_REG_CAP      0x0000
#define NVME_REG_VS       0x0008
#define NVME_REG_INTMS    0x000c
#define NVME_REG_INTMC    0x0010
#define NVME_REG_CC       0x0014
#define NVME_REG_CSTS     0x001c
#define NVME_REG_AQA      0x0024
#define NVME_REG_ASQ      0x0028
#define NVME_REG_ACQ      0x0030

#define NVME_CAP_MQES_SHIFT  0
#define NVME_CAP_CQR_SHIFT   16
#define NVME_CAP_TO_SHIFT    24
#define NVME_CAP_DSTRD_SHIFT 32
#define NVME_CAP_MPSMIN_SHIFT 48
#define NVME_CAP_MPSMAX_SHIFT 52

#define NVME_CC_EN        (1u << 0)
#define NVME_CC_CSS_SHIFT 4
#define NVME_CC_MPS_SHIFT 7
#define NVME_CC_AMS_SHIFT 11
#define NVME_CC_SHN_SHIFT 14
#define NVME_CC_IOSQES_SHIFT 16
#define NVME_CC_IOCQES_SHIFT 20

#define NVME_CSTS_RDY     (1u << 0)
#define NVME_CSTS_CFS     (1u << 1)
#define NVME_CSTS_SHST_SHIFT 2

#define NVME_ADMIN_SQID   0
#define NVME_ADMIN_CQID   0
#define NVME_IO_SQID      1
#define NVME_IO_CQID      1

#define NVME_ADMIN_DELETE_SQ    0x00
#define NVME_ADMIN_CREATE_SQ    0x01
#define NVME_ADMIN_GET_LOG      0x02
#define NVME_ADMIN_DELETE_CQ    0x04
#define NVME_ADMIN_CREATE_CQ    0x05
#define NVME_ADMIN_IDENTIFY     0x06
#define NVME_ADMIN_ABORT        0x08
#define NVME_ADMIN_SET_FEATURES 0x09
#define NVME_ADMIN_GET_FEATURES 0x0a

#define NVME_NVM_FLUSH  0x00
#define NVME_NVM_WRITE  0x01
#define NVME_NVM_READ   0x02

#define NVME_IDENTIFY_NS   0x00
#define NVME_IDENTIFY_CTRL 0x01
#define NVME_IDENTIFY_NSLIST 0x02

#define NVME_FEAT_POWER_MGMT 0x02
#define NVME_FEAT_NUM_QUEUES 0x07
#define NVME_FEAT_APST       0x0c
#define NVME_FEAT_HMB        0x0d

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

#define NVME_CQE_PHASE  (1u << 0)
#define NVME_CQE_STATUS_MASK 0xfffeu

/* ------------------------------------------------------------------ */
/*  Controller state                                                   */
/* ------------------------------------------------------------------ */

#define NVME_CTRL_SIZE   0x8000u   /* queues + identify scratch           */
#define NVME_PRP_SIZE    (NVME_IO_QSIZE * 0x1000u)
#define NVME_DATA_SIZE   (NVME_IO_QSIZE * NVME_MAX_XFER)

/* Reads at least this large are pipelined; smaller ones keep the single
 * command path, where the extra submission work does not pay for itself. */
#define NVME_STREAM_MIN_BYTES (1024u * 1024u)
/* BATCHES*depth commands are outstanding at once; an SQ of size N must keep
 * one slot free (max N-1 in flight), or a stalled controller sees tail==head
 * as an empty queue and never fetches the rest.  4*15=60 <= 63. */
#define NVME_STREAM_DEPTH     15u
/* Arena slots kept in flight.  Two leaves the drive idle for the copy-out of
 * the batch that was just reaped (measured: 2.5% below the raw rate); four
 * gives it a full batch of slack.  Each slot needs one PRP list page per
 * command, so depth is capped by NVME_PRP_SIZE. */
#define NVME_STREAM_BATCHES   4u

/* Write pipeline: same slot structure as reads, but a slot is filled by
 * memcpy from the caller before its batch is submitted (the device reads
 * the arena).  Four slots of depth*chunk keep the drive busy across the
 * memcpy of the next batch. */
#define NVME_WRITE_BATCHES    4u
#define NVME_WRITE_DEPTH      4u
#define NVME_WDATA_SIZE       (NVME_WRITE_BATCHES * NVME_WRITE_DEPTH * NVME_MAX_XFER)

static struct {
	bool     opened;
	ewokos_addr_t bar;
	uint64_t bar_phys;
	uint32_t dstrd;
	uint32_t mqes;

	uint8_t* ctrl;
	uint64_t ctrl_phys;
	uint8_t* prp;
	uint64_t prp_phys;
	uint8_t* data;
	uint64_t data_phys;
	bool     data_cached;
	uint8_t* wdata;
	uint64_t wdata_phys;

	uint8_t* hmb;             /* host memory buffer for the drive's FTL */
	uint64_t hmb_phys;
	uint32_t hmb_pages;       /* size in CC.MPS (4K) pages, 0 = no HMB */

	nvme_sqe_t* asq;
	nvme_cqe_t* acq;
	nvme_sqe_t* iosq;
	nvme_cqe_t* iocq;

	uint16_t asq_tail;
	uint16_t acq_head;
	uint8_t  acq_phase;
	uint16_t iosq_tail;
	uint16_t iocq_head;
	uint8_t  iocq_phase;
	uint16_t cid;
	uint32_t link_speed;      /* negotiated PCIe speed of the slot */
	uint32_t link_width;      /* negotiated PCIe width of the slot */
	uint32_t slot_seen[NVME_STREAM_BATCHES]; /* completions per arena slot */
} _c;

static nvme_info_t _info;
static int _last_init_stage;
static uint32_t _last_cc;
static uint32_t _last_csts;

enum {
	NVME_INIT_STAGE_NONE = 0,
	NVME_INIT_STAGE_BAR = 1,
	NVME_INIT_STAGE_CAP = 2,
	NVME_INIT_STAGE_DMA = 3,
	NVME_INIT_STAGE_CONTROLLER = 4,
	NVME_INIT_STAGE_IDENTIFY_CONTROLLER = 5,
	NVME_INIT_STAGE_IDENTIFY_NAMESPACE = 6,
	NVME_INIT_STAGE_IO_QUEUES = 7,
};

/* ------------------------------------------------------------------ */
/*  MMIO helpers                                                       */
/* ------------------------------------------------------------------ */

static inline uint32_t nvme_rd32(uint32_t off) {
	return get32((ewokos_addr_t)_c.bar + off);
}
static inline void nvme_wr32(uint32_t off, uint32_t v) {
	put32((ewokos_addr_t)_c.bar + off, v);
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

static int nvme_dma_range_ok(const char *name, uint8_t *va,
		uint64_t pa, uint32_t size) {
	uint64_t end;
	if (!va || !pa || !size || (pa & 0xfffu) != 0 ||
			(pa >> 32) != 0 || pa + size < pa || pa + size > 0x100000000ULL) {
		klog("nvme: invalid DMA %s va=%p pa=0x%llx size=0x%x\n", name,
			va, (unsigned long long)pa, size);
		return -1;
	}
	end = pa + size;
	klog("nvme: DMA %s va=%p pa=0x%llx..0x%llx\n", name, va,
		(unsigned long long)pa, (unsigned long long)(end - 1));
	return 0;
}

static int nvme_wr32_verify(uint32_t off, uint32_t value, const char *name) {
	uint32_t actual;
	nvme_wr32(off, value);
	nvme_dmb();
	actual = nvme_rd32(off);
	if (actual != value) {
		klog("nvme: %s write/readback mismatch want=0x%08x got=0x%08x\n",
			name, value, actual);
		return -1;
	}
	return 0;
}

static int nvme_wr64_verify(uint32_t off, uint64_t value, const char *name) {
	uint64_t actual;
	nvme_wr64(off, value);
	nvme_dmb();
	actual = nvme_rd64(off);
	if (actual != value) {
		klog("nvme: %s write/readback mismatch want=0x%llx got=0x%llx\n",
			name, (unsigned long long)value, (unsigned long long)actual);
		return -1;
	}
	return 0;
}

static void nvme_sq_doorbell(uint16_t sqid, uint16_t tail) {
	uint32_t stride = 4u << _c.dstrd;
	put32((ewokos_addr_t)_c.bar + 0x1000u + (2u * sqid * stride), tail);
}

static void nvme_cq_doorbell(uint16_t cqid, uint16_t head) {
	uint32_t stride = 4u << _c.dstrd;
	put32((ewokos_addr_t)_c.bar + 0x1000u + ((2u * cqid + 1u) * stride), head);
}

/* PCIe C4 is owned by this driver: bsp_pcie_cold_own() powers the root
 * complex through BPMP and trains the link, then bsp_pcie_find_class()
 * walks config space, assigns BAR0 inside the controller's MMIO window and
 * enables memory space + bus master.  Orin has no separate bus service. */
int orin_nvme_scan(nvme_pci_dev_t* out, int max) {
	orin_pcie_dev_t devs[8];
	/* Stays 0 when every slot fails cold-own, so the loop below never
	 * reads an unassigned value. */
	int n = 0, found = 0;

	/* The p3768 carrier has two M.2 Key-M slots: C4 (x4, p2u_hsio_4..7) and
	 * C7 (x2, p2u_gbe_0..1).  Which one holds a drive is a property of the
	 * board, so try both rather than assuming. */
	static const int slots[] = { ORIN_PCIE_CTL_C4, ORIN_PCIE_CTL_C7 };
	static const char* const names[] = { "C4", "C7" };

	if (!out || max <= 0)
		return -1;

	for (unsigned si = 0; si < 2; si++) {
		if (bsp_pcie_cold_own(slots[si]) != 0) {
			klog("nvme: PCIe %s cold-own failed\n", names[si]);
			continue;
		}
		/* Reports the root port's LNKCAP (max speed/width), LNKSTA (what
		 * was actually negotiated) and LNKCTL2 (the target speed our cap
		 * wrote).  Without this there is no way to tell from the boot log
		 * whether the cap took effect or what the silicon offered. */
		bsp_pcie_link_info();
		n = bsp_pcie_find_class(slots[si], 0x010802u, devs, 8);
		if (n > 0) {
			klog("nvme: found %d NVMe function(s) on PCIe %s\n",
					n, names[si]);
			break;
		}
		klog("nvme: no NVMe function on PCIe %s (scan=%d)\n",
				names[si], n);
	}
	if (n <= 0)
		return n < 0 ? n : 0;
	for (int i = 0; i < n && found < max; i++) {
		nvme_pci_dev_t* dst = &out[found++];
		memset(dst, 0, sizeof(*dst));
		dst->bus = devs[i].bus;
		dst->dev = devs[i].dev;
		dst->fn = devs[i].func;
		dst->vid = devs[i].vendor_id;
		dst->did = devs[i].device_id;
		dst->class_code = devs[i].class_code;
		dst->bar0_bus = devs[i].bar0_pci;
		dst->bar0_phys = devs[i].bar0_phys;
		dst->bar0_size = devs[i].bar0_size;
		dst->bar0_64bit = devs[i].bar0_64bit;
		dst->command = devs[i].command;
		dst->link_speed = devs[i].link_speed;
		dst->link_width = devs[i].link_width;
	}
	return found;
}

/* ------------------------------------------------------------------ */
/*  Queue helpers                                                      */
/* ------------------------------------------------------------------ */

static int nvme_wait_ready(bool expected, uint32_t timeout_ms) {
	uint32_t cap_to = (uint32_t)((nvme_rd64(NVME_REG_CAP) >>
			NVME_CAP_TO_SHIFT) & 0xffu);
	uint32_t to = timeout_ms ? timeout_ms : (cap_to ? cap_to * 500u : 60000u);

	for (uint32_t ms = 0; ms < to; ms++) {
		uint32_t csts = nvme_rd32(NVME_REG_CSTS);
		if (!!(csts & NVME_CSTS_RDY) == expected)
			return 0;
		if (csts & NVME_CSTS_CFS)
			return -1;
		usleep(1000);
	}
	return -1;
}

static void nvme_log_state(const char *where) {
	klog("nvme: %s CAP=0x%llx CC=0x%08x CSTS=0x%08x "
			"AQA=0x%08x ASQ=0x%llx ACQ=0x%llx\n", where,
			(unsigned long long)nvme_rd64(NVME_REG_CAP),
			nvme_rd32(NVME_REG_CC), nvme_rd32(NVME_REG_CSTS),
			nvme_rd32(NVME_REG_AQA),
			(unsigned long long)nvme_rd64(NVME_REG_ASQ),
			(unsigned long long)nvme_rd64(NVME_REG_ACQ));
}

/* Bisect of 98080875 ("8gen3 vfs deadlock bug fixed"), device-verified:
 *   Part A: stale-CQE cid discard in nvme_submit.  r21 (A only) booted
 *           SLOW while r20 (neither part) booted FAST => A is the
 *           boot-slowing half.  Gated off; the legacy fast path is kept
 *           byte-for-byte (result captured before the head advance).
 *   Part B: timeout-triggered controller reset (nvme_recover).  Kept on:
 *           the reset discards all in-flight commands and zeroes both
 *           queue pairs, so no stale CQE can survive a timeout -- the
 *           cid discard is redundant on the post-reset path, and the
 *           reset is what stops a media stall from phase-desyncing every
 *           later I/O into a minutes-long freeze under the fs lock.
 * Flip NVME_STALE_CQE_DISCARD to 1 only to re-test part A. */
#define NVME_STALE_CQE_DISCARD  0
#define NVME_RECOVER_ON_TIMEOUT 1

#if NVME_RECOVER_ON_TIMEOUT
static void nvme_recover(const char* why);
#endif

static int nvme_submit(nvme_sqe_t* sq, uint16_t* tail, nvme_cqe_t* cq,
		uint16_t* head, uint8_t* phase, uint16_t qid, uint16_t qsize,
		uint32_t timeout_ms, uint32_t* result) {
	uint16_t t = *tail;
	uint16_t cid = sq[t].cid;
	uint8_t opcode = sq[t].opcode;
	uint64_t start = kernel_tic_ms(0);

	t++;
	if (t >= qsize)
		t = 0;
	nvme_dmb();
	nvme_sq_doorbell(qid, t);
	*tail = t;

	/* Busy-poll: a completion for a 128 KB read arrives in tens of
	 * microseconds; sleeping even 1 ms would cap throughput at a few
	 * hundred MB/s.  Only check the wall clock every 1M spins. */
	for (uint32_t spins = 0; ; spins++) {
		nvme_cqe_t* rsp = &cq[*head];
		if ((rsp->status & NVME_CQE_PHASE) == *phase) {
			uint16_t status = (rsp->status & NVME_CQE_STATUS_MASK) >> 1;
#if !NVME_STALE_CQE_DISCARD
			/* legacy fast path: capture the result before the head
			 * advance hands the slot back to the controller */
			if (result != NULL)
				*result = (uint32_t)rsp->result;
#endif
			uint16_t h = (uint16_t)(*head + 1);
			if (h >= qsize) {
				h = 0;
				*phase ^= 1;
			}
			*head = h;
			nvme_dmb();
			nvme_cq_doorbell(qid, h);
#if NVME_STALE_CQE_DISCARD
			/* A CQE for a different cid is a stale completion of an
			 * earlier (timed-out) command: consume it, but never
			 * report it as this command's result. */
			if (rsp->cid != cid) {
				klog("nvme: stale cqe cid=%u (want %u), discarded\n",
						rsp->cid, cid);
				continue;
			}
			if (result != NULL)
				*result = (uint32_t)rsp->result;
#endif
			if (status != 0) {
				klog("nvme: cmd 0x%02x cid=%u status=0x%04x\n",
						opcode, cid, status);
				return -1;
			}
			return 0;
		}
		if ((spins & 0xfffffu) == 0 &&
				kernel_tic_ms(0) - start > timeout_ms) {
			klog("nvme: cmd 0x%02x cid=%u timeout CSTS=0x%08x "
					"sq_tail=%u\n", opcode, cid,
					nvme_rd32(NVME_REG_CSTS), *tail);
#if NVME_RECOVER_ON_TIMEOUT
			nvme_recover("io timeout");
#endif
			return -1;
		}
	}
}

static int nvme_admin(nvme_sqe_t* sqe) {
	memcpy(&_c.asq[_c.asq_tail], sqe, sizeof(*sqe));
	return nvme_submit(_c.asq, &_c.asq_tail, _c.acq, &_c.acq_head,
			&_c.acq_phase, NVME_ADMIN_SQID, NVME_ADMIN_QSIZE, 5000, NULL);
}

/* Admin command that captures the completion's cdw0 (Get Features). */
static int nvme_admin_result(nvme_sqe_t* sqe, uint32_t* result) {
	memcpy(&_c.asq[_c.asq_tail], sqe, sizeof(*sqe));
	return nvme_submit(_c.asq, &_c.asq_tail, _c.acq, &_c.acq_head,
			&_c.acq_phase, NVME_ADMIN_SQID, NVME_ADMIN_QSIZE, 5000, result);
}

static int nvme_admin_identify(uint32_t nsid, uint32_t cns, void* out,
		uint32_t len) {
	uint8_t* buf = _c.ctrl + 0x4000;   /* identify scratch (4K aligned) */
	uint64_t phy = _c.ctrl_phys + 0x4000;

	memset(buf, 0, 4096);
	nvme_sqe_t sqe;
	memset(&sqe, 0, sizeof(sqe));
	sqe.opcode = NVME_ADMIN_IDENTIFY;
	sqe.cid = _c.cid++;
	sqe.nsid = nsid;
	sqe.prp1 = phy;
	sqe.cdw10 = cns;
	if (nvme_admin(&sqe) != 0)
		return -1;
	memcpy(out, buf, len);
	return 0;
}

/* ------------------------------------------------------------------ */
/*  Power state control                                                */
/* ------------------------------------------------------------------ */

/* Identify-controller fields and power state descriptors (NVMe base
 * spec, identify controller data structure). */
#define NVME_ID_NPSS   263        /* number of power states - 1 */
#define NVME_ID_APSTA  265        /* bit0: APST supported */
#define NVME_ID_PSD    2048       /* 32-byte descriptor per state */
#define NVME_PSD_MPS   (1u << 0)  /* max power in 0.1 mW units */
#define NVME_PSD_NOPS  (1u << 1)  /* non-operational state */

/* Round-trip (entry+exit) latency budget for the commanded sleep state,
 * the value Linux applies by default
 * (nvme_core.default_ps_max_latency_us=100000): a slower exit would
 * stall the polled rootfs I/O path noticeably on the first access after
 * a sleep command. */
#define NVME_SLEEP_MAX_LAT_US     100000u

/* Power policy outcome, retained for the sdfsd `apst` dev.cmd query.
 * nvme_power_init() runs before vfsd/logd exist, so its slog lines are
 * never observable on a board without a kernel console (TW220); the query
 * is the verification path. */
#define APST_NONE        0   /* nvme_open has not run yet */
#define APST_DISABLED    1   /* Set Features (APSTE=0) accepted */
#define APST_UNSUPPORTED 2   /* controller APSTA bit clear */
#define APST_SET_FAILED  3   /* Set Features command failed */
static struct {
	int      apst;          /* APST_* outcome of the boot-time disable */
	uint32_t feat;          /* Get Features cdw0 readback */
	bool     verified;      /* readback succeeded with APSTE clear */
	int      sleep_ps;      /* commanded sleep state, -1 if none fits */
	uint32_t lat_us, power_mw;
	bool     asleep;        /* commanded into sleep_ps, not woken yet */
} _pm;

static uint16_t nvme_id_le16(const uint8_t* p) {
	return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t nvme_id_le32(const uint8_t* p) {
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
			((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* The disk never changes power state on its own.  It stays in PS0 until
 * an explicit sleep command (nvme_sleep, sent by powerd through the sdfsd
 * dev.cmd hook) and returns to PS0 on the wake command or on the first
 * I/O after it, so an idle period never puts a power-state exit in front
 * of an ordinary rootfs access.  The APST feature default is vendor
 * specific and some drives ship with it enabled, so it is switched off
 * explicitly and read back instead of merely being left unprogrammed.
 * The sleep target is the deepest non-operational state whose round trip
 * fits NVME_SLEEP_MAX_LAT_US. */
static void nvme_power_init(const uint8_t* id) {
	memset(&_pm, 0, sizeof(_pm));
	_pm.sleep_ps = -1;

	uint8_t npss = id[NVME_ID_NPSS];
	if (npss > 31)
		npss = 31;

	/* Descriptors are ordered by decreasing power, so the last match is
	 * the deepest state inside the budget. */
	for (int ps = 1; ps <= (int)npss; ps++) {
		const uint8_t* psd = id + NVME_ID_PSD + ps * 32;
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
		_pm.power_mw = (psd[3] & NVME_PSD_MPS) ? mp / 10u : mp * 10u;
	}
	if (_pm.sleep_ps < 0)
		klog("nvme: no sleep state within %u us latency budget\n",
				(unsigned)NVME_SLEEP_MAX_LAT_US);

	if (!(id[NVME_ID_APSTA] & 1u)) {
		_pm.apst = APST_UNSUPPORTED;
		klog("nvme: apst unsupported, disk stays in PS0\n");
		return;
	}

	/* APSTE=0 with an all-zero transition table (32 64-bit entries, no
	 * state has a target).  Reuse the 4K identify scratch - the
	 * controller identify is already copied out and the next identify
	 * re-zeroes it. */
	uint8_t* buf = _c.ctrl + 0x4000;
	memset(buf, 0, 4096);

	nvme_sqe_t sqe;
	memset(&sqe, 0, sizeof(sqe));
	sqe.opcode = NVME_ADMIN_SET_FEATURES;
	sqe.cid = _c.cid++;
	sqe.cdw10 = NVME_FEAT_APST;
	sqe.cdw11 = 0;                  /* APSTE: disable */
	/* The APST table pointer is only defined when APSTE is set.  Handing a
	 * buffer to a controller that is being told to ignore the table makes
	 * some firmware (SM2263XT) never complete the command. */
	sqe.prp1 = 0;
	_pm.apst = nvme_admin(&sqe) == 0 ? APST_DISABLED : APST_SET_FAILED;

	/* Read the feature back (Get Features cdw0 bit0 = APSTE) so the report
	 * says what the controller is actually doing, also when the disable
	 * was refused.  Same 4K scratch; the namespace identify that follows
	 * re-zeroes it. */
	memset(&sqe, 0, sizeof(sqe));
	sqe.opcode = NVME_ADMIN_GET_FEATURES;
	sqe.cid = _c.cid++;
	sqe.prp1 = _c.ctrl_phys + 0x4000;
	sqe.cdw10 = NVME_FEAT_APST;
	uint32_t feat = 0;
	if (nvme_admin_result(&sqe, &feat) == 0) {
		_pm.feat = feat;
		_pm.verified = (feat & 1u) == 0;
	}
	klog("nvme: apst %s readback=0x%08x, sleep state PS%d %umW lat=%uus\n",
			_pm.apst == APST_DISABLED ? "disabled" : "disable failed",
			(unsigned)feat, _pm.sleep_ps, (unsigned)_pm.power_mw,
			(unsigned)_pm.lat_us);
}

/* Set Features / Power Management: move the controller to power state ps. */
static int nvme_set_power_state(int ps) {
	nvme_sqe_t sqe;
	memset(&sqe, 0, sizeof(sqe));
	sqe.opcode = NVME_ADMIN_SET_FEATURES;
	sqe.cid = _c.cid++;
	sqe.cdw10 = NVME_FEAT_POWER_MGMT;
	sqe.cdw11 = (uint32_t)ps & 0x1fu;
	return nvme_admin(&sqe);
}

int nvme_sleep(void) {
	if (!_c.opened || _pm.sleep_ps < 0)
		return -1;
	if (_pm.asleep)
		return 0;
	if (nvme_set_power_state(_pm.sleep_ps) != 0) {
		klog("nvme: sleep to PS%d failed\n", _pm.sleep_ps);
		return -1;
	}
	_pm.asleep = true;
	return 0;
}

/* Also called by every I/O entry point, so a request that arrives while
 * the disk is commanded asleep finds it in PS0 and it stays there until
 * the next sleep command.  The flag is dropped even when the command
 * fails: the controller leaves a non-operational state by itself once an
 * I/O command is submitted, and a retry per request would only stack
 * admin timeouts in front of it. */
int nvme_wake(void) {
	if (!_c.opened)
		return -1;
	if (!_pm.asleep)
		return 0;
	_pm.asleep = false;
	if (nvme_set_power_state(0) != 0) {
		klog("nvme: wake to PS0 failed\n");
		return -1;
	}
	return 0;
}

/* Format the retained power policy outcome and current state into buf. */
void nvme_power_report(char* buf, size_t n) {
	int len;

	switch (_pm.apst) {
	case APST_DISABLED:
	case APST_SET_FAILED:
		len = snprintf(buf, n, "apst: %s readback=0x%08x %s, ",
				_pm.apst == APST_DISABLED ? "disabled" : "disable failed",
				(unsigned)_pm.feat,
				_pm.verified ? "verified" : "unverified");
		break;
	case APST_UNSUPPORTED:
		len = snprintf(buf, n, "apst: unsupported, ");
		break;
	default:
		snprintf(buf, n, "apst: not initialized\n");
		return;
	}
	if (len < 0 || (size_t)len >= n)
		return;
	if (_pm.sleep_ps < 0)
		snprintf(buf + len, n - (size_t)len,
				"sleep: no state within %u us latency budget\n",
				(unsigned)NVME_SLEEP_MAX_LAT_US);
	else
		snprintf(buf + len, n - (size_t)len,
				"sleep: PS%d %umW lat=%uus on command only, disk %s\n",
				_pm.sleep_ps, (unsigned)_pm.power_mw,
				(unsigned)_pm.lat_us, _pm.asleep ? "asleep" : "awake");
}

/* ------------------------------------------------------------------ */
/*  Host Memory Buffer                                                 */
/* ------------------------------------------------------------------ */

/* DRAM-less controllers (SM2508 on the GM9000) keep their FTL mapping table
 * in host RAM when HMB is offered; without it every table miss hits NAND and
 * sustained writes collapse into multi-second GC stalls.  Identify fields:
 * HMPRE/HMMIN in 4K-page units, HMBDES = max descriptor entries. */
#define NVME_ID_HMPRE   272
#define NVME_ID_HMMIN   276
#define NVME_ID_HMMIND  332
#define NVME_ID_HMBDES  336
#define NVME_HMB_CAP    (64u * 1024u * 1024u)
/* Descriptor list lives in the ctrl region past the identify scratch. */
#define NVME_HMB_DESC_OFF 0x5000u

/* Set Features HMB: hand the descriptor list to the controller.  Called at
 * open and again after every controller reset (CC.EN=0 drops the feature). */
static int nvme_hmb_enable(void) {
	if (_c.hmb_pages == 0)
		return 0;
	nvme_sqe_t sqe;
	memset(&sqe, 0, sizeof(sqe));
	sqe.opcode = NVME_ADMIN_SET_FEATURES;
	sqe.cid = _c.cid++;
	sqe.cdw10 = NVME_FEAT_HMB;
	sqe.cdw11 = 1u;                     /* EHM: enable */
	sqe.cdw12 = _c.hmb_pages;           /* HSIZE in memory pages */
	uint64_t desc = _c.ctrl_phys + NVME_HMB_DESC_OFF;
	sqe.cdw13 = (uint32_t)desc;         /* HMDLAL */
	sqe.cdw14 = (uint32_t)(desc >> 32); /* HMDLAU */
	sqe.cdw15 = 1u;                     /* HMDLEC: one descriptor */
	return nvme_admin(&sqe);
}

static void nvme_hmb_init(const uint8_t* id) {
	uint32_t hmpre = nvme_id_le32(id + NVME_ID_HMPRE);
	uint32_t hmmin = nvme_id_le32(id + NVME_ID_HMMIN);
	uint32_t hmmind = nvme_id_le32(id + NVME_ID_HMMIND);
	uint16_t hmbdes = nvme_id_le16(id + NVME_ID_HMBDES);

	klog("nvme: hmb hmpre=%u hmmin=%u hmmind=%u hmbdes=%u (4K pages)\n",
			hmpre, hmmin, hmmind, hmbdes);
	if (hmmin == 0 && hmpre == 0) {
		klog("nvme: hmb not requested by controller\n");
		return;
	}
	if (hmbdes == 0) {
		klog("nvme: hmb requested but no descriptor entries\n");
		return;
	}
	uint32_t pages = hmpre ? hmpre : hmmin;
	if (pages > NVME_HMB_CAP / 4096u)
		pages = NVME_HMB_CAP / 4096u;
	if (pages < hmmin) {
		klog("nvme: hmpre %u pages below hmmin %u, skipping hmb\n",
				pages, hmmin);
		return;
	}
	_c.hmb = (uint8_t*)dma_alloc(pages * 4096u);
	if (_c.hmb == NULL) {
		klog("nvme: hmb alloc %u pages failed\n", pages);
		return;
	}
	_c.hmb_phys = dma_phy_addr((ewokos_addr_t)_c.hmb);
	_c.hmb_pages = pages;
	if ((_c.hmb_phys >> 32) != 0 || (_c.hmb_phys & 0xfffu) != 0) {
		klog("nvme: hmb phys 0x%llx not 32-bit page aligned\n",
				(unsigned long long)_c.hmb_phys);
		_c.hmb_pages = 0;
		return;
	}

	/* One descriptor covering the whole contiguous buffer. */
	uint8_t* d = _c.ctrl + NVME_HMB_DESC_OFF;
	memset(d, 0, 16);
	uint64_t badd = _c.hmb_phys;
	uint32_t bsize = pages;
	for (int i = 0; i < 8; i++)
		d[i] = (uint8_t)(badd >> (8 * i));
	for (int i = 0; i < 4; i++)
		d[8 + i] = (uint8_t)(bsize >> (8 * i));
	nvme_dmb();

	if (nvme_hmb_enable() != 0) {
		klog("nvme: hmb enable failed (%u pages)\n", pages);
		_c.hmb_pages = 0;
		return;
	}
	klog("nvme: hmb enabled %u MiB (hmpre=%u hmmin=%u pages) at 0x%llx\n",
			pages / 256u, hmpre, hmmin, (unsigned long long)_c.hmb_phys);
}

/* ------------------------------------------------------------------ */
/*  Controller init                                                    */
/* ------------------------------------------------------------------ */

static int nvme_controller_init(void) {
	uint64_t cap = nvme_rd64(NVME_REG_CAP);
	_c.dstrd = (uint32_t)((cap >> NVME_CAP_DSTRD_SHIFT) & 0xfu);
	_c.mqes = (uint32_t)((cap >> NVME_CAP_MQES_SHIFT) & 0xffffu);
	uint32_t mpsmin = (uint32_t)((cap >> NVME_CAP_MPSMIN_SHIFT) & 0xfu);
	uint32_t mpsmax = (uint32_t)((cap >> NVME_CAP_MPSMAX_SHIFT) & 0xfu);
	uint32_t mps = 0;
	if (mps < mpsmin)
		mps = mpsmin;
	if (mps > mpsmax)
		mps = mpsmax;
	klog("nvme: caps mqes=%u dstrd=%u mps=%u..%u to=%u nssrs=%u\n",
			_c.mqes, _c.dstrd, mpsmin, mpsmax,
			(unsigned)((cap >> NVME_CAP_TO_SHIFT) & 0xffu),
			(unsigned)((cap >> 36) & 1u));
	if (_c.dstrd > 7 || _c.mqes + 1u < NVME_ADMIN_QSIZE) {
		klog("nvme: invalid queue capability dstrd=%u mqes=%u\n",
				_c.dstrd, _c.mqes);
		return -1;
	}
	if (mpsmin > mpsmax || mps != 0) {
		/* 16K kernel pages + controller minimum > 4K: our PRP page size
		 * assumption would need to follow; reject for now instead of
		 * corrupting memory. */
		klog("nvme: unsupported MPS %u\n", mps);
		return -1;
	}

	uint32_t csts = nvme_rd32(NVME_REG_CSTS);
	uint32_t cc0 = nvme_rd32(NVME_REG_CC);
	klog("nvme: initial CC=0x%08x CSTS=0x%08x\n", cc0, csts);
	if (csts & NVME_CSTS_CFS) {
		klog("nvme: controller fatal status before enable, resetting\n");
		if ((cap >> 36) & 1u) {
			nvme_wr32(0x20, 0x4e564d65u);
			nvme_dmb();
			usleep(100000);
		}
		csts = nvme_rd32(NVME_REG_CSTS);
		cc0 = nvme_rd32(NVME_REG_CC);
		klog("nvme: post-fatal-reset CC=0x%08x CSTS=0x%08x\n", cc0, csts);
		if (csts & NVME_CSTS_CFS)
			return -1;
	}
	if (csts & NVME_CSTS_RDY) {
		nvme_wr32(NVME_REG_CC, cc0 & ~NVME_CC_EN);
		nvme_dmb();
		if (nvme_wait_ready(false, 10000) != 0) {
			klog("nvme: disable did not clear RDY, NSSR reset\n");
			/* CAP.NSSRS (bit 36): NVM subsystem reset via NSSR
			 * register (0x20) magic 0x4e564d65. */
			if ((cap >> 36) & 1u) {
				nvme_wr32(0x20, 0x4e564d65u);
				nvme_dmb();
				usleep(100000);
				klog("nvme: after NSSR CSTS=0x%08x\n",
						nvme_rd32(NVME_REG_CSTS));
			}
			if (nvme_wait_ready(false, 5000) != 0) {
				klog("nvme: controller stuck enabled\n");
				return -1;
			}
		}
		klog("nvme: disabled, CSTS=0x%08x\n",
				nvme_rd32(NVME_REG_CSTS));
	}
	/* Do not issue NSSR here.  On the TW220 WDC SN520, CAP.NSSRS is set,
	 * but writing NSSR after the firmware handoff makes the PCIe BAR read back
	 * as 0xffffffff and loses the controller MMIO window.  The preceding
	 * CC.EN=0 transition already clears RDY and is sufficient before replacing
	 * the firmware admin queue addresses. */

	/* Mask every interrupt: this driver polls. */
	nvme_wr32(NVME_REG_INTMS, 0xffffffffu);
	nvme_dmb();

	uint32_t aqa = ((NVME_ADMIN_QSIZE - 1u) << 16) |
			(NVME_ADMIN_QSIZE - 1u);
	if (nvme_wr32_verify(NVME_REG_AQA, aqa, "AQA") ||
			nvme_wr64_verify(NVME_REG_ASQ, _c.ctrl_phys + 0x0000, "ASQ") ||
			nvme_wr64_verify(NVME_REG_ACQ, _c.ctrl_phys + 0x1000, "ACQ"))
		return -1;
	nvme_log_state("admin queues programmed");

	nvme_wr32(NVME_REG_CC, 0);
	nvme_dmb();
	usleep(10000);

	uint32_t cc = NVME_CC_EN |
		(0u << NVME_CC_CSS_SHIFT) |
		(mps << NVME_CC_MPS_SHIFT) |
		(6u << NVME_CC_IOSQES_SHIFT) |
		(4u << NVME_CC_IOCQES_SHIFT);
	if (nvme_wr32_verify(NVME_REG_CC, cc, "CC"))
		return -1;
	klog("nvme: enabling CC=0x%08x ASQ=0x%llx ACQ=0x%llx\n", cc,
			(unsigned long long)(_c.ctrl_phys),
			(unsigned long long)(_c.ctrl_phys + 0x1000));
	if (nvme_wait_ready(true, 60000) != 0) {
		nvme_log_state("controller enable failed");
		return -1;
	}
	nvme_log_state("controller ready");
	return 0;
}

static int nvme_create_io_queues(void) {
	nvme_sqe_t sqe;

	/* Set Features: Number of Queues - request 1 SQ + 1 CQ (0-based). */
	memset(&sqe, 0, sizeof(sqe));
	sqe.opcode = NVME_ADMIN_SET_FEATURES;
	sqe.cid = _c.cid++;
	sqe.cdw10 = NVME_FEAT_NUM_QUEUES;
	sqe.cdw11 = 0;
	if (nvme_admin(&sqe) != 0) {
		klog("nvme: set num queues failed\n");
		return -1;
	}

	memset(&sqe, 0, sizeof(sqe));
	sqe.opcode = NVME_ADMIN_CREATE_CQ;
	sqe.cid = _c.cid++;
	sqe.prp1 = _c.ctrl_phys + 0x2000;
	sqe.cdw10 = ((NVME_IO_QSIZE - 1u) << 16) | NVME_IO_CQID;
	sqe.cdw11 = 1u;                    /* PC=1, IEN=0 (polled) */
	if (nvme_admin(&sqe) != 0) {
		klog("nvme: create io cq failed\n");
		return -1;
	}

	memset(&sqe, 0, sizeof(sqe));
	sqe.opcode = NVME_ADMIN_CREATE_SQ;
	sqe.cid = _c.cid++;
	sqe.prp1 = _c.ctrl_phys + 0x3000;
	sqe.cdw10 = ((NVME_IO_QSIZE - 1u) << 16) | NVME_IO_SQID;
	sqe.cdw11 = 1u | ((uint32_t)NVME_IO_CQID << 16);
	if (nvme_admin(&sqe) != 0) {
		klog("nvme: create io sq failed\n");
		return -1;
	}
	return 0;
}

/* Runtime recovery after a command timeout.  A timeout leaves the SQ
 * tail advanced and its completion unconsumed: without a reset every
 * later command either eats the stale CQE (false success / wrong data)
 * or phase-desyncs and burns the full timeout while holding the fs
 * exclusive lock -- one media stall turned into a minutes-long system
 * freeze.  Disable the controller (discards all in-flight commands),
 * rebuild both queue pairs from clean memory and re-enable.  Never uses
 * NSSR: on the TW220 SN520 it kills the PCIe BAR window (see
 * nvme_controller_init).  Caller holds the bsp serialization lock. */
#if NVME_RECOVER_ON_TIMEOUT
static int nvme_reset(void) {
	uint32_t cc = nvme_rd32(NVME_REG_CC);
	if (cc & NVME_CC_EN) {
		nvme_wr32(NVME_REG_CC, cc & ~NVME_CC_EN);
		nvme_dmb();
	}
	if (nvme_wait_ready(false, 10000) != 0) {
		uint32_t csts = nvme_rd32(NVME_REG_CSTS);
		klog("nvme: reset disable stuck CSTS=0x%08x, trying NSSR\n", csts);
		/* CFS (or a stuck RDY) ignores CC.EN=0.  NSSR is the only
		 * in-band way back; verify the BAR survived it (the SN520 on
		 * TW220 lost its MMIO window here, the GM9000 does not). */
		uint64_t cap = nvme_rd64(NVME_REG_CAP);
		if (!((cap >> 36) & 1u))
			return -1;
		nvme_wr32(0x20, 0x4e564d65u);
		nvme_dmb();
		usleep(100000);
		uint64_t cap2 = nvme_rd64(NVME_REG_CAP);
		if (cap2 == 0 || cap2 == ~0ull) {
			klog("nvme: BAR lost after NSSR, board reset needed\n");
			return -1;
		}
		if (nvme_wait_ready(false, 10000) != 0) {
			klog("nvme: NSSR did not clear RDY CSTS=0x%08x\n",
					nvme_rd32(NVME_REG_CSTS));
			return -1;
		}
	}

	memset(_c.asq, 0, 0x1000);
	memset(_c.acq, 0, 0x1000);
	memset(_c.iocq, 0, 0x1000);
	memset(_c.iosq, 0, 0x1000);
	_c.asq_tail = 0;
	_c.acq_head = 0;
	_c.acq_phase = 1;
	_c.iosq_tail = 0;
	_c.iocq_head = 0;
	_c.iocq_phase = 1;
	for (unsigned i = 0; i < NVME_STREAM_BATCHES; i++)
		_c.slot_seen[i] = 0;

	uint32_t aqa = ((NVME_ADMIN_QSIZE - 1u) << 16) |
			(NVME_ADMIN_QSIZE - 1u);
	if (nvme_wr32_verify(NVME_REG_AQA, aqa, "AQA") ||
			nvme_wr64_verify(NVME_REG_ASQ, _c.ctrl_phys + 0x0000, "ASQ") ||
			nvme_wr64_verify(NVME_REG_ACQ, _c.ctrl_phys + 0x1000, "ACQ"))
		return -1;

	uint32_t en = NVME_CC_EN |
		(0u << NVME_CC_CSS_SHIFT) |
		(0u << NVME_CC_MPS_SHIFT) |
		(6u << NVME_CC_IOSQES_SHIFT) |
		(4u << NVME_CC_IOCQES_SHIFT);
	if (nvme_wr32_verify(NVME_REG_CC, en, "CC") ||
			nvme_wait_ready(true, 60000) != 0) {
		klog("nvme: reset re-enable failed CSTS=0x%08x\n",
				nvme_rd32(NVME_REG_CSTS));
		return -1;
	}
	if (nvme_create_io_queues() != 0) {
		klog("nvme: reset io-queue rebuild failed\n");
		return -1;
	}
	if (nvme_hmb_enable() != 0)
		klog("nvme: reset hmb re-enable failed\n");
	/* CC.EN=0 returned the disk to PS0; drop the sleep flag so the
	 * next I/O does not stack a pointless wake admin command. */
	_pm.asleep = false;
	klog("nvme: reset recovery complete\n");
	return 0;
}

/* Cooldown guard: a dead controller must not be reset on every 5s
 * timeout (each reset itself can take seconds under the fs lock). */
static uint64_t _last_reset_ms;
static void nvme_recover(const char* why) {
	uint64_t now = kernel_tic_ms(0);
	if (_last_reset_ms != 0 && now - _last_reset_ms < 2000) {
		klog("nvme: %s, reset cooldown active\n", why);
		return;
	}
	_last_reset_ms = now;
	klog("nvme: %s, resetting controller\n", why);
	if (nvme_reset() != 0)
		klog("nvme: recovery failed, next I/O will retry\n");
}
#endif /* NVME_RECOVER_ON_TIMEOUT */

static int nvme_dma_setup(void) {
	_c.ctrl = (uint8_t*)dma_alloc(NVME_CTRL_SIZE);
	_c.prp = (uint8_t*)dma_alloc(NVME_PRP_SIZE);
	/* The data arena is read far more often than it is written, so a
	 * cacheable mapping turns the copy-out from a non-cacheable read stream
	 * into a normal memcpy.  Falls back to the uncached pool on a kernel
	 * without the cached allocation. */
	_c.data = (uint8_t*)dma_alloc_cached(NVME_DATA_SIZE);
	_c.data_cached = _c.data != NULL;
	if (_c.data == NULL)
		_c.data = (uint8_t*)dma_alloc(NVME_DATA_SIZE);
	/* Write bounce arena.  Cacheable when available: the CPU memcpy into it
	 * is the pipeline's first stage, and Normal-NC stores cap it below the
	 * link rate.  Tegra234 PCIe DMA is IO-coherent in both directions (the
	 * cacheable read arena already relies on device-write coherency), so the
	 * device reads dirty CPU lines correctly; the dmb before each doorbell
	 * pushes the stores to the point of coherency.  Falls back to the
	 * uncached pool, which needs no maintenance either. */
	_c.wdata = (uint8_t*)dma_alloc_cached(NVME_WDATA_SIZE);
	if (_c.wdata == NULL)
		_c.wdata = (uint8_t*)dma_alloc(NVME_WDATA_SIZE);
	if (_c.ctrl == NULL || _c.prp == NULL || _c.data == NULL ||
			_c.wdata == NULL) {
		klog("nvme: dma alloc failed (ctrl=%p prp=%p data=%p wdata=%p)\n",
				_c.ctrl, _c.prp, _c.data, _c.wdata);
		return -1;
	}
	_c.ctrl_phys = dma_phy_addr((ewokos_addr_t)_c.ctrl);
	_c.prp_phys = dma_phy_addr((ewokos_addr_t)_c.prp);
	_c.data_phys = dma_phy_addr((ewokos_addr_t)_c.data);
	_c.wdata_phys = dma_phy_addr((ewokos_addr_t)_c.wdata);
	klog("nvme: dma ctrl=0x%llx prp=0x%llx data=0x%llx wdata=0x%llx\n",
			(unsigned long long)_c.ctrl_phys,
			(unsigned long long)_c.prp_phys,
			(unsigned long long)_c.data_phys,
			(unsigned long long)_c.wdata_phys);
	/* The read arena's caching attribute decides whether the copy-out can
	 * keep up with the link.  Reading Normal Non-Cacheable memory on Orin
	 * costs roughly 170 ns per 8-byte load and does not overlap, so a
	 * non-cacheable arena caps the read path near 100 MiB/s no matter how
	 * fast the drive is.  If throughput ever looks link-bound, this line
	 * says whether the arena is the reason. */
	if (_c.data_cached)
		klog("nvme: read arena is CACHEABLE (copy-out is a plain memcpy)\n");
	else
		klog("nvme: read arena is NON-CACHEABLE - copy-out will cap "
				"throughput far below the link speed on this board\n");
	if (nvme_dma_range_ok("ctrl", _c.ctrl, _c.ctrl_phys, NVME_CTRL_SIZE) ||
			nvme_dma_range_ok("prp", _c.prp, _c.prp_phys, NVME_PRP_SIZE) ||
			nvme_dma_range_ok("data", _c.data, _c.data_phys, NVME_DATA_SIZE) ||
			nvme_dma_range_ok("wdata", _c.wdata, _c.wdata_phys,
				NVME_WDATA_SIZE))
		return -1;
	memset(_c.ctrl, 0, NVME_CTRL_SIZE);

	_c.asq = (nvme_sqe_t*)(_c.ctrl + 0x0000);
	/* NVMe requires 4 KB aligned queue base addresses: keep one page
	 * per queue instead of packing them into the first page. */
	_c.acq = (nvme_cqe_t*)(_c.ctrl + 0x1000);
	_c.iocq = (nvme_cqe_t*)(_c.ctrl + 0x2000);
	_c.iosq = (nvme_sqe_t*)(_c.ctrl + 0x3000);
	_c.asq_tail = 0;
	_c.acq_head = 0;
	_c.acq_phase = 1;
	_c.iosq_tail = 0;
	_c.iocq_head = 0;
	_c.iocq_phase = 1;
	return 0;
}

int nvme_open(nvme_info_t* info, const nvme_pci_dev_t* dev) {
	uint8_t idbuf[4096];

	if (_c.opened)
		return 0;
	_last_init_stage = NVME_INIT_STAGE_BAR;
	_last_cc = 0;
	_last_csts = 0;
	if (dev == NULL || dev->bar0_phys == 0) {
		klog("nvme: no BAR for device\n");
		return -1;
	}

	memset(&_c, 0, sizeof(_c));
	memset(&_info, 0, sizeof(_info));
	_c.bar = NVME_BAR_VA();
	_c.bar_phys = dev->bar0_phys;
	_c.link_speed = dev->link_speed;
	_c.link_width = dev->link_width;
	_c.opened = false;

	if (syscall3(SYS_MEM_MAP, (ewokos_addr_t)_c.bar,
			(ewokos_addr_t)_c.bar_phys,
			(ewokos_addr_t)NVME_BAR_MAP_SIZE) != _c.bar) {
		klog("nvme: BAR map failed pa=0x%llx\n",
				(unsigned long long)_c.bar_phys);
		return -1;
	}
	_last_init_stage = NVME_INIT_STAGE_CAP;
	klog("nvme: BAR ready bus=0x%llx phys=0x%llx va=0x%llx "
			"size=0x%x cmd=0x%04x link=gen%u x%u\n",
			(unsigned long long)dev->bar0_bus,
			(unsigned long long)dev->bar0_phys,
			(unsigned long long)_c.bar, NVME_BAR_MAP_SIZE,
			dev->command, dev->link_speed, dev->link_width);

	/* Sanity: CAP must have a sane doorbell stride and MQES. */
	uint64_t cap = nvme_rd64(NVME_REG_CAP);
	if (cap == 0 || cap == ~0ull) {
		klog("nvme: bad CAP=0x%llx\n", (unsigned long long)cap);
		return -1;
	}
	klog("nvme: CAP=0x%llx VS=0x%08x %d:%d.%d\n",
			(unsigned long long)cap, nvme_rd32(NVME_REG_VS),
			dev->bus, dev->dev, dev->fn);

	if (nvme_dma_setup() != 0) {
		_last_init_stage = NVME_INIT_STAGE_DMA;
		klog("nvme: init stage=dma_setup failed\n");
		return -1;
	}
	_last_init_stage = NVME_INIT_STAGE_CONTROLLER;
	if (nvme_controller_init() != 0) {
		_last_cc = nvme_rd32(NVME_REG_CC);
		_last_csts = nvme_rd32(NVME_REG_CSTS);
		klog("nvme: init stage=controller failed\n");
		return -1;
	}
	_last_init_stage = NVME_INIT_STAGE_IDENTIFY_CONTROLLER;
	if (nvme_admin_identify(0, NVME_IDENTIFY_CTRL, idbuf, sizeof(idbuf)) != 0) {
		_last_cc = nvme_rd32(NVME_REG_CC);
		_last_csts = nvme_rd32(NVME_REG_CSTS);
		klog("nvme: init stage=identify-controller failed\n");
		return -1;
	}

	/* NN is a 32-bit field at 0x204 (SQES/CQES/MAXCMD sit at 0x200). */
	uint32_t nn = (uint32_t)idbuf[0x204] | ((uint32_t)idbuf[0x205] << 8) |
			((uint32_t)idbuf[0x206] << 16) |
			((uint32_t)idbuf[0x207] << 24);
	uint8_t mdts = (uint8_t)idbuf[0x4d];
	memcpy(_info.model, idbuf + 0x18, 40);
	_info.model[40] = 0;
	memcpy(_info.serial, idbuf + 0x04, 20);
	_info.serial[20] = 0;
	memcpy(_info.fw_rev, idbuf + 0x40, 8);
	_info.fw_rev[8] = 0;
	for (int i = 39; i >= 0 && (_info.model[i] == ' ' ||
			_info.model[i] == 0); i--)
		_info.model[i] = 0;
	for (int i = 19; i >= 0 && (_info.serial[i] == ' ' ||
			_info.serial[i] == 0); i--)
		_info.serial[i] = 0;

	if (nn == 0) {
		klog("nvme: controller reports no namespaces\n");
		return -1;
	}
	/* idbuf still holds the controller identify here; the namespace
	 * identify below reuses both it and the DMA scratch. */
	nvme_power_init(idbuf);
	nvme_hmb_init(idbuf);
	if (nvme_admin_identify(1, NVME_IDENTIFY_NS, idbuf, sizeof(idbuf)) != 0) {
		_last_init_stage = NVME_INIT_STAGE_IDENTIFY_NAMESPACE;
		_last_cc = nvme_rd32(NVME_REG_CC);
		_last_csts = nvme_rd32(NVME_REG_CSTS);
		klog("nvme: init stage=identify-namespace failed\n");
		return -1;
	}

	uint64_t nsze = 0;
	for (int i = 7; i >= 0; i--)
		nsze = (nsze << 8) | idbuf[i];
	uint8_t flbas = (uint8_t)(idbuf[0x1a] & 0x0f);
	uint8_t lbads = (uint8_t)idbuf[0x80 + flbas * 4 + 2];

	_info.nsze = nsze;
	_info.lba_shift = lbads;
	_info.block_size = 1u << lbads;
	_info.mdts = mdts;
	_info.dstrd = _c.dstrd;
	_info.io_qsize = NVME_IO_QSIZE;
	_info.nn = (uint16_t)(nn > 0xffffu ? 0xffffu : nn);
	_info.used = true;
	_info.bus = dev->bus;
	_info.dev = dev->dev;
	_info.fn = dev->fn;

	/* MDTS: 2^mdts pages is the largest single transfer. */
	uint32_t max_xfer = NVME_MAX_XFER;
	if (mdts == 0) {
		max_xfer = NVME_MAX_XFER;
	} else {
		uint32_t pages = 1u << (mdts > 8 ? 8 : mdts);
		uint32_t by_mdts = pages * 4096u;
		if (by_mdts < max_xfer)
			max_xfer = by_mdts;
	}
	if (max_xfer < _info.block_size)
		max_xfer = _info.block_size;
	max_xfer &= ~(uint32_t)(4096u - 1u);
	if (max_xfer > NVME_MAX_XFER)
		max_xfer = NVME_MAX_XFER;
	_info.max_xfer = max_xfer;

	if (nvme_create_io_queues() != 0) {
		_last_init_stage = NVME_INIT_STAGE_IO_QUEUES;
		_last_cc = nvme_rd32(NVME_REG_CC);
		_last_csts = nvme_rd32(NVME_REG_CSTS);
		klog("nvme: init stage=io-queues failed\n");
		return -1;
	}

	_c.opened = true;
	if (info)
		*info = _info;
	klog("nvme: ready %s nsze=%llu bs=%u max_xfer=%u qd=%u\n",
			_info.model, (unsigned long long)nsze, _info.block_size,
			_info.max_xfer, NVME_IO_QSIZE);
	return 0;
}

int nvme_last_init_stage(void) {
	return _last_init_stage;
}

uint32_t nvme_last_cc(void) {
	return _last_cc;
}

uint32_t nvme_last_csts(void) {
	return _last_csts;
}

void nvme_close(void) {
	if (!_c.opened)
		return;
	uint32_t cc = nvme_rd32(NVME_REG_CC);
	if (cc & NVME_CC_EN) {
		nvme_wr32(NVME_REG_CC, (cc & ~NVME_CC_EN) |
				(1u << NVME_CC_SHN_SHIFT));
		nvme_dmb();
		for (int i = 0; i < 1000; i++) {
			uint32_t csts = nvme_rd32(NVME_REG_CSTS);
			if (((csts >> NVME_CSTS_SHST_SHIFT) & 3u) == 2u)
				break;
			usleep(1000);
		}
		nvme_wr32(NVME_REG_CC, 0);
	}
	_c.opened = false;
}

nvme_info_t* nvme_current(void) {
	return _info.used ? &_info : NULL;
}

static uint32_t nvme_part_le32(const uint8_t* p) {
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
			((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint64_t nvme_part_le64(const uint8_t* p) {
	uint64_t v = 0;
	for (int i = 7; i >= 0; i--)
		v = (v << 8) | p[i];
	return v;
}

static int nvme_guid_is_rootfs(const uint8_t* guid) {
	static const uint8_t linux_fs[16] = {
		0xaf, 0x3d, 0xc6, 0x0f, 0x83, 0x84, 0x72, 0x47,
		0x8e, 0x79, 0x3d, 0x69, 0xd8, 0x47, 0x7d, 0xe4
	};
	static const uint8_t linux_root_x86_64[16] = {
		0xe3, 0xbc, 0x68, 0x4f, 0xcd, 0xe8, 0xb1, 0x4d,
		0x96, 0xe7, 0xfb, 0xca, 0xf9, 0x84, 0xb7, 0x09
	};
	static const uint8_t linux_root_arm64[16] = {
		0x45, 0xb0, 0x21, 0xb9, 0xf0, 0x1d, 0xc3, 0x41,
		0xaf, 0x44, 0x4c, 0x6f, 0x28, 0x0d, 0x3f, 0xae
	};
	static const uint8_t linux_root_generic[16] = {
		0x40, 0x95, 0x47, 0x44, 0xf2, 0x97, 0xb2, 0x41,
		0x9a, 0xf7, 0xd1, 0x31, 0xd5, 0xf0, 0x45, 0x8a
	};
	return memcmp(guid, linux_fs, sizeof(linux_fs)) == 0 ||
		memcmp(guid, linux_root_x86_64, sizeof(linux_root_x86_64)) == 0 ||
		memcmp(guid, linux_root_arm64, sizeof(linux_root_arm64)) == 0 ||
		memcmp(guid, linux_root_generic, sizeof(linux_root_generic)) == 0;
}

int nvme_find_root_partition(uint64_t* start_lba, uint64_t* block_count) {
	uint8_t* block;
	uint32_t bs;
	uint64_t start = 0;
	uint64_t count = 0;
	int found = 0;

	if (!_c.opened || !_info.used || start_lba == NULL || block_count == NULL)
		return -1;
	bs = _info.block_size;
	if (bs < 512 || bs > 4096 || (bs & (bs - 1)) != 0)
		return -1;
	block = (uint8_t*)malloc(bs);
	if (block == NULL)
		return -1;

	/* GPT header is in namespace block 1. */
	if (nvme_read(1, block, 1) == 1 &&
			memcmp(block, "EFI PART", 8) == 0) {
		uint64_t entry_lba = nvme_part_le64(block + 72);
		uint32_t entry_count = nvme_part_le32(block + 80);
		uint32_t entry_size = nvme_part_le32(block + 84);
		uint64_t table_bytes;
		if (entry_count != 0 && entry_count <= 4096 &&
				entry_size >= 128 && entry_size <= 4096 &&
				(entry_size & 7u) == 0 &&
				(uint64_t)entry_count <= (~0ULL) / entry_size) {
			table_bytes = (uint64_t)entry_count * entry_size;
			uint64_t table_blocks = (table_bytes + bs - 1) / bs;
			if (entry_lba < _info.nsze &&
					table_blocks <= _info.nsze - entry_lba) {
				uint64_t cached_lba = UINT64_MAX;
				for (uint32_t i = 0; i < entry_count; i++) {
					uint64_t off = (uint64_t)i * entry_size;
					uint64_t lba = entry_lba + off / bs;
					uint32_t in_block = (uint32_t)(off % bs);
					const uint8_t* entry;
					if (in_block + entry_size > bs)
						continue;
					if (lba != cached_lba) {
						if (lba >= _info.nsze || nvme_read(lba, block, 1) != 1)
							break;
						cached_lba = lba;
					}
					entry = block + in_block;
					if (!nvme_guid_is_rootfs(entry))
						continue;
					start = nvme_part_le64(entry + 32);
					uint64_t last = nvme_part_le64(entry + 40);
					if (start <= last && last < _info.nsze) {
						count = last - start + 1;
						found = 1;
						break;
					}
				}
			}
		}
	}

	/* Protective/hybrid GPT without a Linux GUID, or a legacy MBR disk. */
	if (!found && nvme_read(0, block, 1) == 1 &&
			block[510] == 0x55 && block[511] == 0xaa) {
		for (int i = 0; i < 4; i++) {
			const uint8_t* e = block + 446 + i * 16;
			if (e[4] != 0x83)
				continue;
			start = nvme_part_le32(e + 8);
			count = nvme_part_le32(e + 12);
			if (start != 0 && count != 0 && start + count <= _info.nsze) {
				found = 1;
				break;
			}
		}
	}

	/* A raw ext image has no partition table.  Detect its superblock so a
	 * valid whole-device rootfs is distinguishable from a blank namespace. */
	if (!found) {
		uint16_t magic = 0;
		if (bs >= 2048 && nvme_read(0, block, 1) == 1)
			memcpy(&magic, block + 1024, sizeof(magic));
		else if (bs == 1024 && nvme_read(1, block, 1) == 1)
			memcpy(&magic, block, sizeof(magic));
		else if (bs == 512 && nvme_read(2, block, 1) == 1)
			memcpy(&magic, block + 56, sizeof(magic));
		if (magic == 0xef53) {
			start = 0;
			count = _info.nsze;
			found = 1;
		}
	}

	free(block);
	if (!found)
		return -1;
	*start_lba = start;
	*block_count = count;
	return 0;
}

/* ------------------------------------------------------------------ */
/*  PRP and single-command I/O                                         */
/* ------------------------------------------------------------------ */

static void nvme_fill_prp(nvme_sqe_t* sqe, uint64_t phys, uint32_t bytes,
		uint64_t list_phys) {
	uint32_t pages = (bytes + 4095u) / 4096u;
	sqe->prp1 = phys;
	sqe->prp2 = 0;
	if (pages <= 1)
		return;
	if (pages == 2) {
		sqe->prp2 = phys + 4096u;
		return;
	}
	sqe->prp2 = list_phys;
	if (list_phys < _c.prp_phys ||
			list_phys + 4096u > _c.prp_phys + NVME_PRP_SIZE)
		return;              /* never write a PRP list out of bounds */
	uint64_t* list = (uint64_t*)(uintptr_t)(_c.prp +
			(uint32_t)(list_phys - _c.prp_phys));
	for (uint32_t i = 0; i < pages - 1; i++)
		list[i] = phys + (uint64_t)(i + 1) * 4096u;
	nvme_dmb();
}

static int nvme_io_single(uint8_t opcode, uint64_t lba, uint32_t bytes,
		uint64_t buf_phys, uint64_t list_phys) {
	uint32_t bs = _info.block_size;
	uint32_t blocks = bytes / bs;
	nvme_sqe_t* sqe = &_c.iosq[_c.iosq_tail];

	memset(sqe, 0, sizeof(*sqe));
	sqe->opcode = opcode;
	sqe->cid = _c.cid++;
	sqe->nsid = 1;
	nvme_fill_prp(sqe, buf_phys, bytes, list_phys);
	sqe->cdw10 = (uint32_t)(lba & 0xffffffffu);
	sqe->cdw11 = (uint32_t)(lba >> 32);
	sqe->cdw12 = blocks - 1u;

	return nvme_submit(_c.iosq, &_c.iosq_tail, _c.iocq, &_c.iocq_head,
			&_c.iocq_phase, NVME_IO_SQID, NVME_IO_QSIZE, 5000, NULL);
}

/* Flush the volatile write cache.  Journaled filesystems call this at
 * every commit: without it the drive may hold acknowledged writes in its
 * cache and lose or reorder them across reset, leaving the journal
 * replaying an inconsistent tail (observed: directory entries written by
 * prepare_persistent_profiles vanished after an EUD reset). */
int nvme_flush(void) {
	nvme_sqe_t* sqe;

	if (!_c.opened || !_info.used)
		return -1;
	(void)nvme_wake();
	sqe = &_c.iosq[_c.iosq_tail];
	memset(sqe, 0, sizeof(*sqe));
	sqe->opcode = NVME_NVM_FLUSH;
	sqe->cid = _c.cid++;
	sqe->nsid = 1;
	return nvme_submit(_c.iosq, &_c.iosq_tail, _c.iocq, &_c.iocq_head,
			&_c.iocq_phase, NVME_IO_SQID, NVME_IO_QSIZE, 5000, NULL);
}

int nvme_read(uint64_t lba, void* dst, uint32_t blocks) {
	uint32_t bs = _info.block_size;
	uint64_t bytes = (uint64_t)blocks * bs;
	uint64_t done = 0;
	uint8_t* out = (uint8_t*)dst;

	if (!_c.opened || bytes == 0)
		return -1;
	if (lba + blocks > _info.nsze)
		return -1;
	(void)nvme_wake();

	/* A multi-megabyte range issued one command at a time leaves the link
	 * idle while the CPU copies the previous chunk out.  Hand those to the
	 * pipelined path, which keeps two batches in flight. */
	if (bytes >= NVME_STREAM_MIN_BYTES) {
		int got = nvme_read_stream(lba, dst, bytes, _info.max_xfer,
				NVME_STREAM_DEPTH, true);
		return got == (int)bytes ? (int)blocks : -1;
	}

	while (done < bytes) {
		uint32_t chunk = _info.max_xfer;
		if (chunk > bytes - done)
			chunk = (uint32_t)(bytes - done);
		chunk = (chunk / bs) * bs;
		if (chunk == 0)
			chunk = bs;

		uint64_t off = done;
		if (nvme_io_single(NVME_NVM_READ, lba + off / bs, chunk,
				_c.data_phys, _c.prp_phys) != 0)
			return -1;
		memcpy(out + off, _c.data, chunk);
		done += chunk;
	}
	return (int)blocks;
}

/* Read straight into a caller buffer that is physically contiguous and
 * DMA-reachable: no arena and no copy-out at all. */
int nvme_read_phys(uint64_t lba, void* dst_va, uint64_t dst_phys,
		uint32_t blocks) {
	uint32_t bs = _info.block_size;
	uint64_t bytes = (uint64_t)blocks * bs;

	if (!_c.opened || bytes == 0 || dst_va == NULL)
		return -1;
	if (lba + blocks > _info.nsze)
		return -1;
	if ((dst_phys & 0xfffu) != 0 || (dst_phys >> 32) != 0 ||
			dst_phys + bytes > 0x100000000ULL)
		return -1;
	(void)nvme_wake();
	int got = nvme_read_stream_ext(lba, dst_va, dst_phys, bytes,
			_info.max_xfer, NVME_STREAM_DEPTH, false);
	return got == (int)bytes ? (int)blocks : -1;
}

int nvme_write(uint64_t lba, const void* src, uint32_t blocks) {
	uint32_t bs = _info.block_size;
	uint64_t bytes = (uint64_t)blocks * bs;
	uint64_t done = 0;
	const uint8_t* in = (const uint8_t*)src;

	if (!_c.opened || bytes == 0)
		return -1;
	if (lba + blocks > _info.nsze)
		return -1;
	(void)nvme_wake();

	/* QD1 writes leave the link idle during the memcpy into the bounce
	 * arena and the drive's program latency.  Pipeline large ranges. */
	if (bytes >= NVME_STREAM_MIN_BYTES) {
		int got = nvme_write_stream(lba, src, bytes, _info.max_xfer,
				NVME_WRITE_DEPTH);
		return got == (int)bytes ? (int)blocks : -1;
	}

	while (done < bytes) {
		uint32_t chunk = _info.max_xfer;
		if (chunk > bytes - done)
			chunk = (uint32_t)(bytes - done);
		chunk = (chunk / bs) * bs;
		if (chunk == 0)
			chunk = bs;

		memcpy(_c.wdata, in + done, chunk);
		nvme_dmb();
		if (nvme_io_single(NVME_NVM_WRITE, lba + done / bs, chunk,
				_c.wdata_phys, _c.prp_phys) != 0)
			return -1;
		done += chunk;
	}
	return (int)blocks;
}

/* ------------------------------------------------------------------ */
/*  Batched streaming read                                             */
/* ------------------------------------------------------------------ */

/* 128-bit NEON copy: wide LDP/STP pairs beat the byte/word libc memcpy on
 * the cacheable arena.  Both sides are always 16-byte aligned here. */
static void nvme_copy_out_range(void* dst, const void* src, size_t n) {
	uint64_t d = (uint64_t)dst;
	uint64_t s = (uint64_t)src;

	/* 128 bytes per iteration with 32-byte LDP/STP pairs (NEON); PRFM
	 * warms the next block. */
	while (n >= 128) {
		__asm__ volatile(
			"prfm pldl1keep, [%0, #256]\n"
			"ldp q0, q1, [%0, #0]\n"
			"ldp q2, q3, [%0, #32]\n"
			"ldp q4, q5, [%0, #64]\n"
			"ldp q6, q7, [%0, #96]\n"
			"stp q0, q1, [%1, #0]\n"
			"stp q2, q3, [%1, #32]\n"
			"stp q4, q5, [%1, #64]\n"
			"stp q6, q7, [%1, #96]\n"
			:: "r"(s), "r"(d)
			: "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
			  "memory");
		s += 128;
		d += 128;
		n -= 128;
	}
	while (n >= 16) {
		unsigned __int128 a = *(const unsigned __int128*)s;
		*(unsigned __int128*)d = a;
		s += 16;
		d += 16;
		n -= 16;
	}
	uint8_t* dp = (uint8_t*)d;
	const uint8_t* sp = (const uint8_t*)s;
	while (n-- > 0)
		*dp++ = *sp++;
}

/* The read arena is cacheable, so one core's NEON copy (~4 GB/s) already
 * outruns the Gen3 x4 link (~3.6 GB/s) and the three batches still in flight
 * cover the copy time.  A second pthread only added scheduler jitter: with
 * per-batch create/join the same call measured anywhere from 2.0 to 3.4 GB/s
 * depending on when the worker got a core. */
static void nvme_copy_out(void* dst, const void* src, size_t n) {
	nvme_copy_out_range(dst, src, n);
}

/* Submit one batch of `count` reads into the arena half selected by
 * tag&1.  Returns the number of SQEs queued (0 on error). */
static uint32_t nvme_batch_submit(uint64_t lba, uint64_t byte_off,
		uint64_t total_bytes, uint32_t chunk, uint32_t count,
		uint32_t half_bytes, uint16_t tag, uint32_t prp_base,
		uint64_t dst_phys) {
	uint32_t slot = tag & (NVME_STREAM_BATCHES - 1u);
	const uint32_t bs = _info.block_size;
	uint32_t arena = slot * half_bytes;
	uint32_t submitted = 0;

	for (uint32_t i = 0; i < count; i++) {
		uint64_t off = byte_off + (uint64_t)i * chunk;
		uint32_t nbytes = chunk;
		if (off + nbytes > total_bytes)
			nbytes = (uint32_t)(total_bytes - off);
		if (nbytes == 0)
			break;

		nvme_sqe_t* sqe = &_c.iosq[_c.iosq_tail];
		memset(sqe, 0, sizeof(*sqe));
		sqe->opcode = NVME_NVM_READ;
		sqe->cid = (uint16_t)((slot << 8) | (i & 0xffu));
		sqe->nsid = 1;
		uint64_t dpa = dst_phys != 0 ? dst_phys + off :
				_c.data_phys + arena + (uint64_t)i * chunk;
		nvme_fill_prp(sqe, dpa, nbytes,
			_c.prp_phys + (uint64_t)(prp_base + i) * 4096u);
		uint64_t l = lba + (off / bs);
		sqe->cdw10 = (uint32_t)(l & 0xffffffffu);
		sqe->cdw11 = (uint32_t)(l >> 32);
		sqe->cdw12 = (nbytes / bs) - 1u;
		uint16_t next = _c.iosq_tail + 1u;
		if (next >= NVME_IO_QSIZE)
			next = 0;
		_c.iosq_tail = next;
		submitted++;
	}
	if (submitted > 0) {
		nvme_dmb();
		nvme_sq_doorbell(NVME_IO_SQID, _c.iosq_tail);
	}
	return submitted;
}

/* Reap until `count` completions for `slot` have been seen.  Completions
 * belonging to the other in-flight slot are consumed from the shared CQ
 * here too, so they must be counted into that slot instead of dropped. */
static int nvme_batch_reap(uint32_t slot, uint32_t count) {
	uint32_t spins = 0;
	uint64_t start = kernel_tic_ms(0);

	while (_c.slot_seen[slot] < count) {
		nvme_cqe_t* rsp = &_c.iocq[_c.iocq_head];
		if ((rsp->status & NVME_CQE_PHASE) == _c.iocq_phase) {
			uint16_t status = (rsp->status & NVME_CQE_STATUS_MASK) >> 1;
			uint16_t cid = rsp->cid;
			uint16_t h = (uint16_t)(_c.iocq_head + 1u);
			if (h >= NVME_IO_QSIZE) {
				h = 0;
				_c.iocq_phase ^= 1;
			}
			_c.iocq_head = h;
			_c.slot_seen[(cid >> 8) & (NVME_STREAM_BATCHES - 1u)]++;
			if (status != 0) {
				klog("nvme: io status=0x%04x cid=%u\n",
						status, cid);
				nvme_cq_doorbell(NVME_IO_SQID, h);
				return -1;
			}
			continue;
		}
		if ((++spins & 0xfffffu) == 0 &&
				kernel_tic_ms(0) - start > 5000) {
			{
				uint32_t sp = _c.link_speed, wd = _c.link_width;
				uint16_t last = (uint16_t)((_c.iosq_tail +
						NVME_IO_QSIZE - 1u) % NVME_IO_QSIZE);
				klog("nvme: batch timeout slot=%u seen=%u/%u head=%u "
						"phase=%u sqtail=%u link=gen%u x%u\n",
						slot, _c.slot_seen[slot], count, _c.iocq_head,
						_c.iocq_phase, _c.iosq_tail, sp, wd);
				for (unsigned i = 0; i < 4; i++)
					klog("nvme: cqe[%u] cid=%u status=%04x\n", i,
							_c.iocq[i].cid,
							_c.iocq[i].status);
				klog("nvme: sqe[%u] op=%u cid=%u prp1=%llx cdw12=%u\n",
						last, _c.iosq[last].opcode,
						_c.iosq[last].cid,
						(unsigned long long)_c.iosq[last].prp1,
						_c.iosq[last].cdw12);
			}
#if NVME_RECOVER_ON_TIMEOUT
			nvme_recover("batch timeout");
#endif
			return -1;
		}
	}
	nvme_dmb();
	nvme_cq_doorbell(NVME_IO_SQID, _c.iocq_head);
	return 0;
}

/* Largest per-batch depth nvme_read_stream() can actually honour.  Both
 * limits are structural: (QSIZE-1)/BATCHES keeps one SQ slot free so a
 * stalled controller never sees tail==head as an empty queue, and one PRP
 * list page per command divided across the in-flight batches.  Callers that
 * ask for more are silently clamped, so benchmarks should read this instead
 * of trusting the depth they passed in. */
uint32_t nvme_stream_max_depth(void) {
	uint32_t queue = (NVME_IO_QSIZE - 1u) / NVME_STREAM_BATCHES;
	uint32_t prp = NVME_PRP_SIZE / 0x1000u / NVME_STREAM_BATCHES;
	return queue < prp ? queue : prp;
}

int nvme_read_stream(uint64_t lba, void* dst, uint64_t bytes,
		uint32_t chunk, uint32_t depth, bool copy_out) {
	return nvme_read_stream_ext(lba, dst, 0, bytes, chunk, depth, copy_out);
}

/* dst_phys != 0: the device fills the caller's physically contiguous buffer
 * directly - no arena, no copy-out. */
/* Drive the batch pipeline over a list of physically contiguous segments.
 * A file read is a handful of extents, and draining the pipeline at every
 * extent boundary costs more than the IO itself; here the batches stay in
 * flight across boundaries.  segs[].phys == 0 selects the arena (copy_out). */
static int nvme_stream_core(const nvme_sg_seg_t* segs, uint32_t nseg,
		uint8_t* out, uint64_t bytes, uint32_t chunk, uint32_t depth,
		bool copy_out) {
	uint64_t done = 0;       /* bytes covered by submitted batches */
	uint64_t copied = 0;     /* bytes copied out so far */
	uint32_t half_bytes = chunk * depth;
	uint16_t tag = 0;
	uint32_t pending = 0;    /* batches in flight */
	uint32_t si = 0;
	uint64_t seg_start = 0;

	struct { uint64_t off; uint64_t nbytes; uint16_t tag; uint32_t count; }
		inflight[NVME_STREAM_BATCHES];
	uint32_t head = 0, tail = 0;

	while (done < bytes || pending > 0) {
		while (done < bytes && pending < NVME_STREAM_BATCHES) {
			while (si < nseg && done >= seg_start + segs[si].bytes) {
				seg_start += segs[si].bytes;
				si++;
			}
			if (si >= nseg)
				break;
			uint64_t seg_end = seg_start + segs[si].bytes;
			uint64_t seg_left = seg_end - done;
			uint32_t count = (uint32_t)((seg_left + chunk - 1) / chunk);
			if (count > depth)
				count = depth;
			uint32_t slot = tag & (NVME_STREAM_BATCHES - 1u);
			_c.slot_seen[slot] = 0;
			/* segs[].phys != 0: the buffer belongs to the calling
			 * process and this process has no mapping of it.  DMA memory
			 * is coherent by contract, so neither side maintains it. */
			uint32_t got = nvme_batch_submit(segs[si].lba, done - seg_start,
					segs[si].bytes, chunk, count, half_bytes, tag,
					slot * depth, segs[si].phys);
			if (got == 0)
				return -1;
			uint32_t idx = tail % NVME_STREAM_BATCHES;
			inflight[idx].off = done;
			inflight[idx].nbytes = (uint64_t)got * chunk;
			if (inflight[idx].off + inflight[idx].nbytes > seg_end)
				inflight[idx].nbytes = seg_end - inflight[idx].off;
			inflight[idx].tag = tag;
			inflight[idx].count = got;
			tail++;
			pending++;
			done += inflight[idx].nbytes;
			tag++;
		}

		if (pending == 0)
			break;
		uint32_t idx = head % NVME_STREAM_BATCHES;
		if (nvme_batch_reap(inflight[idx].tag & (NVME_STREAM_BATCHES - 1u),
				inflight[idx].count) != 0)
			return -1;
		if (copy_out && out != NULL && segs[0].phys == 0) {
			uint32_t arena = (inflight[idx].tag &
					(NVME_STREAM_BATCHES - 1u)) * half_bytes;
			nvme_copy_out(out + inflight[idx].off,
					_c.data + arena,
					(size_t)inflight[idx].nbytes);
		}
		copied += inflight[idx].nbytes;
		head++;
		pending--;
	}
	return (int)copied;
}

/* Clamp chunk/depth to what the queue, the PRP pool and the arena can hold.
 * Returns 0 on success, -1 if the request cannot be served at all. */
static int nvme_stream_clamp(uint64_t bytes, uint32_t* chunk, uint32_t* depth) {
	const uint32_t bs = _info.block_size;
	if (bytes == 0)
		return -1;
	if (*depth == 0 || *depth >= NVME_IO_QSIZE)
		*depth = NVME_IO_QSIZE - 1;
	if (*depth > nvme_stream_max_depth())
		*depth = nvme_stream_max_depth();
	if (*chunk < bs)
		*chunk = bs;
	if (*chunk > NVME_MAX_XFER)
		*chunk = NVME_MAX_XFER;
	*chunk = (*chunk / bs) * bs;
	if (*chunk > _info.max_xfer)
		*chunk = _info.max_xfer;
	if (*chunk == 0 || *depth == 0)
		return -1;
	if ((uint64_t)*chunk * *depth * NVME_STREAM_BATCHES > NVME_DATA_SIZE)
		return -1;
	return 0;
}

int nvme_read_stream_sg(const nvme_sg_seg_t* segs, uint32_t nseg,
		uint32_t chunk, uint32_t depth) {
	const uint32_t bs = _info.block_size;
	uint64_t bytes = 0;
	if (!_c.opened || segs == NULL || nseg == 0)
		return -1;
	for (uint32_t i = 0; i < nseg; i++) {
		if (segs[i].bytes == 0 || (segs[i].bytes % bs) != 0 ||
				segs[i].phys == 0 ||
				(segs[i].phys & 0xfffu) != 0 || (segs[i].phys >> 32) != 0 ||
				segs[i].phys + segs[i].bytes > 0x100000000ULL ||
				segs[i].lba + segs[i].bytes / bs > _info.nsze)
			return -1;
		bytes += segs[i].bytes;
	}
	if (nvme_stream_clamp(bytes, &chunk, &depth) != 0)
		return -1;
	(void)nvme_wake();
	return nvme_stream_core(segs, nseg, NULL, bytes, chunk, depth, false);
}

int nvme_read_stream_ext(uint64_t lba, void* dst, uint64_t dst_phys,
		uint64_t bytes, uint32_t chunk, uint32_t depth, bool copy_out) {
	const uint32_t bs = _info.block_size;
	if (!_c.opened || bytes == 0)
		return -1;
	if (nvme_stream_clamp(bytes, &chunk, &depth) != 0)
		return -1;
	bytes = (bytes / bs) * bs;
	if (lba + bytes / bs > _info.nsze)
		return -1;
	(void)nvme_wake();
	nvme_sg_seg_t seg = { lba, dst_phys, bytes };
	return nvme_stream_core(&seg, 1, (uint8_t*)dst, bytes, chunk, depth,
			copy_out);
}

/* ------------------------------------------------------------------ */
/*  Batched streaming write                                            */
/* ------------------------------------------------------------------ */

/* Submit one batch of `count` writes.  src_phys == 0 sources from the bounce
 * arena slot selected by tag (caller already memcpy'd + dmb); src_phys != 0
 * sources directly from the caller's physically contiguous DMA buffer (no
 * bounce, no copy).  Returns the number of SQEs queued. */
static uint32_t nvme_batch_submit_write(uint64_t lba, uint64_t byte_off,
		uint64_t total_bytes, uint32_t chunk, uint32_t count,
		uint32_t slot_bytes, uint16_t tag, uint32_t prp_base,
		uint64_t src_phys) {
	uint32_t slot = tag & (NVME_WRITE_BATCHES - 1u);
	const uint32_t bs = _info.block_size;
	uint64_t arena = (uint64_t)slot * slot_bytes;
	uint32_t submitted = 0;

	for (uint32_t i = 0; i < count; i++) {
		uint64_t off = byte_off + (uint64_t)i * chunk;
		uint32_t nbytes = chunk;
		if (off + nbytes > total_bytes)
			nbytes = (uint32_t)(total_bytes - off);
		if (nbytes == 0)
			break;

		nvme_sqe_t* sqe = &_c.iosq[_c.iosq_tail];
		memset(sqe, 0, sizeof(*sqe));
		sqe->opcode = NVME_NVM_WRITE;
		sqe->cid = (uint16_t)((slot << 8) | (i & 0xffu));
		sqe->nsid = 1;
		uint64_t spa = src_phys != 0 ? src_phys + off :
				_c.wdata_phys + arena + (uint64_t)i * chunk;
		nvme_fill_prp(sqe, spa, nbytes,
			_c.prp_phys + (uint64_t)(prp_base + i) * 4096u);
		uint64_t l = lba + (off / bs);
		sqe->cdw10 = (uint32_t)(l & 0xffffffffu);
		sqe->cdw11 = (uint32_t)(l >> 32);
		sqe->cdw12 = (nbytes / bs) - 1u;
		uint16_t next = _c.iosq_tail + 1u;
		if (next >= NVME_IO_QSIZE)
			next = 0;
		_c.iosq_tail = next;
		submitted++;
	}
	if (submitted > 0) {
		nvme_dmb();
		nvme_sq_doorbell(NVME_IO_SQID, _c.iosq_tail);
	}
	return submitted;
}

static int nvme_write_stream_core(uint64_t lba, const uint8_t* src,
		uint64_t src_phys, uint64_t bytes, uint32_t chunk, uint32_t depth) {
	uint32_t slot_bytes = chunk * depth;
	uint64_t done = 0;
	uint16_t tag = 0;
	uint32_t pending = 0;
	uint32_t head = 0, tail = 0;

	struct { uint64_t nbytes; uint16_t tag; uint32_t count; }
		inflight[NVME_WRITE_BATCHES];

	while (done < bytes || pending > 0) {
		while (done < bytes && pending < NVME_WRITE_BATCHES) {
			uint32_t count = (uint32_t)((bytes - done + chunk - 1) / chunk);
			if (count > depth)
				count = depth;
			uint32_t slot = tag & (NVME_WRITE_BATCHES - 1u);
			_c.slot_seen[slot] = 0;
			uint64_t nbytes = (uint64_t)count * chunk;
			if (nbytes > bytes - done)
				nbytes = bytes - done;
			if (src_phys == 0) {
				memcpy(_c.wdata + (uint64_t)slot * slot_bytes,
						src + done, (size_t)nbytes);
				nvme_dmb();
			}
			uint32_t got = nvme_batch_submit_write(lba, done, bytes,
					chunk, count, slot_bytes, tag, slot * depth,
					src_phys);
			if (got == 0)
				return -1;
			uint32_t idx = tail % NVME_WRITE_BATCHES;
			inflight[idx].nbytes = nbytes;
			inflight[idx].tag = tag;
			inflight[idx].count = got;
			tail++;
			pending++;
			done += nbytes;
			tag++;
		}

		if (pending == 0)
			break;
		uint32_t idx = head % NVME_WRITE_BATCHES;
		if (nvme_batch_reap(inflight[idx].tag & (NVME_WRITE_BATCHES - 1u),
				inflight[idx].count) != 0)
			return -1;
		head++;
		pending--;
	}
	return (int)done;
}

/* Shared chunk/depth clamp for the write pipeline (arena, PRP, SQ limits). */
static int nvme_write_clamp(uint64_t bytes, uint32_t* chunk, uint32_t* depth,
		bool bounce) {
	const uint32_t bs = _info.block_size;
	if (bytes == 0)
		return -1;
	if (*depth == 0 || *depth > NVME_IO_QSIZE - 1u)
		*depth = NVME_WRITE_DEPTH;
	if (*chunk < bs)
		*chunk = bs;
	if (*chunk > _info.max_xfer)
		*chunk = _info.max_xfer;
	*chunk = (*chunk / bs) * bs;
	if (*chunk == 0)
		return -1;
	uint32_t by_prp = NVME_PRP_SIZE / 0x1000u / NVME_WRITE_BATCHES;
	uint32_t by_sq = (NVME_IO_QSIZE - 1u) / NVME_WRITE_BATCHES;
	if (bounce) {
		uint32_t by_arena = NVME_WDATA_SIZE / (*chunk * NVME_WRITE_BATCHES);
		if (*depth > by_arena)
			*depth = by_arena;
	}
	if (*depth > by_prp)
		*depth = by_prp;
	if (*depth > by_sq)
		*depth = by_sq;
	if (*depth == 0)
		return -1;
	return 0;
}

int nvme_write_stream(uint64_t lba, const void* src, uint64_t bytes,
		uint32_t chunk, uint32_t depth) {
	const uint32_t bs = _info.block_size;
	if (!_c.opened || bytes == 0 || src == NULL)
		return -1;
	if (nvme_write_clamp(bytes, &chunk, &depth, true) != 0)
		return -1;
	bytes = (bytes / bs) * bs;
	if (bytes == 0 || lba + bytes / bs > _info.nsze)
		return -1;
	(void)nvme_wake();
	return nvme_write_stream_core(lba, (const uint8_t*)src, 0, bytes,
			chunk, depth);
}

/* Write straight from a caller buffer that is physically contiguous and
 * DMA-reachable: the device reads it directly, no arena and no copy. */
int nvme_write_phys(uint64_t lba, const void* src_va, uint64_t src_phys,
		uint32_t blocks) {
	const uint32_t bs = _info.block_size;
	uint64_t bytes = (uint64_t)blocks * bs;
	uint32_t chunk = _info.max_xfer, depth = NVME_WRITE_DEPTH;

	if (!_c.opened || bytes == 0 || src_va == NULL)
		return -1;
	if (lba + blocks > _info.nsze)
		return -1;
	if ((src_phys & 0xfffu) != 0 || (src_phys >> 32) != 0 ||
			src_phys + bytes > 0x100000000ULL)
		return -1;
	if (nvme_write_clamp(bytes, &chunk, &depth, false) != 0)
		return -1;
	(void)nvme_wake();
	int got = nvme_write_stream_core(lba, (const uint8_t*)src_va, src_phys,
			bytes, chunk, depth);
	return got == (int)bytes ? (int)blocks : -1;
}
