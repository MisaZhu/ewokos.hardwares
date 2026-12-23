#include <bsp/bsp_gpu.h>
#include <ewoksys/dma.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/klog.h>
#include <ewoksys/syscall.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <zlib.h>

/*
 * MTT E300 / M1000 iGPU bring-up backend (user-space BSP).
 *
 * The hardware has no IOMMU translation configured at boot (same as the
 * NVMe/xHCI paths), so both CPU and GPU NOC addresses are plain physical
 * addresses from the sys_dma pool.  The firmware image is the raw 768 KiB
 * MCU image (mtfw-gen2_1.bin) loaded into one contiguous init-memory block
 * with the FWIF/MCU shared layout of the M1000 vendor driver, and the GPU
 * page catalogue uses the MMU v4 three-level 4 KiB format.
 */

#define GPU_CFG_VA          0x6c000000ULL
#define GPU_CFG_PA          0x800000ULL
#define GPU_WINDOW_SIZE     0x110000u

#define GPU_DAA_OFF         0x100000u
#define GPU_MISC_OFF        0x104000u

#define FWIF_SIZE           0x40ee0u
#define FWIF_SOC_TIMER_OFF  0x26ed0u
#define FWIF_GPU_FREQ_OFF   0x26ed4u
#define FWIF_FWCFG_OFF      0x26ee0u
#define FWIF_COREMEM_OFF    0x28ee0u

/* Firmware heap device VA and the fixed 64-bit segment address base used in
 * the boot config list. The low 40 bits of FW_BOOT_ADDR_BASE match the heap. */
#define FW_DEV_VA_BASE      0xe1c0000000ULL

#define GPA_PAGE_SHIFT      12u
#define GPA_PAGE_SIZE       0x1000ULL
#define FW_RAW_SIZE         0xc0000u
#define FW_MEM_SIZE         0x4ba000u
#define FW_ITEM_POOL_OFF    0x23d000u

#define FWIF_CCB_QUEUE_OFF  0x18u
#define FWIF_WATCHDOG_OFF   0x10u
#define FWIF_TRACE_ADDR_OFF 0x26e68u
#define FWIF_META_PERF_OFF  0x26e78u
#define FWIF_META_PERF_NUM  0x26e88u
#define FWIF_FAULT_BUF_OFF  0x26e90u
#define FWIF_GPU_UTIL_OFF   0x26e98u

#define MTEXT_FWINIT_VA_OFF         0x18u
#define MTEXT_CCB_QUEUE_VA_OFF      0x30u
#define MTEXT_INFO_SIZE             0x80u

#define CCB_QUEUE_STRIDE    0x4030u
#define CCB_QUEUE_NUM       7u

#define CCB_REQ_CTRL_OFF    0x4000u
#define CCB_RESP_Q_OFF      0x1000u
#define CCB_RESP_ENTRY_SZ   48u
#define CCB_RESP_CTRL_OFF   0x4020u

#define CCB_ITEM_SIZE       0x5b0u


#define CMD_NOP             0u
#define CMD_GPU_NOP         100u
#define CMD_GPU_CDM         104u


/* PTE protection bits for system memory mappings on MTMMU (4KB pages). */
#define MTMMU_PTE_SYSMEM_PROT   0x7c00000000000001ULL
#define MTMMU_PTE_USER_PROT     0x3c00000000000001ULL
#define MTMMU_ADDR_MASK         0x0000fffffffff000ULL

typedef struct {
    uint32_t flags;
    uint32_t attribute;
    uint32_t submission_cmd;
    uint32_t priority;
    uint64_t ccb_item_token;
    uint64_t host_private_data;
    uint64_t frame_id;
    uint64_t cb_id;
    uint32_t process_id;
    uint32_t pad;
    uint8_t  para[1336];
    uint8_t  fw_buffer[64];
} __attribute__((packed)) mtfw_ccb_item_t;

typedef struct {
    uint32_t page_table_root;
    uint32_t page_table_hi;
    uint64_t page_table_generation;
    uint32_t submission_queue_id;
    uint32_t flags;
    uint64_t depend_qsem_valid_mask;
    uint64_t finish_qsem_valid_mask;
    uint8_t  depend_qsem[32 * 32];
    uint8_t  finish_qsem[8 * 32];
    uint64_t submission_addr;
    uint32_t submission_size;
    uint32_t doorbell_id;
} __attribute__((packed)) mtfw_submission_para_t;

typedef struct {
    uint32_t flags;
    uint32_t resp_value;
    uint64_t ccb_item_token;
    uint64_t host_private_data;
    uint64_t start_timestamp;
    uint32_t run_time;
    uint32_t pad;
    uint64_t ext_info;
} __attribute__((packed)) mtfw_ccb_resp_t;

static bsp_gpu_diag_t _diag;
static volatile uint8_t* _regs;
static uint8_t* _fwif;
static uint8_t* _init;
static uint8_t* _mtext;
static uint32_t* _root_pt;
static uint8_t* _fw_pt;
static uint64_t _fwif_pa;
static uint64_t _init_pa;
static uint64_t _mtext_pa;
static uint64_t _root_pt_pa;
static uint64_t _fw_pt_pa;
static uint64_t _slc_pa;
static uint32_t _init_size;
static uint32_t _fwif_off;
static uint32_t _ccb_queue_off;
static uint32_t _trace_off;
static uint32_t _perf_off;
static uint32_t _fault_off;
static uint32_t _util_off;
static uint32_t _watchdog_off;
static uint32_t _fw_meta_addr;
static uint32_t _next_token = 0x1000;
static int _inited;

static inline uint32_t rd32(uint32_t off) {
    return *(volatile uint32_t*)(uintptr_t)(_regs + off);
}
static inline void wr32(uint32_t off, uint32_t v) {
    *(volatile uint32_t*)(uintptr_t)(_regs + off) = v;
}
static inline uint64_t rd64(uint32_t off) {
    return *(volatile uint64_t*)(uintptr_t)(_regs + off);
}
static inline void wr64(uint32_t off, uint64_t v) {
    *(volatile uint64_t*)(uintptr_t)(_regs + off) = v;
}
static inline void dmb(void) {
    __asm__ volatile("dmb sy" ::: "memory");
}
static inline uint32_t le32(const uint8_t* p) {
    uint32_t v;
    memcpy(&v, p, sizeof(v));
    return v;
}
static void put_le32(uint8_t* p, uint32_t v) {
    memcpy(p, &v, sizeof(v));
}
static void put_le64(uint8_t* p, uint64_t v) {
    memcpy(p, &v, sizeof(v));
}

static void fail(uint32_t stage, int err) {
    _diag.stage = stage;
    _diag.err = err;
}

static void *dma_alloc_mem(uint32_t size, uint64_t* pa) {
    ewokos_addr_t va = dma_alloc(size);
    if (va == 0)
        return NULL;
    uint64_t p = (uint64_t)dma_phy_addr(va);
    if (p == 0)
        return NULL;
    *pa = p;
    return (void*)(uintptr_t)va;
}

static int read_file_all(const char* path, uint8_t** out, uint32_t* out_len) {
    int fd = open(path, O_RDONLY);
    if (fd < 0)
        return -1;
    off_t sz = lseek(fd, 0, SEEK_END);
    if (sz <= 0 || sz > 16 * 1024 * 1024) {
        close(fd);
        return -1;
    }
    if (lseek(fd, 0, SEEK_SET) < 0) {
        close(fd);
        return -1;
    }
    uint8_t* buf = (uint8_t*)malloc((uint32_t)sz);
    if (buf == NULL) {
        close(fd);
        return -1;
    }
    uint32_t got = 0;
    while (got < (uint32_t)sz) {
        ssize_t n = read(fd, buf + got, (uint32_t)sz - got);
        if (n <= 0) {
            free(buf);
            close(fd);
            return -1;
        }
        got += (uint32_t)n;
    }
    close(fd);
    *out = buf;
    *out_len = (uint32_t)sz;
    return 0;
}

static int read_gz_file(const char* path, uint8_t* out, uint32_t out_len) {
    gzFile gz = gzopen(path, "rb");
    if (gz == NULL)
        return -1;
    uint32_t got = 0;
    while (got < out_len) {
        int n = gzread(gz, out + got, (int)(out_len - got));
        if (n <= 0)
            break;
        got += (uint32_t)n;
    }
    gzclose(gz);
    return got == out_len ? 0 : -1;
}

static void fwif_wr32(uint32_t off, uint32_t v) {
    put_le32(_fwif + off, v);
}
static void fwif_wr64(uint32_t off, uint64_t v) {
    put_le64(_fwif + off, v);
}

static void setup_fwif_config(void) {
    uint8_t* cfg = _fwif + FWIF_FWCFG_OFF;

    put_le32(cfg + 0, 0);      /* version */
    cfg[4] = 1;                /* CE PM disabled (copy engine has no power domain) */
    cfg[8] = 0xff;             /* umdCeQueueBitmap */

    for (uint32_t i = 0; i < 72u; i++)
        put_le64(cfg + 16u + i * 8u,
                0xa000e00000ULL + (uint64_t)i * 0x100ULL);

    put_le64(cfg + 0x1a50, _slc_pa);       /* OB dummy read page */
    put_le64(cfg + 0x1a58, 0xe0ffe00000ULL);
    put_le64(cfg + 0x1a60, 0xda00000000ULL);
    put_le64(cfg + 0x1a68, 0xe000000000ULL);
    put_le64(cfg + 0x1a70, 0xec00000000ULL);
    put_le64(cfg + 0x1a78, 0xec40000000ULL);
    put_le64(cfg + 0x1a80, 0xb000000000ULL);
    put_le64(cfg + 0x1a88, 0xeb00000000ULL);
    put_le32(cfg + 0x1a90, 0xfff80000u);

    fwif_wr32(FWIF_SOC_TIMER_OFF, 25000000u);
    fwif_wr32(FWIF_GPU_FREQ_OFF, 1600000000u);
}

static void setup_fwif_queues(void) {
    fwif_wr64(FWIF_WATCHDOG_OFF,
            (uint64_t)_fw_meta_addr + _watchdog_off);
    fwif_wr64(FWIF_CCB_QUEUE_OFF,
            (uint64_t)_fw_meta_addr + _ccb_queue_off);
    fwif_wr64(32, 0);                         /* ccbFastQueueArrayAddr */
    fwif_wr64(40, 0);                         /* levelQueueArrayFecAddr */
    fwif_wr64(48, 0);                         /* levelQueueArrayMetaAddr */
    fwif_wr64(56, 0);                         /* nodeQueueArrayAddr */
    fwif_wr32(64, CCB_QUEUE_NUM);
    fwif_wr32(68, 0);
    fwif_wr32(72, 0);
    fwif_wr32(76, 0);
    fwif_wr32(80, 0);

    fwif_wr64(FWIF_TRACE_ADDR_OFF,
            (uint64_t)_fw_meta_addr + _trace_off);
    fwif_wr64(FWIF_META_PERF_OFF,
            (uint64_t)_fw_meta_addr + _perf_off);
    fwif_wr32(FWIF_META_PERF_NUM, 1);
    fwif_wr64(FWIF_FAULT_BUF_OFF,
            (uint64_t)_fw_meta_addr + _fault_off);
    fwif_wr64(FWIF_GPU_UTIL_OFF,
            (uint64_t)_fw_meta_addr + _util_off);
}

static int setup_fw_mmu(void) {
    if ((_fw_pt_pa & (GPA_PAGE_SIZE - 1u)) != 0)
        return -1;

    /* MTMMU v4 (M1000): 3-level table, 40-bit VA.
     *   level 2 PCE: 1024 x 4B entries, VA bits [39:30]
     *   level 1 PDE:  512 x 8B entries, VA bits [29:21]
     *   level 0 PTE:  512 x 8B entries, VA bits [20:12]
     * PCE stores PFN in bits [31:4] with flag bit0; PDE stores the
     * next-table PA directly in bits [39:5]; PTE stores the page PA
     * with the sysmem protection/coherence bits. */
    uint64_t va = FW_DEV_VA_BASE;
    uint32_t pce_idx = (uint32_t)((va >> 30) & 0x3ffu);
    uint32_t pde_idx = (uint32_t)((va >> 21) & 0x1ffu);
    uint32_t pte_idx = (uint32_t)((va >> 12) & 0x1ffu);
    uint32_t pages = (_init_size + (uint32_t)GPA_PAGE_SIZE - 1u) /
            (uint32_t)GPA_PAGE_SIZE;
    uint32_t tables = (pte_idx + pages + 511u) / 512u;
    uint64_t pde_pa = _fw_pt_pa + 0x1000u;

    uint32_t* pce = (uint32_t*)_fw_pt;
    uint64_t* pde = (uint64_t*)(_fw_pt + 0x1000u);

    if (tables == 0 || tables > 6u || pde_idx + tables > 512u)
        return -1;

    pce[pce_idx] = (uint32_t)(((pde_pa >> 12) & 0x0fffffffu) << 4) | 1u;

    for (uint32_t t = 0; t < tables; t++) {
        uint64_t pte_pa = _fw_pt_pa + (2u + t) * 0x1000u;
        uint64_t* pte = (uint64_t*)(_fw_pt + (2u + t) * 0x1000u);
        pde[pde_idx + t] = (pte_pa & MTMMU_ADDR_MASK) | 1u;
        for (uint32_t i = 0; i < 512u; i++) {
            uint32_t page = t * 512u + i;
            if (page >= pages)
                break;
            uint64_t pa = _init_pa + (uint64_t)page * GPA_PAGE_SIZE;
            pte[i] = (pa & MTMMU_ADDR_MASK) | MTMMU_PTE_SYSMEM_PROT;
        }
    }
    dmb();
    return 0;
}

static void setup_mtext_info(void) {
    memset(_mtext, 0, MTEXT_INFO_SIZE);
    put_le64(_mtext + MTEXT_FWINIT_VA_OFF,
            FW_DEV_VA_BASE + _fwif_off);
    put_le64(_mtext + MTEXT_CCB_QUEUE_VA_OFF,
            FW_DEV_VA_BASE + _ccb_queue_off);
    dmb();
}

static void meta_reset_sequence(void) {
    wr64(0x630, 0x1249249249249249ULL); (void)rd64(0x630);
    wr64(0x630, 0x36db6db6db6db6dbULL); (void)rd64(0x630);
    wr64(0x630, 0x7fffffffffffffffULL); (void)rd64(0x630);

    wr32(0x650, 0xffffffffu); (void)rd32(0x650);
    wr32(0x640, 0xffffffffu); (void)rd32(0x640);

    wr64(0x100, 0x0000386000000800ULL); (void)rd64(0x100);
    wr64(0x100, 0x00003860000088f2ULL); (void)rd64(0x100);
    wr64(0x100, 0x00000020000080f2ULL); (void)rd64(0x100);
    wr64(0x100, 0x0000002000000000ULL); (void)rd64(0x100);

    wr32(0x640, 0); (void)rd32(0x640);
    wr32(0x650, 0); (void)rd32(0x650);

    wr64(0x630, 0x36db6db6db6db6dbULL); (void)rd64(0x630);
    wr64(0x630, 0x1249249249249249ULL); (void)rd64(0x630);
    wr64(0x630, 0); (void)rd64(0x630);
    (void)rd64(0x100);
}

static int start_firmware(void) {
    fwif_wr32(4, 0);
    dmb();
    wr32(0xa100, 0);
    (void)rd32(0xa100);
    dmb();

    meta_reset_sequence();

    wr32(0xbf8, 1);
    dmb();
    wr64(0xb50, 0);
    dmb();

    /* MMU/range bases written by the vendor driver before release. */
    wr64(0xe350, 0);
    wr64(0xe358, 0);
    wr64(0xe360, 0);
    wr64(0xe368, 0x3ffff80000ULL);
    /* enable_cache_snooping default (2) selects the AXI ACE snoop value. */
    wr64(0xe328, 0x0202020202020202ULL);
    wr64(0xe320, 0x78ff2ULL);

    /* Kernel GPU MMU page table root (RGXInitBIF). */
    wr32(0xe140, 0);
    (void)rd32(0xe140);
    wr32(0xe148, (uint32_t)((_fw_pt_pa >> GPA_PAGE_SHIFT) & 0x0fffffffu));
    dmb();

    usleep(3);
    wr64(0x100, 0);
    (void)rd64(0x100);
    usleep(3);
    _diag.mmu_root_lo = rd32(0xe140);
    _diag.mmu_root_hi = rd32(0xe148);

    uint64_t t0 = kernel_tic_ms(0);
    for (uint32_t i = 0; i < 20000u; i++) {
        uint32_t v = le32(_fwif + 4);
        _diag.fw_status = v;
        if ((v & 0xffu) == 0x4du)
            return 0;
        if (kernel_tic_ms(0) - t0 > 1000u) {
            _diag.boot_stage = rd32(0x870);
            break;
        }
        if ((i & 7u) == 0u)
            usleep(50);
    }
    if (_diag.boot_stage == 0)
        _diag.boot_stage = rd32(0x870);
    return -1;
}

static int submit_ccb(uint32_t cmd, const mtfw_submission_para_t* para,
        uint32_t timeout_ms, int use_mmu_root, uint32_t queue_idx) {
    if (!_inited)
        return -1;

    uint8_t* q = _init + _ccb_queue_off + queue_idx * CCB_QUEUE_STRIDE;
    uint32_t wr = le32(q + CCB_REQ_CTRL_OFF + 0);
    uint32_t rd = le32(q + CCB_REQ_CTRL_OFF + 8);
    uint32_t next_wr = (wr + 1u) & 0xffu;
    if (next_wr == rd)
        return -2;

    uint8_t* item_mem = _init + FW_ITEM_POOL_OFF;
    memset(item_mem, 0, CCB_ITEM_SIZE);
    mtfw_ccb_item_t* item = (mtfw_ccb_item_t*)item_mem;
    item->flags = 0;
    item->attribute = 0;
    item->submission_cmd = cmd;
    item->priority = 0;
    item->ccb_item_token = _next_token++;
    item->host_private_data = 0x20000000ULL | item->ccb_item_token;
    item->frame_id = 0;
    item->cb_id = 0;
    item->process_id = (uint32_t)getpid();
    if (para != NULL)
        memcpy(item->para, para, sizeof(*para));
    if (use_mmu_root == 1) {
        mtfw_submission_para_t* p = (mtfw_submission_para_t*)item->para;
        p->page_table_root = (uint32_t)_root_pt_pa;
        p->page_table_hi = (uint32_t)(_root_pt_pa >> 32);
        p->page_table_generation = 1;
        p->submission_queue_id = 1;
        p->flags = 0;
        p->submission_addr = 0;
        p->submission_size = 0;
        p->doorbell_id = 0;
    }
    dmb();

    put_le64(q + wr * 8u,
            (uint64_t)_fw_meta_addr + FW_ITEM_POOL_OFF);
    dmb();
    put_le32(q + CCB_REQ_CTRL_OFF + 0, next_wr);
    dmb();

    wr32(0xb00, queue_idx);
    (void)rd32(0xb00);
    dmb();

    uint64_t t0 = kernel_tic_ms(0);
    for (;;) {
        uint32_t rwr = le32(q + CCB_RESP_CTRL_OFF + 0);
        uint32_t rrd = le32(q + CCB_RESP_CTRL_OFF + 8);
        _diag.resp_wr_idx = rwr;
        _diag.resp_rd_idx = rrd;
        if (rwr != rrd) {
            mtfw_ccb_resp_t resp;
            memcpy(&resp, q + CCB_RESP_Q_OFF + rrd * CCB_RESP_ENTRY_SZ,
                    sizeof(resp));
            _diag.resp_value = resp.resp_value;
            _diag.resp_token = resp.ccb_item_token;
            if (resp.host_private_data == item->host_private_data) {
                put_le32(q + CCB_RESP_CTRL_OFF + 8, (rrd + 1u) & 0xffu);
                dmb();
                return resp.resp_value == 0 ? 0 : -3;
            }
            put_le32(q + CCB_RESP_CTRL_OFF + 8, (rrd + 1u) & 0xffu);
            dmb();
        }
        if (kernel_tic_ms(0) - t0 > timeout_ms)
            return -4;
        usleep(50);
    }
}

int bsp_gpu_init(const char* fw_path) {
    if (_inited)
        return 0;
    memset(&_diag, 0, sizeof(_diag));
    _diag.err = -1;

    if (fw_path == NULL)
        fw_path = "/etc/firmware/mthreads/mtfw-gen2_1.bin";

    ewokos_addr_t map = syscall3(SYS_MEM_MAP,
            (ewokos_addr_t)GPU_CFG_VA, (ewokos_addr_t)GPU_CFG_PA,
            (ewokos_addr_t)GPU_WINDOW_SIZE);
    if (map != (ewokos_addr_t)GPU_CFG_VA) {
        fail(1, -1);
        return -1;
    }
    _regs = (volatile uint8_t*)(uintptr_t)GPU_CFG_VA;

    for (uint32_t i = 0; i < 8u; i++)
        _diag.cfg_regs[i] = rd32(i * 4u);
    _diag.daa_reg = *(volatile uint32_t*)(uintptr_t)(_regs + GPU_DAA_OFF);
    _diag.misc_reg = *(volatile uint32_t*)(uintptr_t)(_regs + GPU_MISC_OFF);

    uint8_t* fw = NULL;
    uint32_t fw_len = 0;
    if (read_file_all(fw_path, &fw, &fw_len) != 0) {
        fail(2, -1);
        return -1;
    }
    _diag.fw_size = fw_len;

    if (fw_len != FW_RAW_SIZE) {
        fail(3, -1);
        free(fw);
        return -1;
    }

    _fwif_off = FW_RAW_SIZE;
    _ccb_queue_off = _fwif_off + FWIF_SIZE;
    _trace_off = 0x11d030u;
    _perf_off = 0x14d5a8u;
    _fault_off = 0x2355c0u;
    _util_off = 0x23c818u;
    _watchdog_off = 0x23ccf8u;
    _fw_meta_addr = ((uint32_t)FW_DEV_VA_BASE + 0x50000000u) |
            0x80000000u;

    _init_size = FW_MEM_SIZE;
    _init = (uint8_t*)dma_alloc_mem(_init_size, &_init_pa);
    _mtext = (uint8_t*)dma_alloc_mem(0x1000u, &_mtext_pa);
    _root_pt = (uint32_t*)dma_alloc_mem(0x4000u, &_root_pt_pa);
    _fw_pt = (uint8_t*)dma_alloc_mem(0x8000u, &_fw_pt_pa);
    uint64_t slc_va_pa = 0;
    uint8_t* slc_va = (uint8_t*)dma_alloc_mem(0x4000u, &slc_va_pa);
    if (_init == NULL || _mtext == NULL ||
            _root_pt == NULL || _fw_pt == NULL || slc_va == NULL) {
        fail(4, -1);
        free(fw);
        return -1;
    }
    _slc_pa = slc_va_pa;
    memset(_init, 0, _init_size);
    memset(_mtext, 0, 0x1000u);
    memset(_root_pt, 0, 0x4000u);
    memset(_fw_pt, 0, 0x8000u);
    memset(slc_va, 0, 0x4000u);

    _fwif = _init + _fwif_off;
    _fwif_pa = _init_pa + _fwif_off;

    _diag.fwif_pa = _fwif_pa;
    _diag.init_pa = _init_pa;
    _diag.coremem_pa = _fwif_pa + FWIF_COREMEM_OFF;
    _diag.item_pa = _init_pa + FW_ITEM_POOL_OFF;
    _diag.mtext_pa = _mtext_pa;
    _diag.mmu_pt_pa = _fw_pt_pa;
    _diag.fw_meta_addr = _fw_meta_addr;

    memcpy(_init, fw, fw_len);
    free(fw);

    setup_fwif_queues();
    setup_fwif_config();
    setup_mtext_info();
    if (setup_fw_mmu() != 0) {
        fail(6, -1);
        return -1;
    }
    dmb();

    /* DAA SID init: bits [15:8] = 5. */
    uint32_t sid = *(volatile uint32_t*)(uintptr_t)(_regs + GPU_DAA_OFF + 0x500);
    sid = (sid & ~(0xffffu << 8)) | (5u << 8);
    *(volatile uint32_t*)(uintptr_t)(_regs + GPU_DAA_OFF + 0x500) = sid;

    /* M1000 GPU subsystem SoC/USC timers must run for the Meta firmware. */
    wr32(GPU_MISC_OFF + 0, 1);
    wr32(GPU_MISC_OFF + 4, 1);
    dmb();
    _diag.misc_reg = rd32(GPU_MISC_OFF);

    /* Firmware reads MTEXT_INFO through regs+0x800. */
    wr64(0x800, _mtext_pa);
    dmb();

    if (start_firmware() != 0) {
        fail(8, -1);
        return -1;
    }

    _inited = 1;
    _diag.stage = 9;
    _diag.err = 0;
    return 0;
}

int bsp_gpu_submit_nop(uint32_t timeout_ms) {
    return submit_ccb(CMD_NOP, NULL, timeout_ms, 0, 0);
}

int bsp_gpu_submit_gpu_nop(uint32_t timeout_ms) {
    mtfw_submission_para_t para;
    memset(&para, 0, sizeof(para));
    memset(_root_pt, 0, 0x4000u);
    /* GPU_NOP is a UQ submission; m1000 queues map UQ to slot 2. */
    return submit_ccb(CMD_GPU_NOP, &para, timeout_ms, 1, 2);
}

/* --- M1000 user-memory page tables + GPU job bundles --- */
static uint8_t* _u_root;
static uint8_t* _u_pool;
static uint64_t _u_root_pa;
static uint64_t _u_pool_pa;
static uint32_t _u_pages;
static uint64_t _u_pte_prot = MTMMU_PTE_USER_PROT;
#define UPT_POOL_PAGES 255u
#define GPU_BUNDLE_MAX 160u

#define GPU_BUNDLE_ROOT_SIZE 0x100000u

typedef struct {
    uint64_t gpu_va;
    uint32_t size;
    uint8_t* va;
    uint64_t pa;
} gpu_bundle_bo_t;

static gpu_bundle_bo_t _bos[GPU_BUNDLE_MAX];
static uint32_t _bo_count;
static int _bundle_loaded;

static void* upt_table_from_pa(uint64_t pa) {
    return _u_pool + (uint32_t)(pa - _u_pool_pa);
}

static void* upt_new_table(void) {
    if (_u_pages >= UPT_POOL_PAGES)
        return NULL;
    void* p = _u_pool + _u_pages * GPA_PAGE_SIZE;
    _u_pages++;
    memset(p, 0, GPA_PAGE_SIZE);
    dmb();
    return p;
}

static int upt_map_range(uint64_t va, uint64_t pa, uint64_t size) {
    uint32_t* pce = (uint32_t*)_u_root;
    for (uint64_t off = 0; off < size; off += GPA_PAGE_SIZE) {
        uint64_t v = va + off;
        uint64_t p = pa + off;
        uint32_t pce_i = (uint32_t)((v >> 30) & 0x3ffu);
        uint32_t pde_i = (uint32_t)((v >> 21) & 0x1ffu);
        uint32_t pte_i = (uint32_t)((v >> 12) & 0x1ffu);
        uint64_t pde_pa;
        if ((pce[pce_i] & 1u) == 0) {
            void* t = upt_new_table();
            if (t == NULL) return -1;
            pde_pa = _u_pool_pa + (uint64_t)((uint8_t*)t - _u_pool);
            pce[pce_i] = (uint32_t)(((pde_pa >> 12) & 0x0fffffffu) << 4) | 1u;
        } else {
            pde_pa = (uint64_t)((pce[pce_i] >> 4) & 0x0fffffffu) << 12;
        }
        uint64_t* pde = (uint64_t*)upt_table_from_pa(pde_pa);
        uint64_t pte_pa;
        if ((pde[pde_i] & 1u) == 0) {
            void* t = upt_new_table();
            if (t == NULL) return -1;
            pte_pa = _u_pool_pa + (uint64_t)((uint8_t*)t - _u_pool);
            pde[pde_i] = (pte_pa & MTMMU_ADDR_MASK) | 1u;
        } else {
            pte_pa = pde[pde_i] & MTMMU_ADDR_MASK;
        }
        uint64_t* pte = (uint64_t*)upt_table_from_pa(pte_pa);
        pte[pte_i] = (p & MTMMU_ADDR_MASK) | _u_pte_prot;
    }
    dmb();
    return 0;
}

static const char* skip_ws(const char* p) {
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')
        p++;
    return p;
}

static int parse_dec(const char** pp, uint32_t* out) {
    const char* p = skip_ws(*pp);
    uint32_t v = 0;
    int n = 0;
    while (*p >= '0' && *p <= '9') {
        v = v * 10u + (uint32_t)(*p - '0');
        p++; n++;
    }
    if (n == 0)
        return -1;
    *pp = p;
    *out = v;
    return 0;
}

static int parse_hex64(const char** pp, uint64_t* out) {
    const char* p = skip_ws(*pp);
    uint64_t v = 0;
    int n = 0;
    for (;;) {
        char c = *p;
        uint32_t d;
        if (c >= '0' && c <= '9') d = (uint32_t)(c - '0');
        else if (c >= 'a' && c <= 'f') d = (uint32_t)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') d = (uint32_t)(c - 'A' + 10);
        else break;
        v = (v << 4) | d;
        p++; n++;
    }
    if (n == 0)
        return -1;
    *pp = p;
    *out = v;
    return 0;
}

int bsp_gpu_bundle_load(const char* dir, uint64_t pte_prot) {
    if (!_inited)
        return -10;
    if (_bundle_loaded)
        return 0;
    _u_pte_prot = pte_prot ? pte_prot : MTMMU_PTE_USER_PROT;
    _u_root = (uint8_t*)dma_alloc_mem(GPU_BUNDLE_ROOT_SIZE, &_u_root_pa);
    if (_u_root == NULL)
        return -11;
    _u_pool = _u_root + GPA_PAGE_SIZE;
    _u_pool_pa = _u_root_pa + GPA_PAGE_SIZE;
    _u_pages = 0;
    _bo_count = 0;
    memset(_u_root, 0, GPU_BUNDLE_ROOT_SIZE);

    char mpath[160];
    snprintf(mpath, sizeof(mpath), "%s/manifest.txt", dir);
    uint8_t* mbuf = NULL;
    uint32_t mlen = 0;
    if (read_file_all(mpath, &mbuf, &mlen) != 0)
        return -12;

    const char* p = (const char*)mbuf;
    const char* endp = p + mlen;
    int rc = 0;
    while (p < endp) {
        p = skip_ws(p);
        if (p >= endp)
            break;
        if (*p == '#') {
            while (p < endp && *p != '\n') p++;
            continue;
        }
        uint32_t idx = 0;
        uint64_t va = 0, size = 0;
        if (parse_dec(&p, &idx) != 0 || parse_hex64(&p, &va) != 0 ||
                parse_hex64(&p, &size) != 0 || size == 0) {
            rc = -13;
            break;
        }
        while (p < endp && *p != '\n') p++;
        if (idx >= GPU_BUNDLE_MAX || _bo_count >= GPU_BUNDLE_MAX) {
            rc = -14;
            break;
        }
        uint8_t* va_ptr = NULL;
        uint64_t pa = 0;
        va_ptr = (uint8_t*)dma_alloc_mem((uint32_t)size, &pa);
        if (va_ptr == NULL) {
            rc = -15;
            break;
        }
        char path[160];
        snprintf(path, sizeof(path), "%s/bo_%03u.bin.gz", dir, idx);
        if (read_gz_file(path, va_ptr, (uint32_t)size) != 0) {
            rc = -16;
            break;
        }
        if (upt_map_range(va, pa, size) != 0) {
            rc = -17;
            break;
        }
        _bos[_bo_count].gpu_va = va;
        _bos[_bo_count].size = (uint32_t)size;
        _bos[_bo_count].va = va_ptr;
        _bos[_bo_count].pa = pa;
        _bo_count++;
    }
    free(mbuf);
    dmb();
    if (rc != 0)
        return rc;
    _bundle_loaded = 1;
    return 0;
}

void* bsp_gpu_bundle_bo(uint64_t gpu_va) {
    for (uint32_t i = 0; i < _bo_count; i++) {
        uint64_t base = _bos[i].gpu_va;
        if (gpu_va >= base && gpu_va - base < _bos[i].size)
            return _bos[i].va + (uint32_t)(gpu_va - base);
    }
    return NULL;
}

int bsp_gpu_bundle_submit(uint64_t submission_va, uint32_t submission_size,
        uint32_t queue_slot, uint32_t timeout_ms) {
    if (!_bundle_loaded)
        return -1;
    mtfw_submission_para_t para;
    memset(&para, 0, sizeof(para));
    para.page_table_root = (uint32_t)_u_root_pa;
    para.page_table_hi = (uint32_t)(_u_root_pa >> 32);
    para.page_table_generation = 1;
    para.submission_queue_id = 0;
    para.flags = 0;
    para.submission_addr = submission_va;
    para.submission_size = submission_size;
    para.doorbell_id = 0;
    dmb();
    return submit_ccb(CMD_GPU_CDM, &para, timeout_ms, 2, queue_slot);
}

/* Remap an existing bundle GPU VA range to a different physical buffer.
   Used by the portablegl GPU back end to point the captured kernel's fixed
   buffer VAs at client render targets / vertex / texture canvases. */
int bsp_gpu_bundle_remap(uint64_t gpu_va, uint64_t phy, uint64_t size) {
    if (!_bundle_loaded || phy == 0 || size == 0)
        return -1;
    if ((gpu_va & (GPA_PAGE_SIZE - 1u)) != 0 || (phy & (GPA_PAGE_SIZE - 1u)) != 0)
        return -2;
    return upt_map_range(gpu_va, phy, size);
}

const bsp_gpu_diag_t *bsp_gpu_diag(void) {
    return &_diag;
}
