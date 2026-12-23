#!/usr/bin/env python3
import os
from pathlib import Path
import platform
import subprocess
import tempfile

bsp = Path(__file__).resolve().parents[2] / "system/libs/bsp"
source = (bsp / "src/nvme.c").read_text()
# Host simulation checks queue semantics, not x86 DMA ordering or hardware.
if platform.machine() not in ("x86_64", "AMD64"):
    source = source.replace('__asm__ volatile("mfence" ::: "memory");',
                            '__atomic_thread_fence(__ATOMIC_SEQ_CST);')
    source = source.replace('__asm__ volatile("pause");', '(void)0;')

headers = {
    "bsp/x86_pio.h": """
#include <stdint.h>
static inline uint32_t x86_inl(uint16_t p) { (void)p; return 0xffffffffu; }
static inline void x86_outl(uint16_t p, uint32_t v) { (void)p; (void)v; }
static inline uint32_t x86_pci_read32(uint8_t b, uint8_t d, uint8_t f, uint8_t o) {
    (void)b; (void)d; (void)f; (void)o; return 0xffffffffu;
}
static inline void x86_pci_write16(uint8_t b, uint8_t d, uint8_t f, uint8_t o, uint16_t v) {
    (void)b; (void)d; (void)f; (void)o; (void)v;
}
""",
    "sysinfo.h": "#include <stdint.h>\ntypedef uintptr_t ewokos_addr_t;\n",
    "ewoksys/ewokdef.h": "#include <stdint.h>\n",
    "ewoksys/syscall.h": """
#include <stdint.h>
#define SYS_MEM_MAP_NOCACHE 1
static inline uintptr_t syscall3(int n, uintptr_t a, uintptr_t b, uintptr_t c) {
    (void)n; (void)a; (void)b; (void)c; return 0;
}
""",
    "ewoksys/mmio.h": """
#include <stdint.h>
uint32_t get32(uintptr_t a);
void put32(uintptr_t a, uint32_t v);
""",
    "ewoksys/dma.h": """
#include <stdlib.h>
#include <stdint.h>
static inline void *dma_alloc(uint32_t n) { return malloc(n); }
static inline void *dma_alloc_cached(uint32_t n) { return malloc(n); }
static inline uintptr_t dma_phy_addr(uintptr_t a) { return a; }
""",
    "ewoksys/klog.h": "#define klog(...) ((void)0)\n#define slog(...) ((void)0)\n",
    "ewoksys/proc.h": "",
    "ewoksys/kernel_tic.h": """
#include <stdint.h>
static inline int32_t kernel_tic_nsec(uint64_t* nsec) {
    static uint64_t t = 0;
    t += 200000ULL;
    *nsec = t;
    return 0;
}
""",
}

harness = r'''
#include <assert.h>
#include <stdio.h>
#include "nvme.c"

static uint8_t regs[0x4000];
static uint8_t queues[0x10000] __attribute__((aligned(4096)));
static int submitted;
static int mode;
static int32_t (*flush_callback)(void);
static nvme_cmd_t last;

uint32_t get32(uintptr_t a) { return *(uint32_t *)a; }
void put32(uintptr_t a, uint32_t v) {
    *(uint32_t *)a = v;
    if (a == (uintptr_t)regs + 0x1008) {
        last = _nv.iosq[(v + IOQ_SIZE - 1) % IOQ_SIZE];
        submitted++;
        if (mode != 3)
            _nv.iocq[_nv.iocq_head].dw3 =
                (mode == 1 ? (uint16_t)(last.cid + 1) : last.cid) |
                ((uint32_t)_nv.iocq_phase << 16) |
                (mode == 2 ? 1u << 17 : 0);
    }
    if (a == (uintptr_t)regs + 0x1000) {
        last = _nv.asq[(v + ASQ_SIZE - 1) % ASQ_SIZE];
        submitted++;
        _nv.acq[_nv.acq_head].dw3 =
            (mode == 1 ? (uint16_t)(last.cid + 1) : last.cid) |
            ((uint32_t)_nv.acq_phase << 16) |
            (mode == 2 ? 1u << 17 : 0);
    }
}
int usleep(useconds_t us) { (void)us; return 0; }
int32_t sd_init_ex(sd_init_func init, sd_read_sector_func rd,
        sd_read_sectors_func rds, sd_write_sector_func wr,
        sd_write_sectors_func wrs, sd_flush_func flush) {
    (void)init; (void)rd; (void)rds; (void)wr; (void)wrs;
    flush_callback = flush;
    return 0;
}
static void reset(void) {
    memset(&_nv, 0, sizeof(_nv));
    memset(regs, 0, sizeof(regs));
    memset(queues, 0, sizeof(queues));
    _nv.regs = regs;
    _nv.qmem = queues;
    _nv.qmem_phys = (uintptr_t)queues;
    _nv.asq = (nvme_cmd_t *)(queues + ASQ_OFF);
    _nv.acq = (nvme_cq_entry_t *)(queues + ACQ_OFF);
    _nv.iosq = (nvme_cmd_t *)(queues + IOSQ_OFF);
    _nv.iocq = (nvme_cq_entry_t *)(queues + IOCQ_OFF);
    _nv.bounce = queues + DATA_OFF;
    _nv.bounce_phys = (uintptr_t)(queues + DATA_OFF);
    _nv.acq_phase = _nv.iocq_phase = 1;
    _nv.stride = 4;
    _nv.lba_shift = 9;
    _nv.nsze = 32;
    _nv.xfer_pages = PRP_PAGES_MAX;
    _nv.ready = true;
    submitted = mode = 0;
    next_cid = 1;
}
int main(void) {
    uint8_t data[4096];
    reset();
    assert(sizeof(nvme_cmd_t) == 64);
    assert(sizeof(nvme_cq_entry_t) == 16);
    assert(bsp_nvme_init() == 0 && flush_callback == bsp_nvme_flush);
    for (int i = 0; i < IOQ_SIZE; i++) {
        assert(bsp_nvme_flush() == 0);
        assert(last.opcode == 0 && last.nsid == 1 && last.cid == i + 1);
        assert(!last.prp1 && !last.prp2 && !last.cdw10 && !last.cdw12);
    }
    assert(submitted == IOQ_SIZE && _nv.iocq_head == 0 && _nv.iocq_phase == 0);
    reset();
    next_cid = 65535;
    assert(bsp_nvme_flush() == 0 && last.cid == 65535);
    assert(bsp_nvme_flush() == 0 && last.cid == 0);
    reset();
    mode = 2;
    assert(bsp_nvme_flush() == -1 && _nv.ready && _nv.iocq_head == 1);
    reset();
    mode = 1;
    assert(bsp_nvme_flush() == -1 && !_nv.ready && _nv.iocq_head == 0);
    assert(bsp_nvme_flush() == -1 && submitted == 1);
    reset();
    mode = 3;
    assert(bsp_nvme_flush() == -1 && !_nv.ready);
    _nv.iocq[0].dw3 = 1 | (1u << 16);
    assert(bsp_nvme_flush() == -1 && submitted == 1);
    reset();
    assert(bsp_nvme_read(32, data, 1) == -1 && !submitted);
    assert(bsp_nvme_read(UINT64_MAX, data, 1) == -1 && !submitted);
    assert(bsp_nvme_read(31, data, 2) == -1 && !submitted);
    assert(bsp_nvme_read(31, data, 1) == 1 && submitted == 1);
    reset();
    memset(data, 0xa5, sizeof(data));
    assert(bsp_nvme_write(0, data, 8) == 8);
    assert(last.opcode == 1 && last.cdw12 == 7 && last.prp1 == (uintptr_t)queues + DATA_OFF);
    assert(memcmp(queues + DATA_OFF, data, sizeof(data)) == 0);
    reset();
    _nv.nsze = 65536;
    uint64_t fake_phys = 0x2000000ULL;
    assert(bsp_nvme_read_phys(16, NULL, fake_phys, 256) == 256);
    assert(last.opcode == 2 && last.cdw12 == 255);
    assert(last.prp1 == fake_phys && last.prp2 == (uint64_t)(uintptr_t)(queues + PRP_OFF));
    {
        uint64_t* list = (uint64_t*)(queues + PRP_OFF);
        for(int i = 0; i < 31; i++)
            assert(list[i] == fake_phys + (uint64_t)(i + 1) * 4096ULL);
    }
    reset();
    _nv.nsze = 65536;
    assert(bsp_nvme_read_phys(16, NULL, fake_phys, 16) == 16);
    assert(last.prp1 == fake_phys && last.prp2 == fake_phys + 4096ULL && last.cdw12 == 15);
    reset();
    nvme_cmd_t c = {0};
    c.cid = 77;
    uint16_t status = 0;
    for (int i = 0; i < 12; i++)
        assert(admin_submit(&c, &status) == 0 && !status);
    assert(_nv.acq_head == 0 && _nv.acq_phase == 0);
    reset();
    mode = 1;
    assert(admin_submit(&c, &status) == -1 && _nv.acq_head == 0);
    reset();
    mode = 2;
    assert(admin_submit(&c, &status) == -1 && status == 1 && _nv.acq_head == 1);
    for (uint32_t page = 4096; page <= 65536; page *= 2)
        for (uint32_t bump = 0; bump < page; bump += 1)
            assert(page * 6 + DATA_SIZE - bump >= page * 5 + DATA_SIZE);
    puts("PASS: NVMe flush registration/opcode/status/CID/wrap/timeout/bounds/DMA layout (host simulation)");
    return 0;
}
'''

with tempfile.TemporaryDirectory(prefix="strix-nvme-") as directory:
    root = Path(directory)
    for name, text in headers.items():
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    (root / "nvme.c").write_text(source)
    (root / "test.c").write_text(harness)
    binary = root / "test"
    subprocess.run([os.environ.get("CC", "clang"), "-std=c99", "-D_DEFAULT_SOURCE",
                    "-O2", "-g", "-fsanitize=address,undefined", "-Werror=implicit-function-declaration",
                    "-I", str(root), "-I", str(bsp / "include"),
                    "-I", str(bsp.parents[5] / "system/basic/libs/sd/include"),
                    str(root / "test.c"), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True, timeout=30)
