#!/usr/bin/env python3
import os
from pathlib import Path
import subprocess
import tempfile

board = Path(__file__).resolve().parents[2]
bsp = board / "system/libs/bsp"
repo = board.parents[2]
source = (bsp / "src/bsp_aqc113.c").read_text()
old_read = "static uint32_t rd32(uint32_t off) { return *(volatile uint32_t *)(_regs + off); }"
old_write = "static void wr32(uint32_t off, uint32_t v) { *(volatile uint32_t *)(_regs + off) = v; }"
assert old_read in source and old_write in source
source = source.replace(old_read, "uint32_t test_read(uint32_t);\nstatic uint32_t rd32(uint32_t o) { return test_read(o); }")
source = source.replace(old_write, "void test_write(uint32_t,uint32_t);\nstatic void wr32(uint32_t o,uint32_t v) { test_write(o,v); }")
headers = {
    "bsp/x86_pio.h": """
#include <stdint.h>
uint32_t x86_pci_read32(uint8_t,uint8_t,uint8_t,uint8_t);
void x86_pci_write16(uint8_t,uint8_t,uint8_t,uint8_t,uint16_t);
""",
    "sysinfo.h": "#include <stdint.h>\ntypedef uintptr_t ewokos_addr_t;\n",
    "ewoksys/syscall.h": """
#include <stdint.h>
#include <syscalls.h>
uintptr_t syscall3(int,uintptr_t,uintptr_t,uintptr_t);
""",
    "ewoksys/mmio.h": "",
    "ewoksys/dma.h": """
#include <stdint.h>
uintptr_t dma_alloc(uint32_t);
uintptr_t dma_phy_addr(uintptr_t);
""",
    "ewoksys/klog.h": "#define klog(...) ((void)0)\n",
}
harness = r'''
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "aqc.c"
static uint32_t regs[0x20000/4];
static bool bad_transaction, bad_ack, busy_sem;
static bool boot_hang, boot_timeout, boot_failed, host_boot;
static uint16_t device_id;
static uint32_t reads, writes, sleeps, ack_count, mpi_reads, reset_count;
static void *raw;
uint32_t x86_pci_read32(uint8_t b,uint8_t d,uint8_t f,uint8_t o) {
    assert(!b && !d && !f);
    if (!o) return ((uint32_t)device_id << 16) | 0x1d6a;
    if (o == 4) return 0;
    if (o == 0x10) return 0x112004;
    assert(o == 0x14); return 0x89;
}
void x86_pci_write16(uint8_t b,uint8_t d,uint8_t f,uint8_t o,uint16_t v) {
    assert(!b && !d && !f && o == 4 && v == 0x406);
}
uintptr_t syscall3(int n,uintptr_t va,uintptr_t pa,uintptr_t size) {
    assert(n == SYS_MEM_MAP_NOCACHE && va == AQC_BAR_VA && pa == 0x8900112000ULL && size == 0x20000);
    return va;
}
uintptr_t dma_alloc(uint32_t size) { assert(size == 0x41000); raw = malloc(size); return (uintptr_t)raw; }
uintptr_t dma_phy_addr(uintptr_t p) { assert(p == (uintptr_t)raw); return 0x10001234; }
uint32_t test_read(uint32_t off) {
    assert(off < 0x20000 && !(off & 3)); reads++;
    if (off == 0x3040) return boot_hang ? 0 : (1u << 24) |
            (boot_failed ? 1u << 28 : boot_timeout ? 0 : 1u << 31);
    if (off == 0xf00) return host_boot ? 1 : 0;
    if (off == 0x13000 && bad_transaction) return 0x10002;
    if (off == 0xe04) return bad_ack ? 1 : 0;
    if (off == GLB_CPU_SEM + 12) return busy_sem ? 0 : 1;
    if (off == MPI_MBOX || off == MPI_RPC || off == MPI_CONTROL || off == MPI_CONTROL2) mpi_reads++;
    return regs[off/4];
}
void test_write(uint32_t off,uint32_t value) {
    assert(off < 0x20000 && !(off & 3)); writes++;
    if (off == 0xe00) ack_count++;
    if (off == 0x3040) { assert(value == 1 && regs[0xf08/4] == 1); reset_count++; }
    assert(off != MPI_CONTROL && off != MPI_CONTROL2);
    regs[off/4] = value;
}
int usleep(useconds_t value) { assert(value == 1 || value == 100 || value == 1000); sleeps++; return 0; }
static void reset(void) {
    free(raw); raw = NULL;
    memset(regs, 0, sizeof(regs));
    _present = false; _is_a2 = true;
    reads = writes = sleeps = ack_count = mpi_reads = reset_count = 0;
    bad_transaction = bad_ack = busy_sem = false;
    boot_hang = boot_timeout = boot_failed = host_boot = false;
    device_id = 0x04c0;
    regs[0x13774/4] = 5 | (16u << 8);
    regs[0x1377c/4] = (4u << 16) | (8u << 24);
    regs[0x12008/4] = 0x03020102;
    regs[0x1200c/4] = 0x0504;
    for (unsigned int i = 0; i < 32; i++) {
        regs[(0x14000+i*16)/4] = 0xdeadbeef;
        regs[(0x14004+i*16)/4] = 0xdeadbeef;
        regs[(0x14008+i*16)/4] = 0xdeadbeef;
    }
}
static void frame(uint16_t status, uint16_t length, uint32_t type) {
    _rx_cur = 0; _rxq_count = 0;
    aqc_rxd_wb_t wb = {0}; wb.status = status; wb.pkt_len = length; wb.type = type;
    memcpy(&_rx_desc[0], &wb, sizeof(wb));
    memset(_rx_buf[0], 0x5a, RX_BUF_SIZE);
}
int main(void) {
    reset();
    assert(aqc113_init() == 0 && _present && ack_count == 2 && !mpi_reads);
    assert(_art_base == 32 && _art_count == 64 && _l2_base == 5);
    for (unsigned int i = 0; i < 32; i++) assert(regs[(0x14000+i*16)/4] == 0xdeadbeef);
    assert(regs[(0x14004+32*16)/4] == 0x7f && (regs[(0x14008+32*16)/4] & 0x7ff) == 1);
    assert((regs[(0x14008+33*16)/4] & 0x7ff) == 0);
    assert((regs[(0x14008+34*16)/4] & 0x7ff) == 0x101);
    assert((regs[0x6ff0/4] & 0xffff) == 0x0ff0);
    assert(regs[(0x5110+5*8)/4] == 0x02030405);
    assert((regs[(0x5114+5*8)/4] & 0x0fc00000) == (1u << 22));
    assert((regs[(0x5114+5*8)/4] & 0xffff) == 0x0201);
    assert((regs[0x5104/4] & 0x800) && regs[0x5284/4] == 0x88a88100);
    assert((regs[0x12018/4] & 0xff01) == 0xff01);
    assert(reset_count == 1 && (regs[0x5100/4] & 1));
    assert((regs[0x7210/4] & 0x0fff01ff) == 0x00ff001e);
    assert((regs[0x7110/4] & 0xffff7fff) == 0xfff00640);
    assert((regs[0x7408/4] & 0x83ff3fff) == 0x10000);
    assert((regs[0x7310/4] & 0x800007ff) == 10);
    assert((regs[0x7900/4] & 0x380) == 0x300 && (regs[0x5700/4] & 0x100));
    assert(!(regs[0x799c/4] & 7) && !(regs[0x5900/4] & 7));
    assert((regs[0x12010/4] & 0x40f) == 0x401 && !(regs[0x12010/4] & 0x800));
    assert((regs[0x5b18/4] & 31) == 2 && (regs[RX_DESC_CTL/4] & DESC_LEN_MSK) == 64);
    assert((_dma_pa & 4095) == 0 && regs[0x7910/4] == 128 && regs[0x5710/4] == 172);
    uint8_t data[RX_MAX_FRAME];
    frame(3, 96, 0); aqc113_poll();
    assert(aqc113_read(data, sizeof(data)) == 96 && data[95] == 0x5a);
    assert(_rx_desc[0].buf_addr == _rx_phys[0] && _rx_desc[0].hdr_addr == 0);
    frame(7, 96, 0); aqc113_poll(); assert(!aqc113_pending_rx());
    frame(3, 96, 0x1000); aqc113_poll(); assert(!aqc113_pending_rx());
    frame(1, 96, 0); aqc113_poll(); assert(!aqc113_pending_rx());
    frame(3, RX_MAX_FRAME+1, 0); aqc113_poll(); assert(!aqc113_pending_rx());
    frame(3, 96, 0); _rxq_count = RXQ_SLOTS; aqc113_poll();
    assert(_rx_cur == 0 && ((aqc_rxd_wb_t *)&_rx_desc[0])->status == 3);
    _rxq_count = 0; aqc113_poll(); assert(aqc113_pending_rx() == 1);
    memset(data, 0xa5, sizeof(data));
    assert(aqc113_write(data, 96) == 96 && !memcmp(_tx_buf[0], data, 96));
    assert(regs[TX_TAIL/4] == 1 && _tx_desc[0].buf_addr == _tx_phys[0]);
    reset(); bad_transaction = true;
    assert(aqc113_init() == -1 && !_present && !raw && !ack_count && sleeps == 10000);
    reset(); bad_ack = true;
    assert(aqc113_init() == -1 && !_present && !raw && sleeps == 50000);
    reset(); regs[0x1377c/4] = 16u << 16;
    assert(aqc113_init() == -1 && !_present && !raw);
    reset(); busy_sem = true;
    assert(aqc113_init() == -1 && !_present && !(regs[RX_DESC_CTL/4] & (1u << 31)));
    reset(); regs[0x12008/4] = regs[0x1200c/4] = 0;
    assert(aqc113_init() == -1 && !_present && !raw);
    reset(); boot_hang = true;
    assert(aqc113_init() == -1 && !_present && !raw && sleeps == 2000 && !ack_count);
    reset(); boot_timeout = true;
    assert(aqc113_init() == -1 && !_present && !raw && sleeps == 20000 && !ack_count);
    reset(); boot_failed = true;
    assert(aqc113_init() == -1 && !_present && !raw && !sleeps && !ack_count);
    reset(); host_boot = true;
    assert(aqc113_init() == -1 && !_present && !raw && !sleeps && !ack_count);
    const uint16_t ids[] = {0x00c0,0x04c0,0x14c0,0x34c0,0x94c0,0x93c0,0x12c0,0x11c0};
    for (unsigned int i = 0; i < sizeof(ids)/sizeof(ids[0]); i++) {
        reset(); device_id = ids[i];
        assert(aqc113_init() == 0 && _is_a2 && !mpi_reads);
        uint32_t rates = ids[i] == 0x11c0 ? 0x0700 : ids[i] == 0x12c0 ? 0x1f00 : 0xff00;
        assert((regs[0x12018/4] & 0xff00) == rates);
    }
    free(raw);
    puts("PASS: AQC113 FW transaction/ACK/ART ownership/filter/queue0/DMA/RX full length/errors/backpressure/TX (host simulation)");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="strix-aqc-") as directory:
    root = Path(directory)
    for name, text in headers.items():
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    (root / "aqc.c").write_text(source)
    (root / "test.c").write_text(harness)
    binary = root / "test"
    subprocess.run([os.environ.get("CC", "clang"), "-std=c99", "-D_DEFAULT_SOURCE", "-O2", "-g",
                    "-fsanitize=address,undefined", "-Werror=implicit-function-declaration",
                    "-I", str(root), "-I", str(bsp / "include"),
                    "-I", str(repo / "kernel/kernel/include"),
                    str(root / "test.c"), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True, timeout=30)
