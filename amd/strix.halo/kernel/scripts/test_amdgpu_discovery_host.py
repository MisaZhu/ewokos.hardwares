#!/usr/bin/env python3
import os
from pathlib import Path
import struct
import subprocess
import tempfile

board = Path(__file__).resolve().parents[2]
bsp = board / "system/libs/bsp"
repo = board.parents[2]

def fixture(binary_version=1, ip_version=4, wide=False):
    offset = 64
    record = lambda hw, major, minor, bases: struct.pack("<H6B", hw, 0, len(bases), major, minor, 1, 0x32) + b"".join(
        struct.pack("<Q" if wide else "<I", value) for value in bases)
    bases = [0x10000, 0x11000, 0x12000]
    if wide:
        bases = [0x12345678C0010000, 0xABCDEF00C0011000, 0x00000000C0012000]
    entries = record(42, 6, 1, bases) + record(11, 11, 5, [0x20000])
    table = bytearray(80)
    struct.pack_into("<IHHIH", table, 0, 0x53445049, ip_version, 84 + len(entries), 0, 1)
    struct.pack_into("<HH", table, 14, 0, offset + 80)
    table[78] = int(wide)
    table += struct.pack("<HH", 0, 2) + entries
    data = bytearray(offset) + table
    struct.pack_into("<IHHHH", data, 0, 0x28211407, binary_version, 0, 0, len(data))
    start = 12
    if binary_version == 2:
        struct.pack_into("<HH", data, 12, 6, 0)
        start = 16
    struct.pack_into("<HHHH", data, start, offset, sum(table) & 0xFFFF, len(table), 0)
    struct.pack_into("<H", data, 8, sum(data[10:]) & 0xFFFF)
    return data

def repair(data):
    start = 12 if struct.unpack_from("<H", data, 4)[0] == 1 else 16
    struct.pack_into("<H", data, start + 2, sum(data[64:]) & 0xFFFF)
    struct.pack_into("<H", data, 8, sum(data[10:]) & 0xFFFF)

headers = {
    "bsp/x86_pio.h": """
#include <stdint.h>
static inline uint32_t x86_pci_read32(uint8_t b,uint8_t d,uint8_t f,uint8_t o) {
    (void)b;(void)d;(void)f;(void)o;return 0xffffffffu;
}
static inline void x86_pci_write16(uint8_t b,uint8_t d,uint8_t f,uint8_t o,uint16_t v) {
    (void)b;(void)d;(void)f;(void)o;(void)v;
}
""",
    "ewoksys/syscall.h": """
#include <stdint.h>
#include <syscalls.h>
typedef uintptr_t ewokos_addr_t;
uintptr_t syscall3(int n, uintptr_t a, uintptr_t b, uintptr_t c);
uintptr_t syscall2(int n, uintptr_t a, uintptr_t b);
""",
    "ewoksys/klog.h": "#define klog(...) ((void)0)\n",
}
source = (bsp / "src/bsp_amdgpu.c").read_text()
old_read = "static uint32_t rd32(uint32_t off) { return *(volatile uint32_t *)(_regs + off); }"
old_write = "static void wr32(uint32_t off, uint32_t v) { *(volatile uint32_t *)(_regs + off) = v; }"
assert old_read in source and old_write in source
source = source.replace(old_read, "uint32_t test_read(uint32_t);\nstatic uint32_t rd32(uint32_t o) { return test_read(o); }")
source = source.replace(old_write, "void test_write(uint32_t, uint32_t);\nstatic void wr32(uint32_t o,uint32_t v) { test_write(o,v); }")
source = source.replace("const ewokos_addr_t va = 0x8200800000ULL;", "const ewokos_addr_t va = (uintptr_t)test_tmr;")

harness = r'''
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
static uint8_t test_tmr[8192] __attribute__((aligned(4096)));
#include "gpu.c"
static uint8_t blob[512];
static uint32_t blob_size, index_value, hi_value, data_reads, high_writes;
static uint32_t scratch_size, scratch_lo, scratch_hi, sleeps, maps, unmaps;
static uint64_t vram_start;
static bool ifwi;
uint32_t test_read(uint32_t off) {
    if (off == mmMP0_SMN_C2PMSG_33 * 4) return ifwi ? 0x80000000u : 0;
    if (off == mmMM_INDEX * 4) return index_value;
    if (off == mmMM_INDEX_HI * 4) return hi_value;
    if (off == mmDRIVER_SCRATCH_0 * 4) return scratch_lo;
    if (off == mmDRIVER_SCRATCH_1 * 4) return scratch_hi;
    if (off == mmDRIVER_SCRATCH_2 * 4) return scratch_size;
    assert(off == mmMM_DATA * 4);
    data_reads++;
    uint64_t pos = (index_value & 0x7fffffffu) | ((uint64_t)hi_value << 31);
    uint32_t result = 0xffffffffu;
    if (pos >= vram_start && pos - vram_start < blob_size) {
        uint32_t n = blob_size - (uint32_t)(pos - vram_start);
        if (n > 4) n = 4;
        result = 0;
        memcpy(&result, blob + (pos - vram_start), n);
    }
    return result;
}
void test_write(uint32_t off, uint32_t value) {
    if (off == mmMM_INDEX * 4) index_value = value;
    else {
        assert(off == mmMM_INDEX_HI * 4);
        hi_value = value;
        if (value == (uint32_t)(vram_start >> 31)) high_writes++;
    }
}
uintptr_t syscall3(int n, uintptr_t a, uintptr_t b, uintptr_t c) {
    assert(n == SYS_MEM_MAP_NOCACHE && a == (uintptr_t)test_tmr);
    assert(b == (((uint64_t)scratch_hi << 32 | scratch_lo) & ~4095ULL));
    assert(c == ((scratch_size + (scratch_lo & 4095) + 4095) & ~4095u));
    maps++;
    return a;
}
uintptr_t syscall2(int n, uintptr_t a, uintptr_t b) {
    assert(n == SYS_MEM_UNMAP && a == (uintptr_t)test_tmr && b > 0);
    unmaps++;
    return 0;
}
int usleep(useconds_t value) { assert(value == 1000); sleeps++; return 0; }
static void reset(void) {
    _present = ifwi = true;
    _vram_mb = 48 * 1024;
    vram_start = ((uint64_t)_vram_mb << 20) - DISCOVERY_TMR_OFFSET;
    index_value = 0x12345678; hi_value = 0x9a;
    data_reads = high_writes = maps = unmaps = sleeps = 0;
    scratch_size = scratch_lo = scratch_hi = 0;
}
static void load(const char *path, uint8_t *data, uint32_t *size) {
    FILE *f = fopen(path, "rb"); assert(f);
    *size = (uint32_t)fread(data, 1, 512, f);
    assert(!ferror(f) && fclose(f) == 0);
}
int main(int argc, char **argv) {
    assert(argc > 2);
    uint8_t data[512]; uint32_t size;
    bsp_amdgpu_ip_t ip;
    for (int i = 1; i <= 6; i++) {
        load(argv[i], data, &size);
        assert(bsp_amdgpu_discovery_validate(data, size) == (int32_t)size);
        assert(bsp_amdgpu_discovery_ip(data, size, 0, 42, 0, &ip) == 0);
        assert(ip.major == 6 && ip.minor == 1 && ip.revision == 1 && ip.base_count == 3);
        assert(bsp_amdgpu_ip_reg_base(&ip, 0) == 0x10000);
        assert(bsp_amdgpu_ip_reg_base(&ip, 2) == 0x12000);
        assert(bsp_amdgpu_ip_reg_base(&ip, 3) == UINT32_MAX);
        assert(bsp_amdgpu_discovery_ip(data, size, 0, 43, 0, &ip) == -2);
        if (i == 1 || i == 2) assert(ip.variant == 0 && ip.sub_revision == 0);
        for (uint32_t n = 0; n < size; n++)
            assert(bsp_amdgpu_discovery_validate(data, n) == -1);
    }
    for (int i = 7; i < argc; i++) {
        load(argv[i], data, &size);
        assert(bsp_amdgpu_discovery_validate(data, size) == -1);
        assert(bsp_amdgpu_discovery_ip(data, size, 0, 42, 0, &ip) == -1);
    }
    load(argv[6], blob, &blob_size);
    reset();
    assert(bsp_amdgpu_read_discovery(data, sizeof(data)) == (int32_t)blob_size);
    assert(!memcmp(data, blob, blob_size) && high_writes > 0);
    assert(index_value == 0x12345678 && hi_value == 0x9a && !maps && !sleeps);
    reset();
    assert(bsp_amdgpu_read_discovery(data, blob_size - 1) == -1);
    reset();
    _present = false;
    assert(bsp_amdgpu_read_discovery(data, sizeof(data)) == -1 && !data_reads);
    reset(); ifwi = false;
    assert(bsp_amdgpu_read_discovery(data, sizeof(data)) == -1 && sleeps == 2000 && !data_reads);
    reset();
    vram_start = 0x23456000;
    scratch_lo = (uint32_t)vram_start; scratch_size = blob_size;
    assert(bsp_amdgpu_read_discovery(data, sizeof(data)) == (int32_t)blob_size);
    assert(!memcmp(data, blob, blob_size));
    reset(); _vram_mb = 0;
    scratch_lo = 0x12345080; scratch_hi = 1; scratch_size = blob_size;
    memcpy(test_tmr + 128, blob, blob_size);
    assert(bsp_amdgpu_read_discovery(data, sizeof(data)) == (int32_t)blob_size);
    assert(maps == 1 && unmaps == 1 && !memcmp(data, blob, blob_size));
    reset(); _vram_mb = 0;
    scratch_lo = 0x12345080; scratch_size = 0xffffffffu;
    assert(bsp_amdgpu_read_discovery(data, sizeof(data)) == -1 && !maps);
    reset(); blob[8] ^= 1;
    assert(bsp_amdgpu_read_discovery(data, sizeof(data)) == -1);
    puts("PASS: GPU discovery versions/checksums/bounds/IP bases/VRAM high index/scratch/sysmem/timeout (host simulation)");
    return 0;
}
'''
valid = [fixture(1, 1), fixture(1, 2), fixture(1, 3), fixture(1, 4), fixture(2, 4), fixture(2, 4, True)]
invalid = []
for offset, value in [(64 + 12, 17), (64 + 16, 0xFF), (144 + 4 + 3, 255), (144 + 4 + 20 + 3, 200), (64 + 4, 5), (144 + 2, 3)]:
    data = fixture()
    data[offset] = value
    repair(data)
    invalid.append(data)
for offset in [0, 8, 10, 12, 64]:
    data = fixture()
    data[offset] ^= 0xFF
    invalid.append(data)
with tempfile.TemporaryDirectory(prefix="strix-gpu-") as directory:
    root = Path(directory)
    for name, text in headers.items():
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    (root / "gpu.c").write_text(source)
    (root / "test.c").write_text(harness)
    files = []
    for i, data in enumerate(valid + invalid):
        path = root / f"fixture-{i}.bin"
        path.write_bytes(data)
        files.append(str(path))
    binary = root / "test"
    subprocess.run([os.environ.get("CC", "clang"), "-std=c99", "-D_DEFAULT_SOURCE", "-O2", "-g",
                    "-fsanitize=address,undefined", "-Werror=implicit-function-declaration",
                    "-I", str(root), "-I", str(bsp / "include"),
                    "-I", str(repo / "kernel/kernel/include"),
                    str(root / "test.c"), str(bsp / "src/amdgpu_discovery.c"),
                    "-o", str(binary)], check=True)
    subprocess.run([str(binary), *files], check=True, timeout=30)
