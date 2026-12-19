#!/usr/bin/env python3
import os
from pathlib import Path
import subprocess
import tempfile

board = Path(__file__).resolve().parents[2]
source = (board / "kernel/bsp/hw_info_arch.c").read_text()
anchor = "} else if (cls == 0x0108 && x86_nvme_bar_phys == 0) {"
start = source.index(anchor) + len(anchor)
position, depth = start, 1
while depth:
    if source[position] == "{": depth += 1
    elif source[position] == "}": depth -= 1
    position += 1
body = source[start:position - 1]
harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
static uint32_t low, high, high_reads, enables;
static uint64_t x86_nvme_bar_phys;
static uint32_t x86_pci_read32(uint8_t b,uint8_t d,uint8_t f,uint8_t off) {
    assert(b==0 && d==2 && f==0);
    if(off==0x10) return low;
    assert(off==0x14);high_reads++;return high;
}
static void x86_pci_enable_mmio(uint8_t b,uint8_t d,uint8_t f) {
    assert(b==0 && d==2 && f==0 && x86_nvme_bar_phys);enables++;
}
static void scan(void) {
    uint8_t bus=0,dev=2,fn=0;
#include "branch.c"
}
static void check(uint32_t lo,uint32_t hi,uint64_t expected,unsigned reads) {
    low=lo;high=hi;high_reads=enables=0;x86_nvme_bar_phys=0;
    scan();assert(x86_nvme_bar_phys==expected);
    assert(high_reads==reads && enables==(expected!=0));
}
int main(void) {
    check(4,0xc0,0xc000000000ULL,1);
    check(0x4004,0x3800,0x380000004000ULL,1);
    check(0x4004,1,0x100004000ULL,1);
    check(0xfebf0000,0xdeadbeef,0xfebf0000ULL,0);
    check(4,0,0,1);check(0,0x3800,0,0);
    check(0xf0000001,0,0,0);check(0xffffffff,0xffffffff,0,0);
    puts("PASS: real UEFI high-only BAR/offset/high-low bits/32-bit BAR/unassigned/I/O rejection (host test)");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="strix-nvme-bar-") as directory:
    root=Path(directory)
    (root / "branch.c").write_text(body)
    (root / "test.c").write_text(harness)
    binary=root / "test"
    subprocess.run([os.environ.get("CC","clang"),"-std=c99","-O2","-g","-Wall","-Wextra","-Werror",
                    "-fsanitize=address,undefined","-I",str(root),str(root / "test.c"),
                    "-o",str(binary)],check=True)
    subprocess.run([str(binary)],check=True,timeout=30)
