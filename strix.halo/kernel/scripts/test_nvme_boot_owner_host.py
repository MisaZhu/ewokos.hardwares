#!/usr/bin/env python3
import os
from pathlib import Path
import re
import subprocess
import tempfile

board = Path(__file__).resolve().parents[2]
kernel = (board / "kernel/bsp/sd.c").read_text()
driver = (board / "system/drivers/nvmefsd/nvmefsd.c").read_text()
publish = re.search(r"static int32_t sd_boot_backend\([^\n]+\) \{.*?^\}", kernel, re.M | re.S)
allowed = re.search(r"static bool nvme_data_disk_allowed\(void\) \{.*?^\}", driver, re.M | re.S)
assert publish and allowed
harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <x86_platform.h>
#define SYS_GET_SYS_INFO 1
static sys_info_t _sys_info;
x86_platform_data_t x86_platform_data;
static bool query_failed;
static uintptr_t syscall2(int n, uintptr_t p, uintptr_t bytes) {
    assert(n == SYS_GET_SYS_INFO && bytes == sizeof(_sys_info));
    if (query_failed) return (uintptr_t)-1;
    memcpy((void *)p, &_sys_info, bytes);
    return 0;
}
#include "functions.c"
int main(void) {
    assert(sizeof(x86_platform_data) <= sizeof(_sys_info.platform_data));
    x86_platform_data.fb.phy_base = 0x123456780000ULL;
    x86_platform_data.rd.phy_base = 0x87654000;
    x86_platform_data.rd.size = 0x10000000;
    const uint32_t kinds[] = {X86_BOOT_STORAGE_UNKNOWN, X86_BOOT_STORAGE_RAMDISK,
            X86_BOOT_STORAGE_ATA, X86_BOOT_STORAGE_NVME, X86_BOOT_STORAGE_AHCI};
    const bool expected[] = {false, true, true, false, true};
    for (unsigned int i = 0; i < sizeof(kinds) / sizeof(kinds[0]); i++) {
        assert(sd_boot_backend(kinds[i]) == 0);
        const x86_platform_data_t *pd = x86_platform_data_of(_sys_info);
        assert(pd->boot_storage == kinds[i]);
        assert(pd->fb.phy_base == 0x123456780000ULL && pd->rd.phy_base == 0x87654000);
        assert(nvme_data_disk_allowed() == expected[i]);
    }
    assert(sd_boot_backend(X86_BOOT_STORAGE_NVME) == 0 && !nvme_data_disk_allowed());
    assert(sd_boot_backend(X86_BOOT_STORAGE_ATA) == 0);
    query_failed = true;
    assert(!nvme_data_disk_allowed());
    puts("PASS: boot storage publication/RAM/ATA/AHCI data/NVMe root refusal/query failure (host simulation)");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="strix-nvme-owner-") as directory:
    root = Path(directory)
    (root / "sysinfo.h").write_text("#include <stdint.h>\ntypedef uintptr_t ewokos_addr_t;\ntypedef struct {uintptr_t size,phy_base,v_base;} dma_info_t;\ntypedef struct {unsigned char platform_data[128];} sys_info_t;\n")
    (root / "functions.c").write_text(publish.group() + "\n" + allowed.group())
    (root / "test.c").write_text(harness)
    binary = root / "test"
    subprocess.run([os.environ.get("CC", "clang"), "-std=c99", "-O2", "-g",
                    "-fsanitize=address,undefined", "-Wall", "-Wextra", "-Werror",
                    "-I", str(root), "-I", str(board / "include"),
                    str(root / "test.c"), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True, timeout=30)
