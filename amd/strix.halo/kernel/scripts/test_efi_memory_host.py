#!/usr/bin/env python3
import os
from pathlib import Path
import re
import subprocess
import tempfile

board = Path(__file__).resolve().parents[2]
# Optional cross-check against a Linux UEFI header when one is supplied.
linux_efi = os.environ.get("LINUX_EFI_H")
if linux_efi:
    linux_header = Path(linux_efi).read_text()
    for name, value in (("EFI_BOOT_SERVICES_CODE", 3), ("EFI_RUNTIME_SERVICES_CODE", 5),
                        ("EFI_ACPI_RECLAIM_MEMORY", 9), ("EFI_PERSISTENT_MEMORY", 14)):
        match = re.search(r"^#define\s+" + name + r"\s+(\d+)\b", linux_header, re.M)
        assert match and int(match.group(1)) == value, name
source = r'''
#include <assert.h>
#include <stdio.h>
#include "x86_bootinfo.h"
int main(void) {
    for (uint32_t type = 0; type < 32; type++) {
        int expected = type == 1 || type == 2 || type == 3 || type == 4 || type == 7;
        assert(!!X86_EFI_MEM_USABLE(type) == expected);
    }
    const x86_efi_memdesc_t descriptors[] = {
        {.Type=3,.NumberOfPages=16}, {.Type=4,.NumberOfPages=16},
        {.Type=7,.NumberOfPages=512}, {.Type=5,.NumberOfPages=64},
        {.Type=6,.NumberOfPages=64}, {.Type=9,.NumberOfPages=4},
        {.Type=10,.NumberOfPages=8}, {.Type=11,.NumberOfPages=100},
        {.Type=14,.NumberOfPages=512}, {.Type=15,.NumberOfPages=1024}
    };
    uint64_t pages = 0;
    for (unsigned int i = 0; i < sizeof(descriptors)/sizeof(descriptors[0]); i++)
        if (X86_EFI_MEM_USABLE(descriptors[i].Type))
            pages += descriptors[i].NumberOfPages;
    assert(pages == 544);
    puts("PASS: loader/boot-services/conventional RAM only; runtime/ACPI/MMIO/PAL/persistent/unaccepted excluded (host test)");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="strix-efi-memory-") as directory:
    root = Path(directory)
    (root / "test.c").write_text(source)
    binary = root / "test"
    subprocess.run([os.environ.get("CC", "clang"), "-std=c99", "-O2", "-g",
                    "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                    "-I", str(board / "kernel/bsp"), "-I", str(board / "include"),
                    str(root / "test.c"),
                    "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True, timeout=30)
