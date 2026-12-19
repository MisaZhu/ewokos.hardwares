#!/usr/bin/env python3
import os
from pathlib import Path
import subprocess
import tempfile

board = Path(__file__).resolve().parents[2]
repo = board.parents[2]
source = (board / "kernel/bsp/platform_ctl.c").read_text()
headers = {
    "kernel/kernel.h": "",
    "kstring.h": "#include <string.h>\n",
    "x86_bootinfo.h": "#include <x86_acpi.h>\nint32_t x86_pci_ecam_get_info(x86_pci_ecam_info_t *);\nint32_t x86_acpi_get_table(uint32_t,const uint8_t **,uint32_t *);\nint32_t x86_iommu_get_boot_snapshot(x86_iommu_snapshot_t *);\nint32_t x86_physical_ram_check(uint64_t,uint64_t);\n",
    "kernel/proc.h": "#include <stdint.h>\n#include <stdbool.h>\ntypedef struct proc proc_t;\nproc_t *get_current_proc(void);\nbool user_write_ok(proc_t *, uintptr_t, uintptr_t);\nbool user_read_ok(proc_t *, uintptr_t, uintptr_t);\n",
    "kprintf.h": "#include <stdint.h>\nvoid kout_str(const char *s);\nuint32_t kout_log_read(char *, uint32_t);\n",
    "sysinfo.h": """
#include <stdint.h>
typedef uintptr_t ewokos_addr_t;
typedef struct { uintptr_t base; uint32_t size; } dma_info_t;
""",
    "arch.h": """
#include <stdint.h>
void io_wait(void);
uint8_t inb(uint16_t p);
uint32_t inl(uint16_t p);
void outb(uint16_t p, uint8_t v);
void outw(uint16_t p, uint16_t v);
void outl(uint16_t p, uint32_t v);
""",
    "ewoksys/syscall.h": """
#include <stdint.h>
#include <syscalls.h>
uintptr_t syscall3(int n, uintptr_t op, uintptr_t arg, uintptr_t value);
""",
}
harness = r'''
#include <assert.h>
#include <stdio.h>
#include "platform_ctl.c"
#include <bsp/x86_pio.h>

static uint32_t selector, written;
static int operations, width;
static uint16_t data_port;
void kout_str(const char *s) { (void)s; }
proc_t *get_current_proc(void) { return NULL; }
bool user_write_ok(proc_t *proc, uintptr_t arg, uintptr_t size) {
    (void)proc; (void)arg; (void)size; return false;
}
bool user_read_ok(proc_t *proc, uintptr_t arg, uintptr_t size) {
    (void)proc; (void)arg; (void)size; return false;
}
int32_t x86_msix_control(uint32_t operation, x86_msix_request_t *request) {
    (void)operation; (void)request; return -1;
}
uint32_t kout_log_read(char *data, uint32_t capacity) {
    (void)data; (void)capacity; return 0;
}
int32_t x86_pci_ecam_get_info(x86_pci_ecam_info_t *info) {
    (void)info; return -1;
}
int32_t x86_acpi_get_table(uint32_t table, const uint8_t **data, uint32_t *length) {
    (void)table; (void)data; (void)length; return -1;
}
int32_t x86_iommu_get_boot_snapshot(x86_iommu_snapshot_t *snapshot) {
    (void)snapshot; return -1;
}
int32_t x86_physical_ram_check(uint64_t address, uint64_t bytes) {
    (void)address; (void)bytes; return -1;
}
void io_wait(void) {}
uint8_t inb(uint16_t p) { (void)p; return 0; }
uint32_t inl(uint16_t p) {
    assert(p == 0xcfc && operations == 1);
    operations++;
    return 0xfedcba98u;
}
void outl(uint16_t p, uint32_t v) {
    if (p == 0xcf8) {
        assert(operations == 0);
        selector = v;
        operations++;
    } else {
        assert(operations == 1 && p == 0xcfc);
        width = 32; data_port = p; written = v; operations++;
    }
}
void outw(uint16_t p, uint16_t v) {
    assert(operations == 1);
    width = 16; data_port = p; written = v; operations++;
}
void outb(uint16_t p, uint8_t v) {
    assert(operations == 1);
    width = 8; data_port = p; written = v; operations++;
}
uintptr_t syscall3(int n, uintptr_t op, uintptr_t arg, uintptr_t value) {
    assert(n == SYS_PLATFORM_CTL);
    return platform_control_arch(op, arg, value);
}
static void reset(void) { operations = width = 0; }
int main(void) {
    reset();
    assert(x86_pci_read32(0xc7, 31, 7, 0xfb) == 0xfedcba98u);
    assert(selector == 0x80c7fff8 && operations == 2);
    reset();
    x86_pci_write16(0xc6, 0, 1, 4, 6);
    assert(selector == 0x80c60104 && data_port == 0xcfc && width == 16 && written == 6);
    reset();
    x86_pci_write16(0, 0, 0, 6, 0x1234);
    assert(selector == 0x80000004 && data_port == 0xcfe && written == 0x1234);
    reset();
    x86_pci_write32(255, 31, 7, 0xfc, 0x89abcdefu);
    assert(selector == 0x80fffffc && width == 32 && written == 0x89abcdefu);
    reset();
    assert(platform_control_arch(X86_PLATFORM_PCI_WRITE8, 3, 0x180) == 0);
    assert(selector == 0x80000000 && data_port == 0xcff && width == 8 && written == 0x80);
    const uintptr_t invalid[] = {0x1000000, (uintptr_t)1 << 32, 1, 2, 3};
    for (unsigned int i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
        reset();
        assert(platform_control_arch(X86_PLATFORM_PCI_READ32, invalid[i], 0) == (uintptr_t)-1);
        assert(!operations);
        assert(platform_control_arch(X86_PLATFORM_PCI_WRITE32, invalid[i], 0) == (uintptr_t)-1);
        assert(!operations);
    }
    reset();
    assert(platform_control_arch(X86_PLATFORM_PCI_WRITE16, 1, 0) == (uintptr_t)-1 && !operations);
    assert(platform_control_arch(0x999, 0, 0) == (uintptr_t)-1 && !operations);
    puts("PASS: PCI selector/ports/widths/alignment/rejection (host simulation; kernel serialization requires boot validation)");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="strix-pci-") as directory:
    root = Path(directory)
    for name, text in headers.items():
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    (root / "platform_ctl.c").write_text(source)
    pio = (board / "system/libs/bsp/include/bsp/x86_pio.h").read_text()
    (root / "bsp").mkdir()
    (root / "bsp/x86_pio.h").write_text(pio.split("static inline void io_wait(void)")[0] + "\n#endif\n")
    (root / "test.c").write_text(harness)
    binary = root / "test"
    subprocess.run([os.environ.get("CC", "clang"), "-std=c99", "-O2", "-g",
                    "-fsanitize=address,undefined", "-Werror=implicit-function-declaration",
                    "-I", str(root), "-I", str(board / "include"),
                    "-I", str(board / "system/libs/bsp/include"),
                    "-I", str(repo / "kernel/kernel/include"),
                    str(root / "test.c"), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True, timeout=30)
