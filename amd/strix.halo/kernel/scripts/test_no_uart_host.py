#!/usr/bin/env python3
import os
from pathlib import Path
import re
import subprocess
import tempfile

board = Path(__file__).resolve().parents[2]
repo = board.parents[2]
boot = (repo / "kernel/platform/x86/arch/x64/boot.S").read_text()
assembly = re.sub(r"/\*.*?\*/", "", boot, flags=re.S)
assert not re.search(r"\b(?:0x3f[8d]|1016|1021)\b", assembly, re.I), "early COM1 ports"
assert not re.search(r"^\s*(?:in|out)\b|^\s*\d+:", assembly, re.M), "early UART I/O/labels"
bios = assembly[assembly.index("__entry:"):assembly.index("halt_forever:")]
uefi = assembly[assembly.index("uefi_entry:"):assembly.index("uefi_halt:")]
branches = lambda code: re.findall(r"^\s*((?:j\w+|loop\w*)\s+[^\n]+)", code, re.M)
assert branches(bios) == ["je .Lmb2", "je .Lmb1", "jmp .Lentry_stashed",
                          "jmp .Lentry_stashed", "jmp 0x08:long_mode_entry"], "BIOS control flow"
assert not branches(uefi), "UEFI entry must not poll/wait"
for fragment in (
    "mov dword ptr [x86_uefi_bootinfo], edi",
    "mov dword ptr [x86_multiboot_info], ebx",
    "mov dword ptr [x86_multiboot2_info], ebx",
    "mov esp, offset _svc_start_stack\nlgdt [gdt32_ptr]",
    "mov eax, cr4\nor eax, 1 << 5\nmov cr4, eax",
    "mov ecx, 0xC0000080\nrdmsr\nor eax, 1 << 8\nwrmsr",
    "mov eax, offset boot_pml4\nmov cr3, eax",
    "mov eax, cr0\nor eax, 0x80000001\nmov cr0, eax\njmp 0x08:long_mode_entry",
    "call x86_multiboot_setup\ncall x86_multiboot2_setup\ncall x86_runtime_init\n"
    "call _boot_start\nmovabs rsp, OFFSET _svc_stack\ncall _kernel_entry_c",
):
    assert " ".join(fragment.split()) in " ".join(bios.split()), fragment
for fragment in (
    "mov qword ptr [rip + x86_uefi_bootinfo], rdi\nmovabs rsp, OFFSET _svc_start_stack\n"
    "lgdt [rip + gdt32_ptr]\nlea rax, [rip + uefi_reload_cs]\npush 0x08\npush rax\nretfq",
    "mov rax, offset boot_pml4\nmov cr3, rax",
    "call x86_runtime_init\ncall _boot_start\nmovabs rsp, OFFSET _svc_stack\ncall _kernel_entry_c",
):
    assert " ".join(fragment.split()) in " ".join(uefi.split()), fragment
for path in (bios, uefi):
    bss = "movabs rdi, OFFSET _bss_start\nmovabs rcx, OFFSET _bss_end\nsub rcx, rdi\n"
    bss += "xor eax, eax\nshr rcx, 3\nrep stosq"
    assert " ".join(bss.split()) in " ".join(path.split()), "BSS clear"
print("PASS: BIOS/UEFI entry has no COM1 ports/I/O or polling; mode switches, stacks, BSS and boot calls preserved")

hardware = (board / "kernel/bsp/hw_info_arch.c").read_text()
match = re.search(r"^void ewok_early_stage\(int n\) \{.*?^\}", hardware, re.M | re.S)
assert match, "early GOP progress function"
stage = match.group(0)
assert not re.search(r"\b(?:0x3f[8d]|1016|1021|inb|outb|while|__asm__)\b", stage, re.I), "early UART memory/I/O polling"
for fragment in ("x86_platform_data.fb.phy_base", "MB_BI_PA", "bi->magic == X86_BOOTINFO_MAGIC",
                 "fb_pa = bi->fb_addr", "pitch = bi->fb_pitch", "bpp = bi->fb_bpp",
                 "mb2_fb_window(fb_pa)", "mb2_fb_unwindow()"):
    assert fragment in stage, fragment
stage_harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "x86_bootinfo.h"
static struct {
    struct { uint64_t phy_base; uint32_t pitch, bpp; } fb;
} x86_platform_data;
static x86_bootinfo_t bootinfo;
#define MB_BI_PA ((uintptr_t)&bootinfo)
static uint32_t pixels[40 * 1024 / 4];
static uint64_t expected_pa;
static unsigned windows, unmaps;
static uint64_t mb2_fb_window(uint64_t pa) {
    assert(pa == expected_pa);
    windows++;
    return (uintptr_t)pixels;
}
static void mb2_fb_unwindow(void) { unmaps++; }
#include "stage.c"
static void reset(void) {
    memset(&x86_platform_data, 0, sizeof(x86_platform_data));
    memset(&bootinfo, 0, sizeof(bootinfo));
    memset(pixels, 0x5a, sizeof(pixels));
    windows = unmaps = 0;
}
static void check_frame(int n, uint32_t bpp, int from_bootinfo) {
    reset();
    expected_pa = 0x380000004000ULL;
    if (from_bootinfo) {
        bootinfo.magic = X86_BOOTINFO_MAGIC;
        bootinfo.fb_addr = expected_pa;
        bootinfo.fb_pitch = 1024;
        bootinfo.fb_bpp = bpp;
    } else {
        x86_platform_data.fb.phy_base = expected_pa;
        x86_platform_data.fb.pitch = 1024;
        x86_platform_data.fb.bpp = bpp;
        /* Parsed platform data takes precedence over stale bootinfo. */
        bootinfo.magic = X86_BOOTINFO_MAGIC;
        bootinfo.fb_addr = 0xdeadbeef;
    }
    ewok_early_stage(n);
    assert(windows == 1 && unmaps == 1);
    const uint8_t *data = (const uint8_t *)pixels;
    unsigned start = n * 8 * 1024, bytes = bpp / 8, size = (40 + n * 40) * bytes;
    for (unsigned i = 0; i < sizeof(pixels); i++) {
        uint8_t expected = 0x5a;
        if (i >= start && i < start + size)
            expected = (bytes == 4 && (i - start) % 4 == 3) ? 0 : 0xff;
        assert(data[i] == expected);
    }
}
static void check_skip(void) {
    ewok_early_stage(1);
    assert(!windows && !unmaps);
    const uint8_t *data = (const uint8_t *)pixels;
    for (unsigned i = 0; i < sizeof(pixels); i++) assert(data[i] == 0x5a);
}
int main(void) {
    for (int n = 1; n <= 3; n++)
        for (uint32_t bpp = 16; bpp <= 32; bpp += 8)
            for (int fallback = 0; fallback <= 1; fallback++)
                check_frame(n, bpp, fallback);
    check_frame(4, 32, 0);
    reset(); check_skip();
    bootinfo.fb_addr = 0x4000; bootinfo.fb_pitch = 1024; bootinfo.fb_bpp = 32;
    check_skip(); /* Invalid bootinfo magic. */
    reset(); x86_platform_data.fb.phy_base = 0x4000; check_skip(); /* No pitch. */
    x86_platform_data.fb.pitch = 1024;
    x86_platform_data.fb.bpp = 8; check_skip();
    x86_platform_data.fb.bpp = 40; check_skip();
    x86_platform_data.fb.bpp = 32;
    x86_platform_data.fb.phy_base = 0x3ffffff0ULL; check_skip(); /* Window boundary. */
    puts("PASS: original early GOP progress draws white 16/24/32-bit bars; bootinfo fallback, platform priority and bounds preserved (host mocks)");
    return 0;
}
'''

source = (board / "kernel/bsp/uart.c").read_text()
source = source.replace('__asm__ volatile("pause");', '(void)0;')
harness = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "uart.c"
static uint8_t lsr, rx;
static unsigned reads, writes, vga_bytes, handoffs, releases;
static char transmitted[32];
static unsigned transmitted_size;
uint8_t inb(uint16_t p) {
    reads++;
    if (p == COM1_PORT+5) return lsr;
    assert(p == COM1_PORT); return rx;
}
void outb(uint16_t p,uint8_t value) {
    writes++;
    if (p == COM1_PORT && transmitted_size < sizeof(transmitted))
        transmitted[transmitted_size++] = (char)value;
}
void vgacon_write(const char *data,uint32_t bytes) { assert(data);vga_bytes+=bytes; }
void vgacon_handoff(void) { handoffs++; }
void sd_boot_nvme_release(void) { releases++; }
int main(void) {
    lsr=0xff;
    assert(uart_dev_init(0)==-1 && reads==1 && !writes);
    assert(uart_write("A\n",2)==2 && vga_bytes==2 && reads==1 && !writes);
    assert(uart_getc()==-1 && reads==1 && !writes);
    console_handoff();assert(handoffs==1 && releases==1);
    lsr=0x60;
    assert(uart_dev_init(115200)==0 && writes==7);
    transmitted_size=0;
    assert(uart_write("A\n",2)==2 && transmitted_size==3 && !memcmp(transmitted,"A\r\n",3));
    lsr=0x61;rx='B';assert(uart_getc()=='B');
    lsr=0xff;assert(uart_getc()==-1);
    unsigned old_writes=writes;
    assert(uart_dev_init(19200)==-1 && writes==old_writes);
    assert(uart_write("GOP",3)==3 && writes==old_writes && vga_bytes==7);
    puts("PASS: absent COM1 performs no port writes/RX polling; VGA and NVMe handoff preserved; QEMU UART retained (host simulation)");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="strix-no-uart-") as directory:
    root=Path(directory)
    (root / "dev").mkdir()
    (root / "dev/uart.h").write_text("#include <stdint.h>\n")
    (root / "arch.h").write_text("#include <stdint.h>\nuint8_t inb(uint16_t);\nvoid outb(uint16_t,uint8_t);\nvoid vgacon_write(const char*,uint32_t);\nvoid vgacon_handoff(void);\n")
    (root / "uart.c").write_text(source)
    (root / "test.c").write_text(harness)
    binary=root / "test"
    subprocess.run([os.environ.get("CC","clang"),"-std=c99","-O2","-g","-fsanitize=address,undefined",
                    "-I",str(root),str(root / "test.c"),"-o",str(binary)],check=True)
    subprocess.run([str(binary)],check=True,timeout=30)
    (root / "stage.c").write_text(stage)
    (root / "stage-test.c").write_text(stage_harness)
    stage_binary = root / "stage-test"
    subprocess.run([os.environ.get("CC", "clang"), "-std=c99", "-O2", "-g",
                    "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                    "-I", str(root), "-I", str(board / "kernel/bsp"),
                    "-I", str(board / "include"), str(root / "stage-test.c"), "-o", str(stage_binary)], check=True)
    subprocess.run([str(stage_binary)], check=True, timeout=30)
    makefile=root / "drivers.mk"
    makefile.write_text((board / "system/drivers/Makefile").read_text()+
                        "\n$(info SELECTED=$(BASIC_DIRS))\nprobe:\n\t@:\n")
    for profile in ("basic","gui","network","xwin","qemu"):
        result=subprocess.run(["make","-s","-f",str(makefile),"probe","PROFILE="+profile],
                              cwd=root,text=True,capture_output=True,check=True)
        selected=next(line[9:].split() for line in result.stdout.splitlines() if line.startswith("SELECTED="))
        assert ("ttyd" in selected)==(profile=="qemu"),(profile,selected)
        init=board / "system/etc" / profile / "init.rd"
        if init.exists():
            active=[line for line in init.read_text().splitlines() if line.strip().startswith("@")]
            serial=any("/ttyd" in line or "/dev/tty0" in line for line in active)
            assert serial==(profile=="qemu"),(profile,active)
    print("PASS: real profiles neither build nor start ttyd/serial sessions; QEMU profile retains both")
