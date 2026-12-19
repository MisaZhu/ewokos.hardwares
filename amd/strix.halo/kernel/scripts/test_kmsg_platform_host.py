#!/usr/bin/env python3
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

board = Path(__file__).resolve().parents[2]
repo = board.parents[2]
platform = board / "kernel/bsp/platform_ctl.c"
command = board / "system/drivers/kmsg/kmsg.c"
svc = (repo / "kernel/kernel/src/svc.c").read_text()
start = svc.index("    case SYS_PLATFORM_CTL:", svc.index("static inline void _svc_handler("))
end = svc.index("    case SYS_EXIT:", start)
headers = {
    "kernel/kernel.h": "",
    "kstring.h": "#include <string.h>\n",
    "x86_bootinfo.h": "#include <x86_acpi.h>\nint32_t x86_pci_ecam_get_info(x86_pci_ecam_info_t *);\nint32_t x86_acpi_get_table(uint32_t,const uint8_t **,uint32_t *);\nint32_t x86_iommu_get_boot_snapshot(x86_iommu_snapshot_t *);\nint32_t x86_physical_ram_check(uint64_t,uint64_t);\n",
    "kernel/proc.h": "#include <stdint.h>\n#include <stdbool.h>\ntypedef struct proc proc_t;\nproc_t *get_current_proc(void);\nproc_t *proc_get_proc(proc_t *);\nbool user_write_ok(proc_t *, uintptr_t, uintptr_t);\nbool user_read_ok(proc_t *, uintptr_t, uintptr_t);\n",
    "kprintf.h": "#include <stdint.h>\nvoid kout_str(const char *);\nuint32_t kout_log_read(char *, uint32_t);\n",
    "sysinfo.h": "#include <stdint.h>\ntypedef uintptr_t ewokos_addr_t;\ntypedef struct { uintptr_t base; uint32_t size; } dma_info_t;\n",
    "arch.h": "#include <stdint.h>\nvoid io_wait(void);\nuint8_t inb(uint16_t);\nuint32_t inl(uint16_t);\nvoid outb(uint16_t,uint8_t);\nvoid outw(uint16_t,uint16_t);\nvoid outl(uint16_t,uint32_t);\n",
    "ewoksys/syscall.h": "#include <stdint.h>\n#include <syscalls.h>\nuintptr_t syscall3_raw(int,uintptr_t,uintptr_t,uintptr_t);\n#define syscall3(code,a,b,c) syscall3_raw((code),(a),(b),(c))\n",
}
harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <unistd.h>
#include <errno.h>
#include <x86_platform.h>
#include <syscalls.h>
#include "platform_ctl.c"
struct proc { unsigned identity; };
static proc_t thread = {1}, owner = {2};
static int root_access, writable;
static uintptr_t approved;
static uint32_t approved_size, checks, reads, caps, syscalls, writes;
static uint8_t payload[X86_KMSG_MAX_BYTES], output[X86_KMSG_MAX_BYTES];
static uint32_t payload_size, output_size, frees, allocations, ecam_reads;
static x86_pci_ecam_info_t ecam;
static int ecam_ready;
static void *allocated;
static int alloc_fail, io_fail, interrupted;
static uint32_t short_write;
static char error[128];
static uintptr_t last_ptr, last_size;
enum { CAP_ROOT = 1 };
typedef struct { ewokos_addr_t gpr[1]; } context_t;
proc_t *get_current_proc(void) { return &thread; }
proc_t *proc_get_proc(proc_t *proc) { assert(proc == &thread); return &owner; }
static bool proc_cap_has(proc_t *proc, uint32_t type, uint32_t rights) {
    assert(proc == &owner && type == CAP_ROOT && rights == 0);
    caps++;
    return root_access;
}
bool user_write_ok(proc_t *proc, uintptr_t ptr, uintptr_t size) {
    assert(proc == &thread);
    checks++;
    last_ptr = ptr; last_size = size;
    return writable && ptr >= approved && ptr - approved <= approved_size &&
            size <= approved_size - (ptr - approved);
}
bool user_read_ok(proc_t *proc, uintptr_t arg, uintptr_t size) {
    (void)proc; (void)arg; (void)size; return false;
}
int32_t x86_msix_control(uint32_t operation, x86_msix_request_t *request) {
    (void)operation; (void)request; return -1;
}
uint32_t kout_log_read(char *data, uint32_t capacity) {
    assert(checks && writable && last_ptr == (uintptr_t)data && last_size == capacity);
    reads++;
    uint32_t count = payload_size < capacity ? payload_size : capacity;
    memcpy(data, payload + payload_size - count, count);
    return count;
}
int32_t x86_pci_ecam_get_info(x86_pci_ecam_info_t *info) {
    assert(checks && writable && last_ptr == (uintptr_t)info && last_size == sizeof(*info));
    ecam_reads++;
    if (!ecam_ready) return -1;
    memcpy(info, &ecam, sizeof(*info));
    return 0;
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
void kout_str(const char *s) { (void)s; assert(!"unexpected kernel output"); }
void io_wait(void) { assert(!"unexpected port wait"); }
uint8_t inb(uint16_t p) { (void)p; assert(!"unexpected input port"); return 0; }
uint32_t inl(uint16_t p) { (void)p; assert(!"unexpected input port"); return 0; }
void outb(uint16_t p,uint8_t v) { (void)p; (void)v; assert(!"unexpected output port"); }
void outw(uint16_t p,uint16_t v) { (void)p; (void)v; assert(!"unexpected output port"); }
void outl(uint16_t p,uint32_t v) { (void)p; (void)v; assert(!"unexpected output port"); }
static void dispatch(int code, ewokos_addr_t arg0, ewokos_addr_t arg1,
        ewokos_addr_t arg2, context_t *ctx) {
    switch (code) {
#include "svc_case.c"
    default: ctx->gpr[0] = (ewokos_addr_t)-1; return;
    }
}
uintptr_t syscall3_raw(int code, uintptr_t arg0, uintptr_t arg1, uintptr_t arg2) {
    assert(code == SYS_PLATFORM_CTL);
    syscalls++;
    context_t ctx = {{0}};
    dispatch(code, arg0, arg1, arg2, &ctx);
    return ctx.gpr[0];
}
static void *t_malloc(size_t size) {
    assert(size == X86_KMSG_MAX_BYTES && !allocated);
    allocations++;
    if (alloc_fail) return NULL;
    allocated = malloc(size);
    assert(allocated);
    approved = (uintptr_t)allocated;
    approved_size = (uint32_t)size;
    return allocated;
}
static void t_free(void *data) {
    assert(data && data == allocated);
    free(data); allocated = NULL; frees++;
}
static ssize_t t_write(int fd, const void *data, size_t size) {
    assert(fd == STDOUT_FILENO && size > 0 && size <= 4096);
    assert((uintptr_t)data >= approved && (uintptr_t)data + size <= approved + approved_size);
    writes++;
    if (interrupted) { interrupted = 0; errno = EINTR; return -1; }
    if (io_fail == 1) return 0;
    if (io_fail == 2) { errno = EIO; return -1; }
    if (short_write && size > short_write) size = short_write;
    assert(output_size + size <= sizeof(output));
    memcpy(output + output_size, data, size);
    output_size += (uint32_t)size;
    return (ssize_t)size;
}
static int t_fprintf(FILE *stream, const char *format, ...) {
    assert(stream == stderr);
    va_list ap; va_start(ap, format);
    int n = vsnprintf(error, sizeof(error), format, ap);
    va_end(ap); return n;
}
#define malloc t_malloc
#define free t_free
#define write t_write
#define fprintf t_fprintf
#define main kmsg_main
#include "kmsg.c"
#undef main
#undef fprintf
#undef write
#undef free
#undef malloc
static void reset(void) {
    assert(!allocated);
    root_access = writable = 1;
    approved = 0; approved_size = 0;
    checks = reads = caps = syscalls = writes = frees = allocations = output_size = ecam_reads = 0;
    memset(&ecam, 0, sizeof(ecam));
    ecam.count = 1;
    ecam.regions[0].base = UINT64_C(0x380000000000);
    ecam.regions[0].start_bus = 0x20;
    ecam.regions[0].end_bus = 0xff;
    ecam_ready = 1;
    alloc_fail = io_fail = interrupted = 0;
    short_write = 0;
    error[0] = 0;
    memset(output, 0xa5, sizeof(output));
}
static uintptr_t read_log(uintptr_t ptr, uintptr_t capacity) {
    return syscall3_raw(SYS_PLATFORM_CTL, X86_PLATFORM_KMSG_READ, ptr, capacity);
}
int main(void) {
    uint8_t buffer[X86_KMSG_MAX_BYTES];
    payload_size = sizeof(payload);
    for (uint32_t i = 0; i < payload_size; i++) payload[i] = (uint8_t)(i * 17u);
    reset(); approved = (uintptr_t)buffer; approved_size = sizeof(buffer);
    assert(read_log(approved, sizeof(buffer)) == sizeof(buffer));
    assert(caps == 1 && checks == 1 && reads == 1 && !memcmp(buffer, payload, sizeof(buffer)));
    assert(read_log(approved, 17) == 17 && !memcmp(buffer, payload + payload_size - 17, 17));
    memset(buffer, 0xa5, sizeof(buffer));
    unsigned old_checks = checks, old_reads = reads;
    assert(read_log(0, 0) == 0 && checks == old_checks && reads == old_reads);
    assert(read_log(approved, X86_KMSG_MAX_BYTES + 1u) == (uintptr_t)-1);
    assert(read_log(approved, ((uintptr_t)1 << 32) + 1) == (uintptr_t)-1);
    assert(checks == old_checks && reads == old_reads);
    for (unsigned i = 0; i < sizeof(buffer); i++) assert(buffer[i] == 0xa5);
    const uintptr_t invalid[] = {0, 0x80000000u, UINTPTR_MAX, approved + sizeof(buffer)};
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
        old_reads = reads;
        assert(read_log(invalid[i], 1) == (uintptr_t)-1 && reads == old_reads);
    }
    writable = 0; old_reads = reads;
    assert(read_log(approved, 1) == (uintptr_t)-1 && reads == old_reads);
    writable = 1; root_access = 0; old_checks = checks;
    assert(read_log(approved, sizeof(buffer)) == (uintptr_t)-1);
    assert(read_log(0, 0) == (uintptr_t)-1 && checks == old_checks && reads == old_reads);
    root_access = 1; payload_size = 0;
    assert(read_log(approved, sizeof(buffer)) == 0 && reads == old_reads + 1);

    reset(); approved = (uintptr_t)buffer; approved_size = sizeof(buffer);
    assert(syscall3_raw(SYS_PLATFORM_CTL, X86_PLATFORM_ECAM_INFO, approved, sizeof(ecam)) == 0);
    assert(ecam_reads == 1 && checks == 1 && !memcmp(buffer, &ecam, sizeof(ecam)));
    memset(buffer, 0xa5, sizeof(buffer)); old_checks = checks;
    const uintptr_t bad_sizes[] = {0, sizeof(ecam) - 1, sizeof(ecam) + 1, UINTPTR_MAX};
    for (unsigned i = 0; i < sizeof(bad_sizes) / sizeof(bad_sizes[0]); i++)
        assert(syscall3_raw(SYS_PLATFORM_CTL, X86_PLATFORM_ECAM_INFO, approved, bad_sizes[i]) == (uintptr_t)-1);
    assert(checks == old_checks && ecam_reads == 1);
    assert(syscall3_raw(SYS_PLATFORM_CTL, X86_PLATFORM_ECAM_INFO, 0, sizeof(ecam)) == (uintptr_t)-1);
    assert(ecam_reads == 1);
    root_access = 0; old_checks = checks;
    assert(syscall3_raw(SYS_PLATFORM_CTL, X86_PLATFORM_ECAM_INFO, approved, sizeof(ecam)) == (uintptr_t)-1);
    assert(checks == old_checks && ecam_reads == 1);
    root_access = 1; ecam_ready = 0;
    assert(syscall3_raw(SYS_PLATFORM_CTL, X86_PLATFORM_ECAM_INFO, approved, sizeof(ecam)) == (uintptr_t)-1);
    assert(ecam_reads == 2);
    for (unsigned i = 0; i < sizeof(buffer); i++) assert(buffer[i] == 0xa5);

    char *args[] = {"kmsg", NULL};
    reset(); payload_size = sizeof(payload);
    assert(kmsg_main(1, args) == 0 && allocations == 1 && frees == 1);
    assert(caps == 1 && reads == 1 && checks == 1 && output_size == payload_size && writes == 16);
    assert(!memcmp(output, payload, payload_size) && !error[0]);
    reset(); payload_size = 4113; short_write = 257; interrupted = 1;
    assert(kmsg_main(1, args) == 0 && frees == 1 && output_size == payload_size);
    assert(!memcmp(output, payload, payload_size) && writes > 2);
    reset(); payload_size = 0;
    assert(kmsg_main(1, args) == 0 && frees == 1 && !writes && !output_size);
    reset(); root_access = 0;
    assert(kmsg_main(1, args) == 1 && frees == 1 && !reads && !writes);
    assert(strstr(error, "root required"));
    reset(); alloc_fail = 1;
    assert(kmsg_main(1, args) == 1 && !syscalls && !frees && strstr(error, "allocation failed"));
    reset(); assert(kmsg_main(2, args) == 1 && !allocations && !syscalls && strstr(error, "usage"));
    for (int fail = 1; fail <= 2; fail++) {
        reset(); payload_size = 32; io_fail = fail;
        assert(kmsg_main(1, args) == 1 && frees == 1 && writes == 1 && strstr(error, "write failed"));
    }
    puts("PASS: actual platform/privileged SVC branch/kmsg command: root owner, denied/oversized/invalid/readonly buffers, zero/64KiB/raw output, short writes/EINTR/I/O/allocation errors (host only)");
    return 0;
}
'''
clang = shlex.split(os.environ.get("CLANG", "clang"))
resource = Path(subprocess.check_output(clang + ["-print-resource-dir"], text=True).strip())
with tempfile.TemporaryDirectory(prefix="strix-kmsg-platform-") as directory:
    root = Path(directory)
    for name, content in headers.items():
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content)
    (root / "platform_ctl.c").write_text(platform.read_text())
    (root / "kmsg.c").write_text(command.read_text())
    (root / "svc_case.c").write_text(svc[start:end])
    (root / "test.c").write_text(harness)
    for opt in ("-O0", "-O2"):
        binary = root / ("test" + opt)
        subprocess.run(clang + ["-std=c99", opt, "-g", "-Wall", "-Wextra", "-Werror",
                                "-fsanitize=address,undefined", "-I", str(root),
                                "-I", str(board / "include"), "-I", str(repo / "kernel/kernel/include"),
                                str(root / "test.c"), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True, timeout=30)
        common = clang + ["--target=x86_64-none-elf", "-std=c99", opt, "-ffreestanding",
                          "-nostdinc", "-mno-red-zone", "-Wall", "-Wextra", "-Werror",
                          "-isystem", str(resource / "include")]
        kernel = common.copy()
        for include in (board / "include", board / "kernel/bsp", repo / "kernel/kernel/include",
                        repo / "kernel/lib/include", repo / "kernel/dev/include",
                        repo / "kernel/platform/x86/arch/common/include",
                        repo / "kernel/platform/x86/arch/x64/include"):
            kernel += ["-I", str(include)]
        subprocess.run(kernel + ["-c", str(platform), "-o", str(root / "platform.o")], check=True)
        user = common.copy()
        for include in (board / "include", repo / "system/basic/libc/libewoksys/include",
                        repo / "system/basic/libc/libewoksys/ewoksys/include",
                        repo / "system/platform/x86/include/x86", repo / "kernel/kernel/include",
                        repo / "kernel/platform/x86/arch/common/include", repo / "kernel/lib/include"):
            user += ["-I", str(include)]
        subprocess.run(user + ["-c", str(command), "-o", str(root / "kmsg.o")], check=True)
        print(f"PASS: full platform_ctl/kmsg TUs, real headers, x86_64 freestanding {opt}")
