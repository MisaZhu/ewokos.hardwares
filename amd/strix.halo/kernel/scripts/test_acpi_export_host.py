#!/usr/bin/env python3
"""Root-only ACPI export: exact production platform bodies and SVC root case."""
import os
from pathlib import Path
import shlex
import shutil
import sys
import tempfile

sys.dont_write_bytecode = True
from test_uefi_acpi_host import ARCH, BOARD, BSP, REPO, command, section


HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>
#include <sanitizer/asan_interface.h>
#include <x86_platform.h>
#include <x86_bootinfo.h>
#include <syscalls.h>
#include <cap.h>

_Static_assert(sizeof(ewokos_addr_t)==8, "three-argument 64-bit ABI");
_Static_assert(X86_PLATFORM_ACPI_TABLE_READ==0x106, "public opcode");
_Static_assert(X86_ACPI_TABLE_IVRS==1 && X86_ACPI_TABLE_VFCT==2, "table IDs");
_Static_assert(sizeof(x86_acpi_table_request_t)==24, "request wire size");
_Static_assert(offsetof(x86_acpi_table_request_t,table)==0, "table offset");
_Static_assert(offsetof(x86_acpi_table_request_t,capacity)==4, "capacity offset");
_Static_assert(offsetof(x86_acpi_table_request_t,data)==8, "data offset");
_Static_assert(offsetof(x86_acpi_table_request_t,length)==16, "length offset");
_Static_assert(offsetof(x86_acpi_table_request_t,reserved)==20, "reserved offset");

static unsigned checks, failures;
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; \
    fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#x); } } while(0)
typedef struct { unsigned identity; } proc_t;
typedef struct { ewokos_addr_t gpr[1]; } context_t;
static proc_t thread={1}, owner={2};
static bool root_access;
static unsigned user_checks, getter_calls, cap_checks;
#define ARENA_BYTES 0x20000u
static uint8_t *arena, *tables;
static uint8_t snapshot[ARENA_BYTES], expected_tables[2*65536];
static size_t page;
static bool writable[ARENA_BYTES/4096];
static uint32_t table_lengths[2];
static bool table_ready[2];
static uint8_t *request_bytes, *payload;

static proc_t *get_current_proc(void) { return &thread; }
static proc_t *proc_get_proc(proc_t *p) { assert(p==&thread); return &owner; }
static bool proc_cap_has(proc_t *p, uint32_t type, uint32_t rights) {
    assert(p==&owner && type==CAP_ROOT && rights==0);
    ++cap_checks; return root_access;
}
/* Only page preparation is mocked, never the export validation or copy logic.
   Mirror actual mprotect permissions, including cross-page ranges and wrapping. */
static bool user_write_ok(proc_t *p, ewokos_addr_t address, ewokos_addr_t length) {
    assert(p==&thread); ++user_checks;
    uintptr_t base=(uintptr_t)arena;
    if(!address || !length || address>UINTPTR_MAX-length || address<base ||
            address-base>=ARENA_BYTES || length>ARENA_BYTES-(address-base)) return false;
    size_t first=(address-base)/page, last=(address-base+length-1)/page;
    for(size_t i=first;i<=last;++i) if(!writable[i]) return false;
    return true;
}
int32_t x86_acpi_get_table(uint32_t table, const uint8_t **data, uint32_t *length) {
    /* The request has been prepared before even consulting kernel state. */
    assert(user_checks==1 && root_access); ++getter_calls;
    assert(data && length); *data=NULL; *length=0;
    if(table<1 || table>2 || !table_ready[table-1]) return -1;
    *data=tables+(table-1)*65536; *length=table_lengths[table-1]; return 0;
}
static bool user_read_ok(proc_t *p, ewokos_addr_t address, ewokos_addr_t length) {
    (void)p; (void)address; (void)length; abort();
}
int32_t x86_msix_control(uint32_t operation, x86_msix_request_t *request) {
    (void)operation; (void)request; abort();
}
/* Unrelated platform operations must never be invoked by these tests. */
static void kout_str(const char *s) { (void)s; abort(); }
static uint32_t kout_log_read(char *p,uint32_t n) { (void)p;(void)n;abort(); }
int32_t x86_pci_ecam_get_info(x86_pci_ecam_info_t *p) { (void)p;abort(); }
int32_t x86_iommu_get_boot_snapshot(x86_iommu_snapshot_t *p) { (void)p;abort(); }
int32_t x86_physical_ram_check(uint64_t address,uint64_t bytes) {
    (void)address; (void)bytes; abort();
}
static void io_wait(void) { abort(); }
static uint8_t inb(uint16_t p) { (void)p;abort(); }
static uint32_t inl(uint16_t p) { (void)p;abort(); }
static void outb(uint16_t p,uint8_t v) { (void)p;(void)v;abort(); }
static void outw(uint16_t p,uint16_t v) { (void)p;(void)v;abort(); }
static void outl(uint16_t p,uint32_t v) { (void)p;(void)v;abort(); }
#include "platform_production.c"

static void dispatch(int code, ewokos_addr_t arg0, ewokos_addr_t arg1,
        ewokos_addr_t arg2, context_t *ctx) {
    switch(code) {
#include "svc_case.c"
    default: ctx->gpr[0]=(ewokos_addr_t)-1; return;
    }
}
static ewokos_addr_t read_table(ewokos_addr_t argument,ewokos_addr_t size) {
    context_t ctx={{UINT64_C(0xfeedface)}};
    user_checks=getter_calls=cap_checks=0;
    dispatch(SYS_PLATFORM_CTL,X86_PLATFORM_ACPI_TABLE_READ,argument,size,&ctx);
    CHECK(cap_checks==1);
    return ctx.gpr[0];
}
static void protect(size_t offset,int permissions) {
    assert(offset%page==0 && offset<ARENA_BYTES);
    assert(mprotect(arena+offset,page,permissions)==0);
    writable[offset/page]=(permissions&PROT_WRITE)!=0;
}
static void reset(void) {
    assert(mprotect(arena,ARENA_BYTES,PROT_READ|PROT_WRITE)==0);
    __asan_unpoison_memory_region(arena,ARENA_BYTES);
    memset(arena,0xa5,ARENA_BYTES);
    for(size_t i=0;i<ARENA_BYTES/page;++i) writable[i]=true;
    root_access=true; table_ready[0]=table_ready[1]=true;
    request_bytes=arena+page+1; payload=arena+4*page+3;
}
static x86_acpi_table_request_t make_request(uint32_t id,uint32_t cap,uint64_t data) {
    x86_acpi_table_request_t r={.table=id,.capacity=cap,.data=data,
        .length=0xdeadbeef,.reserved=0};
    return r;
}
static void store(x86_acpi_table_request_t r) { memcpy(request_bytes,&r,sizeof(r)); }
static void fail_case(ewokos_addr_t argument,ewokos_addr_t size,size_t denied_page,
        int permissions,unsigned expected_users,unsigned expected_getters) {
    memcpy(snapshot,arena,ARENA_BYTES);
    if(denied_page!=SIZE_MAX) protect(denied_page,permissions);
    CHECK(read_table(argument,size)==(ewokos_addr_t)-1);
    CHECK(user_checks==expected_users && getter_calls==expected_getters);
    if(denied_page!=SIZE_MAX) protect(denied_page,PROT_READ|PROT_WRITE);
    CHECK(!memcmp(arena,snapshot,ARENA_BYTES)); /* No partial request or payload writes. */
    CHECK(!memcmp(tables,expected_tables,sizeof(expected_tables)));
}
static void fail_request(x86_acpi_table_request_t r,unsigned users,unsigned getters) {
    store(r); fail_case((uintptr_t)request_bytes,24,SIZE_MAX,0,users,getters);
}
static void test_root_and_request(void) {
    reset(); store(make_request(1,0,0)); root_access=false;
    fail_case((uintptr_t)request_bytes,24,SIZE_MAX,0,0,0);
    /* Real inaccessible request: non-root must not prepare/read it at all. */
    fail_case((uintptr_t)request_bytes,24,page,PROT_NONE,0,0);
    reset(); store(make_request(1,0,0));
    const ewokos_addr_t bad_sizes[]={0,1,23,25,UINT64_C(0x100000018),UINT64_MAX};
    for(unsigned i=0;i<sizeof(bad_sizes)/sizeof(bad_sizes[0]);++i)
        fail_case((uintptr_t)request_bytes,bad_sizes[i],page,PROT_NONE,0,0);
    const ewokos_addr_t addresses[]={0,1,UINT64_MAX,UINT64_MAX-12,
        (uintptr_t)arena+ARENA_BYTES,(uintptr_t)arena+ARENA_BYTES-12};
    for(unsigned i=0;i<sizeof(addresses)/sizeof(addresses[0]);++i)
        fail_case(addresses[i],24,SIZE_MAX,0,1,0);
    fail_case((uintptr_t)request_bytes,24,page,PROT_NONE,1,0);
    fail_case((uintptr_t)request_bytes,24,page,PROT_READ,1,0);
    /* Header straddles a writable and a genuinely inaccessible page. */
    request_bytes=arena+2*page-12; store(make_request(1,0,0));
    fail_case((uintptr_t)request_bytes,24,2*page,PROT_NONE,1,0);
}
static void test_semantic_rejection(void) {
    reset(); x86_acpi_table_request_t r=make_request(1,0,0); r.reserved=1;
    fail_request(r,1,0); r.reserved=UINT32_MAX; fail_request(r,1,0);
    r=make_request(1,65537,(uintptr_t)payload); fail_request(r,1,0);
    r.capacity=UINT32_MAX; fail_request(r,1,0);
    const uint32_t unknown[]={0,3,UINT32_MAX};
    for(unsigned i=0;i<3;++i) fail_request(make_request(unknown[i],0,0),1,1);
    for(unsigned id=1;id<=2;++id) {
        reset(); table_ready[id-1]=false;
        fail_request(make_request(id,0,0),1,1);
        fail_request(make_request(id,65536,(uintptr_t)payload),1,1);
        reset();
        fail_request(make_request(id,0,(uintptr_t)payload),1,1);
        fail_request(make_request(id,0,UINT64_MAX),1,1);
        fail_request(make_request(id,table_lengths[id-1]-1,(uintptr_t)payload),1,1);
        fail_request(make_request(id,1,0),1,1); /* Short capacity before payload preparation. */
        const uint64_t invalid[]={0,1,UINT64_MAX,UINT64_MAX-16,
            (uintptr_t)arena+ARENA_BYTES,(uintptr_t)arena+ARENA_BYTES-16};
        for(unsigned i=0;i<sizeof(invalid)/sizeof(invalid[0]);++i) {
            bool wraps=invalid[i]>UINT64_MAX-table_lengths[id-1];
            fail_request(make_request(id,65536,invalid[i]),wraps?1:2,1);
        }
        store(make_request(id,65536,(uintptr_t)payload));
        fail_case((uintptr_t)request_bytes,24,4*page,PROT_NONE,2,1);
        fail_case((uintptr_t)request_bytes,24,4*page,PROT_READ,2,1);
        /* The first payload bytes are writable; its last page is not. */
        store(make_request(id,65536,(uintptr_t)arena+5*page-16));
        fail_case((uintptr_t)request_bytes,24,5*page,PROT_READ,2,1);
    }
}
static void test_aliases(void) {
    for(unsigned id=1;id<=2;++id) {
        reset(); uint32_t n=table_lengths[id-1]; uintptr_t r=(uintptr_t)request_bytes;
        const uintptr_t overlaps[]={r,r+1,r+23,r-1,r-n+1,r-8};
        for(unsigned i=0;i<sizeof(overlaps)/sizeof(overlaps[0]);++i)
            fail_request(make_request(id,65536,overlaps[i]),2,1);
    }
}
static void successful(x86_acpi_table_request_t request) {
    store(request); memcpy(snapshot,arena,ARENA_BYTES);
    CHECK(read_table((uintptr_t)request_bytes,24)==0);
    CHECK(user_checks==(request.capacity?2u:1u) && getter_calls==1);
    x86_acpi_table_request_t actual; memcpy(&actual,request_bytes,sizeof(actual));
    request.length=table_lengths[request.table-1];
    CHECK(!memcmp(&actual,&request,sizeof(request)));
    memcpy(snapshot+(request_bytes-arena),&request,sizeof(request));
    if(request.capacity)
        memcpy(snapshot+(request.data-(uintptr_t)arena),tables+(request.table-1)*65536,request.length);
    CHECK(!memcmp(arena,snapshot,ARENA_BYTES)); /* Capacity tail and all guards unchanged. */
    CHECK(!memcmp(tables,expected_tables,sizeof(expected_tables)));
}
static void test_query_and_fetch(void) {
    for(unsigned id=1;id<=2;++id) {
        reset();
        for(unsigned repeat=0;repeat<3;++repeat) {
            successful(make_request(id,0,0));
            successful(make_request(id,table_lengths[id-1],(uintptr_t)payload));
            successful(make_request(id,65536,(uintptr_t)payload));
        }
        /* Adjacent half-open intervals are legal, including unaligned bytes. */
        if(table_lengths[id-1]<page) {
            successful(make_request(id,65536,(uintptr_t)request_bytes+24));
            successful(make_request(id,65536,(uintptr_t)request_bytes-table_lengths[id-1]));
        }
        /* Only actual length is prepared; unused capacity may cross a RO page. */
        if(table_lengths[id-1]<page-32) {
            protect(5*page,PROT_READ);
            successful(make_request(id,65536,(uintptr_t)payload));
            protect(5*page,PROT_READ|PROT_WRITE);
        }
    }
}
static void synthesize(uint8_t *p,const char *signature,uint32_t length) {
    memset(p,0,65536); memcpy(p,signature,4); memcpy(p+4,&length,4); p[8]=1;
    for(uint32_t i=36;i<length;++i) p[i]=(uint8_t)(i*17+3);
    uint8_t sum=0; for(uint32_t i=0;i<length;++i) sum=(uint8_t)(sum+p[i]);
    p[9]=(uint8_t)(0u-sum);
}
int main(void) {
    page=(size_t)sysconf(_SC_PAGESIZE);
    assert(page>=4096 && ARENA_BYTES%page==0);
    arena=mmap(NULL,ARENA_BYTES,PROT_READ|PROT_WRITE,MAP_PRIVATE|MAP_ANON,-1,0);
    tables=mmap(NULL,2*65536,PROT_READ|PROT_WRITE,MAP_PRIVATE|MAP_ANON,-1,0);
    assert(arena!=MAP_FAILED && tables!=MAP_FAILED);
    const uint32_t lengths[]={36,111,65536};
    for(unsigned n=0;n<3;++n) {
        assert(mprotect(tables,2*65536,PROT_READ|PROT_WRITE)==0);
        table_lengths[0]=table_lengths[1]=lengths[n];
        synthesize(tables,"IVRS",lengths[n]); synthesize(tables+65536,"VFCT",lengths[n]);
        memcpy(expected_tables,tables,sizeof(expected_tables));
        assert(mprotect(tables,2*65536,PROT_READ)==0); /* Immutable kernel getter fixtures. */
        test_root_and_request(); test_semantic_rejection(); test_aliases(); test_query_and_fetch();
    }
    munmap(arena,ARENA_BYTES); munmap(tables,2*65536);
    printf("ACPI export: %u checks, %u failures (real platform bodies + exact SVC root case; no PCI/MMIO)\n",
        checks,failures);
    return failures?1:0;
}
'''


def main():
    if len(sys.argv) != 1:
        raise SystemExit("usage: test_acpi_export_host.py")
    # Preserve complete function bodies. Only headers/platform dependencies are
    # supplied by the host harness, not a replacement acpi_table_read function.
    source = (BSP / "platform_ctl.c").read_text()
    production = source[source.index("#define PLATFORM_RESET "):]
    for required in ("static ewokos_addr_t acpi_table_read(",
                     "ewokos_addr_t platform_control_arch("):
        if required not in production:
            raise RuntimeError("production extraction omitted " + required)
    svc = (REPO / "kernel/kernel/src/svc.c").read_text()
    handler = svc[svc.index("static inline void _svc_handler("):]
    root_case = section(handler, "    case SYS_PLATFORM_CTL:", "    case SYS_EXIT:")
    if "proc_cap_has(proc_get_proc(get_current_proc()), CAP_ROOT, 0)" not in root_case:
        raise RuntimeError("actual SVC root-owner gate moved; update extraction, never stub it")
    cc = shlex.split(os.environ.get("CC", "clang"))
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    env = os.environ.copy()
    env["ASAN_OPTIONS"] = "abort_on_error=1:" + env.get("ASAN_OPTIONS", "")
    env["UBSAN_OPTIONS"] = "halt_on_error=1:print_stacktrace=1:" + env.get("UBSAN_OPTIONS", "")
    runner, parent = [], None
    if sys.platform == "darwin":
        if shutil.which("orb") is None:
            raise SystemExit("Existing Linux/Orb toolchain required; no dependency installation")
        cc = ["orb", "cc"]
        runner = ["orb", "env", "ASAN_OPTIONS=" + env["ASAN_OPTIONS"],
                  "UBSAN_OPTIONS=" + env["UBSAN_OPTIONS"]]
        parent = str(REPO)
    dirs = [BSP, BOARD / "include", REPO / "kernel/kernel/include", ARCH / "common/include"]
    includes = [item for d in dirs for item in ("-I", str(d))]
    success = True
    with tempfile.TemporaryDirectory(prefix=".tmp-acpi-export-host-", dir=parent) as directory:
        root = Path(directory)
        (root / "platform_production.c").write_text(production)
        (root / "svc_case.c").write_text(root_case)
        (root / "test.c").write_text(HARNESS)
        for opt in ("-O0", "-O2"):
            binary = root / ("test" + opt[1:])
            flags = ["-std=gnu11", opt, "-g", "-Wall", "-Wextra", "-Werror",
                     "-fno-omit-frame-pointer", "-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
            built = command(cc + flags + includes + [str(root / "test.c"), "-o", str(binary)],
                            "Build ACPI export host " + opt)
            success &= built
            if built:
                success &= command(runner + [str(binary)], "Run ACPI export ASan + UBSan " + opt, env)
            # No mocked headers for complete production TUs. Compilation is not linking/booting.
            kernel_dirs = [REPO / "kernel/lib/include", REPO / "kernel/dev/include",
                           ARCH / "x64", ARCH / "common/include/mm"]
            extra = [item for d in kernel_dirs for item in ("-I", str(d))]
            freestanding = clang + ["-target", "x86_64-none-elf", "-std=gnu11", opt,
                                    "-ffreestanding", "-fno-builtin", "-fno-stack-protector",
                                    "-mno-red-zone", "-mno-mmx", "-mno-sse", "-mno-sse2",
                                    "-Wall", "-Wextra", "-DKERNEL_SMP", "-DMAX_CORE_NUM=64"]
            for tu in (BSP / "platform_ctl.c", REPO / "kernel/kernel/src/svc.c"):
                success &= command(freestanding + includes + extra +
                                   ["-c", str(tu), "-o", str(root / (tu.stem + opt[1:] + ".o"))],
                                   "Complete production TU with real headers: " + str(tu) + " " + opt)
    print("\nHost-only ACPI export validation complete; no production/config changes, kernel link or boot.")
    return 0 if success else 1


if __name__ == "__main__":
    raise SystemExit(main())
