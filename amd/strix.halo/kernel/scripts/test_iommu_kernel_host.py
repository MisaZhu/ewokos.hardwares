#!/usr/bin/env python3
"""Exact early IOMMU/RAM/export bodies; synthetic RO memory, never devices."""
import os
from pathlib import Path
import shlex
import shutil
import sys
import tempfile

sys.dont_write_bytecode = True
from test_uefi_acpi_host import ARCH, BOARD, BSP, REPO, command, section


CPUID = '__asm__ volatile("cpuid" : "+a"(a), "=b"(b), "+c"(c), "=d"(d));'
CR3 = '__asm__ volatile("mov %%cr3, %%rax; mov %%rax, %%cr3" ::: "rax", "memory");'


def extract():
    source = (BSP / "hw_info_arch.c").read_text()
    globals_and_ram = section(source, "uint64_t x86_rd_base", "ewokos_addr_t _core_base_offset")
    globals_and_ram += section(source, "#define X86_MEM_RUNS_MAX", "static int32_t x86_bios_e820_memory")
    globals_and_ram += section(source, "#define MADT_ENTRY_LAPIC", "/* This runs in sys_info_init_arch")
    globals_and_ram += section(source, "static uint32_t x86_madt_apic_count", "/* unified entry:")
    globals_and_ram += section(source, "static void x86_bootinfo_copy_table(", "void sys_info_init_arch(void)")
    globals_and_ram += section(source, "#define MB_SPARE_VA ", "static uint64_t mb2_window(")
    early = section(source, "typedef struct {\n    uint32_t physical_bits;", "/* Framebuffer writes")
    if early.count(CPUID) != 2 or early.count(CR3) != 2 or early.count("__asm__") != 4:
        raise RuntimeError("early hardware asm changed: refuse broad substitutions")
    mocked = early.replace(CPUID, "mock_cpuid(&a, &b, &c, &d);").replace(CR3, "mock_flush();")
    if mocked.replace("mock_cpuid(&a, &b, &c, &d);", CPUID).replace("mock_flush();", CR3) != early:
        raise RuntimeError("early extraction changed non-hardware code")
    initialization = section(source, "void sys_info_init_arch(void)", "/* get/create the next-level")
    for earlier, later in (("x86_parse_bootinfo();", "x86_iommu_capture_early();"),
                           ("x86_iommu_capture_early();", "ewok_early_stage(4);"),
                           ("ewok_early_stage(4);", "x86_early_map_pci_mmio();")):
        if initialization.count(earlier) != 1 or initialization.index(earlier) >= initialization.index(later):
            raise RuntimeError("production early initialization order changed")
    if source.index("static void mb2_unwindow(void)") >= source.index(early):
        raise RuntimeError("early adapter moved before mb2_unwindow")
    for name, end in (("static uint64_t mb2_window(", "static void mb2_unwindow("),
                      ("static void mb2_unwindow(", "typedef struct {\n    uint32_t physical_bits;")):
        original = section(source, name, end)
        if original.count(CR3) != 1 or "mock_" in original or "0x9b" in original:
            raise RuntimeError("legacy mb2 mapping unexpectedly changed")
    kernel = (REPO / "kernel/kernel/src/kernel.c").read_text()
    boot = kernel[kernel.index("    sys_info_init();"):]
    if boot.index("    sys_info_init();") >= boot.index("if(sd_init() != 0)"):
        raise RuntimeError("SD initialization precedes sys_info_init")
    hw = (REPO / "kernel/kernel/src/hw_info.c").read_text()
    if "    sys_info_init_arch();" not in section(hw, "void sys_info_init(void)", "void sys_info_config("):
        raise RuntimeError("real sys_info_init no longer calls the board initializer")
    platform = (BSP / "platform_ctl.c").read_text()
    platform = platform[platform.index("#define PLATFORM_RESET "):]
    svc = (REPO / "kernel/kernel/src/svc.c").read_text()
    handler = svc[svc.index("static inline void _svc_handler("):]
    root_case = section(handler, "    case SYS_PLATFORM_CTL:", "    case SYS_EXIT:")
    if "proc_cap_has(proc_get_proc(get_current_proc()), CAP_ROOT, 0)" not in root_case:
        raise RuntimeError("actual SVC root-owner gate changed")
    bios = section(source, "static int32_t x86_bios_e820_memory(", "/* ---- ACPI MADT parsing")
    return globals_and_ram, mocked, initialization, platform, root_case, bios


HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>
#include <sys/mman.h>
#include <unistd.h>
#include <sanitizer/asan_interface.h>
#include <kernel/proc.h>
#include <kernel/cap.h>
#include <x86_platform.h>
#include <x86_bootinfo.h>
#include <x86_acpi_tables.h>

_Static_assert(sizeof(ewokos_addr_t)==8, "64-bit scalar ABI");
_Static_assert(X86_PLATFORM_IOMMU_SNAPSHOT==0x107u, "snapshot opcode");
_Static_assert(X86_PLATFORM_PHYS_RAM_CHECK==0x108u, "RAM opcode");
_Static_assert(sizeof(x86_iommu_snapshot_t)==3856, "fixed snapshot length");
_Static_assert(sizeof(x86_iommu_state_t)==120, "snapshot state length");
_Static_assert(offsetof(x86_iommu_snapshot_t,units)==16, "snapshot prefix");
_Static_assert(sizeof(((context_t *)0)->gpr[0])==8, "real SVC return register");

static unsigned checks, failures, memcpy_calls;
static void *observed_copy(void *d,const void *s,size_t n) {
    ++memcpy_calls; return memcpy(d,s,n);
}
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; \
    fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#x); } } while(0)
static void wire_put16(uint8_t *p,uint16_t value) { memcpy(p,&value,2); }
static void wire_put32(uint8_t *p,uint32_t value) { memcpy(p,&value,4); }
static void wire_put64(uint8_t *p,uint64_t value) { memcpy(p,&value,8); }
static void sumfix(uint8_t *p,uint32_t length) {
    uint8_t sum=0; p[9]=0;
    for(uint32_t i=0;i<length;++i) sum=(uint8_t)(sum+p[i]);
    p[9]=(uint8_t)(0u-sum);
}
static void sdt(uint8_t *p,const char *sig,uint32_t length) {
    memset(p,0,length); memcpy(p,sig,4); wire_put32(p+4,length); p[8]=2; sumfix(p,length);
}
static void *mapping(uintptr_t address,size_t bytes,int protection) {
    void *p=mmap((void *)address,bytes,protection,MAP_PRIVATE|MAP_ANON,-1,0);
    if(p==MAP_FAILED || (address && (uintptr_t)p!=address)) {
        fprintf(stderr,"ENVIRONMENT FAILURE: exact non-destructive mmap %lx: %p\n",
                (unsigned long)address,p);
        if(p!=MAP_FAILED) munmap(p,bytes);
        exit(2);
    }
    return p;
}

sys_info_t _sys_info;
uint64_t x86_uefi_bootinfo;
static uint32_t x86_ioapic_gsi_base;
static uint64_t x86_ioapic_phys;
static uint8_t x86_isa_gsi[16];
static uint16_t x86_isa_flags[16];
#define CPU_MAX_CORES 64u
static void x86_smp_mapping_reset(void) {}
static void x86_smp_set_apic_id(uint32_t c,uint32_t a) { (void)c;(void)a; }
static unsigned unavailable_logs, snapshot_logs;
static int kernel_log(const char *fmt,...) {
    if(strstr(fmt,"IOMMU snapshot unavailable")) ++unavailable_logs;
    else if(strstr(fmt,"IOMMU snapshot %u units")) ++snapshot_logs;
    return 0;
}
#define printf kernel_log
#define memcpy observed_copy
#include "kernel_production.c"
#undef memcpy
#undef printf

#define WINDOW UINT64_C(0xc0000000)
#define WINDOW_BYTES UINT64_C(0x40000000)
#define WINDOW_MASK (WINDOW_BYTES-1u)
#define BIOS_E820_ADDR UINT64_C(0x18040000)
#define BIOS_E820_MAGIC UINT64_C(0x45383230)
/* WHY: the E820 physical backing is relocated, not its production parser. */
#include "bios_production.c"

static uint64_t mock_pdpt[512];
#define boot_pdpt mock_pdpt[0]
static uint64_t old_entry, flush_values[1024];
static unsigned flush_count, reads, expected_reads, cpuid_calls;
static uint32_t cpuid_max=0x80000008u, cpuid_bits=48;
static bool active;
static uint8_t *window, *active_page;
static size_t page;
static uint8_t *boot_bytes;
static x86_bootinfo_t *bi;
#define PHYSICAL_PAGES 64u
static struct { uint64_t address; uint8_t bytes[4096]; } backing[PHYSICAL_PAGES];
static unsigned backing_count;
static struct { uint64_t address; unsigned bytes; char kind; uint64_t value; } trace[512];
static unsigned pci_reads, mmio_reads;

static void mock_cpuid(uint32_t *a,uint32_t *b,uint32_t *c,uint32_t *d) {
    CHECK(*c==0); ++cpuid_calls;
    if(*a==0x80000000u) { CHECK(cpuid_calls==1); *a=cpuid_max; }
    else { CHECK(*a==0x80000008u && cpuid_calls==2); *a=cpuid_bits|0x12340000u; }
    *b=0xabcdef01u; *c=0x87654321u; *d=0x76543210u;
}
static uint8_t *physical_page(uint64_t address) {
    uint64_t base=address&~UINT64_C(4095);
    for(unsigned i=0;i<backing_count;++i) if(backing[i].address==base) return backing[i].bytes;
    assert(backing_count<PHYSICAL_PAGES);
    backing[backing_count].address=base;
    memset(backing[backing_count].bytes,0xa6,4096);
    return backing[backing_count++].bytes;
}
static void queue_read(char kind,uint64_t address,unsigned bytes,uint64_t value) {
    assert(expected_reads<512 && (bytes==4 || bytes==8));
    assert((address&4095u)+bytes<=4096);
    trace[expected_reads].address=address; trace[expected_reads].bytes=bytes;
    trace[expected_reads].kind=kind; trace[expected_reads++].value=value;
    uint8_t *p=physical_page(address)+(address&4095u);
    memcpy(p,&value,bytes);
}
static void mock_flush(void) {
    assert(flush_count<1024); flush_values[flush_count++]=mock_pdpt[3];
    if(active) {
        CHECK(mock_pdpt[3]==old_entry);
        __asan_unpoison_memory_region(active_page,page);
        assert(mprotect(active_page,page,PROT_NONE)==0);
        active_page=NULL; active=false;
        return;
    }
    assert(reads<expected_reads);
    uint64_t address=trace[reads].address;
    CHECK(mock_pdpt[3]==((address&~WINDOW_MASK)|UINT64_C(0x9b)));
    CHECK((mock_pdpt[3]&WINDOW_MASK)==0x9b);
    uint64_t physical_base=mock_pdpt[3]&~WINDOW_MASK;
    assert(address>=physical_base && address-physical_base<=WINDOW_BYTES-trace[reads].bytes);
    uintptr_t va=WINDOW+((address&~UINT64_C(4095))-physical_base);
    assert(va>=WINDOW && va<=WINDOW+WINDOW_BYTES-page && va%page==0);
    active_page=(uint8_t *)va;
    assert(mprotect(active_page,page,PROT_READ|PROT_WRITE)==0);
    memcpy(active_page,physical_page(address),page);
    memcpy(active_page+(address&4095u),&trace[reads].value,trace[reads].bytes);
    assert(mprotect(active_page,page,PROT_READ)==0);
    __asan_poison_memory_region(active_page,page);
    __asan_unpoison_memory_region(active_page+(address&4095u),trace[reads].bytes);
    if(trace[reads].kind=='P') ++pci_reads;
    else { CHECK(trace[reads].kind=='M'); ++mmio_reads; }
    ++reads; active=true;
}
#define printf kernel_log
#include "early_production.c"
#undef printf

static jmp_buf stage_stop;
static bool stage_should_have_snapshot;
static unsigned stage_calls, forbidden_calls;
static uint32_t interrupt_table_start;
static void ewok_early_stage(int n) {
    ++stage_calls;
    CHECK(n==4 && !active && reads==expected_reads);
    CHECK(x86_firmware_ram_count==1 && x86_physical_ram_check(0x100000,4096)==0);
    CHECK((x86_iommu_boot_snapshot.version==1)==stage_should_have_snapshot);
    CHECK(mock_pdpt[3]==old_entry);
    longjmp(stage_stop,1);
}
static void x86_early_map_pci_mmio(void) { ++forbidden_calls; abort(); }
static void x86_detect_smp_topology(void) { ++forbidden_calls; abort(); }
static uint32_t get_cpu_cores(void) { ++forbidden_calls; abort(); }
#include "initialization_production.c"

static proc_t thread, owner;
static bool root_access;
static unsigned cap_checks, user_checks;
#define ARENA_BYTES 0x6000u
static uint8_t *arena;
static bool writable[ARENA_BYTES/4096];
proc_t *get_current_proc(void) { return &thread; }
proc_t *proc_get_proc(proc_t *p) { CHECK(p==&thread); return &owner; }
bool proc_cap_has(proc_t *p,uint32_t type,uint32_t rights) {
    CHECK(p==&owner && type==CAP_ROOT && rights==0);
    ++cap_checks; return root_access;
}
bool user_write_ok(proc_t *p,ewokos_addr_t address,ewokos_addr_t bytes) {
    CHECK(p==&thread); ++user_checks;
    uintptr_t base=(uintptr_t)arena;
    if(!address || !bytes || address>UINTPTR_MAX-bytes || address<base ||
            address-base>=ARENA_BYTES || bytes>ARENA_BYTES-(address-base)) return false;
    size_t first=(address-base)/page,last=(address-base+bytes-1)/page;
    for(size_t i=first;i<=last;++i) if(!writable[i]) return false;
    return true;
}
bool user_read_ok(proc_t *p,ewokos_addr_t address,ewokos_addr_t bytes) {
    (void)p;(void)address;(void)bytes;abort();
}
int32_t x86_msix_control(uint32_t operation,x86_msix_request_t *request) {
    (void)operation;(void)request;abort();
}
static void kout_str(const char *s) { (void)s;abort(); }
static uint32_t kout_log_read(char *p,uint32_t n) { (void)p;(void)n;abort(); }
static void io_wait(void) { abort(); }
static uint8_t inb(uint16_t p) { (void)p;abort(); }
static uint32_t inl(uint16_t p) { (void)p;abort(); }
static void outb(uint16_t p,uint8_t v) { (void)p;(void)v;abort(); }
static void outw(uint16_t p,uint16_t v) { (void)p;(void)v;abort(); }
static void outl(uint16_t p,uint32_t v) { (void)p;(void)v;abort(); }
#define memcpy observed_copy
#include "platform_production.c"
#undef memcpy
static void dispatch(int32_t code,ewokos_addr_t arg0,ewokos_addr_t arg1,
        ewokos_addr_t arg2,context_t *ctx) {
    switch(code) {
#include "svc_case.c"
    default: ctx->gpr[0]=(ewokos_addr_t)-1; return;
    }
}

static void reset_io(uint64_t saved) {
    CHECK(!active);
    memset(mock_pdpt,0x5c,sizeof(mock_pdpt)); old_entry=saved; mock_pdpt[3]=saved;
    flush_count=reads=expected_reads=pci_reads=mmio_reads=cpuid_calls=backing_count=0;
    cpuid_max=0x80000008u; cpuid_bits=48;
    unavailable_logs=snapshot_logs=0;
}
static void complete_io(void) {
    CHECK(!active && reads==expected_reads && mock_pdpt[3]==old_entry);
    CHECK(flush_count==2*reads);
    for(unsigned i=0;i<reads;++i) {
        CHECK(flush_values[2*i]==((trace[i].address&~WINDOW_MASK)|UINT64_C(0x9b)));
        CHECK(flush_values[2*i+1]==old_entry);
    }
    for(unsigned i=0;i<512;++i) if(i!=3) CHECK(mock_pdpt[i]==UINT64_C(0x5c5c5c5c5c5c5c5c));
}
static void reset_boot(void) {
    __asan_unpoison_memory_region(boot_bytes,X86_BOOTINFO_BUFFER_BYTES);
    assert(mprotect(boot_bytes,X86_BOOTINFO_BUFFER_BYTES,PROT_READ|PROT_WRITE)==0);
    memset(boot_bytes,0,X86_BOOTINFO_BUFFER_BYTES);
    memset(&_sys_info,0,sizeof(_sys_info)); _sys_info.total_phy_mem_size=512*MB;
    memset(&x86_platform_data,0,sizeof(x86_platform_data));
    x86_mem_run_count=x86_firmware_ram_count=x86_ivrs_length=x86_vfct_length=0;
    memset(&x86_iommu_boot_snapshot,0,sizeof(x86_iommu_boot_snapshot));
    memset(&x86_ecam_info,0,sizeof(x86_ecam_info));
    x86_uefi_madt_pending=0; x86_uefi_madt_ptr=NULL; x86_uefi_madt_len=0;
    x86_rd_base=x86_rd_size=0; x86_uefi_bootinfo=(uintptr_t)bi;
    bi->magic=X86_BOOTINFO_MAGIC; bi->version=5;
    bi->memmap_addr=(uintptr_t)boot_bytes+X86_BOOTINFO_MAP_OFFSET;
    bi->memmap_dsize=sizeof(x86_efi_memdesc_t);
}
static void descriptor(unsigned index,uint32_t type,uint64_t base,uint64_t pages,uint64_t attr) {
    x86_efi_memdesc_t d={.Type=type,.PhysicalStart=base,.NumberOfPages=pages,.Attribute=attr};
    assert((uint64_t)index*bi->memmap_dsize+sizeof(d)<=X86_BOOTINFO_MAP_CAPACITY);
    memcpy(boot_bytes+X86_BOOTINFO_MAP_OFFSET+index*bi->memmap_dsize,&d,sizeof(d));
    if(bi->memmap_count<=index) bi->memmap_count=index+1;
}
static void one_ram(void) { descriptor(0,7,0x100000,0x1ff00,8); }
static void mcfg(uint64_t base,uint16_t segment,uint8_t first,uint8_t last) {
    uint8_t *p=boot_bytes+X86_BOOTINFO_MCFG_OFFSET;
    sdt(p,"MCFG",60); wire_put64(p+44,base); wire_put16(p+52,segment);
    p[54]=first; p[55]=last; sumfix(p,60);
    bi->mcfg_addr=(uintptr_t)p; bi->mcfg_len=60;
}
static uint32_t hd(uint8_t *p,uint32_t at,uint8_t type,uint16_t segment,
        uint16_t devid,uint16_t cap,uint64_t base,uint64_t efr,uint64_t efr2) {
    unsigned bytes=type==0x10?24:40;
    memset(p+at,0,bytes); p[at]=type; wire_put16(p+at+2,bytes);
    wire_put16(p+at+4,devid); wire_put16(p+at+6,cap); wire_put64(p+at+8,base);
    wire_put16(p+at+16,segment);
    if(bytes==40) { wire_put64(p+at+24,efr); wire_put64(p+at+32,efr2); }
    return at+bytes;
}
#define SEGMENT 7u
#define DEVID 0x5678u
#define CAP 0x40u
#define ECAM UINT64_C(0x400000000)
#define IOMMU UINT64_C(0x1234fed80000)
#define EFR UINT64_C(0x0123456789abcdef)
#define EFR2 UINT64_C(0x1020304050607080)
static uint32_t raw_pci[5];
static uint64_t raw_mmio[9];
static const uint32_t pci_offsets[]={0,8,CAP,CAP+4,CAP+8};
static const uint64_t mmio_offsets[]={0x18,0,8,0x10,0x2020,0x30,0x1a0,0x18,0};
static void default_raw(uint64_t base) {
    raw_pci[0]=0x14511022; raw_pci[1]=0x0806007f; raw_pci[2]=0x1234000f;
    raw_pci[3]=(uint32_t)base; raw_pci[4]=(uint32_t)(base>>32);
    raw_mmio[0]=raw_mmio[7]=UINT64_C(0x8091000000000001);
    raw_mmio[1]=raw_mmio[8]=UINT64_C(0x123450001);
    raw_mmio[2]=UINT64_C(0x234560009); raw_mmio[3]=UINT64_C(0x34567000a);
    raw_mmio[4]=UINT64_C(0xfedcba9876543210); raw_mmio[5]=EFR; raw_mmio[6]=EFR2;
}
static void queued_unit(uint64_t ecam,uint16_t devid,uint64_t base,bool mmio) {
    uint64_t pci=ecam+((uint64_t)(devid>>8)<<20)+
        ((uint64_t)((devid>>3)&31u)<<15)+((uint64_t)(devid&7u)<<12);
    for(unsigned i=0;i<5;++i) queue_read('P',pci+pci_offsets[i],4,raw_pci[i]);
    if(mmio) for(unsigned i=0;i<9;++i) queue_read('M',base+mmio_offsets[i],8,raw_mmio[i]);
}
static void ivrs(bool reverse,bool unsupported,uint64_t base) {
    uint8_t *p=boot_bytes+X86_BOOTINFO_IVRS_OFFSET;
    sdt(p,"IVRS",128); uint32_t n=48;
    n=hd(p,n,reverse?0x11:0x10,SEGMENT,DEVID,CAP,base,EFR,EFR2);
    n=hd(p,n,reverse?0x10:0x11,SEGMENT,DEVID,CAP,base,EFR,EFR2);
    if(unsupported) { memset(p+n,0,6); p[n]=0x99; wire_put16(p+n+2,6); n+=6; }
    wire_put32(p+4,n); sumfix(p,n);
    bi->ivrs_addr=(uintptr_t)p; bi->ivrs_len=n;
}
static void ready_boot(bool reverse,bool unsupported,uint64_t base) {
    reset_boot(); one_ram(); mcfg(ECAM,SEGMENT,0x40,0x7f); ivrs(reverse,unsupported,base);
}
static void snapshot_values(const x86_iommu_snapshot_t *s) {
    CHECK(s->version==1 && s->count==1 && s->reserved==0);
    const x86_iommu_state_t *u=&s->units[0];
    CHECK(u->segment==SEGMENT && u->devid==DEVID && u->ivhd_type==0x11);
    CHECK(u->base==IOMMU && u->capability_offset==CAP && u->reserved0==0);
    CHECK(u->pci_identity==raw_pci[0] && u->pci_class==raw_pci[1]);
    CHECK(u->pci_cap==raw_pci[2] && u->pci_base_low==raw_pci[3] && u->pci_base_high==raw_pci[4]);
    CHECK(u->control==raw_mmio[0] && u->device_table==raw_mmio[1]);
    CHECK(u->command_buffer==raw_mmio[2] && u->event_buffer==raw_mmio[3]);
    CHECK(u->status==raw_mmio[4] && u->efr==raw_mmio[5] && u->efr2==raw_mmio[6]);
    CHECK(u->table_efr==EFR && u->table_efr2==EFR2);
    const uint8_t *tail=(const uint8_t *)&s->units[1];
    for(size_t i=0;i<(X86_IOMMU_MAX_UNITS-1)*sizeof(*u);++i) CHECK(tail[i]==0);
    const uint8_t *padding=(const uint8_t *)u+36;
    for(unsigned i=0;i<4;++i) CHECK(padding[i]==0);
}

static void test_width_and_window(void) {
    const uint32_t bits[]={0,1,11,12,13,48,52,53,255};
    for(unsigned i=0;i<sizeof(bits)/sizeof(bits[0]);++i) {
        reset_io(UINT64_C(0x8000000123456003)); cpuid_bits=bits[i];
        CHECK(x86_early_physical_bits()==((bits[i]>=12 && bits[i]<=52)?bits[i]:0));
        CHECK(cpuid_calls==2 && flush_count==0);
    }
    const uint32_t max_leaves[]={0,0x80000000u,0x80000007u,0x80000008u,UINT32_MAX};
    for(unsigned i=0;i<5;++i) {
        reset_io(3); cpuid_max=max_leaves[i];
        CHECK(x86_early_physical_bits()==(i<3?0:48)); CHECK(cpuid_calls==(i<3?1u:2u));
    }
    const uint32_t widths[]={0,12,48,52};
    for(unsigned i=0;i<4;++i) {
        x86_iommu_early_context_t c={widths[i]}; uint64_t v=0xfeedface;
        reset_io(UINT64_C(0x8000000123456003));
        CHECK(x86_iommu_early_range(&c,UINT64_MAX-3,4)==-1);
        CHECK(x86_iommu_early_range(&c,UINT64_MAX,8)==-1);
        CHECK(x86_iommu_early_mmio64(&c,UINT64_MAX-7,&v)==-1 && v==0xfeedface);
        if(!widths[i]) {
            CHECK(x86_iommu_early_range(&c,0,4)==-1);
            CHECK(x86_iommu_early_mmio64(&c,0,&v)==-1);
        } else {
            uint64_t limit=UINT64_C(1)<<widths[i];
            CHECK(x86_iommu_early_range(&c,limit-4,4)==0);
            CHECK(x86_iommu_early_range(&c,limit-3,4)==-1);
            CHECK(x86_iommu_early_range(&c,limit,4)==-1);
            CHECK(x86_iommu_early_mmio64(&c,limit,&v)==-1);
            queue_read('M',limit-8,8,UINT64_C(0x76543210fedcba98));
            CHECK(x86_iommu_early_mmio64(&c,limit-8,&v)==0 && v==UINT64_C(0x76543210fedcba98));
            for(unsigned delta=1;delta<8;++delta) {
                v=0xfeedface;
                CHECK(x86_iommu_early_mmio64(&c,limit-16+delta,&v)==-1 && v==0xfeedface);
            }
        }
        complete_io();
    }
    const uint64_t physical[]={0,0x1000,0x3ffffff8,0x40000000,0x7ffffff8,
        0x80000000,0xc0000000,0x100000000,0x1234fed80000};
    const uint64_t saved[]={0,3,0x83,UINT64_C(0x8000000123456003),UINT64_MAX};
    for(unsigned i=0;i<sizeof(physical)/sizeof(physical[0]);++i)
        for(unsigned j=0;j<5;++j) {
            reset_io(saved[j]); x86_iommu_early_context_t c={52}; uint64_t value=0;
            uint64_t expected=UINT64_C(0x8877665544332211)^physical[i];
            queue_read('M',physical[i],8,expected);
            CHECK(x86_iommu_early_mmio64(&c,physical[i],&value)==0 && value==expected);
            complete_io();
        }
}
static void test_ecam_reader(void) {
    reset_boot(); one_ram(); mcfg(ECAM,SEGMENT,0x40,0x7f); x86_parse_bootinfo();
    x86_pci_ecam_info_t immutable=x86_ecam_info;
    x86_iommu_early_context_t c={48};
    const uint16_t ids[]={0x4000,DEVID,0x7fff};
    const uint32_t offsets[]={0,8,0x40,0xffc};
    for(unsigned i=0;i<3;++i) for(unsigned j=0;j<4;++j) {
        reset_io(UINT64_C(0x8000000123456003)); uint32_t value=0;
        uint64_t pa=ECAM+((uint64_t)(ids[i]>>8)<<20)+((uint64_t)((ids[i]>>3)&31u)<<15)+
            ((uint64_t)(ids[i]&7u)<<12)+offsets[j];
        queue_read('P',pa,4,0xa1234567u+i+j);
        CHECK(x86_iommu_early_pci32(&c,SEGMENT,ids[i],offsets[j],&value)==0 && value==0xa1234567u+i+j);
        CHECK(!memcmp(&immutable,&x86_ecam_info,sizeof(immutable))); complete_io();
    }
    CHECK(trace[0].address==ECAM+(UINT64_C(0x80)<<20)-4);
    const uint32_t invalid_offsets[]={1,2,3,0xffd,0xfff,0x1000,UINT32_MAX};
    for(unsigned i=0;i<7;++i) {
        reset_io(3); uint32_t v=0xdeadbeef;
        CHECK(x86_iommu_early_pci32(&c,SEGMENT,DEVID,invalid_offsets[i],&v)==-1 && v==0xdeadbeef);
        complete_io();
    }
    for(unsigned bad=0;bad<10;++bad) {
        reset_io(3); x86_ecam_info=immutable; c.physical_bits=48;
        uint16_t seg=SEGMENT,id=DEVID; uint32_t v=0xdeadbeef;
        switch(bad) {
        case 0: x86_ecam_info.count=0; break;
        case 1: ++seg; break;
        case 2: id=0x3fff; break;
        case 3: id=0x8000; break;
        case 4: x86_ecam_info.count=2; x86_ecam_info.regions[1]=immutable.regions[0]; break;
        case 5: x86_ecam_info.regions[0].base|=1; break;
        case 6: x86_ecam_info.regions[0].base=UINT64_MAX&~UINT64_C(0xfffff); break;
        case 7: x86_ecam_info.regions[0].reserved=1; break;
        case 8: c.physical_bits=0; break;
        case 9: c.physical_bits=12; break;
        }
        CHECK(x86_iommu_early_pci32(&c,seg,id,0,&v)==-1 && v==0xdeadbeef); complete_io();
    }
    for(unsigned width=48;width<=52;width+=4) {
        uint64_t limit=UINT64_C(1)<<width;
        reset_boot(); mcfg(limit-(UINT64_C(0x80)<<20),SEGMENT,0x40,0x7f); x86_parse_bootinfo();
        reset_io(3); c.physical_bits=width; uint32_t v=0;
        queue_read('P',limit-4,4,0x98765432);
        CHECK(x86_iommu_early_pci32(&c,SEGMENT,0x7fff,0xffc,&v)==0 && v==0x98765432); complete_io();
        x86_ecam_info.regions[0].base+=UINT64_C(0x100000);
        reset_io(3); v=0xdeadbeef;
        CHECK(x86_iommu_early_pci32(&c,SEGMENT,0x7fff,0xffc,&v)==-1 && v==0xdeadbeef); complete_io();
    }
    reset_boot(); mcfg(ECAM,SEGMENT,0x40,0x7f);
    uint8_t *p=boot_bytes+X86_BOOTINFO_MCFG_OFFSET;
    wire_put32(p+4,76); memcpy(p+60,p+44,16); bi->mcfg_len=76;
    wire_put64(p+60,ECAM+UINT64_C(0x100000000)); wire_put16(p+68,SEGMENT+1); sumfix(p,76);
    x86_parse_bootinfo(); CHECK(x86_ecam_info.count==2);
    immutable=x86_ecam_info; c.physical_bits=48;
    for(unsigned i=0;i<2;++i) {
        reset_io(3); uint32_t value=0;
        uint64_t pa=ECAM+(uint64_t)i*UINT64_C(0x100000000)+((uint64_t)(DEVID>>8)<<20)+
            ((uint64_t)((DEVID>>3)&31u)<<15)+((uint64_t)(DEVID&7u)<<12);
        queue_read('P',pa,4,0x12345678u+i);
        CHECK(x86_iommu_early_pci32(&c,SEGMENT+i,DEVID,0,&value)==0 && value==0x12345678u+i);
        CHECK(!memcmp(&immutable,&x86_ecam_info,sizeof(immutable))); complete_io();
    }
    memcpy(p+60,p+44,16); sumfix(p,76);
    x86_parse_bootinfo(); CHECK(x86_ecam_info.count==0);
}
static void unavailable_snapshot(void) {
    x86_iommu_snapshot_t s,before; memset(&s,0xa5,sizeof(s)); before=s;
    CHECK(x86_iommu_get_boot_snapshot(&s)==-1 && !memcmp(&s,&before,sizeof(s)));
    CHECK(x86_iommu_get_boot_snapshot(NULL)==-1);
}
static void test_capture_and_immutable(void) {
    reset_boot(); unavailable_snapshot();
    for(unsigned reverse=0;reverse<2;++reverse) for(unsigned lock=0;lock<2;++lock)
        for(unsigned unsupported=0;unsupported<2;++unsupported) {
            reset_io(UINT64_C(0x8000000123456003)); ready_boot(reverse,unsupported,IOMMU);
            default_raw(IOMMU); raw_pci[3]|=lock; queued_unit(ECAM,DEVID,IOMMU,true);
            x86_parse_bootinfo();
            if(reverse) {
                memset(boot_bytes,0xcc,X86_BOOTINFO_BUFFER_BYTES);
                __asan_poison_memory_region(boot_bytes,X86_BOOTINFO_BUFFER_BYTES);
            }
            x86_iommu_capture_early();
            x86_iommu_snapshot_t expected,out;
            CHECK(x86_iommu_get_boot_snapshot(&expected)==0); snapshot_values(&expected);
            CHECK(expected.flags==(unsupported?X86_IOMMU_SNAPSHOT_UNSUPPORTED_IVRS:0));
            CHECK(expected.units[0].error==0 && expected.units[0].flags==
                (X86_IOMMU_PCI_VERIFIED|X86_IOMMU_MMIO_SAMPLED|X86_IOMMU_EFR_TABLE_PRESENT|X86_IOMMU_EFR_TABLE_MATCH));
            CHECK(cpuid_calls==2 && pci_reads==5 && mmio_reads==9 && snapshot_logs==1 && unavailable_logs==0);
            complete_io();
            __asan_unpoison_memory_region(boot_bytes,X86_BOOTINFO_BUFFER_BYTES);
            memset(boot_bytes,0xcc,X86_BOOTINFO_BUFFER_BYTES);
            __asan_poison_memory_region(boot_bytes,X86_BOOTINFO_BUFFER_BYTES);
            for(unsigned repeat=0;repeat<3;++repeat) {
                memset(&out,0xff,sizeof(out));
                CHECK(x86_iommu_get_boot_snapshot(&out)==0 && !memcmp(&out,&expected,sizeof(out)));
                CHECK(!memcmp(&x86_iommu_boot_snapshot,&expected,sizeof(out)));
            }
        }
    for(unsigned bad=0;bad<7;++bad) {
        reset_io(3); ready_boot(false,false,IOMMU);
        switch(bad) {
        case 0: bi->ivrs_addr=bi->ivrs_len=0; break;
        case 1: bi->version=4; break;
        case 2: boot_bytes[X86_BOOTINFO_IVRS_OFFSET+9]^=1; break;
        case 3: bi->ivrs_addr+=16; break;
        case 4: bi->ivrs_len=35; break;
        case 5: bi->ivrs_len=65537; break;
        case 6: bi->ivrs_len=36; sdt(boot_bytes+X86_BOOTINFO_IVRS_OFFSET,"IVRS",36); break;
        }
        x86_parse_bootinfo(); x86_iommu_capture_early(); unavailable_snapshot();
        CHECK(expected_reads==0 && reads==0 && flush_count==0 && snapshot_logs==0);
        CHECK(cpuid_calls==(bad==6?2u:0u) && unavailable_logs==(bad==6?1u:0u));
    }
    reset_io(3); ready_boot(false,false,IOMMU);
    uint8_t *p=boot_bytes+X86_BOOTINFO_IVRS_OFFSET;
    uint32_t n=bi->ivrs_len; memset(p+n,0,6); p[n]=0x11; wire_put16(p+n+2,40);
    bi->ivrs_len=n+6; wire_put32(p+4,n+6); sumfix(p,n+6);
    x86_parse_bootinfo(); x86_iommu_capture_early(); unavailable_snapshot();
    CHECK(reads==0 && flush_count==0 && unavailable_logs==1);
    reset_io(3); ready_boot(false,false,IOMMU);
    sdt(p,"IVRS",48); bi->ivrs_len=48; x86_parse_bootinfo(); x86_iommu_capture_early();
    CHECK(x86_iommu_boot_snapshot.version==1 && x86_iommu_boot_snapshot.count==0 && reads==0);
    reset_io(3); ready_boot(false,false,IOMMU); x86_parse_bootinfo(); cpuid_bits=0; x86_iommu_capture_early();
    CHECK(x86_iommu_boot_snapshot.version==1 && x86_iommu_boot_snapshot.count==1);
    CHECK(x86_iommu_boot_snapshot.units[0].error==X86_IOMMU_ERROR_PCI_CALLBACK && reads==0);
    x86_parse_bootinfo(); unavailable_snapshot();
}
static void test_diagnostics_no_mmio_on_pci_error(void) {
    static const struct {unsigned slot; uint32_t value,error;} bad_pci[]={
        {0,0,X86_IOMMU_ERROR_NO_CONFIG|X86_IOMMU_ERROR_IDENTITY},
        {0,UINT32_MAX,X86_IOMMU_ERROR_NO_CONFIG|X86_IOMMU_ERROR_IDENTITY|X86_IOMMU_ERROR_ALL_ONES},
        {0,0x14518086,X86_IOMMU_ERROR_IDENTITY},
        {1,0x08060100,X86_IOMMU_ERROR_CLASS},
        {2,0x12340010,X86_IOMMU_ERROR_CAPABILITY},
        {3,0xfed84000,X86_IOMMU_ERROR_BASE_CONFLICT},
        {4,0,X86_IOMMU_ERROR_BASE_CONFLICT},
        {2,UINT32_MAX,X86_IOMMU_ERROR_CAPABILITY|X86_IOMMU_ERROR_ALL_ONES}
    };
    for(unsigned i=0;i<sizeof(bad_pci)/sizeof(bad_pci[0]);++i) {
        reset_io(3); ready_boot(false,false,IOMMU); default_raw(IOMMU);
        raw_pci[bad_pci[i].slot]=bad_pci[i].value; queued_unit(ECAM,DEVID,IOMMU,false);
        x86_parse_bootinfo(); x86_iommu_capture_early();
        const x86_iommu_state_t *u=&x86_iommu_boot_snapshot.units[0];
        CHECK(x86_iommu_boot_snapshot.version==1 && u->error==bad_pci[i].error);
        CHECK(!(u->flags&(X86_IOMMU_PCI_VERIFIED|X86_IOMMU_MMIO_SAMPLED)));
        CHECK(u->control==0 && u->efr==0 && pci_reads==5 && mmio_reads==0); complete_io();
    }
    for(unsigned bad=0;bad<4;++bad) {
        reset_io(3); ready_boot(false,false,IOMMU);
        if(bad==0) bi->mcfg_addr=bi->mcfg_len=0;
        if(bad==1) boot_bytes[X86_BOOTINFO_MCFG_OFFSET+52]++;
        if(bad==2) { boot_bytes[X86_BOOTINFO_MCFG_OFFSET+54]=0x60; sumfix(boot_bytes+X86_BOOTINFO_MCFG_OFFSET,60); }
        if(bad==3) { mcfg(UINT64_C(1)<<48,SEGMENT,0x40,0x7f); }
        x86_parse_bootinfo(); x86_iommu_capture_early();
        CHECK(x86_iommu_boot_snapshot.units[0].error==X86_IOMMU_ERROR_PCI_CALLBACK);
        CHECK(reads==0 && mmio_reads==0); complete_io();
    }
    for(unsigned width=48;width<=52;width+=4) {
        uint64_t base=UINT64_C(1)<<width;
        reset_io(3); cpuid_bits=width; ready_boot(false,false,base); default_raw(base);
        queued_unit(ECAM,DEVID,base,false); x86_parse_bootinfo(); x86_iommu_capture_early();
        const x86_iommu_state_t *u=&x86_iommu_boot_snapshot.units[0];
        CHECK(u->error==X86_IOMMU_ERROR_MMIO_CALLBACK && (u->flags&X86_IOMMU_PCI_VERIFIED));
        CHECK(!(u->flags&X86_IOMMU_MMIO_SAMPLED) && pci_reads==5 && mmio_reads==0); complete_io();
    }
    for(unsigned change=0;change<4;++change) {
        reset_io(3); ready_boot(false,false,IOMMU); default_raw(IOMMU);
        if(change&1u) raw_mmio[7]^=1;
        if(change&2u) raw_mmio[8]^=0x1000;
        queued_unit(ECAM,DEVID,IOMMU,true); x86_parse_bootinfo(); x86_iommu_capture_early();
        snapshot_values(&x86_iommu_boot_snapshot);
        CHECK(!!(x86_iommu_boot_snapshot.units[0].flags&X86_IOMMU_UNSTABLE)==!!change);
        CHECK(x86_iommu_boot_snapshot.units[0].error==0); complete_io();
    }
    for(unsigned i=0;i<9;++i) {
        reset_io(3); ready_boot(false,false,IOMMU); default_raw(IOMMU); raw_mmio[i]=UINT64_MAX;
        queued_unit(ECAM,DEVID,IOMMU,true); x86_parse_bootinfo(); x86_iommu_capture_early();
        snapshot_values(&x86_iommu_boot_snapshot);
        const x86_iommu_state_t *u=&x86_iommu_boot_snapshot.units[0];
        CHECK((u->flags&X86_IOMMU_ALL_ONES) && (u->flags&X86_IOMMU_MMIO_SAMPLED));
        CHECK(u->error==((i==0 || i==5 || i==7)?X86_IOMMU_ERROR_ALL_ONES:0)); complete_io();
    }
}
static void test_firmware_ram(void) {
    CHECK(X86_MEM_RUNS_MAX==256);
    for(unsigned type=0;type<32;++type) for(unsigned rp=0;rp<2;++rp) {
        reset_boot(); descriptor(0,type,0x100000,2,rp?0x2008:8); x86_parse_bootinfo();
        bool readable=((type>=1 && type<=7) || type==9 || type==10) && !rp;
        bool usable=(type==1 || type==2 || type==3 || type==4 || type==7);
        CHECK((x86_physical_ram_check(0x100000,8192)==0)==readable);
        CHECK(x86_firmware_ram_count==(readable?1u:0u));
        CHECK(x86_mem_run_count==(usable?1u:0u));
        CHECK(x86_physical_ram_check(0x100000,0)==-1);
        CHECK(x86_physical_ram_check(UINT64_MAX-4095,4096)==-1);
    }
    reset_boot(); descriptor(0,9,0x100000,1,8); descriptor(1,10,0x101000,1,8);
    descriptor(2,7,0x103000,1,8); descriptor(3,11,0x104000,1,8);
    descriptor(4,5,0x105000,1,8); descriptor(5,6,0x106000,1,8);
    x86_parse_bootinfo(); CHECK(x86_firmware_ram_count==3 && x86_mem_run_count==1);
    CHECK(x86_physical_ram_check(0x100000,8192)==0);
    CHECK(x86_physical_ram_check(0x100fff,2)==0);
    CHECK(x86_physical_ram_check(0x101fff,2)==-1);
    CHECK(x86_physical_ram_check(0x102000,4096)==-1);
    CHECK(x86_physical_ram_check(0x103000,4096)==0);
    CHECK(x86_physical_ram_check(0x103000,4097)==-1);
    CHECK(x86_physical_ram_check(0x104000,4096)==-1);
    CHECK(x86_physical_ram_check(0x105000,8192)==0);
    CHECK(_sys_info.total_phy_mem_size==512*MB);
    __asan_poison_memory_region(boot_bytes+0x100,6*40);
    CHECK(x86_physical_ram_check(0x105000,8192)==0);
    reset_boot(); descriptor(0,9,UINT64_C(0x400000000),1,8); x86_parse_bootinfo();
    CHECK(_sys_info.total_phy_mem_size==512*MB && x86_mem_run_count==0);
    CHECK(x86_physical_ram_check(UINT64_C(0x400000000),4096)==0);
    CHECK(x86_physical_ram_check(0x100000,4096)==-1);
    uint64_t dte_page=0; uint32_t offset=0;
    CHECK(x86_iommu_dte_location(UINT64_C(0x400000000),127,&dte_page,&offset)==0 && offset==4064);
    CHECK(x86_physical_ram_check(dte_page,4096)==0);
    reset_boot(); descriptor(0,9,0x100001,1,8); x86_parse_bootinfo();
    CHECK(x86_physical_ram_check(0x100001,4096)==0);
    CHECK(x86_physical_ram_check(0x100000,4096)==-1);
    for(unsigned bad=0;bad<3;++bad) {
        reset_boot();
        descriptor(0,9,bad==1?UINT64_MAX-4095:0x100000,bad==0?UINT64_MAX/4096+1:bad==1?1:0,8);
        x86_parse_bootinfo(); CHECK(x86_firmware_ram_count==0 && x86_mem_run_count==0);
    }
    reset_boot(); descriptor(0,10,UINT64_MAX-4096,1,8); x86_parse_bootinfo();
    CHECK(x86_physical_ram_check(UINT64_MAX-4096,4096)==0);
    CHECK(x86_physical_ram_check(UINT64_MAX-4095,4096)==-1);
    for(unsigned version=2;version<=5;++version) {
        reset_boot(); bi->version=version; descriptor(0,9,0x100000,1,8);
        size_t prefix=version==2?88:version==3?104:version==4?120:152;
        __asan_poison_memory_region(boot_bytes+prefix,152-prefix);
        x86_parse_bootinfo(); CHECK(x86_physical_ram_check(0x100000,4096)==0);
        unavailable_snapshot();
    }
    for(unsigned invalid=0;invalid<10;++invalid) {
        reset_boot(); one_ram(); x86_parse_bootinfo(); CHECK(x86_firmware_ram_count==1);
        switch(invalid) {
        case 0: bi->memmap_dsize=0; break;
        case 1: bi->memmap_dsize=39; break;
        case 2: bi->memmap_dsize=X86_BOOTINFO_MAP_CAPACITY+1; break;
        case 3: bi->memmap_count=UINT64_MAX; break;
        case 4: bi->memmap_addr=0; break;
        case 5: bi->memmap_addr=0x40000000; break;
        case 6: bi->memmap_addr=0x3fffffff; break;
        case 7: bi->memmap_addr=UINT64_MAX; break;
        case 8: bi->memmap_count=0; break;
        case 9: bi->memmap_dsize=UINT64_MAX; break;
        }
        __asan_poison_memory_region(boot_bytes+0x100,40);
        x86_parse_bootinfo(); CHECK(x86_firmware_ram_count==0);
        CHECK(x86_physical_ram_check(0x100000,4096)==-1);
    }
    for(unsigned invalid=0;invalid<4;++invalid) {
        reset_boot(); one_ram(); x86_parse_bootinfo();
        if(invalid==0) bi->magic=0;
        if(invalid==1) bi->version=6;
        if(invalid==2) x86_uefi_bootinfo=1;
        if(invalid==3) x86_uefi_bootinfo=UINT64_MAX;
        x86_parse_bootinfo(); CHECK(x86_firmware_ram_count==0);
    }
    reset_boot(); bi->memmap_dsize=41;
    descriptor(0,9,0x100000,1,8); descriptor(1,10,0x101000,1,8);
    x86_parse_bootinfo(); CHECK(x86_physical_ram_check(0x100000,8192)==0);
    reset_boot();
    for(unsigned i=0;i<257;++i) descriptor(i,9,0x100000+(uint64_t)i*8192,1,8);
    descriptor(257,10,0x100000+255*8192+4096,1,8);
    x86_parse_bootinfo(); CHECK(x86_firmware_ram_count==256 && x86_mem_run_count==0);
    for(unsigned i=0;i<256;++i) CHECK(x86_physical_ram_check(0x100000+(uint64_t)i*8192,4096)==0);
    CHECK(x86_physical_ram_check(0x100000+256*8192,4096)==-1);
    CHECK(x86_physical_ram_check(0x100000+255*8192,8192)==0);
    reset_boot();
    for(unsigned i=0;i<300;++i) descriptor(i,(i&1u)?9:10,0x100000+(uint64_t)i*4096,1,8);
    x86_parse_bootinfo(); CHECK(x86_firmware_ram_count==1);
    CHECK(x86_physical_ram_check(0x100000,300*4096)==0);
    reset_boot(); x86_firmware_ram_add(10,10); x86_firmware_ram_add(11,10);
    CHECK(x86_firmware_ram_count==0);
    x86_firmware_ram_add(100,200); x86_firmware_ram_add(150,180); x86_firmware_ram_add(190,220);
    CHECK(x86_firmware_ram_count==1 && x86_firmware_ram[0].end==220);
    reset_boot(); uint8_t *e820=(uint8_t *)(uintptr_t)BIOS_E820_ADDR;
    memset(e820,0,4096); wire_put32(e820,(uint32_t)BIOS_E820_MAGIC); wire_put32(e820+4,1);
    wire_put64(e820+8,0x100000); wire_put64(e820+16,64*MB); wire_put32(e820+24,1);
    uint64_t usable=0; CHECK(x86_bios_e820_memory(&usable)==0 && usable==64*MB);
    x86_uefi_bootinfo=0; x86_parse_bootinfo();
    CHECK(x86_mem_run_count==1 && x86_firmware_ram_count==0);
    CHECK(x86_physical_ram_check(0x100000,4096)==-1); unavailable_snapshot();
    memset(e820,0,4096);
}
static void test_dynamic_early_order(void) {
    for(volatile unsigned scenario=0;scenario<3;++scenario) {
        reset_io(UINT64_C(0x8000000123456003)); ready_boot(false,scenario==1,IOMMU);
        default_raw(IOMMU); stage_should_have_snapshot=scenario<2;
        if(scenario<2) queued_unit(ECAM,DEVID,IOMMU,true);
        else bi->ivrs_addr=bi->ivrs_len=0;
        stage_calls=forbidden_calls=0;
        if(setjmp(stage_stop)==0) sys_info_init_arch();
        CHECK(stage_calls==1 && forbidden_calls==0);
        CHECK(cpuid_calls==(scenario<2?2u:0u));
        if(scenario<2) {
            snapshot_values(&x86_iommu_boot_snapshot);
            CHECK(x86_iommu_boot_snapshot.flags==(scenario?X86_IOMMU_SNAPSHOT_UNSUPPORTED_IVRS:0));
        } else unavailable_snapshot();
        complete_io();
    }
}

static ewokos_addr_t invoke(ewokos_addr_t op,ewokos_addr_t address,ewokos_addr_t bytes) {
    context_t ctx; memset(&ctx,0x5c,sizeof(ctx)); context_t before=ctx;
    cap_checks=user_checks=memcpy_calls=0;
    dispatch(SYS_PLATFORM_CTL,op,address,bytes,&ctx);
    CHECK(cap_checks==1);
    before.gpr[0]=ctx.gpr[0]; CHECK(!memcmp(&ctx,&before,sizeof(ctx)));
    return ctx.gpr[0];
}
static void reset_arena(void) {
    assert(mprotect(arena,ARENA_BYTES,PROT_READ|PROT_WRITE)==0);
    __asan_unpoison_memory_region(arena,ARENA_BYTES);
    memset(arena,0xa5,ARENA_BYTES); root_access=true;
    for(size_t i=0;i<ARENA_BYTES/page;++i) writable[i]=true;
}
static void protect_arena(size_t off,int protection) {
    assert(off%page==0 && off<ARENA_BYTES);
    assert(mprotect(arena+off,page,protection)==0); writable[off/page]=(protection&PROT_WRITE)!=0;
}
static void no_export(ewokos_addr_t address,ewokos_addr_t bytes,unsigned users,size_t denied,int prot) {
    uint8_t saved[ARENA_BYTES]; memcpy(saved,arena,sizeof(saved));
    if(denied!=SIZE_MAX) protect_arena(denied,prot);
    CHECK(invoke(X86_PLATFORM_IOMMU_SNAPSHOT,address,bytes)==(ewokos_addr_t)-1);
    CHECK(user_checks==users && memcpy_calls==0);
    if(denied!=SIZE_MAX) protect_arena(denied,PROT_READ|PROT_WRITE);
    CHECK(!memcmp(saved,arena,sizeof(saved)));
}
static void test_root_export_and_scalar(void) {
    reset_io(3); ready_boot(false,false,IOMMU); default_raw(IOMMU);
    queued_unit(ECAM,DEVID,IOMMU,true); x86_parse_bootinfo(); x86_iommu_capture_early(); complete_io();
    x86_iommu_snapshot_t immutable=x86_iommu_boot_snapshot;
    unsigned hardware_before=reads,flush_before=flush_count;
    reset_arena(); uint8_t *destination=arena+page+8;
    const ewokos_addr_t sizes[]={0,1,3855,3857,UINT64_C(0x100000f10),UINT64_MAX};
    for(unsigned i=0;i<6;++i) no_export((uintptr_t)destination,sizes[i],0,page,PROT_NONE);
    const ewokos_addr_t addresses[]={0,1,UINT64_MAX,UINT64_MAX-16,
        (uintptr_t)arena+ARENA_BYTES,(uintptr_t)arena+ARENA_BYTES-3855};
    for(unsigned i=0;i<6;++i) no_export(addresses[i],3856,1,SIZE_MAX,0);
    no_export((uintptr_t)destination,3856,1,page,PROT_READ);
    no_export((uintptr_t)destination,3856,1,page,PROT_NONE);
    no_export((uintptr_t)arena+2*page-8,3856,1,2*page,PROT_READ);
    no_export((uintptr_t)arena+2*page-8,3856,1,2*page,PROT_NONE);
    root_access=false;
    no_export((uintptr_t)destination,3856,0,page,PROT_NONE);
    no_export(UINT64_MAX,UINT64_MAX,0,SIZE_MAX,0);
    CHECK(invoke(X86_PLATFORM_PHYS_RAM_CHECK,0x100000,4096)==(ewokos_addr_t)-1 && user_checks==0 && memcpy_calls==0);
    reset_arena();
    for(unsigned ready=0;ready<2;++ready) {
        x86_iommu_boot_snapshot.version=ready?1:0;
        if(!ready) no_export((uintptr_t)destination,3856,1,SIZE_MAX,0);
        else {
            uint8_t saved[ARENA_BYTES]; memcpy(saved,arena,sizeof(saved));
            CHECK(invoke(X86_PLATFORM_IOMMU_SNAPSHOT,(uintptr_t)destination,3856)==0);
            CHECK(user_checks==1 && memcpy_calls==1);
            memcpy(saved+page+8,&immutable,3856); CHECK(!memcmp(saved,arena,sizeof(saved)));
            memset(destination,0x77,3856);
            CHECK(invoke(X86_PLATFORM_IOMMU_SNAPSHOT,(uintptr_t)destination,3856)==0);
            CHECK(!memcmp(destination,&immutable,3856));
        }
    }
    CHECK(!memcmp(&immutable,&x86_iommu_boot_snapshot,sizeof(immutable)));
    const struct {uint64_t address,bytes; int result;} scalar[]={
        {0x100000,4096,0},{0x100000,0,-1},{0,1,-1},{0x100000,UINT64_MAX,-1},
        {UINT64_MAX,1,-1},{UINT64_MAX-4095,4096,-1},{0x1ffff000,4096,0},{0x1ffff000,4097,-1},
        {0x20000000,1,-1},{0x100000,UINT64_C(0x100000000),-1}
    };
    protect_arena(0,PROT_NONE);
    for(unsigned i=0;i<sizeof(scalar)/sizeof(scalar[0]);++i) {
        CHECK(invoke(X86_PLATFORM_PHYS_RAM_CHECK,scalar[i].address,scalar[i].bytes)==(ewokos_addr_t)scalar[i].result);
        CHECK(user_checks==0 && memcpy_calls==0);
    }
    protect_arena(0,PROT_READ|PROT_WRITE);
    reset_boot(); descriptor(0,9,(uintptr_t)arena,1,8); x86_parse_bootinfo();
    uint8_t saved[ARENA_BYTES]; memcpy(saved,arena,sizeof(saved));
    protect_arena(0,PROT_READ);
    CHECK(invoke(X86_PLATFORM_PHYS_RAM_CHECK,(uintptr_t)arena,4096)==0 && user_checks==0 && memcpy_calls==0);
    CHECK(!memcmp(saved,arena,sizeof(saved)));
    protect_arena(0,PROT_READ|PROT_WRITE);
    CHECK(reads==hardware_before && flush_count==flush_before);
    reset_boot(); _sys_info.total_phy_mem_size=UINT64_MAX;
    CHECK(invoke(X86_PLATFORM_PHYS_RAM_CHECK,0x100000,4096)==(ewokos_addr_t)-1 && user_checks==0);
}
int main(void) {
    page=(size_t)sysconf(_SC_PAGESIZE);
    if(page!=4096) { fprintf(stderr,"ENVIRONMENT FAILURE: fixtures require 4K host pages\n"); return 2; }
    window=mapping(WINDOW,WINDOW_BYTES,PROT_NONE);
    boot_bytes=mapping(0x18000000,X86_BOOTINFO_BUFFER_BYTES,PROT_READ|PROT_WRITE);
    bi=(x86_bootinfo_t *)boot_bytes;
    void *e820=mapping(BIOS_E820_ADDR,page,PROT_READ|PROT_WRITE);
    arena=mapping(0,ARENA_BYTES,PROT_READ|PROT_WRITE);
    test_width_and_window(); test_ecam_reader(); test_capture_and_immutable();
    test_diagnostics_no_mmio_on_pci_error(); test_firmware_ram(); test_dynamic_early_order();
    test_root_export_and_scalar();
    __asan_unpoison_memory_region(boot_bytes,X86_BOOTINFO_BUFFER_BYTES);
    munmap(arena,ARENA_BYTES); munmap(e820,page);
    munmap(boot_bytes,X86_BOOTINFO_BUFFER_BYTES); munmap(window,WINDOW_BYTES);
    printf("IOMMU kernel: %u checks, %u failures (exact bodies, real parsers/headers, RO fixtures)\n",checks,failures);
    return failures?1:0;
}
'''

RAW_SVC = r'''
#include <kernel/proc.h>
#include <kernel/cap.h>
#include <x86_platform.h>
#include <x86_bootinfo.h>
ewokos_addr_t platform_control_arch(ewokos_addr_t,ewokos_addr_t,ewokos_addr_t);
void raw_svc_root_case(int32_t code,ewokos_addr_t arg0,ewokos_addr_t arg1,
        ewokos_addr_t arg2,context_t *ctx) {
    switch(code) {
#include "svc_case.c"
    default: ctx->gpr[0]=(ewokos_addr_t)-1; return;
    }
}
_Static_assert(sizeof(ewokos_addr_t)==8, "genuine x86 scalar ABI");
_Static_assert(sizeof(((context_t *)0)->gpr[0])==8, "genuine trap register");
_Static_assert(X86_PLATFORM_IOMMU_SNAPSHOT==0x107u, "snapshot opcode");
_Static_assert(X86_PLATFORM_PHYS_RAM_CHECK==0x108u, "RAM opcode");
_Static_assert(sizeof(x86_iommu_snapshot_t)==3856, "fixed snapshot size");
'''


def main():
    if len(sys.argv) != 1:
        raise SystemExit("usage: test_iommu_kernel_host.py (existing Linux/Orb toolchain only)")
    cc = shlex.split(os.environ.get("CC", "clang"))
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    env = os.environ.copy()
    env["ASAN_OPTIONS"] = "abort_on_error=1:" + env.get("ASAN_OPTIONS", "")
    env["UBSAN_OPTIONS"] = "halt_on_error=1:print_stacktrace=1:" + env.get("UBSAN_OPTIONS", "")
    runner, parent = [], None
    if sys.platform == "darwin":
        if shutil.which("orb") is None:
            raise SystemExit("Existing Linux/Orb required; no installations or configuration changes")
        cc = ["orb", "cc"]
        runner = ["orb", "env", "ASAN_OPTIONS=" + env["ASAN_OPTIONS"],
                  "UBSAN_OPTIONS=" + env["UBSAN_OPTIONS"]]
        parent = str(REPO)
    dirs = [BSP, BOARD / "include", REPO / "kernel/kernel/include", ARCH / "common/include",
            REPO / "kernel/lib/include", REPO / "kernel/dev/include", ARCH / "x64",
            ARCH / "common/include/mm"]
    includes = [item for directory in dirs for item in ("-I", str(directory))]
    success = True
    with tempfile.TemporaryDirectory(prefix=".tmp-iommu-kernel-host-", dir=parent) as directory:
        root = Path(directory)
        bodies = extract()
        names = ("kernel_production.c", "early_production.c", "initialization_production.c",
                 "platform_production.c", "svc_case.c", "bios_production.c")
        for name, body in zip(names, bodies):
            (root / name).write_text(body)
        (root / "test.c").write_text(HARNESS)
        (root / "raw_svc.c").write_text(RAW_SVC)
        print("PASS: exact extraction; only two CPUID/two CR3 substitutions; static early/SD order", flush=True)
        for opt in ("-O0", "-O2"):
            binary = root / ("test" + opt[1:])
            flags = ["-std=gnu11", opt, "-g", "-Wall", "-Wextra", "-Werror",
                     "-Wno-unused-function", "-fno-omit-frame-pointer", "-fsanitize=address,undefined",
                     "-fno-sanitize-recover=all"]
            built = command(cc + flags + ["-I", str(ARCH / "common/include")] + includes + [str(root / "test.c"),
                            str(BSP / "iommu_probe.c"), str(BSP / "acpi_parse.c"),
                            str(BSP / "acpi_tables.c"), "-o", str(binary)], "Build kernel fixtures " + opt)
            success &= built
            if built:
                success &= command(runner + [str(binary)], "Run RO kernel fixtures ASan + UBSan " + opt, env)
            freestanding = clang + ["-target", "x86_64-none-elf", "-std=gnu11", opt,
                                    "-ffreestanding", "-fno-builtin", "-fno-stack-protector",
                                    "-mno-red-zone", "-mno-mmx", "-mno-sse", "-mno-sse2",
                                    "-Wall", "-Wextra", "-DKERNEL_SMP", "-DMAX_CORE_NUM=64"]
            for source in (BSP / "hw_info_arch.c", BSP / "platform_ctl.c", BSP / "iommu_probe.c",
                           BSP / "acpi_parse.c", BSP / "acpi_tables.c", root / "raw_svc.c"):
                success &= command(freestanding + includes + ["-I", str(root), "-c", str(source),
                                   "-o", str(root / (source.stem + opt[1:] + ".o"))],
                                   "Original TU / real-header raw SVC: " + str(source) + " " + opt)
    success &= command([sys.executable, "-B", str(BSP.parent / "scripts/test_uefi_acpi_host.py")],
                       "Unmodified Kernel/bootstrap v5 regression suite", env)
    print("\nHost-only tests complete; no production/config edits, CLI overlap, kernel link, QEMU or real devices.")
    return 0 if success else 1


if __name__ == "__main__":
    raise SystemExit(main())
