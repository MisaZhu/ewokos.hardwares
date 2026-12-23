#!/usr/bin/env python3
"""Test production ACPI handoff bodies with mocked firmware, not hardware."""
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile
import shutil

REPO = Path(__file__).resolve().parents[5]
BOARD = REPO / "hardwares/amd/strix.halo"
UEFI = BOARD / "kernel/boot/uefi"
BSP = BOARD / "kernel/bsp"
ARCH = REPO / "kernel/platform/x86/arch"
PARSER = BSP / "acpi_parse.c"


def section(text, start, end):
    """Fail closed when an extraction boundary moves; never rewrite algorithms."""
    first = text.index(start)
    return text[first:text.index(end, first)]


COMMON = r'''
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>
#include <sys/mman.h>
#include <unistd.h>
#include <sanitizer/asan_interface.h>
#include "efi.h"
#include "bootinfo.h"
#include "x86_bootinfo.h"
#include "x86_platform.h"

static unsigned checks, failures;
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); } } while (0)
static void put32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }
static void put64(uint8_t *p, uint64_t v) { memcpy(p, &v, 8); }
static void sumfix(uint8_t *p, unsigned n, unsigned index) {
    uint8_t sum = 0; p[index] = 0;
    for (unsigned i = 0; i < n; ++i) sum = (uint8_t)(sum + p[i]);
    p[index] = (uint8_t)(0u - sum);
}
static void sdt(uint8_t *p, const char *sig, unsigned n) {
    memset(p, 0, n); memcpy(p, sig, 4); put32(p + 4, n); p[8] = 1;
    sumfix(p, n, 9);
}
static void madt(uint8_t *p, unsigned n) {
    sdt(p, "APIC", n);
    if (n >= 52) { p[44] = 0; p[45] = 8; p[47] = 19; put32(p + 48, 1); }
    sumfix(p, n, 9);
}
static void mcfg(uint8_t *p) {
    sdt(p, "MCFG", 60); put64(p + 44, UINT64_C(0x400000000));
    p[52] = 7; p[54] = 64; p[55] = 127; sumfix(p, 60, 9);
}
static void *low_mapping(uintptr_t address, size_t n) {
    /* Real low physical fixtures; use Linux/Orb on Darwin. A hint must be
       honored exactly, but never overwrite an existing mapping with MAP_FIXED. */
    int flags = MAP_PRIVATE | MAP_ANON;
    void *p = mmap((void *)address, n, PROT_READ | PROT_WRITE, flags, -1, 0);
    if (p == MAP_FAILED || (uintptr_t)p != address) {
        fprintf(stderr, "ENVIRONMENT FAILURE: cannot mmap low physical allocation %lx (got %p)\n",
                (unsigned long)address, p);
        exit(2);
    }
    return p;
}
static void wire_checks(void) {
#define FIELD(f, n) CHECK(offsetof(bootinfo_t, f) == n && offsetof(x86_bootinfo_t, f) == n)
    FIELD(magic, 0); FIELD(version, 4); FIELD(memmap_addr, 8);
    FIELD(memmap_count, 16); FIELD(memmap_dsize, 24); FIELD(fb_addr, 32);
    FIELD(fb_width, 40); FIELD(fb_height, 44); FIELD(fb_pitch, 48); FIELD(fb_bpp, 52);
    FIELD(kernel_phys_base, 56); FIELD(firmware_rev, 64); FIELD(madt_addr, 72);
    FIELD(madt_len, 80); FIELD(_pad_v2, 84); FIELD(rd_base, 88); FIELD(rd_size, 96);
    FIELD(mcfg_addr, 104); FIELD(mcfg_len, 112); FIELD(_pad_v4, 116);
#undef FIELD
    CHECK(offsetof(bootinfo_t, ivrs_addr) == 120 && offsetof(x86_bootinfo_t, ivrs_addr) == 120);
    CHECK(offsetof(bootinfo_t, ivrs_len) == 128 && offsetof(x86_bootinfo_t, ivrs_len) == 128);
    CHECK(offsetof(bootinfo_t, _pad_ivrs) == 132 && offsetof(x86_bootinfo_t, _pad_ivrs) == 132);
    CHECK(offsetof(bootinfo_t, vfct_addr) == 136 && offsetof(x86_bootinfo_t, vfct_addr) == 136);
    CHECK(offsetof(bootinfo_t, vfct_len) == 144 && offsetof(x86_bootinfo_t, vfct_len) == 144);
    CHECK(offsetof(bootinfo_t, _pad_vfct) == 148 && offsetof(x86_bootinfo_t, _pad_vfct) == 148);
    CHECK(sizeof(bootinfo_t) == 152 && sizeof(x86_bootinfo_t) == 152);
    CHECK(BOOTINFO_VERSION == 5 && X86_BOOTINFO_VERSION == 5);
    CHECK(sizeof(efi_memdesc_t) == 40 && sizeof(x86_efi_memdesc_t) == 40);
    CHECK(sizeof(EFI_MEMORY_DESCRIPTOR) == 40 && sizeof(EFI_GUID) == 16);
    CHECK(sizeof(x86_pci_ecam_info_t) == 520);
    CHECK(offsetof(efi_memdesc_t, PhysicalStart) == 8);
    CHECK(offsetof(efi_memdesc_t, NumberOfPages) == 24);
    CHECK(offsetof(EFI_BOOT_SERVICES, AllocatePages) == 40);
    CHECK(offsetof(EFI_BOOT_SERVICES, GetMemoryMap) == 56);
    CHECK(offsetof(EFI_BOOT_SERVICES, ExitBootServices) == 232);
    CHECK(BOOTINFO_MAP_OFFSET == X86_BOOTINFO_MAP_OFFSET);
    CHECK(BOOTINFO_MAP_CAPACITY == X86_BOOTINFO_MAP_CAPACITY);
    CHECK(BOOTINFO_MADT_OFFSET == X86_BOOTINFO_MADT_OFFSET);
    CHECK(BOOTINFO_MADT_CAPACITY == X86_BOOTINFO_MADT_CAPACITY);
    CHECK(BOOTINFO_MCFG_OFFSET == X86_BOOTINFO_MCFG_OFFSET);
    CHECK(BOOTINFO_MCFG_CAPACITY == X86_BOOTINFO_MCFG_CAPACITY);
    CHECK(BOOTINFO_BUFFER_BYTES == X86_BOOTINFO_BUFFER_BYTES);
    CHECK(sizeof(bootinfo_t) <= BOOTINFO_MAP_OFFSET);
    CHECK(BOOTINFO_MAP_OFFSET + BOOTINFO_MAP_CAPACITY == BOOTINFO_MADT_OFFSET);
    CHECK(BOOTINFO_MADT_OFFSET + BOOTINFO_MADT_CAPACITY == BOOTINFO_MCFG_OFFSET);
    CHECK(BOOTINFO_MAP_OFFSET == 0x100 && BOOTINFO_MAP_CAPACITY == 0x7f00);
    CHECK(BOOTINFO_MADT_OFFSET == 0x8000 && BOOTINFO_MADT_CAPACITY == 0x2000);
    CHECK(BOOTINFO_MCFG_OFFSET == 0xa000 && BOOTINFO_MCFG_CAPACITY == 0x4000);
    CHECK(BOOTINFO_MCFG_OFFSET + BOOTINFO_MCFG_CAPACITY == BOOTINFO_IVRS_OFFSET);
    CHECK(BOOTINFO_IVRS_OFFSET == 0xe000 && BOOTINFO_VFCT_OFFSET == 0x1e000);
    CHECK(BOOTINFO_TABLE_CAPACITY == 0x10000);
    CHECK(BOOTINFO_IVRS_OFFSET == X86_BOOTINFO_IVRS_OFFSET);
    CHECK(BOOTINFO_VFCT_OFFSET == X86_BOOTINFO_VFCT_OFFSET);
    CHECK(BOOTINFO_TABLE_CAPACITY == X86_BOOTINFO_TABLE_CAPACITY);
    CHECK(BOOTINFO_IVRS_OFFSET + BOOTINFO_TABLE_CAPACITY == BOOTINFO_VFCT_OFFSET);
    CHECK(BOOTINFO_VFCT_OFFSET + BOOTINFO_TABLE_CAPACITY == BOOTINFO_BUFFER_BYTES);
    CHECK(BOOTINFO_BUFFER_BYTES == 0x2e000 && BOOTINFO_BUFFER_BYTES == 46 * 4096);
    /* UEFI 2.x EFI_ALLOCATE_TYPE: Any=0, Max=1, Address=2, MaxType=3. */
    CHECK(AllocateAnyPages == 0 && AllocateMaxAddress == 1 && AllocateAddress == 2);
}
'''

UEFI_MOCK = r'''
static EFI_BOOT_SERVICES services;
static EFI_SIMPLE_TEXT_OUTPUT_PROTOCOL console;
static EFI_SYSTEM_TABLE system_table;
static bootinfo_t *allocation;
static uint8_t *firmware;
static EFI_CONFIGURATION_TABLE configuration[3];
static uint8_t map_data[BOOTINFO_MAP_CAPACITY];
static uint64_t map_size, map_stride, map_error, map_calls, alloc_calls, free_calls;
static uint64_t alloc_failures, overlap_allocations, exit_calls, exit_failures;
static uint64_t fail_map_call, console_calls, serial_calls, late_console, key_events;
static int key_pending, attempted_exit, handoff_phase, mock_uart_active;
static char events[4096];
static unsigned event_count;
static void event(char c) { assert(event_count < sizeof(events)); events[event_count++] = c; }
static uint8_t inb(uint16_t port) { (void)port; return mock_uart_active ? 0x20 : 0xff; }
static void outb(uint16_t port, uint8_t v) {
    (void)port; (void)v; ++serial_calls; event('S'); CHECK(!key_pending);
}
#include "uefi_production.c"

static void map_descriptor(unsigned index, unsigned stride, uint32_t type,
                           uint64_t base, uint64_t pages) {
    efi_memdesc_t d = {.Type=type, .PhysicalStart=base, .NumberOfPages=pages};
    assert((uint64_t)index * stride + sizeof(d) <= sizeof(map_data));
    memcpy(map_data + index * stride, &d, sizeof(d));
}
uint64_t efi_call1(void *f, uint64_t a) { (void)f; (void)a; abort(); }
uint64_t efi_call2(void *f, uint64_t a, uint64_t b) {
    if ((uintptr_t)f == services.FreePages) {
        event('F'); CHECK(!key_pending); CHECK(b == 46);
        CHECK(a == (uintptr_t)allocation ||
              (overlap_allocations && a == (uintptr_t)allocation-0x10000));
        ++free_calls; return 0;
    }
    if ((uintptr_t)f == console.OutputString) {
        (void)a; (void)b; event('C'); ++console_calls;
        if (attempted_exit) ++late_console;
        CHECK(!key_pending); return 0;
    }
    if ((uintptr_t)f == services.ExitBootServices) {
        event('E'); ++exit_calls;
        CHECK(key_pending && b == key_events && a == 0x1234);
        CHECK(_con_ok == 0); key_pending = 0; attempted_exit = 1;
        /* Firmware may modify the map after a failed ExitBootServices. */
        map_stride = 48; map_size = 3 * 48;
        map_descriptor(0, 48, 7, 0x100000, 0x10000);
        map_descriptor(1, 48, 9, (uintptr_t)firmware, 32);
        map_descriptor(2, 48, 11, 0xf0000000, 4);
        return exit_calls <= exit_failures ? EFI_NOT_FOUND : EFI_SUCCESS;
    }
    abort();
}
uint64_t efi_call3(void *f, uint64_t a, uint64_t b, uint64_t c) {
    (void)a; (void)b; (void)c;
    assert((uintptr_t)f == services.LocateProtocol);
    event('L'); CHECK(!key_pending); return EFI_NOT_FOUND;
}
uint64_t efi_call4(void *f, uint64_t a, uint64_t b, uint64_t c, uint64_t d) {
    assert((uintptr_t)f == services.AllocatePages);
    event('A'); CHECK(!key_pending); ++alloc_calls;
    CHECK(b == EfiLoaderData && c == 46);
    CHECK(a == (alloc_calls <= 4 ? AllocateMaxAddress : AllocateAddress));
    uint64_t *candidate = (uint64_t *)(uintptr_t)d;
    CHECK(*candidate == (a == AllocateMaxAddress ? 0x3fffffff : 0x03000000));
    if (alloc_calls <= alloc_failures || a >= 3) return EFI_NOT_FOUND;
    *candidate = (uintptr_t)allocation -
        (alloc_calls <= overlap_allocations ? 0x10000 : 0);
    return 0;
}
uint64_t efi_call5(void *f, uint64_t a, uint64_t b, uint64_t c, uint64_t d, uint64_t e) {
    assert((uintptr_t)f == services.GetMemoryMap);
    event('M'); ++map_calls;
    CHECK(!key_pending);
    CHECK(*(uint64_t *)(uintptr_t)a == BOOTINFO_MAP_CAPACITY);
    CHECK(b == (uintptr_t)allocation + BOOTINFO_MAP_OFFSET);
    if (map_error || (fail_map_call && map_calls == fail_map_call))
        return map_error ? map_error : EFI_NOT_FOUND;
    /* A genuine destination is passed even on the first call. */
    if (map_size <= BOOTINFO_MAP_CAPACITY) memcpy((void *)(uintptr_t)b, map_data, map_size);
    *(uint64_t *)(uintptr_t)a = map_size;
    *(uint64_t *)(uintptr_t)d = map_stride;
    *(uint64_t *)(uintptr_t)e = 1;
    *(uint64_t *)(uintptr_t)c = ++key_events;
    if (handoff_phase && map_size && map_size <= BOOTINFO_MAP_CAPACITY &&
            map_stride >= 40 && map_size % map_stride == 0) key_pending=1;
    return 0;
}
/* Production functions do not notify a harness that a map key is live. The
   actual key-to-Exit sequence is checked through the recorded service events. */
static void reset_uefi(void) {
    __asan_unpoison_memory_region(allocation, BOOTINFO_BUFFER_BYTES);
    memset(allocation, 0, BOOTINFO_BUFFER_BYTES);
    memset(map_data, 0, sizeof(map_data));
    memset(&system_table, 0, sizeof(system_table));
    memset(&services, 0, sizeof(services));
    services.AllocatePages=1; services.FreePages=2; services.GetMemoryMap=3;
    services.ExitBootServices=4; services.LocateProtocol=5; console.OutputString=6;
    system_table.BootServices=&services; system_table.ConOut=&console;
    system_table.Revision=0x20070; gST=&system_table; BS=&services;
    _serial_present=0; _con_ok=1;
    map_size=80; map_stride=40; map_error=map_calls=alloc_calls=free_calls=0;
    alloc_failures=overlap_allocations=exit_calls=exit_failures=fail_map_call=0;
    console_calls=serial_calls=late_console=key_events=0;
    key_pending=attempted_exit=handoff_phase=mock_uart_active=0; event_count=0;
    map_descriptor(0, 40, 9, (uintptr_t)firmware, 32);
    map_descriptor(1, 40, 7, 0x100000, 0x10000);
    allocation->memmap_addr=(uintptr_t)allocation+BOOTINFO_MAP_OFFSET;
    allocation->memmap_count=2; allocation->memmap_dsize=40;
    memcpy((uint8_t *)allocation+BOOTINFO_MAP_OFFSET, map_data, 80);
}
static void firmware_fixture(void) {
    memset(firmware, 0, 0x20000);
    uint8_t *rsdp=firmware, *xsdt=firmware+0x1000;
    memcpy(rsdp, "RSD PTR ", 8); rsdp[15]=2;
    put32(rsdp+20, 36); put64(rsdp+24, (uintptr_t)xsdt);
    sumfix(rsdp, 20, 8); sumfix(rsdp, 36, 32);
    sdt(xsdt, "XSDT", 52);
    put64(xsdt+36, (uintptr_t)firmware+0x2000);
    put64(xsdt+44, (uintptr_t)firmware+0x5000); sumfix(xsdt, 52, 9);
    madt(firmware+0x2000, 52); mcfg(firmware+0x5000);
    configuration[0].VendorGuid=acpi_guids[0]; configuration[0].VendorTable=rsdp;
    system_table.ConfigurationTable=configuration; system_table.NumberOfTableEntries=1;
}
/* Keep the old two-leaf fixtures unchanged; v5 exercises the same complete
   shared generic parser with opaque, checksummed IVRS/VFCT bodies. */
static void firmware_v5_fixture(unsigned ivrs_len, unsigned vfct_len) {
    memset(firmware,0,0x40000); firmware_fixture();
    uint8_t *xsdt=firmware+0x1000;
    sdt(xsdt,"XSDT",68);
    put64(xsdt+36,(uintptr_t)firmware+0x2000);
    put64(xsdt+44,(uintptr_t)firmware+0x5000);
    put64(xsdt+52,(uintptr_t)firmware+0x8000);
    put64(xsdt+60,(uintptr_t)firmware+0x20000); sumfix(xsdt,68,9);
    sdt(firmware+0x8000,"IVRS",ivrs_len);
    sdt(firmware+0x20000,"VFCT",vfct_len);
    map_descriptor(0,40,9,(uintptr_t)firmware,64);
    memcpy((uint8_t *)allocation+BOOTINFO_MAP_OFFSET,map_data,80);
}
static void test_v5_tables(void) {
    const char *signatures[]={"IVRS","VFCT"};
    const unsigned source_offsets[]={0x8000,0x20000};
    const unsigned offsets[]={BOOTINFO_IVRS_OFFSET,BOOTINFO_VFCT_OFFSET};
    const unsigned lengths[]={36,111,65536};
    for(unsigned t=0;t<2;++t) for(unsigned n=0;n<3;++n) {
        reset_uefi(); firmware_v5_fixture(lengths[n],lengths[n]);
        uint8_t *source=firmware+source_offsets[t], *dest=(uint8_t *)allocation+offsets[t];
        CHECK((uintptr_t)source>UINT32_MAX);
        CHECK(x86_acpi_table_validate(source,lengths[n],signatures[t])==0);
        CHECK(acpi_copy_table(allocation,(uintptr_t)firmware,signatures[t],dest,65536)==lengths[n]);
        CHECK(!memcmp(dest,source,lengths[n]));
        CHECK(build_bootinfo(0x100000,0x100000)==allocation);
        CHECK(allocation->version==5);
        CHECK(allocation->ivrs_addr==(uintptr_t)allocation+0xe000 && allocation->ivrs_len==lengths[n]);
        CHECK(allocation->vfct_addr==(uintptr_t)allocation+0x1e000 && allocation->vfct_len==lengths[n]);
        CHECK(!memcmp((uint8_t *)allocation+0xe000,firmware+0x8000,lengths[n]));
        CHECK(!memcmp((uint8_t *)allocation+0x1e000,firmware+0x20000,lengths[n]));
    }
    for(unsigned t=0;t<2;++t) for(unsigned bad=0;bad<7;++bad) {
        reset_uefi(); firmware_v5_fixture(111,111);
        uint8_t *source=firmware+source_offsets[t], *dest=(uint8_t *)allocation+offsets[t];
        switch(bad) {
        case 0: put64(firmware+0x1000+52+t*8,0); sumfix(firmware+0x1000,68,9); break;
        case 1: source[0]='B'; sumfix(source,111,9); break;
        case 2: source[110]^=1; break;
        case 3: sdt(source,signatures[t],65537); break;
        case 4: put32(source+4,35); break;
        case 5: put32(source+4,UINT32_MAX); break;
        case 6: put64(firmware+0x1000+52+t*8,UINT64_C(0xdead000000));
                sumfix(firmware+0x1000,68,9); break;
        }
        memset(dest,0xa5,65536);
        CHECK(acpi_copy_table(allocation,(uintptr_t)firmware,signatures[t],dest,65536)==0);
        uint8_t expected[65536]; memset(expected,0xa5,sizeof(expected));
        CHECK(!memcmp(dest,expected,sizeof(expected)));
        CHECK(build_bootinfo(0x100000,0x100000)==allocation);
        CHECK(t ? (!allocation->vfct_addr && !allocation->vfct_len) :
                  (!allocation->ivrs_addr && !allocation->ivrs_len));
        CHECK(t ? allocation->ivrs_len==111 : allocation->vfct_len==111);
    }
    /* Capacity is checked before copying, even with a valid checksum. */
    reset_uefi(); firmware_v5_fixture(111,111);
    CHECK(acpi_copy_table(allocation,(uintptr_t)firmware,"IVRS",
            (uint8_t *)allocation+0xe000,110)==0);
    CHECK(acpi_copy_table(allocation,(uintptr_t)firmware,"VFCT",
            (uint8_t *)allocation+0x1e000,110)==0);
    reset_uefi(); system_table.NumberOfTableEntries=0;
    CHECK(build_bootinfo(0x100000,0x100000)==allocation);
    CHECK(!allocation->ivrs_addr && !allocation->ivrs_len && !allocation->vfct_addr && !allocation->vfct_len);
}
static void test_v5_ebs_separation(void) {
    for(unsigned pass=0;pass<2;++pass) {
        reset_uefi(); firmware_v5_fixture(65536,65536);
        CHECK(build_bootinfo(0x100000,0x100000)==allocation);
        uint8_t saved[BOOTINFO_BUFFER_BYTES-BOOTINFO_MADT_OFFSET], header[BOOTINFO_MAP_OFFSET];
        memcpy(saved,(uint8_t *)allocation+BOOTINFO_MADT_OFFSET,sizeof(saved));
        memcpy(header,allocation,sizeof(header));
        map_stride=pass?64:40; map_size=pass?BOOTINFO_MAP_CAPACITY:20000;
        memset(map_data,0,sizeof(map_data));
        map_descriptor(0,(unsigned)map_stride,9,(uintptr_t)firmware,64);
        exit_failures=pass; handoff_phase=1;
        CHECK(bootinfo_exit_services(0x1234,allocation)==0);
        CHECK(exit_calls==pass+1 && late_console==0);
        CHECK(!memcmp(saved,(uint8_t *)allocation+BOOTINFO_MADT_OFFSET,sizeof(saved)));
        /* Only the three map fields of the header may be refreshed. */
        memcpy(header+8,(uint8_t *)allocation+8,24);
        CHECK(!memcmp(header,allocation,sizeof(header)));
    }
}
static void test_guids(void) {
    reset_uefi(); firmware_fixture();
    CHECK((uintptr_t)firmware > UINT32_MAX);
    EFI_GUID g=acpi_guids[0]; CHECK(acpi_guid_equal(&g, &acpi_guids[0]));
    for (unsigned i=0; i<sizeof(g); ++i) {
        g=acpi_guids[0]; ((uint8_t *)&g)[i]^=1;
        CHECK(!acpi_guid_equal(&g, &acpi_guids[0]));
        configuration[0].VendorGuid=g; CHECK(acpi_find_rsdp(&system_table)==0);
    }
    configuration[0]=(EFI_CONFIGURATION_TABLE){acpi_guids[1], firmware+0x6000};
    configuration[1]=(EFI_CONFIGURATION_TABLE){acpi_guids[0], firmware};
    system_table.NumberOfTableEntries=2;
    CHECK(acpi_find_rsdp(&system_table)==(uintptr_t)firmware);
    system_table.NumberOfTableEntries=1;
    CHECK(acpi_find_rsdp(&system_table)==(uintptr_t)firmware+0x6000);
    system_table.NumberOfTableEntries=0; CHECK(acpi_find_rsdp(&system_table)==0);
}
static void test_read_coverage(void) {
    reset_uefi(); uint64_t base=(uintptr_t)firmware;
    for (uint32_t type=0; type<32; ++type) {
        map_descriptor(0,40,type,base,2); allocation->memmap_count=1;
        memcpy((uint8_t *)allocation+0x100,map_data,40);
        CHECK((uefi_acpi_read(allocation,base,8192)!=NULL)==(type<=7 || type==9 || type==10));
    }
    /* Reverse order: coverage must not depend on descriptor order. */
    allocation->memmap_count=2;
    map_descriptor(0,40,9,base+4096,1); map_descriptor(1,40,10,base,1);
    memcpy((uint8_t *)allocation+0x100,map_data,80);
    CHECK(uefi_acpi_read(allocation,base+4090,20)==firmware+4090);
    CHECK(uefi_acpi_read(allocation,base,8192)==firmware);
    map_descriptor(0,40,9,base+8192,1);
    memcpy((uint8_t *)allocation+0x100,map_data,80);
    CHECK(!uefi_acpi_read(allocation,base+4090,20));
    CHECK(!uefi_acpi_read(allocation,base-1,2));
    CHECK(!uefi_acpi_read(allocation,0,1)); CHECK(!uefi_acpi_read(allocation,base,0));
    CHECK(!uefi_acpi_read(allocation,UINT64_MAX-10,11));
    map_descriptor(0,40,9,base,UINT64_MAX/4096+1);
    map_descriptor(1,40,9,UINT64_MAX-4095,1);
    memcpy((uint8_t *)allocation+0x100,map_data,80);
    CHECK(!uefi_acpi_read(allocation,base,36));
    CHECK(!uefi_acpi_read(allocation,UINT64_MAX-100,20));
}
static unsigned copy(const char *sig, unsigned cap) {
    return acpi_copy_table(allocation,(uintptr_t)firmware,sig,
                          (uint8_t *)allocation+BOOTINFO_MCFG_OFFSET,cap);
}
static void test_sdt_copy(void) {
    reset_uefi(); firmware_fixture();
    CHECK(copy("MCFG",0x4000)==60);
    CHECK(!memcmp((uint8_t *)allocation+0xa000,firmware+0x5000,60));
    CHECK(copy("MCFG",59)==0);
    firmware[0x503b]^=1; CHECK(copy("MCFG",0x4000)==0); firmware_fixture();
    firmware[0x1009]^=1; CHECK(copy("MCFG",0x4000)==0); firmware_fixture();
    firmware[8]^=1; CHECK(copy("MCFG",0x4000)==0); firmware_fixture();
    firmware[32]^=1; CHECK(copy("MCFG",0x4000)==0); firmware_fixture();
    const uint32_t bad[]={0,35,65537,UINT32_MAX};
    for(unsigned i=0;i<4;++i) {
        put32(firmware+0x5004,bad[i]); CHECK(copy("MCFG",0x4000)==0); firmware_fixture();
        put32(firmware+0x1004,bad[i]); CHECK(copy("MCFG",0x4000)==0); firmware_fixture();
    }
    sdt(firmware+0x5000,"MCFG",0x4000); CHECK(copy("MCFG",0x4000)==0x4000);
    sdt(firmware+0x5000,"MCFG",0x4001); CHECK(copy("MCFG",0x4000)==0);
    firmware_fixture();
    put64(firmware+0x102c,UINT64_C(0xdead000000)); sumfix(firmware+0x1000,52,9);
    CHECK(copy("MCFG",0x4000)==0); firmware_fixture();
    /* MMIO rejection before any direct access to the leaf. */
    allocation->memmap_count=2;
    map_descriptor(0,40,9,(uintptr_t)firmware,5);
    map_descriptor(1,40,11,(uintptr_t)firmware+0x5000,1);
    memcpy((uint8_t *)allocation+0x100,map_data,80);
    CHECK(copy("MCFG",0x4000)==0);
    map_descriptor(1,40,9,(uintptr_t)firmware+0x5000,1);
    memcpy((uint8_t *)allocation+0x100,map_data,80);
    CHECK(copy("MCFG",0x4000)==60);
    /* Header mapped but the full table crosses an unmapped descriptor hole. */
    sdt(firmware+0x5000,"MCFG",4097); CHECK(copy("MCFG",0x4000)==0);
    reset_uefi(); firmware_fixture();
    /* A table spanning two adjacent descriptors is read and copied completely. */
    madt(firmware+0x2ff0,52); put64(firmware+0x1024,(uintptr_t)firmware+0x2ff0);
    sumfix(firmware+0x1000,52,9);
    allocation->memmap_count=3;
    map_descriptor(0,40,9,(uintptr_t)firmware,3);
    map_descriptor(1,40,9,(uintptr_t)firmware+0x3000,1);
    map_descriptor(2,40,9,(uintptr_t)firmware+0x5000,1);
    memcpy((uint8_t *)allocation+0x100,map_data,120);
    CHECK(copy("APIC",0x2000)==52);
    CHECK(!memcmp((uint8_t *)allocation+0xa000,firmware+0x2ff0,52));
}
static void test_acpi10_rsdt(void) {
    reset_uefi(); firmware_fixture();
    uint8_t *rsdt=(uint8_t *)allocation+0xe000;
    sdt(rsdt,"RSDT",44);
    madt(rsdt+0x100,52); mcfg(rsdt+0x200);
    put32(rsdt+36,(uint32_t)(uintptr_t)(rsdt+0x100));
    put32(rsdt+40,(uint32_t)(uintptr_t)(rsdt+0x200)); sumfix(rsdt,44,9);
    memset(firmware,0,36); memcpy(firmware,"RSD PTR ",8);
    put32(firmware+16,(uint32_t)(uintptr_t)rsdt); sumfix(firmware,20,8);
    configuration[0].VendorGuid=acpi_guids[1];
    map_descriptor(0,40,9,(uintptr_t)firmware,1);
    map_descriptor(1,40,9,(uintptr_t)rsdt,2);
    memcpy((uint8_t *)allocation+0x100,map_data,80);
    CHECK(acpi_find_rsdp(&system_table)==(uintptr_t)firmware);
    CHECK(copy("APIC",0x2000)==52); CHECK(copy("MCFG",0x4000)==60);
    rsdt[9]^=1; CHECK(copy("MCFG",0x4000)==0);
}
static void test_map_and_allocation(void) {
    reset_uefi(); firmware_fixture();
    /* >16 KiB map and exact maximum map cannot touch either ACPI copy. */
    for(unsigned pass=0;pass<2;++pass) {
        map_stride=pass?64:40; map_size=pass?BOOTINFO_MAP_CAPACITY:20000;
        memset(map_data,0,sizeof(map_data)); map_descriptor(0,(unsigned)map_stride,9,(uintptr_t)firmware,32);
        bootinfo_t *bi=build_bootinfo(0x100000,0x100000);
        CHECK(bi==allocation);
        if (!bi) continue;
        CHECK(bi->memmap_count==map_size/map_stride);
        CHECK(bi->madt_addr==(uintptr_t)bi+0x8000 && bi->madt_len==52);
        CHECK(bi->mcfg_addr==(uintptr_t)bi+0xa000 && bi->mcfg_len==60);
        CHECK(!memcmp((uint8_t *)bi+0x8000,firmware+0x2000,52));
        CHECK(!memcmp((uint8_t *)bi+0xa000,firmware+0x5000,60));
        event_count=0; alloc_calls=0;
    }
    const struct {uint64_t size,stride,status;} bad[]={
        {0,40,0},{80,0,0},{78,39,0},{81,40,0},{BOOTINFO_MAP_CAPACITY+1,40,0},
        {80,40,EFI_BUFFER_TOO_SMALL},{80,40,EFI_NOT_FOUND}};
    for(unsigned i=0;i<sizeof(bad)/sizeof(bad[0]);++i) {
        reset_uefi(); map_size=bad[i].size; map_stride=bad[i].stride; map_error=bad[i].status;
        uint64_t key=0; allocation->memmap_count=777;
        CHECK(bootinfo_get_memory_map(allocation,&key)==-1);
        CHECK(allocation->memmap_count==777);
    }
    reset_uefi(); alloc_failures=8;
    memset(allocation,0x5a,BOOTINFO_BUFFER_BYTES);
    CHECK(build_bootinfo(0x100000,0x100000)==NULL);
    CHECK(alloc_calls==8 && map_calls==0 && free_calls==0);
    CHECK(((uint8_t *)allocation)[0]==0x5a);
    reset_uefi(); alloc_failures=4;
    CHECK(build_bootinfo(0x100000,0x100000)==allocation && alloc_calls==5);
    reset_uefi(); memset(allocation,0x5a,BOOTINFO_BUFFER_BYTES);
    CHECK(build_bootinfo((uintptr_t)allocation,0x1000)==NULL);
    CHECK(alloc_calls==8 && free_calls==8 && map_calls==0);
    CHECK(((uint8_t *)allocation)[0]==0x5a);
    reset_uefi(); overlap_allocations=1;
    CHECK(build_bootinfo((uintptr_t)allocation-0x10000,0x10000)==allocation);
    CHECK(alloc_calls==2 && free_calls==1 && map_calls==1);
    reset_uefi(); CHECK(!build_bootinfo(UINT64_MAX-1,2)); CHECK(alloc_calls==0);
    reset_uefi(); fail_map_call=1;
    CHECK(build_bootinfo(0x100000,0x100000)==NULL);
    /* An abandoned allocation should be released on the GetMap failure path. */
    CHECK(free_calls==1);
}

/* CPU halt is a platform dependency. The production control flow is unmodified. */
static jmp_buf handoff_result;
static void mock_cpu(const char *instruction) {
    assert(!strcmp(instruction,"hlt")); longjmp(handoff_result,1);
}
static void mock_kernel(uint64_t bi) {
    CHECK(bi==(uintptr_t)allocation); longjmp(handoff_result,2);
}
#define __asm__
#define volatile(...) mock_cpu(__VA_ARGS__)
#include "uefi_handoff.c"
#undef volatile
#undef __asm__
static void test_exit_and_handoff(void) {
    for(volatile unsigned scenario=0;scenario<5;++scenario) {
        reset_uefi(); firmware_v5_fixture(36,111);
        CHECK(build_bootinfo(0x100000,0x100000)==allocation);
        uint8_t saved_madt[52], saved_mcfg[60], saved_ivrs[36], saved_vfct[111];
        memcpy(saved_madt,(uint8_t *)allocation+0x8000,52);
        memcpy(saved_mcfg,(uint8_t *)allocation+0xa000,60);
        memcpy(saved_ivrs,(uint8_t *)allocation+0xe000,36);
        memcpy(saved_vfct,(uint8_t *)allocation+0x1e000,111);
        map_stride=48; map_size=96;
        memset(map_data,0,sizeof(map_data));
        map_descriptor(0,48,7,0x100000,0x10000); map_descriptor(1,48,9,(uintptr_t)firmware,32);
        exit_failures=scenario==1?1:scenario==2||scenario==4?2:0;
        fail_map_call=scenario==3?2:scenario==4?3:0;
        event_count=0; handoff_phase=1; mock_uart_active=1; _serial_present=1;
        int outcome=setjmp(handoff_result);
        if(!outcome) handoff(0x1234,allocation,0,0x100000,0x100000,0x100000,
                            (uintptr_t)mock_kernel);
        CHECK(outcome==((scenario<2)?2:1));
        CHECK(exit_calls==(scenario==0?1:scenario==1||scenario==2?2:scenario==3?0:1));
        CHECK(late_console==0);
        CHECK(alloc_calls==1 && free_calls==0);
        for(unsigned i=0;i<event_count;++i) if(events[i]=='E') CHECK(i>0 && events[i-1]=='M');
        if(scenario!=3) {
            CHECK(allocation->memmap_count==(scenario==1||scenario==2?3:2));
            CHECK(allocation->memmap_dsize==48);
            CHECK(allocation->memmap_addr==(uintptr_t)allocation+0x100);
        }
        CHECK(!memcmp((uint8_t *)allocation+0x8000,saved_madt,52));
        CHECK(!memcmp((uint8_t *)allocation+0xa000,saved_mcfg,60));
        CHECK(!memcmp((uint8_t *)allocation+0xe000,saved_ivrs,36));
        CHECK(!memcmp((uint8_t *)allocation+0x1e000,saved_vfct,111));
    }
}
int main(void) {
    allocation=low_mapping(0x18000000,BOOTINFO_BUFFER_BYTES);
    firmware=aligned_alloc(4096,0x40000); assert(firmware);
    /* The unchanged handoff's VGA marker is a host platform-memory mapping. */
    size_t page=(size_t)sysconf(_SC_PAGESIZE);
    void *vga=low_mapping(0xb8000 & ~(page-1),page);
    wire_checks(); test_guids(); test_read_coverage(); test_sdt_copy(); test_acpi10_rsdt();
    test_map_and_allocation(); test_exit_and_handoff();
    test_v5_tables(); test_v5_ebs_separation();
    free(firmware); munmap(allocation,BOOTINFO_BUFFER_BYTES); munmap(vga,page);
    printf("UEFI: %u checks, %u failures (real bodies + full shared parser)\n",checks,failures);
    return failures?1:0;
}
'''

KERNEL_MOCK = r'''
static sys_info_t _sys_info;
static uint64_t x86_uefi_bootinfo;
#define MB (1024u * 1024u)
#define CPU_MAX_CORES 64u
static uint32_t mapped_apics[64], mapped_count;
static uint64_t x86_ioapic_phys;
static uint32_t x86_ioapic_gsi_base;
static uint8_t x86_isa_gsi[16];
static uint16_t x86_isa_flags[16];
static void x86_smp_mapping_reset(void) { memset(mapped_apics,0xff,sizeof(mapped_apics)); mapped_count=0; }
static void x86_smp_set_apic_id(uint32_t core, uint32_t apic) {
    assert(core<64); mapped_apics[core]=apic; ++mapped_count;
}
/* Logging is a platform dependency; no host libc format handling is needed. */
static int kernel_log(const char *fmt, ...) { (void)fmt; return 0; }
#define printf kernel_log
#include "kernel_production.c"
#undef printf
static x86_bootinfo_t *allocation;
static uint8_t *bytes;
static void reset_kernel(void) {
    __asan_unpoison_memory_region(bytes,X86_BOOTINFO_BUFFER_BYTES);
    memset(bytes,0,X86_BOOTINFO_BUFFER_BYTES); memset(&_sys_info,0,sizeof(_sys_info));
    _sys_info.total_phy_mem_size=512*MB;
    memset(&x86_platform_data,0,sizeof(x86_platform_data));
    memset(&x86_ecam_info,0,sizeof(x86_ecam_info));
    x86_uefi_madt_pending=0; x86_uefi_madt_ptr=NULL; x86_uefi_madt_len=0;
    x86_mem_run_count=0; x86_rd_base=x86_rd_size=0;
    x86_ivrs_length=x86_vfct_length=0;
    x86_uefi_bootinfo=(uintptr_t)allocation;
    allocation->magic=X86_BOOTINFO_MAGIC; allocation->version=4;
    allocation->memmap_addr=(uintptr_t)allocation+0x100;
    allocation->memmap_count=1; allocation->memmap_dsize=40;
    x86_efi_memdesc_t d={.Type=7,.PhysicalStart=0x100000,.NumberOfPages=0x1ff00};
    memcpy(bytes+0x100,&d,40);
    madt(bytes+0x8000,52); allocation->madt_addr=(uintptr_t)bytes+0x8000; allocation->madt_len=52;
    mcfg(bytes+0xa000); allocation->mcfg_addr=(uintptr_t)bytes+0xa000; allocation->mcfg_len=60;
}
static void unavailable(void) {
    x86_pci_ecam_info_t info,before; memset(&info,0xa5,sizeof(info)); before=info;
    CHECK(x86_pci_ecam_get_info(&info)==-1 && !memcmp(&info,&before,sizeof(info)));
    CHECK(x86_pci_ecam_get_info(NULL)==-1);
}
static void test_valid_and_copy(void) {
    reset_kernel(); x86_parse_bootinfo();
    x86_pci_ecam_info_t info,expected;
    CHECK(x86_pci_ecam_get_info(&info)==0 && info.count==1);
    CHECK(info.regions[0].base==UINT64_C(0x400000000) && info.regions[0].segment==7);
    CHECK(info.regions[0].start_bus==64 && info.regions[0].end_bus==127);
    expected=info; memset(&info,0xff,sizeof(info));
    CHECK(x86_pci_ecam_get_info(&info)==0 && !memcmp(&info,&expected,sizeof(info)));
    CHECK(x86_pci_ecam_get_info(NULL)==-1);
    CHECK(x86_uefi_madt_pending && x86_uefi_madt_len==52);
    CHECK(x86_uefi_madt_ptr==x86_uefi_madt_copy && x86_uefi_madt_ptr!=bytes+0x8000);
    CHECK(x86_mem_run_count==1 && _sys_info.total_phy_mem_size==512*MB);
    /* LoaderData overwritten and poisoned; getter/topology must use BSS copies. */
    memset(bytes+0x8000,0xcc,0x6000); memset(bytes+0x100,0xcc,40);
    __asan_poison_memory_region(bytes+0x8000,0x6000);
    __asan_poison_memory_region(bytes+0x100,40);
    CHECK(x86_pci_ecam_get_info(&info)==0 && !memcmp(&info,&expected,sizeof(info)));
    CHECK(x86_uefi_madt_copy[0]=='A' && x86_uefi_madt_copy[47]==19);
    x86_parse_madt_entries(x86_uefi_madt_ptr,x86_uefi_madt_len);
    CHECK(x86_madt_cpu_count()==1 && mapped_count==1 && mapped_apics[0]==19);
    CHECK(x86_mem_runs[0].start==0x100000 && x86_mem_runs[0].end==512*MB);
    reset_kernel(); madt(bytes+0x8000,0x2000); allocation->madt_len=0x2000;
    x86_parse_bootinfo(); CHECK(x86_uefi_madt_len==0x2000 && x86_uefi_madt_pending);
    for(unsigned pass=0;pass<2;++pass) {
        reset_kernel();
        x86_efi_memdesc_t first; memcpy(&first,bytes+0x100,40);
        memset(bytes+0x100,0,0x7f00);
        memcpy(bytes+0x100,&first,40);
        allocation->memmap_dsize=pass?64:40;
        allocation->memmap_count=pass?0x7f00/64:500;
        x86_parse_bootinfo(); CHECK(x86_mem_run_count==1);
        CHECK(x86_uefi_madt_pending && x86_pci_ecam_get_info(&info)==0);
    }
}
static void test_bad_mcfg(void) {
    for(unsigned i=0;i<12;++i) {
        reset_kernel();
        switch(i) {
        case 0: bytes[0xa000]='B'; sumfix(bytes+0xa000,60,9); break;
        case 1: bytes[0xa009]^=1; break;
        case 2: put32(bytes+0xa004,59); sumfix(bytes+0xa000,60,9); break;
        case 3: allocation->mcfg_addr+=16; break;
        case 4: allocation->mcfg_addr=0x3ffff000; break;
        case 5: allocation->mcfg_addr=UINT64_MAX; break;
        case 6: allocation->mcfg_len=43; break;
        case 7: allocation->mcfg_len=0x4001; break;
        case 8: allocation->mcfg_len=44; sdt(bytes+0xa000,"MCFG",44); break;
        case 9: bytes[0xa024]=1; sumfix(bytes+0xa000,60,9); break;
        case 10: bytes[0xa02c]|=1; sumfix(bytes+0xa000,60,9); break;
        case 11: allocation->mcfg_len=UINT32_MAX; break;
        }
        x86_parse_bootinfo(); unavailable(); CHECK(x86_uefi_madt_pending);
    }
    /* A failed parse must not leave previously published ECAM data visible. */
    reset_kernel(); x86_parse_bootinfo(); bytes[0xa009]^=1; x86_parse_bootinfo(); unavailable();
    /* The header fits below 1GB, but the entire v4 allocation does not. */
    uint8_t *boundary=low_mapping(0x3fff0000,0x10000);
    x86_bootinfo_t *edge=(x86_bootinfo_t *)(boundary+0x3000);
    memset(edge,0,sizeof(*edge)); edge->magic=X86_BOOTINFO_MAGIC; edge->version=4;
    edge->mcfg_addr=(uintptr_t)edge+0xa000; edge->mcfg_len=60;
    __asan_poison_memory_region(boundary+0xd000,64);
    x86_uefi_bootinfo=(uintptr_t)edge; x86_parse_bootinfo(); unavailable();
    __asan_unpoison_memory_region(boundary+0xd000,64); munmap(boundary,0x10000);
}
static void test_madt_setter(void) {
    for(unsigned i=0;i<8;++i) {
        reset_kernel();
        switch(i) {
        case 0: allocation->madt_len=43; break;
        case 1: allocation->madt_len=0x2001; break;
        case 2: bytes[0x8000]='B'; sumfix(bytes+0x8000,52,9); break;
        case 3: put32(bytes+0x8004,51); sumfix(bytes+0x8000,52,9); break;
        case 4: bytes[0x8009]^=1; break;
        case 5: allocation->madt_addr=0x40000000; break;
        case 6: allocation->madt_addr=0x3fffffff; break;
        case 7: allocation->madt_addr=0; break;
        }
        x86_parse_bootinfo(); CHECK(!x86_uefi_madt_pending && !x86_uefi_madt_ptr);
    }
    reset_kernel(); x86_uefi_madt_set(bytes+0x8000,52); CHECK(x86_uefi_madt_pending);
    x86_uefi_madt_set(NULL,52); CHECK(!x86_uefi_madt_pending && !x86_uefi_madt_ptr);
}
static void test_prefix_and_bounds(void) {
    for(unsigned ver=2;ver<=3;++ver) {
        reset_kernel(); allocation->version=ver;
        allocation->rd_base=8*MB; allocation->rd_size=MB;
        __asan_poison_memory_region(bytes+(ver==2?88:104),120-(ver==2?88:104));
        x86_parse_bootinfo(); unavailable(); CHECK(x86_uefi_madt_pending);
        CHECK(x86_rd_size==(ver==2?0:MB));
    }
    const uint64_t addresses[]={1,0x3fffffff,0x40000000,UINT64_MAX,0};
    for(unsigned i=0;i<5;++i) {
        reset_kernel(); x86_uefi_bootinfo=addresses[i]; x86_parse_bootinfo(); unavailable();
        CHECK(x86_mem_run_count==0 && !x86_uefi_madt_pending);
    }
    for(unsigned i=0;i<9;++i) {
        reset_kernel();
        /* Poison a real descriptor array: invalid metadata must not read it. */
        __asan_poison_memory_region(bytes+0x100,40);
        switch(i) {
        case 0: allocation->memmap_dsize=0; break;
        case 1: allocation->memmap_dsize=39; break;
        case 2: allocation->memmap_dsize=0x7f01; break;
        case 3: allocation->memmap_count=UINT64_MAX; break;
        case 4: allocation->memmap_dsize=UINT64_MAX; break;
        case 5: allocation->memmap_addr=0x40000000; break;
        case 6: allocation->memmap_addr=0x3fffffff; break;
        case 7: allocation->memmap_addr=UINT64_MAX; break;
        case 8: allocation->memmap_count=0; break;
        }
        x86_parse_bootinfo(); CHECK(x86_mem_run_count==0);
        CHECK(_sys_info.total_phy_mem_size==512*MB);
    }
    /* Overflow descriptors must not produce RAM runs. */
    for(unsigned i=0;i<2;++i) {
        reset_kernel(); x86_efi_memdesc_t d={.Type=7};
        if(i==0) d.NumberOfPages=UINT64_MAX/4096+1;
        else {d.NumberOfPages=1; d.PhysicalStart=UINT64_MAX-4095;}
        memcpy(bytes+0x100,&d,40); x86_parse_bootinfo(); CHECK(x86_mem_run_count==0);
    }
    reset_kernel(); allocation->memmap_dsize=41; allocation->memmap_count=2;
    x86_efi_memdesc_t d={.Type=7,.PhysicalStart=0x30000000,.NumberOfPages=1};
    memcpy(bytes+0x129,&d,40); x86_parse_bootinfo(); CHECK(x86_mem_run_count==2);
    for(unsigned ver=0;ver<=6;++ver) if(ver<2 || ver>5) {
        reset_kernel(); allocation->version=ver; x86_parse_bootinfo(); unavailable();
        CHECK(x86_mem_run_count==0);
    }
    reset_kernel(); allocation->magic=0; x86_parse_bootinfo(); unavailable();
}
static void table_unavailable(uint32_t table) {
    const uint8_t *data=(const uint8_t *)(uintptr_t)1; uint32_t length=123;
    CHECK(x86_acpi_get_table(table,&data,&length)==-1 && data==NULL && length==0);
}
static void reset_v5(unsigned ivrs_len, unsigned vfct_len) {
    reset_kernel(); allocation->version=5;
    allocation->ivrs_addr=(uintptr_t)bytes+0xe000; allocation->ivrs_len=ivrs_len;
    allocation->vfct_addr=(uintptr_t)bytes+0x1e000; allocation->vfct_len=vfct_len;
    sdt(bytes+0xe000,"IVRS",ivrs_len); sdt(bytes+0x1e000,"VFCT",vfct_len);
}
static void test_v5_kernel_copy(void) {
    const unsigned sizes[]={36,111,65536};
    CHECK(sizeof(x86_ivrs_copy)==65536 && sizeof(x86_vfct_copy)==65536);
    for(unsigned n=0;n<3;++n) {
        reset_v5(sizes[n],sizes[n]);
        uint8_t expected_ivrs[65536],expected_vfct[65536];
        memcpy(expected_ivrs,bytes+0xe000,sizes[n]); memcpy(expected_vfct,bytes+0x1e000,sizes[n]);
        x86_parse_bootinfo();
        for(unsigned repeat=0;repeat<3;++repeat) {
            if(repeat==1) {
                memset(bytes,0xcc,X86_BOOTINFO_BUFFER_BYTES);
                __asan_poison_memory_region(bytes,X86_BOOTINFO_BUFFER_BYTES);
            }
            const uint8_t *data=NULL; uint32_t length=0;
            CHECK(x86_acpi_get_table(X86_ACPI_TABLE_IVRS,&data,&length)==0);
            CHECK(data==x86_ivrs_copy && length==sizes[n] && !memcmp(data,expected_ivrs,length));
            CHECK(x86_acpi_get_table(X86_ACPI_TABLE_VFCT,&data,&length)==0);
            CHECK(data==x86_vfct_copy && length==sizes[n] && !memcmp(data,expected_vfct,length));
            CHECK(x86_acpi_get_table(X86_ACPI_TABLE_IVRS,NULL,&length)==-1);
            CHECK(x86_acpi_get_table(X86_ACPI_TABLE_VFCT,&data,NULL)==-1);
            table_unavailable(0); table_unavailable(3); table_unavailable(UINT32_MAX);
        }
    }
}
static void test_v5_kernel_rejection(void) {
    for(unsigned t=0;t<2;++t) for(unsigned bad=0;bad<14;++bad) {
        reset_v5(111,111);
        uint64_t *addr=t?&allocation->vfct_addr:&allocation->ivrs_addr;
        uint32_t *length=t?&allocation->vfct_len:&allocation->ivrs_len;
        uint8_t *source=bytes+(t?0x1e000:0xe000);
        switch(bad) {
        case 0: *addr=0; *length=0; break;
        case 1: *addr+=16; break;
        case 2: *addr=(uintptr_t)bytes+(t?0xe000:0x1e000); break;
        case 3: *addr=0x3ffff000; break;
        case 4: *addr=UINT64_MAX; break;
        case 5: *length=0; break;
        case 6: *length=35; break;
        case 7: *length=65537; break;
        case 8: *length=UINT32_MAX; break;
        case 9: source[0]='B'; sumfix(source,111,9); break;
        case 10: put32(source+4,110); sumfix(source,111,9); break;
        case 11: source[110]^=1; break;
        case 12: *addr=0; break;
        case 13: *addr=UINT64_C(0x100000000); break;
        }
        /* Invalid metadata must short circuit before touching a leaf. */
        if(bad<9 || bad>=12) __asan_poison_memory_region(source,65536);
        x86_parse_bootinfo(); table_unavailable(t?2:1);
        const uint8_t *data=NULL; uint32_t len=0;
        CHECK(x86_acpi_get_table(t?1:2,&data,&len)==0 && len==111);
        CHECK(x86_uefi_madt_pending);
    }
    reset_v5(111,111); x86_parse_bootinfo();
    bytes[0xe009]^=1; bytes[0x1e009]^=1; x86_parse_bootinfo();
    table_unavailable(1); table_unavailable(2);
    /* Every old prefix is poisoned at its first unavailable field. */
    for(unsigned version=2;version<=4;++version) {
        reset_v5(111,111); allocation->version=version;
        allocation->rd_base=8*MB; allocation->rd_size=MB;
        unsigned end=version==2?88:version==3?104:120;
        __asan_poison_memory_region(bytes+end,152-end);
        __asan_poison_memory_region(bytes+0xe000,0x20000);
        x86_parse_bootinfo(); table_unavailable(1); table_unavailable(2);
        CHECK(x86_uefi_madt_pending && x86_rd_size==(version==2?0:MB));
        x86_pci_ecam_info_t info;
        CHECK(x86_pci_ecam_get_info(&info)==(version==4?0:-1));
    }
}
static void test_v4_v5_high_bounds(void) {
    reset_kernel();
    uint8_t *boundary=low_mapping(0x3ffc0000,0x40000);
    /* Old v4 ends exactly at 1GB; using v5 total here would reject it. */
    x86_bootinfo_t *edge=(x86_bootinfo_t *)(boundary+0x32000);
    memset(boundary,0,0x40000); edge->magic=X86_BOOTINFO_MAGIC; edge->version=4;
    edge->mcfg_addr=(uintptr_t)edge+0xa000; edge->mcfg_len=60;
    mcfg((uint8_t *)edge+0xa000);
    CHECK((uintptr_t)edge>0x40000000ULL-X86_BOOTINFO_BUFFER_BYTES);
    __asan_poison_memory_region((uint8_t *)edge+120,32);
    x86_uefi_bootinfo=(uintptr_t)edge; x86_parse_bootinfo();
    x86_pci_ecam_info_t info;
    CHECK(x86_pci_ecam_get_info(&info)==0 && info.count==1);
    table_unavailable(1); table_unavailable(2);
    __asan_unpoison_memory_region(boundary,0x40000);
    for(unsigned beyond=0;beyond<2;++beyond) {
        memset(boundary,0,0x40000);
        edge=(x86_bootinfo_t *)(boundary+0x12000+beyond*4096);
        edge->magic=X86_BOOTINFO_MAGIC; edge->version=5;
        edge->ivrs_addr=(uintptr_t)edge+0xe000; edge->ivrs_len=36;
        edge->vfct_addr=(uintptr_t)edge+0x1e000; edge->vfct_len=36;
        sdt((uint8_t *)edge+0xe000,"IVRS",36); sdt((uint8_t *)edge+0x1e000,"VFCT",36);
        if(beyond) {
            __asan_poison_memory_region((uint8_t *)edge+0xe000,36);
            __asan_poison_memory_region((uint8_t *)edge+0x1e000,36);
        }
        x86_uefi_bootinfo=(uintptr_t)edge; x86_parse_bootinfo();
        const uint8_t *data=NULL; uint32_t length=0;
        if(beyond) { table_unavailable(1); table_unavailable(2); }
        else {
            CHECK(x86_acpi_get_table(1,&data,&length)==0 && length==36);
            CHECK(x86_acpi_get_table(2,&data,&length)==0 && length==36);
        }
        __asan_unpoison_memory_region(boundary,0x40000);
    }
    munmap(boundary,0x40000); reset_kernel();
}
static void test_high_memory_64gb(void) {
    const uint64_t top=UINT64_C(64)*1024*1024*1024;
    reset_kernel();
    allocation->memmap_count=3; allocation->memmap_dsize=48;
    x86_efi_memdesc_t d[3]; memset(d,0,sizeof(d));
    /* Unsorted + overlapping descriptors: loaders/data below4GB, top usable run
       62GB..64GB, then the low conventional run 1MB..4GB which absorbs d[0]. */
    d[0].Type=2; d[0].PhysicalStart=0x200000; d[0].NumberOfPages=0x100;
    d[1].Type=7; d[1].PhysicalStart=UINT64_C(0xF80000000); d[1].NumberOfPages=0x80000;
    d[2].Type=7; d[2].PhysicalStart=0x100000; d[2].NumberOfPages=0xfff00;
    for(unsigned i=0;i<3;++i) memcpy(bytes+0x100+i*48,&d[i],40);
    x86_parse_bootinfo();
    CHECK(x86_mem_run_count==2);
    CHECK(x86_mem_runs[0].start==0x100000 && x86_mem_runs[0].end==UINT64_C(0x100000000));
    CHECK(x86_mem_runs[1].start==UINT64_C(0xF80000000) && x86_mem_runs[1].end==top);
    CHECK(_sys_info.total_phy_mem_size==top);
    CHECK(_sys_info.total_phy_mem_size>UINT64_C(16)*1024*1024*1024);
}
int main(void) {
    bytes=low_mapping(0x18000000,X86_BOOTINFO_BUFFER_BYTES); allocation=(x86_bootinfo_t *)bytes;
    table_unavailable(1); table_unavailable(2); /* Real zero-initialized BSS. */
    test_valid_and_copy(); test_bad_mcfg(); test_madt_setter(); test_prefix_and_bounds();
    test_v5_kernel_copy(); test_v5_kernel_rejection(); test_v4_v5_high_bounds();
    test_high_memory_64gb();
    __asan_unpoison_memory_region(bytes,X86_BOOTINFO_BUFFER_BYTES); munmap(bytes,X86_BOOTINFO_BUFFER_BYTES);
    printf("Kernel: %u checks, %u failures (real bodies + full shared parser)\n",checks,failures);
    return failures?1:0;
}
'''


def real_bodies():
    uefi = (UEFI / "main.c").read_text()
    kernel = (BSP / "hw_info_arch.c").read_text()
    # Copy static globals along with their original functions; zero algorithm edits.
    up = section(uefi, "#define COM1 ", "/* gcc 的 L")
    up += section(uefi, "static const EFI_GUID acpi_guids[]", "/* ================= 主流程")
    up += section(uefi, "static int target_range_relocatable", "uint64_t efi_main")
    tail = uefi[uefi.index("    if (bootinfo_exit_services(ImageHandle, bi) != 0)"):]
    handoff = ("static uint64_t handoff(uint64_t ImageHandle, bootinfo_t *bi, int need_post_copy, "
               "uint64_t load_target, uint64_t span, uint64_t kbase, uint64_t entry) {\n" + tail)
    kp = section(kernel, "uint64_t x86_rd_base", "ewokos_addr_t _core_base_offset")
    kp += section(kernel, "#define X86_MEM_RUNS_MAX", "static int32_t x86_bios_e820_memory")
    kp += section(kernel, "#define MADT_ENTRY_LAPIC", "/* This runs in sys_info_init_arch")
    kp += section(kernel, "static uint32_t x86_madt_apic_count", "/* unified entry:")
    kp += section(kernel, "static void x86_bootinfo_copy_table(", "void sys_info_init_arch(void)")
    for required in ("static uint8_t x86_ivrs_copy[", "static uint8_t x86_vfct_copy[",
                     "int32_t x86_acpi_get_table(", "static void x86_bootinfo_copy_table("):
        if required not in kp:
            raise RuntimeError("production extraction omitted " + required)
    return up, handoff, kp


def command(args, label, env=None, cwd=None):
    print("\n" + label, flush=True)
    try:
        result = subprocess.run(args, env=env, cwd=cwd, text=True, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, timeout=90)
    except (OSError, subprocess.TimeoutExpired) as error:
        print(f"FAIL: test environment/dependency: {error}", flush=True)
        return False
    if result.stdout:
        print(result.stdout, end="" if result.stdout.endswith("\n") else "\n", flush=True)
    print("PASS" if result.returncode == 0 else f"FAIL (exit {result.returncode})", flush=True)
    return result.returncode == 0


def main():
    if len(sys.argv) != 1:
        raise SystemExit("usage: test_uefi_acpi_host.py (existing Linux/Orb toolchain only)")
    cc = shlex.split(os.environ.get("CC", "clang"))
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    include_dirs = [UEFI, BSP, BOARD / "include", REPO / "kernel/kernel/include",
                    ARCH / "common/include"]
    includes = [item for directory in include_dirs for item in ("-I", str(directory))]
    env = os.environ.copy()
    env["ASAN_OPTIONS"] = "abort_on_error=1:" + env.get("ASAN_OPTIONS", "")
    env["UBSAN_OPTIONS"] = "halt_on_error=1:print_stacktrace=1:" + env.get("UBSAN_OPTIONS", "")
    runner = []
    temporary_parent = None
    if sys.platform == "darwin":
        if shutil.which("orb") is None:
            raise SystemExit("Linux is required for the native low-address integration fixtures")
        cc = ["orb", "cc"]
        runner = ["orb", "env", "ASAN_OPTIONS=" + env["ASAN_OPTIONS"],
                  "UBSAN_OPTIONS=" + env["UBSAN_OPTIONS"]]
        temporary_parent = str(REPO)
    success = True
    with tempfile.TemporaryDirectory(prefix=".tmp-p2-acpi-host-", dir=temporary_parent) as directory:
        root = Path(directory)
        up, handoff, kp = real_bodies()
        (root / "uefi_production.c").write_text(up)
        (root / "uefi_handoff.c").write_text(handoff)
        (root / "kernel_production.c").write_text(kp)
        (root / "uefi_test.c").write_text(COMMON + UEFI_MOCK)
        (root / "kernel_test.c").write_text(COMMON + KERNEL_MOCK)
        for optimization in ("-O0", "-O2"):
            for name in ("uefi", "kernel"):
                binary = root / (name + optimization[1:])
                args = cc + ["-std=gnu11", optimization, "-g", "-Wall", "-Wextra", "-Werror",
                             "-Wno-unused-function", "-fno-omit-frame-pointer",
                             "-fsanitize=address,undefined", "-fno-sanitize-recover=all"] + includes
                built = command(args + [str(root / (name + "_test.c")), str(PARSER),
                                        "-o", str(binary)], f"Build {name} host {optimization}")
                success &= built
                if built:
                    success &= command(runner + [str(binary)], f"Run {name} {optimization}: ASan + UBSan", env)
            # Complete unmodified TUs, with genuine x86_64 headers and dependency paths.
            freestanding = clang + ["-target", "x86_64-none-elf", "-std=gnu11", optimization,
                                    "-ffreestanding", "-fno-builtin", "-fno-stack-protector",
                                    "-mno-red-zone", "-mno-mmx", "-mno-sse", "-mno-sse2",
                                    "-Wall", "-Wextra"] + includes
            kernel_includes = [REPO / "kernel/lib/include", REPO / "kernel/dev/include",
                               ARCH / "x64", ARCH / "common/include/mm"]
            for source in (UEFI / "main.c", BSP / "hw_info_arch.c", PARSER):
                extra = [item for d in kernel_includes for item in ("-I", str(d))]
                success &= command(freestanding + extra + ["-DKERNEL_SMP", "-DMAX_CORE_NUM=64",
                                   "-c", str(source), "-o", str(root / (source.stem + optimization[1:] + ".o"))],
                                   f"Complete production TU: {source} {optimization}")
        # Audit the actual Make integration rather than silently supplying its missing paths.
        makefile = (BOARD / "kernel/Makefile").read_text()
        match = re.search(r"^UEFI_CFLAGS\s*=\s*((?:[^\n]*\\\n)*[^\n]*)", makefile, re.M)
        if not match:
            raise RuntimeError("UEFI_CFLAGS absent: cannot validate actual production recipe")
        flags = shlex.split(match.group(1).replace("\\\n", " ").replace("$(UEFI_DIR)", str(UEFI)))
        success &= command(clang + ["-target", "x86_64-none-elf"] + flags +
                           ["-c", str(UEFI / "main.c"), "-o", str(root / "actual_recipe.o")],
                           "Actual UEFI Make CFLAGS (no dependency fallback)", cwd=BOARD / "kernel")
        # The GNU ELF linker need not exist on a Darwin host; inspect the real object list.
        src_match = re.search(r"^UEFI_SRCS\s*=\s*((?:[^\n]*\\\n)*[^\n]*)", makefile, re.M)
        obj_match = re.search(r"^UEFI_OBJS\s*[:+]?=\s*((?:[^\n]*\\\n)*[^\n]*)", makefile, re.M)
        link_mentions_parser = bool(src_match and "acpi_parse" in src_match.group(1)) or bool(
            obj_match and "acpi_parse" in obj_match.group(1))
        if not link_mentions_parser:
            print("FAIL: actual UEFI source/object list omits shared acpi_parse; no parser/weak-stub fallback.")
            success = False
        else:
            print("PASS: shared parser present in actual UEFI source/object list (full link not run).")
    print("\nHost-only v5 validation complete; production sources and config untouched; no kernel link/boot run.")
    return 0 if success else 1


if __name__ == "__main__":
    raise SystemExit(main())
