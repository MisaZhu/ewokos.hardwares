#!/usr/bin/env python3
"""Whole production MSI-X TU, mocked hardware/dependencies; no kernel or devices."""
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile

REPO = Path(__file__).resolve().parents[5]
BOARD = REPO / "hardwares/amd/strix.halo"
BSP = BOARD / "kernel/bsp"
ARCH = REPO / "kernel/platform/x86/arch"

HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define BSP_ARCH_H
#define printf msix_kernel_printf
#include <kprintf.h>
#undef printf
#include <kernel/kernel.h>
#include <kernel/proc.h>
#include <kernel/interrupt.h>
#include <kernel/system.h>
#include <mm/mmu.h>
#include <x86_msix.h>
#include <x86_iommu.h>
#include "x86_bootinfo.h"

_Static_assert(sizeof(x86_msix_request_t)==32, "request ABI");
_Static_assert(offsetof(x86_msix_request_t,received)==24, "counter offset");
_Static_assert(X86_MSIX_VECTOR_FIRST==0x40 && X86_MSIX_VECTOR_LAST==0x7f &&
    X86_MSIX_VECTOR_COUNT==64, "vector ABI");
_Static_assert(X86_PLATFORM_MSIX_ALLOC==0x109 && X86_PLATFORM_MSIX_ARM==0x10a &&
    X86_PLATFORM_MSIX_MASK==0x10b && X86_PLATFORM_MSIX_RELEASE==0x10c &&
    X86_PLATFORM_MSIX_STATUS==0x10d, "operation ABI");

static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); abort(); } } while (0)
static void outl(uint16_t,uint32_t);
static void outw(uint16_t,uint16_t);
static uint32_t inl(uint16_t);
static uint32_t mock_get32(uint64_t);
static void mock_put32(uint64_t,uint32_t);
static uint64_t mock_get64(uint64_t);
#undef get32
#undef put32
#undef get64
#define get32(a) mock_get32((uint64_t)(a))
#define put32(a,v) mock_put32((uint64_t)(a),(uint32_t)(v))
#define get64(a) mock_get64((uint64_t)(a))
#include "__MSIX_SOURCE__"

#define DEVICE 0x0100u
#define IOMMU_DEVICE 0x0002u
#define TABLE_PHYS UINT64_C(0x100000000)
#define UNIT_PHYS UINT64_C(0xfed80000)
struct config { uint16_t devid; uint32_t words[64]; };
static struct config configs[70];
static unsigned configs_count;
struct memory { uint64_t physical; uint32_t bytes; unsigned char *data; bool iommu; };
static struct memory memories[70];
static unsigned memories_count;
struct mapping { uint64_t va,physical; uint32_t bytes; bool active; };
static struct mapping mappings[128];
static unsigned mappings_count;
static uint32_t selected, registers[256];
static unsigned map_calls, unmap_calls, flush_calls, table_reads, table_writes;
static unsigned iommu_reads, iommu_writes, pci_writes, logs, unregister_calls;
static unsigned maps_fail, reg_limit, control_fault, live_unstable;
static uint32_t apic_id;
static uint64_t ram_page, bad_read_address;
static bool partial_map, bad_entry_read, root_authorized;
static int snapshot_result;
static x86_iommu_snapshot_t boot_snapshot;
static proc_t owner, stranger, thread;
static proc_space_t owner_space, stranger_space;
static proc_t *current;
kernel_info_t _kernel_info;

static struct config *config_new(uint16_t devid) {
    assert(configs_count<70);
    struct config *c=&configs[configs_count++];
    memset(c,0,sizeof(*c)); c->devid=devid;
    return c;
}
static struct config *config_find(uint16_t devid) {
    for(unsigned i=0;i<configs_count;++i) if(configs[i].devid==devid) return &configs[i];
    return NULL;
}
static uint32_t *cfg(uint16_t devid,unsigned offset) {
    struct config *c=config_find(devid); assert(c && offset<=252 && !(offset&3u));
    return &c->words[offset/4];
}
static struct memory *memory_new(uint64_t p,uint32_t bytes,bool iommu) {
    assert(memories_count<70);
    struct memory *m=&memories[memories_count++];
    *m=(struct memory){p,bytes,calloc(1,bytes),iommu}; assert(m->data);
    return m;
}
static unsigned char *physical(uint64_t p,unsigned bytes,bool *is_iommu) {
    for(unsigned i=0;i<memories_count;++i) {
        struct memory *m=&memories[i];
        if(p>=m->physical && p-m->physical<=m->bytes && bytes<=m->bytes-(p-m->physical)) {
            if(is_iommu) *is_iommu=m->iommu;
            return m->data+(p-m->physical);
        }
    }
    fprintf(stderr,"fixture lacks physical %llx\n",(unsigned long long)p); abort();
}
static unsigned char *translate(uint64_t v,unsigned bytes,uint64_t *p,bool *is_iommu) {
    for(unsigned i=0;i<mappings_count;++i) {
        struct mapping *m=&mappings[i];
        if(m->active && v>=m->va && v-m->va<=m->bytes && bytes<=m->bytes-(v-m->va)) {
            *p=m->physical+(v-m->va);
            return physical(*p,bytes,is_iommu);
        }
    }
    fprintf(stderr,"unmapped hardware access %llx\n",(unsigned long long)v); abort();
}
static void outl(uint16_t port,uint32_t value) {
    if(port==0xcf8) { CHECK(value&0x80000000u); selected=value; return; }
    CHECK(port==0xcfc); ++pci_writes;
    struct config *c=config_find((uint16_t)(selected>>8)); assert(c);
    CHECK(c->devid!=IOMMU_DEVICE);
    c->words[(selected&0xfcu)/4]=value;
}
static uint32_t inl(uint16_t port) {
    CHECK(port==0xcfc);
    struct config *c=config_find((uint16_t)(selected>>8));
    return c ? c->words[(selected&0xfcu)/4] : UINT32_MAX;
}
static void outw(uint16_t port,uint16_t value) {
    CHECK(port==0xcfc || port==0xcfe); ++pci_writes;
    struct config *c=config_find((uint16_t)(selected>>8)); assert(c);
    CHECK(c->devid!=IOMMU_DEVICE); // The read-only IOMMU gate must never write PCI.
    if((control_fault==1 && (value&MSIX_ENABLE)) ||
       (control_fault==2 && !(value&MSIX_ENABLE))) return;
    uint32_t *word=&c->words[(selected&0xfcu)/4];
    unsigned shift=(port-0xcfc)*8;
    *word=(*word&~(0xffffu<<shift))|((uint32_t)value<<shift);
}
static uint32_t mock_get32(uint64_t va) {
    uint64_t p; bool io; volatile uint32_t *ptr=(volatile uint32_t *)translate(va,4,&p,&io);
    CHECK(!io); ++table_reads;
    uint32_t value=*ptr;
    if(bad_entry_read && p==bad_read_address) return value^1u;
    return value;
}
static void mock_put32(uint64_t va,uint32_t value) {
    uint64_t p; bool io; volatile uint32_t *ptr=(volatile uint32_t *)translate(va,4,&p,&io);
    if(io) ++iommu_writes;
    CHECK(!io); ++table_writes;
    for(unsigned i=0;i<64;++i) {
        msix_lease_t *l=&leases[i];
        if(!(lease_flags(l)&X86_MSIX_ALLOCATED)) continue;
        msix_function_t *f=&functions[l->function];
        if(va==f->table+l->entry*16u+12u && !(value&1u))
            CHECK(lease_flags(l)&X86_MSIX_ARMED); // Publish before hardware unmask.
    }
    *ptr=value;
}
static uint64_t mock_get64(uint64_t va) {
    uint64_t p; bool io; volatile uint64_t *ptr=(volatile uint64_t *)translate(va,8,&p,&io);
    CHECK(io); ++iommu_reads;
    uint64_t value=*ptr;
    if(live_unstable && iommu_reads==3) value^=1;
    return value;
}
int32_t map_pages_size(page_dir_entry_t *vm,ewokos_addr_t va,ewokos_addr_t p,
        uint32_t bytes,uint32_t permissions,uint32_t attr) {
    CHECK(vm==_kernel_info.kernel_vm && permissions==AP_RW_D && attr==PTE_ATTR_DEV);
    CHECK(!(va&4095u) && !(p&4095u) && bytes && !(bytes&4095u)); ++map_calls;
    for(unsigned i=0;i<mappings_count;++i)
        CHECK(!mappings[i].active || va+bytes<=mappings[i].va || mappings[i].va+mappings[i].bytes<=va);
    bool fail=map_calls==maps_fail;
    if(!fail || partial_map) {
        assert(mappings_count<128);
        mappings[mappings_count++]=(struct mapping){va,p,fail ? 4096u : bytes,true};
    }
    return fail ? -1 : 0;
}
void unmap_pages(page_dir_entry_t *vm,ewokos_addr_t va,uint32_t pages) {
    CHECK(vm==_kernel_info.kernel_vm); ++unmap_calls;
    for(unsigned i=0;i<mappings_count;++i) {
        struct mapping *m=&mappings[i];
        if(m->active && m->va>=va && m->va+m->bytes<=va+(uint64_t)pages*4096u) m->active=false;
    }
}
void flush_tlb(void) { ++flush_calls; }
void kout_str(const char *s) { CHECK(strstr(s,"MSI-X")!=NULL); ++logs; }
uint32_t x86_core_id_to_apic_id(uint32_t core) { CHECK(core==0); return apic_id; }
int32_t x86_physical_ram_check(uint64_t p,uint64_t bytes) {
    CHECK(!(p&4095u) && bytes==4096u);
    return ram_page && p==ram_page ? 0 : -1;
}
int32_t x86_iommu_get_boot_snapshot(x86_iommu_snapshot_t *out) {
    if(snapshot_result) return snapshot_result;
    *out=boot_snapshot; return 0;
}
proc_t *get_current_proc(void) { return current; }
proc_t *proc_get(int32_t pid) {
    if(pid==owner.info.pid) return &owner;
    if(pid==stranger.info.pid) return &stranger;
    if(pid==thread.info.pid) return &thread;
    return NULL;
}
proc_t *proc_get_proc(proc_t *p) {
    if(p==&thread) return &owner;
    return p;
}
bool interrupt_registered(uint32_t irq) { return irq<256 && registers[irq]!=0; }
bool interrupt_owned_by(proc_t *p,uint32_t irq) {
    return p && p->info.uuid && irq<256 && registers[irq]==p->info.uuid;
}
int32_t interrupt_setup(proc_t *caller,uint32_t irq,ewokos_addr_t entry,ewokos_addr_t data) {
    (void)data;
    proc_t *p=proc_get_proc(caller);
    if(!p || irq>=256 || (registers[irq] && registers[irq]!=p->info.uuid) ||
            interrupt_setup_arch(p,irq,entry)!=0) return -1;
    if(!entry) {
        if(!registers[irq]) return -1;
        CHECK(x86_msix_irq_mask(irq,true)==0);
        registers[irq]=0; ++unregister_calls; return 0;
    }
    unsigned used=0;
    for(unsigned i=0;i<256;++i) used+=(registers[i]!=0);
    if(!registers[irq] && used>=reg_limit) return -1;
    registers[irq]=p->info.uuid;
    CHECK(x86_msix_irq_mask(irq,false)==0);
    return 0;
}
static int control(uint32_t op,x86_msix_request_t *r) {
    // Dependency mock for the main session's CAP_ROOT / stack-copy wrapper.
    if(!root_authorized) return -1;
    x86_msix_request_t copy=*r;
    int rc=x86_msix_control(op,&copy);
    if(!rc) *r=copy;
    return rc;
}
static uint32_t table32(uint64_t p) { return *(volatile uint32_t *)physical(p,4,NULL); }
static void wire64(uint64_t p,uint64_t value) { *(volatile uint64_t *)physical(p,8,NULL)=value; }
static void device(uint16_t devid,uint64_t base,unsigned entries,unsigned offset) {
    config_new(devid);
    *cfg(devid,0)=0x12341af4u; *cfg(devid,4)=1u<<20; *cfg(devid,0x34)=0x50;
    *cfg(devid,0x50)=0x11u|((entries-1u)<<16); *cfg(devid,0x54)=offset;
    *cfg(devid,0x10)=(uint32_t)base|4u; *cfg(devid,0x14)=(uint32_t)(base>>32);
    memory_new(base,65536,false);
}
static void reset(void) {
    for(unsigned i=0;i<memories_count;++i) free(memories[i].data);
    memories_count=configs_count=mappings_count=0;
    memset(configs,0,sizeof(configs)); memset(mappings,0,sizeof(mappings));
    memset(functions,0,sizeof(functions)); memset(leases,0,sizeof(leases));
    memset(iommu_mapped,0,sizeof(iommu_mapped)); memset(registers,0,sizeof(registers));
    memset(&owner,0,sizeof(owner)); memset(&stranger,0,sizeof(stranger)); memset(&thread,0,sizeof(thread));
    owner.info.pid=1; owner.info.uuid=101; owner.info.uid=0; owner.info.state=RUNNING; owner.space=&owner_space;
    stranger.info.pid=2; stranger.info.uuid=202; stranger.info.state=RUNNING; stranger.space=&stranger_space;
    thread.info.pid=3; thread.info.uuid=303; thread.info.type=TASK_TYPE_THREAD; thread.space=&owner_space;
    current=&owner; _kernel_info.kernel_vm=(page_dir_entry_t *)&owner_space;
    map_calls=unmap_calls=flush_calls=table_reads=table_writes=iommu_reads=iommu_writes=pci_writes=logs=unregister_calls=0;
    maps_fail=control_fault=live_unstable=0; partial_map=bad_entry_read=false;
    ram_page=bad_read_address=0; apic_id=7; reg_limit=64; root_authorized=true; snapshot_result=0;
    memset(&boot_snapshot,0,sizeof(boot_snapshot)); boot_snapshot.version=1; boot_snapshot.count=1;
    x86_iommu_state_t *u=&boot_snapshot.units[0];
    u->devid=IOMMU_DEVICE; u->ivhd_type=0x10; u->capability_offset=0x40;
    u->flags=X86_IOMMU_PCI_VERIFIED|X86_IOMMU_MMIO_SAMPLED;
    u->pci_identity=0x14511022; u->pci_class=0x08060000; u->pci_cap=0x0f;
    u->base=UNIT_PHYS; u->pci_base_low=(uint32_t)UNIT_PHYS;
    config_new(IOMMU_DEVICE);
    *cfg(IOMMU_DEVICE,0)=u->pci_identity; *cfg(IOMMU_DEVICE,8)=u->pci_class;
    *cfg(IOMMU_DEVICE,0x40)=u->pci_cap; *cfg(IOMMU_DEVICE,0x44)=u->pci_base_low;
    *cfg(IOMMU_DEVICE,0x48)=u->pci_base_high;
    memory_new(UNIT_PHYS,16384,true);
    device(DEVICE,TABLE_PHYS,4,0x120);
}
static x86_msix_request_t request(unsigned entry) {
    x86_msix_request_t r={.devid=DEVICE,.entry=entry}; return r;
}
static x86_msix_request_t allocated(unsigned entry) {
    x86_msix_request_t r=request(entry);
    CHECK(control(X86_PLATFORM_MSIX_ALLOC,&r)==0);
    CHECK(r.token && r.vector==0x40+r.token-1 && r.count==4 &&
        r.flags==(X86_MSIX_ALLOCATED|X86_MSIX_MASKED) && r.received==0);
    return r;
}
static void failed_unchanged(uint32_t op,x86_msix_request_t *r) {
    x86_msix_request_t before=*r;
    CHECK(control(op,r)==-1 && !memcmp(&before,r,sizeof(before)));
}
static void register_and_arm(x86_msix_request_t *r) {
    CHECK(interrupt_setup(current,r->vector,0x1000,0)==0);
    CHECK(control(X86_PLATFORM_MSIX_ARM,r)==0);
    CHECK((r->flags&(X86_MSIX_ALLOCATED|X86_MSIX_ARMED|X86_MSIX_MASKED))==
        (X86_MSIX_ALLOCATED|X86_MSIX_ARMED));
}
static void basic(void) {
    reset(); x86_msix_request_t a=allocated(1),b=allocated(3);
    CHECK(map_calls==1 && flush_calls==1 && pci_writes==1);
    CHECK(table32(TABLE_PHYS+0x120+16)==(0xfee00000u|(7u<<12)));
    CHECK(table32(TABLE_PHYS+0x120+20)==0 && table32(TABLE_PHYS+0x120+24)==a.vector);
    CHECK(table32(TABLE_PHYS+0x120+56)==b.vector);
    for(unsigned i=0;i<4;++i) CHECK(table32(TABLE_PHYS+0x120+i*16+12)&1u);
    CHECK((*cfg(DEVICE,0x50)>>16)==MSIX_FUNCTION_MASK+3);
    CHECK(x86_msix_irq_mask(a.vector,false)==0 && (table32(TABLE_PHYS+0x13c)&1u));
    failed_unchanged(X86_PLATFORM_MSIX_ARM,&a);
    CHECK(interrupt_setup(&stranger,a.vector,0x1000,0)==-1);
    CHECK(interrupt_setup(&owner,0x42,0x1000,0)==-1);
    register_and_arm(&a);
    CHECK(iommu_reads==4 && iommu_writes==0 && !(*cfg(DEVICE,0x50)&((uint32_t)MSIX_FUNCTION_MASK<<16)));
    CHECK(!(table32(TABLE_PHYS+0x13c)&1u) && (table32(TABLE_PHYS+0x15c)&1u));
    register_and_arm(&b); CHECK(map_calls==2);
    CHECK(control(X86_PLATFORM_MSIX_MASK,&a)==0 && (a.flags&X86_MSIX_MASKED));
    CHECK(table32(TABLE_PHYS+0x13c)&1u); CHECK(!(table32(TABLE_PHYS+0x15c)&1u));
    CHECK(!(a.flags&X86_MSIX_ARMED));
    CHECK(x86_msix_irq_mask(a.vector,false)==0 && (table32(TABLE_PHYS+0x13c)&1u));
    CHECK(control(X86_PLATFORM_MSIX_ARM,&a)==0 && !(table32(TABLE_PHYS+0x13c)&1u));
    CHECK(x86_msix_irq_mask(a.vector,true)==0 && (table32(TABLE_PHYS+0x13c)&1u));
    CHECK(x86_msix_irq_mask(a.vector,false)==0 && !(table32(TABLE_PHYS+0x13c)&1u));
    unsigned rd=table_reads,wr=table_writes,ir=iommu_reads;
    unsigned pw=pci_writes,mp=map_calls,um=unmap_calls;
    x86_msix_note_irq(a.vector); x86_msix_note_irq(a.vector); x86_msix_note_irq(b.vector);
    x86_msix_note_irq(0x3f); x86_msix_note_irq(0x80);
    CHECK(table_reads==rd && table_writes==wr && iommu_reads==ir &&
        pci_writes==pw && map_calls==mp && unmap_calls==um);
    CHECK(control(X86_PLATFORM_MSIX_STATUS,&a)==0 && a.received==2);
    CHECK(control(X86_PLATFORM_MSIX_STATUS,&b)==0 && b.received==1);
    CHECK(control(X86_PLATFORM_MSIX_RELEASE,&a)==0 && a.flags==(X86_MSIX_RETIRED|X86_MSIX_MASKED));
    CHECK(unmap_calls==0 && !interrupt_registered(a.vector));
    CHECK(!(table32(TABLE_PHYS+0x15c)&1u) && (*cfg(DEVICE,0x50)&((uint32_t)MSIX_ENABLE<<16)));
    rd=table_reads; wr=table_writes;
    CHECK(x86_msix_irq_mask(a.vector,false)==0 && x86_msix_irq_mask(a.vector,true)==0);
    x86_msix_note_irq(a.vector);
    CHECK(table_reads==rd && table_writes==wr);
    CHECK(control(X86_PLATFORM_MSIX_STATUS,&a)==0 && a.received==3);
    failed_unchanged(X86_PLATFORM_MSIX_ARM,&a);
    CHECK(control(X86_PLATFORM_MSIX_RELEASE,&a)==0);
    CHECK(control(X86_PLATFORM_MSIX_RELEASE,&b)==0 && unmap_calls==1 && unregister_calls==2);
    x86_msix_request_t c=allocated(1); CHECK(c.vector==0x42 && c.token==3);
    CHECK(x86_msix_irq_mask(0x7f,false)==0 && x86_msix_irq_mask(0x3f,true)==-1 &&
        x86_msix_irq_mask(0x80,false)==-1);
    CHECK(control(X86_PLATFORM_MSIX_RELEASE,&c)==0);
    CHECK(iommu_writes==0 && logs>=3);
}
static void identities(void) {
    reset(); current=NULL; x86_msix_request_t a=request(0); failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&a);
    proc_t unknown=owner; current=&unknown; failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&a);
    current=&owner; owner.info.uuid=0; failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&a); owner.info.uuid=101;
    owner.info.state=ZOMBIE; failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&a); owner.info.state=RUNNING;
    owner.space=NULL; failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&a); owner.space=&owner_space;
    a.reserved0=1; failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&a); a.reserved0=0;
    a.segment=1; failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&a); a.segment=0;
    a.token=1; failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&a); a.token=0;
    root_authorized=false; failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&a); CHECK(map_calls==0);
    root_authorized=true; current=&thread; a=allocated(0);
    CHECK(leases[a.token-1].uuid==owner.info.uuid && leases[a.token-1].pid==owner.info.pid);
    current=&stranger; failed_unchanged(X86_PLATFORM_MSIX_STATUS,&a);
    failed_unchanged(X86_PLATFORM_MSIX_RELEASE,&a); failed_unchanged(X86_PLATFORM_MSIX_ARM,&a);
    x86_msix_request_t b=request(1); failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&b);
    current=&owner;
    x86_msix_request_t wrong=a; wrong.token=0; failed_unchanged(X86_PLATFORM_MSIX_STATUS,&wrong);
    wrong=a; wrong.token=65; failed_unchanged(X86_PLATFORM_MSIX_STATUS,&wrong);
    wrong=a; ++wrong.vector; failed_unchanged(X86_PLATFORM_MSIX_STATUS,&wrong);
    wrong=a; ++wrong.entry; failed_unchanged(X86_PLATFORM_MSIX_STATUS,&wrong);
    wrong=a; ++wrong.devid; failed_unchanged(X86_PLATFORM_MSIX_STATUS,&wrong);
    wrong=a; wrong.reserved0=1; failed_unchanged(X86_PLATFORM_MSIX_STATUS,&wrong);
    failed_unchanged(0x555,&a); b=request(0); failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&b);
    owner.info.uuid=404; failed_unchanged(X86_PLATFORM_MSIX_STATUS,&a);
    CHECK(interrupt_setup_arch(&owner,a.vector,0x1000)==-1); owner.info.uuid=101;
    register_and_arm(&a);
    CHECK(interrupt_setup(&owner,a.vector,0,0)==0);
    unsigned wr=table_writes; CHECK(x86_msix_irq_mask(a.vector,false)==0 && table_writes==wr);
    CHECK(interrupt_setup(&thread,a.vector,0x2000,0)==0); // same owner re-register
    b=allocated(1); register_and_arm(&b);
    interrupt_timeout_arch(&owner,a.vector);
    CHECK(!(lease_flags(&leases[a.token-1])&X86_MSIX_ARMED) &&
        !(lease_flags(&leases[b.token-1])&X86_MSIX_ARMED));
    CHECK(table32(TABLE_PHYS+0x12c)&1u); CHECK(table32(TABLE_PHYS+0x13c)&1u);
    CHECK(!(*cfg(DEVICE,0x50)&((uint32_t)MSIX_ENABLE<<16)));
    wr=table_writes; CHECK(x86_msix_irq_mask(a.vector,false)==0 &&
        x86_msix_irq_mask(b.vector,false)==0 && table_writes==wr);
    CHECK(interrupt_setup(&owner,b.vector,0x2000,0)==0 && table_writes==wr);
    register_and_arm(&a); // Explicit ARM, not watchdog/registration, can resume.
    registers[a.vector]=0; failed_unchanged(X86_PLATFORM_MSIX_ARM,&a);
    CHECK(!(lease_flags(&leases[a.token-1])&X86_MSIX_ARMED) && (table32(TABLE_PHYS+0x12c)&1u));
    register_and_arm(&a);
    owner.info.uuid=404; wr=table_writes;
    CHECK(x86_msix_irq_mask(a.vector,false)==0 && table_writes==wr);
    owner.info.uuid=101; owner.info.state=ZOMBIE;
    CHECK(x86_msix_irq_mask(a.vector,false)==0 && table_writes==wr);
    owner.info.state=RUNNING;
    // Shared interrupt_release masks/drops all registrations before this hook.
    registers[a.vector]=registers[b.vector]=0;
    interrupt_release_arch(&owner); CHECK(unmap_calls==1);
    CHECK(lease_flags(&leases[a.token-1])==(X86_MSIX_RETIRED|X86_MSIX_MASKED));
    CHECK(control(X86_PLATFORM_MSIX_STATUS,&a)==0);
    owner.info.uuid=404; failed_unchanged(X86_PLATFORM_MSIX_STATUS,&a);
    b=request(0); CHECK(control(X86_PLATFORM_MSIX_ALLOC,&b)==0 && b.vector==0x42);
    CHECK(interrupt_setup_arch(&owner,0x20,0x1000)==0);
}
static void discovery(void) {
    for(unsigned n=0;n<26;++n) {
        reset(); x86_msix_request_t r=request(0);
        switch(n) {
        case 0: *cfg(DEVICE,0)=UINT32_MAX; break;
        case 1: *cfg(DEVICE,0)=0; break;
        case 2: *cfg(DEVICE,4)=0; break;
        case 3: *cfg(DEVICE,0x0c)=1u<<16; break;
        case 4: *cfg(DEVICE,0x34)=0x3c; break;
        case 5: *cfg(DEVICE,0x34)=0x51; break;
        case 6: *cfg(DEVICE,0x50)|=0x5000; break;
        case 7: *cfg(DEVICE,0x50)=1; break;
        case 8: *cfg(DEVICE,0x34)=0xf8; *cfg(DEVICE,0xf8)=0x11; break;
        case 9: *cfg(DEVICE,0x54)=0x126; break;
        case 10: *cfg(DEVICE,0x10)|=1; break;
        case 11: *cfg(DEVICE,0x10)=0x1002; break;
        case 12: *cfg(DEVICE,0x10)=0; break;
        case 13: *cfg(DEVICE,0x10)=UINT32_MAX; break;
        case 14: *cfg(DEVICE,0x54)=0x121; break; // high BAR slot
        case 15: *cfg(DEVICE,0x54)=0x125; *cfg(DEVICE,0x24)=0x1004; break;
        case 16: *cfg(DEVICE,0x14)=0x100000; break; // 52-bit physical overflow
        case 17: *cfg(DEVICE,0x14)=0xfffff; *cfg(DEVICE,0x10)=0xfffff004;
                 *cfg(DEVICE,0x54)=0x1000; break;
        case 18: ram_page=TABLE_PHYS; break;
        case 19: r.entry=4; break;
        case 20: *cfg(DEVICE,0x50)|=(uint32_t)MSIX_ENABLE<<16; break;
        case 21: apic_id=256; break;
        case 22: *cfg(DEVICE,0x50)|=0x6000; *cfg(DEVICE,0x60)=0x11; break;
        case 23: *cfg(DEVICE,0x50)|=0x6000; *cfg(DEVICE,0x60)=0x5001; break;
        case 24: *cfg(DEVICE,0x54)=UINT32_MAX; break;
        case 25: *cfg(DEVICE,0x14)=UINT32_MAX; break;
        }
        failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&r);
        CHECK(map_calls==0 && pci_writes==0 && table_writes==0);
    }
    reset();
    for(unsigned p=0x40;p<=0xfc;p+=4) *cfg(DEVICE,p)=1u|((p+4u<=0xfc ? p+4u : 0x40u)<<8);
    *cfg(DEVICE,0x34)=0x40; x86_msix_request_t r=request(0);
    failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&r); CHECK(map_calls==0);
    reset(); *cfg(DEVICE,0x34)=0x40; *cfg(DEVICE,0x40)=1u|0x5000;
    r=allocated(0); CHECK(r.count==4);
    reset(); *cfg(DEVICE,0x34)=0xf4; *cfg(DEVICE,0xf4)=0x11; *cfg(DEVICE,0xf8)=0;
    r=request(0); CHECK(control(X86_PLATFORM_MSIX_ALLOC,&r)==0 && r.count==1);
    reset(); *cfg(DEVICE,0x50)=0x11u|(2047u<<16); *cfg(DEVICE,0x54)=0xff8;
    r=request(2047); CHECK(control(X86_PLATFORM_MSIX_ALLOC,&r)==0 && r.count==2048 && functions[0].bytes==36864);
    CHECK(table32(TABLE_PHYS+0xff8+2047u*16u+8)==r.vector);
    reset(); *cfg(DEVICE,0x10)=0xf0000000; *cfg(DEVICE,0x54)=0x120;
    memory_new(0xf0000000,65536,false); r=allocated(2);
    CHECK(table32(UINT64_C(0xf0000000)+0x148)==r.vector);
    reset(); *cfg(DEVICE,0x10)=4; *cfg(DEVICE,0x14)=8;
    memory_new(UINT64_C(0x800000000),65536,false); r=allocated(0);
    CHECK(functions[0].physical==UINT64_C(0x800000000));
    reset(); *cfg(DEVICE,0x54)=0x122; *cfg(DEVICE,0x18)=0x2004; *cfg(DEVICE,0x1c)=9;
    memory_new(UINT64_C(0x900002000),65536,false); r=allocated(0);
    CHECK(functions[0].physical==UINT64_C(0x900002000));
    reset(); *cfg(DEVICE,0x14)=0xfffff; *cfg(DEVICE,0x10)=0xfffff004; *cfg(DEVICE,0x54)=0xff8;
    r=request(0); failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&r); CHECK(map_calls==0);
    reset(); *cfg(DEVICE,0x14)=0xfffff; *cfg(DEVICE,0x10)=0xfffff004;
    *cfg(DEVICE,0x50)=0x11; *cfg(DEVICE,0x54)=0xff0;
    memory_new((UINT64_C(1)<<52)-4096,4096,false); r=request(0);
    CHECK(control(X86_PLATFORM_MSIX_ALLOC,&r)==0 && functions[0].bytes==4096 && r.count==1);
    CHECK(table32((UINT64_C(1)<<52)-8)==r.vector);
    // A full table spans pages: any firmware-RAM page is forbidden.
    reset(); *cfg(DEVICE,0x50)=0x11u|(2047u<<16); ram_page=TABLE_PHYS+8192;
    r=request(0); failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&r); CHECK(map_calls==0);
}
static void gate_denials(void) {
    for(unsigned n=0;n<31;++n) {
        reset(); x86_msix_request_t a=allocated(0);
        CHECK(interrupt_setup(&owner,a.vector,0x1000,0)==0);
        x86_iommu_state_t *u=&boot_snapshot.units[0];
        switch(n) {
        case 0: snapshot_result=-1; break;
        case 1: boot_snapshot.version=0; break;
        case 2: boot_snapshot.count=0; break;
        case 3: boot_snapshot.count=33; break;
        case 4: boot_snapshot.flags=X86_IOMMU_SNAPSHOT_UNSUPPORTED_IVRS; break;
        case 5: u->error=X86_IOMMU_ERROR_MMIO_CALLBACK; break;
        case 6: u->flags&=~X86_IOMMU_PCI_VERIFIED; break;
        case 7: u->flags&=~X86_IOMMU_MMIO_SAMPLED; break;
        case 8: u->flags|=X86_IOMMU_UNSTABLE; break;
        case 9: u->flags|=X86_IOMMU_ALL_ONES; break;
        case 10: u->control=1; break;
        case 11: u->control=UINT64_C(1)<<16; break;
        case 12: u->control=UINT64_C(1)<<17; break;
        case 13: u->control=UINT64_C(1)<<50; break;
        case 14: u->device_table=0x100000; u->status=1u<<3; break;
        case 15: u->control=UINT64_MAX; break;
        case 16: *cfg(IOMMU_DEVICE,0x40)^=1; break;
        case 17: *cfg(IOMMU_DEVICE,0x44)^=0x4000; break;
        case 18: *cfg(IOMMU_DEVICE,0x48)^=1; break;
        case 19: wire64(UNIT_PHYS+0x18,UINT64_C(1)<<16); break;
        case 20: wire64(UNIT_PHYS,0x1000); break;
        case 21: live_unstable=1; break;
        case 22: maps_fail=2; partial_map=true; break;
        case 23: u->segment=1; break;
        case 24: u->base=UINT64_C(1)<<52; break;
        case 25: ram_page=UNIT_PHYS+4096; break;
        case 26: u->pci_base_low=UINT32_MAX; break;
        case 27: boot_snapshot.reserved=1; break;
        case 28: *cfg(IOMMU_DEVICE,0)=UINT32_MAX; break;
        case 29: wire64(UNIT_PHYS+0x18,UINT64_MAX); break;
        case 30: wire64(UNIT_PHYS,UINT64_MAX); break;
        }
        uint32_t old=*cfg(IOMMU_DEVICE,0x44);
        failed_unchanged(X86_PLATFORM_MSIX_ARM,&a);
        CHECK((lease_flags(&leases[a.token-1])&X86_MSIX_ARMED)==0);
        CHECK(table32(TABLE_PHYS+0x12c)&1u);
        CHECK(!(*cfg(DEVICE,0x50)&((uint32_t)MSIX_ENABLE<<16)));
        CHECK(iommu_writes==0 && *cfg(IOMMU_DEVICE,0x44)==old);
        if(n==22) CHECK(unmap_calls==1 && iommu_reads==0 && !iommu_mapped[0]);
    }
    reset(); boot_snapshot.units[0].efr=UINT64_C(1)<<6; // GA support is not IR enable.
    boot_snapshot.units[0].pci_base_low|=1; *cfg(IOMMU_DEVICE,0x44)|=1; // PCI write lock only.
    x86_msix_request_t a=allocated(0); register_and_arm(&a);
    // Quiescent real hardware may retain stale table/buffer pointers with all enable bits clear.
    reset(); boot_snapshot.units[0].control=UINT64_C(1)<<10 | UINT64_C(1)<<41 | UINT64_C(1)<<45;
    boot_snapshot.units[0].device_table=0x6703d1ff;
    boot_snapshot.units[0].command_buffer=UINT64_C(0x0800000000000000);
    boot_snapshot.units[0].event_buffer=UINT64_C(0x0800000000000000);
    wire64(UNIT_PHYS+0x18,boot_snapshot.units[0].control);
    wire64(UNIT_PHYS,boot_snapshot.units[0].device_table);
    a=allocated(0); register_and_arm(&a);
    reset(); boot_snapshot.units[0].device_table=0x100000; // any active bit blocks stale state
    wire64(UNIT_PHYS+0x18,1);
    a=allocated(0); CHECK(interrupt_setup(&owner,a.vector,0x1000,0)==0);
    failed_unchanged(X86_PLATFORM_MSIX_ARM,&a);
    reset(); a=allocated(0); x86_msix_request_t b=allocated(1); register_and_arm(&a);
    CHECK(interrupt_setup(&owner,b.vector,0x1000,0)==0); snapshot_result=-1;
    failed_unchanged(X86_PLATFORM_MSIX_ARM,&b);
    CHECK((*cfg(DEVICE,0x50)&((uint32_t)MSIX_ENABLE<<16)) && !(table32(TABLE_PHYS+0x12c)&1u));
    CHECK(table32(TABLE_PHYS+0x13c)&1u);
    // Every unit must qualify, not just the first one.
    reset(); boot_snapshot.count=2; boot_snapshot.units[1]=boot_snapshot.units[0];
    boot_snapshot.units[1].error=1; a=allocated(0);
    CHECK(interrupt_setup(&owner,a.vector,0x1000,0)==0); failed_unchanged(X86_PLATFORM_MSIX_ARM,&a);
    reset(); boot_snapshot.count=32;
    for(unsigned i=1;i<32;++i) {
        boot_snapshot.units[i]=boot_snapshot.units[0];
        boot_snapshot.units[i].devid=(uint16_t)(0x200+i);
        boot_snapshot.units[i].base=UNIT_PHYS+(uint64_t)i*0x4000;
        boot_snapshot.units[i].pci_base_low=(uint32_t)boot_snapshot.units[i].base;
        config_new(boot_snapshot.units[i].devid);
        x86_iommu_state_t *u=&boot_snapshot.units[i];
        *cfg(u->devid,0)=u->pci_identity; *cfg(u->devid,8)=u->pci_class;
        *cfg(u->devid,0x40)=u->pci_cap; *cfg(u->devid,0x44)=u->pci_base_low;
        memory_new(u->base,16384,true);
    }
    a=allocated(0); register_and_arm(&a); CHECK(map_calls==33 && iommu_reads==128 && iommu_writes==0);
}
static void failures_and_retirement(void) {
    for(unsigned partial=0;partial<2;++partial) {
        reset(); maps_fail=1; partial_map=partial;
        x86_msix_request_t a=request(0); failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&a);
        CHECK(unmap_calls==1 && flush_calls==1 && pci_writes==0 && table_reads==0);
        CHECK(!functions[0].used && !lease_flags(&leases[0]));
    }
    reset(); control_fault=2;
    x86_msix_request_t a=request(0); failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&a);
    CHECK(functions[0].used && functions[0].quarantine && unmap_calls==0 && table_writes==0);
    unsigned rd=table_reads,wr=table_writes;
    CHECK(x86_msix_irq_mask(0x40,false)==0); x86_msix_note_irq(0x40);
    CHECK(table_reads==rd && table_writes==wr && leases[0].received==1);
    reset(); a=allocated(0);
    *cfg(DEVICE,0x54)^=0x1000; x86_msix_request_t b=request(1);
    failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&b); CHECK(map_calls==1);
    reset(); a=allocated(0); registers[0x41]=stranger.info.uuid;
    b=allocated(1); CHECK(b.vector==0x42);
    reset(); reg_limit=0; a=allocated(0);
    CHECK(interrupt_setup(&owner,a.vector,0x1000,0)==-1); failed_unchanged(X86_PLATFORM_MSIX_ARM,&a);
    CHECK(control(X86_PLATFORM_MSIX_RELEASE,&a)==0 && unmap_calls==1);
    reset(); a=allocated(0); CHECK(interrupt_setup(&owner,a.vector,0x1000,0)==0);
    control_fault=1; failed_unchanged(X86_PLATFORM_MSIX_ARM,&a);
    CHECK(functions[0].quarantine && !(lease_flags(&leases[0])&X86_MSIX_ARMED));
    wr=table_writes; CHECK(x86_msix_irq_mask(a.vector,false)==0 && table_writes==wr);
    failed_unchanged(X86_PLATFORM_MSIX_RELEASE,&a);
    CHECK(!interrupt_registered(a.vector) && (lease_flags(&leases[0])&X86_MSIX_RETIRED));
    CHECK(functions[0].used && unmap_calls==0);
    CHECK(control(X86_PLATFORM_MSIX_STATUS,&a)==0 && (a.flags&X86_MSIX_RETIRED));
    reset(); a=allocated(0); register_and_arm(&a);
    control_fault=2; failed_unchanged(X86_PLATFORM_MSIX_RELEASE,&a);
    CHECK(functions[0].quarantine && functions[0].used && unmap_calls==0);
    wr=table_writes; rd=table_reads;
    x86_msix_note_irq(a.vector); CHECK(x86_msix_irq_mask(a.vector,false)==0);
    CHECK(table_writes==wr && table_reads==rd);
    CHECK(control(X86_PLATFORM_MSIX_STATUS,&a)==0 && a.received==1 && (a.flags&X86_MSIX_RETIRED));
    b=request(1); failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&b);
    reset(); bad_entry_read=true; bad_read_address=TABLE_PHYS+0x128;
    a=request(0); failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&a);
    CHECK(functions[0].quarantine && !lease_flags(&leases[0]) && unmap_calls==0);
    reset(); a=allocated(0); register_and_arm(&a);
    bad_entry_read=true; bad_read_address=TABLE_PHYS+0x12c;
    failed_unchanged(X86_PLATFORM_MSIX_MASK,&a); CHECK(functions[0].quarantine);
    reset(); *cfg(DEVICE,0x50)=0x11u|(63u<<16);
    for(unsigned i=0;i<64;++i) {
        a=request(i); CHECK(control(X86_PLATFORM_MSIX_ALLOC,&a)==0 && a.vector==0x40+i);
        CHECK(control(X86_PLATFORM_MSIX_RELEASE,&a)==0);
        rd=table_reads; wr=table_writes; x86_msix_note_irq(a.vector);
        CHECK(x86_msix_irq_mask(a.vector,false)==0 && table_reads==rd && table_writes==wr);
        CHECK(control(X86_PLATFORM_MSIX_STATUS,&a)==0 && a.received==1 && (a.flags&X86_MSIX_RETIRED));
    }
    a=request(0); failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&a); CHECK(unmap_calls==64);
    // Separate live functions use disjoint fixed windows; freeing one cannot overwrite the other.
    reset(); a=allocated(0); device(0x400,TABLE_PHYS+0x100000,4,0x120);
    b=request(0); b.devid=0x400; CHECK(control(X86_PLATFORM_MSIX_ALLOC,&b)==0);
    CHECK(functions[0].va==X86_MSIX_TABLE_VA && functions[1].va==X86_MSIX_TABLE_VA+65536);
    CHECK(control(X86_PLATFORM_MSIX_RELEASE,&a)==0);
    device(0x500,TABLE_PHYS+0x200000,4,0x120);
    a=request(0); a.devid=0x500; CHECK(control(X86_PLATFORM_MSIX_ALLOC,&a)==0);
    CHECK(functions[0].devid==0x500 && functions[1].devid==0x400);
    CHECK(table32(TABLE_PHYS+0x100000+0x128)==b.vector);
    reset(); a=allocated(0); device(0x400,TABLE_PHYS,4,0x120);
    b=request(0); b.devid=0x400; failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&b);
    CHECK(map_calls==1);
    reset();
    for(unsigned i=0;i<64;++i) { registers[0x40+i]=stranger.info.uuid; }
    a=request(0); failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&a); CHECK(map_calls==0);
    reset();
    for(unsigned i=0;i<64;++i) {
        uint16_t devid=(uint16_t)(DEVICE+i);
        if(i) device(devid,TABLE_PHYS+(uint64_t)i*65536,4,0x120);
        a=request(0); a.devid=devid;
        CHECK(control(X86_PLATFORM_MSIX_ALLOC,&a)==0 && a.vector==0x40+i);
        CHECK(functions[i].va==X86_MSIX_TABLE_VA+(uint64_t)i*65536);
    }
    CHECK(map_calls==64 && functions[63].used);
    interrupt_release_arch(&owner); CHECK(unmap_calls==64);
    for(unsigned i=0;i<64;++i) CHECK(!functions[i].used && (lease_flags(&leases[i])&X86_MSIX_RETIRED));
    reset(); control_fault=2;
    for(unsigned i=0;i<64;++i) {
        uint16_t devid=(uint16_t)(DEVICE+i);
        if(i) device(devid,TABLE_PHYS+(uint64_t)i*65536,4,0x120);
        a=request(0); a.devid=devid; failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&a);
        CHECK(functions[i].used && functions[i].quarantine);
    }
    device(0x500,TABLE_PHYS+64u*65536,4,0x120);
    a=request(0); a.devid=0x500; failed_unchanged(X86_PLATFORM_MSIX_ALLOC,&a);
    CHECK(map_calls==64 && unmap_calls==0 && !lease_flags(&leases[0]));
}
static void msi_fallback(void) {
    reset();
    config_new(0x600);
    *cfg(0x600,0)=0x12341af4u; *cfg(0x600,4)=1u<<20; *cfg(0x600,0x34)=0x40;
    *cfg(0x600,0x40)=0x05u|(0x80u<<16); /* 64-bit MSI, 1 vector, disabled */
    x86_msix_request_t a={.devid=0x600,.entry=0};
    CHECK(control(X86_PLATFORM_MSIX_ALLOC,&a)==0);
    CHECK(a.token==1 && a.vector==0x40 && a.count==1 &&
        a.flags==(X86_MSIX_ALLOCATED|X86_MSIX_MASKED) && map_calls==0);
    CHECK(*cfg(0x600,0x44)==(0xfee00000u|(7u<<12)));
    CHECK(*cfg(0x600,0x48)==0 && *cfg(0x600,0x4c)==a.vector);
    CHECK(((*cfg(0x600,0x40)>>16)&1u)==0);
    CHECK(interrupt_setup(current,a.vector,0x1000,0)==0);
    CHECK(control(X86_PLATFORM_MSIX_ARM,&a)==0 &&
        ((*cfg(0x600,0x40)>>16)&1u)==1u);
    CHECK(x86_msix_irq_mask(a.vector,true)==0 &&
        ((*cfg(0x600,0x40)>>16)&1u)==0u);
    CHECK(x86_msix_irq_mask(a.vector,false)==0 &&
        ((*cfg(0x600,0x40)>>16)&1u)==1u);
    x86_msix_note_irq(a.vector);
    CHECK(control(X86_PLATFORM_MSIX_STATUS,&a)==0 && a.received==1);
    CHECK(control(X86_PLATFORM_MSIX_RELEASE,&a)==0 &&
        ((*cfg(0x600,0x40)>>16)&1u)==0u);
    CHECK(unmap_calls==0 && !interrupt_registered(a.vector));
    /* MSI-X is preferred over MSI when both capabilities exist. */
    reset();
    config_new(0x601);
    *cfg(0x601,0)=0x12341af4u; *cfg(0x601,4)=1u<<20; *cfg(0x601,0x34)=0x40;
    *cfg(0x601,0x40)=0x11u|(0x50u<<8)|(0<<16); *cfg(0x601,0x54)=0;
    *cfg(0x601,0x50)=0x05u|(0x80u<<16); *cfg(0x601,0x10)=0x30000000; *cfg(0x601,0x14)=0;
    memory_new(0x30000000,4096,false);
    x86_msix_request_t b={.devid=0x601,.entry=0};
    CHECK(control(X86_PLATFORM_MSIX_ALLOC,&b)==0 && b.count==1 && map_calls==1);
    CHECK(control(X86_PLATFORM_MSIX_RELEASE,&b)==0);
}
int main(void) {
    basic(); identities(); discovery(); gate_denials(); failures_and_retirement();
    msi_fallback();
    for(unsigned i=0;i<memories_count;++i) free(memories[i].data);
    printf("MSI-X: %u checks passed; entire production TU, dependency/hardware mocks only\n",checks);
    puts("Table address/data and state tested; note_irq is an EOI counter, NOT evidence of device-triggered MSI-X.");
    return 0;
}
'''


def command(args, label, env=None):
    print(label, flush=True)
    result = subprocess.run(args, env=env, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if result.stdout:
        print(result.stdout, end="", flush=True)
    return result.returncode == 0


def main():
    if len(sys.argv) != 1:
        raise SystemExit("usage: test_msix_host.py (existing host/Orb toolchain only)")
    cc = shlex.split(os.environ.get("CC", "clang"))
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    env = os.environ.copy()
    env["ASAN_OPTIONS"] = "abort_on_error=1:detect_leaks=1:" + env.get("ASAN_OPTIONS", "")
    env["UBSAN_OPTIONS"] = "halt_on_error=1:print_stacktrace=1:" + env.get("UBSAN_OPTIONS", "")
    runner, parent = [], None
    if sys.platform == "darwin":
        if shutil.which("orb") is None:
            raise SystemExit("BLOCKED: existing Linux/Orb required; no installation/configuration changes")
        cc = ["orb", "cc"]
        runner = ["orb", "env", "ASAN_OPTIONS=" + env["ASAN_OPTIONS"],
                  "UBSAN_OPTIONS=" + env["UBSAN_OPTIONS"]]
        parent = str(BOARD / "kernel/scripts")
    directories = [BSP, BOARD / "include", REPO / "kernel/kernel/include",
                   ARCH / "common/include", REPO / "kernel/lib/include",
                   REPO / "kernel/dev/include", ARCH / "x64"]
    includes = [arg for directory in directories for arg in ("-I", str(directory))]
    success = True
    with tempfile.TemporaryDirectory(prefix=".tmp-msix-host-", dir=parent) as directory:
        root = Path(directory)
        harness = root / "test.c"
        harness.write_text(HARNESS.replace("__MSIX_SOURCE__", str(BSP / "msix.c")))
        for opt in ("-O0", "-O2"):
            binary = root / ("test" + opt[1:])
            flags = ["-std=gnu11", opt, "-g", "-Wall", "-Wextra", "-Werror",
                     "-fno-omit-frame-pointer", "-fsanitize=address,undefined",
                     "-fno-sanitize-recover=all", "-DKERNEL_SMP", "-DMAX_CORE_NUM=64"]
            built = command(cc + flags + includes + [str(harness), "-o", str(binary)],
                            "Build whole MSI-X TU host ASan+UBSan " + opt, env)
            success &= built
            if built:
                success &= command(runner + [str(binary)], "Run MSI-X host fixtures " + opt, env)
            real = ["-target", "x86_64-none-elf", "-std=gnu11", opt, "-ffreestanding",
                    "-fno-builtin", "-fno-stack-protector", "-mno-red-zone", "-mno-mmx",
                    "-mno-sse", "-mno-sse2", "-Wall", "-Wextra", "-Werror",
                    "-DKERNEL_SMP", "-DMAX_CORE_NUM=64"]
            success &= command(clang + real + includes + ["-c", str(BSP / "msix.c"),
                                "-o", str(root / ("msix" + opt[1:] + ".o"))],
                               "Compile unmodified production x86 TU / real headers " + opt, env)
    print("Host-only: no kernel link/boot, QEMU, real devices, or integration/configuration edits.")
    return 0 if success else 1


if __name__ == "__main__":
    raise SystemExit(main())
