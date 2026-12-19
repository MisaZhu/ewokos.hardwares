#!/usr/bin/env python3
import os
from pathlib import Path
import subprocess
import tempfile

BOARD = Path(__file__).resolve().parents[2]
REPO = BOARD.parents[2]

def function(source, anchor):
    start = source.index(anchor)
    opening = source.index("{", start)
    depth, end = 1, opening + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end] + "\n"

common = (REPO / "kernel/platform/x86/arch/common/src/irq.c").read_text()
board = (BOARD / "kernel/bsp/irq.c").read_text()
platform = (BOARD / "kernel/bsp/platform_ctl.c").read_text()
svc = (REPO / "kernel/kernel/src/svc.c").read_text()
production = function(common, "void handle_trap(")
for name in ("static int irq_to_line(", "void irq_enable_arch(", "void irq_disable_arch(", "void irq_eoi_arch("):
    production += function(board, name)
production += function(platform, "bool platform_user_mem_window_ok(")
production += function(svc, "static ewokos_addr_t sys_mem_map(")
production += function(svc, "static int32_t sys_mem_unmap(")

harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <x86_smp.h>
#include <interrupt.h>
typedef uintptr_t ewokos_addr_t;
typedef struct { uint64_t trap_no,err_code,lr,pc,cr2,gpr[4]; } context_t;
typedef struct { void *vm; } space_t;
typedef struct { space_t *space; } proc_t;
static space_t space;
static proc_t proc = {&space};
#define PAGE_SIZE 4096u
#define ALIGN_DOWN(x,a) ((x)&~((__typeof__(x))(a)-1))
#define ALIGN_UP(x,a) ALIGN_DOWN((x)+(a)-1,a)
#define KERNEL_BASE ((uintptr_t)0x400000000ULL)
#define KMALLOC_END ((uintptr_t)0x480000000ULL)
#define AP_RW_RW 0
#define PTE_ATTR_DEV 1
#define CAP_W 1
#define CAP_ROOT 2
#define PIC_MASTER_OFFSET 0x20
#define PIC_SLAVE_OFFSET 0x28
#define PIC1_CMD 0x20
#define PIC2_CMD 0xa0
#define PIC_EOI 0x20
#define LAPIC_EOI_REG 0xb0
static uint8_t _pic_mask_master, _pic_mask_slave;
static int x86_ioapic_active;
static unsigned irq_calls,svc_calls,tlb_calls,panics,faults,undefined;
static unsigned masks,unmasks,lapic_eoi,pic_eoi,noted,mapped,unmapped,flushes;
static unsigned cap_calls;
static uint32_t last_irq, last_pages;
static uintptr_t last_start;
static int allowed=1, root_access=1, map_failure;
static void irq_handler(context_t *ctx) { assert(ctx); irq_calls++; }
static void svc_handler(int n,uintptr_t a,uintptr_t b,uintptr_t c,context_t *ctx) {
    (void)n;(void)a;(void)b;(void)c;assert(ctx);svc_calls++;
}
void x86_tlb_shootdown_ack(void) { tlb_calls++; }
static void data_abort_handler(context_t *ctx,uintptr_t p,uint32_t e) {
    (void)p;(void)e;assert(ctx);faults++;
}
static void prefetch_abort_handler(context_t *ctx,uint32_t e) { (void)e;assert(ctx);faults++; }
static void undef_abort_handler(context_t *ctx,uint32_t e) { (void)e;assert(ctx);undefined++; }
static void trap_panic(uint64_t v,context_t *ctx) { (void)v;assert(ctx);panics++; }
static int x86_msix_irq_mask(uint32_t irq,bool mask) {
    if (irq < X86_VECTOR_MSI_BASE || irq >= X86_VECTOR_MSI_TOP) return -1;
    last_irq=irq; if(mask)masks++; else unmasks++; return 0;
}
static void x86_msix_note_irq(uint32_t irq) { noted++;last_irq=irq; }
static void x86_lapic_write(uint32_t reg,uint32_t value) {
    assert(reg==LAPIC_EOI_REG && value==0);lapic_eoi++;
}
static void outb(uint16_t p,uint8_t v) {
    assert((p==PIC1_CMD || p==PIC2_CMD) && v==PIC_EOI);pic_eoi++;
}
static void pic_update_mask(void) { }
static void x86_ioapic_mask_isa(uint32_t line,int mask) { (void)mask;assert(line<16); }
static proc_t *get_current_proc(void) { return &proc; }
static proc_t *proc_get_proc(proc_t *p) { assert(p==&proc);return p; }
static bool proc_cap_check_frame(proc_t *p,uintptr_t phy,uint32_t size,uint32_t rights) {
    (void)phy;assert(p==&proc && size && rights==CAP_W);cap_calls++;return allowed;
}
static bool proc_cap_has(proc_t *p,uint32_t type,uint32_t rights) {
    assert(p==&proc && type==CAP_ROOT && rights==0);cap_calls++;return root_access;
}
static int32_t arch_user_page_access(void *vm,uintptr_t v) { (void)v;assert(vm==space.vm);return 2; }
static uintptr_t resolve_phy_address(void *vm,uintptr_t v) { assert(vm==space.vm);return v; }
static int32_t map_pages_size(void *vm,uintptr_t v,uintptr_t phy,uint32_t size,uint32_t perm,uint32_t attr) {
    (void)phy;(void)size;(void)perm;(void)attr;assert(vm==space.vm);mapped++;last_start=v;return map_failure;
}
static void unmap_pages(void *vm,uintptr_t v,uint32_t pages) {
    assert(vm==space.vm);unmapped++;last_start=v;last_pages=pages;
}
static void flush_tlb(void) { flushes++; }
static void flush_tlb_range(uintptr_t v,uint32_t pages) { (void)v;(void)pages;flushes++; }
#include "production.c"
static void reset(void) {
    mapped=unmapped=flushes=cap_calls=0;allowed=root_access=1;map_failure=0;
}
int main(void) {
    context_t ctx={.pc=0x1234};
    for(unsigned v=0;v<256;v++) {
        unsigned old_irq=irq_calls,old_svc=svc_calls,old_tlb=tlb_calls,old_panic=panics;
        handle_trap(v,7,&ctx);
        assert(ctx.trap_no==v && ctx.err_code==7 && ctx.lr==ctx.pc);
        bool raw=(v>=0x20 && v<0x30)||(v>=0x40 && v<0x80)||v==0xf0;
        assert(irq_calls-old_irq==raw);
        assert(svc_calls-old_svc==(v==0x80));
        assert(tlb_calls-old_tlb==(v==0xf1));
        bool handled=raw||v==0x80||v==0xf1||v==0xff||v==2||v==14||v==13||v==6||v==3||v==1;
        assert(panics-old_panic==!handled);
    }
    for(unsigned v=0x40;v<0x80;v++) {
        irq_disable_arch(v);irq_enable_arch(v);irq_eoi_arch(v);assert(last_irq==v);
    }
    assert(masks==64 && unmasks==64 && noted==64 && lapic_eoi==64 && !pic_eoi);
    irq_eoi_arch(X86_VECTOR_IPI);assert(lapic_eoi==65 && noted==64);
    irq_eoi_arch(X86_VECTOR_SPURIOUS);assert(lapic_eoi==65 && !pic_eoi);
    x86_ioapic_active=1;irq_eoi_arch(0x20);assert(lapic_eoi==66 && noted==64);
    x86_ioapic_active=0;irq_eoi_arch(0x28);assert(pic_eoi==2);

    const uintptr_t windows[][2]={{0x803B000000ULL,0x803B080000ULL},{0x803C000000ULL,0x803C400000ULL}};
    for(unsigned i=0;i<2;i++) {
        uintptr_t start=windows[i][0],end=windows[i][1];
        for(uintptr_t v=start;v<end;v+=PAGE_SIZE) {
            reset();assert(sys_mem_map(v,0x100000,PAGE_SIZE,PTE_ATTR_DEV)==0 && !mapped && !cap_calls);
            assert(sys_mem_unmap(v,PAGE_SIZE)==-1 && !unmapped && !cap_calls);
        }
        reset();assert(sys_mem_map(start-PAGE_SIZE,0x100000,PAGE_SIZE,PTE_ATTR_DEV)==start-PAGE_SIZE);
        assert(mapped==1);assert(sys_mem_unmap(start-PAGE_SIZE,PAGE_SIZE)==0 && unmapped==1);
        reset();assert(sys_mem_map(start-PAGE_SIZE,0x100001,1,PTE_ATTR_DEV)==0 && !mapped);
        reset();assert(sys_mem_map(end,0x100000,PAGE_SIZE,PTE_ATTR_DEV)==end && mapped==1);
        reset();assert(sys_mem_unmap(start-1,2)==-1 && !unmapped);
        reset();root_access=1;assert(sys_mem_unmap(start,PAGE_SIZE)==-1 && !cap_calls);
    }
    reset();assert(sys_mem_map(0x52000000,0x123400000,PAGE_SIZE,PTE_ATTR_DEV)==0x52000000 && mapped==1);
    assert(sys_mem_unmap(0x52000000,PAGE_SIZE)==0 && unmapped==1);
    reset();allowed=0;assert(sys_mem_map(0x52000000,0x100000,4096,1)==0 && !mapped);
    reset();assert(sys_mem_map(0x52000000,0x100000,UINT32_MAX,1)==0 && !mapped);
    assert(sys_mem_map(0x52000000,UINTPTR_MAX,4096,1)==0 && !mapped);
    assert(sys_mem_map(UINTPTR_MAX,0x100000,4096,1)==0 && !mapped);
    assert(sys_mem_unmap(UINTPTR_MAX,4096)==-1 && !unmapped);
    assert(sys_mem_map(KERNEL_BASE,0x100000,4096,1)==0 && !mapped);
    puts("PASS: original trap/EOI/mask, syscall/TLB/spurious isolation, internal MSI-X windows and full mapped-page footprint (host only)");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="strix-msix-irq-host-") as directory:
    root=Path(directory)
    (root/"production.c").write_text(production)
    (root/"test.c").write_text(harness)
    for opt in ("-O0","-O2"):
        binary=root/("test"+opt)
        subprocess.run([os.environ.get("CC","clang"),"-std=gnu11",opt,"-g","-Wall","-Wextra","-Werror",
                        "-fsanitize=address,undefined","-I",str(root),
                        "-I",str(REPO/"kernel/platform/x86/arch/common/include"),
                        "-I",str(REPO/"kernel/kernel/include"),str(root/"test.c"),"-o",str(binary)],check=True)
        subprocess.run([str(binary)],check=True,timeout=30)
