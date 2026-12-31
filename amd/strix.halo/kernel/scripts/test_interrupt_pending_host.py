#!/usr/bin/env python3
"""Host-only regression of the complete production interrupt.c and watchdog.

No interrupt function is replaced. Real headers and queue.c are used; only
process/scheduler, heap backing and architecture boundaries are host adapters.
Strong hooks are linked from a separate TU, never substituted with macros.
"""
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

REPO = Path(__file__).resolve().parents[5]
KERNEL = REPO / "kernel/kernel"
ARCH = REPO / "kernel/platform/x86/arch/common/include"


def function(source, signature):
    """Copy an entire unmodified, top-level production function; fail closed."""
    if source.count(signature) != 1:
        raise RuntimeError("production function boundary changed: " + signature)
    first = source.index(signature)
    last = source.index("\n}\n", first) + 3
    return source[first:last] + "\n"


PREAMBLE = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ewokos_config.h>
#ifdef TEST_NO_FPU
#undef ARCH_FPU_STATE_SIZE
#endif
/* Use libc's memory/printing declarations, not incompatible kernel size/void
 * declarations. This changes no production body and mocks no memory operation. */
#define KSTRING_H
#define PRINTK_H
#include <kernel/proc.h>
#include <kernel/core.h>
#include <kernel/irq.h>
#include <kernel/schedule.h>
#include <kernel/system.h>

_Static_assert(SYS_INT_MAX == 64, "registration capacity must not change");
/* The pre-fix public layout, independent of the internal registration slots. */
typedef struct {
    ewokos_addr_t entry;
    uint32_t interrupt;
    ewokos_addr_t data;
    uint32_t state;
    ewokos_addr_t stack;
    uint32_t counter;
    uint8_t pending;
    uint8_t restore_pending;
    queue_t wait_queue;
    ipc_res_t saved_ipc_res;
    ipc_res_t ipc_res;
    saved_state_t saved_state;
} legacy_interrupt_t;
_Static_assert(sizeof(proc_interrupt_t) == sizeof(legacy_interrupt_t), "public ABI size");
#define ABI(f) _Static_assert(offsetof(proc_interrupt_t, f) == offsetof(legacy_interrupt_t, f), "public ABI " #f)
ABI(entry); ABI(interrupt); ABI(data); ABI(state); ABI(stack); ABI(counter);
ABI(pending); ABI(restore_pending); ABI(wait_queue); ABI(saved_ipc_res);
ABI(ipc_res); ABI(saved_state);

static unsigned checks, cases;
#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)
#define CASE() do { ++cases; } while (0)
#define TASKS 6
#define A 77u
#define B 11u
#define C 99u
#define OTHER 123u
#define ENTRY(q) ((ewokos_addr_t)(0x10000u + (q) * 16u))
#define DATA(q) ((ewokos_addr_t)(0x70000u + (q) * 32u))
static proc_t tasks[TASKS];
static proc_space_t spaces[TASKS];
static bool visible[TASKS];
static proc_t *current;
static uint32_t this_core;
static int32_t _current_proc[CPU_MAX_CORES];
core_t _cpu_cores[CPU_MAX_CORES];
static bool enabled[IRQ_RAW_TOP];
static unsigned enables[IRQ_RAW_TOP], disables[IRQ_RAW_TOP];
static bool stack_ok, active, quiesce, checking_rearm;
static int validation_result;
static unsigned stack_calls, saves, restores, switches, schedules, tracks, untracks;
static unsigned wakeups, resumes, fpu_saves, validations, releases, timeouts, ipis;
static uint32_t switched_core, timeout_irq, release_uuid;
static unsigned timeout_pending, live_allocs;
static long alloc_fail_after;
static struct { char kind; uint32_t irq; } events[8192];
static unsigned event_count;
static struct { uint32_t irq; ewokos_addr_t entry, data; } delivered[1024];
static unsigned delivery_count;
static void event(char kind, uint32_t irq) {
    CHECK(event_count < sizeof(events)/sizeof(events[0]));
    events[event_count].kind = kind; events[event_count++].irq = irq;
}
static void inject(context_t *ctx, proc_t *proc);
static void proc_resume_after_timeout(proc_t *proc);
int32_t test_setup_validate(proc_t *owner, uint32_t irq, ewokos_addr_t entry);
void test_release_hook(proc_t *owner);
void test_timeout_hook(proc_t *owner, uint32_t irq);
'''

SUPPORT = r'''
proc_t *proc_get(int32_t pid) {
    for (unsigned i=0; i<TASKS; ++i)
        if (visible[i] && tasks[i].info.pid == pid) return &tasks[i];
    return NULL;
}
proc_t *proc_get_by_uuid(uint32_t uuid) {
    for (unsigned i=0; i<TASKS; ++i)
        if (visible[i] && tasks[i].info.uuid == uuid) return &tasks[i];
    return NULL;
}
proc_t *proc_get_proc(proc_t *proc) {
    while (proc != NULL && proc->info.type != TASK_TYPE_PROC)
        proc = proc_get(proc->info.father_pid);
    return proc;
}
proc_t *get_current_proc(void) { return current; }
uint32_t get_core_id(void) { return this_core; }
bool proc_inject_stack_ready(proc_t *owner, ewokos_addr_t *stack) {
    ++stack_calls;
    CHECK(owner->info.type == TASK_TYPE_PROC);
    CHECK(stack == &owner->space->interrupt.stack);
    if (!stack_ok) return false;
    if (*stack == 0) *stack = 0x800000u;
    return true;
}
void *kmalloc(uint32_t bytes) {
    if (alloc_fail_after == 0) return NULL;
    if (alloc_fail_after > 0) --alloc_fail_after;
    void *p = malloc(bytes);
    if (p != NULL) ++live_allocs;
    return p;
}
void kfree(void *p) {
    if (p != NULL) { CHECK(live_allocs > 0); --live_allocs; free(p); }
}
void irq_disable_arch(uint32_t irq) {
    CHECK(irq > 0 && irq < IRQ_RAW_TOP);
    event('D', irq); enabled[irq] = false; ++disables[irq];
}
void irq_enable_arch(uint32_t irq) {
    CHECK(irq > 0 && irq < IRQ_RAW_TOP);
    event('E', irq); ++enables[irq];
    if (checking_rearm) {
        /* All owner flags must be gone BEFORE even the first unmask attempt. */
        for (unsigned i=0; i<SYS_INT_MAX; ++i)
            if (_interrupts[i].handler.uuid == (int32_t)tasks[0].info.uuid)
                CHECK(!_interrupts[i].pending);
        if (irq == timeout_irq) checking_rearm = false;
    }
    /* A board whose timeout hook revoked active refuses rearming its lines. */
    if (active || !interrupt_owned_by(&tasks[0], irq)) enabled[irq] = true;
}
void irq_enable_core_arch(uint32_t core, uint32_t irq) {
    CHECK(core < CPU_MAX_CORES);
    event('C', irq); irq_enable_arch(irq);
}
void proc_save_state(proc_t *p, saved_state_t *s, ipc_res_t *r) {
    ++saves; event('S', p->info.pid);
    s->state = p->info.state; s->sleep_counter = (uint32_t)p->sleep_counter;
    s->ipc_res_parked = 0; memset(r, 0, sizeof(*r));
}
void proc_restore_state(context_t *ctx, proc_t *p, saved_state_t *s, ipc_res_t *r) {
    ++restores; event('X', p->info.pid);
    CHECK(s->state != UNUSED);
    p->info.state = s->state; p->sleep_counter = s->sleep_counter;
    memcpy(ctx, &s->ctx, sizeof(*ctx));
    memset(s, 0, sizeof(*s)); memset(r, 0, sizeof(*r));
}
void proc_ready(proc_t *p) { event('R', p->info.pid); p->info.state = READY; }
void proc_track_interrupt_timeout(proc_t *p) {
    ++tracks; event('P', p->info.pid); p->interrupt_timeout_item.host = p;
}
void proc_untrack_interrupt_timeout(proc_t *p) {
    ++untracks; event('U', p->info.pid); p->interrupt_timeout_item.host = NULL;
}
#ifdef ARCH_FPU_STATE_SIZE
void arch_fpu_save(void *image) {
    ++fpu_saves; event('F', 0); CHECK(image == tasks[0].ctx.fpu);
    memset(image, 0x5a, ARCH_FPU_STATE_SIZE);
}
#endif
static void inject(context_t *ctx, proc_t *p) {
    proc_interrupt_t *intr = &p->space->interrupt;
    CHECK(intr->state == INTR_STATE_START);
    CHECK(p->info.type == TASK_TYPE_PROC);
    CHECK(intr->stack != 0);
    CHECK(delivery_count < sizeof(delivered)/sizeof(delivered[0]));
    delivered[delivery_count].irq = intr->interrupt;
    delivered[delivery_count].entry = intr->entry;
    delivered[delivery_count++].data = intr->data;
    memcpy(&intr->saved_state.ctx, &p->ctx, sizeof(p->ctx));
    intr->state = INTR_STATE_WORKING;
    p->ctx.gpr[0] = intr->interrupt; p->ctx.gpr[1] = intr->data;
    p->ctx.pc = p->ctx.lr = intr->entry;
    p->ctx.sp = intr->stack + 0x1000;
    p->info.state = RUNNING;
    current = p; _current_proc[p->info.core] = p->info.pid;
    memcpy(ctx, &p->ctx, sizeof(*ctx));
}
void proc_switch_multi_core(context_t *ctx, proc_t *to, uint32_t core) {
    ++switches; switched_core = core; event('N', core);
    CHECK(to->info.type == TASK_TYPE_PROC);
    if (to->info.core != core) return; /* remote wake does not migrate/load it */
    inject(ctx, to);
}
int32_t schedule(context_t *ctx) { (void)ctx; ++schedules; event('Q', 0); return 0; }
void proc_block(context_t *ctx, proc_t *p) { (void)ctx; p->info.state = BLOCK; }
void proc_wakeup_by(proc_t *p, ewokos_addr_t token) {
    CHECK(token == PROC_WAKE_FORCE); ++wakeups; event('W', p->info.pid); p->info.state = READY;
}
static void proc_resume_after_timeout(proc_t *p) {
    ++resumes;
    if (p->info.state == BLOCK || p->info.state == WAIT || p->info.state == SLEEPING)
        proc_wakeup_by(p, PROC_WAKE_FORCE);
}
void ipi_send(uint32_t core) { ++ipis; CHECK(core != this_core); event('I', core); }
/* Exec's non-interrupt process helpers are boundaries, not mocked interrupts. */
void proc_ipc_res_snapshot_clear(ipc_res_t *r) { memset(r, 0, sizeof(*r)); }
void proc_ipc_clear(proc_t *p) { (void)p; }
void proc_ipc_wakeup_all(proc_t *p) { (void)p; }
'''

TESTS = r'''
static unsigned pending_count(proc_t *owner) {
    unsigned count = 0;
    for (unsigned i=0; i<SYS_INT_MAX; ++i)
        if (_interrupts[i].pending && _interrupts[i].handler.uuid == (int32_t)owner->info.uuid) ++count;
    return count;
}
int32_t test_setup_validate(proc_t *owner, uint32_t irq, ewokos_addr_t entry) {
    ++validations; event('V', irq);
    CHECK(owner != NULL && owner->info.type == TASK_TYPE_PROC && owner->space != NULL);
    CHECK(irq > 0 && irq < IRQ_RAW_TOP); (void)entry;
    return validation_result;
}
void test_release_hook(proc_t *owner) {
    ++releases; event('L', owner->info.uuid); release_uuid = owner->info.uuid;
    for (unsigned i=0; i<SYS_INT_MAX; ++i)
        CHECK(_interrupts[i].handler.uuid != (int32_t)owner->info.uuid);
}
void test_timeout_hook(proc_t *owner, uint32_t irq) {
    ++timeouts; event('T', irq); timeout_irq = irq;
    timeout_pending = owner == NULL ? 0 : pending_count(owner);
    checking_rearm = owner == &tasks[0];
    if (quiesce) active = false;
}
static void reset(void) {
    CHECK(live_allocs == 0);
    memset(tasks, 0, sizeof(tasks)); memset(spaces, 0, sizeof(spaces));
    memset(_current_proc, -1, sizeof(_current_proc)); memset(_cpu_cores, 0, sizeof(_cpu_cores));
    for (unsigned i=0; i<TASKS; ++i) {
        visible[i] = true; tasks[i].space = &spaces[i];
        tasks[i].info.uuid = 101u+i; tasks[i].info.pid = (int32_t)i+1;
        tasks[i].info.type = TASK_TYPE_PROC; tasks[i].info.state = READY;
        tasks[i].ctx.pc = 0x123456u+i; tasks[i].ctx.gpr[3] = 0xabcdefu+i;
    }
    tasks[2].info.type = TASK_TYPE_THREAD; tasks[2].info.father_pid = tasks[0].info.pid;
    tasks[2].space = tasks[0].space;
    for (unsigned i=0; i<CPU_MAX_CORES; ++i) _cpu_cores[i].actived = 1;
    memset(enabled, 0, sizeof(enabled)); memset(enables, 0, sizeof(enables));
    memset(disables, 0, sizeof(disables));
    stack_ok = true; active = true; quiesce = checking_rearm = false; validation_result = 0;
    alloc_fail_after = -1;
    stack_calls = saves = restores = switches = schedules = tracks = untracks = 0;
    wakeups = resumes = fpu_saves = validations = releases = timeouts = ipis = 0;
    switched_core = timeout_irq = release_uuid = timeout_pending = 0;
    event_count = delivery_count = 0; current = &tasks[1]; this_core = 0;
    interrupt_init();
}
static void reg(proc_t *p, uint32_t irq) {
    CHECK(interrupt_setup(p, irq, ENTRY(irq), DATA(irq)) == 0);
    CHECK(interrupt_owned_by(proc_get_proc(p), irq)); CHECK(enabled[irq]);
}
static context_t frame(void) { context_t ctx; memset(&ctx, 0xa7, sizeof(ctx)); return ctx; }
static void expect_delivery(unsigned index, uint32_t irq, ewokos_addr_t entry, ewokos_addr_t data) {
    CHECK(index < delivery_count);
    CHECK(delivered[index].irq == irq && delivered[index].entry == entry && delivered[index].data == data);
    CHECK(tasks[0].space->interrupt.interrupt == irq);
    CHECK(tasks[0].ctx.gpr[0] == irq && tasks[0].ctx.gpr[1] == data && tasks[0].ctx.pc == entry);
}
static unsigned find_event(char kind, uint32_t irq, unsigned begin) {
    for (unsigned i=begin; i<event_count; ++i)
        if (events[i].kind == kind && events[i].irq == irq) return i;
    CHECK(false); return 0;
}
static void test_ab_identity(void) {
    CASE(); reset(); reg(&tasks[0], A); reg(&tasks[0], B);
    context_t ctx = frame(); CHECK(interrupt_send(&ctx, A) == 0);
    context_t busy = ctx; unsigned before = switches;
    CHECK(interrupt_send(&ctx, B) == 0);
    CHECK(memcmp(&ctx, &busy, sizeof(ctx)) == 0 && switches == before);
    CHECK(!enabled[A] && !enabled[B] && pending_count(&tasks[0]) == 1);
    /* The compatibility byte cannot select or suppress the pending identity. */
    spaces[0].interrupt.pending = 0;
    unsigned mark = event_count; interrupt_end(&ctx);
    expect_delivery(1, B, ENTRY(B), DATA(B));
    CHECK(enabled[A] && !enabled[B] && pending_count(&tasks[0]) == 0);
    CHECK(find_event('X', tasks[0].info.pid, mark) < find_event('E', A, mark));
    CHECK(find_event('E', A, mark) < find_event('N', 0, mark));
#ifdef ARCH_FPU_STATE_SIZE
    CHECK(fpu_saves == 1);
    for (unsigned i=0; i<ARCH_FPU_STATE_SIZE; ++i) CHECK(spaces[0].interrupt.saved_state.ctx.fpu[i] == 0x5a);
#else
    CHECK(fpu_saves == 0);
#endif
    interrupt_end(&ctx);
    CHECK(enabled[B] && schedules == 1 && restores == 2 && tracks == 2 && untracks == 2);
    CHECK(spaces[0].interrupt.state == INTR_STATE_IDLE && spaces[0].interrupt.entry == 0);
    CHECK(spaces[0].interrupt.interrupt == 0 && spaces[0].interrupt.data == 0);
    CHECK(ctx.pc == 0x123456 && ctx.gpr[3] == 0xabcdef);
}
static void test_coalesce_round_robin(void) {
    CASE(); reset(); reg(&tasks[0], A); reg(&tasks[0], B); reg(&tasks[0], C);
    CHECK(_interrupts[0].irq == A && _interrupts[1].irq == B && _interrupts[2].irq == C);
    context_t ctx = frame(); CHECK(interrupt_send(&ctx, A) == 0);
    for (unsigned i=0; i<9; ++i) {
        CHECK(interrupt_send(&ctx, A) == 0); CHECK(interrupt_send(&ctx, C) == 0);
        CHECK(interrupt_send(&ctx, B) == 0);
    }
    CHECK(pending_count(&tasks[0]) == 3);
    interrupt_end(&ctx); expect_delivery(1, B, ENTRY(B), DATA(B));
    CHECK(pending_count(&tasks[0]) == 2 && enabled[A] && !enabled[B] && !enabled[C]);
    interrupt_end(&ctx); expect_delivery(2, C, ENTRY(C), DATA(C));
    CHECK(pending_count(&tasks[0]) == 1 && enabled[B] && !enabled[C]);
    interrupt_end(&ctx); expect_delivery(3, A, ENTRY(A), DATA(A));
    CHECK(pending_count(&tasks[0]) == 0 && enabled[C]);
    interrupt_end(&ctx); CHECK(delivery_count == 4 && schedules == 1);
    /* A flood of A never skips B just because A has an earlier slot. */
    for (unsigned i=0; i<100; ++i) {
        CHECK(interrupt_send(&ctx, A) == 0);
        for (unsigned n=0; n<5; ++n) CHECK(interrupt_send(&ctx, A) == 0);
        CHECK(interrupt_send(&ctx, B) == 0);
        unsigned at = delivery_count; interrupt_end(&ctx);
        expect_delivery(at, B, ENTRY(B), DATA(B));
        interrupt_end(&ctx); expect_delivery(at+1, A, ENTRY(A), DATA(A));
        unsigned e = enables[A]; CHECK(interrupt_send(&ctx, A) == 0);
        interrupt_end(&ctx); expect_delivery(at+2, A, ENTRY(A), DATA(A));
        CHECK(!enabled[A] && enables[A] == e); /* same current stays masked */
        interrupt_end(&ctx);
    }
}
static void test_soft_and_other_owner(void) {
    CASE(); reset(); reg(&tasks[0], A); reg(&tasks[0], B); reg(&tasks[3], OTHER);
    context_t ctx = frame();
    CHECK(interrupt_soft_send(&ctx, tasks[2].info.pid, 0xf0000, 0xbeef) == 0);
    CHECK(spaces[0].interrupt.interrupt == IRQ_SOFT);
    context_t saved = ctx;
    CHECK(interrupt_soft_send(&ctx, tasks[0].info.pid, 0xf1234, 8) == -1);
    CHECK(memcmp(&ctx, &saved, sizeof(ctx)) == 0);
    for (unsigned i=0; i<3; ++i) CHECK(interrupt_send(&ctx, B) == 0);
    CHECK(spaces[0].interrupt.entry == 0xf0000 && spaces[0].interrupt.data == 0xbeef);
    tasks[3].space->interrupt.state = INTR_STATE_START;
    CHECK(interrupt_send(&ctx, OTHER) == 0);
    interrupt_end(&ctx); expect_delivery(1, B, ENTRY(B), DATA(B));
    CHECK(pending_count(&tasks[3]) == 1 && !enabled[OTHER]);
    interrupt_end(&ctx); CHECK(delivery_count == 2 && pending_count(&tasks[3]) == 1);
    CHECK(interrupt_send(&ctx, IRQ_SOFT) == -1);
    saved = ctx;
    CHECK(interrupt_soft_send(&ctx, 9999, 1, 1) == -1);
    CHECK(interrupt_soft_send(&ctx, tasks[0].info.pid, 0, 1) == -1);
    CHECK(memcmp(&ctx, &saved, sizeof(ctx)) == 0);
}
static void test_nested_remote(void) {
    CASE(); reset(); tasks[0].info.core = 2; tasks[0].info.state = RUNNING;
    reg(&tasks[2], A); reg(&tasks[0], B);
    CHECK(!interrupt_owned_by(&tasks[2], A));
    CHECK(!interrupt_owned_by(&tasks[1], A) && !interrupt_owned_by(NULL, A));
    CHECK(!interrupt_owned_by(&tasks[0], 0) && !interrupt_owned_by(&tasks[0], IRQ_SOFT));
    context_t ctx = frame(), saved = ctx, owner_scene = tasks[0].ctx;
    CHECK(interrupt_send(&ctx, A) == 0);
    CHECK(switches == 1 && switched_core == 0 && tasks[0].info.core == 2);
    CHECK(memcmp(&ctx, &saved, sizeof(ctx)) == 0);
    CHECK(memcmp(&tasks[0].ctx, &owner_scene, sizeof(owner_scene)) == 0);
    CHECK(spaces[0].interrupt.state == INTR_STATE_START);
    CHECK(interrupt_send(&ctx, B) == 0 && switches == 1);
    CHECK(tasks[0].info.core == 2 && memcmp(&ctx, &saved, sizeof(ctx)) == 0);
    this_core = 2; inject(&ctx, &tasks[0]);
    /* A nested IPC parks the owner, but a hardware arrival only latches. */
    tasks[0].info.state = BLOCK;
    saved_state_t scene = spaces[0].interrupt.saved_state; saved = ctx;
    CHECK(interrupt_send(&ctx, B) == 0);
    CHECK(switches == 1 && saves == 1 && tasks[0].info.state == BLOCK);
    CHECK(memcmp(&scene, &spaces[0].interrupt.saved_state, sizeof(scene)) == 0);
    CHECK(memcmp(&ctx, &saved, sizeof(ctx)) == 0);
    interrupt_end(&ctx); expect_delivery(1, B, ENTRY(B), DATA(B));
    CHECK(switched_core == 2 && tasks[0].info.core == 2);
    interrupt_end(&ctx); CHECK(ctx.pc == owner_scene.pc);
}
static void test_unregister_repoint_release_exec(void) {
    CASE(); reset(); reg(&tasks[0], A); reg(&tasks[0], B);
    context_t ctx = frame(); CHECK(interrupt_send(&ctx, A) == 0);
    CHECK(interrupt_send(&ctx, B) == 0);
    CHECK(interrupt_setup(&tasks[0], B, 0, 0) == 0);
    CHECK(!interrupt_registered(B) && pending_count(&tasks[0]) == 0 && !enabled[B]);
    CHECK(interrupt_setup(&tasks[2], B, 0xdead, 0xbead) == 0);
    interrupt_end(&ctx); CHECK(delivery_count == 1 && schedules == 1);
    CHECK(interrupt_send(&ctx, B) == 0); expect_delivery(1, B, 0xdead, 0xbead);
    CHECK(interrupt_send(&ctx, B) == 0);
    CHECK(interrupt_setup(&tasks[0], B, 0xfa01, 0xda01) == 0);
    CHECK(pending_count(&tasks[0]) == 0);
    interrupt_end(&ctx); CHECK(delivery_count == 2);
    CHECK(interrupt_send(&ctx, B) == 0); expect_delivery(2, B, 0xfa01, 0xda01);
    CHECK(interrupt_send(&ctx, A) == 0);
    CHECK(interrupt_setup(&tasks[0], B, 0, 0) == 0);
    unsigned e = enables[B]; interrupt_end(&ctx);
    expect_delivery(3, A, ENTRY(A), DATA(A)); CHECK(enables[B] == e && !enabled[B]);
    interrupt_end(&ctx);

    reset(); reg(&tasks[2], A); reg(&tasks[0], B); reg(&tasks[3], OTHER);
    ctx = frame(); CHECK(interrupt_send(&ctx, A) == 0); CHECK(interrupt_send(&ctx, B) == 0);
    interrupt_release(&tasks[2]); /* a thread uuid does not own its proc's lines */
    CHECK(interrupt_owned_by(&tasks[0], A) && pending_count(&tasks[0]) == 1);
    unsigned mark = event_count; uint32_t uuid = tasks[0].info.uuid;
    proc_exec_reset_handlers(&tasks[0]); /* exact production exec reset */
    CHECK(!interrupt_registered(A) && !interrupt_registered(B));
    CHECK(!enabled[A] && !enabled[B] && interrupt_owned_by(&tasks[3], OTHER));
    CHECK(pending_count(&tasks[0]) == 0 && spaces[0].interrupt.state == INTR_STATE_IDLE);
    CHECK(spaces[0].interrupt.entry == 0 && spaces[0].interrupt.saved_state.state == 0);
#ifndef TEST_WEAK_DEFAULT
    CHECK(release_uuid == uuid);
    CHECK(find_event('D', A, mark) < find_event('L', uuid, mark));
    CHECK(find_event('D', B, mark) < find_event('L', uuid, mark));
#else
    (void)mark; (void)uuid;
#endif
    ++tasks[0].info.uuid; reg(&tasks[0], A); reg(&tasks[0], B);
    CHECK(interrupt_send(&ctx, A) == 0); unsigned n = delivery_count;
    interrupt_end(&ctx); CHECK(delivery_count == n && pending_count(&tasks[0]) == 0);
    tasks[0].info.state = ZOMBIE; interrupt_release(&tasks[0]);
    CHECK(!interrupt_registered(A) && !interrupt_registered(B));
    CHECK(interrupt_registered(OTHER));
    interrupt_release(NULL);
}
static void test_registration_failures(void) {
    CASE(); reset();
    CHECK(interrupt_setup(NULL, A, ENTRY(A), DATA(A)) == -1);
    CHECK(interrupt_setup(&tasks[0], 0, 1, 1) == -1);
    CHECK(interrupt_setup(&tasks[0], IRQ_RAW_TOP, 1, 1) == -1);
    CHECK(interrupt_setup(&tasks[0], IRQ_SOFT, 1, 1) == -1);
    proc_space_t *space = tasks[0].space; tasks[0].space = NULL;
    CHECK(interrupt_setup(&tasks[0], A, 1, 1) == -1); tasks[0].space = space;
    CHECK(validations == 0 && stack_calls == 0 && event_count == 0);
    CHECK(interrupt_setup(&tasks[0], A, 0, 0) == -1);
    CHECK(validations == 0 && event_count == 0);
    reg(&tasks[0], A);
    unsigned v = validations, ev = event_count, st = stack_calls;
    interrupt_item_t snapshot[SYS_INT_MAX]; memcpy(snapshot, _interrupts, sizeof(snapshot));
    CHECK(interrupt_setup(&tasks[1], A, 1, 1) == -1);
    CHECK(interrupt_setup(&tasks[1], A, 0, 0) == -1);
    CHECK(validations == v && event_count == ev && stack_calls == st);
    CHECK(memcmp(snapshot, _interrupts, sizeof(snapshot)) == 0);
#ifndef TEST_WEAK_DEFAULT
    validation_result = -7;
    ewokos_addr_t stack = spaces[1].interrupt.stack;
    CHECK(interrupt_setup(&tasks[1], B, 1, 1) == -1);
    CHECK(spaces[1].interrupt.stack == stack && stack_calls == st && !enabled[B]);
    CHECK(memcmp(snapshot, _interrupts, sizeof(snapshot)) == 0);
    context_t ctx = frame(); CHECK(interrupt_send(&ctx, A) == 0);
    CHECK(interrupt_send(&ctx, A) == 0); memcpy(snapshot, _interrupts, sizeof(snapshot));
    CHECK(interrupt_setup(&tasks[0], A, 0, 0) == -1);
    CHECK(interrupt_setup(&tasks[0], A, 2, 3) == -1);
    CHECK(memcmp(snapshot, _interrupts, sizeof(snapshot)) == 0 && !enabled[A]);
#endif
    reset(); stack_ok = false;
    memcpy(snapshot, _interrupts, sizeof(snapshot));
    CHECK(interrupt_setup(&tasks[0], A, 1, 1) == -1);
    CHECK(spaces[0].interrupt.stack == 0 && memcmp(snapshot, _interrupts, sizeof(snapshot)) == 0);
    CHECK(!enabled[A] && enables[A] == 0 && disables[A] == 0);

    reset(); reg(&tasks[0], A); context_t ctx2 = frame();
    CHECK(interrupt_send(&ctx2, A) == 0 && interrupt_send(&ctx2, A) == 0);
    stack_ok = false; memcpy(snapshot, _interrupts, sizeof(snapshot));
    CHECK(interrupt_setup(&tasks[0], A, 1, 2) == -1);
    CHECK(memcmp(snapshot, _interrupts, sizeof(snapshot)) == 0 && !enabled[A]);
    interrupt_end(&ctx2); expect_delivery(1, A, ENTRY(A), DATA(A));

    reset(); for (uint32_t i=1; i<=SYS_INT_MAX; ++i) reg(&tasks[0], i);
    st = stack_calls; ev = event_count; memcpy(snapshot, _interrupts, sizeof(snapshot));
    CHECK(interrupt_setup(&tasks[1], A, 1, 1) == -1);
    CHECK(stack_calls == st && spaces[1].interrupt.stack == 0);
    CHECK(memcmp(snapshot, _interrupts, sizeof(snapshot)) == 0);
    for (unsigned i=ev; i<event_count; ++i) CHECK(events[i].kind == 'V');
    /* A dead owner's slot is not masked/dropped until stack preparation works. */
    spaces[0].interrupt.state = INTR_STATE_START;
    ctx2 = frame(); CHECK(interrupt_send(&ctx2, 1) == 0);
    visible[0] = false; stack_ok = false; ev = event_count;
    memcpy(snapshot, _interrupts, sizeof(snapshot));
    CHECK(interrupt_setup(&tasks[1], A, 1, 1) == -1);
    CHECK(memcmp(snapshot, _interrupts, sizeof(snapshot)) == 0);
    for (unsigned i=ev; i<event_count; ++i) CHECK(events[i].kind == 'V');
    stack_ok = true; CHECK(interrupt_setup(&tasks[1], A, 1, 1) == 0);
    CHECK(_interrupts[0].irq == A && !_interrupts[0].pending && !enabled[1]);
    CHECK(interrupt_owned_by(&tasks[1], A));
}
static void test_invalid_end_and_dead_send(void) {
    CASE(); reset(); reg(&tasks[0], A); reg(&tasks[0], B);
    context_t ctx = frame(); CHECK(interrupt_send(&ctx, A) == 0); CHECK(interrupt_send(&ctx, B) == 0);
    interrupt_item_t snapshot[SYS_INT_MAX]; memcpy(snapshot, _interrupts, sizeof(snapshot));
    unsigned n = delivery_count, s = saves, r = restores;
    current = &tasks[2]; interrupt_end(&ctx);
    CHECK(ctx.gpr[0] == (ewokos_addr_t)-1 && memcmp(snapshot, _interrupts, sizeof(snapshot)) == 0);
    current = NULL; interrupt_end(&ctx); CHECK(schedules == 1);
    current = &tasks[0];
    for (uint32_t state=INTR_STATE_IDLE; state<=INTR_STATE_START; ++state) {
        spaces[0].interrupt.state = state; interrupt_end(&ctx);
        CHECK(ctx.gpr[0] == (ewokos_addr_t)-1 && memcmp(snapshot, _interrupts, sizeof(snapshot)) == 0);
    }
    spaces[0].interrupt.restore_pending = 1; interrupt_end(&ctx); CHECK(schedules == 2);
    spaces[0].interrupt.restore_pending = 0;
    tasks[0].space = NULL; interrupt_end(&ctx); tasks[0].space = &spaces[0];
    CHECK(delivery_count == n && saves == s && restores == r && pending_count(&tasks[0]) == 1);
    spaces[0].interrupt.state = INTR_STATE_WORKING; interrupt_end(&ctx);
    expect_delivery(1, B, ENTRY(B), DATA(B)); interrupt_end(&ctx);
    n = delivery_count; interrupt_end(&ctx); CHECK(delivery_count == n);

    reset(); reg(&tasks[0], A); tasks[0].info.state = ZOMBIE;
    ctx = frame(); context_t copy = ctx; CHECK(interrupt_send(&ctx, A) == -1);
    CHECK(!enabled[A] && interrupt_registered(A) && memcmp(&ctx, &copy, sizeof(ctx)) == 0);
    visible[0] = false; CHECK(interrupt_send(&ctx, A) == -1); CHECK(!interrupt_registered(A));
    CHECK(interrupt_send(&ctx, 0) == -1 && interrupt_send(&ctx, B) == -1);
    reset(); reg(&tasks[0], A); stack_ok = false;
    ctx = frame(); copy = ctx; CHECK(interrupt_send(&ctx, A) == -1);
    CHECK(interrupt_registered(A) && !enabled[A] && switches == 0 && saves == 0);
    CHECK(memcmp(&ctx, &copy, sizeof(ctx)) == 0);
}
static void test_watchdog_and_abort(void) {
    CASE(); reset(); reg(&tasks[0], A); reg(&tasks[0], B); reg(&tasks[0], C); reg(&tasks[3], OTHER);
    context_t ctx = frame(); CHECK(interrupt_send(&ctx, A) == 0);
    CHECK(interrupt_send(&ctx, B) == 0 && interrupt_send(&ctx, C) == 0);
    spaces[3].interrupt.state = INTR_STATE_START; CHECK(interrupt_send(&ctx, OTHER) == 0);
    spaces[0].interrupt.counter = 999;
    unsigned mark = event_count; proc_interrupt_timeout(&tasks[0]);
    CHECK(pending_count(&tasks[0]) == 0 && spaces[0].interrupt.pending == 0);
    CHECK(spaces[0].interrupt.state == INTR_STATE_IDLE && spaces[0].interrupt.counter == 0);
    CHECK(spaces[0].interrupt.restore_pending == 1 && tasks[0].ctx.pc == 0x123456);
    CHECK(spaces[0].interrupt.entry == 0 && spaces[0].interrupt.interrupt == 0);
    CHECK(enabled[A] && enabled[B] && enabled[C] && !enabled[OTHER]);
    CHECK(pending_count(&tasks[3]) == 1 && restores == 1 && resumes == 1);
#ifndef TEST_WEAK_DEFAULT
    CHECK(timeouts == 1 && timeout_irq == A && timeout_pending == 2);
    unsigned t = find_event('T', A, mark);
    CHECK(t < find_event('E', B, mark) && t < find_event('E', C, mark));
    CHECK(find_event('E', B, mark) < find_event('E', A, mark));
    CHECK(find_event('E', C, mark) < find_event('E', A, mark));
#else
    (void)mark;
#endif
    CHECK(interrupt_send(&ctx, A) == 0); unsigned n = delivery_count;
    interrupt_end(&ctx); CHECK(delivery_count == n); /* no stale B/C replay */
#ifndef TEST_WEAK_DEFAULT
    reset(); reg(&tasks[0], A); reg(&tasks[0], B);
    ctx = frame(); CHECK(interrupt_send(&ctx, A) == 0 && interrupt_send(&ctx, B) == 0);
    quiesce = true; proc_interrupt_timeout(&tasks[0]);
    CHECK(!active && !enabled[A] && !enabled[B]);
    CHECK(interrupt_owned_by(&tasks[0], A) && interrupt_owned_by(&tasks[0], B));
    CHECK(timeouts == 1 && pending_count(&tasks[0]) == 0);
    CHECK(enables[A] == 2 && enables[B] == 2); /* attempted unmask, board refused */
    interrupt_release(&tasks[0]); CHECK(releases == 1 && !interrupt_registered(A));
#endif
    /* Direct abort preserves current masking; timeout's existing tail owns it. */
    reset(); reg(&tasks[0], A); reg(&tasks[0], B); ctx = frame();
    CHECK(interrupt_send(&ctx, A) == 0 && interrupt_send(&ctx, B) == 0);
    interrupt_abort_pending(&tasks[0], A);
    CHECK(!enabled[A] && enabled[B] && pending_count(&tasks[0]) == 0);
    unsigned e = enables[A]; CHECK(interrupt_setup(&tasks[0], A, 0, 0) == 0);
    proc_interrupt_timeout(&tasks[0]); CHECK(enables[A] == e && !enabled[A]);

    /* START timeout keeps the owner's scene, WORKING off-cpu does not discard. */
    reset(); tasks[0].info.core = 2; tasks[0].info.state = RUNNING;
    reg(&tasks[0], A); reg(&tasks[0], B); ctx = frame();
    context_t original = tasks[0].ctx; CHECK(interrupt_send(&ctx, A) == 0);
    CHECK(interrupt_send(&ctx, B) == 0); proc_interrupt_timeout(&tasks[0]);
    CHECK(memcmp(&tasks[0].ctx, &original, sizeof(original)) == 0);
    CHECK(spaces[0].interrupt.restore_pending == 0 && ipis == 0 && tasks[0].info.core == 2);
    CHECK(enabled[A] && enabled[B] && pending_count(&tasks[0]) == 0);
    CHECK(interrupt_send(&ctx, A) == 0); this_core = 2; inject(&ctx, &tasks[0]);
    _current_proc[2] = -1; this_core = 0; proc_interrupt_timeout(&tasks[0]);
    CHECK(spaces[0].interrupt.restore_pending == 0 && ipis == 0 && tasks[0].ctx.pc == original.pc);
    CHECK(interrupt_send(&ctx, A) == 0); this_core = 2; inject(&ctx, &tasks[0]);
    this_core = 0; proc_interrupt_timeout(&tasks[0]);
    CHECK(spaces[0].interrupt.restore_pending == 1 && ipis == 1 && _cpu_cores[2].need_resched == 1);

    reset(); reg(&tasks[0], A); ctx = frame(); CHECK(interrupt_send(&ctx, A) == 0);
    tasks[0].info.state = ZOMBIE; proc_interrupt_timeout(&tasks[0]);
    CHECK(restores == 0 && resumes == 0 && spaces[0].interrupt.restore_pending == 0);
    CHECK(spaces[0].interrupt.pending == 0);
    proc_interrupt_timeout(NULL); tasks[0].space = NULL; proc_interrupt_timeout(&tasks[0]);
}
static void test_wait_queue(void) {
    CASE(); reset(); reg(&tasks[0], A); reg(&tasks[0], B);
    context_t ctx = frame(); CHECK(interrupt_send(&ctx, A) == 0 && interrupt_send(&ctx, B) == 0);
    CHECK(proc_interrupt_wait(&ctx, &tasks[0], &tasks[1]) == 0);
    CHECK(tasks[1].info.state == BLOCK && spaces[0].interrupt.wait_queue.num == 1);
    unsigned w = wakeups; interrupt_end(&ctx);
    CHECK(wakeups == w && spaces[0].interrupt.wait_queue.num == 1);
    interrupt_end(&ctx); CHECK(wakeups == w+1 && tasks[1].info.state == READY && live_allocs == 0);
    CHECK(proc_interrupt_wait(&ctx, &tasks[0], &tasks[1]) == 1 && live_allocs == 0);
    alloc_fail_after = 0; CHECK(proc_interrupt_wait(&ctx, &tasks[0], &tasks[1]) == -1);
    alloc_fail_after = 1; CHECK(proc_interrupt_wait(&ctx, &tasks[0], &tasks[1]) == -1);
    CHECK(live_allocs == 0 && spaces[0].interrupt.wait_queue.num == 0);
    alloc_fail_after = -1; CHECK(interrupt_send(&ctx, A) == 0);
    CHECK(proc_interrupt_wait(&ctx, &tasks[0], &tasks[1]) == 0);
    ++tasks[1].info.uuid; w = wakeups; interrupt_end(&ctx);
    CHECK(wakeups == w && live_allocs == 0); /* stale waiter identity is ignored */
    CHECK(interrupt_send(&ctx, A) == 0);
    CHECK(proc_interrupt_wait(&ctx, &tasks[0], &tasks[1]) == 0);
    CHECK(proc_interrupt_wait(&ctx, &tasks[0], &tasks[3]) == 0);
    proc_exec_reset_handlers(&tasks[0]); CHECK(live_allocs == 0 && spaces[0].interrupt.wait_queue.num == 0);
    CHECK(tasks[1].info.state == READY && tasks[3].info.state == READY);
    CHECK(proc_interrupt_wait(&ctx, NULL, &tasks[1]) == -1);
    CHECK(proc_interrupt_wait(&ctx, &tasks[0], NULL) == -1);
}
int main(void) {
#ifdef TEST_WEAK_DEFAULT
    CHECK(interrupt_setup_arch(NULL, 0, 0) == 0);
    interrupt_release_arch(NULL); interrupt_timeout_arch(NULL, 0);
#endif
    test_ab_identity(); test_coalesce_round_robin(); test_soft_and_other_owner();
    test_nested_remote(); test_unregister_repoint_release_exec(); test_registration_failures();
    test_invalid_end_and_dead_send(); test_watchdog_and_abort(); test_wait_queue();
    CHECK(live_allocs == 0);
#ifdef TEST_WEAK_DEFAULT
    CHECK(validations == 0 && releases == 0 && timeouts == 0);
    const char *hooks = "real weak defaults";
#else
    const char *hooks = "separately linked strong overrides";
#endif
#ifdef ARCH_FPU_STATE_SIZE
    const char *fpu = "FPU";
#else
    const char *fpu = "no FPU";
#endif
    printf("PASS: %u cases, %u checks; %s; %s\n", cases, checks, hooks, fpu);
    return 0;
}
'''

HOOKS = r'''
#include <kernel/interrupt.h>
int32_t test_setup_validate(struct st_proc *, uint32_t, ewokos_addr_t);
void test_release_hook(struct st_proc *);
void test_timeout_hook(struct st_proc *, uint32_t);
int32_t interrupt_setup_arch(struct st_proc *owner, uint32_t irq, ewokos_addr_t entry) {
    return test_setup_validate(owner, irq, entry);
}
void interrupt_release_arch(struct st_proc *owner) { test_release_hook(owner); }
void interrupt_timeout_arch(struct st_proc *owner, uint32_t irq) { test_timeout_hook(owner, irq); }
'''


def run(argv, env):
    result = subprocess.run(argv, env=env, text=True, capture_output=True)
    if result.stdout:
        print(result.stdout, end="", flush=True)
    if result.stderr:
        print(result.stderr, end="", file=sys.stderr, flush=True)
    if result.returncode:
        print("FAIL command: " + shlex.join(argv), file=sys.stderr, flush=True)
    return result.returncode == 0


def main():
    if len(sys.argv) != 1:
        raise SystemExit("usage: test_interrupt_pending_host.py (host only, no installations)")
    source = (KERNEL / "src/proc.c").read_text()
    watchdog = function(source, "static void proc_interrupt_timeout(proc_t* proc) {")
    call = "    interrupt_abort_pending(proc, interrupt);"
    if watchdog.count(call) != 1 or watchdog.index(call) >= watchdog.index("    if(interrupt_registered(interrupt))"):
        raise RuntimeError("watchdog must call the real abort helper exactly once before current unmask")
    exec_reset = function(source, "static void proc_exec_reset_handlers(proc_t* proc) {")
    load = function(source, "int32_t proc_load_image(proc_t *proc, const char* cmd, int32_t shm_id, const exec_img_t* img) {")
    if load.index("    proc_exec_reset_handlers(proc);") >= load.index("    proc->info.uuid = ++_proc_uuid;"):
        raise RuntimeError("exec must release registrations while the old owner uuid is still valid")
    frame_live = function(source, "static inline bool proc_frame_live(proc_t* proc) {")
    cc = shlex.split(os.environ.get("CC", "clang"))
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    env = os.environ.copy()
    env["ASAN_OPTIONS"] = "abort_on_error=1:" + env.get("ASAN_OPTIONS", "")
    env["UBSAN_OPTIONS"] = "halt_on_error=1:print_stacktrace=1:" + env.get("UBSAN_OPTIONS", "")
    include_dirs = [KERNEL / "include", ARCH, REPO / "kernel/lib/include", REPO / "kernel/dev/include"]
    includes = [arg for path in include_dirs for arg in ("-I", str(path))]
    success = True
    # All generated sources/binaries live outside the repository and disappear.
    with tempfile.TemporaryDirectory(prefix="ewok-interrupt-host-") as directory:
        root = Path(directory)
        production = '#include "' + str(KERNEL / "src/interrupt.c") + '"\n'
        queue = '#include "' + str(REPO / "kernel/lib/src/queue.c") + '"\n'
        test = root / "test.c"
        test.write_text(PREAMBLE + production + SUPPORT + queue + frame_live + watchdog + exec_reset + TESTS)
        hook_file = root / "hooks.c"
        hook_file.write_text(HOOKS)
        print("Exact complete interrupt.c; exact watchdog/frame-live/exec-reset bodies; unchanged public ABI", flush=True)
        for opt in ("-O0", "-O2"):
            for no_fpu in (False, True):
                for weak in (False, True):
                    name = opt[1:] + ("-nofpu" if no_fpu else "-fpu") + ("-weak" if weak else "-override")
                    binary = root / name
                    flags = ["-std=gnu11", opt, "-g", "-Wall", "-Wextra", "-Werror",
                             "-fno-omit-frame-pointer", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                             "-DKERNEL_SMP", "-DMAX_CORE_NUM=8"]
                    if no_fpu:
                        flags += ["-DTEST_NO_FPU"]
                    if weak:
                        flags += ["-DTEST_WEAK_DEFAULT"]
                    sources = [str(test)] + ([] if weak else [str(hook_file)])
                    print("Build/run " + name + " ASan + UBSan", flush=True)
                    built = run(cc + flags + includes + sources + ["-o", str(binary)], env)
                    success &= built
                    if built:
                        success &= run([str(binary)], env)
            # Compile the original standalone TU without host declaration guards,
            # using actual architecture headers, weak definitions and FPU branches.
            for arch, target in (("x86", "x86_64-none-elf"), ("aarch64", "aarch64-none-elf")):
                arch_include = REPO / ("kernel/platform/" + arch + "/arch/common/include")
                dirs = [KERNEL / "include", arch_include, REPO / "kernel/lib/include", REPO / "kernel/dev/include"]
                raw_includes = [arg for path in dirs for arg in ("-I", str(path))]
                flags = ["-target", target, "-std=gnu11", opt, "-ffreestanding", "-fno-builtin",
                         "-fno-stack-protector", "-Wall", "-Wextra", "-Werror", "-DKERNEL_SMP", "-DMAX_CORE_NUM=8"]
                print("Compile original standalone interrupt.c " + arch + " " + opt, flush=True)
                success &= run(clang + flags + raw_includes + ["-c", str(KERNEL / "src/interrupt.c"),
                               "-o", str(root / (arch + opt[1:] + ".o"))], env)
    print("Host-only regression " + ("PASS" if success else "FAIL") + "; no device, VM, config or commit operations.", flush=True)
    return 0 if success else 1


if __name__ == "__main__":
    raise SystemExit(main())
