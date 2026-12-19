#!/usr/bin/env python3
"""Compile complete production kprintf.c; run bounded RAM-log host checks only."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

REPO = Path(__file__).resolve().parents[5]
LIB = REPO / "kernel/lib"
SOURCE = LIB / "src/kprintf.c"

MOCKS = {
    "dev/uart.h": "#include <stdint.h>\nvoid uart_write(const char *, uint32_t);\n",
    "kernel/system.h": "#include <stdint.h>\nuint32_t __int_off(void);\nvoid __int_on(uint32_t);\n",
    "kernel/kernel.h": "",
    "kernel/core.h": "#include <stdint.h>\nvoid mcore_lock(int32_t *);\nvoid mcore_unlock(int32_t *);\nuint32_t get_core_id(void);\n",
}

HARNESS = r'''
#include <assert.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define printf kmsg_printf
#include "kprintf.h"
#undef printf
#define snprintf kmsg_snprintf
#include "vprintf.h"
#undef snprintf

static _Thread_local uint32_t core_id, irq_enabled = 1, irq_depth;
static _Thread_local unsigned lock_depth, lock_calls, copy_calls;
static _Thread_local int abort_pending;
static _Thread_local char *snapshot;
static _Thread_local uint32_t snapshot_cap, snapshot_size;
static int32_t *last_spin;
static char transcript[4 * 1024 * 1024];
static uint32_t transcript_size, uart_calls, last_uart_len;
static const char *expected_uart;
static uint32_t expected_uart_len;
static int sink_enabled = 1, uart_hook;
static char reference[KOUT_LOG_CAPACITY];
static uint32_t reference_size;

uint32_t get_core_id(void) { return core_id; }
uint32_t __int_off(void) {
    uint32_t old = irq_enabled;
    irq_enabled = 0;
    ++irq_depth;
    return old;
}
void __int_on(uint32_t old) {
    assert(!irq_enabled && irq_depth);
    --irq_depth;
    irq_enabled = old;
}
void mcore_lock(int32_t *v) {
    assert(!irq_enabled && !lock_depth);
    while(__atomic_exchange_n(v, 1, __ATOMIC_ACQUIRE))
        sched_yield();
    last_spin = v;
    lock_depth = 1;
    ++lock_calls;
}
void mcore_unlock(int32_t *v) {
    assert(!irq_enabled);
    if(snapshot) {
        /* Compare under the production lock, not against a later UART state.
         * This checks even the partial oldest line at a wrapped ring start. */
        uint32_t n = transcript_size < KOUT_LOG_CAPACITY ? transcript_size : KOUT_LOG_CAPACITY;
        if(n > snapshot_cap) n = snapshot_cap;
        assert(!memcmp(snapshot, transcript + transcript_size - n, n));
        assert((unsigned char)snapshot[n] == 0xa5);
        snapshot_size = n;
    }
    assert(lock_depth == 1 || abort_pending);
    lock_depth = 0;
    abort_pending = 0;
    __atomic_store_n(v, 0, __ATOMIC_RELEASE);
}
void *kmsg_memcpy(void *dst, const void *src, uint32_t n) {
    assert(!irq_enabled);
#ifdef KERNEL_SMP
    assert(lock_depth == 1);
#endif
    ++copy_calls;
    return memcpy(dst, src, n);
}
void *kmsg_memset(void *dst, int32_t c, uint32_t n) { return memset(dst, c, n); }
uint32_t kmsg_strlen(const char *s) { return s ? (uint32_t)strlen(s) : 0; }

#ifdef CONTROLLED_FORMATTER
static pthread_mutex_t format_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t format_cond = PTHREAD_COND_INITIALIZER;
static int format_stage;
static void stage_set(int stage) {
    assert(!pthread_mutex_lock(&format_mutex));
    format_stage = stage;
    assert(!pthread_cond_broadcast(&format_cond));
    assert(!pthread_mutex_unlock(&format_mutex));
}
static void stage_wait(int stage) {
    assert(!pthread_mutex_lock(&format_mutex));
    while(format_stage < stage)
        assert(!pthread_cond_wait(&format_cond, &format_mutex));
    assert(!pthread_mutex_unlock(&format_mutex));
}
static void (*active_printf)(const char *, ...) = kmsg_printf;
#endif

void uart_write(const char *s, uint32_t n) {
    assert(!irq_enabled && irq_depth);
#ifdef KERNEL_SMP
    assert(lock_depth == 1);
#endif
    ++uart_calls;
    last_uart_len = n;
    if(expected_uart) {
        assert(s == expected_uart && n == expected_uart_len);
    }
    if(sink_enabled) {
        assert(transcript_size + n <= sizeof(transcript));
        memcpy(transcript + transcript_size, s, n / 2);
        sched_yield(); /* Expose an unlocked write or a shared format buffer. */
        memcpy(transcript + transcript_size + n / 2, s + n / 2, n - n / 2);
        transcript_size += n;
    }
    if(uart_hook) {
        int hook = uart_hook;
        uart_hook = 0;
        char data[32];
        unsigned locks = lock_calls;
        assert(kout_log_read(data, 5) == 5 && !memcmp(data, "outer", 5));
        kmsg_printf("<inner>");
        assert(kout_log_read(data, 12) == 12 && !memcmp(data, "outer<inner>", 12));
        assert(!irq_enabled && irq_depth == 1 && lock_calls == locks);
        if(hook == 2) {
#ifdef KERNEL_SMP
            ++core_id;
            kout_abort_release(); /* A non-owner must not release the lock. */
            --core_id;
            assert(__atomic_load_n(last_spin, __ATOMIC_RELAXED) == 1);
#endif
            kout_abort_release();
#ifdef KERNEL_SMP
            assert(__atomic_load_n(last_spin, __ATOMIC_RELAXED) == 0);
            lock_depth = 0;
            abort_pending = 1; /* Preserve the original outer unlock behavior. */
#endif
        }
    }
#ifdef CONTROLLED_FORMATTER
    if(n == 5 && !memcmp(s, "RIGHT", 5)) stage_set(2);
#endif
}

#ifndef CONTROLLED_FORMATTER
static void remember(const char *s, uint32_t n) {
    if(n >= KOUT_LOG_CAPACITY) {
        memcpy(reference, s + n - KOUT_LOG_CAPACITY, KOUT_LOG_CAPACITY);
        reference_size = KOUT_LOG_CAPACITY;
    } else {
        uint32_t keep = reference_size;
        if(keep > KOUT_LOG_CAPACITY - n) keep = KOUT_LOG_CAPACITY - n;
        memmove(reference, reference + reference_size - keep, keep);
        memcpy(reference + keep, s, n);
        reference_size = keep + n;
    }
}
static void check_read(uint32_t capacity) {
    char data[KOUT_LOG_CAPACITY + 16];
    memset(data, 0xa5, sizeof(data));
    uint32_t n = reference_size < capacity ? reference_size : capacity;
    copy_calls = 0;
    unsigned locks = lock_calls;
    uint32_t old_irq = irq_enabled;
    assert(kout_log_read(data, capacity) == n);
    assert(!memcmp(data, reference + reference_size - n, n));
    for(uint32_t i = n; i < sizeof(data); ++i) assert((unsigned char)data[i] == 0xa5);
    assert(copy_calls <= 2 && irq_enabled == old_irq && !irq_depth);
#ifdef KERNEL_SMP
    assert(lock_calls == locks + (capacity != 0));
#else
    assert(lock_calls == locks);
#endif
}
static void write_raw(const char *s, uint32_t n) {
    expected_uart = s;
    expected_uart_len = n;
    copy_calls = 0;
    unsigned calls = uart_calls;
    uint32_t old_irq = irq_enabled;
    kout(s, n);
    assert(uart_calls == calls + 1 && copy_calls <= 2);
    assert(irq_enabled == old_irq && !irq_depth && !lock_depth);
    expected_uart = NULL;
    remember(s, n);
    check_read(KOUT_LOG_CAPACITY + 8);
    check_read(17);
    check_read(KOUT_LOG_CAPACITY); /* Reads must neither consume nor advance. */
}
static void sequential(void) {
    assert(KOUT_LOG_CAPACITY == 64u * 1024u);
    check_read(0);
    check_read(7);
    unsigned locks = lock_calls;
    assert(!kout_log_read(NULL, KOUT_LOG_CAPACITY));
    kout(NULL, 9);
    kout("", 0);
    assert(!uart_calls && locks == lock_calls);
    const char raw[] = {'a', 0, 'b', (char)0xff, '\n'};
    write_raw(raw, sizeof(raw));
    check_read(2);
    check_read(1);
    check_read(0);
    locks = lock_calls;
    assert(!kout_log_read(NULL, 1));
    assert(!kout_log_read((char *)(uintptr_t)1, 0));
    assert(lock_calls == locks);
    char *large = malloc(3 * KOUT_LOG_CAPACITY + 257);
    assert(large);
    for(uint32_t i = 0; i < 3 * KOUT_LOG_CAPACITY + 257; ++i)
        large[i] = (char)((i * 17 + i / 251) & 255);
    write_raw(large, KOUT_LOG_CAPACITY); /* Exact-cap write from nonzero head. */
    write_raw(large, KOUT_LOG_CAPACITY + 1);
    write_raw(large, 3 * KOUT_LOG_CAPACITY + 257);
    for(unsigned i = 0; i < 20; ++i) write_raw(large + i, 7919);
    sink_enabled = 0;
    uint32_t old_uart_bytes = transcript_size;
    write_raw(raw, sizeof(raw));
    assert(transcript_size == old_uart_bytes); /* UART stub deliberately drops bytes. */
    sink_enabled = 1;
    free(large);

    kout_str("str"); remember("str", 3);
    const char *fmt_expected = "fmt:-7/0000002a/4294967297/size/%";
    kmsg_printf("fmt:%d/%08x/%llu/%s/%%", -7, 42u, 4294967297ull, "size");
    remember(fmt_expected, (uint32_t)strlen(fmt_expected));
    check_read(KOUT_LOG_CAPACITY);
    kmsg_printf("A%cB", 0); remember("A", 1);
    assert(last_uart_len == 1); /* Preserve strlen truncation at formatted NUL. */
    unsigned calls = uart_calls;
    kmsg_printf("%cignored", 0);
    kmsg_printf("");
    assert(uart_calls == calls);
    check_read(KOUT_LOG_CAPACITY);
    char long_string[4097];
    memset(long_string, 'z', sizeof(long_string) - 1);
    long_string[sizeof(long_string) - 1] = 0;
    kmsg_printf("%s", long_string);
    assert(last_uart_len == 2047);
    remember(long_string, 2047);
    check_read(KOUT_LOG_CAPACITY);
    for(int hook = 1; hook <= 2; ++hook) {
        uart_hook = hook;
        kout("outer", 5);
        remember("outer<inner>", 12);
        assert(irq_enabled && !irq_depth && !lock_depth);
        check_read(KOUT_LOG_CAPACITY);
    }
    kout_abort_release(); /* Also harmless when there is no owner. */
    core_id = 1;
    write_raw("after-abort", 11);
    core_id = 0;
    irq_enabled = 0;
    write_raw("irq-off", 7);
    assert(!irq_enabled && !irq_depth);
    irq_enabled = 1;
}

#ifdef KERNEL_SMP
#define THREADS 32
#define ROW 96
#define WRITES 128
static pthread_mutex_t start_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t start_cond = PTHREAD_COND_INITIALIZER;
static unsigned ready;
static int go;
static void make_row(char *s, unsigned core, unsigned seq) {
    memset(s, 'A' + core % 26, ROW);
    s[0] = '['; s[1] = '0' + core / 10; s[2] = '0' + core % 10; s[3] = ':';
    for(unsigned i = 0, div = 1000; i < 4; ++i, div /= 10) s[4+i] = '0' + seq / div % 10;
    s[8] = ']'; s[ROW-1] = '\n'; s[ROW] = 0;
}
static void *writer(void *arg) {
    core_id = (uint32_t)(uintptr_t)arg;
    assert(!pthread_mutex_lock(&start_mutex));
    ++ready;
    assert(!pthread_cond_broadcast(&start_cond));
    while(!go) assert(!pthread_cond_wait(&start_cond, &start_mutex));
    assert(!pthread_mutex_unlock(&start_mutex));
    char row[ROW+1], data[KOUT_LOG_CAPACITY+1];
    for(unsigned i = 0; i < WRITES; ++i) {
        make_row(row, core_id, i);
        kmsg_printf("%s", row);
        if(i % 8 == 0) {
            snapshot_cap = i % 16 ? 2049 : KOUT_LOG_CAPACITY;
            memset(data, 0xa5, sizeof(data));
            snapshot = data;
            copy_calls = 0;
            uint32_t n = kout_log_read(data, snapshot_cap);
            assert(n == snapshot_size);
            assert(copy_calls <= 2);
            snapshot = NULL;
        }
        assert(irq_enabled && !irq_depth && !lock_depth);
    }
    return NULL;
}
static void concurrent(void) {
    transcript_size = 0;
    /* Replace earlier binary/disabled-sink history before snapshot comparison. */
    char seed[ROW+1];
    make_row(seed, 0, 9999);
    for(unsigned i = 0; i < KOUT_LOG_CAPACITY / ROW + 1; ++i) kout(seed, ROW);
    uint32_t base = transcript_size;
    pthread_t threads[THREADS];
    for(uintptr_t i = 0; i < THREADS; ++i) assert(!pthread_create(&threads[i], NULL, writer, (void *)i));
    assert(!pthread_mutex_lock(&start_mutex));
    while(ready != THREADS) assert(!pthread_cond_wait(&start_cond, &start_mutex));
    go = 1;
    assert(!pthread_cond_broadcast(&start_cond));
    assert(!pthread_mutex_unlock(&start_mutex));
    for(unsigned i = 0; i < THREADS; ++i) assert(!pthread_join(threads[i], NULL));
    assert(transcript_size == base + THREADS * WRITES * ROW);
    unsigned next[THREADS] = {0};
    for(uint32_t pos = base; pos < transcript_size; pos += ROW) {
        char *s = transcript + pos, expected[ROW+1];
        assert(s[1] >= '0' && s[1] <= '3' && s[2] >= '0' && s[2] <= '9');
        unsigned id = (s[1]-'0') * 10 + s[2]-'0';
        assert(id < THREADS && next[id] < WRITES);
        make_row(expected, id, next[id]++);
        assert(!memcmp(s, expected, ROW)); /* Whole calls, order and uniqueness. */
    }
    for(unsigned i = 0; i < THREADS; ++i) assert(next[i] == WRITES);
    memcpy(reference, transcript + transcript_size - KOUT_LOG_CAPACITY, KOUT_LOG_CAPACITY);
    reference_size = KOUT_LOG_CAPACITY;
    check_read(KOUT_LOG_CAPACITY);
    check_read(97);
}
#endif
#else
/* Historical negative control only: the tested kmsg_printf remains the complete
 * unmodified production TU. These old 2047-byte global-buffer semantics make
 * both schedules fail deterministically, without relying on a data race. */
static uint32_t legacy_len;
static char legacy_buf[2049];
static void legacy_outc(char c, void *p) {
    (void)p;
    if(legacy_len + 1 >= 2048) return;
    legacy_buf[legacy_len++] = c;
    legacy_buf[legacy_len] = 0;
}
static void legacy_printf(const char *format, ...) {
    va_list ap;
    va_start(ap, format);
    legacy_len = 0;
    memset(legacy_buf, 0, sizeof(legacy_buf));
    v_printf(legacy_outc, NULL, format, ap);
    kout(legacy_buf, (uint32_t)strlen(legacy_buf));
    va_end(ap);
}
static void emit(outc_func_t outc, void *p, const char *s) {
    while(*s) outc(*s++, p);
}
void v_printf(outc_func_t outc, void *p, const char *format, va_list ap) {
    (void)ap;
    if(!strcmp(format, "OUTER")) {
        emit(outc, p, "OU");
        active_printf("INNER");
        emit(outc, p, "TER");
    } else if(!strcmp(format, "LEFT")) {
        emit(outc, p, "LE");
        stage_set(1);
        stage_wait(2); /* RIGHT has completed its full UART call. */
        emit(outc, p, "FT");
    } else {
        if(!strcmp(format, "RIGHT")) stage_wait(1);
        emit(outc, p, format);
    }
}
#ifdef KERNEL_SMP
static void *format_thread(void *arg) {
    core_id = (uint32_t)(uintptr_t)arg;
    if(core_id) stage_wait(1); /* Start even the legacy reset after LEFT's prefix. */
    active_printf(core_id ? "RIGHT" : "LEFT");
    return NULL;
}
#endif
static void controlled(void) {
    for(int old = 0; old <= 1; ++old) {
        active_printf = old ? legacy_printf : kmsg_printf;
        transcript_size = 0;
        active_printf("OUTER");
        const char *expected = old ? "INNERINNERTER" : "INNEROUTER";
        assert(transcript_size == strlen(expected) && !memcmp(transcript, expected, transcript_size));
        char data[32];
        assert(kout_log_read(data, transcript_size) == transcript_size);
        assert(!memcmp(data, expected, transcript_size));
#ifdef KERNEL_SMP
        transcript_size = 0;
        format_stage = 0;
        pthread_t left, right;
        assert(!pthread_create(&left, NULL, format_thread, (void *)(uintptr_t)0));
        assert(!pthread_create(&right, NULL, format_thread, (void *)(uintptr_t)1));
        assert(!pthread_join(left, NULL) && !pthread_join(right, NULL));
        expected = old ? "RIGHTRIGHTFT" : "RIGHTLEFT";
        assert(transcript_size == strlen(expected) && !memcmp(transcript, expected, transcript_size));
        assert(kout_log_read(data, transcript_size) == transcript_size);
        assert(!memcmp(data, expected, transcript_size));
#endif
    }
}
#endif

int main(void) {
#ifdef CONTROLLED_FORMATTER
    controlled();
    puts("PASS controlled formatter: private buffers; historical global-buffer corruption reproduced");
#else
    sequential();
#ifdef KERNEL_SMP
    concurrent();
    puts("PASS real formatter: RAM ring/IRQ/nesting/abort + 32 concurrent writers and 512 coherent snapshots");
#else
    puts("PASS real formatter: RAM ring/IRQ/nesting/abort (non-SMP, serial execution only)");
#endif
#endif
    return 0;
}
'''


def checked(command, **kwargs):
    subprocess.run(command, check=True, timeout=90, **kwargs)


def run():
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    resource = Path(subprocess.check_output(clang + ["-print-resource-dir"], text=True).strip())
    warnings = ["-Wall", "-Wextra", "-Werror", "-Wno-unused-variable"]
    # Keep real kernel declarations while avoiding host libc symbol/ABI clashes.
    renames = ["-Dprintf=kmsg_printf", "-Dsnprintf=kmsg_snprintf", "-Dmemcpy=kmsg_memcpy",
               "-Dmemset=kmsg_memset", "-Dstrlen=kmsg_strlen"]
    env = dict(os.environ, ASAN_OPTIONS="abort_on_error=1",
               UBSAN_OPTIONS="halt_on_error=1:print_stacktrace=1")
    with tempfile.TemporaryDirectory(prefix="strix-kmsg-host-") as directory:
        root = Path(directory)
        for name, text in MOCKS.items():
            path = root / "include" / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text)
        harness = root / "test.c"
        harness.write_text(HARNESS)
        for opt in ("-O0", "-O2"):
            for smp in (False, True):
                mode = ["-DKERNEL_SMP"] if smp else []
                label = opt + ("-smp" if smp else "-non-smp")
                for arch, target in (("x86", "x86_64-none-elf"), ("aarch64", "aarch64-none-elf")):
                    includes = [LIB / "include", REPO / "kernel/kernel/include", REPO / "kernel/dev/include",
                                REPO / f"kernel/platform/{arch}/arch/common/include"]
                    command = clang + ["--target=" + target, "-std=gnu11", opt, "-ffreestanding", "-fno-builtin",
                                       "-nostdinc", "-fno-stack-protector"] + warnings + mode
                    if arch == "x86": command += ["-mno-red-zone", "-mno-sse", "-mno-sse2", "-mcmodel=large"]
                    command += ["-isystem", str(resource / "include")]
                    for include in includes: command += ["-I", str(include)]
                    checked(command + ["-c", str(SOURCE), "-o", str(root / (arch + label + ".o"))])
                    print(f"PASS real-header freestanding {target} {label}", flush=True)
                flags = clang + ["-std=gnu11", opt, "-g", "-fno-builtin", "-pthread",
                                 "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-fno-sanitize-recover=all"]
                flags += warnings + mode + ["-I", str(root / "include"), "-I", str(LIB / "include")]
                production = root / ("kprintf" + label + ".o")
                formatter = root / ("vprintf" + label + ".o")
                checked(flags + renames + ["-c", str(SOURCE), "-o", str(production)])
                checked(flags + renames + ["-c", str(LIB / "src/vprintf.c"), "-o", str(formatter)])
                for controlled in (False, True):
                    binary = root / ("test" + label + ("-controlled" if controlled else "-real"))
                    objects = [str(production)] + ([] if controlled else [str(formatter)])
                    checked(flags + (["-DCONTROLLED_FORMATTER"] if controlled else []) +
                            [str(harness)] + objects + ["-o", str(binary)])
                    print(f"Run native ASan/UBSan {label} {'controlled' if controlled else 'real'}", flush=True)
                    checked([str(binary)], env=env)
    print("Host checks only; no full-kernel, QEMU or hardware acceptance performed.")


if __name__ == "__main__":
    run()
