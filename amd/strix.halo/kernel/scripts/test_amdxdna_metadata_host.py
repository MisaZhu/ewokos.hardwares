#!/usr/bin/env python3
"""Full production NPU management TUs, synthetic firmware/mailbox only; no device I/O."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

BOARD = Path(__file__).resolve().parents[2]
REPO = BOARD.parents[2]
BSP = BOARD / "system/libs/bsp"
SOURCE = BSP / "src/bsp_amdxdna.c"
NPUINFO = BOARD / "system/drivers/npuinfo/npuinfo.c"
EWOKSYS = REPO / "system/basic/libc/libewoksys/ewoksys/include"
LIBC = REPO / "system/basic/libc/libewoksys/include"

# The board's real x86 PIO header contains raw x86 asm even in unused helpers.
# Native arm64 execution and the aarch64 C-compatibility build replace ONLY this
# dependency. This is not evidence that x86 PIO/PCI works on an aarch64 platform.
PIO_MOCK = r'''
#ifndef BSP_X86_PIO_H
#define BSP_X86_PIO_H
#include <stdint.h>
uint32_t x86_pci_read32(uint8_t, uint8_t, uint8_t, uint8_t);
void x86_pci_write16(uint8_t, uint8_t, uint8_t, uint8_t, uint16_t);
#endif
'''

HARNESS = r'''
#include <assert.h>
#include <limits.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <bsp/bsp_amdxdna.h>
#include <bsp/amdxdna_mailbox.h>
#include <ewoksys/dma.h>
#include <ewoksys/mmio.h>
#include <ewoksys/syscall.h>
#include <ewoksys/klog.h>

static uint32_t t_read(ewokos_addr_t);
static void t_write(ewokos_addr_t, uint32_t);
static int t_sleep(useconds_t);
/* Read real SDK types first; replace only the MMIO access dependency. */
#undef get32
#undef put32
#define get32(a) t_read(a)
#define put32(a, v) t_write(a, v)
#define usleep t_sleep
#include "@SOURCE@"
#undef usleep
#undef get32
#undef put32

static FILE *t_fopen(const char *, const char *);
static int t_fseek(FILE *, long, int);
static long t_ftell(FILE *);
static size_t t_fread(void *, size_t, size_t, FILE *);
static int t_fclose(FILE *);
static int t_printf(const char *, ...);
static int t_fprintf(FILE *, const char *, ...);
static int t_wait(useconds_t);
static int t_init(void);
static int t_start(uint64_t, uint32_t);
static int t_versions(bsp_amdxdna_versions_t *);
static int t_metadata(bsp_amdxdna_metadata_t *);
static int t_stop(void);
/* All five API wrappers below call the REAL BSP bodies; they only observe the
 * npuinfo-level ordering. No production function definition is rewritten. */
#define fopen t_fopen
#define fseek t_fseek
#define ftell t_ftell
#define fread t_fread
#define fclose t_fclose
#define printf t_printf
#define fprintf t_fprintf
#define usleep t_wait
#define bsp_amdxdna_init t_init
#define bsp_amdxdna_fw_start t_start
#define bsp_amdxdna_query_versions t_versions
#define bsp_amdxdna_query_metadata t_metadata
#define bsp_amdxdna_fw_stop t_stop
#define main production_npuinfo_main
#include "@NPUINFO@"
#undef main
#undef bsp_amdxdna_init
#undef bsp_amdxdna_fw_start
#undef bsp_amdxdna_query_versions
#undef bsp_amdxdna_query_metadata
#undef bsp_amdxdna_fw_stop
#undef usleep
#undef fprintf
#undef printf
#undef fclose
#undef fread
#undef ftell
#undef fseek
#undef fopen

static const bsp_amdxdna_metadata_t golden = {
    .column_size = 0x89abcdefu, .columns = 0x3456, .rows = 0xf123,
    .aie_major = 0x1234, .aie_minor = 0xabcd,
    .core = {0x0123, 0x1456, 0x4567, 0x789a, 0xabcd},
    .memory = {0x0234, 0x21ab, 0x5678, 0x89ab, 0xbcde},
    .shim = {0x0345, 0x0134, 0x6789, 0x9abc, 0xcdef},
};
static const uint32_t fw_version[4] = {
    0x11223344u, 0x55667788u, 0x99aabbccu, 0xddeeff00u
};
static const uint16_t fw_aie_major = 0x4321, fw_aie_minor = 0x8765;

static struct {
    bool hardware, present, shutdown_fail, jump_enabled, in_npuinfo;
    unsigned reads, writes, pci_reads, pci_writes, maps, sleeps, logs, binds;
    unsigned metadata_calls, fw_calls, aie_calls, stop_calls, waits;
    unsigned psp_shutdowns, smu_calls, allocations, frees, file_opens, file_closes;
    unsigned api_len, out_len, err_len, log_len, cases;
    unsigned fw_fail_at;
    uint32_t psp[4], smu_command, smu_response;
    uint16_t pci_command;
    uint8_t wire[48];
    int response_length;
    char api[32], out[4096], err[4096], log[4096];
    void *allocation;
    uint32_t allocation_size, image_size, aligned_size;
    uint64_t firmware_phys;
    unsigned file_position;
    uint8_t *observed_output;
    uint8_t output_before[sizeof(bsp_amdxdna_metadata_t)];
} m;
static jmp_buf quarantine;
static unsigned total_cases;

static void le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
}
static void le32(uint8_t *p, uint32_t v) {
    for (unsigned i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i));
}
/* An independent, explicit wire map: NOT a packed cast or a copy of the
 * production decoder's per-tile loop. Counts/starts/DMA/locks/events interleave. */
static void encode(const bsp_amdxdna_metadata_t *v) {
    le32(m.wire + 0, 0);
    le32(m.wire + 4, v->column_size);
    le16(m.wire + 8, v->aie_major);
    le16(m.wire + 10, v->aie_minor);
    le16(m.wire + 12, v->columns);
    le16(m.wire + 14, v->rows);
    le16(m.wire + 16, v->core.row_count);
    le16(m.wire + 18, v->memory.row_count);
    le16(m.wire + 20, v->shim.row_count);
    le16(m.wire + 22, v->core.row_start);
    le16(m.wire + 24, v->memory.row_start);
    le16(m.wire + 26, v->shim.row_start);
    le16(m.wire + 28, v->core.dma_channel_count);
    le16(m.wire + 30, v->memory.dma_channel_count);
    le16(m.wire + 32, v->shim.dma_channel_count);
    le16(m.wire + 34, v->core.lock_count);
    le16(m.wire + 36, v->memory.lock_count);
    le16(m.wire + 38, v->shim.lock_count);
    le16(m.wire + 40, v->core.event_reg_count);
    le16(m.wire + 42, v->memory.event_reg_count);
    le16(m.wire + 44, v->shim.event_reg_count);
    le16(m.wire + 46, 0xdead); /* Nonzero reserved must not become a tile field. */
    m.response_length = 48;
}
static void reset(bool hardware) {
    assert(!m.allocation);
    memset(&m, 0, sizeof(m));
    _initialized = _powered = _psp_active = _bound = false;
    _protocol_major = 7; _protocol_minor = 0;
    memset(&_mailbox, 0, sizeof(_mailbox));
    _mailbox.regs = 0x12345678; _mailbox.sram = 0x9abcdef0;
    _mailbox.reg_size = 0x11223344; _mailbox.sram_size = 0x55667788;
    _mailbox.tx_tail = 0x120; _mailbox.rx_head = 0x340;
    _mailbox.seq8 = 254; _mailbox.ready = true;
    m.hardware = hardware; m.present = true;
    m.image_size = 70003; m.aligned_size = 0x20000;
    m.firmware_phys = 0x123400000ULL;
    encode(&golden);
}
static void api(char c) {
    assert(m.api_len + 1 < sizeof(m.api));
    m.api[m.api_len++] = c; m.api[m.api_len] = 0;
}
static int append(char *buffer, unsigned *length, size_t capacity,
                  const char *format, va_list args) {
    int n = vsnprintf(buffer + *length, capacity - *length, format, args);
    assert(n >= 0 && (size_t)n < capacity - *length);
    *length += (unsigned)n; return n;
}
void slog(const char *format, ...) { assert(format); }
void klog(const char *format, ...) {
    assert(m.hardware);
    m.logs++;
    va_list args; va_start(args, format);
    append(m.log, &m.log_len, sizeof(m.log), format, args);
    va_end(args);
}
static int t_printf(const char *format, ...) {
    va_list args; va_start(args, format);
    int n = append(m.out, &m.out_len, sizeof(m.out), format, args);
    va_end(args); return n;
}
static int t_fprintf(FILE *stream, const char *format, ...) {
    assert(stream == stderr);
    va_list args; va_start(args, format);
    int n = append(m.err, &m.err_len, sizeof(m.err), format, args);
    va_end(args); return n;
}
uint32_t x86_pci_read32(uint8_t bus, uint8_t dev, uint8_t fn, uint8_t off) {
    assert(m.hardware); m.pci_reads++;
    if (!m.present || bus || dev || fn) return UINT32_MAX;
    switch (off & 0xfc) {
    case 0: return 0x17f01022;
    case 4: return m.pci_command;
    case 8: return 0x11800011;
    case 0x10: return 0xabc00000;
    case 0x18: return 0xdef00004;
    case 0x1c: return 0x89;
    case 0x20: return 0xabc03000;
    case 0x24: return 0xabc02000;
    default: assert(!"unexpected PCI read"); return 0;
    }
}
void x86_pci_write16(uint8_t bus, uint8_t dev, uint8_t fn, uint8_t off, uint16_t value) {
    assert(m.hardware && !bus && !dev && !fn && off == 4);
    m.pci_writes++; m.pci_command = value;
}
ewokos_addr_t syscall3_raw(int code, ewokos_addr_t va, ewokos_addr_t pa, ewokos_addr_t size) {
    assert(m.hardware && code == SYS_MEM_MAP_NOCACHE);
    switch (m.maps++) {
    case 0: assert(va == NPU_REG_VA && pa == 0xabc00000 && size == REG_SIZE); break;
    case 1: assert(va == NPU_SRAM_VA && pa == 0x89def00000ULL && size == SRAM_SIZE); break;
    case 2: assert(va == NPU_PSP_VA && pa == 0xabc03000 && size == 4096); break;
    case 3: assert(va == NPU_SMU_VA && pa == 0xabc02000 && size == 4096); break;
    default: assert(!"unexpected mapping/reset");
    }
    return va;
}
static uint32_t t_read(ewokos_addr_t address) {
    assert(m.hardware); m.reads++;
    if (address == NPU_PSP_VA + PSP_CMD) return 0x80000000u;
    if (address == NPU_REG_VA + PSP_ARG0)
        return m.shutdown_fail && m.psp[0] == 3 ? 1 : 0;
    if (address == NPU_REG_VA + PSP_PWAIT) return 1;
    if (address == NPU_SMU_VA + SMU_RESP) return m.smu_response;
    if (address == NPU_SRAM_VA + FW_ALIVE) return SRAM_DEVICE_BASE + 0x20000;
    assert(address >= NPU_SRAM_VA + 0x20000 && address < NPU_SRAM_VA + 0x20040);
    assert(!(address & 3));
    const uint32_t descriptor[16] = {
        0x3000104, 0x3000100, 0x3621000, 256,
        0x3000118, 0x3000110, 0x3622000, 256,
        0x55504e5f, 0, 7, 0, 0, 0, 0, 0
    };
    return descriptor[(address - NPU_SRAM_VA - 0x20000) / 4];
}
static void t_write(ewokos_addr_t address, uint32_t value) {
    assert(m.hardware); m.writes++;
    if (address == NPU_PSP_VA + PSP_CMD) m.psp[0] = value;
    else if (address == NPU_REG_VA + PSP_ARG0) m.psp[1] = value;
    else if (address == NPU_REG_VA + PSP_ARG1) m.psp[2] = value;
    else if (address == NPU_REG_VA + PSP_ARG2) m.psp[3] = value;
    else if (address == NPU_PSP_VA + PSP_INTR) {
        assert(value <= 1);
        if (value == 1) {
            if (m.psp[0] == 1)
                assert(m.psp[1] == (uint32_t)m.firmware_phys &&
                       m.psp[2] == (uint32_t)(m.firmware_phys >> 32) &&
                       m.psp[3] == m.aligned_size);
            else if (m.psp[0] == 2) assert(m.psp[1] == 1 && !m.psp[2] && !m.psp[3]);
            else {
                assert(m.psp[0] == 3 && !m.psp[1] && !m.psp[2] && !m.psp[3]);
                m.psp_shutdowns++;
            }
        }
    } else if (address == NPU_SMU_VA + SMU_CMD) m.smu_command = value;
    else if (address == NPU_SMU_VA + SMU_RESP) m.smu_response = value;
    else if (address == NPU_SMU_VA + SMU_ARG) assert(!value);
    else if (address == NPU_SMU_VA) {
        assert(value <= 1);
        if (value == 1) {
            assert(m.smu_command == 3 || m.smu_command == 4 ||
                   m.smu_command == 7 || m.smu_command == 8);
            m.smu_calls++; m.smu_response = 1;
        }
    } else assert(address == NPU_SRAM_VA + FW_ALIVE && !value);
}
static int t_sleep(useconds_t us) {
    assert(m.hardware && (us == 10000 || us == 20000)); m.sleeps++; return 0;
}
int amdxdna_mailbox_init(amdxdna_mailbox_t *mb, uintptr_t regs, uint32_t reg_size,
                        uintptr_t sram, uint32_t sram_size, const uint32_t d[16]) {
    assert(m.hardware && mb == &_mailbox);
    assert(regs == NPU_REG_VA && reg_size == REG_SIZE);
    assert(sram == NPU_SRAM_VA && sram_size == SRAM_SIZE && d[8] == 0x55504e5f);
    m.binds++;
    mb->regs = regs; mb->sram = sram; mb->ready = true; mb->bad = false;
    return 0;
}
int amdxdna_mailbox_call(amdxdna_mailbox_t *mb, uint32_t op, const uint32_t *request,
                        uint32_t size, uint32_t *response, uint32_t capacity) {
    assert(mb == &_mailbox && request && response);
    if (op == 0xEu) {
        assert(_bound && size == 4 && capacity == 48);
        const uint8_t zero[4] = {0};
        assert(!memcmp(request, zero, sizeof(zero)));
        if (m.observed_output)
            assert(!memcmp(m.observed_output, m.output_before, sizeof(m.output_before)));
        m.metadata_calls++;
        /* Transport may advance; a query must not reinitialize its channel. */
        mb->seq8++; mb->tx_tail += 4; mb->rx_head += 4;
        unsigned take = m.response_length < 0 ? 0 :
                        m.response_length > 48 ? 48 : (unsigned)m.response_length;
        if (take) memcpy(response, m.wire, take);
        return m.response_length; /* Oversize reports never write past capacity. */
    }
    assert(m.hardware);
    if (op == 0x10Au) {
        assert(size == 12 && request[0] >= 1 && request[0] <= 10 && !request[2]);
    } else if (op == 0x113u) {
        const uint32_t property[5] = {0, 0xff, 0, 30000, 0};
        assert(size == 20 && !memcmp(request, property, sizeof(property)));
    } else assert(size == 4 && !request[0]);
    memset(response, 0, capacity);
    if (op == 0x108u) {
        assert(capacity == 20); m.fw_calls++;
        le32((uint8_t *)response, m.fw_calls == m.fw_fail_at ? 1 : 0);
        for (unsigned i = 0; i < 4; i++) le32((uint8_t *)response + 4 + 4 * i, fw_version[i]);
    } else if (op == 0xFu) {
        assert(capacity == 8); m.aie_calls++;
        le16((uint8_t *)response + 4, fw_aie_major);
        le16((uint8_t *)response + 6, fw_aie_minor);
    } else {
        assert(op == 0x10Au || op == 0x113u || op == 0x101u || op == 0x102u || op == 0x103u);
        assert(capacity == 4);
    }
    return (int)capacity;
}

static bsp_amdxdna_tile_metadata_t *tile(bsp_amdxdna_metadata_t *v, unsigned i) {
    assert(i < 3); return i == 0 ? &v->core : i == 1 ? &v->memory : &v->shim;
}
static void same_fields(const bsp_amdxdna_metadata_t *a, const bsp_amdxdna_metadata_t *b) {
    assert(a->column_size == b->column_size && a->columns == b->columns && a->rows == b->rows);
    assert(a->aie_major == b->aie_major && a->aie_minor == b->aie_minor);
    const bsp_amdxdna_tile_metadata_t *at[3] = {&a->core, &a->memory, &a->shim};
    const bsp_amdxdna_tile_metadata_t *bt[3] = {&b->core, &b->memory, &b->shim};
    for (unsigned i = 0; i < 3; i++) {
        assert(at[i]->row_count == bt[i]->row_count && at[i]->row_start == bt[i]->row_start);
        assert(at[i]->dma_channel_count == bt[i]->dma_channel_count);
        assert(at[i]->lock_count == bt[i]->lock_count && at[i]->event_reg_count == bt[i]->event_reg_count);
    }
}
struct guarded {
    uint8_t before[16];
    bsp_amdxdna_metadata_t value;
    uint8_t after[16];
};
static struct guarded output;
static void poison_output(void) { memset(&output, 0xa5, sizeof(output)); }

/* Output errors include every ABI byte (including the two tail padding bytes).
 * Successful struct assignment has unspecified padding in C, so only fields and
 * surrounding guards are checked on success, never an invented zero-padding ABI. */
static void query_check(bool success, const bsp_amdxdna_metadata_t *expected) {
    uint8_t before[sizeof(output)], mailbox_before[sizeof(_mailbox)];
    memcpy(before, &output, sizeof(before));
    memcpy(mailbox_before, &_mailbox, sizeof(mailbox_before));
    bool initialized = _initialized, powered = _powered, active = _psp_active, bound = _bound;
    uint32_t major = _protocol_major, minor = _protocol_minor;
    unsigned io = m.reads + m.writes + m.pci_reads + m.pci_writes + m.maps + m.sleeps + m.logs + m.binds;
    unsigned calls = m.metadata_calls;
    m.observed_output = (uint8_t *)&output.value;
    memcpy(m.output_before, &output.value, sizeof(m.output_before));
    int ret = bsp_amdxdna_query_metadata(&output.value);
    m.observed_output = NULL;
    assert(ret == (success ? 0 : -1));
    assert(m.metadata_calls == calls + (bound ? 1u : 0u));
    assert(m.reads + m.writes + m.pci_reads + m.pci_writes + m.maps + m.sleeps + m.logs + m.binds == io);
    assert(_initialized == initialized && _powered == powered && _psp_active == active && _bound == bound);
    assert(_protocol_major == major && _protocol_minor == minor);
    amdxdna_mailbox_t mailbox_expected;
    memcpy(&mailbox_expected, mailbox_before, sizeof(mailbox_expected));
    if (bound) {
        mailbox_expected.seq8++; mailbox_expected.tx_tail += 4; mailbox_expected.rx_head += 4;
    }
    assert(!memcmp(&_mailbox, &mailbox_expected, sizeof(_mailbox)));
    if (success) {
        assert(expected); same_fields(&output.value, expected);
        assert(!memcmp(output.before, before, sizeof(output.before)));
        assert(!memcmp(output.after, before + offsetof(struct guarded, after), sizeof(output.after)));
    } else assert(!memcmp(&output, before, sizeof(output)));
    m.cases++; total_cases++;
}
static void metadata_fields(void) {
    reset(false); _bound = true; poison_output();
    assert(sizeof(output.value) > offsetof(bsp_amdxdna_metadata_t, shim) + sizeof(output.value.shim));
    query_check(true, &golden);
    for (unsigned flags = 0; flags < 8; flags++) {
        _initialized = (flags & 1) != 0; _powered = (flags & 2) != 0; _psp_active = (flags & 4) != 0;
        query_check(true, &golden); /* Bound, not init/power, is the query gate. */
    }
    le16(m.wire + 46, 0); query_check(true, &golden);
    le16(m.wire + 46, 0xffff); query_check(true, &golden);
}
static void metadata_errors(void) {
    reset(false); poison_output(); query_check(false, NULL);
    for (unsigned bound = 0; bound < 2; bound++) {
        _bound = bound != 0;
        uint8_t before[sizeof(_mailbox)]; memcpy(before, &_mailbox, sizeof(before));
        unsigned calls = m.metadata_calls;
        assert(bsp_amdxdna_query_metadata(NULL) == -1);
        assert(m.metadata_calls == calls && !memcmp(before, &_mailbox, sizeof(before)));
        assert(!m.reads && !m.writes && !m.pci_reads && !m.maps && !m.binds && !m.sleeps && !m.logs);
        m.cases++; total_cases++;
    }
    _bound = true;
    const int lengths[] = {-1, 0, 4, 47, 49, 64, 4096, INT_MAX};
    for (unsigned i = 0; i < sizeof(lengths) / sizeof(lengths[0]); i++) {
        encode(&golden); m.response_length = lengths[i];
        poison_output(); query_check(false, NULL);
        encode(&golden); query_check(true, &golden);
        m.response_length = lengths[i]; query_check(false, NULL); /* Previous valid output retained too. */
    }
    const uint32_t statuses[] = {1, 0x100, 0x10000, 0x1000000, 0x12345678, UINT32_MAX};
    for (unsigned i = 0; i < sizeof(statuses) / sizeof(statuses[0]); i++) {
        encode(&golden); le32(m.wire, statuses[i]); poison_output(); query_check(false, NULL);
        encode(&golden); query_check(true, &golden);
        le32(m.wire, statuses[i]); query_check(false, NULL);
    }
}
static bsp_amdxdna_metadata_t inactive(uint16_t rows) {
    bsp_amdxdna_metadata_t v = golden;
    v.rows = rows;
    for (unsigned i = 0; i < 3; i++) {
        tile(&v, i)->row_count = 0; tile(&v, i)->row_start = UINT16_MAX;
    }
    return v;
}
static void layout_case(const bsp_amdxdna_metadata_t *v, bool valid) {
    encode(v); poison_output(); query_check(valid, valid ? v : NULL);
}
static void metadata_layout(void) {
    reset(false); _bound = true;
    bsp_amdxdna_metadata_t v = golden;
    v.column_size = 0; layout_case(&v, false);
    v = golden; v.columns = 0; layout_case(&v, false);
    v = golden; v.rows = 0; layout_case(&v, false);
    for (unsigned i = 0; i < 3; i++) {
        const uint16_t starts[] = {10, 11, UINT16_MAX, 9};
        const uint16_t counts[] = {1, 1, 1, 2};
        for (unsigned j = 0; j < 4; j++) {
            v = inactive(10); tile(&v, i)->row_start = starts[j]; tile(&v, i)->row_count = counts[j];
            layout_case(&v, false);
        }
        /* Both naive uint16_t addition and a count-only check would accept
         * some of these overflowing endpoints; the wide range must reject. */
        const uint16_t overflow_starts[] = {1, 0xfffe, 0xff00, 65000};
        const uint16_t overflow_counts[] = {0xffff, 2, 0x200, 1000};
        for (unsigned j = 0; j < 4; j++) {
            v = inactive(UINT16_MAX);
            tile(&v, i)->row_start = overflow_starts[j]; tile(&v, i)->row_count = overflow_counts[j];
            layout_case(&v, false);
        }
        v = inactive(UINT16_MAX); tile(&v, i)->row_start = 0xfffe; tile(&v, i)->row_count = 1;
        layout_case(&v, true);
        v = inactive(UINT16_MAX); tile(&v, i)->row_start = 0; tile(&v, i)->row_count = UINT16_MAX;
        layout_case(&v, true);
        v = inactive(1); tile(&v, i)->row_start = 0; tile(&v, i)->row_count = 1;
        layout_case(&v, true);
    }
    /* Each pair, both ordering directions: equal, partial, containment,
     * contained, adjacent and separated. Only active half-open groups overlap. */
    const uint16_t pairs[][4] = {
        {2, 3, 2, 3}, {2, 5, 6, 3}, {2, 7, 3, 2}, {3, 2, 2, 7},
        {2, 3, 5, 3}, {2, 3, 8, 1}
    };
    for (unsigned i = 0; i < 3; i++) for (unsigned j = i + 1; j < 3; j++)
        for (unsigned p = 0; p < 6; p++) for (unsigned reverse = 0; reverse < 2; reverse++) {
            v = inactive(17);
            unsigned a = reverse ? j : i, b = reverse ? i : j;
            tile(&v, a)->row_start = pairs[p][0]; tile(&v, a)->row_count = pairs[p][1];
            tile(&v, b)->row_start = pairs[p][2]; tile(&v, b)->row_count = pairs[p][3];
            layout_case(&v, p >= 4);
        }
    v = inactive(1); v.column_size = 1; v.columns = 1; layout_case(&v, true);
    for (unsigned i = 0; i < 3; i++) {
        v = inactive(1); tile(&v, i)->row_start = 1; layout_case(&v, true);
        v = inactive(1); tile(&v, i)->row_start = 32768; layout_case(&v, true);
    }
    v = inactive(17); v.columns = 313; v.column_size = 3; /* Not a physical MMIO stride. */
    v.core.row_start = 10; v.core.row_count = 4;
    v.memory.row_start = 2; v.memory.row_count = 3;
    v.shim.row_start = 0; v.shim.row_count = 1;
    layout_case(&v, true); /* Gaps, reordered groups, and non-board-specific shape. */
    v = inactive(UINT16_MAX);
    v.column_size = UINT32_MAX; v.columns = v.aie_major = v.aie_minor = UINT16_MAX;
    v.core.row_start = 0; v.core.row_count = UINT16_MAX;
    for (unsigned i = 0; i < 3; i++)
        tile(&v, i)->dma_channel_count = tile(&v, i)->lock_count = tile(&v, i)->event_reg_count = UINT16_MAX;
    layout_case(&v, true);
    v.core.row_start = UINT16_MAX - 1; v.core.row_count = 1; layout_case(&v, true);
    v.core.row_count = 0; v.core.row_start = UINT16_MAX; layout_case(&v, true);
    v.aie_major = v.aie_minor = 0; layout_case(&v, true); /* Version zero is not a shape gate. */
}
static uint32_t random_state = 0x7d159a43;
static uint16_t next16(void) {
    random_state = random_state * 1664525u + 1013904223u; return (uint16_t)(random_state >> 16);
}
static void metadata_repeat(void) {
    reset(false); _bound = _initialized = _powered = _psp_active = true;
    poison_output(); query_check(true, &golden);
    for (unsigned n = 0; n < 512; n++) {
        bsp_amdxdna_metadata_t v = inactive(n & 1 ? 17 : UINT16_MAX);
        v.column_size = 1u + next16(); v.columns = 1u + (next16() % 65535u);
        for (unsigned i = 0; i < 3; i++) {
            bsp_amdxdna_tile_metadata_t *t = tile(&v, i);
            t->row_start = n & 1 ? next16() % 22 : next16();
            t->row_count = n & 1 ? next16() % 9 : next16();
            if ((n + i) % 7 == 0) { t->row_count = 0; t->row_start = UINT16_MAX; }
            t->dma_channel_count = next16(); t->lock_count = next16(); t->event_reg_count = next16();
        }
        /* Independent oracle uses uint32_t endpoints and intersects every pair. */
        bool valid = true;
        uint32_t start[3], end[3]; bool active[3];
        for (unsigned i = 0; i < 3; i++) {
            bsp_amdxdna_tile_metadata_t *t = tile(&v, i);
            active[i] = t->row_count != 0; start[i] = t->row_start;
            end[i] = start[i] + (uint32_t)t->row_count;
            if (active[i] && end[i] > v.rows) valid = false;
        }
        for (unsigned i = 0; i < 3; i++) for (unsigned j = i + 1; j < 3; j++)
            if (active[i] && active[j] && !(end[i] <= start[j] || end[j] <= start[i])) valid = false;
        encode(&v); query_check(valid, valid ? &v : NULL);
        encode(&golden); query_check(true, &golden);
    }
    assert(!m.binds && !m.maps && !m.smu_calls && !m.psp_shutdowns);
}

/* No real firmware file is opened: npuinfo sees a synthetic, uncompressed byte
 * image. DMA is ordinary host memory with a deliberately unaligned fake PA. */
static FILE *fake_file(void) { return (FILE *)(void *)&m.file_position; }
static FILE *t_fopen(const char *path, const char *mode) {
    assert(m.in_npuinfo && !strcmp(path, "synthetic.sbin") && !strcmp(mode, "rb"));
    m.file_opens++; m.file_position = 0; return fake_file();
}
static int t_fseek(FILE *file, long offset, int whence) {
    assert(file == fake_file() && !offset && (whence == SEEK_END || whence == SEEK_SET));
    m.file_position = whence == SEEK_END ? m.image_size : 0; return 0;
}
static long t_ftell(FILE *file) { assert(file == fake_file()); return m.file_position; }
static uint8_t image_byte(unsigned i) { return (uint8_t)(0x83u + 17u * i); }
static size_t t_fread(void *buffer, size_t size, size_t count, FILE *file) {
    assert(file == fake_file() && !m.file_position && size == 1 && count == m.image_size);
    uint32_t bump = 0xedcbu;
    assert(buffer == (uint8_t *)m.allocation + bump);
    for (size_t i = 0; i < count; i++) ((uint8_t *)buffer)[i] = image_byte((unsigned)i);
    m.file_position = (unsigned)count; return count;
}
static int t_fclose(FILE *file) { assert(file == fake_file()); m.file_closes++; return 0; }
ewokos_addr_t dma_alloc(uint32_t size) {
    assert(m.in_npuinfo && !m.allocation && size == m.aligned_size + 65536u);
    m.allocation = malloc(size); assert(m.allocation);
    memset(m.allocation, 0xcc, size); m.allocation_size = size; m.allocations++;
    return (ewokos_addr_t)(uintptr_t)m.allocation;
}
ewokos_addr_t dma_phy_addr(ewokos_addr_t address) {
    assert(address == (ewokos_addr_t)(uintptr_t)m.allocation); return 0x1233f1235ULL;
}
void dma_free(ewokos_addr_t address) {
    assert(m.allocation && address == (ewokos_addr_t)(uintptr_t)m.allocation);
    assert(m.stop_calls == 1 && !_powered && !_psp_active && !_bound);
    api('F'); m.frees++; free(m.allocation); m.allocation = NULL;
}
static void image_intact(void) {
    assert(m.allocation && m.allocation_size == m.aligned_size + 65536u);
    const uint8_t *p = m.allocation; const unsigned bump = 0xedcb;
    for (unsigned i = 0; i < bump; i++) assert(p[i] == 0xcc);
    for (unsigned i = 0; i < m.image_size; i++) assert(p[bump + i] == image_byte(i));
    for (unsigned i = m.image_size; i < m.aligned_size; i++) assert(p[bump + i] == 0);
    for (unsigned i = bump + m.aligned_size; i < m.allocation_size; i++) assert(p[i] == 0xcc);
}
static int t_init(void) { api('I'); return bsp_amdxdna_init(); }
static int t_start(uint64_t physical, uint32_t size) {
    api('S'); assert(physical == m.firmware_phys && size == m.aligned_size);
    image_intact(); return bsp_amdxdna_fw_start(physical, size);
}
static int t_versions(bsp_amdxdna_versions_t *v) { api('V'); return bsp_amdxdna_query_versions(v); }
static int t_metadata(bsp_amdxdna_metadata_t *v) { api('M'); return bsp_amdxdna_query_metadata(v); }
static int t_stop(void) { api('T'); m.stop_calls++; image_intact(); return bsp_amdxdna_fw_stop(); }
static int t_wait(useconds_t us) {
    assert(m.jump_enabled && us == 1000000 && m.stop_calls == 1 && m.frees == 0);
    assert(m.shutdown_fail && _psp_active && !_powered && !_bound);
    assert(strstr(m.err, "shutdown failed; DMA buffer retained; reset required"));
    image_intact(); m.waits++;
    if (m.waits == 3) longjmp(quarantine, 1);
    return 0; /* Execute the actual permanent loop repeatedly before escaping. */
}
static void boot_explicit(void) {
    reset(true); m.aligned_size = 0x70000;
    assert(bsp_amdxdna_init() == 0 && m.maps == 4);
    assert(bsp_amdxdna_fw_start(m.firmware_phys, m.aligned_size) == 0);
    assert(m.binds == 1 && m.fw_calls == 1 && m.aie_calls == 1 && m.metadata_calls == 0);
    assert(strstr(m.log, "no inference context") && _bound && _powered && _psp_active);
    poison_output(); query_check(true, &golden);
    query_check(true, &golden); /* No reinit/start/stop/power/PCI/MMIO on repeat. */
    assert(m.binds == 1 && m.maps == 4 && m.metadata_calls == 2);
    assert(bsp_amdxdna_fw_stop() == 0 && !_bound && !_powered && !_psp_active);
    query_check(false, NULL);
}
static void expected_output(char *buffer, bool metadata) {
    int n = snprintf(buffer, 4096,
        "npuinfo: firmware %u.%u.%u.%u AIE %u.%u; management only, no inference\n",
        fw_version[0], fw_version[1], fw_version[2], fw_version[3],
        (unsigned)fw_aie_major, (unsigned)fw_aie_minor);
    assert(n > 0 && n < 4096);
    if (!metadata) return;
    n += snprintf(buffer + n, 4096 - (size_t)n,
        "npuinfo: AIE array %u columns x %u rows, column-status=%u bytes, version=%u.%u\n",
        (unsigned)golden.columns, (unsigned)golden.rows, golden.column_size,
        (unsigned)golden.aie_major, (unsigned)golden.aie_minor);
    const bsp_amdxdna_tile_metadata_t *tiles[3] = {&golden.core, &golden.memory, &golden.shim};
    const char *names[3] = {"core", "memory", "shim"};
    for (unsigned i = 0; i < 3; i++) {
        const bsp_amdxdna_tile_metadata_t *t = tiles[i];
        n += snprintf(buffer + n, 4096 - (size_t)n,
            "npuinfo: %s rows=%u start=%u DMA-channels=%u locks=%u events=%u; no execution submitted\n",
            names[i], (unsigned)t->row_count, (unsigned)t->row_start,
            (unsigned)t->dma_channel_count, (unsigned)t->lock_count, (unsigned)t->event_reg_count);
        assert(n > 0 && n < 4096);
    }
}
static int run_npuinfo(void) {
    char *argv[3] = {"npuinfo", "synthetic.sbin", NULL};
    m.in_npuinfo = true; return production_npuinfo_main(2, argv);
}
static void check_npuinfo(const char *failure, bool quarantined) {
    bool start_failed = !strcmp(failure, "start"), versions_failed = !strcmp(failure, "versions");
    bool metadata_failed = !strcmp(failure, "metadata") || !strcmp(failure, "short") || !strcmp(failure, "layout");
    char expected[4096] = {0};
    if (!start_failed && !versions_failed) expected_output(expected, !metadata_failed);
    assert(!strcmp(m.out, expected)); /* Every printed field, unit and no-execution disclaimer. */
    assert(!strstr(m.out, "stride") && !strstr(m.out, "MMIO"));
    assert(m.stop_calls == 1 && m.allocations == 1 && m.file_opens == 1 && m.file_closes == 1);
    assert(m.binds == 1 && m.maps == 4);
    assert(m.metadata_calls == (start_failed || versions_failed ? 0u : 1u));
    assert(m.fw_calls == (start_failed ? 1u : 2u));
    assert(m.aie_calls == (start_failed ? 0u : versions_failed ? 1u : 2u));
    assert(!strcmp(m.api, start_failed ? (quarantined ? "IST" : "ISTF") :
                            versions_failed ? (quarantined ? "ISVT" : "ISVTF") :
                            (quarantined ? "ISVMT" : "ISVMTF")));
    char error[4096] = {0};
    if (strcmp(failure, "success")) strcat(error, "npuinfo: firmware boot/query failed\n");
    if (quarantined) strcat(error, "npuinfo: shutdown failed; DMA buffer retained; reset required\n");
    assert(!strcmp(m.err, error));
    if (quarantined) {
        assert(m.waits == 3 && m.frees == 0 && m.allocation && _psp_active);
        assert(m.psp_shutdowns == (start_failed ? 2u : 1u));
        image_intact();
        /* Harness-only disposal AFTER proving quarantine; never dma_free(). */
        free(m.allocation); m.allocation = NULL;
    } else assert(!m.waits && m.frees == 1 && !m.allocation && !_bound && !_powered && !_psp_active);
    total_cases++; m.cases++;
}
static void setup_failure(const char *failure) {
    reset(true);
    if (!strcmp(failure, "start")) m.fw_fail_at = 1;
    else if (!strcmp(failure, "versions")) m.fw_fail_at = 2;
    else if (!strcmp(failure, "metadata")) le32(m.wire, 0x1000000);
    else if (!strcmp(failure, "short")) m.response_length = 47;
    else if (!strcmp(failure, "layout")) le16(m.wire + 22, UINT16_MAX);
    else assert(!strcmp(failure, "success"));
}
static void npuinfo_success(void) {
    setup_failure("success"); assert(run_npuinfo() == 0); check_npuinfo("success", false);
}
static void npuinfo_failures(void) {
    const char *failures[5] = {"start", "versions", "metadata", "short", "layout"};
    for (unsigned i = 0; i < 5; i++) {
        setup_failure(failures[i]); assert(run_npuinfo() == 1); check_npuinfo(failures[i], false);
    }
}
static void npuinfo_quarantine(const char *failure) {
    setup_failure(failure); m.shutdown_fail = m.jump_enabled = true;
    /* This suite runs in its own bounded subprocess. A return instead of the
     * real wait loop is a FAILURE, not a timeout accepted as a green skip. */
    if (setjmp(quarantine) == 0) {
        (void)run_npuinfo(); assert(!"npuinfo returned after failed stop/DMA retention");
    }
    check_npuinfo(failure, true);
}
int main(int argc, char **argv) {
    assert(argc == 2 || argc == 3);
    if (!strcmp(argv[1], "fields")) metadata_fields();
    else if (!strcmp(argv[1], "errors")) metadata_errors();
    else if (!strcmp(argv[1], "layout")) metadata_layout();
    else if (!strcmp(argv[1], "repeat")) metadata_repeat();
    else if (!strcmp(argv[1], "boot")) boot_explicit();
    else if (!strcmp(argv[1], "npuinfo")) npuinfo_success();
    else if (!strcmp(argv[1], "npuinfo-failures")) npuinfo_failures();
    else if (!strcmp(argv[1], "quarantine")) { assert(argc == 3); npuinfo_quarantine(argv[2]); }
    else assert(!"unknown suite");
    printf("PASS: %s%s%s: %u cases; full BSP/npuinfo bodies, host management only\n",
           argv[1], argc == 3 ? "/" : "", argc == 3 ? argv[2] : "", total_cases);
    return 0;
}
'''


def run_command(command, failures, label, *, env=None, timeout=60):
    try:
        result = subprocess.run(command, env=env, timeout=timeout)
    except (OSError, subprocess.TimeoutExpired) as exc:
        failures.append(f"{label}: {exc}")
        return False
    if result.returncode:
        failures.append(f"{label}: exit {result.returncode}")
        return False
    print(f"PASS: {label}", flush=True)
    return True


def run():
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    resource = Path(subprocess.check_output(clang + ["-print-resource-dir"], text=True).strip())
    common_includes = [BSP / "include", BOARD / "include", EWOKSYS,
                       REPO / "kernel/kernel/include", REPO / "kernel/lib/include"]
    failures = []
    with tempfile.TemporaryDirectory(prefix="strix-npu-metadata-host-") as directory:
        root = Path(directory)
        pio = root / "bsp/x86_pio.h"
        pio.parent.mkdir(parents=True)
        pio.write_text(PIO_MOCK)
        harness = root / "test.c"
        harness.write_text(HARNESS.replace("@SOURCE@", str(SOURCE)).replace("@NPUINFO@", str(NPUINFO)))
        for opt in ("-O0", "-O2"):
            # Original complete TUs, no source replacement or mock header on x86.
            sdk = clang + ["--target=x86_64-none-elf", "-std=c99", opt, "-ffreestanding",
                           "-nostdinc", "-mno-red-zone", "-Wall", "-Wextra", "-Werror",
                           "-isystem", str(resource / "include"), "-I", str(LIBC)]
            for include in common_includes + [REPO / "kernel/platform/x86/arch/common/include"]:
                sdk += ["-I", str(include)]
            for source in (SOURCE, NPUINFO):
                run_command(sdk + ["-c", str(source), "-o", str(root / (source.stem + opt + ".o"))],
                            failures, f"{source.name} {opt}: x86_64 freestanding, real SDK headers")
            arm = clang + ["--target=aarch64-none-elf", "-std=c99", opt, "-ffreestanding",
                           "-nostdinc", "-Wall", "-Wextra", "-Werror",
                           "-isystem", str(resource / "include"), "-I", str(root), "-I", str(LIBC)]
            for include in common_includes + [REPO / "kernel/platform/aarch64/arch/common/include"]:
                arm += ["-I", str(include)]
            run_command(arm + ["-c", str(SOURCE), "-o", str(root / ("bsp-arm" + opt + ".o"))],
                        failures, f"bsp_amdxdna.c {opt}: aarch64 C compatibility, ONLY x86 PIO mocked")
            native = clang + ["-std=c99", "-D_DEFAULT_SOURCE", opt, "-g", "-Wall", "-Wextra", "-Werror",
                              "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                              "-fno-sanitize-recover=all", "-I", str(root)]
            # Host libc for execution, real EWOK/BSP/mailbox/config types.
            for include in common_includes + [REPO / "kernel/platform/x86/arch/common/include"]:
                native += ["-I", str(include)]
            binary = root / ("test" + opt)
            if not run_command(native + [str(harness), "-o", str(binary)], failures,
                               f"full production-body host harness {opt}, ASan/UBSan"):
                continue
            env = dict(os.environ, ASAN_OPTIONS="abort_on_error=1",
                       UBSAN_OPTIONS="halt_on_error=1:print_stacktrace=1")
            for suite in ("fields", "errors", "layout", "repeat", "boot", "npuinfo", "npuinfo-failures"):
                run_command([str(binary), suite], failures, f"{opt} ASan/UBSan {suite}", env=env, timeout=30)
            for failure in ("success", "start", "versions", "metadata", "short", "layout"):
                run_command([str(binary), "quarantine", failure], failures,
                            f"{opt} ASan/UBSan quarantine/{failure} (separate process, real loop/longjmp)",
                            env=env, timeout=30)
    if failures:
        raise SystemExit("FAIL: " + "; ".join(failures))
    print("Conclusion: host-only management/version/array-layout checks passed; "
          "NOT real NPU, firmware execution, context/PDI/DMA submission, or inference validation.")


if __name__ == "__main__":
    run()
