#!/usr/bin/env python3
import os
from pathlib import Path
import subprocess
import tempfile

board = Path(__file__).resolve().parents[2]
bsp = board / "system/libs/bsp"
repo = board.parents[2]
headers = {
    "bsp/x86_pio.h": """
#include <stdint.h>
uint32_t x86_pci_read32(uint8_t,uint8_t,uint8_t,uint8_t);
void x86_pci_write16(uint8_t,uint8_t,uint8_t,uint8_t,uint16_t);
""",
    "bsp/amdxdna_mailbox.h": """
#include <stdint.h>
typedef struct { int unused; } amdxdna_mailbox_t;
int amdxdna_mailbox_init(amdxdna_mailbox_t*,uintptr_t,uint32_t,uintptr_t,uint32_t,const uint32_t[16]);
int amdxdna_mailbox_call(amdxdna_mailbox_t*,uint32_t,const uint32_t*,uint32_t,uint32_t*,uint32_t);
""",
    "ewoksys/syscall.h": """
#include <stdint.h>
#include <syscalls.h>
typedef uintptr_t ewokos_addr_t;
uintptr_t syscall3(int,uintptr_t,uintptr_t,uintptr_t);
""",
    "ewoksys/mmio.h": """
#include <stdint.h>
uint32_t test_read(uintptr_t);
void test_write(uintptr_t,uint32_t);
#define get32(a) test_read(a)
#define put32(a,v) test_write(a,v)
""",
    "ewoksys/klog.h": "#define klog(...) ((void)0)\n#define slog(...) ((void)0)\n",
}
harness = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "boot.c"
static uint32_t psp[4], smu_command_value, smu_response;
static uint32_t commands[128], opcodes[128], command_count, opcode_count;
static uint32_t sleeps, maps, psp_count, dpm_count, quota_count;
static uint32_t protocol_major, protocol_minor;
static bool present, smu_fail, psp_timeout, bad_descriptor, fw_error;
static uint16_t pci_command;
uint32_t x86_pci_read32(uint8_t bus,uint8_t dev,uint8_t fn,uint8_t off) {
    if (!present || bus || dev || fn) return UINT32_MAX;
    switch (off & 0xfc) {
    case 0: return 0x17f01022;
    case 4: return pci_command;
    case 8: return 0x11800011;
    case 0x10: return 0xabc00000;
    case 0x18: return 0xdef00004;
    case 0x1c: return 0x89;
    case 0x20: return 0xabc03000;
    case 0x24: return 0xabc02000;
    default: assert(0); return 0;
    }
}
void x86_pci_write16(uint8_t b,uint8_t d,uint8_t f,uint8_t o,uint16_t v) {
    assert(!b && !d && !f && o == 4);
    pci_command = v;
}
uintptr_t syscall3(int n,uintptr_t va,uintptr_t pa,uintptr_t size) {
    assert(n == SYS_MEM_MAP_NOCACHE);
    switch (maps++) {
    case 0: assert(va == NPU_REG_VA && pa == 0xabc00000 && size == REG_SIZE); break;
    case 1: assert(va == NPU_SRAM_VA && pa == 0x89def00000ULL && size == SRAM_SIZE); break;
    case 2: assert(va == NPU_PSP_VA && pa == 0xabc03000 && size == 4096); break;
    case 3: assert(va == NPU_SMU_VA && pa == 0xabc02000 && size == 4096); break;
    default: assert(0);
    }
    return va;
}
uint32_t test_read(uintptr_t address) {
    if (address == NPU_PSP_VA + PSP_CMD) return psp_timeout ? 0 : 0x80000000u;
    if (address == NPU_REG_VA + PSP_ARG0) return 0;
    if (address == NPU_REG_VA + PSP_PWAIT) return 1;
    if (address == NPU_SMU_VA + SMU_RESP) return smu_response;
    if (address == NPU_SRAM_VA + FW_ALIVE) return SRAM_DEVICE_BASE + 0x20000;
    assert(address >= NPU_SRAM_VA + 0x20000 && address < NPU_SRAM_VA + 0x20040);
    uint32_t descriptor[16] = {0x3000104,0x3000100,0x3621000,256,
                              0x3000118,0x3000110,0x3622000,256,
                              0x55504e5f,0,protocol_major,protocol_minor,0,0,0,0};
    return descriptor[(address - NPU_SRAM_VA - 0x20000) / 4];
}
void test_write(uintptr_t address,uint32_t value) {
    if (address == NPU_PSP_VA + PSP_CMD) psp[0] = value;
    else if (address == NPU_REG_VA + PSP_ARG0) psp[1] = value;
    else if (address == NPU_REG_VA + PSP_ARG1) psp[2] = value;
    else if (address == NPU_REG_VA + PSP_ARG2) psp[3] = value;
    else if (address == NPU_PSP_VA + PSP_INTR) {
        if (value == 1) {
            commands[command_count++] = 0x100 + psp[0];
            psp_count++;
            if (psp[0] == 1) assert(psp[1] == 0x23400000 && psp[2] == 1 && psp[3] == 0x70000);
            else if (psp[0] == 2) assert(psp[1] == 1 && !psp[2] && !psp[3]);
            else assert(psp[0] == 3 && !psp[1] && !psp[2] && !psp[3]);
        }
    } else if (address == NPU_SMU_VA + SMU_CMD) smu_command_value = value;
    else if (address == NPU_SMU_VA + SMU_RESP) smu_response = value;
    else if (address == NPU_SMU_VA + SMU_ARG) assert(!value);
    else if (address == NPU_SMU_VA) {
        if (value == 1) {
            commands[command_count++] = smu_command_value;
            smu_response = smu_fail ? 2 : 1;
            if (smu_command_value == 7 || smu_command_value == 8) dpm_count++;
        }
    } else assert(address == NPU_SRAM_VA + FW_ALIVE && !value);
}
int usleep(useconds_t us) { assert(us == 20000 || us == 10000); sleeps++; return 0; }
int amdxdna_mailbox_init(amdxdna_mailbox_t *m,uintptr_t regs,uint32_t rs,
        uintptr_t sram,uint32_t ss,const uint32_t d[16]) {
    (void)m;
    assert(regs == NPU_REG_VA && rs == REG_SIZE && sram == NPU_SRAM_VA && ss == SRAM_SIZE);
    assert(d[8] == 0x55504e5f);
    return bad_descriptor ? -1 : 0;
}
int amdxdna_mailbox_call(amdxdna_mailbox_t *m,uint32_t op,const uint32_t *request,
        uint32_t size,uint32_t *response,uint32_t capacity) {
    (void)m;
    opcodes[opcode_count++] = op;
    if (op == MSG_RUNTIME_CFG) {
        assert(size == 12 && request[0] >= 1 && request[0] <= 14 && !request[2]);
    } else if (op == MSG_UPDATE_PROP) {
        assert(size == 20 && !request[0] && request[1] == 0xff && !request[2] && request[3] == 30000 && !request[4]);
        quota_count++;
    } else assert(size == 4 && !request[0]);
    memset(response, 0, capacity);
    if (op == MSG_QUERY_FW) {
        assert(capacity == 20);
        response[0] = fw_error ? 1 : 0;
        response[1] = 1; response[2] = 1; response[3] = 2; response[4] = 65;
    } else if (op == MSG_QUERY_AIE) {
        assert(capacity == 8); response[1] = 4 | (2u << 16);
    } else assert(capacity == 4);
    return (int)capacity;
}
static void reset(void) {
    _initialized = _powered = _psp_active = _bound = false;
    present = true; smu_fail = psp_timeout = bad_descriptor = fw_error = false;
    command_count = opcode_count = sleeps = maps = psp_count = dpm_count = quota_count = 0;
    pci_command = 0; protocol_major = 7; protocol_minor = 0;
}
int main(void) {
    reset();
    assert(bsp_amdxdna_fw_start(0x123400000ULL,0x70000) == -1 && !command_count);
    assert(bsp_amdxdna_init() == 0 && maps == 4 && pci_command == 0x406);
    assert(bsp_amdxdna_fw_start(0x123400001ULL,0x70000) == -1 && !command_count);
    assert(bsp_amdxdna_fw_start(0x123400000ULL,0x1000000) == -1 && !command_count);
    assert(bsp_amdxdna_fw_start(0x123400000ULL,0x70001) == -1 && !command_count);
    assert(bsp_amdxdna_fw_start(0x123400000ULL,0x70000) == 0);
    assert(commands[0] == 4 && commands[1] == 3 && commands[2] == 0x101 && commands[3] == 0x102);
    assert(psp_count == 2 && quota_count == 1 && dpm_count == 2 && _bound);
    bsp_amdxdna_versions_t v;
    assert(bsp_amdxdna_query_versions(&v) == 0 && v.fw_major == 1 && v.fw_build == 65 && v.aie_major == 4 && v.aie_minor == 2);
    assert(bsp_amdxdna_fw_stop() == 0 && !_powered && !_psp_active && !_bound);
    assert(commands[command_count - 4] == 0x103 && commands[command_count - 1] == 4);
    assert(bsp_amdxdna_query_versions(&v) == -1);
    reset(); protocol_major = 6; protocol_minor = 12;
    assert(bsp_amdxdna_init() == 0 && bsp_amdxdna_fw_start(0x123400000ULL,0x70000) == 0 && !quota_count);
    assert(bsp_amdxdna_fw_stop() == 0);
    reset(); assert(bsp_amdxdna_init() == 0); psp_timeout = true;
    assert(bsp_amdxdna_fw_start(0x123400000ULL,0x70000) == -1 && _psp_active && !_powered);
    assert(bsp_amdxdna_fw_stop() == -1 && _psp_active);
    psp_timeout = false; assert(bsp_amdxdna_fw_stop() == 0 && !_psp_active);
    reset(); assert(bsp_amdxdna_init() == 0); smu_fail = true;
    assert(bsp_amdxdna_fw_start(0x123400000ULL,0x70000) == -1 && !psp_count && !_powered);
    reset(); assert(bsp_amdxdna_init() == 0); bad_descriptor = true;
    assert(bsp_amdxdna_fw_start(0x123400000ULL,0x70000) == -1 && !_psp_active && !_powered);
    reset(); assert(bsp_amdxdna_init() == 0); fw_error = true;
    assert(bsp_amdxdna_fw_start(0x123400000ULL,0x70000) == -1 && !_bound && !_psp_active);
    reset(); present = false;
    assert(bsp_amdxdna_init() == -1 && !maps);
    puts("PASS: NPU5 BAR high bits/SMU/PSP/alignment/runtime/PASID/quota/query/shutdown/quarantine (host simulation)");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="strix-npu-boot-") as directory:
    root = Path(directory)
    for name, text in headers.items():
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    (root / "boot.c").write_text((bsp / "src/bsp_amdxdna.c").read_text())
    (root / "test.c").write_text(harness)
    binary = root / "test"
    subprocess.run([os.environ.get("CC", "clang"), "-std=c99", "-D_DEFAULT_SOURCE", "-O2", "-g",
                    "-fsanitize=address,undefined", "-Werror=implicit-function-declaration",
                    "-I", str(root), "-I", str(bsp / "include"),
                    "-I", str(repo / "kernel/kernel/include"),
                    str(root / "test.c"), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True, timeout=30)
