/* AMD amdgpu foundation for the Strix Halo Radeon 8060S (1002:1586).
 *
 * Register window, measured on the real machine (aimax, 2026-12-15):
 *   journalctl -k: amdgpu 0000:c6:00.0: register mmio base: 0xA0200000
 *                  amdgpu 0000:c6:00.0: register mmio size: 1048576
 *   /sys/bus/pci/devices/0000:c6:00.0/resource:
 *     BAR0 64-bit prefetchable @0x8000000000  VRAM aperture (48G)
 *     BAR2 64-bit prefetchable @0x90000000    doorbell
 *     BAR5 32-bit non-prefetch @0xa0200000    register MMIO (1M)
 *
 * Linux takes rmmio from BAR5 for every ASIC >= BONAIRE (amdgpu_device.c) and
 * the doorbell from BAR2 (amdgpu_doorbell_mgr.c), so the earlier BAR2-is-MMIO
 * assumption was backwards. In-range registers are read directly at
 * rmmio + reg*4; only registers past rmmio_size go through the NBIO
 * PCIE_INDEX/PCIE_DATA window, whose offsets depend on the NBIO IP version,
 * so out-of-window registers are refused here rather than guessed.
 *
 * VRAM size is mmRCC_CONFIG_MEMSIZE (dword 0xde3, "consistent across all the
 * SOCs" per amdgpu_discovery.c) in MB: the discovery path reads it to locate
 * the TMR, so a wrong value would have kept the real machine from enumerating
 * its IP blocks.
 *
 * No GMC/rings/PSP/DCE: the GUI runs on the UEFI GOP framebuffer via bsp_fb.
 * Polled, no interrupts. */
#include <bsp/bsp_amdgpu.h>
#include <bsp/x86_pio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <unistd.h>
#include <ewoksys/syscall.h>
#include <ewoksys/klog.h>

#define AMDGPU_REG_VA       0x8200400000ULL
#define AMDGPU_REG_WINDOW   0x100000u    /* BAR5 length on this machine */

#define mmRCC_CONFIG_MEMSIZE    0x0de3u  /* VRAM size, MB */
#define mmIP_DISCOVERY_VERSION  0x16a00u
#define mmMP0_SMN_C2PMSG_33     0x16061u
#define mmMM_INDEX             0x0u
#define mmMM_INDEX_HI          0x6u
#define mmMM_DATA              0x1u
#define mmDRIVER_SCRATCH_0      0x94u
#define mmDRIVER_SCRATCH_1      0x95u
#define mmDRIVER_SCRATCH_2      0x96u
#define DISCOVERY_TMR_OFFSET   (64u * 1024u)
#define DISCOVERY_TMR_SIZE     (10u * 1024u)
#define DISCOVERY_SIGNATURE    0x28211407u

#define PCI_CMD_MEM_ENABLE  0x0002
#define PCI_STATUS_CAP_LIST 0x0010
#define PCI_CAP_ID_PM       0x01
#define PCI_PM_CTRL_OFF     0x04
#define PCI_PM_STATE_MASK   0x0003

static volatile uint8_t *_regs;
static bool _present;
static bool _warned_out_of_window;
static uint32_t _vram_mb;
static uint16_t _device_id;
static uint64_t _vram_aperture_base;
static uint64_t _doorbell_base;
static uint64_t _regbar_base;

static uint32_t rd32(uint32_t off) { return *(volatile uint32_t *)(_regs + off); }
static void wr32(uint32_t off, uint32_t v) { *(volatile uint32_t *)(_regs + off) = v; }

static uint32_t pci_cfg_read32(uint8_t bus, uint8_t dev, uint8_t func, uint8_t off) {
    return x86_pci_read32(bus, dev, func, off);
}

static uint32_t pci_cfg_read32_stable(uint8_t bus, uint8_t dev, uint8_t func,
        uint8_t off) {
    return pci_cfg_read32(bus, dev, func, off);
}
static uint16_t pci_cfg_read16(uint8_t bus, uint8_t dev, uint8_t func, uint8_t off) {
    return (uint16_t)(pci_cfg_read32(bus, dev, func, off) >> ((off & 2) * 8));
}
static uint8_t pci_cfg_read8(uint8_t bus, uint8_t dev, uint8_t func, uint8_t off) {
    return (uint8_t)(pci_cfg_read32(bus, dev, func, off) >> ((off & 3) * 8));
}
static void pci_cfg_write16(uint8_t bus, uint8_t dev, uint8_t func, uint8_t off, uint16_t v) {
    x86_pci_write16(bus, dev, func, off, v);
}

static uint64_t pci_bar(uint8_t bus, uint8_t dev, uint8_t func, uint8_t off) {
    uint32_t lo = pci_cfg_read32_stable(bus, dev, func, off);
    if (lo & 1) {
        return 0;                                  /* I/O BAR */
    }
    uint64_t base = lo & ~0xFu;
    if ((lo & 0x6) == 0x4) {
        base |= (uint64_t)pci_cfg_read32_stable(bus, dev, func,
                (uint8_t)(off + 4)) << 32;
    }
    return base;
}

/* MMIO reads on a GPU that firmware left in D3 hang the bus, so refuse to
 * touch BAR5 unless the device reports D0. */
static bool pci_pm_d0(uint8_t bus, uint8_t dev, uint8_t func) {
    if (!(pci_cfg_read16(bus, dev, func, 0x06) & PCI_STATUS_CAP_LIST)) {
        return true;
    }
    uint8_t cap = pci_cfg_read8(bus, dev, func, 0x34);
    for (int i = 0; i < 48 && cap; i++) {
        if (cap < 0x40 || (cap & 3))
            return false;
        if (pci_cfg_read8(bus, dev, func, cap) == PCI_CAP_ID_PM) {
            if (cap > 0xF8)
                return false;
            uint16_t pmcsr = pci_cfg_read16(bus, dev, func, cap + PCI_PM_CTRL_OFF);
            return (pmcsr & PCI_PM_STATE_MASK) == 0;
        }
        cap = pci_cfg_read8(bus, dev, func, cap + 1);
    }
    return cap == 0;
}

static bool reg_in_window(uint32_t reg) {
    if (reg < AMDGPU_REG_WINDOW / 4u) {
        return true;
    }
    if (!_warned_out_of_window) {
        _warned_out_of_window = true;
        klog("amdgpu: register %05x is outside the %u MB BAR5 window; "
             "NBIO indirect access not implemented\n",
             (unsigned)reg, AMDGPU_REG_WINDOW >> 20);
    }
    return false;
}

uint32_t bsp_amdgpu_rreg(uint32_t reg) {
    if (!_present || !reg_in_window(reg)) {
        return 0xffffffffu;
    }
    return rd32(reg * 4u);
}

void bsp_amdgpu_wreg(uint32_t reg, uint32_t v) {
    if (!_present || !reg_in_window(reg)) {
        return;
    }
    wr32(reg * 4u, v);
}

int bsp_amdgpu_init(void) {
    uint64_t reg_bar = 0;
    uint8_t fbus = 0, fdev = 0, ffn = 0;
    bool found = false;
    uint32_t vram;
    uint32_t ip_version;

    if (_present) {
        return 0;
    }

    for (uint32_t bus = 0; bus < 256 && !found; bus++) {
        for (uint32_t dev = 0; dev < 32 && !found; dev++) {
            for (uint32_t fn = 0; fn < 8; fn++) {
                uint32_t id = pci_cfg_read32_stable(bus, dev, fn, 0);
                uint16_t ven = id & 0xFFFF, dev_id = id >> 16;
                uint32_t cls;
                if (ven == 0xFFFF) {
                    if (fn == 0) break;
                    continue;
                }
                if (ven != 0x1002) {
                    continue;
                }
                cls = pci_cfg_read32_stable(bus, dev, fn, 8) >> 16;
                if (cls != 0x0380 && cls != 0x0300) {
                    continue;
                }
                fbus = (uint8_t)bus;
                fdev = (uint8_t)dev;
                ffn = (uint8_t)fn;
                _device_id = dev_id;
                _vram_aperture_base = pci_bar(fbus, fdev, ffn, 0x10);
                _doorbell_base = pci_bar(fbus, fdev, ffn, 0x18);
                reg_bar = pci_bar(fbus, fdev, ffn, 0x24);
                found = true;
                break;
            }
        }
    }
    if (!found) {
        klog("amdgpu: no AMD display controller found\n");
        return -1;
    }
    if (reg_bar == 0) {
        klog("amdgpu: BAR5 register window absent\n");
        return -1;
    }
    if (!pci_pm_d0(fbus, fdev, ffn)) {
        klog("amdgpu: device not in D0; refusing MMIO\n");
        return -1;
    }
    pci_cfg_write16(fbus, fdev, ffn, 0x04,
            pci_cfg_read16(fbus, fdev, ffn, 0x04) | PCI_CMD_MEM_ENABLE);

    if (syscall3(SYS_MEM_MAP_NOCACHE, AMDGPU_REG_VA, (ewokos_addr_t)reg_bar,
            AMDGPU_REG_WINDOW) != (ewokos_addr_t)AMDGPU_REG_VA) {
        klog("amdgpu: BAR5 map failed\n");
        return -1;
    }
    _regs = (volatile uint8_t *)(uintptr_t)AMDGPU_REG_VA;
    _regbar_base = reg_bar;

    vram = rd32(mmRCC_CONFIG_MEMSIZE * 4u);
    if (vram == 0xffffffffu) {
        klog("amdgpu: BAR5 reads back all ones; device not responding\n");
        return -1;
    }
    if (vram == 0) {
        klog("amdgpu: mmRCC_CONFIG_MEMSIZE reads 0 (TMR in system memory)\n");
    }
    ip_version = rd32(mmIP_DISCOVERY_VERSION * 4u);
    _vram_mb = vram;
    _present = true;

    klog("amdgpu: device %04x regbar=%llx doorbell=%llx vram-aperture=%llx "
         "VRAM %u MB ip-discovery %08x (foundation; no accel)\n",
         _device_id, (unsigned long long)reg_bar,
         (unsigned long long)_doorbell_base,
         (unsigned long long)_vram_aperture_base, _vram_mb, ip_version);
    return 0;
}

static void vram_read(uint64_t pos, uint8_t *data, uint32_t size) {
    uint32_t saved_index = rd32(mmMM_INDEX * 4u);
    uint32_t saved_hi = rd32(mmMM_INDEX_HI * 4u);
    uint32_t hi = UINT32_MAX;
    for (uint32_t i = 0; i < size; i += 4, pos += 4) {
        wr32(mmMM_INDEX * 4u, (uint32_t)pos | 0x80000000u);
        /* MM_INDEX uses bit 31 as the access mode, not as an address bit. */
        uint32_t next_hi = (uint32_t)(pos >> 31);
        if (hi != next_hi) {
            wr32(mmMM_INDEX_HI * 4u, next_hi);
            hi = next_hi;
        }
        uint32_t value = rd32(mmMM_DATA * 4u);
        uint32_t bytes = size - i < 4 ? size - i : 4;
        memcpy(data + i, &value, bytes);
    }
    wr32(mmMM_INDEX * 4u, saved_index);
    wr32(mmMM_INDEX_HI * 4u, saved_hi);
}

int32_t bsp_amdgpu_read_discovery(void *data, uint32_t capacity) {
    if (!_present || !data || capacity < 12)
        return -1;
    uint8_t *binary = data;
    bool ready = false;
    for (uint32_t i = 0; i < 2000; i++) {
        if (rd32(mmMP0_SMN_C2PMSG_33 * 4u) & 0x80000000u) {
            ready = true;
            break;
        }
        usleep(1000);
    }
    if (!ready) {
        klog("amdgpu: IFWI readiness timeout\n");
        return -1;
    }
    uint64_t offset = 0;
    uint32_t available = 0;
    uint64_t vram_bytes = (uint64_t)_vram_mb << 20;
    if (vram_bytes >= DISCOVERY_TMR_OFFSET) {
        offset = vram_bytes - DISCOVERY_TMR_OFFSET;
        available = DISCOVERY_TMR_SIZE;
        vram_read(offset, binary, 12);
        uint32_t signature;
        memcpy(&signature, binary, sizeof(signature));
        if (signature != DISCOVERY_SIGNATURE)
            available = 0;
    }
    if (!available) {
        available = rd32(mmDRIVER_SCRATCH_2 * 4u);
        offset = rd32(mmDRIVER_SCRATCH_0 * 4u) |
                ((uint64_t)rd32(mmDRIVER_SCRATCH_1 * 4u) << 32);
        if (available < 12 || available > BSP_AMDGPU_DISCOVERY_MAX_SIZE ||
                !offset || (offset & 3u) || offset > UINT64_MAX - available) {
            klog("amdgpu: no usable discovery TMR; ACPI lookup not implemented\n");
            return -1;
        }
    }
    if (vram_bytes) {
        if (offset >= vram_bytes || available > vram_bytes - offset)
            return -1;
        vram_read(offset, binary, 12);
        uint32_t bytes = binary[10] | ((uint32_t)binary[11] << 8);
        if (bytes < 12 || bytes > available || bytes > capacity)
            return -1;
        vram_read(offset, binary, bytes);
        return bsp_amdgpu_discovery_validate(binary, bytes);
    }
    const ewokos_addr_t va = 0x8200800000ULL;
    uint32_t page_offset = (uint32_t)(offset & 4095u);
    uint32_t map_size = (available + page_offset + 4095u) & ~4095u;
    if (syscall3(SYS_MEM_MAP_NOCACHE, va, offset & ~4095ULL, map_size) != va)
        return -1;
    const volatile uint8_t *tmr = (const volatile uint8_t *)(va + page_offset);
    for (uint32_t i = 0; i < 12; i++)
        binary[i] = tmr[i];
    uint32_t bytes = binary[10] | ((uint32_t)binary[11] << 8);
    int32_t result = -1;
    if (bytes >= 12 && bytes <= available && bytes <= capacity) {
        for (uint32_t i = 12; i < bytes; i++)
            binary[i] = tmr[i];
        result = bsp_amdgpu_discovery_validate(binary, bytes);
    }
    syscall2(SYS_MEM_UNMAP, va, map_size);
    return result;
}

bool bsp_amdgpu_present(void) { return _present; }
uint32_t bsp_amdgpu_vram_mb(void) { return _vram_mb; }
uint64_t bsp_amdgpu_fb_aperture_base(void) { return _vram_aperture_base; }
uint64_t bsp_amdgpu_regbar_base(void) { return _regbar_base; }
uint64_t bsp_amdgpu_doorbell_base(void) { return _doorbell_base; }
