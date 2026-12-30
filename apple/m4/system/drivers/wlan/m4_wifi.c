/*
 * Apple M4 (T8132, Mac mini / MacBook Pro J604) BCM4388 PCIe WiFi transport and 802.11 link driver.
 *
 * Hardware-specific bring-up: SMC port0 power, PCIe root window/BAR setup,
 * BCM4388 DMP/core reset and RTLV-footered firmware download, Apple DART
 * page tables, and the Broadcom PCIe msgbuf control/data rings.
 */
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>

#include "types.h"
#include <bsp/bsp_pci.h>
#include <bsp/bsp_dart.h>
#include <bsp/bsp_m4_dart_shared.h>
#include <ewoksys/dma.h>
#include <ewoksys/klog.h>
#include <ewoksys/syscall.h>
#include <ewoksys/kernel_tic.h>
#include <apple_m4_platform.h>
#include <sysinfo.h>

/* Minimal SMC interface (avoid displayd's private types.h). */
typedef struct smc_dev smc_dev_t;
extern smc_dev_t* smc_init(void);
extern int smc_write_u32(smc_dev_t* smc, uint32_t key, uint32_t value);
extern void smc_release(smc_dev_t* smc);

#include "brcm/command.h"
#include "brcm/firmware.h"
#include "brcm/fweh.h"
#include "brcm/fwil_types.h"
#include "m4_wifi.h"

#define PCI_VENDOR_BROADCOM 0x14e4u
#define PCI_DEVICE_BCM4388  0x4434u

#define ECAM_PHYS   0x1cb0000000ULL
#define ECAM_SIZE   0x01000000u
#define ECAM_VA     0x5a000000ULL
#define BAR0_VA     0x5b000000ULL
#define BAR0_SIZE   0x00008000u
#define BAR2_VA     0x5c000000ULL
#define BAR2_SIZE   0x01000000u

#define BAR0_WINDOW_CFG 0x80u
#define PCIE2_REG_OFF   0x2000u
#define PCIE2_INTMASK       0xc14u
#define PCIE2_MAILBOXINT    0xc30u
#define PCIE2_MAILBOXMASK   0xc34u
#define PCIE2_H2D_MBOX0     0xa20u
#define PCIE2_H2D_MBOX1     0xa24u
#define PCIE2_CONFIGADDR    0x120u
#define PCIE2_CONFIGDATA    0x124u

#define SI_ENUM_BASE        0x18000000u
#define BCMA_CORE_CC        0x0800u
#define BCMA_CORE_PCIE2     0x083cu
#define BCMA_CORE_ARM_CR4   0x083eu
#define BCMA_CORE_ARM_CA7   0x0847u
#define BCMA_CORE_SYS_MEM   0x0849u

#define DMP_DESC_TYPE_MSK    0x0000000F
#define DMP_DESC_EMPTY       0x00000000
#define DMP_DESC_VALID       0x00000001
#define DMP_DESC_COMPONENT   0x00000001
#define DMP_DESC_MASTER_PORT 0x00000003
#define DMP_DESC_ADDRESS     0x00000005
#define DMP_DESC_ADDRSIZE_GT32 0x00000008
#define DMP_DESC_EOT         0x0000000F
#define DMP_COMP_PARTNUM     0x000FFF00
#define DMP_COMP_PARTNUM_S   8
#define DMP_COMP_REVISION    0xFF000000
#define DMP_COMP_REVISION_S  24
#define DMP_COMP_NUM_SWRAP   0x00F80000
#define DMP_COMP_NUM_SWRAP_S 19
#define DMP_COMP_NUM_MWRAP   0x0007C000
#define DMP_COMP_NUM_MWRAP_S 14
#define DMP_SLAVE_ADDR_BASE  0xFFFFF000
#define DMP_SLAVE_TYPE       0x000000C0
#define DMP_SLAVE_TYPE_S     6
#define DMP_SLAVE_TYPE_SLAVE 0
#define DMP_SLAVE_TYPE_SWRAP 2
#define DMP_SLAVE_TYPE_MWRAP 3
#define DMP_SLAVE_SIZE_TYPE  0x00000030
#define DMP_SLAVE_SIZE_TYPE_S 4
#define DMP_SLAVE_SIZE_4K    0
#define DMP_SLAVE_SIZE_8K    1
#define DMP_SLAVE_SIZE_16K   2
#define DMP_SLAVE_SIZE_DESC  3

#define BCMA_IOCTL           0x408u
#define BCMA_IOCTL_CLK       0x0001u
#define BCMA_IOCTL_FGC       0x0002u
#define BCMA_RESET_CTL       0x800u
#define BCMA_RESET_CTL_RESET 0x0001u
#define ARMCR4_BCMA_IOCTL_CPUHALT 0x0020u
#define D11_BCMA_IOCTL_PHYCLOCKEN 0x0004u
#define D11_BCMA_IOCTL_PHYRESET   0x0008u
#define BCMA_CORE_80211      0x0812u

#define INVALID_RAMBASE 0xffffffffu
#define MAX_CORES 24

typedef struct {
    uint16_t id;
    uint16_t rev;
    uint32_t base;
    uint32_t wrap;
} core_t;

static bsp_pci_t _pci;
static bsp_pci_loc_t _loc;
static volatile uint8_t* _regs;
static volatile uint8_t* _tcm;
static core_t _cores[MAX_CORES];
static int _ncores;
static uint32_t _chip, _chiprev;
static uint32_t _rambase = INVALID_RAMBASE, _ramsize;
static uint32_t _shared_addr;
static uint32_t _fwcon_boot_idx;

static uint32_t r32(const volatile void* p) {
    return *(const volatile uint32_t*)p;
}
static void w32(volatile void* p, uint32_t v) {
    *(volatile uint32_t*)p = v;
    __asm__ volatile("dmb oshst" ::: "memory");
}
static uint32_t pci_cfg_read(uint16_t off) {
    return bsp_pci_read32(&_pci, _loc.bus, _loc.dev, _loc.fn, off);
}
static void pci_cfg_write(uint16_t off, uint32_t v) {
    bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn, off, v);
}

static uint32_t buscore_read32(uint32_t addr) {
    pci_cfg_write(BAR0_WINDOW_CFG, addr & ~0xfffu);
    return r32(_regs + (addr & 0xfffu));
}
static void buscore_write32(uint32_t addr, uint32_t val) {
    pci_cfg_write(BAR0_WINDOW_CFG, addr & ~0xfffu);
    w32(_regs + (addr & 0xfffu), val);
}
static uint32_t reg_read(uint32_t core_id, uint32_t off) {
    for (int i = 0; i < _ncores; i++) {
        if (_cores[i].id == core_id)
            return buscore_read32(_cores[i].base + off);
    }
    return 0xffffffffu;
}
static void reg_write(uint32_t core_id, uint32_t off, uint32_t val) {
    for (int i = 0; i < _ncores; i++) {
        if (_cores[i].id == core_id) {
            buscore_write32(_cores[i].base + off, val);
            return;
        }
    }
}
static core_t* core_find(uint16_t id) {
    for (int i = 0; i < _ncores; i++)
        if (_cores[i].id == id)
            return &_cores[i];
    return NULL;
}
static core_t* core_add(uint16_t id, uint32_t base, uint32_t wrap) {
    core_t* c = core_find(id);
    if (c) {
        if (base)
            c->base = base;
        if (wrap)
            c->wrap = wrap;
        return c;
    }
    if (_ncores >= MAX_CORES)
        return NULL;
    c = &_cores[_ncores++];
    memset(c, 0, sizeof(*c));
    c->id = id;
    c->base = base;
    c->wrap = wrap;
    return c;
}
static void select_core(uint32_t coreid) {
    core_t* c = core_find((uint16_t)coreid);
    if (!c)
        return;
    pci_cfg_write(BAR0_WINDOW_CFG, c->base);
    uint32_t rb = pci_cfg_read(BAR0_WINDOW_CFG);
    if (rb != c->base)
        pci_cfg_write(BAR0_WINDOW_CFG, c->base);
}
static uint32_t pcie2_read(uint32_t off) {
    return r32(_regs + PCIE2_REG_OFF + off);
}
static void pcie2_write(uint32_t off, uint32_t v) {
    w32(_regs + PCIE2_REG_OFF + off, v);
}

static uint32_t dmp_desc(uint32_t* erom, uint8_t* type) {
    uint32_t v = buscore_read32(*erom);
    *erom += 4;
    if (type) {
        *type = (uint8_t)(v & DMP_DESC_TYPE_MSK);
        if ((*type & ~DMP_DESC_ADDRSIZE_GT32) == DMP_DESC_ADDRESS)
            *type = DMP_DESC_ADDRESS;
    }
    return v;
}
static int dmp_get_regaddr(uint32_t* erom, uint32_t* regbase, uint32_t* wrapbase) {
    uint8_t desc, stype, sztype, wraptype;
    uint32_t val, szdesc;
    *regbase = 0;
    *wrapbase = 0;
    val = dmp_desc(erom, &desc);
    if (desc == DMP_DESC_MASTER_PORT) {
        wraptype = DMP_SLAVE_TYPE_MWRAP;
    } else if (desc == DMP_DESC_ADDRESS) {
        *erom -= 4;
        wraptype = DMP_SLAVE_TYPE_SWRAP;
    } else {
        *erom -= 4;
        return -1;
    }
    do {
        do {
            val = dmp_desc(erom, &desc);
            if (desc == DMP_DESC_EOT) {
                *erom -= 4;
                return -1;
            }
        } while (desc != DMP_DESC_ADDRESS && desc != DMP_DESC_COMPONENT);
        if (desc == DMP_DESC_COMPONENT) {
            *erom -= 4;
            return 0;
        }
        if (val & DMP_DESC_ADDRSIZE_GT32)
            dmp_desc(erom, NULL);
        sztype = (uint8_t)((val & DMP_SLAVE_SIZE_TYPE) >> DMP_SLAVE_SIZE_TYPE_S);
        if (sztype == DMP_SLAVE_SIZE_DESC) {
            szdesc = dmp_desc(erom, NULL);
            if (szdesc & DMP_DESC_ADDRSIZE_GT32)
                dmp_desc(erom, NULL);
        }
        if (sztype != DMP_SLAVE_SIZE_4K && sztype != DMP_SLAVE_SIZE_8K &&
                sztype != DMP_SLAVE_SIZE_16K)
            continue;
        stype = (uint8_t)((val & DMP_SLAVE_TYPE) >> DMP_SLAVE_TYPE_S);
        if (*regbase == 0 && stype == DMP_SLAVE_TYPE_SLAVE)
            *regbase = val & DMP_SLAVE_ADDR_BASE;
        if (*wrapbase == 0 && stype == wraptype)
            *wrapbase = val & DMP_SLAVE_ADDR_BASE;
    } while (*regbase == 0 || *wrapbase == 0);
    return 0;
}
static int dmp_scan(void) {
    uint8_t dtype = 0;
    uint32_t erom = 0;
    for (int tries = 0; tries < 100; tries++) {
        erom = buscore_read32(SI_ENUM_BASE + 0xfcu);
        if (erom != 0xffffffffu && erom >= SI_ENUM_BASE)
            break;
        usleep(1000);
    }
    slog("m4wlan: eromptr=0x%x\n", erom);
    if (erom == 0xffffffffu || erom < SI_ENUM_BASE)
        return -1;
    int guard = 0;
    while (dtype != DMP_DESC_EOT && guard++ < 4096) {
        uint8_t desc_type = 0;
        uint32_t val = dmp_desc(&erom, &desc_type);
        dtype = desc_type;
        if (!(val & DMP_DESC_VALID) || desc_type == DMP_DESC_EMPTY)
            continue;
        if (desc_type != DMP_DESC_COMPONENT)
            continue;
        uint16_t id = (uint16_t)((val & DMP_COMP_PARTNUM) >> DMP_COMP_PARTNUM_S);
        uint32_t v2 = dmp_desc(&erom, &desc_type);
        dtype = desc_type;
        if ((v2 & DMP_DESC_TYPE_MSK) != DMP_DESC_COMPONENT) {
            slog("m4wlan: bad DMP component after id=0x%x at 0x%x\n", id, erom);
            return -1;
        }
        uint8_t nmw = (uint8_t)((v2 & DMP_COMP_NUM_MWRAP) >> DMP_COMP_NUM_MWRAP_S);
        uint8_t nsw = (uint8_t)((v2 & DMP_COMP_NUM_SWRAP) >> DMP_COMP_NUM_SWRAP_S);
        uint8_t rev = (uint8_t)((v2 & DMP_COMP_REVISION) >> DMP_COMP_REVISION_S);
        if (nmw + nsw == 0 && id != BCMA_CORE_CC)
            continue;
        uint32_t base = 0, wrap = 0;
        if (dmp_get_regaddr(&erom, &base, &wrap) != 0)
            continue;
        core_t* c = core_add(id, base, wrap);
        if (c)
            c->rev = rev;
    }
    return 0;
}

static void ai_coredisable(core_t* core, uint32_t prereset, uint32_t reset) {
    uint32_t r = buscore_read32(core->wrap + BCMA_RESET_CTL);
    if ((r & BCMA_RESET_CTL_RESET) == 0) {
        buscore_write32(core->wrap + BCMA_IOCTL,
                prereset | BCMA_IOCTL_FGC | BCMA_IOCTL_CLK);
        buscore_read32(core->wrap + BCMA_IOCTL);
        buscore_write32(core->wrap + BCMA_RESET_CTL, BCMA_RESET_CTL_RESET);
        usleep(20);
        for (int i = 0; i < 300; i++) {
            if (buscore_read32(core->wrap + BCMA_RESET_CTL) == BCMA_RESET_CTL_RESET)
                break;
            usleep(1);
        }
    }
    buscore_write32(core->wrap + BCMA_IOCTL,
            reset | BCMA_IOCTL_FGC | BCMA_IOCTL_CLK);
    buscore_read32(core->wrap + BCMA_IOCTL);
}
static void ai_resetcore(core_t* core, uint32_t prereset, uint32_t reset,
        uint32_t postreset) {
    ai_coredisable(core, prereset, reset);
    int n = 0;
    while (buscore_read32(core->wrap + BCMA_RESET_CTL) & BCMA_RESET_CTL_RESET) {
        buscore_write32(core->wrap + BCMA_RESET_CTL, 0);
        if (++n > 50)
            break;
        usleep(50);
    }
    buscore_write32(core->wrap + BCMA_IOCTL, postreset | BCMA_IOCTL_CLK);
    buscore_read32(core->wrap + BCMA_IOCTL);
}
static bool core_iscoreup(core_t* c) {
    uint32_t io = buscore_read32(c->wrap + BCMA_IOCTL);
    uint32_t rst = buscore_read32(c->wrap + BCMA_RESET_CTL);
    return ((io & (BCMA_IOCTL_FGC | BCMA_IOCTL_CLK)) == BCMA_IOCTL_CLK) &&
           ((rst & BCMA_RESET_CTL_RESET) == 0);
}

static void chip_set_passive(void) {
    core_t* cpu = core_find(BCMA_CORE_ARM_CR4);
    if (!cpu)
        cpu = core_find(BCMA_CORE_ARM_CA7);
    if (cpu) {
        uint32_t val = buscore_read32(cpu->wrap + BCMA_IOCTL);
        val &= ARMCR4_BCMA_IOCTL_CPUHALT;
        ai_resetcore(cpu, val, ARMCR4_BCMA_IOCTL_CPUHALT,
                ARMCR4_BCMA_IOCTL_CPUHALT);
    }
    core_t* d11 = core_find(BCMA_CORE_80211);
    if (d11)
        ai_resetcore(d11, D11_BCMA_IOCTL_PHYRESET | D11_BCMA_IOCTL_PHYCLOCKEN,
                D11_BCMA_IOCTL_PHYCLOCKEN, D11_BCMA_IOCTL_PHYCLOCKEN);
}

static void pcie_reset_device(void) {
    core_t* pcie2 = core_find(BCMA_CORE_PCIE2);
    core_t* cc = core_find(BCMA_CORE_CC);
    if (!pcie2 || !cc)
        return;
    select_core(BCMA_CORE_PCIE2);
    uint32_t lsc = pci_cfg_read(0xbc);
    pci_cfg_write(0xbc, lsc & ~3u);
    select_core(BCMA_CORE_CC);
    if (cc->rev > 0x40) {
        uint32_t w20 = (pcie2->rev < 0x42) ? 0x90000000u : 0x10000000u;
        uint32_t v = r32(_regs + 0x80);
        w32(_regs + 0x80, (v & 0x0fffffffu) | w20);
        v = r32(_regs + 0x80);
        w32(_regs + 0x80, (v & 0xf0000000u) | 4u);
        usleep(10000);
        uint32_t s = r32(_regs + 0x20);
        w32(_regs + 0x20, s | w20);
    } else {
        w32(_regs + 0x80, 4u);
        usleep(100000);
    }
    select_core(BCMA_CORE_PCIE2);
    pci_cfg_write(0xbc, lsc);
    if (pcie2->rev <= 13) {
        static const uint16_t offs[] = {
            0x04, 0x4c, 0x58, 0x5c, 0x60, 0x64, 0xdc, 0x228, 0x248, 0x4e0, 0x4f4
        };
        for (unsigned i = 0; i < sizeof(offs) / sizeof(offs[0]); i++) {
            pcie2_write(PCIE2_CONFIGADDR, offs[i]);
            uint32_t v = pcie2_read(PCIE2_CONFIGDATA);
            pcie2_write(PCIE2_CONFIGDATA, v);
        }
    }
}

static int chip_get_raminfo(void) {
    core_t* cr4 = core_find(BCMA_CORE_ARM_CR4);
    uint32_t total = 0;
    if (cr4) {
        uint32_t cap = buscore_read32(cr4->base + 0x04);
        uint32_t nab = (cap & 0xf) >> 0;
        uint32_t nbb = (cap & 0xf0) >> 4;
        slog("m4wlan: cr4 base=0x%x rev=%u cap=0x%x banks=%u+%u\n",
                cr4->base, cr4->rev, cap, nab, nbb);
        for (uint32_t i = 0; i < nab + nbb; i++) {
            buscore_write32(cr4->base + 0x40, i);
            uint32_t info = buscore_read32(cr4->base + 0x44);
            uint32_t bsz = (info & 0x7f) + 1;
            uint32_t mult = (info & 0x200) ? 1024 : 8192;
            total += bsz * mult;
        }
    } else {
        core_t* sm = core_find(BCMA_CORE_SYS_MEM);
        if (!sm) {
            slog("m4wlan: no CPU/SYS_MEM core\n");
            return -1;
        }
        if (!core_iscoreup(sm))
            ai_resetcore(sm, 0, 0, 0);
        uint32_t ci = buscore_read32(sm->base + 0x00);
        uint32_t start = 0, nb = 0;
        if (sm->rev > 11) {
            start = (ci >> 24) & 0xffu;
            nb = (ci >> 16) & 0xffu;
        } else {
            nb = (ci & 0xf0u) >> 4;
        }
        slog("m4wlan: sysmem base=0x%x rev=%u coreinfo=0x%x start=%u banks=%u\n",
                sm->base, sm->rev, ci, start, nb);
        for (uint32_t i = 0; i < nb; i++) {
            uint32_t idx = (start + i) & 0xffu;
            buscore_write32(sm->base + 0x10, start == 0 && sm->rev <= 11 ? idx : idx);
            uint32_t bi = buscore_read32(sm->base + 0x40);
            uint32_t bsz = ((bi & 0x7f) + 1) * 8192;
            total += bsz;
        }
    }
    _ramsize = total;
    _rambase = 0x200000;
    slog("m4wlan: ramsize=0x%x rambase=0x%x\n", _ramsize, _rambase);
    return (total > 0 && total <= 4 * 1024 * 1024) ? 0 : -1;
}

static uint32_t* load_file(const char* path, uint32_t* out_len) {
    FILE* f = fopen(path, "rb");
    if (!f) {
        slog("m4wlan: open failed %s\n", path);
        return NULL;
    }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0) {
        fclose(f);
        slog("m4wlan: bad size %d for %s\n", (int)sz, path);
        return NULL;
    }
    uint8_t* b = (uint8_t*)malloc((size_t)sz + 16);
    if (!b) {
        fclose(f);
        return NULL;
    }
    size_t n = fread(b, 1, (size_t)sz, f);
    fclose(f);
    if (n != (size_t)sz) {
        free(b);
        slog("m4wlan: short read %u/%d %s\n", (unsigned)n, (int)sz, path);
        return NULL;
    }
    memset(b + sz, 0, 16);
    *out_len = (uint32_t)sz;
    return (uint32_t*)b;
}

#define NVRAM_MAX 70000
static uint8_t* prep_nvram(const uint8_t* raw, uint32_t raw_len,
        uint32_t* out_len, const uint8_t mac[6]) {
    uint8_t* out = (uint8_t*)calloc(1, NVRAM_MAX);
    if (!out)
        return NULL;
    uint32_t o = 0;
    int have_boardrev = 0;
    const char* p = (const char*)raw;
    const char* end = p + raw_len;
    while (p < end && o + 512 < NVRAM_MAX) {
        const char* nl = NULL;
        for (const char* q = p; q < end; q++) {
            if (*q == '\n') { nl = q; break; }
        }
        const char* le = nl ? nl : end;
        const char* s = p;
        while (le > s && (le[-1] == '\r' || le[-1] == ' ' || le[-1] == '\t'))
            le--;
        uint32_t len = (uint32_t)(le - s);
        if (len > 0 && s[0] != '#') {
            if (len > 8 && memcmp(s, "boardrev=", 9) == 0)
                have_boardrev = 1;
            memcpy(out + o, s, len);
            o += len;
            out[o++] = 0;
        }
        if (!nl)
            break;
        p = nl + 1;
    }
    if (!have_boardrev) {
        const char* br = "boardrev=0xff";
        uint32_t l = (uint32_t)strlen(br);
        memcpy(out + o, br, l);
        o += l;
        out[o++] = 0;
    }
    if (mac && (mac[0] | mac[1] | mac[2] | mac[3] | mac[4] | mac[5])) {
        char mbuf[40];
        int l = snprintf(mbuf, sizeof(mbuf),
                "macaddr=%02x:%02x:%02x:%02x:%02x:%02x",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        if (l > 0) {
            memcpy(out + o, mbuf, (size_t)l);
            o += (uint32_t)l;
            out[o++] = 0;
        }
    }
    uint32_t pad = (o + 1 + 3) & ~3u;
    while (o < pad)
        out[o++] = 0;
    uint32_t token = pad / 4;
    uint32_t enc = ((~token & 0xffffu) << 16) | (token & 0xffffu);
    memcpy(out + pad, &enc, 4);
    *out_len = pad + 4;
    slog("m4wlan: nvram stripped %u -> %u\n", raw_len, *out_len);
    return out;
}

static void add_random_seed(uint32_t* len) {
    uint32_t old = *len;
    if (old < 0x108)
        return;
    uint32_t* tr = (uint32_t*)(_tcm + old - 8);
    w32(tr, 0x100u);
    w32(tr + 1, 0xfeedc0deu);
    *len = old - 0x108;
    uint32_t seed = 0x1234567u ^ _chiprev;
    for (uint32_t i = 0; i < 0x100; i++) {
        seed = seed * 1664525u + 1013904223u;
        _tcm[*len + i] = (uint8_t)(seed >> 24);
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static void rtlv_reserve(uint32_t* len, uint32_t magic, uint32_t plen) {
    uint32_t rounded = (plen + 3u) & ~3u;
    uint32_t old = *len;
    uint32_t newlen = old - 8u - rounded;
    uint32_t enc = (magic == 0xfeedc0deu) ? rounded :
        (rounded | ((~rounded & 0xffffu) << 16));
    w32(_tcm + old - 8, enc);
    w32(_tcm + old - 4, magic);
    *len = newlen;
}

static int fw_download(const uint32_t* fw, uint32_t fw_len,
        const uint32_t* sig, uint32_t sig_len, const uint8_t* nv, uint32_t nv_len) {
    if (_rambase == INVALID_RAMBASE || fw_len + nv_len + 0x1000 > _ramsize) {
        slog("m4wlan: fw too large fw=%u nv=%u ram=0x%x\n", fw_len, nv_len, _ramsize);
        return -1;
    }
    uint32_t resetintr = fw[0];
    /* Target Apple brcmfmac enter-download-state sequence. */
    select_core(BCMA_CORE_PCIE2);
    w32(_regs + 0x2c34u, 0u);
    w32(_regs + 0x2c30u, 0xffffffffu);
    pci_cfg_write(0x94u, 0u);
    pcie2_write(PCIE2_CONFIGADDR, 0x814u);
    pcie2_write(PCIE2_CONFIGDATA, 0xffffffffu);
    memcpy((void*)(uintptr_t)(_tcm + _rambase), fw, fw_len);
    __asm__ volatile("dsb sy" ::: "memory");
    uint32_t end_off = _rambase + _ramsize;
    w32(_tcm + end_off - 4, 0);
    uint32_t nv_off = end_off - nv_len;
    memcpy((void*)(uintptr_t)(_tcm + nv_off), nv, nv_len);
    __asm__ volatile("dsb sy" ::: "memory");

    uint32_t len = nv_off;
    add_random_seed(&len);
    uint32_t L0 = len;
    uint32_t L1 = L0, L2 = 0, L3 = 0;
    int skip_rstvec = 0;
    if (sig) {
        rtlv_reserve(&len, 0xfeedfe51u, sig_len);
        L1 = len;
        rtlv_reserve(&len, 0xfeedfe54u, 0x28u);
        L2 = len;
        rtlv_reserve(&len, 0xfeedfe53u, 0x58u);
        L3 = len;
        uint32_t f0 = (_rambase + fw_len + 0x1003u) & ~3u;
        uint32_t need = f0 + 0x10000u;
        if (need > len) {
            slog("m4wlan: no room for footers need=0x%x len=0x%x\n", need, len);
            return -1;
        }
        uint8_t st[0x58];
        memset(st, 0, sizeof(st));
        uint32_t* f = (uint32_t*)st;
        f[0x20 / 4] = L2;
        f[0x24 / 4] = L1;
        f[0x28 / 4] = _rambase;
        f[0x2c / 4] = _rambase + fw_len;
        f[0x30 / 4] = L1;
        f[0x34 / 4] = L0;
        f[0x38 / 4] = f0;
        f[0x3c / 4] = need;
        memcpy((void*)(uintptr_t)(_tcm + L1), sig, sig_len);
        memset((void*)(uintptr_t)(_tcm + L2), 0, 0x28);
        memcpy((void*)(uintptr_t)(_tcm + L3), st, sizeof(st));
        rtlv_reserve(&len, 0xfeed0e2du, 0);
        skip_rstvec = 1;
        slog("m4wlan: footers L0=0x%x L1=0x%x L2=0x%x L3=0x%x final=0x%x\n",
                L0, L1, L2, L3, len);
    }
    {
        uint32_t gap = _rambase + fw_len;
        if (len > gap)
            memset((void*)(uintptr_t)(_tcm + gap), 0, len - gap);
    }
    __asm__ volatile("dsb sy" ::: "memory");

    if (!skip_rstvec)
        w32(_tcm, resetintr);
    core_t* cpu = core_find(BCMA_CORE_ARM_CR4);
    if (!cpu)
        cpu = core_find(BCMA_CORE_ARM_CA7);
    if (cpu) {
        ai_resetcore(cpu, ARMCR4_BCMA_IOCTL_CPUHALT, 0, 0);
        slog("m4wlan: CPU core 0x%x released\n", cpu->id);
    }
    uint32_t before = r32(_tcm + end_off - 4);
    uint32_t shared = before;
    for (int i = 0; i < 100; i++) {
        usleep(50000);
        shared = r32(_tcm + end_off - 4);
        if (shared != before)
            break;
    }
    slog("m4wlan: shared sentinel 0x%x -> 0x%x\n", before, shared);
    if (shared == before || shared < _rambase ||
            shared >= _rambase + _ramsize) {
        slog("m4wlan: firmware did not start\n");
        return -1;
    }
    uint32_t flags = r32(_tcm + shared);
    uint32_t version = flags & 0xffu;
    _shared_addr = shared;
    slog("m4wlan: shared=0x%x flags=0x%x version=%u\n", shared, flags, version);
    uint16_t maxpost = *(volatile uint16_t*)(_tcm + shared + 0x22);
    uint32_t rxoff = r32(_tcm + shared + 0x24);
    uint32_t htodmb = r32(_tcm + shared + 0x28);
    uint32_t dtohmb = r32(_tcm + shared + 0x2c);
    uint32_t ringinfo = r32(_tcm + shared + 0x30);
    slog("m4wlan: max_rxbufpost=%u rxoff=%u htod=0x%x dtoh=0x%x ringinfo=0x%x\n",
            maxpost, rxoff, htodmb, dtohmb, ringinfo);
    if (version > 5) {
        slog("m4wlan: shared v6: 0x50=0x%x 0x54=0x%x 0x6c=0x%x 0x70=0x%x\n",
                r32(_tcm + shared + 0x50), r32(_tcm + shared + 0x54),
                r32(_tcm + shared + 0x6c), r32(_tcm + shared + 0x70));
    }
    if (ringinfo) {
        uint32_t* ri = (uint32_t*)(_tcm + ringinfo);
        slog("m4wlan: ri ringmem=0x%x h2dw=0x%x h2dr=0x%x d2hw=0x%x d2hr=0x%x\n",
                ri[0], ri[1], ri[2], ri[3], ri[4]);
        slog("m4wlan: ri host=%08x/%08x %08x/%08x %08x/%08x %08x/%08x\n",
                ri[5], ri[6], ri[7], ri[8], ri[9], ri[10], ri[11], ri[12]);
        slog("m4wlan: ri flow=%u sub=%u cmpl=%u\n",
                *(volatile uint16_t*)(_tcm + ringinfo + 0x34),
                *(volatile uint16_t*)(_tcm + ringinfo + 0x36),
                *(volatile uint16_t*)(_tcm + ringinfo + 0x38));
    }
    uint32_t console = r32(_tcm + shared + 0x14);
    slog("m4wlan: shared+14 console=0x%x\n", console);
    if (console && console != 0xffffffffu) {
        uint32_t buf = r32(_tcm + console + 8);
        uint32_t bsz = r32(_tcm + console + 12);
        uint32_t idx = r32(_tcm + console + 16);
        _fwcon_boot_idx = idx;
        slog("m4wlan: console buf=0x%x size=%u idx=%u\n", buf, bsz, idx);
        if (buf && bsz && bsz < 0x10000) {
            char line[128];
            uint32_t li = 0, start = idx > 200 ? idx - 200 : 0;
            for (uint32_t i = start; i < idx; i++) {
                uint8_t c = _tcm[buf + (i % bsz)];
                if (c == '\r')
                    continue;
                if (c == '\n' || li >= sizeof(line) - 1) {
                    line[li] = 0;
                    if (li)
                        slog("m4wlan: fwcon: %s\n", line);
                    li = 0;
                } else {
                    line[li++] = (char)c;
                }
            }
            if (li) {
                line[li] = 0;
                slog("m4wlan: fwcon: %s\n", line);
            }
        }
    }
    return 0;
}


#define DART_WIFI_PHYS 0x490000000ULL
#define DART_WIFI_VA   0x5d000000ULL
#define DART_WIFI_SID  1u
/* High IOVA keeps the device DMA window away from low PCIe decode space. */
#define DART_IOVA_BASE 0x20000000000ULL

#define RING_CTL_SUBMIT  0
#define RING_RX_SUBMIT   1
#define RING_CTL_COMPL   2
#define RING_TX_COMPL    3
#define RING_RX_COMPL    4
#define N_COMMON_RINGS   5

#define MSG_GEN_STATUS          0x1
#define MSG_RING_STATUS         0x2
#define MSG_FLOW_RING_CREATE    0x3
#define MSG_FLOW_RING_CREATE_CMPLT 0x4
#define MSG_FLOW_RING_DELETE    0x5
#define MSG_FLOW_RING_DELETE_CMPLT 0x6
#define MSG_IOCTLPTR_REQ        0x9
#define MSG_IOCTLPTR_REQ_ACK    0xA
#define MSG_IOCTLRESP_BUF_POST  0xB
#define MSG_IOCTL_CMPLT         0xC
#define MSG_EVENT_BUF_POST      0xD
#define MSG_WL_EVENT            0xE
#define MSG_TX_POST             0xF
#define MSG_TX_STATUS           0x10
#define MSG_RX_BUF_POST         0x11
#define MSG_RX_CMPLT            0x12

typedef struct {
    uint8_t msgtype, ifidx, flags, rsvd0;
    uint32_t request_id;
} __attribute__((packed)) msg_hdr_t;

typedef struct {
    uint32_t lo, hi;
} __attribute__((packed)) bufaddr_t;

typedef struct {
    msg_hdr_t h;
    uint16_t host_buf_len;
    uint16_t rsvd0[3];
    bufaddr_t host_buf;
    uint32_t rsvd1[4];
} __attribute__((packed)) rx_ctrl_post_t;

typedef struct {
    msg_hdr_t h;
    uint16_t meta_len;
    uint16_t data_len;
    uint32_t rsvd0;
    bufaddr_t meta;
    bufaddr_t data;
} __attribute__((packed)) rx_data_post_t;

typedef struct {
    msg_hdr_t h;
    uint32_t cmd;
    uint16_t trans_id;
    uint16_t in_len;
    uint16_t out_len;
    uint16_t rsvd0[3];
    bufaddr_t req;
    uint32_t rsvd1[2];
} __attribute__((packed)) ioctl_req_t;

typedef struct {
    msg_hdr_t h;
    uint16_t status;
    uint16_t flow_ring_id;
    uint16_t resp_len;
    uint16_t trans_id;
    uint32_t cmd;
    uint32_t rsvd0;
} __attribute__((packed)) ioctl_resp_t;

typedef struct {
    msg_hdr_t h;
    uint16_t status;
    uint16_t flow_ring_id;
    uint16_t event_len;
    uint16_t seq;
    uint16_t rsvd0[4];
} __attribute__((packed)) rx_event_t;

typedef struct {
    msg_hdr_t h;
    uint16_t flow_ring_id;
    uint16_t reason;
    uint32_t rsvd0[7];
} __attribute__((packed)) flow_delete_t;

typedef struct {
    msg_hdr_t h;
    uint8_t da[6];
    uint8_t sa[6];
    uint8_t tid;
    uint8_t if_flags;
    uint16_t flow_ring_id;
    uint8_t tc;
    uint8_t priority;
    uint16_t int_vector;
    uint16_t max_items;
    uint16_t len_item;
    bufaddr_t flow_ring_addr;
} __attribute__((packed)) flow_create_t;

typedef struct {
    msg_hdr_t h;
    uint8_t txhdr[14];
    uint8_t flags;
    uint8_t seg_cnt;
    bufaddr_t meta;
    bufaddr_t data;
    uint16_t meta_len;
    uint16_t data_len;
    uint32_t rsvd0;
} __attribute__((packed)) tx_post_t;

typedef struct {
    uint16_t r_ptr, w_ptr, depth, item_len;
    uint8_t* buf;
    uint64_t iova;
    uint32_t w_idx_addr, r_idx_addr;
    int id;
} mring_t;

struct dhi_ringinfo {
    uint32_t ringmem;
    uint32_t h2d_w_idx_ptr;
    uint32_t h2d_r_idx_ptr;
    uint32_t d2h_w_idx_ptr;
    uint32_t d2h_r_idx_ptr;
    bufaddr_t h2d_w_idx_hostaddr;
    bufaddr_t h2d_r_idx_hostaddr;
    bufaddr_t d2h_w_idx_hostaddr;
    bufaddr_t d2h_r_idx_hostaddr;
    uint16_t max_flowrings;
    uint16_t max_submissionrings;
    uint16_t max_completionrings;
    uint16_t pad;
} __attribute__((packed));

struct dart_ref {
    int inited;
};
static struct dart_ref _dart;
static uint32_t _flags, _version, _dma_idx_sz;
static uint16_t _max_rxbufpost;
static uint32_t _rx_dataoffset, _htod_mb, _dtoh_mb, _ring_info_addr;
static uint32_t _idx_off;
static uint8_t* _idxbuf;
static uint64_t _idx_iova;
static uint32_t _idx_size;
static mring_t _rings[N_COMMON_RINGS];
static uint16_t _max_flowrings, _max_submissionrings, _max_completionrings;
static uint32_t _flow_w_idx_base, _flow_r_idx_base;

#define MAX_PKTS 2048
typedef struct {
    uint8_t* va;
    uint64_t iova;
    uint32_t size;
    int used;
} pkt_t;
static pkt_t _pkts[MAX_PKTS];
static int _pkt_next;
static uint8_t* _ioctbuf;
static uint64_t _ioctbuf_iova;
static uint32_t _reqid;
static volatile int _ioctl_done;
static volatile int _ioctl_waiting;
static int _ioctl_status;
static uint32_t _ioctl_resp_pktid;
static uint16_t _ioctl_resp_len;

#define TX_PKT_NUM 32
typedef struct {
    uint8_t* va;
    uint64_t iova;
    int used;
} txpkt_t;
static txpkt_t _txpkts[TX_PKT_NUM];

#define FLOW_ITEMS 512
#define FLOW_ITEM_SZ 48
#define FLOW_ID 2
static uint8_t* _flow_buf;
static uint64_t _flow_buf_iova;
static volatile int _flow_open;
static volatile int _flow_creating;
static volatile int _flow_failed;
static uint32_t _flow_req_ms;
static uint32_t _flow_retry_ms;
static uint32_t _flow_w_idx, _flow_r_idx;
static uint16_t _flow_w, _flow_r;

#define TXQ_FRAMES 128
#define RXQ_FRAMES 64
#define FRAME_MAX 1600
typedef struct {
    int len;
    uint8_t data[FRAME_MAX];
} frame_slot_t;
static frame_slot_t _txq[TXQ_FRAMES];
static int _txq_head, _txq_tail, _txq_count;
static frame_slot_t _rxq[RXQ_FRAMES];
static int _rxq_head, _rxq_tail, _rxq_count;
static pthread_mutex_t _tx_mutex;
static pthread_mutex_t _rx_mutex;
static pthread_mutex_t _state_mutex;

/* link / scan / event state */
enum { LINK_IDLE = 0, LINK_SCANNING = 1, LINK_CONNECTING = 2, LINK_CONNECTED = 3 };
static volatile int _link_state;
static volatile int _scan_done;
static volatile int _conn_done;
static volatile int _conn_ok;
static volatile uint32_t _last_event, _last_status, _last_reason;
static volatile int _last_error;
static char _state_reason[64];
static struct m4_ap_info _aps[M4_WIFI_MAX_APS];
static int _ap_count;
static uint32_t _self_teardown_ms;

static int dart_alloc(uint32_t size, uint8_t** va_out, uint64_t* iova_out) {
    if (!_dart.inited)
        return -1;
    uint32_t sz = (size + 0x3fffu) & ~0x3fffu;
    if (sz == 0)
        sz = 0x4000;
    ewokos_addr_t v = dma_alloc(sz);
    if (!v)
        return -1;
    ewokos_addr_t p = dma_phy_addr(v);
    if (!p || (p & 0x3fffu)) {
        dma_free(v);
        return -1;
    }
    memset((void*)(uintptr_t)v, 0, sz);
    uint64_t iov = 0;
    if (bsp_m4_dart_shared_alloc_iova(sz, false, &iov) != 0 ||
            bsp_m4_dart_shared_map(iov, p, sz) != 0) {
        slog("wland: dart map failed sz=%u pa=0x%lx iova=0x%lx\n",
                sz, (unsigned long)p, (unsigned long)iov);
        dma_free(v);
        return -1;
    }
    *va_out = (uint8_t*)(uintptr_t)v;
    *iova_out = iov;
    return 0;
}

static int pkt_alloc(uint32_t size, uint8_t** va, uint64_t* iova) {
    for (int i = 0; i < MAX_PKTS; i++) {
        int idx = (_pkt_next + i) % MAX_PKTS;
        if (_pkts[idx].used)
            continue;
        uint8_t* v = NULL;
        uint64_t iov = 0;
        if (dart_alloc(size, &v, &iov) != 0)
            return -1;
        _pkts[idx].va = v;
        _pkts[idx].iova = iov;
        _pkts[idx].size = size;
        _pkts[idx].used = 1;
        _pkt_next = (idx + 1) % MAX_PKTS;
        *va = v;
        *iova = iov;
        return idx;
    }
    return -1;
}

static void pkt_free(int id) {
    if (id >= 0 && id < MAX_PKTS)
        _pkts[id].used = 0;
}

static uint16_t idx_read(uint32_t off) {
    if (_dma_idx_sz)
        return *(volatile uint16_t*)(_idxbuf + off);
    return *(volatile uint16_t*)(_tcm + off);
}
static void idx_write(uint32_t off, uint16_t v) {
    if (_dma_idx_sz)
        *(volatile uint16_t*)(_idxbuf + off) = v;
    else
        *(volatile uint16_t*)(_tcm + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}
static void pcie_reg_w32(uint32_t off, uint32_t v) {
    w32(_regs + off, v);
}
static void ring_bell(void) {
    uint32_t off = (_flags & 0x80000000u) ? 0x2a20u : 0x2140u;
    pcie_reg_w32(off, 1u);
}
static int ring_reserve(mring_t* r, void** out) {
    uint16_t rp = idx_read(r->r_idx_addr);
    r->r_ptr = rp;
    uint16_t avail;
    if (r->r_ptr <= r->w_ptr)
        avail = (uint16_t)(r->depth - r->w_ptr + r->r_ptr);
    else
        avail = (uint16_t)(r->r_ptr - r->w_ptr);
    if (avail <= 1)
        return -1;
    *out = r->buf + (uint32_t)r->w_ptr * r->item_len;
    r->w_ptr++;
    if (r->w_ptr == r->depth)
        r->w_ptr = 0;
    return 0;
}
static void ring_commit(mring_t* r) {
    idx_write(r->w_idx_addr, r->w_ptr);
    ring_bell();
}
static uint16_t d2h_pending(mring_t* r) {
    uint16_t w = idx_read(r->w_idx_addr);
    if (w >= r->r_ptr)
        return (uint16_t)(w - r->r_ptr);
    return (uint16_t)(r->depth - r->r_ptr);
}
static void d2h_advance(mring_t* r, uint16_t n) {
    r->r_ptr = (uint16_t)(r->r_ptr + n);
    if (r->r_ptr >= r->depth)
        r->r_ptr = (uint16_t)(r->r_ptr - r->depth);
    idx_write(r->r_idx_addr, r->r_ptr);
}

static int post_ctrl_buf(uint8_t msgtype, int pktid) {
    void* p = NULL;
    if (ring_reserve(&_rings[RING_CTL_SUBMIT], &p) != 0)
        return -1;
    rx_ctrl_post_t* m = (rx_ctrl_post_t*)p;
    memset(m, 0, sizeof(*m));
    m->h.msgtype = msgtype;
    m->h.request_id = (uint32_t)pktid;
    m->host_buf_len = 8192;
    m->host_buf.lo = (uint32_t)(_pkts[pktid].iova & 0xffffffffu);
    m->host_buf.hi = (uint32_t)(_pkts[pktid].iova >> 32);
    return 0;
}

static int post_rx_data(int pktid) {
    void* p = NULL;
    if (ring_reserve(&_rings[RING_RX_SUBMIT], &p) != 0)
        return -1;
    rx_data_post_t* m = (rx_data_post_t*)p;
    memset(m, 0, sizeof(*m));
    m->h.msgtype = MSG_RX_BUF_POST;
    m->h.request_id = (uint32_t)pktid;
    m->data_len = 2048;
    m->data.lo = (uint32_t)(_pkts[pktid].iova & 0xffffffffu);
    m->data.hi = (uint32_t)(_pkts[pktid].iova >> 32);
    return 0;
}

static void repost_event_buf(int pktid) {
    if (post_ctrl_buf(MSG_EVENT_BUF_POST, pktid) == 0)
        ring_commit(&_rings[RING_CTL_SUBMIT]);
}

static void repost_ioctl_buf(int pktid) {
    if (post_ctrl_buf(MSG_IOCTLRESP_BUF_POST, pktid) == 0)
        ring_commit(&_rings[RING_CTL_SUBMIT]);
}

static void repost_rx_data(int pktid) {
    if (post_rx_data(pktid) == 0)
        ring_commit(&_rings[RING_RX_SUBMIT]);
}

/* ---------------- scan result helpers ---------------- */

#define DOT11_CAP_ESS        0x0001
#define DOT11_CAP_IBSS       0x0002
#define DOT11_CAP_PRIVACY    0x0010
#define WLAN_EID_RSN         48
#define WLAN_EID_VENDOR_SPECIFIC 221

struct scan_sec {
    bool privacy, has_wpa, has_wpa2, has_wpa3;
    bool has_psk, has_eap, has_sae, has_owe;
    bool has_ccmp, has_tkip, has_wep;
};

static const char* scan_network_type(const struct brcmf_bss_info_le* info) {
    uint16_t cap = le16_to_cpu(info->capability);
    if (cap & DOT11_CAP_ESS)
        return "infra";
    if (cap & DOT11_CAP_IBSS)
        return "adhoc";
    return "unknown";
}

static void scan_note_cipher(struct scan_sec* sec, const uint8_t* suite, bool rsn) {
    if (!sec || !suite)
        return;
    if (rsn) {
        if (suite[0] != 0x00 || suite[1] != 0x0f || suite[2] != 0xac)
            return;
    } else {
        if (suite[0] != 0x00 || suite[1] != 0x50 || suite[2] != 0xf2)
            return;
    }
    uint8_t type = suite[3];
    if (type == 2)
        sec->has_tkip = true;
    else if (type == 4 || type == 8 || type == 9)
        sec->has_ccmp = true;
    else if (type == 1 || type == 5)
        sec->has_wep = true;
}

static void scan_note_akm(struct scan_sec* sec, const uint8_t* suite, bool rsn) {
    if (!sec || !suite)
        return;
    if (rsn) {
        if (suite[0] != 0x00 || suite[1] != 0x0f || suite[2] != 0xac)
            return;
    } else {
        if (suite[0] != 0x00 || suite[1] != 0x50 || suite[2] != 0xf2)
            return;
    }
    uint8_t type = suite[3];
    if (type == 1)
        sec->has_eap = true;
    else if (type == 2)
        sec->has_psk = true;
    else if (type == 8)
        sec->has_sae = true;
    else if (type == 18)
        sec->has_owe = true;
}

static void scan_parse_rsn(const uint8_t* data, uint8_t len, struct scan_sec* sec) {
    if (!sec || !data || len < 8)
        return;
    sec->has_wpa2 = true;
    const uint8_t* pos = data + 2;
    const uint8_t* end = data + len;
    if (pos + 4 > end)
        return;
    scan_note_cipher(sec, pos, true);
    pos += 4;
    if (pos + 2 > end)
        return;
    uint16_t count = (uint16_t)(pos[0] | (pos[1] << 8));
    pos += 2;
    while (count-- > 0 && pos + 4 <= end) {
        scan_note_cipher(sec, pos, true);
        pos += 4;
    }
    if (pos + 2 > end)
        return;
    count = (uint16_t)(pos[0] | (pos[1] << 8));
    pos += 2;
    while (count-- > 0 && pos + 4 <= end) {
        scan_note_akm(sec, pos, true);
        pos += 4;
    }
    if (sec->has_sae || sec->has_owe)
        sec->has_wpa3 = true;
}

static void scan_parse_wpa(const uint8_t* data, uint8_t len, struct scan_sec* sec) {
    if (!sec || !data || len < 12)
        return;
    if (data[0] != 0x00 || data[1] != 0x50 || data[2] != 0xf2 || data[3] != 0x01)
        return;
    sec->has_wpa = true;
    const uint8_t* pos = data + 6;
    const uint8_t* end = data + len;
    if (pos + 4 > end)
        return;
    scan_note_cipher(sec, pos, false);
    pos += 4;
    if (pos + 2 > end)
        return;
    uint16_t count = (uint16_t)(pos[0] | (pos[1] << 8));
    pos += 2;
    while (count-- > 0 && pos + 4 <= end) {
        scan_note_cipher(sec, pos, false);
        pos += 4;
    }
    if (pos + 2 > end)
        return;
    count = (uint16_t)(pos[0] | (pos[1] << 8));
    pos += 2;
    while (count-- > 0 && pos + 4 <= end) {
        scan_note_akm(sec, pos, false);
        pos += 4;
    }
}

static void scan_describe_security(const struct brcmf_bss_info_le* info,
        char* auth, int auth_len, char* cipher, int cipher_len) {
    struct scan_sec sec;
    memset(&sec, 0, sizeof(sec));
    if (auth && auth_len > 0)
        auth[0] = 0;
    if (cipher && cipher_len > 0)
        cipher[0] = 0;
    if (!info || !auth || !cipher)
        return;
    uint16_t capability = le16_to_cpu(info->capability);
    sec.privacy = (capability & DOT11_CAP_PRIVACY) != 0;
    uint16_t ie_offset = le16_to_cpu(info->ie_offset);
    uint32_t ie_length = le32_to_cpu(info->ie_length);
    uint32_t info_length = le32_to_cpu(info->length);
    if (ie_length > 0 && ie_offset < info_length &&
            (uint32_t)ie_offset + ie_length <= info_length) {
        const uint8_t* pos = ((const uint8_t*)info) + ie_offset;
        const uint8_t* end = pos + ie_length;
        while (pos + 2 <= end) {
            uint8_t id = pos[0];
            uint8_t len = pos[1];
            pos += 2;
            if (pos + len > end)
                break;
            if (id == WLAN_EID_RSN)
                scan_parse_rsn(pos, len, &sec);
            else if (id == WLAN_EID_VENDOR_SPECIFIC)
                scan_parse_wpa(pos, len, &sec);
            pos += len;
        }
    }
    if (!sec.privacy && !sec.has_wpa && !sec.has_wpa2 && !sec.has_wpa3)
        snprintf(auth, auth_len, "open");
    else if (sec.has_wpa3)
        snprintf(auth, auth_len, "%s", sec.has_sae ? "wpa3-sae" : "wpa3-owe");
    else if (sec.has_wpa2 && sec.has_wpa)
        snprintf(auth, auth_len, "%s", sec.has_psk ? "wpa/wpa2-psk" : "wpa/wpa2");
    else if (sec.has_wpa2)
        snprintf(auth, auth_len, "%s", sec.has_psk ? "wpa2-psk" : "wpa2");
    else if (sec.has_wpa)
        snprintf(auth, auth_len, "%s", sec.has_psk ? "wpa-psk" : "wpa");
    else if (sec.privacy)
        snprintf(auth, auth_len, "wep");
    else
        snprintf(auth, auth_len, "unknown");

    if (sec.has_ccmp && sec.has_tkip)
        snprintf(cipher, cipher_len, "ccmp/tkip");
    else if (sec.has_ccmp)
        snprintf(cipher, cipher_len, "ccmp");
    else if (sec.has_tkip)
        snprintf(cipher, cipher_len, "tkip");
    else if (sec.has_wep || (sec.privacy && !sec.has_wpa && !sec.has_wpa2 && !sec.has_wpa3))
        snprintf(cipher, cipher_len, "wep");
    else if (!sec.privacy)
        snprintf(cipher, cipher_len, "none");
    else
        snprintf(cipher, cipher_len, "unknown");
}

static void scan_cache_store(const struct brcmf_bss_info_le* info) {
    if (!info)
        return;
    uint8_t ssid_len = info->SSID_len;
    if (ssid_len > sizeof(info->SSID))
        ssid_len = sizeof(info->SSID);
    if (ssid_len == 0)
        return;
    char ssid[sizeof(info->SSID) + 1];
    memcpy(ssid, info->SSID, ssid_len);
    ssid[ssid_len] = 0;
    char auth[24], cipher[16];
    scan_describe_security(info, auth, sizeof(auth), cipher, sizeof(cipher));
    const char* type = scan_network_type(info);
    uint8_t channel = info->ctl_ch;
    if (!channel)
        channel = (uint8_t)(le16_to_cpu(info->chanspec) & 0xff);
    int16_t rssi = (int16_t)le16_to_cpu(info->RSSI);

    pthread_mutex_lock(&_state_mutex);
    int slot = -1;
    for (int i = 0; i < _ap_count; i++) {
        if (memcmp(_aps[i].bssid, info->BSSID, 6) == 0) {
            slot = i;
            break;
        }
    }
    if (slot < 0) {
        if (_ap_count >= M4_WIFI_MAX_APS) {
            pthread_mutex_unlock(&_state_mutex);
            return;
        }
        slot = _ap_count++;
    }
    memset(&_aps[slot], 0, sizeof(_aps[slot]));
    snprintf(_aps[slot].ssid, sizeof(_aps[slot].ssid), "%s", ssid);
    memcpy(_aps[slot].bssid, info->BSSID, 6);
    _aps[slot].channel = channel;
    _aps[slot].rssi = rssi;
    snprintf(_aps[slot].type, sizeof(_aps[slot].type), "%s", type);
    snprintf(_aps[slot].auth, sizeof(_aps[slot].auth), "%s", auth);
    snprintf(_aps[slot].cipher, sizeof(_aps[slot].cipher), "%s", cipher);
    pthread_mutex_unlock(&_state_mutex);
}

/* ---------------- firmware event handling ---------------- */

static uint32_t be32r(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}
static uint16_t be16r(const uint8_t* p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static void log_fwcon_new(void) {
    uint32_t con = r32(_tcm + _shared_addr + 0x14);
    if (!con || con == 0xffffffffu)
        return;
    uint32_t buf = r32(_tcm + con + 8);
    uint32_t bsz = r32(_tcm + con + 12);
    uint32_t idx = r32(_tcm + con + 16);
    if (!buf || !bsz || bsz >= 0x10000)
        return;
    uint32_t start = _fwcon_boot_idx;
    if (idx < start || idx - start > bsz)
        start = idx > bsz ? idx - bsz : 0;
    if (idx - start > 1024)
        start = idx - 1024;
    char line[160];
    uint32_t li = 0;
    for (uint32_t i = start; i < idx; i++) {
        uint8_t c = _tcm[buf + (i % bsz)];
        if (c == '\r')
            continue;
        if (c == '\n' || li >= sizeof(line) - 1) {
            line[li] = 0;
            if (li)
                slog("wland: fwcon: %s\n", line);
            li = 0;
        } else {
            line[li++] = (char)c;
        }
    }
    if (li) {
        line[li] = 0;
        slog("wland: fwcon: %s\n", line);
    }
    _fwcon_boot_idx = idx;
}

/*
 * connect() always starts with escan abort + BRCMF_C_DISASSOC, and every
 * dcmd pumps service_d2h() while waiting for its completion. Verdicts of
 * the PREVIOUS join aborted by that teardown (SET_SSID status=ABORT,
 * deauth, link down) are therefore delivered inside the new attempt's
 * CONNECTING window and used to kill the new join before its own verdict
 * arrives -- a self-perpetuating "join failed status=4" loop. Ignore
 * failure/link-loss events inside a short window after our own teardown;
 * the new join's definitive verdict arrives later, and the connect
 * timeout still bounds a genuinely dead attempt. Same guard as the
 * raspix/raspi5 brcmf_self_disassoc_active() fix.
 */
#define SELF_TEARDOWN_WINDOW_MS 3000u
static int self_teardown_active(void) {
    return _self_teardown_ms != 0 &&
        (kernel_tic_ms(0) - _self_teardown_ms) < SELF_TEARDOWN_WINDOW_MS;
}

static void handle_fw_event(const uint8_t* data, uint32_t len) {
    if (len < 72) {
        slog("wland: short event len=%u\n", len);
        return;
    }
    const uint8_t* m = data + 24; /* after eth(14) + brcm_ethhdr(10) */
    uint16_t flags = be16r(m);
    uint32_t event_code = be32r(m + 4);
    uint32_t status = be32r(m + 8);
    uint32_t reason = be32r(m + 12);
    uint32_t datalen = be32r(m + 20);
    const uint8_t* evdata = data + 72;
    uint32_t avail = len > 72 ? len - 72 : 0;
    if (datalen > avail)
        datalen = avail;

    _last_event = event_code;
    _last_status = status;
    _last_reason = reason;

    if (event_code == 69 /* ESCAN_RESULT */) {
        if (status != 8 /* BRCMF_E_STATUS_PARTIAL */) {
            _scan_done = 1;
            slog("wland: escan complete status=%u ap=%d\n", status, _ap_count);
            return;
        }
        if (datalen < WL_ESCAN_RESULTS_FIXED_SIZE)
            return;
        const struct brcmf_escan_result_le* res =
            (const struct brcmf_escan_result_le*)evdata;
        uint32_t buflen = le32_to_cpu(res->buflen);
        uint32_t count = le16_to_cpu(res->bss_count);
        const uint8_t* pos = (const uint8_t*)&res->bss_info_le;
        const uint8_t* end = evdata + datalen;
        (void)buflen;
        for (uint32_t i = 0; i < count; i++) {
            if (pos + sizeof(struct brcmf_bss_info_le) > end)
                break;
            const struct brcmf_bss_info_le* info =
                (const struct brcmf_bss_info_le*)pos;
            uint32_t length = le32_to_cpu(info->length);
            if (length < sizeof(struct brcmf_bss_info_le) ||
                    pos + length > end)
                break;
            scan_cache_store(info);
            pos += length;
        }
    } else if (event_code == 26 /* SCAN_COMPLETE */) {
        _scan_done = 1;
    } else if ((event_code == 0 /* SET_SSID */ || event_code == 7 /* ASSOC */) &&
            status == 0) {
        if (_link_state == LINK_CONNECTING) {
            _link_state = LINK_CONNECTED;
            _conn_ok = 1;
            _conn_done = 1;
            snprintf(_state_reason, sizeof(_state_reason), "connected");
            slog("wland: event set_ssid/assoc success\n");
        }
    } else if (event_code == 16 /* LINK */) {
        if (status == 0 && (flags & 0x01)) {
            if (_link_state == LINK_CONNECTING) {
                _link_state = LINK_CONNECTED;
                _conn_ok = 1;
                _conn_done = 1;
                snprintf(_state_reason, sizeof(_state_reason), "connected");
                slog("wland: link up\n");
            }
        } else if (status != 0) {
            /* Link loss only on a live session. During CONNECTING a link
             * failure/down is a byproduct of our own DISASSOC teardown or
             * of the firmware supplicant's internal retries; aborting the
             * join on it killed every auto-connect (raspix/raspi5 loop). */
            if (_link_state == LINK_CONNECTED && !self_teardown_active()) {
                _link_state = LINK_IDLE;
                snprintf(_state_reason, sizeof(_state_reason),
                        "link down status=%u", status);
                slog("wland: link down %u\n", status);
            }
        }
    } else if (event_code == 3 /* AUTH */ ||
            event_code == 0 /* SET_SSID */ ||
            event_code == 7 /* ASSOC */) {
        if (status != 0) {
            /* Definitive join verdict -- but not while the self-teardown
             * guard is active: a SET_SSID status=ABORT delivered there
             * belongs to the PREVIOUS join our own escan abort/DISASSOC
             * just cancelled, not to the join in flight. */
            if (_link_state == LINK_CONNECTING && !self_teardown_active()) {
                _conn_ok = 0;
                _conn_done = 1;
                _last_error = -EBADE;
                _link_state = LINK_IDLE;
                snprintf(_state_reason, sizeof(_state_reason),
                        "join failed ev=%u status=%u", event_code, status);
                slog("wland: join failed ev=%u status=%u\n", event_code, status);
            }
        }
    } else if (event_code == 5 || event_code == 6 ||
            event_code == 11 || event_code == 12) {
        /* Only a live session loses the link here. While CONNECTING these
         * events are normal join byproducts: our own DISASSOC teardown, or
         * the AP answering deauth reason 2 mid-handshake while the firmware
         * supplicant retries auth internally. The definitive join verdict
         * is the failure-status event above plus the connect timeout. */
        if (_link_state == LINK_CONNECTED && !self_teardown_active()) {
            _link_state = LINK_IDLE;
            snprintf(_state_reason, sizeof(_state_reason),
                    "disconnected ev=%u reason=%u", event_code, reason);
            slog("wland: disconnected ev=%u reason=%u\n", event_code, reason);
        }
    } else if (event_code == 19 /* ROAM */ && status == 0 &&
            _link_state == LINK_CONNECTED) {
        /* keep connected */
    }
}

static void handle_d2h_msg(void* msg) {
    msg_hdr_t* h = (msg_hdr_t*)msg;
    uint8_t type = h->msgtype;
    if (type == MSG_IOCTL_CMPLT) {
        ioctl_resp_t* r = (ioctl_resp_t*)msg;
        _ioctl_status = (int16_t)r->status;
        _ioctl_resp_pktid = h->request_id;
        _ioctl_resp_len = r->resp_len;
        _ioctl_done = 1;
        if (!_ioctl_waiting) {
            if (_ioctl_resp_pktid < MAX_PKTS && _pkts[_ioctl_resp_pktid].used)
                repost_ioctl_buf((int)_ioctl_resp_pktid);
            else if (_ioctl_resp_len == 0 &&
                    _ioctl_resp_pktid < MAX_PKTS && _pkts[_ioctl_resp_pktid].used)
                repost_ioctl_buf((int)_ioctl_resp_pktid);
        }
    } else if (type == MSG_WL_EVENT) {
        rx_event_t* ev = (rx_event_t*)msg;
        uint32_t pktid = h->request_id;
        uint16_t elen = ev->event_len;
        if (pktid < MAX_PKTS && _pkts[pktid].used) {
            if (elen > _pkts[pktid].size)
                elen = (uint16_t)_pkts[pktid].size;
            handle_fw_event(_pkts[pktid].va, elen);
            repost_event_buf((int)pktid);
        }
    } else if (type == MSG_RX_CMPLT) {
        uint32_t pktid = h->request_id;
        const uint8_t* raw = (const uint8_t*)msg;
        uint16_t data_len = (uint16_t)(raw[14] | (raw[15] << 8));
        uint16_t data_offset = (uint16_t)(raw[16] | (raw[17] << 8));
        uint16_t flags = (uint16_t)(raw[18] | (raw[19] << 8));
        if (pktid < MAX_PKTS && _pkts[pktid].used) {
            uint16_t off = data_offset ? data_offset : (uint16_t)_rx_dataoffset;
            if ((flags & 0x07) != 0x02 && data_len > 0 &&
                    (uint32_t)off + data_len <= _pkts[pktid].size) {
                pthread_mutex_lock(&_rx_mutex);
                if (_rxq_count < RXQ_FRAMES) {
                    int slot = _rxq_tail;
                    int len = data_len > FRAME_MAX ? FRAME_MAX : data_len;
                    _rxq[slot].len = len;
                    memcpy(_rxq[slot].data, _pkts[pktid].va + off, len);
                    _rxq_tail = (_rxq_tail + 1) % RXQ_FRAMES;
                    _rxq_count++;
                }
                pthread_mutex_unlock(&_rx_mutex);
            }
            repost_rx_data((int)pktid);
        }
    } else if (type == MSG_TX_STATUS) {
        uint32_t rid = h->request_id;
        if (rid > 0 && rid <= TX_PKT_NUM)
            _txpkts[rid - 1].used = 0;
    } else if (type == MSG_FLOW_RING_CREATE_CMPLT) {
        uint16_t status = (uint16_t)(((const uint8_t*)msg)[8] |
                (((const uint8_t*)msg)[9] << 8));
        uint16_t fid = (uint16_t)(((const uint8_t*)msg)[10] |
                (((const uint8_t*)msg)[11] << 8));
        if (fid == FLOW_ID && status == 0) {
            _flow_open = 1;
            _flow_creating = 0;
            _flow_failed = 0;
            _flow_w = 0;
            _flow_r = 0;
            slog("wland: flow ring %u open\n", fid);
        } else {
            _flow_open = 0;
            _flow_creating = 0;
            _flow_failed = status ? status : -1;
            _flow_retry_ms = kernel_tic_ms(0);
            slog("wland: flow create failed status=%u fid=%u\n", status, fid);
        }
    } else if (type == MSG_FLOW_RING_DELETE_CMPLT) {
        _flow_open = 0;
        _flow_creating = 0;
    } else if (type == MSG_GEN_STATUS || type == MSG_RING_STATUS) {
        uint16_t status = (uint16_t)(((const uint8_t*)msg)[8] |
                (((const uint8_t*)msg)[9] << 8));
        slog("wland: d2h status msg=%u status=%u\n", type, status);
    } else if (type == MSG_IOCTLPTR_REQ_ACK) {
        /* expected ack */
    } else {
        slog("wland: d2h unknown msgtype=%u\n", type);
    }
}

static void drain_d2h(mring_t* r) {
    for (int guard = 0; guard < 1024; guard++) {
        uint16_t n = d2h_pending(r);
        if (!n)
            break;
        void* msg = r->buf + (uint32_t)r->r_ptr * r->item_len;
        handle_d2h_msg(msg);
        d2h_advance(r, 1);
    }
}

static void service_d2h(void) {
    uint32_t st = r32(_regs + 0x2c30u);
    if (st) {
        w32(_regs + 0x2c30u, st);
        drain_d2h(&_rings[RING_RX_COMPL]);
        drain_d2h(&_rings[RING_TX_COMPL]);
        drain_d2h(&_rings[RING_CTL_COMPL]);
    } else {
        drain_d2h(&_rings[RING_RX_COMPL]);
        drain_d2h(&_rings[RING_TX_COMPL]);
        drain_d2h(&_rings[RING_CTL_COMPL]);
    }
}

/* ---------------- data path ---------------- */

static int tx_pkt_alloc(void) {
    for (int i = 0; i < TX_PKT_NUM; i++) {
        if (!_txpkts[i].used) {
            _txpkts[i].used = 1;
            return i;
        }
    }
    return -1;
}

static void send_flow_delete(void) {
    void* p = NULL;
    if (ring_reserve(&_rings[RING_CTL_SUBMIT], &p) != 0)
        return;
    flow_delete_t* d = (flow_delete_t*)p;
    memset(d, 0, sizeof(*d));
    d->h.msgtype = MSG_FLOW_RING_DELETE;
    d->h.request_id = 0;
    d->flow_ring_id = FLOW_ID;
    d->reason = 0;
    ring_commit(&_rings[RING_CTL_SUBMIT]);
}

static void flow_ring_create(const uint8_t* frame, int len) {
    if (len < 14 || _flow_open || _flow_creating)
        return;
    void* p = NULL;
    if (ring_reserve(&_rings[RING_CTL_SUBMIT], &p) != 0)
        return;
    flow_create_t* c = (flow_create_t*)p;
    memset(c, 0, sizeof(*c));
    c->h.msgtype = MSG_FLOW_RING_CREATE;
    c->h.ifidx = 0;
    c->h.request_id = 0;
    memcpy(c->da, frame, 6);
    memcpy(c->sa, frame + 6, 6);
    c->tid = 0;
    c->flow_ring_id = FLOW_ID;
    c->max_items = FLOW_ITEMS;
    c->len_item = FLOW_ITEM_SZ;
    c->flow_ring_addr.lo = (uint32_t)(_flow_buf_iova & 0xffffffffu);
    c->flow_ring_addr.hi = (uint32_t)(_flow_buf_iova >> 32);
    _flow_open = 0;
    _flow_failed = 0;
    _flow_creating = 1;
    _flow_req_ms = kernel_tic_ms(0);
    _flow_retry_ms = _flow_req_ms;
    ring_commit(&_rings[RING_CTL_SUBMIT]);
    slog("wland: flow create request sent\n");
}

static int flow_reserve(void** out) {
    uint16_t rp = idx_read(_flow_r_idx);
    _flow_r = rp;
    uint16_t avail;
    if (_flow_r <= _flow_w)
        avail = (uint16_t)(FLOW_ITEMS - _flow_w + _flow_r);
    else
        avail = (uint16_t)(_flow_r - _flow_w);
    if (avail <= 1)
        return -1;
    *out = _flow_buf + (uint32_t)_flow_w * FLOW_ITEM_SZ;
    _flow_w++;
    if (_flow_w == FLOW_ITEMS)
        _flow_w = 0;
    return 0;
}

static void flow_commit(void) {
    idx_write(_flow_w_idx, _flow_w);
    ring_bell();
}

static void tx_pump(void) {
    service_d2h();
    if (_link_state != LINK_CONNECTED)
        return;
    int sent = 0;
    int committed = 0;
    for (int guard = 0; guard < 32; guard++) {
        uint8_t frame[FRAME_MAX];
        int len = 0;
        pthread_mutex_lock(&_tx_mutex);
        if (_txq_count > 0) {
            int slot = _txq_head;
            len = _txq[slot].len;
            memcpy(frame, _txq[slot].data, (size_t)len);
            _txq_head = (_txq_head + 1) % TXQ_FRAMES;
            _txq_count--;
            pthread_mutex_unlock(&_tx_mutex);
        } else {
            pthread_mutex_unlock(&_tx_mutex);
            break;
        }
        if (len < 14 || len > FRAME_MAX)
            continue;
        if (!_flow_open) {
            uint32_t now = kernel_tic_ms(0);
            int retry = 0;
            if (_flow_creating &&
                    (uint32_t)(now - _flow_req_ms) >= 1000u) {
                _flow_creating = 0;
                _flow_failed = -1;
                _flow_retry_ms = now;
            }
            if (!_flow_creating) {
                if (!_flow_failed ||
                        (uint32_t)(now - _flow_retry_ms) >= 200u)
                    retry = 1;
            }
            /* queue this frame back ahead of any later ones */
            pthread_mutex_lock(&_tx_mutex);
            _txq_head = (_txq_head + TXQ_FRAMES - 1) % TXQ_FRAMES;
            _txq_count++;
            memcpy(_txq[_txq_head].data, frame, (size_t)len);
            _txq[_txq_head].len = len;
            pthread_mutex_unlock(&_tx_mutex);
            if (retry)
                flow_ring_create(frame, len);
            else
                usleep(20000);
            break;
        }
        int tidx = tx_pkt_alloc();
        if (tidx < 0) {
            /* put frame back at head */
            pthread_mutex_lock(&_tx_mutex);
            _txq_head = (_txq_head + TXQ_FRAMES - 1) % TXQ_FRAMES;
            _txq_count++;
            memcpy(_txq[_txq_head].data, frame, (size_t)len);
            _txq[_txq_head].len = len;
            pthread_mutex_unlock(&_tx_mutex);
            break;
        }
        void* p = NULL;
        if (flow_reserve(&p) != 0) {
            _txpkts[tidx].used = 0;
            pthread_mutex_lock(&_tx_mutex);
            _txq_head = (_txq_head + TXQ_FRAMES - 1) % TXQ_FRAMES;
            _txq_count++;
            memcpy(_txq[_txq_head].data, frame, (size_t)len);
            _txq[_txq_head].len = len;
            pthread_mutex_unlock(&_tx_mutex);
            break;
        }
        tx_post_t* m = (tx_post_t*)p;
        memset(m, 0, sizeof(*m));
        m->h.msgtype = MSG_TX_POST;
        m->h.ifidx = 0;
        m->h.request_id = (uint32_t)(tidx + 1);
        memcpy(m->txhdr, frame, 14);
        m->flags = 0x01; /* 802.3 */
        m->seg_cnt = 1;
        m->data_len = (uint16_t)(len - 14);
        memcpy(_txpkts[tidx].va, frame + 14, (size_t)(len - 14));
        m->data.lo = (uint32_t)(_txpkts[tidx].iova & 0xffffffffu);
        m->data.hi = (uint32_t)(_txpkts[tidx].iova >> 32);
        sent++;
        committed = 1;
        if (sent >= 16)
            break;
    }
    if (committed)
        flow_commit();
}

/* ---------------- public API ---------------- */

int m4_wifi_rx_pending(void) {
    int n;
    pthread_mutex_lock(&_rx_mutex);
    n = _rxq_count;
    pthread_mutex_unlock(&_rx_mutex);
    return n;
}

int m4_wifi_rx_pop(uint8_t* buf, int size) {
    int len = 0;
    pthread_mutex_lock(&_rx_mutex);
    if (_rxq_count > 0 && buf && size > 0) {
        int slot = _rxq_head;
        len = _rxq[slot].len;
        if (len > size)
            len = size;
        memcpy(buf, _rxq[slot].data, (size_t)len);
        _rxq_head = (_rxq_head + 1) % RXQ_FRAMES;
        _rxq_count--;
    }
    pthread_mutex_unlock(&_rx_mutex);
    return len;
}

int m4_wifi_tx_enqueue(const uint8_t* frame, int len) {
    if (!frame || len < 14 || len > FRAME_MAX)
        return -1;
    pthread_mutex_lock(&_tx_mutex);
    if (_txq_count >= TXQ_FRAMES) {
        pthread_mutex_unlock(&_tx_mutex);
        return 0;
    }
    int slot = _txq_tail;
    _txq[slot].len = len;
    memcpy(_txq[slot].data, frame, (size_t)len);
    _txq_tail = (_txq_tail + 1) % TXQ_FRAMES;
    _txq_count++;
    pthread_mutex_unlock(&_tx_mutex);
    return len;
}

int m4_wifi_tx_pending(void) {
    int n;
    pthread_mutex_lock(&_tx_mutex);
    n = _txq_count;
    pthread_mutex_unlock(&_tx_mutex);
    return n;
}

bool m4_wifi_tx_writable(void) {
    bool ok;
    pthread_mutex_lock(&_tx_mutex);
    ok = (_txq_count < TXQ_FRAMES - 8);
    pthread_mutex_unlock(&_tx_mutex);
    return ok && _link_state == LINK_CONNECTED;
}

void m4_wifi_poll(void) {
    service_d2h();
    tx_pump();
}

void m4_wifi_scan_clear(void) {
    pthread_mutex_lock(&_state_mutex);
    _ap_count = 0;
    memset(_aps, 0, sizeof(_aps));
    pthread_mutex_unlock(&_state_mutex);
}

int m4_wifi_scan_done(void) {
    return _scan_done;
}

int m4_wifi_ap_count(void) {
    int n;
    pthread_mutex_lock(&_state_mutex);
    n = _ap_count;
    pthread_mutex_unlock(&_state_mutex);
    return n;
}

const struct m4_ap_info* m4_wifi_ap_get(int idx) {
    /* caller copies while holding no lock; entries are only mutated by worker */
    if (idx < 0 || idx >= _ap_count)
        return NULL;
    return &_aps[idx];
}

int m4_wifi_link_state(void) {
    return _link_state;
}

int m4_wifi_last_event(uint32_t* event, uint32_t* status, uint32_t* reason) {
    if (event) *event = _last_event;
    if (status) *status = _last_status;
    if (reason) *reason = _last_reason;
    return 0;
}

int m4_wifi_last_error(void) {
    return _last_error;
}

const char* m4_wifi_state_reason(void) {
    return _state_reason[0] ? _state_reason : "none";
}

void m4_wifi_get_mac(uint8_t mac[6]) {
    if (!mac)
        return;
    get_ethaddr((char*)mac);
}

bool m4_wifi_mac_ready(void) {
    return brcm_mac_ready() != 0;
}

void m4_wifi_abort_scan(void) {
    if (_link_state == LINK_SCANNING)
        _link_state = LINK_IDLE;
}

static int wifi_port_power_on(void) {
    smc_dev_t* smc = smc_init();
    if (!smc) {
        slog("wland: smc init failed\n");
        return -1;
    }
    int r = smc_write_u32(smc, 0x67503133u, 0x01000001u);
    slog("wland: smc gP13 on r=%d\n", r);
    smc_release(smc);
    usleep(250000);
    return 0;
}

static int hw_bringup(void) {
    if (bsp_pci_map_ecam(&_pci, ECAM_PHYS, ECAM_VA, ECAM_SIZE) != 0) {
        slog("wland: map ecam failed\n");
        return -1;
    }
    int found = -1;
    for (int attempt = 0; attempt < 20 && found != 0; attempt++) {
        for (unsigned bus = 0; bus < 4; bus++) {
            if (bsp_pci_find(&_pci, bus, PCI_VENDOR_BROADCOM,
                    PCI_DEVICE_BCM4388, &_loc) == 0) {
                found = 0;
                slog("wland: found bcm4388 bus=%u dev=%u fn=%u\n",
                        _loc.bus, _loc.dev, _loc.fn);
                break;
            }
        }
        if (found != 0)
            usleep(100000);
    }
    if (found != 0) {
        for (unsigned dev = 0; dev < 8; dev++) {
            uint32_t vd = bsp_pci_read32(&_pci, 0, dev, 0, 0);
            if (vd != 0 && vd != 0xffffffffu)
                slog("wland: pci 00:%02u.0 %04x:%04x\n", dev,
                        vd & 0xffffu, vd >> 16);
        }
        slog("wland: bcm4388 not found\n");
        return -1;
    }
    bsp_pci_write32(&_pci, 0, 0, 0, 0x20, 0x82008000u);
    bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x10, 0x82000004u);
    bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x14, 0u);
    bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x18, 0x80000004u);
    bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x1c, 0u);
    __asm__ volatile("dsb sy" ::: "memory");
    bsp_pci_enable(&_pci, _loc, 1);
    uint64_t bar0 = 0, bar2 = 0;
    if (bsp_pci_bar_addr(&_pci, _loc, 0, &bar0) != 0 ||
            bsp_pci_bar_addr(&_pci, _loc, 2, &bar2) != 0) {
        slog("wland: bar decode failed\n");
        return -1;
    }
    uint64_t cpu0 = (bar0 && bar0 < 0x100000000ULL) ? bar0 + 0xb00000000ULL : bar0;
    uint64_t cpu2 = (bar2 && bar2 < 0x100000000ULL) ? bar2 + 0xb00000000ULL : bar2;
    ewokos_addr_t r = syscall3(SYS_MEM_MAP, BAR0_VA, cpu0, BAR0_SIZE);
    if (r != BAR0_VA) {
        slog("wland: map bar0 failed r=0x%lx\n", (unsigned long)r);
        return -1;
    }
    r = syscall3(SYS_MEM_MAP, BAR2_VA, cpu2, BAR2_SIZE);
    if (r != BAR2_VA) {
        slog("wland: map bar2 failed r=0x%lx\n", (unsigned long)r);
        return -1;
    }
    _regs = (volatile uint8_t*)(uintptr_t)BAR0_VA;
    _tcm = (volatile uint8_t*)(uintptr_t)BAR2_VA;

    uint32_t chipid = buscore_read32(SI_ENUM_BASE);
    _chip = chipid & 0xffffu;
    _chiprev = (chipid >> 16) & 0xfu;
    core_add(BCMA_CORE_CC, SI_ENUM_BASE, SI_ENUM_BASE);
    if (dmp_scan() != 0) {
        slog("wland: dmp scan failed\n");
        return -1;
    }
    chip_set_passive();
    pcie_reset_device();
    if (chip_get_raminfo() != 0) {
        slog("wland: raminfo failed\n");
        return -1;
    }
    select_core(BCMA_CORE_PCIE2);
    pcie2_write(PCIE2_CONFIGADDR, 0x4e0);
    uint32_t cv = pcie2_read(PCIE2_CONFIGDATA);
    pcie2_write(PCIE2_CONFIGDATA, cv);

    uint32_t fw_len = 0, sig_len = 0, nv_raw_len = 0;
    char fw_path[128], sig_path[128];
    snprintf(fw_path, sizeof(fw_path),
            "/etc/firmware/brcm/brcmfmac4388c2-pcie.apple,%s.bin", brcmf_fw_variant());
    snprintf(sig_path, sizeof(sig_path),
            "/etc/firmware/brcm/brcmfmac4388c2-pcie.apple,%s.sig", brcmf_fw_variant());
    uint32_t* fw = load_file(fw_path, &fw_len);
    uint32_t* sig = load_file(sig_path, &sig_len);
    uint8_t* nv_raw = (uint8_t*)load_file("/etc/firmware/brcm/brcmfmac4388c2-pcie.txt", &nv_raw_len);
    if (!fw || !sig || !nv_raw) {
        slog("wland: fw file load failed\n");
        return -1;
    }
    if (fw_len > 0x70 && fw[0x6c / 4] == 0x534d4152u) {
        uint32_t newsize = fw[0x70 / 4];
        if (newsize && newsize <= 4 * 1024 * 1024)
            _ramsize = newsize;
    }
    uint8_t mac[6] = {0};
    sys_info_t si;
    if (sys_get_sys_info(&si) == 0) {
        const apple_m4_platform_data_t* pd =
            (const apple_m4_platform_data_t*)si.platform_data;
        if (pd)
            memcpy(mac, pd->wifi_mac, 6);
    }
    uint32_t nv_len = 0;
    uint8_t* nv = prep_nvram(nv_raw, nv_raw_len, &nv_len, mac);
    if (!nv)
        return -1;
    int ret = fw_download(fw, fw_len, sig, sig_len, nv, nv_len);
    free(fw);
    free(sig);
    free(nv_raw);
    free(nv);
    return ret;
}

static int msgbuf_init(void) {
    if (!_shared_addr)
        return -1;
    select_core(BCMA_CORE_PCIE2);
    _flags = r32(_tcm + _shared_addr);
    _version = _flags & 0xffu;
    _dma_idx_sz = (_flags & 0x10000u) ? ((_flags & 0x100000u) ? 2u : 4u) : 0u;
    _max_rxbufpost = *(volatile uint16_t*)(_tcm + _shared_addr + 0x22);
    if (!_max_rxbufpost)
        _max_rxbufpost = 255;
    _rx_dataoffset = r32(_tcm + _shared_addr + 0x24);
    _htod_mb = r32(_tcm + _shared_addr + 0x28);
    _dtoh_mb = r32(_tcm + _shared_addr + 0x2c);
    _ring_info_addr = r32(_tcm + _shared_addr + 0x30);
    if (_version > 5) {
        uint32_t v = _version;
        if (_flags & 0x10000000u)
            v |= 0x400u;
        if ((int32_t)_flags < 0)
            v |= 0x10000u;
        v |= 0x1000u;
        w32(_tcm + _shared_addr + 0x54, v);
        w32(_tcm + _shared_addr + 0x70, 0);
    }
    int dart_r = bsp_m4_dart_shared_init(DART_WIFI_VA, DART_WIFI_PHYS,
            DART_WIFI_SID);
    slog("wland: dart shared init r=%d\n", dart_r);
    if (dart_r != 0)
        return -1;
    _dart.inited = 1;

    struct dhi_ringinfo ri;
    memcpy(&ri, (const void*)(uintptr_t)(_tcm + _ring_info_addr), sizeof(ri));
    if (_version >= 6) {
        _max_flowrings = ri.max_flowrings;
        _max_submissionrings = ri.max_submissionrings;
        _max_completionrings = ri.max_completionrings;
    } else {
        _max_submissionrings = ri.max_flowrings;
        _max_flowrings = (uint16_t)(_max_submissionrings - 2);
        _max_completionrings = 3;
    }
    if (_max_flowrings > 512 || _max_flowrings < 1)
        return -1;

    uint32_t h2d_w, h2d_r, d2h_w, d2h_r;
    if (_dma_idx_sz) {
        _idx_size = (uint32_t)((_max_submissionrings + _max_completionrings) * _dma_idx_sz * 2u);
        if (dart_alloc(_idx_size, &_idxbuf, &_idx_iova) != 0)
            return -1;
        _idx_off = _dma_idx_sz;
        uint64_t a = _idx_iova;
        ri.h2d_w_idx_hostaddr.lo = (uint32_t)a;
        ri.h2d_w_idx_hostaddr.hi = (uint32_t)(a >> 32);
        h2d_w = 0;
        a += _max_submissionrings * _idx_off;
        ri.h2d_r_idx_hostaddr.lo = (uint32_t)a;
        ri.h2d_r_idx_hostaddr.hi = (uint32_t)(a >> 32);
        h2d_r = h2d_w + _max_submissionrings * _idx_off;
        a += _max_submissionrings * _idx_off;
        ri.d2h_w_idx_hostaddr.lo = (uint32_t)a;
        ri.d2h_w_idx_hostaddr.hi = (uint32_t)(a >> 32);
        d2h_w = h2d_r + _max_submissionrings * _idx_off;
        a += _max_completionrings * _idx_off;
        ri.d2h_r_idx_hostaddr.lo = (uint32_t)a;
        ri.d2h_r_idx_hostaddr.hi = (uint32_t)(a >> 32);
        d2h_r = d2h_w + _max_completionrings * _idx_off;
        memcpy((void*)(uintptr_t)(_tcm + _ring_info_addr), &ri, sizeof(ri));
    } else {
        _idx_off = 4;
        h2d_w = ri.h2d_w_idx_ptr;
        h2d_r = ri.h2d_r_idx_ptr;
        d2h_w = ri.d2h_w_idx_ptr;
        d2h_r = ri.d2h_r_idx_ptr;
    }

    static const uint16_t max_item[5] = {64, 2048, 64, 1024, 2048};
    static const uint16_t item_v7[5] = {40, 32, 24, 24, 40};
    static const uint16_t item_pre[5] = {40, 32, 24, 16, 32};
    uint32_t rmem = ri.ringmem;
    for (int i = 0; i < N_COMMON_RINGS; i++) {
        uint16_t ilen = (_version >= 7) ? item_v7[i] : item_pre[i];
        uint32_t sz = (uint32_t)max_item[i] * ilen;
        uint8_t* va = NULL;
        uint64_t iov = 0;
        if (dart_alloc(sz, &va, &iov) != 0)
            return -1;
        w32(_tcm + rmem + 8, (uint32_t)(iov & 0xffffffffu));
        w32(_tcm + rmem + 12, (uint32_t)(iov >> 32));
        *(volatile uint16_t*)(_tcm + rmem + 4) = max_item[i];
        *(volatile uint16_t*)(_tcm + rmem + 6) = ilen;
        _rings[i].buf = va;
        _rings[i].iova = iov;
        _rings[i].depth = max_item[i];
        _rings[i].item_len = ilen;
        _rings[i].id = i;
        _rings[i].r_ptr = 0;
        _rings[i].w_ptr = 0;
        if (i < 2) {
            _rings[i].w_idx_addr = h2d_w;
            _rings[i].r_idx_addr = h2d_r;
            h2d_w += _idx_off;
            h2d_r += _idx_off;
        } else {
            _rings[i].w_idx_addr = d2h_w;
            _rings[i].r_idx_addr = d2h_r;
            d2h_w += _idx_off;
            d2h_r += _idx_off;
        }
        rmem += 16;
        idx_write(_rings[i].w_idx_addr, 0);
        idx_write(_rings[i].r_idx_addr, 0);
    }
    _flow_w_idx_base = h2d_w;
    _flow_r_idx_base = h2d_r;
    _flow_w_idx = _flow_w_idx_base + 0;
    _flow_r_idx = _flow_r_idx_base + 0;

    uint8_t* scratch = NULL, *ringupd = NULL;
    uint64_t scratch_iov = 0, ringupd_iov = 0;
    if (dart_alloc(8, &scratch, &scratch_iov) != 0 ||
            dart_alloc(1024, &ringupd, &ringupd_iov) != 0 ||
            dart_alloc(8192, &_ioctbuf, &_ioctbuf_iova) != 0)
        return -1;
    if (dart_alloc(FLOW_ITEMS * FLOW_ITEM_SZ, &_flow_buf, &_flow_buf_iova) != 0)
        return -1;
    w32(_tcm + _shared_addr + 0x34, 8);
    w32(_tcm + _shared_addr + 0x38, (uint32_t)scratch_iov);
    w32(_tcm + _shared_addr + 0x3c, (uint32_t)(scratch_iov >> 32));
    w32(_tcm + _shared_addr + 0x40, 1024);
    w32(_tcm + _shared_addr + 0x44, (uint32_t)ringupd_iov);
    w32(_tcm + _shared_addr + 0x48, (uint32_t)(ringupd_iov >> 32));

    int evt_ids[8], ioctl_ids[8];
    int n_evt = 0, n_ioctl = 0, n_data = 0;
    for (int i = 0; i < 8; i++) {
        uint8_t* v; uint64_t io;
        int id = pkt_alloc(8192, &v, &io);
        if (id >= 0) evt_ids[n_evt++] = id;
        id = pkt_alloc(8192, &v, &io);
        if (id >= 0) ioctl_ids[n_ioctl++] = id;
    }
    static int data_ids[MAX_PKTS];
    int want_data = _max_rxbufpost;
    if (want_data > 1900)
        want_data = 1900;
    for (int i = 0; i < want_data; i++) {
        uint8_t* v; uint64_t io;
        int id = pkt_alloc(2048, &v, &io);
        if (id < 0)
            break;
        data_ids[n_data++] = id;
    }
    for (int i = 0; i < TX_PKT_NUM; i++) {
        uint8_t* v; uint64_t io;
        if (dart_alloc(2048, &v, &io) != 0)
            return -1;
        _txpkts[i].va = v;
        _txpkts[i].iova = io;
        _txpkts[i].used = 0;
    }

    for (int i = 0; i < n_data; i++)
        post_rx_data(data_ids[i]);
    if (n_data)
        ring_commit(&_rings[RING_RX_SUBMIT]);
    for (int i = 0; i < n_evt; i++)
        post_ctrl_buf(MSG_EVENT_BUF_POST, evt_ids[i]);
    if (n_evt)
        ring_commit(&_rings[RING_CTL_SUBMIT]);
    for (int i = 0; i < n_ioctl; i++)
        post_ctrl_buf(MSG_IOCTLRESP_BUF_POST, ioctl_ids[i]);
    if (n_ioctl)
        ring_commit(&_rings[RING_CTL_SUBMIT]);

    pcie_reg_w32(0x2c34u, 0xffffu);
    if (_flags & 0x10000000u)
        pcie_reg_w32((_flags & 0x80000000u) ? 0x2a24u : 0x2144u, 1u);
    slog("wland: msgbuf ready data=%d evt=%d ioctl=%d flags=0x%x w0=%u\n",
            n_data, n_evt, n_ioctl, _flags, _rings[0].w_ptr);
    return 0;
}

int m4_wlan_dcmd(int ifidx, uint32_t cmd, void* buf, uint32_t len,
        int set, int32_t* fwerr, uint32_t* ret_len) {
    (void)set;
    if (fwerr)
        *fwerr = 0;
    uint32_t in_len = len;
    if (in_len > 1518)
        in_len = 1518;
    uint32_t out_len = len;
    if (out_len > 8192)
        out_len = 8192;
    memset(_ioctbuf, 0, 8192);
    if (buf && in_len)
        memcpy(_ioctbuf, buf, in_len);
    void* p = NULL;
    if (ring_reserve(&_rings[RING_CTL_SUBMIT], &p) != 0)
        return -ENOMEM;
    ioctl_req_t* req = (ioctl_req_t*)p;
    memset(req, 0, sizeof(*req));
    req->h.msgtype = MSG_IOCTLPTR_REQ;
    req->h.ifidx = (uint8_t)ifidx;
    req->h.request_id = 0xfffeu;
    req->cmd = cmd;
    req->trans_id = (uint16_t)(++_reqid);
    req->in_len = (uint16_t)in_len;
    req->out_len = (uint16_t)out_len;
    req->req.lo = (uint32_t)(_ioctbuf_iova & 0xffffffffu);
    req->req.hi = (uint32_t)(_ioctbuf_iova >> 32);
    _ioctl_done = 0;
    _ioctl_waiting = 1;
    ring_commit(&_rings[RING_CTL_SUBMIT]);

    int timeout = 3000;
    while (!_ioctl_done && timeout-- > 0) {
        service_d2h();
        usleep(1000);
    }
    _ioctl_waiting = 0;
    if (!_ioctl_done) {
        slog("wland: dcmd timeout cmd=%u len=%u r0=%u w0=%u\n",
                cmd, len, idx_read(_rings[0].r_idx_addr), idx_read(_rings[0].w_idx_addr));
        return -EIO;
    }
    if (fwerr)
        *fwerr = _ioctl_status;
    uint32_t rp = _ioctl_resp_pktid;
    uint16_t rlen = _ioctl_resp_len;
    if (ret_len)
        *ret_len = rlen;
    if (rp < MAX_PKTS && _pkts[rp].used) {
        if (rlen > 0 && buf) {
            uint32_t n = rlen;
            if (n > out_len)
                n = out_len;
            memcpy(buf, _pkts[rp].va, n);
        }
        repost_ioctl_buf((int)rp);
    }
    return 0;
}

int m4_wifi_scan_start(void) {
    if (_link_state == LINK_CONNECTED)
        return -1;
    _scan_done = 0;
    _link_state = LINK_SCANNING;
    int err = scan();
    if (err != 0) {
        _link_state = LINK_IDLE;
        return err;
    }
    return 0;
}

int m4_wifi_connect(const char* ssid, const char* pmk_hex) {
    if (!ssid || !pmk_hex)
        return -1;
    if (_link_state == LINK_CONNECTED) {
        m4_wifi_disconnect();
        usleep(100000);
    }
    _conn_done = 0;
    _conn_ok = 0;
    _last_error = 0;
    _link_state = LINK_CONNECTING;
    /* connect() opens with escan abort + DISASSOC whose events are pumped
     * by the dcmd wait loops; guard the new join against those stale
     * verdicts of the previous association. */
    _self_teardown_ms = kernel_tic_ms(0);
    snprintf(_state_reason, sizeof(_state_reason), "connecting");
    int err = connect(ssid, pmk_hex);
    if (err != 0) {
        _link_state = LINK_IDLE;
        _last_error = err;
        snprintf(_state_reason, sizeof(_state_reason), "connect cmd err %d", err);
        return err;
    }
    int ms = 15000;
    while (ms > 0) {
        service_d2h();
        if (_conn_done)
            break;
        usleep(10000);
        ms -= 10;
    }
    if (!_conn_done) {
        _link_state = LINK_IDLE;
        /* Tear down the still-pending firmware join. Leaving it alive let
         * the next attempt's DISASSOC abort it inside the new CONNECTING
         * window (stale SET_SSID status=ABORT verdict), and a late success
         * was dropped by the CONNECTING state gate. Drop state first so
         * events pumped by the teardown dcmd are ignored. */
        brcmf_fil_cmd_data_set(0, BRCMF_C_DISASSOC, NULL, 0);
        _last_error = -ETIMEDOUT;
        snprintf(_state_reason, sizeof(_state_reason), "connect timeout");
        return -ETIMEDOUT;
    }
    if (!_conn_ok) {
        snprintf(_state_reason, sizeof(_state_reason), "connect failed");
        return _last_error ? _last_error : -EIO;
    }
    return 0;
}

void m4_wifi_disconnect(void) {
    if (_flow_open || _flow_creating) {
        if (_flow_open)
            send_flow_delete();
        _flow_open = 0;
        _flow_creating = 0;
        _flow_failed = 0;
    }
    if (_link_state == LINK_CONNECTED || _link_state == LINK_CONNECTING) {
        _self_teardown_ms = kernel_tic_ms(0);
        _link_state = LINK_IDLE;
        snprintf(_state_reason, sizeof(_state_reason), "disconnecting");
        brcmf_fil_cmd_data_set(0, BRCMF_C_DISASSOC, NULL, 0);
    }
}

int m4_wifi_init(void) {
    pthread_mutex_init(&_tx_mutex, NULL);
    pthread_mutex_init(&_rx_mutex, NULL);
    pthread_mutex_init(&_state_mutex, NULL);
    {
        sys_info_t si;
        const apple_m4_platform_data_t* pd = NULL;
        if (sys_get_sys_info(&si) == 0)
            pd = (const apple_m4_platform_data_t*)si.platform_data;
        if (pd == NULL || pd->fb.phy_base == 0) {
            slog("wland: qemu variant, skip\n");
            return 0;
        }
    }
    wifi_port_power_on();
    int ret = hw_bringup();
    if (ret != 0) {
        slog("wland: hw bringup failed %d\n", ret);
        return ret;
    }
    ret = msgbuf_init();
    if (ret != 0) {
        slog("wland: msgbuf init failed %d\n", ret);
        return ret;
    }
    brcmf_cmd_init();
    ret = brcmf_c_preinit_dcmds();
    {
        uint8_t m[6] = {0};
        get_ethaddr((char*)m);
        slog("wland: preinit ret=%d mac=%02x:%02x:%02x:%02x:%02x:%02x\n",
                ret, m[0], m[1], m[2], m[3], m[4], m[5]);
    }
    log_fwcon_new();
    if (ret != 0)
        return ret;
    return 0;
}
