/* Polled HDA controller/codec probe using the Immediate Command interface. */
#include <bsp/x86_pio.h>
#include <sysinfo.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <ewoksys/dma.h>
#include <stdio.h>
#include <stdint.h>
#include <unistd.h>

#define HDA_BAR_SIZE 0x4000u
#define HDA_VA0 0x8200700000ULL
#define HDA_VA1 0x8200710000ULL

#define HDA_GCAP    0x00
#define HDA_VMIN    0x02
#define HDA_VMAJ    0x03
#define HDA_OUTPAY  0x04
#define HDA_INPAY   0x06
#define HDA_GCTL    0x08
#define HDA_STATESTS 0x0e
#define HDA_INTCTL  0x20
#define HDA_INTSTS  0x24
#define HDA_IC      0x60
#define HDA_IR      0x64
#define HDA_IRS     0x68

#define HDA_GCTL_CRST 0x1u
#define HDA_IRS_BUSY  0x1u
#define HDA_IRS_VALID 0x2u

static uint16_t rd16(volatile uint8_t *r, uint32_t off) {
    return *(volatile uint16_t *)(uintptr_t)(r + off);
}

static uint32_t rd32(volatile uint8_t *r, uint32_t off) {
    return *(volatile uint32_t *)(uintptr_t)(r + off);
}

static void wr16(volatile uint8_t *r, uint32_t off, uint16_t v) {
    *(volatile uint16_t *)(uintptr_t)(r + off) = v;
}

static void wr8(volatile uint8_t *r, uint32_t off, uint8_t v) {
    *(volatile uint8_t *)(uintptr_t)(r + off) = v;
}

static void wr32(volatile uint8_t *r, uint32_t off, uint32_t v) {
    *(volatile uint32_t *)(uintptr_t)(r + off) = v;
}

static int pci_find(uint16_t vendor, uint16_t device, uint8_t *ob, uint8_t *od,
        uint8_t *of, uint64_t *bar) {
    for(uint32_t bus = 0; bus < 256; bus++) {
        for(uint32_t dev = 0; dev < 32; dev++) {
            for(uint32_t fn = 0; fn < 8; fn++) {
                uint32_t id = x86_pci_read32((uint8_t)bus, (uint8_t)dev,
                        (uint8_t)fn, 0);
                if((uint16_t)id == 0xffffu) {
                    if(fn == 0)
                        break;
                    continue;
                }
                if((uint16_t)id != vendor || (uint16_t)(id >> 16) != device)
                    continue;
                uint32_t cmd = x86_pci_read32((uint8_t)bus, (uint8_t)dev,
                        (uint8_t)fn, 4);
                x86_pci_write16((uint8_t)bus, (uint8_t)dev, (uint8_t)fn, 4,
                        (uint16_t)(cmd | 0x0406u));
                uint32_t lo = x86_pci_read32((uint8_t)bus, (uint8_t)dev,
                        (uint8_t)fn, 0x10);
                if(lo & 1u)
                    return -1;
                uint64_t base = lo & ~0xfu;
                if((lo & 0x6u) == 0x4u) {
                    base |= (uint64_t)x86_pci_read32((uint8_t)bus,
                            (uint8_t)dev, (uint8_t)fn, 0x14) << 32;
                }
                *ob = (uint8_t)bus;
                *od = (uint8_t)dev;
                *of = (uint8_t)fn;
                *bar = base;
                return 0;
            }
        }
    }
    return -1;
}

static int hda_reset(volatile uint8_t *r) {
    uint32_t g = rd32(r, HDA_GCTL);
    wr32(r, HDA_GCTL, g & ~HDA_GCTL_CRST);
    for(int i = 0; i < 1000; i++) {
        if(!(rd32(r, HDA_GCTL) & HDA_GCTL_CRST))
            break;
        usleep(100);
    }
    usleep(1000);
    g = rd32(r, HDA_GCTL);
    wr32(r, HDA_GCTL, g | HDA_GCTL_CRST);
    int ok = 0;
    for(int i = 0; i < 1000; i++) {
        g = rd32(r, HDA_GCTL);
        if(g & HDA_GCTL_CRST) {
            ok = 1;
            break;
        }
        usleep(100);
    }
    usleep(1000);
    return ok ? 0 : -1;
}

static int hda_pio_cmd(volatile uint8_t *r, uint32_t cmd, uint32_t *resp) {
    uint16_t s = 0;
    int ready = 0;
    for(int i = 0; i < 1000; i++) {
        s = rd16(r, HDA_IRS);
        if(!(s & HDA_IRS_BUSY)) {
            ready = 1;
            break;
        }
        usleep(100);
    }
    if(!ready)
        return -1;
    wr16(r, HDA_IRS, (uint16_t)(s | HDA_IRS_VALID));
    wr32(r, HDA_IC, cmd);
    s = rd16(r, HDA_IRS);
    wr16(r, HDA_IRS, (uint16_t)(s | HDA_IRS_BUSY));
    for(int i = 0; i < 1000; i++) {
        s = rd16(r, HDA_IRS);
        if(s & HDA_IRS_VALID) {
            *resp = rd32(r, HDA_IR);
            return 0;
        }
        usleep(100);
    }
    return -1;
}

static uint32_t hda_verb(volatile uint8_t *r, int *ok, uint8_t addr,
        uint8_t node, uint16_t verb, uint8_t parm) {
    uint32_t cmd = ((uint32_t)addr << 28) | ((uint32_t)node << 20) |
            ((uint32_t)verb << 8) | parm;
    uint32_t resp = 0xffffffffu;
    int rc = hda_pio_cmd(r, cmd, &resp);
    *ok = (rc == 0);
    return resp;
}

static uint32_t hda_parm(volatile uint8_t *r, int *ok, uint8_t addr,
        uint8_t node, uint8_t parm) {
    return hda_verb(r, ok, addr, node, 0x0f00u, parm);
}

static uint8_t rd8(volatile uint8_t *r, uint32_t off) {
    return *(volatile uint8_t *)(uintptr_t)(r + off);
}

static void st32le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static int hda_play_path(volatile uint8_t *r, uint8_t addr, uint8_t dac,
        uint8_t pin, uint8_t conn_sel) {
    int ok = 0;
    uint8_t *raw = (uint8_t *)dma_alloc(0x14000);
    if(raw == NULL) {
        printf("audioinfo: play dma_alloc failed\n");
        return -1;
    }
    ewokos_addr_t rpa = dma_phy_addr((ewokos_addr_t)raw);
    uint32_t bump = (uint32_t)(0u - (uint32_t)rpa) & 4095u;
    uint8_t *bdl = raw + bump;
    ewokos_addr_t bdl_pa = rpa + bump;
    uint8_t *data = bdl + 0x1000;
    ewokos_addr_t data_pa = bdl_pa + 0x1000;
    for(uint32_t i = 0; i < 0x1000u; i++)
        data[i] = 0;
    for(uint32_t i = 0; i < 256; i++)
        bdl[i] = 0;
    int16_t *sv = (int16_t *)(uintptr_t)data;
    for(uint32_t i = 0; i < 16384u; i++) {
        int32_t ph = (int32_t)(i % 109u);
        int16_t v = (int16_t)(((ph * 600) - 32700) / 4);
        sv[2 * i] = v;
        sv[2 * i + 1] = v;
    }
    for(uint32_t i = 0; i < 16u; i++) {
        uint8_t *e = bdl + i * 16u;
        ewokos_addr_t a = data_pa + i * 0x1000u;
        st32le(e + 0, (uint32_t)a);
        st32le(e + 4, (uint32_t)(a >> 32));
        st32le(e + 8, 0x1000u);
        st32le(e + 12, i == 15u ? 1u : 0u);
    }
    uint32_t gcap = rd16(r, HDA_GCAP);
    uint32_t in_streams = (gcap >> 8) & 0x0fu;
    uint32_t idx = in_streams;
    uint32_t tag = idx + 1u;
    uint32_t sd = 0x80u + idx * 0x20u;
    uint32_t c = rd32(r, sd + 0x00);
    wr32(r, sd + 0x00, c & ~(0x1eu | 0x02u));
    wr32(r, sd + 0x00, rd32(r, sd + 0x00) | 0x01u);
    for(int i = 0; i < 200; i++) {
        if(rd32(r, sd + 0x00) & 0x01u)
            break;
        usleep(100);
    }
    wr32(r, sd + 0x00, rd32(r, sd + 0x00) & ~0x01u);
    for(int i = 0; i < 200; i++) {
        if(!(rd32(r, sd + 0x00) & 0x01u))
            break;
        usleep(100);
    }
    c = rd32(r, sd + 0x00);
    c &= ~(0x0fu << 20);
    c |= (tag & 0x0fu) << 20;
    c &= ~0x1eu;
    wr32(r, sd + 0x00, c);
    wr32(r, sd + 0x08, 0x10000u);
    wr16(r, sd + 0x12, 0x0011u);
    wr16(r, sd + 0x0c, 15u);
    wr32(r, sd + 0x18, (uint32_t)bdl_pa);
    wr32(r, sd + 0x1c, (uint32_t)(bdl_pa >> 32));
    usleep(1000);
    uint32_t fifo = rd16(r, sd + 0x10);
    hda_verb(r, &ok, addr, 0x01, 0x0705u, 0);
    hda_verb(r, &ok, addr, dac, 0x0705u, 0);
    hda_verb(r, &ok, addr, pin, 0x0705u, 0);
    hda_verb(r, &ok, addr, pin, 0x0701u, conn_sel);
    hda_verb(r, &ok, addr, dac, 0x0200u, 0x11u);
    hda_verb(r, &ok, addr, dac, 0x0706u, (uint8_t)(tag << 4));
    hda_verb(r, &ok, addr, dac, 0x03b0u, 0x00u);
    hda_verb(r, &ok, addr, pin, 0x03b0u, 0x00u);
    hda_verb(r, &ok, addr, pin, 0x0707u,
            pin == 0x21u ? 0xc0u : 0x40u);
    if(pin == 0x21u)
        hda_verb(r, &ok, addr, pin, 0x070cu, 0x02u);
    uint32_t fmt = hda_verb(r, &ok, addr, dac, 0x0a00u, 0);
    uint32_t conv = hda_verb(r, &ok, addr, dac, 0x0f06u, 0);
    uint32_t pc = hda_verb(r, &ok, addr, pin, 0x0f07u, 0);
    printf("audioinfo: play dac=%02x pin=%02x sel=%u idx=%u tag=%u "
           "bdl=%08x data=%08x fifo=%04x fmt=%04x conv=%04x pc=%04x\n",
            (unsigned)dac, (unsigned)pin, (unsigned)conn_sel,
            (unsigned)idx, (unsigned)tag, (unsigned)(uint32_t)bdl_pa,
            (unsigned)(uint32_t)data_pa, (unsigned)fifo,
            (unsigned)(fmt & 0xffffu), (unsigned)(conv & 0xffffu),
            (unsigned)(pc & 0xffffu));
    __sync_synchronize();
    c = rd32(r, sd + 0x00);
    wr32(r, sd + 0x00, c | 0x02u);
    uint32_t maxp = 0, lastp = 0;
    for(int i = 0; i < 250; i++) {
        uint32_t p = rd32(r, sd + 0x04);
        if(p != lastp) {
            lastp = p;
            if(p > maxp)
                maxp = p;
        }
        if((i % 25) == 0 || i == 249)
            printf("audioinfo: play lpib[%d]=%u sts=%02x ctl=%08x\n",
                    i, (unsigned)p, (unsigned)rd8(r, sd + 0x03),
                    (unsigned)rd32(r, sd + 0x00));
        usleep(1000);
    }
    c = rd32(r, sd + 0x00);
    wr32(r, sd + 0x00, c & ~0x02u);
    hda_verb(r, &ok, addr, dac, 0x0706u, 0);
    printf("audioinfo: play done dac=%02x maxlpib=%u end=%u ok=%d\n",
            (unsigned)dac, (unsigned)maxp,
            (unsigned)rd32(r, sd + 0x04), ok);
    return maxp > 0 ? 0 : -1;
}

static int hda_play_hdmi(volatile uint8_t *r, uint8_t addr, uint8_t conv,
        uint8_t pin) {
    int ok = 0;
    uint8_t *raw = (uint8_t *)dma_alloc(0x14000);
    if(raw == NULL) {
        printf("audioinfo: hdmi dma_alloc failed\n");
        return -1;
    }
    ewokos_addr_t rpa = dma_phy_addr((ewokos_addr_t)raw);
    uint32_t bump = (uint32_t)(0u - (uint32_t)rpa) & 4095u;
    uint8_t *bdl = raw + bump;
    ewokos_addr_t bdl_pa = rpa + bump;
    uint8_t *data = bdl + 0x1000;
    ewokos_addr_t data_pa = bdl_pa + 0x1000;
    for(uint32_t i = 0; i < 0x1000u; i++)
        data[i] = 0;
    for(uint32_t i = 0; i < 256; i++)
        bdl[i] = 0;
    int16_t *sv = (int16_t *)(uintptr_t)data;
    for(uint32_t i = 0; i < 16384u; i++) {
        int32_t ph = (int32_t)(i % 109u);
        int16_t v = (int16_t)(((ph * 600) - 32700) / 4);
        sv[2 * i] = v;
        sv[2 * i + 1] = v;
    }
    for(uint32_t i = 0; i < 16u; i++) {
        uint8_t *e = bdl + i * 16u;
        ewokos_addr_t a = data_pa + i * 0x1000u;
        st32le(e + 0, (uint32_t)a);
        st32le(e + 4, (uint32_t)(a >> 32));
        st32le(e + 8, 0x1000u);
        st32le(e + 12, i == 15u ? 1u : 0u);
    }
    uint32_t gcap = rd16(r, HDA_GCAP);
    uint32_t in_streams = (gcap >> 8) & 0x0fu;
    uint32_t idx = in_streams;
    uint32_t tag = idx + 1u;
    uint32_t sd = 0x80u + idx * 0x20u;
    uint32_t c = rd32(r, sd + 0x00);
    wr32(r, sd + 0x00, c & ~(0x1eu | 0x02u));
    wr32(r, sd + 0x00, rd32(r, sd + 0x00) | 0x01u);
    for(int i = 0; i < 200; i++) {
        if(rd32(r, sd + 0x00) & 0x01u)
            break;
        usleep(100);
    }
    wr32(r, sd + 0x00, rd32(r, sd + 0x00) & ~0x01u);
    for(int i = 0; i < 200; i++) {
        if(!(rd32(r, sd + 0x00) & 0x01u))
            break;
        usleep(100);
    }
    c = rd32(r, sd + 0x00);
    c &= ~(0x0fu << 20);
    c |= (tag & 0x0fu) << 20;
    c &= ~0x1eu;
    wr32(r, sd + 0x00, c);
    wr32(r, sd + 0x08, 0x10000u);
    wr16(r, sd + 0x12, 0x0011u);
    wr16(r, sd + 0x0c, 15u);
    wr32(r, sd + 0x18, (uint32_t)bdl_pa);
    wr32(r, sd + 0x1c, (uint32_t)(bdl_pa >> 32));
    usleep(1000);
    uint32_t fifo = rd16(r, sd + 0x10);
    hda_verb(r, &ok, addr, 0x01, 0x0705u, 0);
    hda_verb(r, &ok, addr, conv, 0x0705u, 0);
    hda_verb(r, &ok, addr, pin, 0x0705u, 0);
    hda_verb(r, &ok, addr, pin, 0x0707u, 0x40u);
    hda_verb(r, &ok, addr, conv, 0x0200u, 0x11u);
    hda_verb(r, &ok, addr, conv, 0x0706u, (uint8_t)(tag << 4));
    uint32_t fmt = hda_verb(r, &ok, addr, conv, 0x0a00u, 0);
    uint32_t cv = hda_verb(r, &ok, addr, conv, 0x0f06u, 0);
    uint32_t pc = hda_verb(r, &ok, addr, pin, 0x0f07u, 0);
    printf("audioinfo: hdmi play conv=%02x pin=%02x idx=%u tag=%u "
           "bdl=%08x data=%08x fifo=%04x fmt=%04x conv=%04x pc=%04x\n",
            (unsigned)conv, (unsigned)pin, (unsigned)idx, (unsigned)tag,
            (unsigned)(uint32_t)bdl_pa, (unsigned)(uint32_t)data_pa,
            (unsigned)fifo, (unsigned)(fmt & 0xffffu),
            (unsigned)(cv & 0xffffu), (unsigned)(pc & 0xffffu));
    __sync_synchronize();
    c = rd32(r, sd + 0x00);
    wr32(r, sd + 0x00, c | 0x02u);
    uint32_t maxp = 0, lastp = 0;
    for(int i = 0; i < 250; i++) {
        uint32_t p = rd32(r, sd + 0x04);
        if(p != lastp) {
            lastp = p;
            if(p > maxp)
                maxp = p;
        }
        if((i % 50) == 0 || i == 249)
            printf("audioinfo: hdmi lpib[%d]=%u sts=%02x ctl=%08x\n",
                    i, (unsigned)p, (unsigned)rd8(r, sd + 0x03),
                    (unsigned)rd32(r, sd + 0x00));
        usleep(1000);
    }
    c = rd32(r, sd + 0x00);
    wr32(r, sd + 0x00, c & ~0x02u);
    hda_verb(r, &ok, addr, conv, 0x0706u, 0);
    printf("audioinfo: hdmi done conv=%02x maxlpib=%u end=%u ok=%d\n",
            (unsigned)conv, (unsigned)maxp,
            (unsigned)rd32(r, sd + 0x04), ok);
    return maxp > 0 ? 0 : -1;
}

static void hda_corb_probe(volatile uint8_t *r, const char *tag) {
    uint8_t *raw = (uint8_t *)dma_alloc(0x4000);
    if(raw == NULL) {
        printf("audioinfo: corb %s dma_alloc failed\n", tag);
        return;
    }
    ewokos_addr_t pa = dma_phy_addr((ewokos_addr_t)raw);
    uint32_t bump = (uint32_t)(0u - (uint32_t)pa) & 0x7fu;
    uint8_t *buf = raw + bump;
    ewokos_addr_t corb_pa = pa + bump;
    ewokos_addr_t rirb_pa = corb_pa + 2048u;
    for(uint32_t i = 0; i < 0x2000u; i++)
        buf[i] = 0;
    wr8(r, 0x4c, 0);
    wr8(r, 0x5c, 0);
    wr32(r, 0x40, (uint32_t)corb_pa);
    wr32(r, 0x44, (uint32_t)(corb_pa >> 32));
    wr8(r, 0x4e, 0x02);
    wr16(r, 0x48, 0);
    wr16(r, 0x4a, 0x8000);
    for(int i = 0; i < 100; i++) {
        if(rd16(r, 0x4a) & 0x8000)
            break;
        usleep(10);
    }
    wr16(r, 0x4a, 0);
    for(int i = 0; i < 100; i++) {
        if(rd16(r, 0x4a) == 0)
            break;
        usleep(10);
    }
    wr8(r, 0x4c, 0x02);
    wr32(r, 0x50, (uint32_t)rirb_pa);
    wr32(r, 0x54, (uint32_t)(rirb_pa >> 32));
    wr8(r, 0x5e, 0x02);
    wr16(r, 0x58, 0x8000);
    wr16(r, 0x5a, 1);
    wr8(r, 0x5d, 0x05);
    wr8(r, 0x5c, 0x03);
    wr32(r, 0x08, rd32(r, 0x08) | 0x100u);
    ((volatile uint32_t *)(uintptr_t)buf)[1] = 0x000f0000u;
    wr16(r, 0x48, 1);
    uint16_t wp = 0;
    for(int i = 0; i < 200; i++) {
        wp = rd16(r, 0x58);
        if(wp != 0)
            break;
        usleep(1000);
    }
    uint16_t rp = rd16(r, 0x4a);
    volatile uint32_t *rb = (volatile uint32_t *)(uintptr_t)(buf + 2048u);
    printf("audioinfo: corb %s base=%08x/%08x ctl=%02x/%02x size=%02x/%02x "
           "rp=%u wp=%u rirbwp=%u r0=%08x/%08x r1=%08x/%08x\n",
            tag, (unsigned)(uint32_t)corb_pa, (unsigned)(uint32_t)rirb_pa,
            (unsigned)rd8(r, 0x4c), (unsigned)rd8(r, 0x5c),
            (unsigned)rd8(r, 0x4e), (unsigned)rd8(r, 0x5e),
            (unsigned)rp, (unsigned)rd16(r, 0x48), (unsigned)wp,
            (unsigned)rb[0], (unsigned)rb[1], (unsigned)rb[2], (unsigned)rb[3]);
    wr8(r, 0x5c, 0);
    wr8(r, 0x4c, 0);
    dma_free(raw);
}

static int probe_one(uint16_t vendor, uint16_t device, uint64_t va) {
    uint8_t bus = 0, dev = 0, fn = 0;
    uint64_t bar = 0;
    printf("audioinfo: probe %04x:%04x ...\n",
            (unsigned)vendor, (unsigned)device);
    if(pci_find(vendor, device, &bus, &dev, &fn, &bar) != 0) {
        printf("audioinfo: %04x:%04x not found\n",
                (unsigned)vendor, (unsigned)device);
        return -1;
    }
    printf("audioinfo: pci %02x:%02x.%x bar0=%08x%08x\n",
            (unsigned)bus, (unsigned)dev, (unsigned)fn,
            (unsigned)(bar >> 32), (unsigned)bar);
    ewokos_addr_t mapped = syscall3(SYS_MEM_MAP_NOCACHE, va,
            (ewokos_addr_t)bar, HDA_BAR_SIZE);
    if(mapped != va) {
        printf("audioinfo: mmap failed ret=%08x\n", (unsigned)mapped);
        return -1;
    }
    volatile uint8_t *r = (volatile uint8_t *)(uintptr_t)va;
    uint16_t gcap = rd16(r, HDA_GCAP);
    uint8_t vmin = *(volatile uint8_t *)(r + HDA_VMIN);
    uint8_t vmaj = *(volatile uint8_t *)(r + HDA_VMAJ);
    uint16_t outpay = rd16(r, HDA_OUTPAY);
    uint16_t inpay = rd16(r, HDA_INPAY);
    printf("audioinfo: gcap=%04x hda=%u.%u outpay=%u inpay=%u\n",
            (unsigned)gcap, (unsigned)vmaj, (unsigned)vmin,
            (unsigned)outpay, (unsigned)inpay);
    if(hda_reset(r) != 0) {
        printf("audioinfo: reset timeout gctl=%08x\n",
                (unsigned)rd32(r, HDA_GCTL));
        return -1;
    }
    wr32(r, HDA_INTCTL, 0);
    wr32(r, HDA_INTSTS, 0xffffffffu);
    uint16_t st = rd16(r, HDA_STATESTS);
    printf("audioinfo: reset ok gctl=%08x statests=%04x\n",
            (unsigned)rd32(r, HDA_GCTL), (unsigned)st);
    hda_corb_probe(r, (vendor == 0x1002u) ? "hdmi" : "alc");
    for(uint8_t addr = 0; addr < 4; addr++) {
        if(!(st & (1u << addr)) && addr != 0)
            continue;
        int ok = 0;
        uint32_t vid = hda_parm(r, &ok, addr, 0, 0x00);
        if(!ok) {
            printf("audioinfo: codec%u cmd timeout\n", (unsigned)addr);
            continue;
        }
        if(vid == 0xffffffffu && addr != 0) {
            printf("audioinfo: codec%u absent resp=%08x\n",
                    (unsigned)addr, (unsigned)vid);
            continue;
        }
        uint32_t ssid = hda_parm(r, &ok, addr, 0, 0x01);
        uint32_t rev = hda_parm(r, &ok, addr, 0, 0x02);
        uint32_t nc = hda_parm(r, &ok, addr, 0, 0x04);
        uint32_t start = (nc >> 16) & 0x7fffu;
        uint32_t count = nc & 0x7fffu;
        uint32_t fg = 0;
        if(count && start)
            fg = hda_parm(r, &ok, addr, (uint8_t)start, 0x05);
        uint32_t sub = 0;
        if(count && start)
            sub = hda_parm(r, &ok, addr, (uint8_t)start, 0x04);
        uint32_t subverb = hda_verb(r, &ok, addr, (uint8_t)start,
                0x0f20u, 0);
        printf("audioinfo: codec%u vid=%08x ssid=%08x rev=%08x "
               "nodes=%u@%u fg=%08x fgsub=%08x subverb=%08x\n",
                (unsigned)addr, (unsigned)vid, (unsigned)ssid,
                (unsigned)rev, (unsigned)count, (unsigned)start,
                (unsigned)fg, (unsigned)sub, (unsigned)subverb);
        if((vid >> 16) == 0x10ecu) {
            static const uint8_t pins[] = {
                0x12, 0x13, 0x14, 0x17, 0x18, 0x19,
                0x1a, 0x1b, 0x1d, 0x1e, 0x21
            };
            for(uint32_t i = 0; i < sizeof(pins); i++) {
                uint32_t cfg = hda_verb(r, &ok, addr, pins[i], 0x0f1cu, 0);
                uint32_t sense = hda_verb(r, &ok, addr, pins[i], 0x0f09u, 0);
                uint32_t pc = hda_verb(r, &ok, addr, pins[i], 0x0f07u, 0);
                printf("audioinfo: codec%u pin%02x cfg=%08x sense=%08x "
                       "pinctl=%08x\n", (unsigned)addr,
                        (unsigned)pins[i], (unsigned)cfg,
                        (unsigned)sense, (unsigned)pc);
            }
            hda_play_path(r, addr, 0x03, 0x17, 1);
            hda_play_path(r, addr, 0x02, 0x21, 0);
        } else if((vid >> 16) == 0x1002u) {
            hda_play_hdmi(r, addr, 0x02, 0x03);
        }
    }
    return 0;
}

int main(void) {
    probe_one(0x1002, 0x1640, HDA_VA0);
    probe_one(0x1022, 0x15e3, HDA_VA1);
    return 0;
}
