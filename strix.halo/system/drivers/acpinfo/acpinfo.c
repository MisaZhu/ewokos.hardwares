/* ACP PDM/DMIC capture probe for the Strix Halo 1022:15e2 audio coprocessor. */
#include <bsp/x86_pio.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <ewoksys/dma.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#define ACP_BAR_VA   0x8200D20000ULL
#define ACP_BAR_SIZE 0x40000u
#define RING_SIZE    0x9600u
#define ACP7X_DMIC_WINDOW 0x04C00000u
#define ACP_PTE_SCRATCH   0x00010000u
#define ACP_DMIC_PTE_VAL  0x00006000u
#define ACP_SRAM_PTE      0x03800000u

static volatile uint8_t *_r;
static uint8_t _rev;

static uint16_t pci16(uint8_t bus, uint8_t dev, uint8_t fn, uint8_t off) {
    return (uint16_t)(x86_pci_read32(bus, dev, fn, off) >> ((off & 2) * 8));
}

static int pci_prepare(uint8_t bus, uint8_t dev, uint8_t fn) {
    uint32_t cmd = x86_pci_read32(bus, dev, fn, 4);
    x86_pci_write16(bus, dev, fn, 4, (uint16_t)(cmd | 0x0406u));
    if(!(pci16(bus, dev, fn, 6) & 0x10u))
        return 0;
    uint8_t cap = (uint8_t)x86_pci_read32(bus, dev, fn, 0x34);
    for(uint32_t n = 0; cap && n < 48; n++) {
        uint32_t e = x86_pci_read32(bus, dev, fn, cap);
        if((e & 0xffu) == 1u) {
            uint16_t pm = pci16(bus, dev, fn, (uint8_t)(cap + 4));
            x86_pci_write16(bus, dev, fn, (uint8_t)(cap + 4),
                    (uint16_t)(pm & ~3u));
            usleep(10000);
            return 0;
        }
        cap = (uint8_t)(e >> 8);
    }
    return 0;
}

static int find_acp(uint64_t *bar) {
    for(uint32_t bus = 0; bus < 256; bus++) {
        for(uint8_t dev = 0; dev < 32; dev++) {
            for(uint8_t fn = 0; fn < 8; fn++) {
                uint32_t id = x86_pci_read32((uint8_t)bus, dev, fn, 0);
                if((id & 0xffffu) == 0xffffu) {
                    if(fn == 0)
                        break;
                    continue;
                }
                if((id & 0xffffu) != 0x1022u || (id >> 16) != 0x15e2u)
                    continue;
                _rev = (uint8_t)(x86_pci_read32((uint8_t)bus, dev, fn, 8) & 0xffu);
                pci_prepare((uint8_t)bus, dev, fn);
                uint32_t lo = x86_pci_read32((uint8_t)bus, dev, fn, 0x10);
                *bar = lo & ~0xfu;
                return 0;
            }
        }
    }
    return -1;
}

static uint32_t rd32(uint32_t off) {
    return *(volatile uint32_t *)(_r + off);
}

static void wr32(uint32_t off, uint32_t v) {
    *(volatile uint32_t *)(_r + off) = v;
}

static int wait_reg(uint32_t off, uint32_t mask, uint32_t val) {
    for(int i = 0; i < 1000; i++) {
        if((rd32(off) & mask) == val)
            return 0;
        usleep(100);
    }
    return -1;
}

static void dump_state(const char *tag) {
    printf("acpinfo: %s pdm=%08x dma=%08x rb=%08x sz=%08x lnk=%08x "
           "lin=%08x wm=%08x ch=%08x c2c=%08x misc=%08x clk=%08x "
           "c40=%08x c00=%08x c04=%08x c08=%08x c0c=%08x c20=%08x "
           "c24=%08x sg=%08x\n",
            tag, (unsigned)rd32(0x2c04), (unsigned)rd32(0x2c08),
            (unsigned)rd32(0x2c0c), (unsigned)rd32(0x2c10),
            (unsigned)rd32(0x2c14), (unsigned)rd32(0x2c1c),
            (unsigned)rd32(0x2c20), (unsigned)rd32(0x2c28),
            (unsigned)rd32(0x2c2c), (unsigned)rd32(0x2c5c),
            (unsigned)rd32(0x2c60), (unsigned)rd32(0xc40),
            (unsigned)rd32(0xc00), (unsigned)rd32(0xc04),
            (unsigned)rd32(0xc08), (unsigned)rd32(0xc0c),
            (unsigned)rd32(0xc20), (unsigned)rd32(0xc24),
            (unsigned)rd32(0x1420));
}

static int acp_init(void) {
    uint32_t st = rd32(0x1028);
    if(st != 0) {
        if((st & 3u) != 1u)
            wr32(0x1024, 0xffffffffu);
        if(wait_reg(0x1028, 0xffffffffu, 0) != 0)
            return -1;
    }
    wr32(0x1004, 1);
    wr32(0x1000, 1);
    if(wait_reg(0x1000, 0x00010001u, 0x00010001u) != 0)
        return -1;
    wr32(0x1000, 0);
    if(wait_reg(0x1000, 0xffffffffu, 0) != 0)
        return -1;
    wr32(0x1014, 0);
    return 0;
}

static void config_pte(uint64_t ring_pa, uint32_t size) {
    uint32_t pages = (size + 4095u) / 4096u;
    for(uint32_t i = 0; i < pages; i++) {
        uint64_t pa = ring_pa + (uint64_t)i * 4096u;
        uint32_t off = ACP_PTE_SCRATCH + ACP_DMIC_PTE_VAL + i * 8u;
        wr32(off, (uint32_t)pa);
        wr32(off + 4u, (uint32_t)(pa >> 32) | 0x80000000u);
    }
    wr32(0x0c04u, (ACP_SRAM_PTE + 0x0000u) | 0x80000000u);
    wr32(0x0c00u, 2);
    wr32(0x0c0cu, (ACP_SRAM_PTE + 0x4000u) | 0x80000000u);
    wr32(0x0c08u, 2);
    wr32(0x0c24u, ACP_SRAM_PTE | 0x80000000u);
    wr32(0x0c20u, 2);
    wr32(0x0c40u, 1);
}

int main(void) {
    uint64_t bar = 0;
    if(find_acp(&bar) != 0) {
        printf("acpinfo: device not found\n");
        return 1;
    }
    if(syscall3(SYS_MEM_MAP_NOCACHE, ACP_BAR_VA, (ewokos_addr_t)bar,
            ACP_BAR_SIZE) != ACP_BAR_VA) {
        printf("acpinfo: mmap failed\n");
        return 1;
    }
    _r = (volatile uint8_t *)(uintptr_t)ACP_BAR_VA;
    printf("acpinfo: bar=%08x%08x rev=%02x\n", (unsigned)(bar >> 32),
            (unsigned)bar, (unsigned)_rev);
    dump_state("idle");
    if(_rev < 0x70u || _rev > 0x72u) {
        printf("acpinfo: unsupported ACP rev %02x\n", (unsigned)_rev);
        return 1;
    }
    if(acp_init() != 0) {
        printf("acpinfo: acp init failed\n");
        dump_state("init-fail");
        return 1;
    }
    uint8_t *raw = (uint8_t *)dma_alloc(0x20000);
    if(raw == NULL) {
        printf("acpinfo: dma_alloc failed\n");
        return 1;
    }
    ewokos_addr_t pa = dma_phy_addr((ewokos_addr_t)raw);
    uint32_t bump = (uint32_t)(0u - (uint32_t)pa) & 4095u;
    uint8_t *ring = raw + bump;
    ewokos_addr_t ring_pa = pa + bump;
    memset(ring, 0xAA, RING_SIZE);
    config_pte(ring_pa, RING_SIZE);
    wr32(0x2c60, 7);
    wr32(0x2c5c, rd32(0x2c5c) | 0x18u);
    wr32(0x2c28, 0);
    wr32(0x2c2c, 2);
    wr32(0x2c0c, ACP7X_DMIC_WINDOW);
    wr32(0x2c10, RING_SIZE);
    wr32(0x2c20, RING_SIZE / 5u);
    wr32(0x0c40u, 1);
    __sync_synchronize();
    wr32(0x2c04, 1);
    wr32(0x2c08, 1);
    if(wait_reg(0x2c08, 2u, 2u) != 0)
        printf("acpinfo: dma enable timeout\n");
    usleep(100000);
    dump_state("run");
    const uint32_t *w = (const uint32_t *)(uintptr_t)ring;
    uint32_t changed = 0, first_off = 0xffffffffu, nz = 0;
    for(uint32_t i = 0; i < RING_SIZE; i++) {
        if(ring[i] != 0xAAu) {
            changed++;
            if(first_off == 0xffffffffu)
                first_off = i;
        }
    }
    for(uint32_t i = 0; i < RING_SIZE / 4u; i++)
        if(w[i] != 0) nz++;
    printf("acpinfo: dmawrite bytes=%u first=%x nz32=%u "
           "first4=%08x %08x %08x %08x\n",
            (unsigned)changed, (unsigned)first_off, (unsigned)nz,
            (unsigned)w[0], (unsigned)w[1], (unsigned)w[2], (unsigned)w[3]);
    wr32(0x2c04, 0);
    wr32(0x2c08, 0);
    dump_state("stop");
    dma_free(raw);
    return 0;
}
