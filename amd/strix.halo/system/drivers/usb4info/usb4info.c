/* Read-only USB4 host router NHI capability probe (1022:158d/158e). */
#include <bsp/x86_pio.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <stdint.h>
#include <stdio.h>
#include <unistd.h>

#define NHI_BAR_SIZE 0x80000u
#define NHI_VA_BASE  0x8201300000ULL
#define REG_CAPS     0x39640u
#define REG_FW_STS   0x39944u
#define REG_DMA_MISC 0x39864u
#define FW_NVM_AUTH  0x80000000u
#define FW_ICM_EN    0x1u
#define FW_ICM_INV   0x2u

static volatile uint8_t *_map;

static uint32_t rd32(uint32_t off) {
    return *(volatile uint32_t *)(_map + off);
}

int main(void) {
    int found = 0;
    for(uint32_t bus = 0; bus < 256; bus++) {
        for(uint8_t dev = 0; dev < 32; dev++) {
            for(uint8_t fn = 0; fn < 8; fn++) {
                uint32_t id = x86_pci_read32((uint8_t)bus, dev, fn, 0);
                if((id & 0xffffu) == 0xffffu) {
                    if(fn == 0)
                        break;
                    continue;
                }
                uint16_t devid = (uint16_t)(id >> 16);
                if((id & 0xffffu) != 0x1022u ||
                        (devid != 0x158du && devid != 0x158eu))
                    continue;
                uint32_t rev = x86_pci_read32((uint8_t)bus, dev, fn, 8) & 0xffu;
                uint32_t low = x86_pci_read32((uint8_t)bus, dev, fn, 0x10);
                uint64_t bar = low & ~0xfu;
                if(low == 0xffffffffu || (low & 1u) || (low & 6u) != 4u) {
                    printf("usb4info: %02x:%02x.%u bad bar0=%08x\n",
                            (unsigned)bus, (unsigned)dev, (unsigned)fn,
                            (unsigned)low);
                    found++;
                    continue;
                }
                bar |= (uint64_t)x86_pci_read32((uint8_t)bus, dev, fn, 0x14) << 32;
                uint16_t cmd = (uint16_t)x86_pci_read32((uint8_t)bus, dev, fn, 4);
                if(!(cmd & 2u))
                    x86_pci_write16((uint8_t)bus, dev, fn, 4,
                            (uint16_t)(cmd | 2u));
                uint64_t va = NHI_VA_BASE + (uint64_t)found * NHI_BAR_SIZE;
                if(syscall3(SYS_MEM_MAP_NOCACHE, va, (ewokos_addr_t)bar,
                        NHI_BAR_SIZE) != va) {
                    printf("usb4info: %02x:%02x.%u map failed bar=%08x%08x\n",
                            (unsigned)bus, (unsigned)dev, (unsigned)fn,
                            (unsigned)(bar >> 32), (unsigned)bar);
                    found++;
                    continue;
                }
                _map = (volatile uint8_t *)(uintptr_t)va;
                uint32_t caps = rd32(REG_CAPS);
                uint32_t fw = rd32(REG_FW_STS);
                uint32_t dma = rd32(REG_DMA_MISC);
                printf("usb4info: %02x:%02x.%u dev=%04x rev=%02x "
                       "bar0=%08x%08x caps=%08x ver=%u hops=%u fw_sts=%08x "
                       "auth=%u icm=%u/%u dma_misc=%08x\n",
                        (unsigned)bus, (unsigned)dev, (unsigned)fn,
                        (unsigned)devid, (unsigned)rev,
                        (unsigned)(bar >> 32), (unsigned)bar,
                        (unsigned)caps, (unsigned)((caps >> 16) & 0xffu),
                        (unsigned)(caps & 0x3ffu), (unsigned)fw,
                        (unsigned)((fw & FW_NVM_AUTH) != 0),
                        (unsigned)(fw & FW_ICM_EN),
                        (unsigned)((fw & FW_ICM_INV) != 0),
                        (unsigned)dma);
                found++;
            }
        }
    }
    if(!found) {
        printf("usb4info: no 1022:158d/158e host router found\n");
        return 1;
    }
    return 0;
}
