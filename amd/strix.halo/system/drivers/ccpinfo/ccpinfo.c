/* Read-only AMD CCP/ASP (PSP/TEE) version register probe (1022:17e0). */
#include <bsp/x86_pio.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <stdint.h>
#include <stdio.h>
#include <unistd.h>

#define CCP_BAR_INDEX 2
#define CCP_MAP_SIZE  0x20000u
#define CCP_VA        0x8201500000ULL
#define PSPV5_BOOT_INFO_REG 0x109ecu
#define TEEV2_INFO_REG      0x109e8u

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
                if((id & 0xffffu) != 0x1022u || (id >> 16) != 0x17e0u)
                    continue;
                uint8_t off = (uint8_t)(0x10 + CCP_BAR_INDEX * 4);
                uint32_t low = x86_pci_read32((uint8_t)bus, dev, fn, off);
                if(low == 0xffffffffu || (low & 1u) || (low & 6u) != 0u) {
                    printf("ccpinfo: %02x:%02x.%u bad bar2=%08x\n",
                            (unsigned)bus, (unsigned)dev, (unsigned)fn,
                            (unsigned)low);
                    found++;
                    continue;
                }
                uint64_t bar = low & ~0xfu;
                uint16_t cmd = (uint16_t)x86_pci_read32((uint8_t)bus, dev,
                        fn, 4);
                if(!(cmd & 2u))
                    x86_pci_write16((uint8_t)bus, dev, fn, 4,
                            (uint16_t)(cmd | 2u));
                uint64_t va = CCP_VA + (uint64_t)found * CCP_MAP_SIZE;
                if(syscall3(SYS_MEM_MAP_NOCACHE, va, (ewokos_addr_t)bar,
                        CCP_MAP_SIZE) != va) {
                    printf("ccpinfo: %02x:%02x.%u map failed bar=%08x\n",
                            (unsigned)bus, (unsigned)dev, (unsigned)fn,
                            (unsigned)bar);
                    found++;
                    continue;
                }
                _map = (volatile uint8_t *)(uintptr_t)va;
                uint32_t boot = rd32(PSPV5_BOOT_INFO_REG);
                uint32_t tee = rd32(TEEV2_INFO_REG);
                printf("ccpinfo: %02x:%02x.%u id=%04x rev=%02x bar2=%08x "
                       "boot=%08x ver=%02x.%02x.%02x.%02x "
                       "tee=%08x ver=%02x.%02x.%02x.%02x\n",
                        (unsigned)bus, (unsigned)dev, (unsigned)fn,
                        (unsigned)(id >> 16), (unsigned)(x86_pci_read32(
                            (uint8_t)bus, dev, fn, 8) & 0xffu),
                        (unsigned)bar, (unsigned)boot,
                        (unsigned)((boot >> 24) & 0xffu),
                        (unsigned)((boot >> 16) & 0xffu),
                        (unsigned)((boot >> 8) & 0xffu),
                        (unsigned)(boot & 0xffu), (unsigned)tee,
                        (unsigned)((tee >> 24) & 0xffu),
                        (unsigned)((tee >> 16) & 0xffu),
                        (unsigned)((tee >> 8) & 0xffu),
                        (unsigned)(tee & 0xffu));
                found++;
            }
        }
    }
    if(!found) {
        printf("ccpinfo: no 1022:17e0 CCP/ASP found\n");
        return 1;
    }
    return 0;
}
