#ifndef BSP_X86_PCI_WALK_H
#define BSP_X86_PCI_WALK_H

#include <stdint.h>

typedef struct {
    uint8_t bus;
    uint8_t dev;
    uint8_t fn;
    uint16_t vendor;
    uint16_t device;
} x86_pci_dev_t;

typedef int (*x86_pci_match_fn)(const x86_pci_dev_t* dev, void* ctx);

typedef struct {
    x86_pci_match_fn match;
    void* ctx;
    uint8_t visited[32];
} x86_pci_walk_state_t;

static inline int x86_pci_walk_bus(uint8_t bus, x86_pci_walk_state_t* s) {
    if(s->visited[bus >> 3] & (uint8_t)(1u << (bus & 7)))
        return 0;
    s->visited[bus >> 3] |= (uint8_t)(1u << (bus & 7));
    for(uint32_t dev = 0; dev < 32; dev++) {
        uint32_t id0 = x86_pci_read32(bus, (uint8_t)dev, 0, 0);
        if((id0 & 0xffffu) == 0xffffu)
            continue;
        for(uint32_t fn = 0; fn < 8; fn++) {
            uint32_t id = fn == 0 ? id0 :
                    x86_pci_read32(bus, (uint8_t)dev, (uint8_t)fn, 0);
            if((id & 0xffffu) == 0xffffu)
                continue;
            x86_pci_dev_t e;
            e.bus = bus;
            e.dev = (uint8_t)dev;
            e.fn = (uint8_t)fn;
            e.vendor = (uint16_t)(id & 0xffffu);
            e.device = (uint16_t)(id >> 16);
            int r = s->match(&e, s->ctx);
            if(r != 0)
                return r;
            uint32_t cls = x86_pci_read32(bus, (uint8_t)dev, (uint8_t)fn, 0x08);
            if(((cls >> 16) & 0xffffu) == 0x0604u) {
                uint32_t buses = x86_pci_read32(bus, (uint8_t)dev,
                        (uint8_t)fn, 0x18);
                uint8_t sec = (uint8_t)(buses >> 8);
                if(sec != 0 && sec != bus) {
                    int rr = x86_pci_walk_bus(sec, s);
                    if(rr != 0)
                        return rr;
                }
            }
            if(fn == 0) {
                uint32_t hdr = x86_pci_read32(bus, (uint8_t)dev, 0, 0x0c);
                if(!(hdr & 0x00800000u))
                    break;
            }
        }
    }
    return 0;
}

static inline int x86_pci_walk(x86_pci_match_fn match, void* ctx) {
    x86_pci_walk_state_t s;
    for(int i = 0; i < 32; i++)
        s.visited[i] = 0;
    s.match = match;
    s.ctx = ctx;
    return x86_pci_walk_bus(0, &s);
}

#endif
