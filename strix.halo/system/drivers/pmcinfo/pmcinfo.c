/* Read-only AMD PMC SMU mailbox probe (ACPI AMDI000B / SMN). */
#include <bsp/x86_pio.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <stdint.h>
#include <stdio.h>
#include <unistd.h>

#define SMN_INDEX 0x60
#define SMN_DATA  0x64
#define PMC_BASE_LO 0x13B102E8u
#define PMC_BASE_HI 0x13B102ECu
#define PMC_OFFSET  0x10000u
#define PMC_SIZE    0x1000u
#define PMC_VA      0x8200D80000ULL
#define PMC_RESPONSE 0x980u
#define PMC_ARGUMENT 0x9bcu
#define PMC_MESSAGE  0x938u
#define SMU_GET_VERSION 0x02u

static volatile uint8_t *_r;
static uint32_t rd32(uint32_t off) {
    return *(volatile uint32_t *)(_r + off);
}
static void wr32(uint32_t off, uint32_t v) {
    *(volatile uint32_t *)(_r + off) = v;
}
static int smn_read(uint32_t addr, uint32_t *val) {
    x86_pci_write32(0, 0, 0, SMN_INDEX, addr);
    uint32_t v = x86_pci_read32(0, 0, 0, SMN_DATA);
    if(v == 0xffffffffu)
        return -1;
    *val = v;
    return 0;
}
static int wait_response(uint32_t *out) {
    for(int i = 0; i < 20000; i++) {
        uint32_t v = rd32(PMC_RESPONSE);
        if(v != 0) {
            *out = v;
            return 0;
        }
        usleep(50);
    }
    return -1;
}
int main(void) {
    uint32_t lo = 0, hi = 0;
    if(smn_read(PMC_BASE_LO, &lo) != 0 || smn_read(PMC_BASE_HI, &hi) != 0) {
        printf("pmcinfo: smn base read failed\n");
        return 1;
    }
    uint64_t base = ((uint64_t)(hi & 0xffffu) << 32) | (lo & 0xfff00000u);
    uint64_t pa = base + PMC_OFFSET;
    printf("pmcinfo: base=%08x%08x map=%08x%08x\n",
            (unsigned)(base >> 32), (unsigned)base,
            (unsigned)(pa >> 32), (unsigned)pa);
    if(syscall3(SYS_MEM_MAP_NOCACHE, PMC_VA, (ewokos_addr_t)pa,
            PMC_SIZE) != PMC_VA) {
        printf("pmcinfo: map failed\n");
        return 1;
    }
    _r = (volatile uint8_t *)(uintptr_t)PMC_VA;
    uint32_t resp = rd32(PMC_RESPONSE);
    if(resp == 0) {
        for(int i = 0; i < 20000 && resp == 0; i++) {
            usleep(50);
            resp = rd32(PMC_RESPONSE);
        }
    }
    printf("pmcinfo: initial response=%08x argument=%08x message=%08x\n",
            (unsigned)resp, (unsigned)rd32(PMC_ARGUMENT),
            (unsigned)rd32(PMC_MESSAGE));
    if(resp == 0) {
        printf("pmcinfo: no initial response\n");
        return 1;
    }
    wr32(PMC_RESPONSE, 0);
    wr32(PMC_ARGUMENT, 0);
    wr32(PMC_MESSAGE, SMU_GET_VERSION);
    if(wait_response(&resp) != 0) {
        printf("pmcinfo: SMU GET_VERSION timeout\n");
        return 1;
    }
    __asm__ volatile("mfence" ::: "memory");
    uint32_t val = rd32(PMC_ARGUMENT);
    printf("pmcinfo: get_version response=%08x value=%08x program=%u "
           "version=%u.%u.%u\n", (unsigned)resp, (unsigned)val,
            (unsigned)((val >> 24) & 0xffu),
            (unsigned)((val >> 16) & 0xffu),
            (unsigned)((val >> 8) & 0xffu),
            (unsigned)(val & 0xffu));
    return resp == 1 ? 0 : 1;
}
