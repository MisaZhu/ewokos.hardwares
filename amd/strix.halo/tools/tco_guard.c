/* Optional TCO hardware watchdog guard for the Strix Halo test initrd.
 * Arms the AMD FCH TCO timer via the EFCH PM / TCO MMIO windows and pets it
 * until the session lifetime expires or the OS stops running.  At expiry it
 * resets by itself (SYS_PLATFORM_CTL, then execv /bin/reboot without forking)
 * and if that cannot proceed it stops petting so hardware TCO resets.
 * Usage: tco-guard [timeout_sec default=240] [pet_sec default=30]
 *                    [lifetime_sec default=600; 0 disables]
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <ewoksys/syscall.h>

#define PM_PHYS   0xfed80000ULL
#define TCO_PHYS  0xfeb00000ULL
#define PM_VA     0x8f00000000ULL
#define TCO_VA    0x8f00001000ULL
#define PAGE_SIZE 4096ULL
#define PLATFORM_RESET_OP 1u

static volatile uint8_t* map_page(uint64_t va, uint64_t pa) {
    ewokos_addr_t r = syscall3(SYS_MEM_MAP_NOCACHE,
            (ewokos_addr_t)va, (ewokos_addr_t)pa, PAGE_SIZE);
    if(r != (ewokos_addr_t)va)
        return NULL;
    return (volatile uint8_t*)(uintptr_t)va;
}

int main(int argc, char** argv) {
    uint32_t timeout = 240;
    uint32_t pet = 30;
    uint32_t lifetime = 600;
    if(argc > 1)
        timeout = (uint32_t)strtoul(argv[1], NULL, 0);
    if(argc > 2)
        pet = (uint32_t)strtoul(argv[2], NULL, 0);
    if(argc > 3)
        lifetime = (uint32_t)strtoul(argv[3], NULL, 0);
    if(timeout < 10)
        timeout = 10;
    if(pet < 2)
        pet = 2;
    if(pet >= timeout)
        pet = timeout / 3;
    setbuf(stdout, NULL);

    volatile uint8_t* pm = map_page(PM_VA, PM_PHYS);
    volatile uint8_t* tco = map_page(TCO_VA, TCO_PHYS);
    if(pm == NULL || tco == NULL) {
        printf("tco-guard: mmio map failed pm=%p tco=%p\n",
                (const void*)pm, (const void*)tco);
        return 1;
    }

    /* EFCH PM register block is at 0xfed80000 + 0x300. */
    volatile uint8_t *pmreg = pm + 0x300;
    uint8_t dec = pmreg[0x00];
    if((dec & 0x80u) == 0) {
        pmreg[0x00] = (uint8_t)(dec | 0x80u);
        dec = pmreg[0x00];
    }
    uint8_t e3 = pmreg[0x03];
    pmreg[0x03] = (uint8_t)((e3 & ~0x0cu) | 0x03u);
    e3 = pmreg[0x03];

    /* TCO primary window, else the alternate EFCH 0xb00 window. */
    volatile uint32_t* reg = (volatile uint32_t*)tco;
    uint32_t ctrl = reg[0];
    if((ctrl & 0x08u) != 0) {
        reg = (volatile uint32_t*)(pm + 0xb00);
        ctrl = reg[0];
    }
    int hw_armed = 0;
    if((ctrl & 0x08u) != 0) {
        printf("tco-guard: tco disabled dec=%02x e3=%02x ctrl=%08x; "
               "software lifetime only\n",
                (unsigned)dec, (unsigned)e3, (unsigned)ctrl);
    } else {
        /* action=0 (reset), set timeout, start, trigger. */
        ctrl &= ~0x04u;
        reg[0] = ctrl;
        reg[1] = timeout;
        reg[0] = ctrl | 0x01u;
        reg[0] = ctrl | 0x01u | 0x80u;
        hw_armed = 1;
        printf("tco-guard: tco armed dec=%02x e3=%02x base=%p ctrl=%08x "
               "timeout=%u pet=%u lifetime=%u\n",
                (unsigned)dec, (unsigned)e3, (const void*)reg,
                (unsigned)reg[0], (unsigned)timeout, (unsigned)pet,
                (unsigned)lifetime);
    }

    uint32_t elapsed = 0;
    for(;;) {
        uint32_t chunk = pet;
        if(lifetime != 0 && elapsed + chunk >= lifetime)
            chunk = lifetime - elapsed;
        for(uint32_t i = 0; i < chunk; i++)
            usleep(1000000);
        elapsed += chunk;
        if(lifetime != 0 && elapsed >= lifetime)
            break;
        if(hw_armed)
            reg[0] = reg[0] | 0x80u;
    }

    printf("tco-guard: lifetime %u s reached, resetting\n",
            (unsigned)elapsed);
    ewokos_addr_t ret = syscall3(SYS_PLATFORM_CTL, PLATFORM_RESET_OP, 0, 0);
    printf("tco-guard: direct reset returned %lld, exec /bin/reboot\n",
            (long long)ret);
    char* rargv[2] = { "/bin/reboot", NULL };
    execv("/bin/reboot", rargv);
    printf("tco-guard: exec /bin/reboot failed, leaving tco to expire\n");
    return 1;
}
