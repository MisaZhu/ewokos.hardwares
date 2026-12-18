/* Explicit-BDF, read-only ECAM diagnostics; never probe on startup. */
#include <x86_acpi.h>
#include <x86_platform.h>
#include <bsp/x86_pio.h>
#include <ewoksys/syscall.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#define PCIINFO_VA ((ewokos_addr_t)0x52000000u)
#define PCIINFO_PAGE_SIZE 4096u

_Static_assert(sizeof(x86_pci_ecam_region_t) == 16, "ECAM region ABI");
_Static_assert(sizeof(x86_pci_ecam_info_t) == 520, "ECAM query ABI");

static int parse_number(const char *text, unsigned long maximum,
        uint32_t *number) {
    char *end;
    unsigned long value;
    int base;
    /* strtoul accepts signs/whitespace: neither belongs to a BDF literal. */
    if (text == NULL || text[0] < '0' || text[0] > '9')
        return -1;
    base = text[0] == '0' && (text[1] == 'x' || text[1] == 'X') ? 16 : 10;
    errno = 0;
    value = strtoul(text, &end, base);
    if (errno == ERANGE || end == text || *end != '\0' || value > maximum)
        return -1;
    *number = (uint32_t)value;
    return 0;
}

static int unmap_page(ewokos_addr_t va) {
    if (syscall3(SYS_MEM_UNMAP, va, PCIINFO_PAGE_SIZE, 0) != 0) {
        fprintf(stderr, "pciinfo: unmap failed; exiting without further access\n");
        return 1;
    }
    return 0;
}

static int extended_capabilities(const volatile uint32_t *config) {
    uint8_t visited[128] = {0}; /* One bit per DWORD in this function's page. */
    uint32_t offset = 0x100;
    uint32_t count = 0;
    for (uint32_t step = 0; step < 1024; ++step) {
        uint32_t slot, header, id, version, next;
        if (offset < 0x100 || offset > 0xffc || (offset & 3u) != 0) {
            fprintf(stderr, "pciinfo: invalid ecap offset=0x%03x\n", offset);
            return 1;
        }
        slot = offset >> 2;
        if ((visited[slot >> 3] & (1u << (slot & 7u))) != 0) {
            fprintf(stderr, "pciinfo: ecap cycle off=0x%03x\n", offset);
            return 1;
        }
        visited[slot >> 3] |= (uint8_t)(1u << (slot & 7u));
        header = config[slot]; /* Read the entire header, not just its ID. */
        if (header == 0) {
            if (count == 0)
                printf("pciinfo: ecap none (no extended-capability evidence)\n");
            return 0;
        }
        if (header == UINT32_MAX) {
            fprintf(stderr, "pciinfo: ecap all-ones off=0x%03x\n", offset);
            return 1;
        }
        id = header & 0xffffu;
        version = (header >> 16) & 0xfu;
        next = (header >> 20) & 0xfffu;
        printf("pciinfo: ecap off=0x%03x id=0x%04x version=%u next=0x%03x\n",
                offset, id, version, next);
        /* Zero/ffff IDs and version zero are invalid, not unknown features. */
        if (id == 0 || id == 0xffffu || version == 0) {
            fprintf(stderr, "pciinfo: invalid ecap id/version off=0x%03x\n", offset);
            return 1;
        }
        ++count;
        if (next == 0)
            return 0;
        if (next < 0x100 || next > 0xffc || (next & 3u) != 0) {
            fprintf(stderr, "pciinfo: invalid ecap next=0x%03x\n", next);
            return 1;
        }
        offset = next;
    }
    fprintf(stderr, "pciinfo: ecap traversal limit exceeded\n");
    return 1;
}

static int inspect_function(const volatile uint32_t *config, uint16_t segment,
        uint8_t bus, uint8_t device, uint8_t function) {
    uint32_t identity = config[0];
    uint32_t vendor = identity & 0xffffu;
    uint32_t product = identity >> 16;
    if (vendor == 0 || vendor == 0xffffu || product == 0 || product == 0xffffu) {
        fprintf(stderr, "pciinfo: absent/invalid function identity=0x%08x\n", identity);
        return 1;
    }
    printf("pciinfo: vendor=0x%04x device=0x%04x\n", vendor, product);
    if (segment == 0) {
        static const uint8_t offsets[] = {0, 8, 0x0c, 0x10, 0x14};
        for (uint32_t i = 0; i < sizeof(offsets) / sizeof(offsets[0]); ++i) {
            uint32_t ecam = config[offsets[i] >> 2];
            uint32_t legacy = x86_pci_read32(bus, device, function, offsets[i]);
            if (ecam != legacy) {
                fprintf(stderr, "pciinfo: legacy mismatch off=0x%02x ecam=0x%08x legacy=0x%08x\n",
                        (unsigned)offsets[i], ecam, legacy);
                return 1;
            }
        }
        printf("pciinfo: legacy agreement=5\n");
    } else {
        printf("pciinfo: legacy comparison unavailable for segment=0x%04x\n",
                (unsigned)segment);
    }
    return extended_capabilities(config);
}

int main(int argc, char **argv) {
    x86_pci_ecam_info_t info = {0};
    const x86_pci_ecam_region_t *region = NULL;
    uint32_t bdf[4] = {0};
    uint64_t physical;
    ewokos_addr_t mapped;
    int result;
    if (argc != 1 && argc != 5) {
        fprintf(stderr, "usage: pciinfo [<segment> <bus> <device> <function>]\n");
        return 1;
    }
    if (argc == 5 &&
            (parse_number(argv[1], 0xffffu, &bdf[0]) != 0 ||
             parse_number(argv[2], 0xffu, &bdf[1]) != 0 ||
             parse_number(argv[3], 31u, &bdf[2]) != 0 ||
             parse_number(argv[4], 7u, &bdf[3]) != 0)) {
        fprintf(stderr, "pciinfo: invalid BDF; use decimal or 0x literals\n");
        return 1;
    }
    if (syscall3(SYS_PLATFORM_CTL, X86_PLATFORM_ECAM_INFO,
                (ewokos_addr_t)&info, sizeof(info)) != 0) {
        fprintf(stderr, "pciinfo: ECAM query unavailable (root required)\n");
        return 1;
    }
    printf("pciinfo: ecam regions=%u\n", info.count);
    if (info.count > X86_PCI_ECAM_MAX_REGIONS) {
        fprintf(stderr, "pciinfo: invalid ECAM region count\n");
        return 1;
    }
    for (uint32_t i = 0; i < info.count; ++i) {
        const x86_pci_ecam_region_t *r = &info.regions[i];
        printf("pciinfo: region=%u base=0x%016llx segment=0x%04x buses=0x%02x-0x%02x\n",
                i, (unsigned long long)r->base, (unsigned)r->segment,
                (unsigned)r->start_bus, (unsigned)r->end_bus);
    }
    if (info.count == 0) {
        fprintf(stderr, "pciinfo: no ECAM regions available\n");
        return 1;
    }
    if (argc == 1)
        return 0;
    for (uint32_t i = 0; i < info.count; ++i) {
        const x86_pci_ecam_region_t *r = &info.regions[i];
        if (r->segment != bdf[0] || bdf[1] < r->start_bus || bdf[1] > r->end_bus)
            continue;
        if (region != NULL) {
            fprintf(stderr, "pciinfo: ambiguous ECAM region for BDF\n");
            return 1;
        }
        region = r;
    }
    if (region == NULL) {
        fprintf(stderr, "pciinfo: no ECAM region covers BDF\n");
        return 1;
    }
    if (x86_pci_ecam_address(region, (uint16_t)bdf[0], (uint8_t)bdf[1],
                (uint8_t)bdf[2], (uint8_t)bdf[3], 0, &physical) != 0 ||
            physical > (uint64_t)UINTPTR_MAX || (physical & 4095u) != 0) {
        fprintf(stderr, "pciinfo: invalid ECAM function address\n");
        return 1;
    }
    printf("pciinfo: bdf=0x%04x:0x%02x:0x%02x.%u page=0x%016llx va=0x%08llx\n",
            bdf[0], bdf[1], bdf[2], bdf[3], (unsigned long long)physical,
            (unsigned long long)PCIINFO_VA);
    mapped = syscall3(SYS_MEM_MAP_NOCACHE, PCIINFO_VA,
            (ewokos_addr_t)physical, PCIINFO_PAGE_SIZE);
    if (mapped != PCIINFO_VA) {
        fprintf(stderr, "pciinfo: map failed or returned unexpected VA\n");
        /* Even a non-contract nonzero result must not leave a mapping behind. */
        if (mapped != 0)
            (void)unmap_page(mapped);
        return 1;
    }
    result = inspect_function((const volatile uint32_t *)(uintptr_t)mapped,
            (uint16_t)bdf[0], (uint8_t)bdf[1], (uint8_t)bdf[2], (uint8_t)bdf[3]);
    if (unmap_page(mapped) != 0)
        result = 1;
    return result;
}
