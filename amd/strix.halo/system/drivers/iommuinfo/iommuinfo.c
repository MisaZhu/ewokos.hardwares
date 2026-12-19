/* Read-only, explicit-unit diagnostics. Firmware retains ownership of the IOMMU. */
#include <x86_iommu.h>
#include <x86_platform.h>
#include <ewoksys/syscall.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#define PCI_VA ((ewokos_addr_t)0x52000000u)
#define MMIO_VA ((ewokos_addr_t)0x52200000u)
#define DTE_VA ((ewokos_addr_t)0x52400000u)
#define PAGE_BYTES 4096u
#define MMIO_BYTES 16384u

_Static_assert(sizeof(x86_iommu_state_t) == 120, "IOMMU unit ABI");
_Static_assert(sizeof(x86_iommu_snapshot_t) == 3856, "IOMMU snapshot ABI");
_Static_assert(sizeof(x86_pci_ecam_info_t) == 520, "ECAM query ABI");

typedef struct {
    const x86_iommu_state_t *unit;
    ewokos_addr_t pci, mmio, dte;
    uint64_t pci_physical;
    unsigned pci_seen;
} reader_context_t;

static int parse_number(const char *text, uint16_t *number) {
    char *end;
    unsigned long value;
    int base;
    /* strtoul otherwise accepts whitespace, signs, and platform-sized overflow. */
    if (!text || text[0] < '0' || text[0] > '9')
        return -1;
    base = text[0] == '0' && (text[1] == 'x' || text[1] == 'X') ? 16 : 10;
    errno = 0;
    value = strtoul(text, &end, base);
    if (errno == ERANGE || end == text || *end != '\0' || value > 0xffffu)
        return -1;
    *number = (uint16_t)value;
    return 0;
}

static int complete_stable(const x86_iommu_state_t *s) {
    const uint32_t required = X86_IOMMU_PCI_VERIFIED | X86_IOMMU_MMIO_SAMPLED;
    const uint32_t known = required | X86_IOMMU_UNSTABLE | X86_IOMMU_ALL_ONES |
        X86_IOMMU_EFR_TABLE_PRESENT | X86_IOMMU_EFR_TABLE_MATCH | X86_IOMMU_EFR_TABLE_MISMATCH;
    return s->error == X86_IOMMU_ERROR_NONE && !s->reserved0 && !(s->flags & ~known) &&
        (s->flags & required) == required && !(s->flags & (X86_IOMMU_UNSTABLE | X86_IOMMU_ALL_ONES));
}

static void print_sample(const char *when, const x86_iommu_state_t *s) {
    printf("iommuinfo: %s segment=0x%04x iommu-devid=0x%04x IVHD=0x%02x cap-offset=0x%04x base=0x%016llx flags=0x%08x error=0x%08x\n",
            when, (unsigned)s->segment, (unsigned)s->devid, (unsigned)s->ivhd_type,
            (unsigned)s->capability_offset, (unsigned long long)s->base, s->flags, s->error);
    printf("iommuinfo: %s PCI identity=0x%08x class=0x%08x cap=0x%08x base-low=0x%08x base-high=0x%08x (base-low bit0 is configuration write-lock, not decode-enable)\n",
            when, s->pci_identity, s->pci_class, s->pci_cap, s->pci_base_low, s->pci_base_high);
    printf("iommuinfo: %s IVRS EFR-image=0x%016llx EFR2-image=0x%016llx (separate from MMIO)\n",
            when, (unsigned long long)s->table_efr, (unsigned long long)s->table_efr2);
    printf("iommuinfo: %s CONTROL=0x%016llx EFR=0x%016llx EFR2=0x%016llx DeviceTable=0x%016llx\n",
            when, (unsigned long long)s->control, (unsigned long long)s->efr,
            (unsigned long long)s->efr2, (unsigned long long)s->device_table);
    printf("iommuinfo: %s STATUS=0x%016llx CommandBuffer=0x%016llx EventBuffer=0x%016llx\n",
            when, (unsigned long long)s->status, (unsigned long long)s->command_buffer,
            (unsigned long long)s->event_buffer);
    if (!complete_stable(s)) {
        printf("iommuinfo: %s incomplete/error/unstable sample; no stable configuration inferred\n", when);
        return;
    }
    printf("iommuinfo: %s sampled configuration IommuEn(bit0)=%u cmd(bit12)=%u evt(bit2)=%u GT(bit16)=%u GA(bit17)=%u XT(bit50)=%u IA-support(EFR bit6)=%u (support only, not IR enable)\n",
            when, (unsigned)(s->control & 1u), (unsigned)((s->control >> 12) & 1u),
            (unsigned)((s->control >> 2) & 1u), (unsigned)((s->control >> 16) & 1u),
            (unsigned)((s->control >> 17) & 1u), (unsigned)((s->control >> 50) & 1u),
            (unsigned)((s->efr >> 6) & 1u));
}

static int unmap_range(ewokos_addr_t *mapping, uint32_t length) {
    ewokos_addr_t va = *mapping;
    if (!va)
        return 0;
    *mapping = 0; /* Never retry or access a mapping after a failed teardown. */
    if (syscall3(SYS_MEM_UNMAP, va, length, 0) != 0) {
        fprintf(stderr, "iommuinfo: unmap failed va=0x%08llx bytes=%u; no further access to this range\n",
                (unsigned long long)va, length);
        return -1;
    }
    return 0;
}

static int cleanup(reader_context_t *ctx) {
    int result = 0;
    if (unmap_range(&ctx->dte, PAGE_BYTES) != 0)
        result = 1;
    if (unmap_range(&ctx->mmio, MMIO_BYTES) != 0)
        result = 1;
    if (unmap_range(&ctx->pci, PAGE_BYTES) != 0)
        result = 1;
    return result;
}

static int map_range(ewokos_addr_t va, uint64_t physical, uint32_t length,
        ewokos_addr_t *mapping) {
    if (!physical || (physical & (PAGE_BYTES - 1u)) ||
            physical > (uint64_t)UINTPTR_MAX - (length - 1u)) {
        fprintf(stderr, "iommuinfo: invalid physical mapping range\n");
        return -1;
    }
    *mapping = syscall3(SYS_MEM_MAP_NOCACHE, va, (ewokos_addr_t)physical, length);
    if (*mapping != va) {
        fprintf(stderr, "iommuinfo: map failed or returned unexpected VA (requested 0x%08llx)\n",
                (unsigned long long)va);
        /* The common exit also releases a non-contract nonzero return address. */
        return -1;
    }
    return 0;
}

static int pci_read32(void *context, uint16_t segment, uint16_t devid,
        uint32_t offset, uint32_t *value) {
    reader_context_t *ctx = context;
    uint32_t cap = ctx->unit->capability_offset;
    unsigned slot;
    if (!value || ctx->pci != PCI_VA || segment != ctx->unit->segment ||
            devid != ctx->unit->devid || (offset & 3u) || offset > PAGE_BYTES - 4u)
        return -1;
    if (offset == 0)
        slot = 0;
    else if (offset == 8)
        slot = 1;
    else if (offset == cap)
        slot = 2;
    else if (offset == cap + 4u)
        slot = 3;
    else if (offset == cap + 8u)
        slot = 4;
    else
        return -1;
    *value = ((const volatile uint32_t *)(uintptr_t)ctx->pci)[offset / 4u];
    ctx->pci_seen |= 1u << slot;
    return 0;
}

static int mmio_read64(void *context, uint64_t address, uint64_t *value) {
    reader_context_t *ctx = context;
    uint64_t offset;
    if (!value || ctx->pci_seen != 31u || address < ctx->unit->base)
        return -1;
    offset = address - ctx->unit->base;
    /* No arbitrary aperture reads. Shared sampling calls here only after PCI verification. */
    switch (offset) {
    case 0: case 0x08: case 0x10: case 0x18: case 0x30: case 0x1a0: case 0x2020:
        break;
    default:
        return -1;
    }
    if (!ctx->mmio && map_range(MMIO_VA, ctx->unit->base, MMIO_BYTES, &ctx->mmio) != 0)
        return -1;
    if (ctx->mmio != MMIO_VA)
        return -1;
    *value = *(const volatile uint64_t *)(uintptr_t)(ctx->mmio + (ewokos_addr_t)offset);
    return 0;
}

static const x86_iommu_reader_t reader = {pci_read32, mmio_read64};

static int raw_changed(const x86_iommu_state_t *a, const x86_iommu_state_t *b) {
    return a->pci_identity != b->pci_identity || a->pci_class != b->pci_class ||
        a->pci_cap != b->pci_cap || a->pci_base_low != b->pci_base_low ||
        a->pci_base_high != b->pci_base_high || a->control != b->control ||
        a->status != b->status || a->device_table != b->device_table ||
        a->command_buffer != b->command_buffer || a->event_buffer != b->event_buffer ||
        a->efr != b->efr || a->efr2 != b->efr2;
}

static int inspect_dte(reader_context_t *ctx, const x86_iommu_state_t *live,
        uint16_t requester) {
    x86_iommu_state_t after = {0};
    x86_iommu_dte_t decoded;
    uint8_t raw[32];
    uint64_t page;
    uint32_t offset;
    printf("iommuinfo: explicit requester-id=0x%04x (used unchanged; no HID/alias translation guessed)\n",
            (unsigned)requester);
    if (live->device_table == 0) {
        fprintf(stderr, "iommuinfo: DeviceTable=0; DTE is not readable\n");
        return 1;
    }
    if (x86_iommu_dte_location(live->device_table, requester, &page, &offset) != 0 ||
            (page & (PAGE_BYTES - 1u)) || (offset & 31u) || offset > PAGE_BYTES - sizeof(raw)) {
        fprintf(stderr, "iommuinfo: invalid DeviceTable or requester outside table bounds; DTE not readable\n");
        return 1;
    }
    printf("iommuinfo: DTE page=0x%016llx offset=0x%03x\n", (unsigned long long)page, offset);
    if (page > (uint64_t)UINTPTR_MAX - (PAGE_BYTES - 1u) ||
            syscall3(SYS_PLATFORM_CTL, X86_PLATFORM_PHYS_RAM_CHECK,
                (ewokos_addr_t)page, PAGE_BYTES) != 0) {
        fprintf(stderr, "iommuinfo: DTE page rejected by firmware-RAM qualification (root required); not mapped\n");
        return 1;
    }
    if (page == ctx->pci_physical ||
            (page >= ctx->unit->base && page - ctx->unit->base < MMIO_BYTES)) {
        fprintf(stderr, "iommuinfo: DTE page overlaps PCI/IOMMU MMIO; not mapped\n");
        return 1;
    }
    if (map_range(DTE_VA, page, PAGE_BYTES, &ctx->dte) != 0)
        return 1;
    const volatile uint8_t *source = (const volatile uint8_t *)(uintptr_t)(ctx->dte + offset);
    for (unsigned i = 0; i < sizeof(raw); ++i)
        raw[i] = source[i];
    /* Bracket the copy with complete shared samples, including fresh PCI verification. */
    ctx->pci_seen = 0;
    int sampled = x86_iommu_sample_unit(ctx->unit, &reader, ctx, &after);
    if (sampled == 0 && complete_stable(&after) &&
            (after.control != live->control || after.device_table != live->device_table))
        after.flags |= X86_IOMMU_UNSTABLE; /* Unstable across the DTE-copy interval. */
    print_sample("live-after-DTE", &after);
    if (sampled != 0 || !complete_stable(&after) || after.control != live->control ||
            after.device_table != live->device_table) {
        fprintf(stderr, "iommuinfo: unstable/error DTE recheck; copied bytes discarded, no configuration inferred\n");
        return 1;
    }
    if (x86_iommu_decode_dte(raw, &decoded) != 0) {
        fprintf(stderr, "iommuinfo: DTE decode failed\n");
        return 1;
    }
    printf("iommuinfo: DTE requester-id=0x%04x words[0]=0x%016llx words[1]=0x%016llx words[2]=0x%016llx words[3]=0x%016llx\n",
            (unsigned)requester, (unsigned long long)decoded.words[0],
            (unsigned long long)decoded.words[1], (unsigned long long)decoded.words[2],
            (unsigned long long)decoded.words[3]);
    printf("iommuinfo: DTE host_root=0x%016llx irq_root=0x%016llx domain=%u mode=%u valid=%u translation_valid=%u read=%u write=%u\n",
            (unsigned long long)decoded.host_root, (unsigned long long)decoded.irq_root,
            decoded.domain, decoded.mode, decoded.valid, decoded.translation_valid,
            decoded.read, decoded.write);
    printf("iommuinfo: DTE irq_table_enable(word2 bit0)=%u irq_control(word2 bits61:60)=%u (2=remap configuration)\n",
            decoded.irq_table_enable, decoded.irq_control);
    printf("iommuinfo: DTE configured only; actual DMA/IRQ not verified; GA/XT/IA support do not establish effective IRQ routing\n");
    return 0;
}

static int inspect_unit(const x86_iommu_state_t *unit, int has_requester, uint16_t requester) {
    x86_pci_ecam_info_t ecam = {0};
    const x86_pci_ecam_region_t *region = NULL;
    x86_iommu_state_t live = {0};
    reader_context_t ctx = {0};
    uint8_t bus = (uint8_t)(unit->devid >> 8);
    uint8_t dev = (uint8_t)((unit->devid >> 3) & 31u);
    uint8_t fn = (uint8_t)(unit->devid & 7u);
    uint64_t physical;
    int result = 1;
    ctx.unit = unit;
    if (unit->error || unit->reserved0 ||
            (unit->ivhd_type != 0x10 && unit->ivhd_type != 0x11 && unit->ivhd_type != 0x40) ||
            !unit->base || (unit->base & (MMIO_BYTES - 1u)) ||
            unit->base > (uint64_t)UINTPTR_MAX - MMIO_BYTES ||
            (unit->capability_offset & 3u) || unit->capability_offset > PAGE_BYTES - 12u) {
        fprintf(stderr, "iommuinfo: early unit error or invalid/conflicting metadata; live access refused\n");
        return 1;
    }
    if (syscall3(SYS_PLATFORM_CTL, X86_PLATFORM_ECAM_INFO,
                (ewokos_addr_t)&ecam, sizeof(ecam)) != 0) {
        fprintf(stderr, "iommuinfo: ECAM query unavailable (root required); no CF8 fallback\n");
        return 1;
    }
    if (ecam.count > X86_PCI_ECAM_MAX_REGIONS || ecam.reserved) {
        fprintf(stderr, "iommuinfo: invalid ECAM metadata\n");
        return 1;
    }
    for (uint32_t i = 0; i < ecam.count; ++i) {
        const x86_pci_ecam_region_t *r = &ecam.regions[i];
        if (r->segment != unit->segment || bus < r->start_bus || bus > r->end_bus)
            continue;
        if (region) {
            fprintf(stderr, "iommuinfo: ambiguous ECAM region for unit\n");
            return 1;
        }
        region = r;
    }
    if (!region) {
        fprintf(stderr, "iommuinfo: no ECAM region covers unit\n");
        return 1;
    }
    if (x86_pci_ecam_address(region, unit->segment, bus, dev, fn, 0, &physical) != 0) {
        fprintf(stderr, "iommuinfo: invalid ECAM function address\n");
        return 1;
    }
    printf("iommuinfo: live BDF=0x%04x:0x%02x:0x%02x.%u PCI-page=0x%016llx\n",
            (unsigned)unit->segment, (unsigned)bus, (unsigned)dev, (unsigned)fn,
            (unsigned long long)physical);
    ctx.pci_physical = physical;
    if (map_range(PCI_VA, physical, PAGE_BYTES, &ctx.pci) != 0)
        goto done;
    int sampled = x86_iommu_sample_unit(unit, &reader, &ctx, &live);
    print_sample("live", &live);
    if (sampled == 0 && complete_stable(&live))
        printf("iommuinfo: early/live raw-changed=%s control/devtable-changed=%s (early snapshot retained; observations at different times)\n",
                raw_changed(unit, &live) ? "yes" : "no",
                unit->control != live.control || unit->device_table != live.device_table ? "yes" : "no");
    else
        printf("iommuinfo: early/live raw comparison unavailable for failed/unstable sample; early snapshot retained\n");
    if (sampled != 0 || !complete_stable(&live)) {
        fprintf(stderr, "iommuinfo: live sample failed/incomplete/unstable; no DTE access or stable inference\n");
        goto done;
    }
    result = has_requester ? inspect_dte(&ctx, &live, requester) : 0;
done:
    if (cleanup(&ctx) != 0)
        result = 1;
    return result;
}

int main(int argc, char **argv) {
    x86_iommu_snapshot_t snapshot = {0};
    const x86_iommu_state_t *selected = NULL;
    uint16_t segment = 0, devid = 0, requester = 0;
    if (argc != 1 && argc != 3 && argc != 4) {
        fprintf(stderr, "usage: iommuinfo [<segment> <iommu-devid> [<requester-id>]]\n");
        return 1;
    }
    if (argc > 1 && (parse_number(argv[1], &segment) != 0 ||
                parse_number(argv[2], &devid) != 0 ||
                (argc == 4 && parse_number(argv[3], &requester) != 0))) {
        fprintf(stderr, "iommuinfo: invalid argument; use 16-bit decimal or 0x literals\n");
        return 1;
    }
    if (syscall3(SYS_PLATFORM_CTL, X86_PLATFORM_IOMMU_SNAPSHOT,
                (ewokos_addr_t)&snapshot, sizeof(snapshot)) != 0) {
        fprintf(stderr, "iommuinfo: early snapshot unavailable (root required)\n");
        return 1;
    }
    if (snapshot.version != X86_IOMMU_SNAPSHOT_VERSION ||
            snapshot.count > X86_IOMMU_MAX_UNITS || snapshot.reserved ||
            (snapshot.flags & ~X86_IOMMU_SNAPSHOT_UNSUPPORTED_IVRS)) {
        fprintf(stderr, "iommuinfo: invalid snapshot metadata\n");
        return 1;
    }
    printf("iommuinfo: early immutable snapshot version=%u count=%u flags=0x%08x\n",
            snapshot.version, snapshot.count, snapshot.flags);
    printf("iommuinfo: captured at sys_info_init_arch before NVMe initialization/kernel DMA; describes that sampling time only, not future firmware/SMM changes\n");
    printf("iommuinfo: read-only diagnostic; configured only; actual DMA/IRQ not verified\n");
    for (uint32_t i = 0; i < snapshot.count; ++i)
        print_sample("early", &snapshot.units[i]);
    if (argc == 1)
        return 0; /* No ECAM query, mappings, hardware accesses, or writes. */
    for (uint32_t i = 0; i < snapshot.count; ++i) {
        const x86_iommu_state_t *s = &snapshot.units[i];
        if (s->segment != segment || s->devid != devid)
            continue;
        if (selected) {
            fprintf(stderr, "iommuinfo: ambiguous snapshot unit; unique match required\n");
            return 1;
        }
        selected = s;
    }
    if (!selected) {
        fprintf(stderr, "iommuinfo: no snapshot unit matches segment/iommu-devid\n");
        return 1;
    }
    return inspect_unit(selected, argc == 4, requester);
}
