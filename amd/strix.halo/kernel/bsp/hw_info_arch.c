#include <kernel/hw_info.h>
#include <kernel/kernel.h>
#include <kernel/core.h>
#include <kernel/system.h>
#include <mm/mmu.h>
#include <mm/kalloc.h>
#include <kprintf.h>
#include <kstring.h>
#include <stdbool.h>
#include <stddef.h>
#include "x86_machine_smp.h"
#include "ioapic.h"
#include "x86_platform.h"
#include "x86_bootinfo.h"
#include <x86_iommu.h>

extern uint32_t interrupt_table_start;

/* bootinfo physical address stashed by uefi_entry in arch/x64/boot.S (0 = BIOS boot) */
extern uint64_t x86_uefi_bootinfo;

/* ramdisk rootfs physical range (bootinfo v3, 0 = not provided; consumed by bsp/sd.c) */
uint64_t x86_rd_base = 0;
uint64_t x86_rd_size = 0;

/* Platform-specific data (source instance of sys_info_t.platform_data,
 * read by user space via SYS_GET_SYS_INFO); layout in ../include/x86_platform.h */
x86_platform_data_t x86_platform_data;
static x86_pci_ecam_info_t x86_ecam_info;
static x86_iommu_snapshot_t x86_iommu_boot_snapshot;

int32_t x86_iommu_get_boot_snapshot(x86_iommu_snapshot_t *snapshot) {
    if (snapshot == NULL || x86_iommu_boot_snapshot.version != 1) return -1;
    memcpy(snapshot, &x86_iommu_boot_snapshot, sizeof(*snapshot));
    return 0;
}
static uint8_t x86_ivrs_copy[X86_ACPI_TABLE_MAX_BYTES];
static uint8_t x86_vfct_copy[X86_ACPI_TABLE_MAX_BYTES];
static uint32_t x86_ivrs_length;
static uint32_t x86_vfct_length;

int32_t x86_acpi_get_table(uint32_t table, const uint8_t **data, uint32_t *length) {
    if (data == NULL || length == NULL) return -1;
    *data = NULL;
    *length = 0;
    if (table == X86_ACPI_TABLE_IVRS && x86_ivrs_length != 0) {
        *data = x86_ivrs_copy;
        *length = x86_ivrs_length;
    } else if (table == X86_ACPI_TABLE_VFCT && x86_vfct_length != 0) {
        *data = x86_vfct_copy;
        *length = x86_vfct_length;
    } else {
        return -1;
    }
    return 0;
}

int32_t x86_pci_ecam_get_info(x86_pci_ecam_info_t *info) {
    if (info == NULL || x86_ecam_info.count == 0) return -1;
    memcpy(info, &x86_ecam_info, sizeof(*info));
    return 0;
}

ewokos_addr_t _core_base_offset = 0;

typedef struct __attribute__((packed)) {
    char signature[4];
    uint32_t config_table;
    uint8_t length;
    uint8_t spec_rev;
    uint8_t checksum;
    uint8_t feature1;
    uint8_t feature2;
    uint8_t feature3[3];
} x86_mp_floating_t;

typedef struct __attribute__((packed)) {
    char signature[4];
    uint16_t base_table_length;
    uint8_t spec_rev;
    uint8_t checksum;
    char oem_id[8];
    char product_id[12];
    uint32_t oem_table;
    uint16_t oem_table_size;
    uint16_t entry_count;
    uint32_t lapic_addr;
    uint16_t extended_table_length;
    uint8_t extended_table_checksum;
    uint8_t reserved;
} x86_mp_config_t;

typedef struct __attribute__((packed)) {
    uint8_t type;
    uint8_t apic_id;
    uint8_t apic_version;
    uint8_t cpu_flags;
    uint32_t cpu_signature;
    uint32_t feature_flags;
    uint32_t reserved[2];
} x86_mp_cpu_entry_t;

#define X86_MP_CPU_ENTRY           0
#define X86_MP_CPU_ENABLED         0x01
#define X86_MP_CPU_BSP             0x02

static uint8_t x86_sum_bytes(const void *ptr, uint32_t size) {
    const uint8_t *p = (const uint8_t *)ptr;
    uint8_t sum = 0;

    for (uint32_t i = 0; i < size; i++) {
        sum = (uint8_t)(sum + p[i]);
    }
    return sum;
}

static uint16_t x86_bda_read16(uintptr_t addr) {
    uint16_t value;

    __asm__ volatile("movw (%1), %0" : "=r"(value) : "r"(addr) : "memory");
    return value;
}

static const x86_mp_floating_t* x86_find_mp_floating_in_range(uintptr_t start, uintptr_t end) {
    for (uintptr_t addr = start; (addr + sizeof(x86_mp_floating_t)) <= end; addr += 16) {
        const x86_mp_floating_t *mp = (const x86_mp_floating_t *)addr;

        if (memcmp((void *)mp->signature, (void *)"_MP_", 4) != 0) {
            continue;
        }
        if (mp->length == 0) {
            continue;
        }
        if (x86_sum_bytes(mp, (uint32_t)mp->length * 16) != 0) {
            continue;
        }
        return mp;
    }
    return NULL;
}

static const x86_mp_floating_t* x86_find_mp_floating(void) {
    uintptr_t ebda_addr = ((uintptr_t)x86_bda_read16(0x40E)) << 4;
    uintptr_t base_kb = (uintptr_t)x86_bda_read16(0x413);
    const x86_mp_floating_t *mp;

    if (ebda_addr != 0) {
        mp = x86_find_mp_floating_in_range(ebda_addr, ebda_addr + 1024);
        if (mp != NULL) {
            return mp;
        }
    }

    if (base_kb >= 1) {
        uintptr_t top_of_base = base_kb * 1024;
        mp = x86_find_mp_floating_in_range(top_of_base - 1024, top_of_base);
        if (mp != NULL) {
            return mp;
        }
    }

    return x86_find_mp_floating_in_range(0xF0000, 0x100000);
}

/* ---- BIOS boot-sector E820 memory map (0000:5000, see bios_boot.S) ---- */
#define BIOS_E820_ADDR  0x5000ULL
#define BIOS_E820_MAGIC 0x45383230ULL   /* 'E820' */

/* Usable RAM runs from the firmware memory map.
 *
 * The allocable span is derived from the highest usable descriptor, so on real
 * hardware it spans firmware holes: ACPI tables/NVS and the PCI MMIO window.
 * Handing those pages out - or just writing a free-list node into them - writes
 * to device registers, so both the direct map and the free list are built from
 * these runs instead of the whole span. */
#define X86_MEM_RUNS_MAX 256
typedef struct {
    uint64_t start;
    uint64_t end;
} x86_mem_run_t;

static x86_mem_run_t x86_mem_runs[X86_MEM_RUNS_MAX];
static uint32_t x86_mem_run_count;
static x86_mem_run_t x86_firmware_ram[X86_MEM_RUNS_MAX];
static uint32_t x86_firmware_ram_count;

/* Insert [start,end) keeping runs sorted and coalescing touching/overlapping
 * entries. UEFI normally hands a sorted map, but overlapping or out-of-order
 * descriptors must still leave each physical range listed exactly once so the
 * direct map and free list never see duplicate pages. A non-touching gap is a
 * genuine firmware hole and is preserved. */
static void x86_mem_run_insert(x86_mem_run_t *runs, uint32_t *count,
        uint64_t start, uint64_t end) {
    if (start >= end) return;
    uint32_t n = *count;
    uint32_t i = 0;
    while (i < n && runs[i].end < start) i++;
    uint32_t j = i;
    while (j < n && runs[j].start <= end) {
        if (runs[j].start < start) start = runs[j].start;
        if (runs[j].end > end) end = runs[j].end;
        j++;
    }
    if (j == i) {
        if (n >= X86_MEM_RUNS_MAX) return;
        for (uint32_t k = n; k > i; k--) runs[k] = runs[k - 1];
        runs[i] = (x86_mem_run_t){start, end};
        *count = n + 1;
        return;
    }
    runs[i] = (x86_mem_run_t){start, end};
    uint32_t removed = (j - i) - 1;
    if (removed != 0) {
        for (uint32_t k = j; k < n; k++) runs[k - removed] = runs[k];
        *count = n - removed;
    }
}

static void x86_firmware_ram_add(uint64_t start, uint64_t end) {
    x86_mem_run_insert(x86_firmware_ram, &x86_firmware_ram_count, start, end);
}

int32_t x86_physical_ram_check(uint64_t address, uint64_t bytes) {
    if (bytes == 0 || address > UINT64_MAX - bytes) return -1;
    for (uint32_t i = 0; i < x86_firmware_ram_count; i++) {
        if (address >= x86_firmware_ram[i].start &&
                address + bytes <= x86_firmware_ram[i].end) return 0;
    }
    return -1;
}

static void x86_mem_run_add(uint64_t start, uint64_t end) {
    /* The firmware map splits RAM into many small descriptors (cache
     * attributes, reclaimable pages); fold the ones that touch so the table
     * stays a handful of real runs. */
    x86_mem_run_insert(x86_mem_runs, &x86_mem_run_count, start, end);
}

static int32_t x86_bios_e820_memory(uint64_t *usable_out) {
    const volatile uint32_t *hdr = (const volatile uint32_t *)(uintptr_t)BIOS_E820_ADDR;
    uint64_t usable = 0;

    if (hdr[0] != (uint32_t)BIOS_E820_MAGIC) {
        return -1;
    }
    uint32_t count = hdr[1];
    if (count == 0 || count > 128) {
        return -1;
    }
    const volatile uint32_t *ent = (const volatile uint32_t *)(uintptr_t)(BIOS_E820_ADDR + 8);
    for (uint32_t i = 0; i < count; ++i, ent += 6) {
        uint64_t base = (uint64_t)ent[0] | ((uint64_t)ent[1] << 32);
        uint64_t len  = (uint64_t)ent[2] | ((uint64_t)ent[3] << 32);
        uint32_t type = ent[4];
        if (type == 1 && len > 0) {          /* AddressRangeMemory (usable) */
            usable += len;
            x86_mem_run_add(base, base + len);
        }
    }
    if (usable < 32 * MB) {
        return -1;                           /* implausible data, discard */
    }
    *usable_out = usable;
    return 0;
}

/* ---- ACPI MADT parsing (preferred over MP table; BIOS: firmware ACPI tables, UEFI: bootinfo copy) ---- */
#define ACPI_SIG_RSDP   0x2052545020445352ULL  /* "RSD PTR " */
#define ACPI_SIG_APIC   0x43495041             /* "APIC" */
#define MADT_ENTRY_LAPIC      0
#define MADT_ENTRY_IOAPIC     1
#define MADT_ENTRY_ISO        2   /* interrupt source override */
#define MADT_ENTRY_X2APIC     9
#define MADT_LAPIC_ENABLED    0x01
/* This runs in sys_info_init_arch before switching to the kernel page tables;
 * it can only read physical 0-1GB identity-mapped by boot.S's boot_pd, so the
 * tables must lie entirely within it. RSDP is below 1MB, while RSDT/MADT are
 * usually near the top of low memory (SeaBIOS ~0x1FFE0000 with -m 512). */
#define ACPI_EARLY_MAP_LIMIT  (1024 * MB)

typedef struct __attribute__((packed)) {
    char signature[8];
    uint8_t checksum;
    char oem_id[6];
    uint8_t revision;
    uint32_t rsdt_addr;
    uint32_t length;
    uint64_t xsdt_addr;
    uint8_t ext_checksum;
    uint8_t reserved[3];
} acpi_rsdp_t;

/* validate ACPI table header (byte sum over the whole length == 0) */
static int32_t acpi_table_valid(const volatile uint8_t *tbl) {
    uint8_t sum = 0;
    uint32_t len = *(const volatile uint32_t *)(tbl + 4);
    if (len < 36 || len > (1 * MB) ||
            len > ACPI_EARLY_MAP_LIMIT - (uintptr_t)tbl) {
        return -1;
    }
    for (uint32_t i = 0; i < len; ++i) {
        sum = (uint8_t)(sum + tbl[i]);
    }
    return (sum == 0) ? 0 : -1;
}

static int32_t acpi_rsdp_valid(const volatile uint8_t *p) {
    uint8_t sum = 0;
    for (uint32_t i = 0; i < 20; ++i) {
        sum = (uint8_t)(sum + p[i]);
    }
    return (sum == 0 && *(const volatile uint64_t *)p == ACPI_SIG_RSDP) ? 0 : -1;
}

/* scan [start, end) for the RSDP */
static const volatile uint8_t *acpi_find_rsdp(uintptr_t start, uintptr_t end) {
    for (uintptr_t a = start; a + 8 <= end; a += 16) {
        if (*(const volatile uint64_t *)a == ACPI_SIG_RSDP &&
                acpi_rsdp_valid((const volatile uint8_t *)a) == 0) {
            return (const volatile uint8_t *)a;
        }
    }
    return NULL;
}

/* find MADT via RSDP, return table pointer (caller guarantees readable <1GB), length via *len_out */
static const volatile uint8_t *acpi_find_madt(const volatile uint8_t *rsdp, uint32_t *len_out) {
    uint32_t rsdt = *(const volatile uint32_t *)(rsdp + 16);
    uint8_t rsdp_rev = rsdp[15];
    const volatile uint32_t *rsdt_hdr = (const volatile uint32_t *)(uintptr_t)rsdt;
    uint32_t i;

    if (rsdt == 0 || rsdt > ACPI_EARLY_MAP_LIMIT - 36) {
        return NULL;
    }
    if (acpi_table_valid((const volatile uint8_t *)(uintptr_t)rsdt) != 0) {
        return NULL;
    }
    uint32_t rsdt_len = rsdt_hdr[1];
    uint32_t n = (rsdt_len - 36) / 4;
    for (i = 0; i < n; ++i) {
        uint32_t tbl = rsdt_hdr[9 + i];    /* after the 36-byte header */
        if (tbl == 0 || tbl > ACPI_EARLY_MAP_LIMIT - 36) {
            continue;
        }
        if (*(const volatile uint32_t *)(uintptr_t)tbl == ACPI_SIG_APIC &&
                acpi_table_valid((const volatile uint8_t *)(uintptr_t)tbl) == 0) {
            *len_out = *(const volatile uint32_t *)(uintptr_t)(tbl + 4);
            return (const volatile uint8_t *)(uintptr_t)tbl;
        }
    }
    (void)rsdp_rev;
    return NULL;
}

/* parse MADT: collect enabled Local APICs, fill the SMP mapping */
static uint32_t x86_madt_apic_count;

static void x86_parse_madt_entries(const volatile uint8_t *madt, uint32_t len) {
    uint32_t off = 44;                       /* 36-byte header + LAPIC base + flags */
    uint32_t count = 0;
    uint8_t bsp_apic = 0xFF;
    uint8_t apics[CPU_MAX_CORES];

    memset(apics, 0xFF, sizeof(apics));
    x86_madt_apic_count = 0;
    x86_smp_mapping_reset();
    while (off + 2 <= len) {
        uint8_t type = madt[off];
        uint8_t elen = madt[off + 1];
        if (elen < 2 || off + elen > len) {
            break;
        }
        if (type == MADT_ENTRY_LAPIC && elen >= 8) {
            uint8_t apic_id = madt[off + 3];
            uint32_t flags = *(const volatile uint32_t *)(madt + off + 4);
            if ((flags & MADT_LAPIC_ENABLED) != 0 && count < CPU_MAX_CORES) {
                apics[count++] = apic_id;
            }
        }
        else if (type == MADT_ENTRY_IOAPIC && elen >= 12) {
            /* Real firmware routes the legacy IRQs (timer/PS2/RTC) through
             * the IOAPIC, not the 8259: keep the first instance so the BSP
             * can program redirection entries instead of relying on PIC. */
            if (x86_ioapic_phys == 0) {
                x86_ioapic_phys = *(const volatile uint32_t *)(madt + off + 4);
                x86_ioapic_gsi_base = *(const volatile uint32_t *)(madt + off + 8);
            }
        }
        else if (type == MADT_ENTRY_ISO && elen >= 10) {
            uint8_t bus = madt[off + 2];
            uint8_t src = madt[off + 3];
            uint32_t gsi = *(const volatile uint32_t *)(madt + off + 4);
            uint16_t fl = *(const volatile uint16_t *)(madt + off + 8);
            if (bus == 0 && src < 16) {
                x86_isa_gsi[src] = (uint8_t)gsi;
                x86_isa_flags[src] = fl;
            }
        }
        else if (type == MADT_ENTRY_X2APIC && elen >= 16) {
            /* x2APIC MADT entries from modern firmware (type 9, 32-bit APIC
             * IDs): real hardware may mix type 0/type 9 or use only type 9.
             * The kernel runs in xAPIC mode (see x86_lapic_mode_fixup in
             * bsp/ipi.c); APIC IDs >255 cannot be expressed in xAPIC, so
             * skip them and log */
            uint32_t apic_id = *(const volatile uint32_t *)(madt + off + 4);
            uint32_t flags = *(const volatile uint32_t *)(madt + off + 12);
            if ((flags & MADT_LAPIC_ENABLED) != 0 && count < CPU_MAX_CORES) {
                if (apic_id <= 0xFF) {
                    apics[count++] = (uint8_t)apic_id;
                } else {
                    printf("smp: x2apic id %u > 255 skipped\n", apic_id);
                }
            }
        }
        off += elen;
    }
    x86_madt_apic_count = count;
    if (count == 0) {
        return;
    }
    /* BSP = first APIC (MADT has no explicit BSP marker; same approach as the MP table) */
    bsp_apic = apics[0];
    x86_smp_set_apic_id(0, bsp_apic);
    for (uint32_t i = 1; i < count; ++i) {
        x86_smp_set_apic_id(i, apics[i]);
    }
}

/* Authoritative logical-CPU count from the MADT (enabled LAPIC entries).
 * CPUID.1 EBX[23:16] reflects package topology, not the VM's vCPU count,
 * so it must not be used to size SMP bring-up. */
uint32_t x86_madt_cpu_count(void) {
    return x86_madt_apic_count;
}

static int32_t x86_uefi_madt_pending;
static const volatile uint8_t *x86_uefi_madt_ptr;
static uint32_t x86_uefi_madt_len;
static uint8_t x86_uefi_madt_copy[X86_BOOTINFO_MADT_CAPACITY];

static void x86_uefi_madt_set(const volatile uint8_t *ptr, uint32_t len) {
    x86_uefi_madt_pending = 0;
    x86_uefi_madt_ptr = NULL;
    x86_uefi_madt_len = 0;
    if (ptr == NULL || len < 44 || len > sizeof(x86_uefi_madt_copy)) return;
    uint32_t encoded = (uint32_t)ptr[4] | ((uint32_t)ptr[5] << 8) |
            ((uint32_t)ptr[6] << 16) | ((uint32_t)ptr[7] << 24);
    if (ptr[0] != 'A' || ptr[1] != 'P' || ptr[2] != 'I' || ptr[3] != 'C' || encoded != len)
        return;
    uint8_t checksum = 0;
    for (uint32_t i = 0; i < len; i++) checksum = (uint8_t)(checksum + ptr[i]);
    if (checksum != 0) return;
    /* LoaderData may be reclaimed after early topology setup. */
    memcpy(x86_uefi_madt_copy, (const void *)ptr, len);
    x86_uefi_madt_ptr = x86_uefi_madt_copy;
    x86_uefi_madt_len = len;
    x86_uefi_madt_pending = 1;
}

/* unified entry: UEFI copy first, then BIOS ACPI tables; fall back to the MP table if neither */
static void x86_detect_mp_topology_inner(void);

static void x86_detect_smp_topology(void) {
    if (x86_uefi_madt_pending) {
        x86_parse_madt_entries(x86_uefi_madt_ptr, x86_uefi_madt_len);
        printf("smp: madt (uefi) %u apic(s)\n", x86_madt_apic_count);
        return;
    }
    /* Scan the whole identity-mapped low 1GB: UEFI/OVMF places RSDP in ACPI
     * reclaim well above the legacy 0xE0000-0x100000 BIOS window, and GRUB
     * multiboot2 may not hand us an ACPI tag at all. */
    const volatile uint8_t *rsdp = acpi_find_rsdp(0x0, 0x40000000);
    uint32_t len = 0;
    if (rsdp != NULL) {
        const volatile uint8_t *madt = acpi_find_madt(rsdp, &len);
        if (madt != NULL && len >= 44) {
            x86_parse_madt_entries(madt, len);
            printf("smp: madt (bios) %u apic(s)\n", x86_madt_apic_count);
            return;
        }
    }
    printf("smp: mp-table fallback\n");
    x86_detect_mp_topology_inner();                /* MP-table fallback */
}

static void x86_detect_mp_topology_inner(void) {
    const x86_mp_floating_t *mp;
    const x86_mp_config_t *cfg;
    const uint8_t *entry;
    uint32_t count = 0;
    uint8_t bsp_apic = 0xFF;
    uint8_t apics[CPU_MAX_CORES];

    memset(apics, 0xFF, sizeof(apics));
    x86_smp_mapping_reset();
    mp = x86_find_mp_floating();
    if (mp == NULL || mp->config_table == 0) {
        return;
    }
    if (mp->config_table < 0x400 || mp->config_table >= (1024 * MB)) {
        return;
    }

    cfg = (const x86_mp_config_t *)(uintptr_t)mp->config_table;
    if (memcmp((void *)cfg->signature, (void *)"PCMP", 4) != 0) {
        return;
    }
    if (cfg->base_table_length < sizeof(x86_mp_config_t) ||
            cfg->base_table_length > 4096) {
        return;
    }
    if (x86_sum_bytes(cfg, cfg->base_table_length) != 0) {
        return;
    }

    entry = (const uint8_t *)(cfg + 1);
    for (uint32_t i = 0; i < cfg->entry_count && count < CPU_MAX_CORES; i++) {
        switch (entry[0]) {
        case X86_MP_CPU_ENTRY: {
            const x86_mp_cpu_entry_t *cpu = (const x86_mp_cpu_entry_t *)entry;
            if ((cpu->cpu_flags & X86_MP_CPU_ENABLED) != 0) {
                if ((cpu->cpu_flags & X86_MP_CPU_BSP) != 0) {
                    bsp_apic = cpu->apic_id;
                }
                apics[count++] = cpu->apic_id;
            }
            entry += sizeof(x86_mp_cpu_entry_t);
            break;
        }
        case 1:
        case 2:
        case 3:
        case 4:
            entry += 8;
            break;
        default:
            return;
        }
    }

    if (count == 0) {
        return;
    }

    if (bsp_apic == 0xFF) {
        bsp_apic = apics[0];
    }

    x86_smp_set_apic_id(0, bsp_apic);
    for (uint32_t i = 0, core_id = 1; i < count && core_id < CPU_MAX_CORES; i++) {
        if (apics[i] == bsp_apic) {
            continue;
        }
        x86_smp_set_apic_id(core_id++, apics[i]);
    }
}

/* ------------------------------------------------------------------
 * Kernel AHCI boot support: modern x86 (and the q35 machine type) has no
 * legacy IDE (0x1F0), so the root filesystem must be read via AHCI DMA.
 * Done at the earliest boot stage (while the boot_pml4 identity mapping
 * is still in effect):
 *   1. probe PCI config space for an AHCI (class 0106) controller, record
 *      the ABAR physical address;
 *   2. map the 2MB region containing the ABAR into the VA 0xC0000000 area
 *      of boot_pml4 (PDPT[3] -> boot_pd_spare, see boot.S);
 *   3. arch_vm() makes the same mapping in the proper kernel page tables
 *      -- the VA is unchanged across the remap, and the AHCI path in
 *      bsp/sd.c uses that VA throughout.
 * ------------------------------------------------------------------ */
uint64_t x86_ahci_abar_phys = 0;
uint64_t x86_nvme_bar_phys = 0;
#define X86_PCI_MMIO_VA   0x801E000000ULL
#define X86_NVME_VA       X86_NVME_MMIO_VA

#define PCI_CFG_ADDR 0xCF8
#define PCI_CFG_DATA 0xCFC

static uint32_t x86_pci_read32(uint8_t bus, uint8_t dev, uint8_t func, uint8_t off) {
    outl(PCI_CFG_ADDR, 0x80000000u | ((uint32_t)bus << 16) |
            ((uint32_t)dev << 11) | ((uint32_t)func << 8) | (off & 0xFC));
    return inl(PCI_CFG_DATA);
}

/* enable memory space + bus master so the controller can DMA queues/data */
static void x86_pci_enable_mmio(uint8_t bus, uint8_t dev, uint8_t func) {
    uint16_t cmd = (uint16_t)x86_pci_read32(bus, dev, func, 0x04);
    outl(PCI_CFG_ADDR, 0x80000000u | ((uint32_t)bus << 16) |
            ((uint32_t)dev << 11) | ((uint32_t)func << 8) | 0x04u);
    outw(PCI_CFG_DATA, cmd | 0x0006u);
}

extern uint64_t boot_pdpt;
extern uint64_t boot_pdpt_hi;
extern uint64_t boot_pd_spare;
extern uint64_t boot_pd_spare_hi;

static void x86_early_map_pci_mmio(void) {
    uint64_t base;
    volatile uint64_t *pd;
    volatile uint64_t *pdpt = &boot_pdpt_hi;
    uint32_t i;

    /* PCI bus scan: class 0106 (SATA/AHCI) and 0108 (NVMe).
     * Strix Halo puts every storage/network/GPU function behind bridges on
     * buses c1-c8, so the scan must cover the whole 8-bit bus range. */
    for (uint32_t bus = 0; bus < 256; bus++) {
        for (uint32_t dev = 0; dev < 32; dev++) {
            for (uint32_t fn = 0; fn < 8; fn++) {
                uint32_t id = x86_pci_read32(bus, dev, fn, 0x00);
                uint32_t cls;
                if ((id & 0xFFFF) == 0xFFFF) {
                    if (fn == 0) {
                        break;
                    }
                    continue;
                }
                cls = x86_pci_read32(bus, dev, fn, 0x08) >> 16;
                if (cls != 0xFFFF >> 16) {
                    printf("sd: pci %u/%u/%u cls=%x\n", bus, dev, fn, cls);
                }
                if (cls == 0x0106 && x86_ahci_abar_phys == 0) {
                    uint32_t bar5 = x86_pci_read32(bus, dev, fn, 0x24);
                    if ((bar5 & 0x1) == 0 && (bar5 & ~0xFu) != 0) {
                        x86_ahci_abar_phys = bar5 & ~0xFu;
                        x86_pci_enable_mmio(bus, dev, fn);
                    }
                } else if (cls == 0x0108 && x86_nvme_bar_phys == 0) {
                    uint32_t bar0 = x86_pci_read32(bus, dev, fn, 0x10);
                    if ((bar0 & 0x1) == 0) {
                        uint32_t hi = (bar0 & 0x6u) == 0x4u ?
                            x86_pci_read32(bus, dev, fn, 0x14) : 0;
                        uint64_t bar = ((uint64_t)hi << 32) | (bar0 & ~0xFu);
                        if (bar != 0) {
                            x86_nvme_bar_phys = bar;
                            x86_pci_enable_mmio(bus, dev, fn);
                        }
                    }
                }
            }
        }
    }

    /* boot_pml4: PML4[1] -> boot_pdpt_hi[0] -> boot_pd_spare_hi. The fixed
     * windows moved above the 16GB direct map, so derive each PD index from
     * its VA instead of hardcoding it. */
    pd = &boot_pd_spare_hi;
    pdpt[0] = ((uint64_t)(uintptr_t)&boot_pd_spare_hi) | 0x003;
    uint32_t ahci_idx = (uint32_t)((X86_PCI_MMIO_VA >> 21) & 0x1FFu);
    uint32_t nvme_idx = (uint32_t)((X86_NVME_VA >> 21) & 0x1FFu);
    uint32_t ioapic_idx = (uint32_t)((X86_IOAPIC_VA >> 21) & 0x1FFu);
    if (x86_ahci_abar_phys != 0) {
        base = x86_ahci_abar_phys & ~0x3FFFFFULL;
        for (i = 0; i < 2; i++) {
            pd[ahci_idx + i] = (base + (uint64_t)i * 0x200000ULL) | 0x083; /* P|RW|PS(2MB) */
        }
    }
    if (x86_nvme_bar_phys != 0) {
        pd[nvme_idx] = (x86_nvme_bar_phys & ~0x1FFFFFULL) | 0x083;
    }
    if (x86_ioapic_phys != 0) {
        pd[ioapic_idx] = (x86_ioapic_phys & ~0x1FFFFFULL) | 0x083;
    }
    __asm__ volatile("invlpg (%0)" :: "r"(X86_PCI_MMIO_VA) : "memory");
    __asm__ volatile("invlpg (%0)" :: "r"(X86_NVME_VA) : "memory");
    __asm__ volatile("invlpg (%0)" :: "r"(X86_IOAPIC_VA) : "memory");

    if (x86_ahci_abar_phys != 0) {
        printf("sd: ahci abar %x\n", (uint32_t)x86_ahci_abar_phys);
    } else {
        printf("sd: no AHCI controller found\n");
    }
    if (x86_nvme_bar_phys != 0) {
        printf("sd: nvme bar %llx\n", (unsigned long long)x86_nvme_bar_phys);
    }
}

/* ---- GRUB multiboot v1 handover -------------------------------------
 * GRUB enters __entry with eax=0x2BADB002, ebx=phys multiboot info (stashed
 * in x86_multiboot_info by boot.S). Translate it into the same x86_bootinfo_t
 * wire format the UEFI stub uses, so x86_parse_bootinfo() consumes it
 * unchanged: initrd module -> ramdisk root, mmap -> EFI memdesc, framebuffer
 * -> linear fb. The allocator already excludes the rd range (see the
 * kalloc_append split below), so no extra reservation is needed. */
extern uint64_t x86_multiboot_info;

typedef struct __attribute__((packed)) {
    uint32_t flags, mem_lower, mem_upper, boot_device, cmdline;
    uint32_t mods_count, mods_addr;
    uint32_t syms[4];
    uint32_t mmap_length, mmap_addr;
    uint32_t drives_length, drives_addr, config_table, boot_loader_name, apm_table;
    uint32_t vbe_control_info, vbe_mode_info;
    uint16_t vbe_mode, vbe_interface_seg, vbe_interface_off, vbe_interface_len;
    uint64_t framebuffer_addr;
    uint32_t framebuffer_pitch, framebuffer_width, framebuffer_height;
    uint8_t  framebuffer_bpp, framebuffer_type;
    uint8_t  color_info[6];
} mb_info_t;

typedef struct __attribute__((packed)) {
    uint32_t mod_start, mod_end, cmdline, pad;
} mb_mod_t;

typedef struct __attribute__((packed)) {
    uint32_t size;
    uint64_t addr, len;
    uint32_t type;
} mb_mmap_t;

/* early identity map: kernel VA 0x80000000 <-> phys 0x100000 */
#define MB_V2P(v) ((uint64_t)(uintptr_t)(v) - 0x80000000ULL + 0x100000ULL)

/* Fixed low physical scratch (below EBDA, outside kernel .bss so early boot
 * cannot zero/remap it): bootinfo + translated EFI memdesc array. */
#define MB_BI_PA 0x90000ULL
#define MB_MM_PA 0x91000ULL
#define MB_MM_MAX 512

void x86_multiboot_setup(void) {
    uint64_t mbphys = x86_multiboot_info;
    if (mbphys == 0)
        return;
    const mb_info_t *mi = (const mb_info_t *)(uintptr_t)mbphys;
    x86_bootinfo_t *bi = (x86_bootinfo_t *)(uintptr_t)MB_BI_PA;
    x86_efi_memdesc_t *mm = (x86_efi_memdesc_t *)(uintptr_t)MB_MM_PA;
    uint32_t i;

    for (i = 0; i < (uint32_t)sizeof(*bi); i++)
        ((uint8_t *)bi)[i] = 0;
    bi->magic = X86_BOOTINFO_MAGIC;
    bi->version = X86_BOOTINFO_VERSION;
    bi->kernel_phys_base = 0x100000;

    uint32_t n = 0;
    if (mi->flags & (1u << 6)) {
        uint32_t off = 0;
        while (off < mi->mmap_length && n < MB_MM_MAX) {
            const mb_mmap_t *e =
                (const mb_mmap_t *)(uintptr_t)(mi->mmap_addr + off);
            mm[n].Type = (e->type == 1) ? 7 : 0;
            mm[n].Pad = 0;
            mm[n].PhysicalStart = e->addr;
            mm[n].VirtualStart = 0;
            mm[n].NumberOfPages = e->len / 4096;
            mm[n].Attribute = 8; /* EFI_MEMORY_WB */
            n++;
            off += e->size + 4;
        }
    }
    bi->memmap_addr = MB_MM_PA;
    bi->memmap_count = n;
    bi->memmap_dsize = sizeof(x86_efi_memdesc_t);

    if ((mi->flags & (1u << 12)) && mi->framebuffer_type == 1) {
        bi->fb_addr = mi->framebuffer_addr;
        bi->fb_width = mi->framebuffer_width;
        bi->fb_height = mi->framebuffer_height;
        bi->fb_pitch = mi->framebuffer_pitch;
        bi->fb_bpp = mi->framebuffer_bpp;
    }

    if ((mi->flags & (1u << 3)) && mi->mods_count >= 1) {
        const mb_mod_t *m = (const mb_mod_t *)(uintptr_t)mi->mods_addr;
        uint64_t src = m->mod_start;
        uint64_t size = (uint64_t)m->mod_end - m->mod_start;
        /* GRUB may place the initrd in low memory where the bootinfo rd
         * check rejects it OR where the kernel's fixed early prefix
         * (allocable page tables + kmalloc bootstrap, sized from total RAM)
         * overwrites it before load_init_proc(). Relocate any initrd below
         * the identity-mapped 512MB mark; overlap-safe copy. */
        uint64_t dest = 0x20000000ULL; /* 512MB, 2MB-aligned */
        if (size != 0 && src < dest &&
                (uint64_t)(mi->mem_upper + 1024) * 1024 >= dest + size + 64 * MB) {
            uint64_t *d = (uint64_t *)(uintptr_t)dest;
            const uint64_t *s = (const uint64_t *)(uintptr_t)src;
            uint64_t words = (size + 7) / 8;
            uint64_t k;
            if (dest > src && dest < src + size) {
                for (k = words; k > 0; k--)
                    d[k - 1] = s[k - 1];
            } else {
                for (k = 0; k < words; k++)
                    d[k] = s[k];
            }
            src = dest;
        }
        bi->rd_base = src;
        bi->rd_size = size;
    }

    x86_uefi_bootinfo = MB_BI_PA;
    printf("boot: multiboot handover mods=%u mmap=%u fb=%llx rd=%llx+%llx\n",
            mi->mods_count, n, (unsigned long long)bi->fb_addr,
            (unsigned long long)bi->rd_base, (unsigned long long)bi->rd_size);
}

/* ---- GRUB multiboot2 handover ---------------------------------------
 * multiboot2 info is a tag list (u32 total_size, u32 reserved, then 8-aligned
 * {type,size,...} tags). Provides module(initrd), mmap, framebuffer and the
 * ACPI RSDP (old/new) -> locate MADT so interrupts route correctly (the v1
 * path had no MADT and stalled). Fills the same low-phys bootinfo buffer. */
extern uint64_t x86_multiboot2_info;

/* Early identity covers 0-2GB and 4-8GB (1GB pages, boot.S). The 2-4GB hole
 * (kernel high map + MMIO spare) is bridged by temporarily pointing PDPT[3]
 * at the needed 1GB region, readable at VA 0xC0000000. */
#define MB_SPARE_VA 0xC0000000ULL
static uint64_t mb2_window(uint64_t pa) {
    if (pa < 0x80000000ULL || (pa >= 0x100000000ULL && pa < 0x200000000ULL))
        return pa;
    (&boot_pdpt)[3] = (pa & ~0x3FFFFFFFULL) | 0x83;
    __asm__ volatile("mov %%cr3, %%rax; mov %%rax, %%cr3" ::: "rax", "memory");
    return MB_SPARE_VA + (pa & 0x3FFFFFFFULL);
}
static void mb2_unwindow(void) {
    (&boot_pdpt)[3] = (uint64_t)(uintptr_t)&boot_pd_spare | 0x003;
    __asm__ volatile("mov %%cr3, %%rax; mov %%rax, %%cr3" ::: "rax", "memory");
}

typedef struct {
    uint32_t physical_bits;
} x86_iommu_early_context_t;

static uint32_t x86_early_physical_bits(void) {
    uint32_t a = 0x80000000u, b, c = 0, d;
    __asm__ volatile("cpuid" : "+a"(a), "=b"(b), "+c"(c), "=d"(d));
    if (a < 0x80000008u) return 0;
    a = 0x80000008u;
    c = 0;
    __asm__ volatile("cpuid" : "+a"(a), "=b"(b), "+c"(c), "=d"(d));
    uint32_t bits = a & 0xffu;
    return bits >= 12 && bits <= 52 ? bits : 0;
}

static int x86_iommu_early_range(const x86_iommu_early_context_t *context,
        uint64_t address, uint32_t bytes) {
    if (context->physical_bits == 0 || address > UINT64_MAX - bytes) return -1;
    return address + bytes <= (UINT64_C(1) << context->physical_bits) ? 0 : -1;
}

static uint64_t x86_iommu_early_window(uint64_t physical, uint64_t *saved) {
    *saved = (&boot_pdpt)[3];
    /* UC and single-core scope prevent speculative MMIO reads and stale AP translations. */
    (&boot_pdpt)[3] = (physical & ~UINT64_C(0x3fffffff)) | 0x9bu;
    __asm__ volatile("mov %%cr3, %%rax; mov %%rax, %%cr3" ::: "rax", "memory");
    return MB_SPARE_VA + (physical & UINT64_C(0x3fffffff));
}

static void x86_iommu_early_restore(uint64_t saved) {
    (&boot_pdpt)[3] = saved;
    __asm__ volatile("mov %%cr3, %%rax; mov %%rax, %%cr3" ::: "rax", "memory");
}

static int x86_iommu_early_pci32(void *opaque, uint16_t segment, uint16_t devid,
        uint32_t offset, uint32_t *value) {
    const x86_iommu_early_context_t *context = opaque;
    uint8_t bus = (uint8_t)(devid >> 8), device = (uint8_t)((devid >> 3) & 31u);
    uint8_t function = (uint8_t)(devid & 7u);
    const x86_pci_ecam_region_t *region = NULL;
    for (uint32_t i = 0; i < x86_ecam_info.count; i++) {
        const x86_pci_ecam_region_t *candidate = &x86_ecam_info.regions[i];
        if (candidate->segment == segment && bus >= candidate->start_bus && bus <= candidate->end_bus) {
            if (region != NULL) return -1;
            region = candidate;
        }
    }
    uint64_t physical;
    if (region == NULL || x86_pci_ecam_address(region, segment, bus, device, function,
            offset, &physical) != 0 || x86_iommu_early_range(context, physical, 4) != 0)
        return -1;
    uint64_t saved;
    uint64_t address = x86_iommu_early_window(physical, &saved);
    uint32_t sampled = *(const volatile uint32_t *)(uintptr_t)address;
    x86_iommu_early_restore(saved);
    *value = sampled;
    return 0;
}

static int x86_iommu_early_mmio64(void *opaque, uint64_t physical, uint64_t *value) {
    const x86_iommu_early_context_t *context = opaque;
    if ((physical & 7u) != 0 || x86_iommu_early_range(context, physical, 8) != 0)
        return -1;
    uint64_t saved;
    uint64_t address = x86_iommu_early_window(physical, &saved);
    uint64_t sampled = *(const volatile uint64_t *)(uintptr_t)address;
    x86_iommu_early_restore(saved);
    *value = sampled;
    return 0;
}

static void x86_iommu_capture_early(void) {
    if (x86_ivrs_length == 0) return;
    x86_iommu_early_context_t context = {x86_early_physical_bits()};
    const x86_iommu_reader_t reader = {x86_iommu_early_pci32, x86_iommu_early_mmio64};
    int captured = x86_iommu_capture(x86_ivrs_copy, x86_ivrs_length, &reader, &context,
            &x86_iommu_boot_snapshot);
    if (captured != 0 && captured != -2) {
        printf("boot: IOMMU snapshot unavailable\n");
        return;
    }
    printf("boot: IOMMU snapshot %u units before kernel NVMe init\n", x86_iommu_boot_snapshot.count);
}

/* Framebuffer writes must not be cached, and the fb can sit anywhere (a GPU
 * aperture BAR on a big-BAR machine is far above the early identity map), so
 * retype the 1GB region holding it to WC for the draw and put the original
 * PDPT entry back afterwards. */
static uint64_t _mb2_fb_saved;
static int32_t _mb2_fb_slot = -1;

static uint64_t mb2_fb_window(uint64_t pa) {
    uint64_t base = pa & ~0x3FFFFFFFULL;
    const uint64_t wc = (1ull << 3) | (1ull << 12);  /* PWT + PAT: PAT index 5 = WC */
    if (base < 0x80000000ULL || (base >= 0x100000000ULL && base < 0x200000000ULL)) {
        _mb2_fb_slot = (int32_t)(base >> 30);          /* identity 1GB page */
        _mb2_fb_saved = (&boot_pdpt)[_mb2_fb_slot];
        (&boot_pdpt)[_mb2_fb_slot] = _mb2_fb_saved | wc;
    } else {
        _mb2_fb_slot = 3;
        _mb2_fb_saved = (&boot_pdpt)[3];
        (&boot_pdpt)[3] = base | 0x083 | wc;
    }
    __asm__ volatile("mov %%cr3, %%rax; mov %%rax, %%cr3" ::: "rax", "memory");
    return (_mb2_fb_slot == 3) ? (MB_SPARE_VA + (pa & 0x3FFFFFFFULL)) : pa;
}

static void mb2_fb_unwindow(void) {
    if (_mb2_fb_slot < 0) {
        return;
    }
    (&boot_pdpt)[_mb2_fb_slot] = _mb2_fb_saved;
    __asm__ volatile("mov %%cr3, %%rax; mov %%rax, %%cr3" ::: "rax", "memory");
    _mb2_fb_slot = -1;
}

/* Boot progress: a growing white bar on the GOP framebuffer (row = stage). */
void ewok_early_stage(int n) {
    uint64_t fb_pa = x86_platform_data.fb.phy_base;
    uint32_t pitch = x86_platform_data.fb.pitch;
    uint32_t bpp = x86_platform_data.fb.bpp;
    if (fb_pa == 0) {
        /* stages 1-3 run before x86_parse_bootinfo() fills x86_platform_data:
         * read the bootinfo the multiboot handover just wrote at MB_BI_PA */
        const x86_bootinfo_t *bi = (const x86_bootinfo_t *)(uintptr_t)MB_BI_PA;
        if (bi->magic == X86_BOOTINFO_MAGIC) {
            fb_pa = bi->fb_addr;
            pitch = bi->fb_pitch;
            bpp = bi->fb_bpp;
        }
    }
    if (fb_pa == 0 || pitch == 0 || bpp < 16 || bpp > 32) {
        return;
    }

    uint32_t bytes = bpp / 8;
    uint32_t w = 40 + (uint32_t)n * 40;
    uint64_t row_off = (uint64_t)(n * 8) * pitch;
    /* stay inside the 1GB region the window covers */
    if ((fb_pa & 0x3FFFFFFFULL) + row_off + (uint64_t)w * bytes > 0x40000000ULL) {
        return;
    }
    uint64_t va = mb2_fb_window(fb_pa);
    volatile uint8_t *row = (volatile uint8_t *)(uintptr_t)(va + row_off);
    uint32_t x;
    if (bytes == 4) {
        volatile uint32_t *q = (volatile uint32_t *)row;
        for (x = 0; x < w; x++) {
            q[x] = 0x00FFFFFFu;
        }
    } else if (bytes == 2) {
        volatile uint16_t *q = (volatile uint16_t *)row;
        for (x = 0; x < w; x++) {
            q[x] = 0xFFFFu;
        }
    } else {
        for (x = 0; x < w; x++, row += 3) {
            row[0] = 0xff;
            row[1] = 0xff;
            row[2] = 0xff;
        }
    }
    mb2_fb_unwindow();
}

#define MB_MADT_PA 0x92000ULL
static uint64_t mb2_find_madt(uint64_t rsdp_pa) {
    uint64_t sdt_pa;
    int is_xsdt;
    uint8_t rev;
    const uint8_t *rsdp = (const uint8_t *)(uintptr_t)mb2_window(rsdp_pa);
    if (rsdp[0] != 'R' || rsdp[1] != 'S' || rsdp[2] != 'D') {
        mb2_unwindow();
        return 0;
    }
    rev = rsdp[15];
    if (rev >= 2) {
        sdt_pa = *(const uint64_t *)(rsdp + 24);
        is_xsdt = 1;
    } else {
        sdt_pa = *(const uint32_t *)(rsdp + 16);
        is_xsdt = 0;
    }
    mb2_unwindow();
    if (sdt_pa == 0)
        return 0;
    const uint8_t *sdt = (const uint8_t *)(uintptr_t)mb2_window(sdt_pa);
    uint32_t len = *(const uint32_t *)(sdt + 4);
    uint32_t off = 36;
    uint64_t found = 0;
    while (off + (is_xsdt ? 8 : 4) <= len) {
        uint64_t ent = is_xsdt ? *(const uint64_t *)(sdt + off)
                               : *(const uint32_t *)(sdt + off);
        off += is_xsdt ? 8 : 4;
        if (ent == 0)
            continue;
        const uint8_t *t = (const uint8_t *)(uintptr_t)mb2_window(ent);
        if (t[0] == 'A' && t[1] == 'P' && t[2] == 'I' && t[3] == 'C') {
            uint32_t mlen = *(const uint32_t *)(t + 4);
            if (mlen > 4096)
                mlen = 4096;
            uint8_t *dst = (uint8_t *)(uintptr_t)MB_MADT_PA;
            uint32_t k;
            for (k = 0; k < mlen; k++)
                dst[k] = t[k];
            found = MB_MADT_PA;
            mb2_unwindow();
            break;
        }
        mb2_unwindow();
    }
    mb2_unwindow();
    return found;
}

static uint32_t mb2_copy_acpi_table(uint64_t rsdp_pa, const char sig[4],
        uint64_t dst_pa, uint32_t max_len) {
    uint64_t sdt_pa;
    int is_xsdt;
    const uint8_t *rsdp = (const uint8_t *)(uintptr_t)mb2_window(rsdp_pa);
    if (rsdp[0] != 'R' || rsdp[1] != 'S' || rsdp[2] != 'D') {
        mb2_unwindow();
        return 0;
    }
    if (rsdp[15] >= 2) {
        sdt_pa = *(const uint64_t *)(rsdp + 24);
        is_xsdt = 1;
    } else {
        sdt_pa = *(const uint32_t *)(rsdp + 16);
        is_xsdt = 0;
    }
    mb2_unwindow();
    if (sdt_pa == 0)
        return 0;
    const uint8_t *sdt = (const uint8_t *)(uintptr_t)mb2_window(sdt_pa);
    if (sdt[0] != 'R' || sdt[1] != 'S' || sdt[2] != 'D' || sdt[3] != 'T') {
        mb2_unwindow();
        return 0;
    }
    uint32_t len = *(const uint32_t *)(sdt + 4);
    uint32_t off = 36;
    uint32_t found = 0;
    while (off + (is_xsdt ? 8u : 4u) <= len) {
        uint64_t ent = is_xsdt ? *(const uint64_t *)(sdt + off)
                               : *(const uint32_t *)(sdt + off);
        off += is_xsdt ? 8u : 4u;
        if (ent == 0)
            continue;
        const uint8_t *t = (const uint8_t *)(uintptr_t)mb2_window(ent);
        if (t[0] == (uint8_t)sig[0] && t[1] == (uint8_t)sig[1] &&
                t[2] == (uint8_t)sig[2] && t[3] == (uint8_t)sig[3]) {
            uint32_t tlen = *(const uint32_t *)(t + 4);
            if (tlen >= 36u && tlen <= max_len) {
                uint8_t *dst = (uint8_t *)(uintptr_t)dst_pa;
                uint32_t k;
                for (k = 0; k < tlen; k++)
                    dst[k] = t[k];
                found = tlen;
            }
            mb2_unwindow();
            break;
        }
        mb2_unwindow();
    }
    mb2_unwindow();
    return found;
}

void x86_multiboot2_setup(void) {
    uint64_t mbphys = x86_multiboot2_info;
    if (mbphys == 0)
        return;
    const uint8_t *info = (const uint8_t *)(uintptr_t)mb2_window(mbphys);
    uint32_t total = *(const uint32_t *)info;
    x86_bootinfo_t *bi = (x86_bootinfo_t *)(uintptr_t)MB_BI_PA;
    x86_efi_memdesc_t *mm = (x86_efi_memdesc_t *)(uintptr_t)MB_MM_PA;
    uint32_t i, n = 0;
    uint64_t rd_src = 0, rd_size = 0, mem_top = 0, rsdp = 0;

    for (i = 0; i < (uint32_t)sizeof(*bi); i++)
        ((uint8_t *)bi)[i] = 0;
    bi->magic = X86_BOOTINFO_MAGIC;
    bi->version = X86_BOOTINFO_VERSION;
    bi->kernel_phys_base = 0x100000;

    uint32_t off = 8;
    while (off + 8 <= total) {
        uint32_t type = *(const uint32_t *)(info + off);
        uint32_t size = *(const uint32_t *)(info + off + 4);
        if (size < 8 || off + size > total)
            break;
        const uint8_t *t = info + off;
        if (type == 0)
            break;
        else if (type == 3 && rd_src == 0) {
            rd_src = *(const uint32_t *)(t + 8);
            rd_size = (uint64_t)*(const uint32_t *)(t + 12) - rd_src;
        } else if (type == 4) {
            uint64_t upper = (uint64_t)(*(const uint32_t *)(t + 12) + 1024) * 1024;
            if (upper > mem_top)
                mem_top = upper;
        } else if (type == 6) {
            uint32_t esz = *(const uint32_t *)(t + 8);
            uint32_t eoff = 16;
            while (eoff + esz <= size) {
                const uint8_t *e = t + eoff;
                uint64_t addr = *(const uint64_t *)e;
                uint64_t len = *(const uint64_t *)(e + 8);
                uint32_t etype = *(const uint32_t *)(e + 16);
                if (n < MB_MM_MAX) {
                    mm[n].Type = (etype == 1) ? 7 : 0;
                    mm[n].PhysicalStart = addr;
                    mm[n].NumberOfPages = len / 4096;
                    mm[n].Attribute = 8;
                    n++;
                }
                if (etype == 1 && addr + len > mem_top)
                    mem_top = addr + len;
                eoff += esz;
            }
        } else if (type == 8) {
            uint8_t ftype = t[29];
            if (ftype == 1) {
                bi->fb_addr = *(const uint64_t *)(t + 8);
                bi->fb_pitch = *(const uint32_t *)(t + 16);
                bi->fb_width = *(const uint32_t *)(t + 20);
                bi->fb_height = *(const uint32_t *)(t + 24);
                bi->fb_bpp = t[28];
            }
        } else if (type == 14 || type == 15) {
            if (rsdp == 0)
                rsdp = mbphys + off + 8;
        }
        off += (size + 7) & ~7u;
    }
    mb2_unwindow();
    ewok_early_stage(1);

    bi->memmap_addr = MB_MM_PA;
    bi->memmap_count = n;
    bi->memmap_dsize = sizeof(x86_efi_memdesc_t);

    if (rd_src != 0 && rd_size != 0) {
        /* GRUB's multiboot2 module allocator places a small initrd in low
         * memory (e.g. 24MB). On big-RAM boards the kernel's fixed early
         * prefix (allocable page tables = 2*total/1KB + kmalloc bootstrap)
         * grows past that and overwrites the image before load_init_proc(),
         * so move any initrd below 512MB into the identity-mapped window.
         * Copy backwards when source and destination overlap. */
        uint64_t dest = 0x20000000ULL; /* 512MB, 2MB-aligned */
        if (rd_src < dest && mem_top >= dest + rd_size + 64 * MB) {
            uint64_t *d = (uint64_t *)(uintptr_t)dest;
            const uint64_t *s = (const uint64_t *)(uintptr_t)mb2_window(rd_src);
            uint64_t words = (rd_size + 7) / 8, k;
            if (dest > rd_src && dest < rd_src + rd_size) {
                for (k = words; k > 0; k--)
                    d[k - 1] = s[k - 1];
            } else {
                for (k = 0; k < words; k++)
                    d[k] = s[k];
            }
            mb2_unwindow();
            rd_src = dest;
        }
        bi->rd_base = rd_src;
        bi->rd_size = rd_size;
    }
    ewok_early_stage(2);

    if (rsdp != 0) {
        uint64_t madt = mb2_find_madt(rsdp);
        if (madt != 0) {
            bi->madt_addr = madt;
            bi->madt_len = *(const uint32_t *)(uintptr_t)(madt + 4);
        }
        uint32_t mcfg_len = mb2_copy_acpi_table(rsdp, "MCFG",
                MB_BI_PA + X86_BOOTINFO_MCFG_OFFSET, X86_BOOTINFO_MCFG_CAPACITY);
        if (mcfg_len != 0) {
            bi->mcfg_addr = MB_BI_PA + X86_BOOTINFO_MCFG_OFFSET;
            bi->mcfg_len = mcfg_len;
        }
        uint32_t ivrs_len = mb2_copy_acpi_table(rsdp, "IVRS",
                MB_BI_PA + X86_BOOTINFO_IVRS_OFFSET, X86_BOOTINFO_TABLE_CAPACITY);
        if (ivrs_len != 0) {
            bi->ivrs_addr = MB_BI_PA + X86_BOOTINFO_IVRS_OFFSET;
            bi->ivrs_len = ivrs_len;
        }
    }
    ewok_early_stage(3);

    x86_uefi_bootinfo = MB_BI_PA;
    printf("boot: mb2 handover mmap=%u fb=%llx rd=%llx+%llx madt=%llx\n",
            n, (unsigned long long)bi->fb_addr,
            (unsigned long long)bi->rd_base, (unsigned long long)bi->rd_size,
            (unsigned long long)bi->madt_addr);
}

/* Parse bootinfo passed by the UEFI stub: EFI memory map → memory size, GOP → framebuffer.
 * On parse failure / BIOS boot the defaults are kept; the existing BIOS path is unaffected. */
static void x86_bootinfo_copy_table(uint64_t base, uint64_t address, uint32_t length,
        uint32_t offset, const char signature[4], uint8_t *copy, uint32_t *copied) {
    if (base > 0x40000000ULL - X86_BOOTINFO_BUFFER_BYTES ||
            address != base + offset || length < 36 || length > X86_BOOTINFO_TABLE_CAPACITY ||
            x86_acpi_table_validate((const uint8_t *)(uintptr_t)address, length, signature) != 0) {
        printf("boot: %c%c%c%c rejected\n", signature[0], signature[1], signature[2], signature[3]);
        return;
    }
    memcpy(copy, (const void *)(uintptr_t)address, length);
    *copied = length;
    printf("boot: %c%c%c%c copied %u bytes\n", signature[0], signature[1], signature[2], signature[3], length);
}

static void x86_parse_bootinfo(void) {
    memset(&x86_ecam_info, 0, sizeof(x86_ecam_info));
    x86_ivrs_length = 0;
    x86_vfct_length = 0;
    x86_firmware_ram_count = 0;
    memset(&x86_iommu_boot_snapshot, 0, sizeof(x86_iommu_boot_snapshot));
    if ((x86_uefi_bootinfo & 4095u) != 0 ||
            x86_uefi_bootinfo > 0x40000000ULL - sizeof(x86_bootinfo_t)) {
        printf("boot: invalid bootinfo address\n");
        return;
    }
    const x86_bootinfo_t *bi = (const x86_bootinfo_t *)(uintptr_t)x86_uefi_bootinfo;
    uint64_t usable_top = 0;

    printf("boot: parse bi=%llx magic=%x ver=%d\n",
            (unsigned long long)x86_uefi_bootinfo,
            bi ? bi->magic : 0, bi ? bi->version : 0);
    if (bi == NULL || bi->magic != X86_BOOTINFO_MAGIC ||
            bi->version < 2 || bi->version > X86_BOOTINFO_VERSION) {
        return;
    }

    if (bi->memmap_addr != 0 && bi->memmap_addr < 0x40000000ULL &&
            bi->memmap_dsize >= sizeof(x86_efi_memdesc_t) &&
            bi->memmap_dsize <= X86_BOOTINFO_MAP_CAPACITY &&
            bi->memmap_count <= X86_BOOTINFO_MAP_CAPACITY / bi->memmap_dsize &&
            bi->memmap_count * bi->memmap_dsize <= 0x40000000ULL - bi->memmap_addr) {
        const uint8_t *base = (const uint8_t *)(uintptr_t)bi->memmap_addr;
        /* the bootinfo map is the authoritative one: drop anything a BIOS E820
         * probe recorded first, so a run is never registered twice */
        x86_mem_run_count = 0;
        for (uint64_t i = 0; i < bi->memmap_count; i++) {
            const x86_efi_memdesc_t *d =
                (const x86_efi_memdesc_t *)(base + i * bi->memmap_dsize);
            if (d->NumberOfPages > UINT64_MAX / 4096u) continue;
            uint64_t bytes = d->NumberOfPages * 4096u;
            if (d->PhysicalStart > UINT64_MAX - bytes) continue;
            uint64_t top = d->PhysicalStart + bytes;
            if (((d->Type >= 1 && d->Type <= 7) || d->Type == 9 || d->Type == 10) &&
                    (d->Attribute & UINT64_C(0x2000)) == 0)
                x86_firmware_ram_add(d->PhysicalStart, top);
            if (!X86_EFI_MEM_USABLE(d->Type)) continue;
            if (top > usable_top) {
                usable_top = top;
            }
            x86_mem_run_add(d->PhysicalStart, top);
        }
    }

    /* RAM top is still bounded by MAX_USABLE_MEM_SIZE (clamped uniformly below) */
    if (usable_top >= 64 * MB) {
        _sys_info.total_phy_mem_size = usable_top;
    }

    if (bi->fb_addr != 0 && bi->fb_width > 0 && bi->fb_height > 0) {
        x86_platform_data.fb.phy_base = bi->fb_addr;
        x86_platform_data.fb.width = bi->fb_width;
        x86_platform_data.fb.height = bi->fb_height;
        x86_platform_data.fb.pitch = bi->fb_pitch;
        x86_platform_data.fb.bpp = bi->fb_bpp;
    }

    if (bi->madt_addr != 0 && bi->madt_addr < 0x40000000ULL && bi->madt_len >= 44 &&
            bi->madt_len <= X86_BOOTINFO_MADT_CAPACITY &&
            bi->madt_len <= 0x40000000ULL - bi->madt_addr) {
        x86_uefi_madt_set((const volatile uint8_t *)(uintptr_t)bi->madt_addr,
                          bi->madt_len);
    }
    if (bi->version >= 4 && bi->mcfg_addr != 0) {
        if (x86_uefi_bootinfo <= 0x40000000ULL -
                (X86_BOOTINFO_MCFG_OFFSET + X86_BOOTINFO_MCFG_CAPACITY) &&
                bi->mcfg_addr == x86_uefi_bootinfo + X86_BOOTINFO_MCFG_OFFSET &&
                bi->mcfg_len >= 44 && bi->mcfg_len <= X86_BOOTINFO_MCFG_CAPACITY &&
                x86_acpi_parse_mcfg((const uint8_t *)(uintptr_t)bi->mcfg_addr,
                        bi->mcfg_len, &x86_ecam_info) == 0) {
            printf("boot: MCFG %u regions\n", x86_ecam_info.count);
        } else {
            printf("boot: MCFG rejected\n");
        }
    }

    if (bi->version >= 5) {
        if (bi->ivrs_addr != 0 || bi->ivrs_len != 0)
            x86_bootinfo_copy_table(x86_uefi_bootinfo, bi->ivrs_addr, bi->ivrs_len,
                    X86_BOOTINFO_IVRS_OFFSET, "IVRS", x86_ivrs_copy, &x86_ivrs_length);
        if (bi->vfct_addr != 0 || bi->vfct_len != 0)
            x86_bootinfo_copy_table(x86_uefi_bootinfo, bi->vfct_addr, bi->vfct_len,
                    X86_BOOTINFO_VFCT_OFFSET, "VFCT", x86_vfct_copy, &x86_vfct_length);
    }

    /* v3: ramdisk rootfs. The stub already guarantees allocation below 512MB
     * (AllocateMaxAddress); re-check here that the range lies within usable
     * RAM and does not overlap the kernel (kernel loaded from 0x100000,
     * image <4MB), otherwise ignore it. */
    if (bi->version >= 3 && bi->rd_base != 0 && bi->rd_size != 0 &&
            bi->rd_size <= UINT32_MAX && bi->rd_base <= UINT64_MAX - bi->rd_size) {
        uint64_t rd_end = bi->rd_base + bi->rd_size;
        if (rd_end <= _sys_info.total_phy_mem_size && bi->rd_base >= 8 * MB) {
            x86_rd_base = bi->rd_base;
            x86_rd_size = bi->rd_size;
            x86_platform_data.rd.phy_base = (ewokos_addr_t)bi->rd_base;
            x86_platform_data.rd.v_base = (ewokos_addr_t)X86_RAMDISK_VA(x86_rd_base & 0x1FFFFF);
            x86_platform_data.rd.size = (uint32_t)bi->rd_size;
        }
    }

    printf("boot: uefi bootinfo v%d, firmware %x, mem %dMB",
            bi->version, (uint32_t)bi->firmware_rev,
            (int32_t)(_sys_info.total_phy_mem_size / MB));
    if (x86_platform_data.fb.phy_base != 0) {
        printf(", fb %dx%d@%d\n", x86_platform_data.fb.width,
                x86_platform_data.fb.height, x86_platform_data.fb.bpp);
    } else {
        printf(", no fb\n");
    }
    if (x86_rd_size != 0) {
        printf("boot: ramdisk %dMB@%llx\n", (int32_t)(x86_rd_size / MB),
                (unsigned long long)x86_rd_base);
    }
}

void sys_info_init_arch(void) {
    memset(&_sys_info, 0, sizeof(sys_info_t));
    _sys_info.phy_offset = 0x00100000;
    _sys_info.vector_base = (ewokos_addr_t)&interrupt_table_start;
    _sys_info.total_phy_mem_size = 512 * MB;
    /* BIOS boot: E820 captured by the boot sector (0000:5000, see bios_boot.S) */
    {
        uint64_t e820_usable = 0;
        if (x86_bios_e820_memory(&e820_usable) == 0) {
            _sys_info.total_phy_mem_size = (ewokos_addr_t)e820_usable;
        }
    }
    /* UEFI boot: first fix up memory and fb from bootinfo (EFI memory map/GOP), then derive usable */
    x86_parse_bootinfo();
    x86_iommu_capture_early();
    ewok_early_stage(4);
    _sys_info.total_usable_mem_size = _sys_info.total_phy_mem_size - _sys_info.phy_offset;
    if (_sys_info.total_usable_mem_size > (ewokos_addr_t)(MAX_USABLE_MEM_SIZE - _sys_info.phy_offset)) {
        _sys_info.total_usable_mem_size = (ewokos_addr_t)(MAX_USABLE_MEM_SIZE - _sys_info.phy_offset);
    }
    _sys_info.mmio.phy_base = 0xFD000000;
    _sys_info.mmio.size = 0x02000000;
    _sys_info.sys_dma.size = 16 * MB;
    _sys_info.machine[0] = 'x';
    _sys_info.machine[1] = '8';
    _sys_info.machine[2] = '6';
    _sys_info.machine[3] = '\0';
    _sys_info.arch[0] = 'x';
    _sys_info.arch[1] = '8';
    _sys_info.arch[2] = '6';
    _sys_info.arch[3] = '_';
    _sys_info.arch[4] = '6';
    _sys_info.arch[5] = '4';
    _sys_info.arch[6] = '\0';
    x86_early_map_pci_mmio();
    x86_detect_smp_topology();
    _sys_info.cores = get_cpu_cores();
    _sys_info.allocable_phy_mem_top = _sys_info.phy_offset + _sys_info.total_usable_mem_size;
    memcpy(_sys_info.platform_data, &x86_platform_data,
            sizeof(x86_platform_data));   /* visible to user space via SYS_GET_SYS_INFO */
}

/* get/create the next-level page table (same approach as next_table in mmu_arch.c) */
static page_table_entry_t *x86_vm_next_table(page_table_entry_t *tbl, uint32_t idx) {
    page_table_entry_t *t;

    if (tbl[idx].present) {
        return (page_table_entry_t *)(uintptr_t)
            P2V((ewokos_addr_t)(tbl[idx].Address << 12));
    }
    t = kalloc_page();
    if (t == NULL) {
        return NULL;
    }
    memset(t, 0, PAGE_TABLE_SIZE);
    tbl[idx].value = 0;
    tbl[idx].present = 1;
    tbl[idx].rw = 1;
    tbl[idx].us = 1;
    tbl[idx].Address = (uint64_t)V2P((ewokos_addr_t)t) >> 12;
    return (page_table_entry_t *)(uintptr_t)
        P2V((ewokos_addr_t)(tbl[idx].Address << 12));
}

/* Map the ramdisk with 2MB large pages into the X86_RAMDISK_VA window (x86_bootinfo.h):
 * the early kernel page-table page pool cannot hold the ~66 PTs needed for a
 * 4KB direct map of 128MB, and map_allocable_pages makes a 4KB direct map over
 * the same VA range, so kernel-side ramdisk access goes through a separate VA
 * window, same approach as the PCI MMIO VA window. */
static void x86_map_ramdisk_vm(page_dir_entry_t* vm) {
    page_table_entry_t *pdpt;
    page_table_entry_t *pd;
    uint64_t pstart = x86_rd_base & ~0x1FFFFFULL;
    uint64_t pend = (x86_rd_base + x86_rd_size + 0x1FFFFFULL) & ~0x1FFFFFULL;
    uint64_t pa;
    uint32_t idx;

    if (x86_rd_size == 0) {
        return;
    }
    pdpt = x86_vm_next_table((page_table_entry_t *)vm,
            PAGE_PML4_INDEX(X86_RAMDISK_VA_BASE));
    if (pdpt == NULL) {
        return;
    }
    pd = x86_vm_next_table(pdpt, PAGE_PDPT_INDEX(X86_RAMDISK_VA_BASE));
    if (pd == NULL) {
        return;
    }
    /* The PD under PDPT[3] covers VA 0xC0000000-0xFFFFFFFF: the 0xC4000000
     * window starts at PD index 32, above AHCI (pd[0], 2MB) and below NVMe
     * (pd[256]) / IOAPIC (pd[257]); 448MB of clear space fits a 256MB-class
     * rootfs. Never start at 0 here either - pd[0] is the AHCI BAR. */
    idx = (X86_RAMDISK_VA_BASE >> 21) & 0x1FF;
    for (pa = pstart; pa < pend; pa += 0x200000) {
        if (idx >= 512) {
            return;
        }
        pd[idx].value = pa | 0x083;   /* Present|RW|PS(2MB), supervisor */
        idx++;
    }
}

/* Map the GOP framebuffer with 2MB large pages into the X86_FB_VA window (vgacon GOP console):
 * on UEFI machines the 0xB8000 text area is not wired to the display; the framebuffer is the only visible output */
static void x86_map_fb_vm(page_dir_entry_t* vm) {
    if (x86_platform_data.fb.phy_base == 0 || x86_platform_data.fb.pitch == 0 ||
            x86_platform_data.fb.height == 0 || x86_platform_data.fb.bpp < 16) {
        return;
    }
    uint64_t fb_size = (uint64_t)x86_platform_data.fb.pitch * x86_platform_data.fb.height;
    uint64_t pstart = x86_platform_data.fb.phy_base & ~0x1FFFFFULL;
    uint64_t pend = (x86_platform_data.fb.phy_base + fb_size + 0x1FFFFFULL) & ~0x1FFFFFULL;
    uint32_t idx = (X86_FB_VA >> 21) & 0x1FF;
    /* the next PD slot belongs to the VGA text VA: never map into it */
    uint32_t idx_end = (X86_VGA_TEXT_VADDR >> 21) & 0x1FF;
    page_table_entry_t *pdpt = x86_vm_next_table((page_table_entry_t *)vm,
            PAGE_PML4_INDEX(X86_FB_VA));
    if (pdpt == NULL) {
        return;
    }
    page_table_entry_t *pd = x86_vm_next_table(pdpt, PAGE_PDPT_INDEX(X86_FB_VA));
    if (pd == NULL) {
        return;
    }
    for (uint64_t pa = pstart; pa < pend; pa += 0x200000) {
        if (idx >= idx_end) {
            break;
        }
        /* Present|RW|PS(2MB) + PWT + PAT(bit12 for a large page) = PAT index 5.
         * x86_pat_init programs PA5=WC (firmware default WT); a bare 0x083 is
         * index 0 = WB, which lets framebuffer writes sit in the cache and never
         * reach the display. Linux maps the same range with ioremap_wc(). */
        pd[idx].value = pa | 0x083 | (1ull << 3) | (1ull << 12);
        idx++;
    }
}

void arch_vm(page_dir_entry_t* vm) {
    map_pages_size(vm, X86_AP_TRAMPOLINE_VADDR, X86_AP_TRAMPOLINE_PADDR,
            PAGE_SIZE, AP_RW_D, PTE_ATTR_WRBACK);
    /* VGA text buffer (vgacon's second output sink): hung off a free slot in
     * the PDPT[2] shared region, written through by the kernel and all task
     * page tables, not subject to per-process page-table reclaim.
     * AP_RW_RW: after console_handoff, user-space vgacond (/dev/vga0) takes over writing */
    map_pages_size(vm, X86_VGA_TEXT_VADDR, X86_VGA_TEXT_PHYS, PAGE_SIZE,
            AP_RW_RW, PTE_ATTR_DEV);
    /* Low identity page for VGA text (VA 0xB8000, user-writable): moved here
     * from the per-process map_page_ref in kernel.c's clone_kernel_vm --
     * consumers (vgacond text fallback / early kernel) have all migrated or
     * use the boot_pml4 low identity map, so a one-time kernel VM mapping
     * suffices; no map_page_ref: _pages_ref is not initialized at arch_vm time */
    map_pages_size(vm, X86_VGA_TEXT_PHYS, X86_VGA_TEXT_PHYS, PAGE_SIZE,
            AP_RW_RW, PTE_ATTR_DEV);
    x86_map_ramdisk_vm(vm);
    x86_map_fb_vm(vm);                   /* map fb into the kernel VM (PDPT[2] shared);
          vgacon_fb_ready is called by kernel.c after the CR3 switch (boot_pml4 has no fb window) */
    /* Stay consistent with x86_early_map_pci_mmio in boot_pml4: after the
     * remap, VA 0xC0000000 still points at the AHCI ABAR (4KB pages) */
    if (x86_ahci_abar_phys != 0) {
        map_pages_size(vm, X86_PCI_MMIO_VA, x86_ahci_abar_phys & ~0x3FFFFFULL,
                2 * 0x200000, AP_RW_D, PTE_ATTR_DEV);
    }
    if (x86_nvme_bar_phys != 0) {
        map_pages_size(vm, X86_NVME_VA, x86_nvme_bar_phys & ~0x1FFFFFULL,
                0x200000, AP_RW_D, PTE_ATTR_DEV);
    }
    if (x86_ioapic_phys != 0) {
        map_pages_size(vm, X86_IOAPIC_VA, x86_ioapic_phys & ~0x1FFFFFULL,
                0x200000, AP_RW_D, PTE_ATTR_DEV);
    }
}

/* Strong override of the weak contiguous default: direct-map only the real
 * usable runs, so the firmware holes inside the allocable span are never mapped
 * cacheable (CPU speculation into them is an SError/MCE risk on real hardware). */
int32_t arch_map_allocable_pages(page_dir_entry_t* vm) {
    ewokos_addr_t base = _sys_info.allocable_phy_mem_base;
    ewokos_addr_t top = _sys_info.allocable_phy_mem_top;

    if (x86_mem_run_count == 0) {
        if (base < top && map_pages(vm, P2V(base), base, top,
                AP_RW_D, PTE_ATTR_WRBACK) != 0) {
            return -1;
        }
        return 0;
    }
    for (uint32_t i = 0; i < x86_mem_run_count; i++) {
        ewokos_addr_t s = x86_mem_runs[i].start;
        ewokos_addr_t e = x86_mem_runs[i].end;
        if (s < base) {
            s = base;
        }
        if (e > top) {
            e = top;
        }
        if (s >= e) {
            continue;
        }
        if (map_pages(vm, P2V(s), s, e, AP_RW_D, PTE_ATTR_WRBACK) != 0) {
            return -1;
        }
    }
    return 0;
}

void kalloc_arch(void) {
    ewokos_addr_t base = _sys_info.allocable_phy_mem_base;
    ewokos_addr_t top = _sys_info.allocable_phy_mem_top;
    ewokos_addr_t rd_s = x86_rd_base;
    ewokos_addr_t rd_e = (x86_rd_size != 0) ? (x86_rd_base + x86_rd_size) : 0;

    if (x86_mem_run_count == 0) {
        /* Carve the ramdisk rootfs range out of the free page list (page-refs are
         * built over the allocable span and kalloc_append only registers the free
         * list, so a hole in the middle is safe) */
        if (rd_e != 0 && rd_s >= base && rd_e <= top) {
            kalloc_append(P2V(base), P2V(rd_s));
            kalloc_append(P2V(rd_e), P2V(top));
            return;
        }
        kalloc_append(P2V(base), P2V(top));
        return;
    }

    /* Only the usable runs become free pages: the firmware holes inside the span
     * stay marked busy in the occupancy bitmap, so neither plain nor contiguous
     * allocation can hand them out. */
    for (uint32_t i = 0; i < x86_mem_run_count; i++) {
        ewokos_addr_t s = x86_mem_runs[i].start;
        ewokos_addr_t e = x86_mem_runs[i].end;
        if (s < base) {
            s = base;
        }
        if (e > top) {
            e = top;
        }
        if (s >= e) {
            continue;
        }
        if (rd_e != 0 && rd_s < e && rd_e > s) {
            if (rd_s > s) {
                kalloc_append(P2V(s), P2V(rd_s));
            }
            if (rd_e < e) {
                kalloc_append(P2V(rd_e), P2V(e));
            }
        } else {
            kalloc_append(P2V(s), P2V(e));
        }
    }
}
