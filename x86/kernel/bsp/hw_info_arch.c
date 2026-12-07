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
#include "x86_platform.h"
#include "x86_bootinfo.h"

extern uint32_t interrupt_table_start;

/* bootinfo physical address stashed by uefi_entry in arch/x64/boot.S (0 = BIOS boot) */
extern uint64_t x86_uefi_bootinfo;

/* ramdisk rootfs physical range (bootinfo v3, 0 = not provided; consumed by bsp/sd.c) */
uint64_t x86_rd_base = 0;
uint64_t x86_rd_size = 0;

/* Platform-specific data (source instance of sys_info_t.platform_data,
 * read by user space via SYS_GET_SYS_INFO); layout in ../include/x86_platform.h */
x86_platform_data_t x86_platform_data;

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

/* MADT copied by UEFI bootinfo (copy lives in the bootinfo page, readable at low physical addresses) */
static int32_t x86_uefi_madt_pending;
static const volatile uint8_t *x86_uefi_madt_ptr;
static uint32_t x86_uefi_madt_len;

static void x86_uefi_madt_set(const volatile uint8_t *ptr, uint32_t len) {
    x86_uefi_madt_ptr = ptr;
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
    const volatile uint8_t *rsdp = acpi_find_rsdp(0xE0000, 0x100000);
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
#define X86_PCI_MMIO_VA   0xC0000000ULL
#define X86_NVME_VA       0xE0000000ULL   /* spare PD entry 256 (0xC0..+512MB) */

#define PCI_CFG_ADDR 0xCF8
#define PCI_CFG_DATA 0xCFC

static uint32_t x86_pci_read32(uint8_t bus, uint8_t dev, uint8_t func, uint8_t off) {
    outl(PCI_CFG_ADDR, 0x80000000u | ((uint32_t)bus << 16) |
            ((uint32_t)dev << 11) | ((uint32_t)func << 8) | (off & 0xFC));
    return inl(PCI_CFG_DATA);
}

extern uint64_t boot_pdpt;
extern uint64_t boot_pd_spare;

static void x86_early_map_pci_mmio(void) {
    uint64_t base;
    volatile uint64_t *pd;
    volatile uint64_t *pdpt = &boot_pdpt;
    uint32_t i;

    /* PCI bus scan: class 0106 (SATA/AHCI) and 0108 (NVMe) */
    for (uint32_t bus = 0; bus < 8; bus++) {
        for (uint32_t dev = 0; dev < 32; dev++) {
            for (uint32_t fn = 0; fn < 8; fn++) {
                uint32_t id = x86_pci_read32(bus, dev, fn, 0x00);
                uint32_t cls;
                if ((id & 0xFFFF) == 0xFFFF) {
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
                    }
                } else if (cls == 0x0108 && x86_nvme_bar_phys == 0) {
                    uint32_t bar0 = x86_pci_read32(bus, dev, fn, 0x10);
                    if ((bar0 & 0x1) == 0 && (bar0 & ~0xFu) != 0) {
                        uint32_t hi = x86_pci_read32(bus, dev, fn, 0x14);
                        x86_nvme_bar_phys =
                            ((uint64_t)(hi & ~0xFu) << 32) | (bar0 & ~0xFu);
                    }
                }
            }
        }
    }

    /* boot_pml4: PDPT[3] -> boot_pd_spare.
     * entry 0..1  : 4MB covering the AHCI ABAR (2×2MB large pages)
     * entry 256   : 2MB covering the NVMe BAR (VA 0xE0000000) */
    pd = &boot_pd_spare;
    pdpt[3] = ((uint64_t)(uintptr_t)&boot_pd_spare) | 0x003;
    if (x86_ahci_abar_phys != 0) {
        base = x86_ahci_abar_phys & ~0x3FFFFFULL;
        for (i = 0; i < 2; i++) {
            pd[i] = (base + (uint64_t)i * 0x200000ULL) | 0x083; /* P|RW|PS(2MB) */
        }
    }
    if (x86_nvme_bar_phys != 0) {
        pd[256] = (x86_nvme_bar_phys & ~0x1FFFFFULL) | 0x083;
    }
    __asm__ volatile("invlpg (%0)" :: "r"(X86_PCI_MMIO_VA) : "memory");
    __asm__ volatile("invlpg (%0)" :: "r"(X86_NVME_VA) : "memory");

    if (x86_ahci_abar_phys != 0) {
        printf("sd: ahci abar %x\n", (uint32_t)x86_ahci_abar_phys);
    } else {
        printf("sd: no AHCI controller found\n");
    }
    if (x86_nvme_bar_phys != 0) {
        printf("sd: nvme bar %llx\n", (unsigned long long)x86_nvme_bar_phys);
    }
}

/* Parse bootinfo passed by the UEFI stub: EFI memory map → memory size, GOP → framebuffer.
 * On parse failure / BIOS boot the defaults are kept; the existing BIOS path is unaffected. */
static void x86_parse_bootinfo(void) {
    const x86_bootinfo_t *bi = (const x86_bootinfo_t *)(uintptr_t)x86_uefi_bootinfo;
    uint64_t usable_top = 0;

    if (bi == NULL || bi->magic != X86_BOOTINFO_MAGIC ||
            bi->version < 2 || bi->version > X86_BOOTINFO_VERSION) {
        return;
    }

    if (bi->memmap_addr != 0 && bi->memmap_dsize >= sizeof(x86_efi_memdesc_t)) {
        const uint8_t *base = (const uint8_t *)(uintptr_t)bi->memmap_addr;
        for (uint64_t i = 0; i < bi->memmap_count; i++) {
            const x86_efi_memdesc_t *d =
                (const x86_efi_memdesc_t *)(base + i * bi->memmap_dsize);
            if (!X86_EFI_MEM_USABLE(d->Type)) {
                continue;
            }
            uint64_t top = d->PhysicalStart + d->NumberOfPages * 4096;
            if (top > usable_top) {
                usable_top = top;
            }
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

    if (bi->version >= 2 && bi->madt_addr != 0 && bi->madt_len >= 44) {
        x86_uefi_madt_set((const volatile uint8_t *)(uintptr_t)bi->madt_addr,
                          bi->madt_len);
    }

    /* v3: ramdisk rootfs. The stub already guarantees allocation below 512MB
     * (AllocateMaxAddress); re-check here that the range lies within usable
     * RAM and does not overlap the kernel (kernel loaded from 0x100000,
     * image <4MB), otherwise ignore it. */
    if (bi->version >= 3 && bi->rd_base != 0 && bi->rd_size != 0) {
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
    /* The PD under PDPT[2] covers VA 0x80000000-0xBFFFFFFF: the 0xB0000000
     * window starts at PD index 384; never write from 0 (pd[0..63] are 4KB
     * PT pointers for the kernel image/direct map; overwriting them makes
     * instruction fetches land on ramdisk data) */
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
        if (idx >= 512) {
            break;
        }
        pd[idx].value = pa | 0x083;   /* Present|RW|PS(2MB), supervisor */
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
}

void kalloc_arch(void) {
    ewokos_addr_t base = _sys_info.allocable_phy_mem_base;
    ewokos_addr_t top = _sys_info.allocable_phy_mem_top;
    /* Carve the ramdisk rootfs range out of the free page list (page-refs are
     * built over the allocable span and kalloc_append only registers the free
     * list, so a hole in the middle is safe) */
    if (x86_rd_size != 0 &&
            x86_rd_base >= base && x86_rd_base + x86_rd_size <= top) {
        kalloc_append(P2V(base), P2V(x86_rd_base));
        kalloc_append(P2V(x86_rd_base + x86_rd_size), P2V(top));
        return;
    }
    kalloc_append(P2V(base), P2V(top));
}
