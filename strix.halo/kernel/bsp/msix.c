#include <x86_msix.h>
#include <kernel/kernel.h>
#include <kernel/proc.h>
#include <kernel/interrupt.h>
#include <kernel/system.h>
#include <mm/mmu.h>
#include <kprintf.h>
#include <stddef.h>
#include "arch.h"
#include "x86_bootinfo.h"
#include "x86_machine_smp.h"

#define FUNCTION_MAX 64u
#define TABLE_WINDOW 0x10000u
#define IOMMU_WINDOW 0x4000u
#define MSIX_ENABLE 0x8000u
#define MSIX_FUNCTION_MASK 0x4000u
#define MSI_ENABLE 0x0001u
#define PHYSICAL_END (UINT64_C(1) << 52)
#define IOMMU_ROUTING_BITS ((UINT64_C(1) << 0) | (UINT64_C(1) << 16) | \
        (UINT64_C(1) << 17) | (UINT64_C(1) << 50))
/* Translation/event/command/PPR/GA/XT enable bits: any of these means the
 * IOMMU is active and a stale base pointer is not benign. */
#define IOMMU_ACTIVE_BITS ((UINT64_C(1) << 0) | (UINT64_C(1) << 1) | \
        (UINT64_C(1) << 2) | (UINT64_C(1) << 3) | (UINT64_C(1) << 4) | \
        (UINT64_C(1) << 8) | (UINT64_C(1) << 9) | (UINT64_C(1) << 12) | \
        (UINT64_C(1) << 13) | (UINT64_C(1) << 14) | (UINT64_C(1) << 15) | \
        (UINT64_C(1) << 16) | (UINT64_C(1) << 17) | (UINT64_C(1) << 25) | \
        (UINT64_C(1) << 28) | (UINT64_C(1) << 29) | (UINT64_C(3) << 43) | \
        (UINT64_C(1) << 50) | (UINT64_C(1) << 51) | (UINT64_C(1) << 58) | \
        (UINT64_C(1) << 61))
#define IOMMU_RUN_STATUS ((UINT64_C(1) << 3) | (UINT64_C(1) << 7) | \
        (UINT64_C(1) << 8))

_Static_assert(sizeof(x86_msix_request_t) == 32, "MSI-X ABI");
_Static_assert(offsetof(x86_msix_request_t, received) == 24, "MSI-X counter ABI");

typedef struct {
    bool used, quarantine, msi;
    uint16_t devid, cap, original_control, entries;
    int32_t pid;
    uint32_t uuid, leases, bytes;
    uint64_t physical;
    ewokos_addr_t va, table;
} msix_function_t;

typedef struct {
    int32_t pid;
    uint32_t uuid, flags, function;
    uint16_t devid, entry, count;
    uint64_t received;
} msix_lease_t;

typedef struct {
    uint16_t cap, control, entries;
    uint64_t physical;
    uint32_t bytes, offset;
    bool msi;
} msix_description_t;

static msix_function_t functions[FUNCTION_MAX];
static msix_lease_t leases[X86_MSIX_VECTOR_COUNT];
static uint64_t iommu_mapped[X86_IOMMU_MAX_UNITS];

static uint32_t pci32(uint16_t devid, uint32_t offset) {
    outl(0xcf8, 0x80000000u | ((uint32_t)devid << 8) | (offset & ~3u));
    return inl(0xcfc);
}

static void pci16_write(uint16_t devid, uint32_t offset, uint16_t value) {
    outl(0xcf8, 0x80000000u | ((uint32_t)devid << 8) | (offset & ~3u));
    outw((uint16_t)(0xcfc + (offset & 2u)), value);
}

static void pci32_write(uint16_t devid, uint32_t offset, uint32_t value) {
    outl(0xcf8, 0x80000000u | ((uint32_t)devid << 8) | (offset & ~3u));
    outl(0xcfc, value);
}

static uint32_t lease_flags(const msix_lease_t *l) {
    return __atomic_load_n(&l->flags, __ATOMIC_ACQUIRE);
}

static void flags_publish(msix_lease_t *l, uint32_t flags) {
    __atomic_store_n(&l->flags, flags, __ATOMIC_RELEASE);
}

static bool owner_live(proc_t *owner) {
    return owner && owner->space && owner->info.uuid &&
        owner->info.state != UNUSED && owner->info.state != ZOMBIE &&
        proc_get(owner->info.pid) == owner;
}

static bool lease_owned(const msix_lease_t *l, proc_t *owner) {
    return owner && owner->info.uuid && l->uuid == owner->info.uuid &&
        l->pid == owner->info.pid;
}

static int non_ram_range(uint64_t physical, uint32_t bytes) {
    if (!physical || (physical & (PAGE_SIZE - 1u)) || !bytes ||
            physical >= PHYSICAL_END || bytes > PHYSICAL_END - physical)
        return -1;
    for (uint32_t offset = 0; offset < bytes; offset += PAGE_SIZE)
        if (x86_physical_ram_check(physical + offset, PAGE_SIZE) == 0)
            return -1;
    return 0;
}

static int describe(uint16_t devid, msix_description_t *d) {
    uint32_t identity = pci32(devid, 0);
    uint32_t status = pci32(devid, 4);
    uint32_t header = pci32(devid, 0x0c);
    if (!identity || identity == UINT32_MAX || (identity & 0xffffu) == 0xffffu ||
            status == UINT32_MAX || !(status & (1u << 20)) ||
            header == UINT32_MAX || ((header >> 16) & 0x7fu) != 0)
        return -1;
    uint32_t pointer = pci32(devid, 0x34);
    if (pointer == UINT32_MAX) return -1;
    pointer &= 0xffu;
    uint64_t visited = 0;
    uint32_t found = 0, raw_control = 0, msi_cap = 0, msi_control = 0;
    for (uint32_t steps = 0; pointer; ++steps) {
        if (steps == 48 || pointer < 0x40 || pointer > 0xfc || (pointer & 3u))
            return -1;
        uint64_t bit = UINT64_C(1) << ((pointer - 0x40) / 4u);
        if (visited & bit) return -1;
        visited |= bit;
        uint32_t cap = pci32(devid, pointer);
        if (cap == UINT32_MAX) return -1;
        if ((cap & 0xffu) == 0x11u) {
            if (found || pointer > 0xf4) return -1;
            found = pointer;
            raw_control = cap >> 16;
        } else if ((cap & 0xffu) == 0x05u && !msi_cap) {
            msi_cap = pointer;
            msi_control = cap >> 16;
        }
        pointer = (cap >> 8) & 0xffu;
    }
    if (!found) {
        if (!msi_cap) return -1;
        bool msi64 = (msi_control & 0x80u) != 0;
        if (msi_cap > (msi64 ? 0xf0u : 0xf4u)) return -1;
        if ((msi_control & (MSI_ENABLE | 0x100u | 0x0eu)) != 0) return -1;
        *d = (msix_description_t){.cap = (uint16_t)msi_cap,
            .control = (uint16_t)msi_control, .entries = 1,
            .physical = 0, .bytes = 0, .offset = 0, .msi = true};
        return 0;
    }
    uint32_t table = pci32(devid, found + 4);
    if (table == UINT32_MAX || (table & 7u) > 5u) return -1;
    uint32_t bir = table & 7u;
    uint64_t base = 0;
    for (uint32_t bar = 0; bar <= bir; ++bar) {
        uint32_t low = pci32(devid, 0x10 + bar * 4u);
        bool wide = !(low & 1u) && (low & 6u) == 4u;
        if (bar == bir) {
            if (!low || low == UINT32_MAX || (low & 1u) ||
                    ((low & 6u) != 0 && !wide) || (wide && bar == 5))
                return -1;
            base = low & ~UINT64_C(15);
            if (wide) {
                uint32_t high = pci32(devid, 0x14 + bar * 4u);
                if (high == UINT32_MAX) return -1;
                base |= (uint64_t)high << 32;
            }
        } else if (wide) {
            if (bar + 1 == bir) return -1;
            ++bar;
        }
    }
    uint64_t offset = table & ~UINT64_C(7);
    uint32_t entries = (raw_control & 0x7ffu) + 1u;
    uint32_t length = entries * 16u;
    if (!base || base >= PHYSICAL_END || offset > PHYSICAL_END - base)
        return -1;
    uint64_t physical = base + offset;
    if (physical >= PHYSICAL_END || length > PHYSICAL_END - physical)
        return -1;
    uint32_t in_page = physical & (PAGE_SIZE - 1u);
    if (length + in_page > TABLE_WINDOW) return -1;
    uint32_t bytes = (length + in_page + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);
    physical &= ~UINT64_C(4095);
    if (non_ram_range(physical, bytes) != 0) return -1;
    *d = (msix_description_t){(uint16_t)found, (uint16_t)raw_control,
        (uint16_t)entries, physical, bytes, in_page, false};
    return 0;
}

static int control_set(msix_function_t *f, bool enabled) {
    uint16_t enable = f->msi ? MSI_ENABLE : MSIX_ENABLE;
    uint16_t mask = f->msi ? 0u : MSIX_FUNCTION_MASK;
    uint16_t control = f->original_control & ~(enable | mask);
    if (enabled) control |= enable;
    else if (!f->msi) control |= mask;
    pci16_write(f->devid, f->cap + 2u, control);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    uint32_t value = pci32(f->devid, f->cap);
    return value != UINT32_MAX &&
        (value & 0xffu) == (f->msi ? 0x05u : 0x11u) &&
        (uint16_t)(value >> 16) == control ? 0 : -1;
}

static int entry_mask(msix_function_t *f, uint16_t entry, bool masked) {
    if (f->msi) return 0;
    ewokos_addr_t address = f->table + (uint32_t)entry * 16u + 12u;
    uint32_t control = get32(address);
    if (control == UINT32_MAX) return -1;
    put32(address, masked ? control | 1u : control & ~1u);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    uint32_t after = get32(address);
    return after != UINT32_MAX && (after & 1u) == (uint32_t)masked ? 0 : -1;
}

static void quarantine(msix_function_t *f) {
    f->quarantine = true;
    for (uint32_t i = 0; i < X86_MSIX_VECTOR_COUNT; ++i) {
        msix_lease_t *l = &leases[i];
        uint32_t flags = lease_flags(l);
        if (!(flags & X86_MSIX_ALLOCATED) || &functions[l->function] != f) continue;
        flags_publish(l, (flags & ~X86_MSIX_ARMED) | X86_MSIX_MASKED);
        (void)entry_mask(f, l->entry, true);
    }
    (void)control_set(f, false);
    kout_str("MSI-X: readback failure, function quarantined; mapping retained\n");
}

static void function_unmap(msix_function_t *f) {
    if (!f->msi && f->bytes) {
        unmap_pages(_kernel_info.kernel_vm, f->va, f->bytes / PAGE_SIZE);
        flush_tlb();
    }
    *f = (msix_function_t){0};
}

static bool function_active(msix_function_t *f) {
    for (uint32_t i = 0; i < X86_MSIX_VECTOR_COUNT; ++i)
        if ((lease_flags(&leases[i]) & X86_MSIX_ARMED) &&
                &functions[leases[i].function] == f) return true;
    return false;
}

static int claim_function(proc_t *owner, uint16_t devid,
        const msix_description_t *d, uint32_t *index) {
    uint32_t free_slot = FUNCTION_MAX;
    for (uint32_t i = 0; i < FUNCTION_MAX; ++i) {
        msix_function_t *f = &functions[i];
        if (!f->used) {
            if (free_slot == FUNCTION_MAX) free_slot = i;
            continue;
        }
        if (f->devid == devid) {
            if (f->quarantine || f->uuid != owner->info.uuid || f->pid != owner->info.pid ||
                    f->msi != d->msi || f->cap != d->cap || f->entries != d->entries ||
                    f->physical != d->physical || f->bytes != d->bytes ||
                    f->table - f->va != d->offset ||
                    (d->control & ~(MSIX_ENABLE | MSIX_FUNCTION_MASK)) !=
                        (f->original_control & ~(MSIX_ENABLE | MSIX_FUNCTION_MASK)))
                return -1;
            *index = i;
            return 0;
        }
        if (!d->msi && d->physical < f->physical + f->bytes &&
                f->physical < d->physical + d->bytes)
            return -1;
    }
    if (free_slot == FUNCTION_MAX ||
            (d->control & (d->msi ? MSI_ENABLE : MSIX_ENABLE))) return -1;
    msix_function_t *f = &functions[free_slot];
    *f = (msix_function_t){.used = true, .msi = d->msi, .devid = devid,
        .cap = d->cap, .original_control = d->control, .entries = d->entries,
        .pid = owner->info.pid, .uuid = owner->info.uuid, .bytes = d->bytes,
        .physical = d->physical};
    if (!d->msi) {
        f->va = (ewokos_addr_t)(X86_MSIX_TABLE_VA + free_slot * TABLE_WINDOW);
        f->table = f->va + d->offset;
        if (map_pages_size(_kernel_info.kernel_vm, f->va, f->physical, f->bytes,
                AP_RW_D, PTE_ATTR_DEV) != 0) {
            function_unmap(f);
            return -1;
        }
        flush_tlb();
    }
    if (control_set(f, false) != 0) {
        quarantine(f);
        return -1;
    }
    for (uint32_t i = 0; i < f->entries; ++i) {
        if (entry_mask(f, (uint16_t)i, true) != 0) {
            quarantine(f);
            return -1;
        }
    }
    *index = free_slot;
    return 0;
}

static bool iommu_pci_matches(const x86_iommu_state_t *u) {
    uint32_t cap = u->capability_offset;
    if (u->segment || cap < 0x40u || cap > 0xf4u || (cap & 3u)) return false;
    return pci32(u->devid, 0) == u->pci_identity &&
        pci32(u->devid, 8) == u->pci_class &&
        pci32(u->devid, cap) == u->pci_cap &&
        pci32(u->devid, cap + 4u) == u->pci_base_low &&
        pci32(u->devid, cap + 8u) == u->pci_base_high;
}

static bool iommu_inactive(const x86_iommu_state_t *u) {
    return u->control != UINT64_MAX && !(u->control & IOMMU_ACTIVE_BITS) &&
        !(u->status & IOMMU_RUN_STATUS);
}

static int iommu_gate(void) {
    x86_iommu_snapshot_t snapshot;
    if (x86_iommu_get_boot_snapshot(&snapshot) != 0 ||
            snapshot.version != X86_IOMMU_SNAPSHOT_VERSION || snapshot.flags ||
            snapshot.reserved || !snapshot.count || snapshot.count > X86_IOMMU_MAX_UNITS)
        return -1;
    for (uint32_t i = 0; i < snapshot.count; ++i) {
        const x86_iommu_state_t *u = &snapshot.units[i];
        uint32_t required = X86_IOMMU_PCI_VERIFIED | X86_IOMMU_MMIO_SAMPLED;
        uint64_t base = (((uint64_t)u->pci_base_high << 32) | u->pci_base_low) &
            ~UINT64_C(0x3fff);
        if (u->error || (u->flags & required) != required ||
                (u->flags & (X86_IOMMU_UNSTABLE | X86_IOMMU_ALL_ONES)) ||
                u->pci_identity == UINT32_MAX || u->pci_class == UINT32_MAX ||
                u->pci_cap == UINT32_MAX || u->pci_base_low == UINT32_MAX ||
                u->pci_base_high == UINT32_MAX || (u->pci_identity & 0xffffu) != 0x1022u ||
                !(u->pci_identity >> 16) || (u->pci_identity >> 16) == 0xffffu ||
                (u->pci_class >> 8) != 0x080600u || (u->pci_cap & 0xffu) != 0x0fu ||
                base != u->base || (u->base & (IOMMU_WINDOW - 1u)) ||
                u->control == UINT64_MAX || (u->control & IOMMU_ROUTING_BITS) ||
                (u->device_table && !iommu_inactive(u)) ||
                non_ram_range(u->base, IOMMU_WINDOW) != 0 ||
                !iommu_pci_matches(u)) return -1;
        if (iommu_mapped[i] && iommu_mapped[i] != u->base) return -1;
        ewokos_addr_t va = (ewokos_addr_t)(X86_MSIX_IOMMU_VA + i * IOMMU_WINDOW);
        if (!iommu_mapped[i]) {
            if (map_pages_size(_kernel_info.kernel_vm, va, u->base, IOMMU_WINDOW,
                    AP_RW_D, PTE_ATTR_DEV) != 0) {
                unmap_pages(_kernel_info.kernel_vm, va, IOMMU_WINDOW / PAGE_SIZE);
                flush_tlb();
                return -1;
            }
            flush_tlb();
            iommu_mapped[i] = u->base;
        }
        uint64_t before_control = get64(va + 0x18u);
        uint64_t before_table = get64(va);
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        uint64_t after_control = get64(va + 0x18u);
        uint64_t after_table = get64(va);
        if (before_control != u->control || after_control != before_control ||
                before_control == UINT64_MAX || (before_control & IOMMU_ROUTING_BITS) ||
                before_table != u->device_table || after_table != before_table ||
                (before_table && !iommu_inactive(u)) ||
                !iommu_pci_matches(u)) return -1;
    }
    return 0;
}

static int allocate(proc_t *owner, const x86_msix_request_t *req, msix_lease_t **result) {
    if (req->token) return -1;
    uint32_t slot = X86_MSIX_VECTOR_COUNT;
    for (uint32_t i = 0; i < X86_MSIX_VECTOR_COUNT; ++i) {
        msix_lease_t *l = &leases[i];
        uint32_t flags = lease_flags(l);
        if ((flags & X86_MSIX_ALLOCATED) && l->devid == req->devid && l->entry == req->entry)
            return -1;
        if (!flags && slot == X86_MSIX_VECTOR_COUNT &&
                !interrupt_registered(X86_MSIX_VECTOR_FIRST + i)) slot = i;
    }
    if (slot == X86_MSIX_VECTOR_COUNT) return -1;
    msix_description_t d;
    if (describe(req->devid, &d) != 0 || req->entry >= d.entries) return -1;
    uint32_t apic = x86_core_id_to_apic_id(0);
    if (apic > 255u) return -1;
    uint32_t function;
    if (claim_function(owner, req->devid, &d, &function) != 0) return -1;
    msix_function_t *f = &functions[function];
    ewokos_addr_t table = f->table + req->entry * 16u;
    uint32_t address = 0xfee00000u | (apic << 12);
    uint32_t vector = X86_MSIX_VECTOR_FIRST + slot;
    if (entry_mask(f, req->entry, true) != 0) {
        quarantine(f);
        return -1;
    }
    if (f->msi) {
        bool msi64 = (f->original_control & 0x80u) != 0;
        pci32_write(f->devid, f->cap + 4u, address);
        pci32_write(f->devid, f->cap + 8u, msi64 ? 0u : vector);
        if (msi64)
            pci32_write(f->devid, f->cap + 12u, vector);
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        if (pci32(f->devid, f->cap + 4u) != address ||
                pci32(f->devid, f->cap + 8u) != (msi64 ? 0u : vector) ||
                (msi64 && pci32(f->devid, f->cap + 12u) != vector)) {
            quarantine(f);
            return -1;
        }
    } else {
        put32(table, address);
        put32(table + 4u, 0);
        put32(table + 8u, vector);
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        uint32_t entry_control = get32(table + 12u);
        if (get32(table) != address || get32(table + 4u) != 0 ||
                get32(table + 8u) != vector || entry_control == UINT32_MAX ||
                (entry_control & 1u) != 1u) {
            quarantine(f);
            return -1;
        }
    }
    msix_lease_t *l = &leases[slot];
    l->pid = owner->info.pid;
    l->uuid = owner->info.uuid;
    l->function = function;
    l->devid = req->devid;
    l->entry = req->entry;
    l->count = d.entries;
    __atomic_store_n(&l->received, 0, __ATOMIC_RELAXED);
    ++f->leases;
    flags_publish(l, X86_MSIX_ALLOCATED | X86_MSIX_MASKED);
    *result = l;
    return 0;
}

static int arm(proc_t *owner, msix_lease_t *l) {
    msix_function_t *f = &functions[l->function];
    uint32_t vector = X86_MSIX_VECTOR_FIRST + (uint32_t)(l - leases);
    if (f->quarantine) return -1;
    uint32_t flags = lease_flags(l);
    flags_publish(l, (flags & ~X86_MSIX_ARMED) | X86_MSIX_MASKED);
    if (entry_mask(f, l->entry, true) != 0) {
        quarantine(f);
        return -1;
    }
    if (!interrupt_owned_by(owner, vector)) {
        if (!function_active(f) && control_set(f, false) != 0) quarantine(f);
        return -1;
    }
    if (iommu_gate() != 0) {
        if (!function_active(f) && control_set(f, false) != 0) quarantine(f);
        kout_str("MSI-X: ARM denied by read-only IOMMU gate\n");
        return -1;
    }
    flags_publish(l, X86_MSIX_ALLOCATED | X86_MSIX_ARMED);
    if (entry_mask(f, l->entry, false) != 0 || control_set(f, true) != 0) {
        quarantine(f);
        return -1;
    }
    return 0;
}

static int release_lease(proc_t *owner, msix_lease_t *l, bool unregister) {
    uint32_t flags = lease_flags(l);
    if (flags & X86_MSIX_RETIRED) return 0;
    msix_function_t *f = &functions[l->function];
    uint32_t vector = X86_MSIX_VECTOR_FIRST + (uint32_t)(l - leases);
    flags_publish(l, (flags & ~X86_MSIX_ARMED) | X86_MSIX_MASKED);
    bool failed = entry_mask(f, l->entry, true) != 0;
    if (unregister && interrupt_owned_by(owner, vector) &&
            interrupt_setup(owner, vector, 0, 0) != 0) failed = true;
    flags_publish(l, X86_MSIX_RETIRED | X86_MSIX_MASKED);
    --f->leases;
    if (failed) quarantine(f);
    if (!f->leases) {
        if (control_set(f, false) != 0) quarantine(f);
        if (!f->quarantine) function_unmap(f);
    } else if (!function_active(f) && control_set(f, false) != 0) {
        quarantine(f);
    }
    kout_str("MSI-X: vector retired until next boot (64-vector capacity)\n");
    return failed || f->quarantine ? -1 : 0;
}

int32_t x86_msix_control(uint32_t op, x86_msix_request_t *req) {
    if (!req || req->reserved0 || req->segment) return -1;
    proc_t *owner = proc_get_proc(get_current_proc());
    if (!owner_live(owner)) return -1;
    msix_lease_t *l;
    if (op == X86_PLATFORM_MSIX_ALLOC) {
        if (allocate(owner, req, &l) != 0) return -1;
    } else {
        if (!req->token || req->token > X86_MSIX_VECTOR_COUNT) return -1;
        l = &leases[req->token - 1u];
        uint32_t flags = lease_flags(l);
        if (!flags || !lease_owned(l, owner) || req->devid != l->devid ||
                req->entry != l->entry || req->vector != X86_MSIX_VECTOR_FIRST + req->token - 1u)
            return -1;
        switch (op) {
        case X86_PLATFORM_MSIX_ARM:
            if (!(flags & X86_MSIX_ALLOCATED) || arm(owner, l) != 0) return -1;
            break;
        case X86_PLATFORM_MSIX_MASK:
            if (!(flags & X86_MSIX_ALLOCATED)) return -1;
            flags_publish(l, (flags & ~X86_MSIX_ARMED) | X86_MSIX_MASKED);
            if (entry_mask(&functions[l->function], l->entry, true) != 0) {
                quarantine(&functions[l->function]);
                return -1;
            }
            break;
        case X86_PLATFORM_MSIX_RELEASE:
            if (release_lease(owner, l, true) != 0) return -1;
            break;
        case X86_PLATFORM_MSIX_STATUS:
            break;
        default:
            return -1;
        }
    }
    x86_msix_request_t output = *req;
    output.token = (uint32_t)(l - leases) + 1u;
    output.vector = X86_MSIX_VECTOR_FIRST + output.token - 1u;
    output.count = l->count;
    output.flags = lease_flags(l);
    output.received = __atomic_load_n(&l->received, __ATOMIC_RELAXED);
    *req = output;
    return 0;
}

int x86_msix_irq_mask(uint32_t vector, bool masked) {
    if (vector < X86_MSIX_VECTOR_FIRST || vector > X86_MSIX_VECTOR_LAST) return -1;
    msix_lease_t *l = &leases[vector - X86_MSIX_VECTOR_FIRST];
    uint32_t flags = lease_flags(l);
    if (!(flags & X86_MSIX_ALLOCATED)) return 0;
    msix_function_t *f = &functions[l->function];
    proc_t *owner = proc_get(l->pid);
    if (f->msi) {
        if (masked) {
            flags_publish(l, flags | X86_MSIX_MASKED);
            if (control_set(f, false) != 0) quarantine(f);
        } else if ((flags & X86_MSIX_ARMED) && !f->quarantine &&
                owner_live(owner) && lease_owned(l, owner) &&
                interrupt_owned_by(owner, vector)) {
            flags_publish(l, flags & ~X86_MSIX_MASKED);
            if (control_set(f, true) != 0) quarantine(f);
        }
        return 0;
    }
    if (!masked && (!(flags & X86_MSIX_ARMED) || f->quarantine ||
            !owner_live(owner) || !lease_owned(l, owner) || !interrupt_owned_by(owner, vector)))
        return 0;
    flags_publish(l, masked ? flags | X86_MSIX_MASKED : flags & ~X86_MSIX_MASKED);
    if (entry_mask(f, l->entry, masked) != 0) quarantine(f);
    return 0;
}

void x86_msix_note_irq(uint32_t vector) {
    if (vector >= X86_MSIX_VECTOR_FIRST && vector <= X86_MSIX_VECTOR_LAST)
        __atomic_fetch_add(&leases[vector - X86_MSIX_VECTOR_FIRST].received, 1,
            __ATOMIC_RELAXED);
}

int32_t interrupt_setup_arch(proc_t *owner, uint32_t irq, ewokos_addr_t entry) {
    if (irq < X86_MSIX_VECTOR_FIRST || irq > X86_MSIX_VECTOR_LAST) return 0;
    msix_lease_t *l = &leases[irq - X86_MSIX_VECTOR_FIRST];
    return owner_live(owner) && lease_owned(l, owner) &&
        (lease_flags(l) & X86_MSIX_ALLOCATED) &&
        (!entry || !functions[l->function].quarantine) ? 0 : -1;
}

void interrupt_release_arch(proc_t *owner) {
    if (!owner || !owner->info.uuid) return;
    for (uint32_t i = 0; i < X86_MSIX_VECTOR_COUNT; ++i)
        if ((lease_flags(&leases[i]) & X86_MSIX_ALLOCATED) && lease_owned(&leases[i], owner))
            (void)release_lease(owner, &leases[i], false);
}

void interrupt_timeout_arch(proc_t *owner, uint32_t irq) {
    (void)irq;
    if (!owner || !owner->info.uuid) return;
    for (uint32_t i = 0; i < X86_MSIX_VECTOR_COUNT; ++i) {
        msix_lease_t *l = &leases[i];
        uint32_t flags = lease_flags(l);
        if (!(flags & X86_MSIX_ALLOCATED) || !lease_owned(l, owner)) continue;
        flags_publish(l, (flags & ~X86_MSIX_ARMED) | X86_MSIX_MASKED);
        msix_function_t *f = &functions[l->function];
        if (entry_mask(f, l->entry, true) != 0) quarantine(f);
    }
    for (uint32_t i = 0; i < FUNCTION_MAX; ++i) {
        msix_function_t *f = &functions[i];
        if (f->used && f->pid == owner->info.pid && f->uuid == owner->info.uuid &&
                control_set(f, false) != 0) quarantine(f);
    }
}
