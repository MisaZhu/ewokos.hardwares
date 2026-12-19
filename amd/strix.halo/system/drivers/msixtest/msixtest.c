/* QEMU ivshmem-doorbell only: no DMA, software IRQs, or NVMe ownership. */
#include <x86_msix.h>
#include <bsp/x86_pio.h>
#include <ewoksys/interrupt.h>
#include <ewoksys/syscall.h>
#include <stdint.h>
#include <stdio.h>
#include <time.h>
#include <unistd.h>

#define IVSHMEM_ID 0x11101af4u
#define PCI_MEMORY 0x0002u
#define PCI_MASTER 0x0004u
#define PCI_INTX_DISABLE 0x0400u
#define MSIX_ENABLE 0x8000u
#define TEST_ENTRIES 2u

_Static_assert(sizeof(x86_msix_request_t) == 32, "public MSI-X request ABI");

typedef struct {
    x86_msix_request_t lease;
    interrupt_handler_t registration;
    volatile uint32_t callbacks;
    unsigned index;
    int allocated;
} test_entry_t;

static test_entry_t entries[TEST_ENTRIES];
static volatile int failed;
static uint8_t pci_bus, pci_dev, pci_fn, msix_cap;

static void fail(const char *reason, unsigned index) {
    failed = 1;
    printf("MSIX_FAIL %s index=%u\n", reason, index);
    fflush(stdout);
}

static int control(uint32_t operation, test_entry_t *entry) {
    return syscall3(SYS_PLATFORM_CTL, operation,
            (ewokos_addr_t)&entry->lease, sizeof(entry->lease)) == 0 ? 0 : -1;
}

static void callback(uint32_t vector, ewokos_addr_t data) {
    test_entry_t *entry;
    if (data == (ewokos_addr_t)&entries[0])
        entry = &entries[0];
    else if (data == (ewokos_addr_t)&entries[1])
        entry = &entries[1];
    else {
        fail("callback data identity", TEST_ENTRIES);
        return;
    }
    if (failed)
        return;
    if (!entry->allocated || entry->index >= TEST_ENTRIES ||
            entry != &entries[entry->index] || entry->lease.entry != entry->index ||
            vector != entry->lease.vector) {
        fail("callback vector/data mismatch", entry->index);
        return;
    }
    /* Leave the other physical vector pending in this same process. */
    if (entry->index == 0 && entry->callbacks == 0 && usleep(20000) != 0) {
        fail("callback hold usleep", entry->index);
        return;
    }
    ++entry->callbacks;
    printf("MSIX_CALLBACK index=%u vector=%u count=%u\n", entry->index,
            vector, (unsigned)entry->callbacks);
    fflush(stdout);
    /* ewoksys's wrapper performs SYS_INTR_END after this returns. */
}

static uint32_t pci_read(uint8_t offset) {
    return x86_pci_read32(pci_bus, pci_dev, pci_fn, offset);
}

static int set_command(uint16_t command) {
    if (syscall3(SYS_PLATFORM_CTL, X86_PLATFORM_PCI_WRITE16,
                x86_pci_cfg_address(pci_bus, pci_dev, pci_fn, 4), command) != 0)
        return -1;
    uint32_t after = pci_read(4);
    return after != UINT32_MAX && (uint16_t)after == command ? 0 : -1;
}

static int find_device(void) {
    unsigned matches = 0;
    for (unsigned bus = 0; bus < 256; ++bus) {
        for (unsigned dev = 0; dev < 32; ++dev) {
            uint32_t id = x86_pci_read32(bus, dev, 0, 0);
            if ((id & 0xffffu) == 0xffffu || !id)
                continue;
            uint32_t header = x86_pci_read32(bus, dev, 0, 0x0c);
            if (header == UINT32_MAX)
                return -1;
            unsigned functions = header & (1u << 23) ? 8 : 1;
            for (unsigned fn = 0; fn < functions; ++fn) {
                if (fn)
                    id = x86_pci_read32(bus, dev, fn, 0);
                if (id != IVSHMEM_ID)
                    continue;
                ++matches;
                pci_bus = bus;
                pci_dev = dev;
                pci_fn = fn;
            }
        }
    }
    return matches == 1 ? 0 : -1;
}

static int find_capability(void) {
    uint32_t status = pci_read(4), header = pci_read(0x0c);
    uint32_t pointer = pci_read(0x34);
    uint64_t visited = 0;
    if (status == UINT32_MAX || !(status & (1u << 20)) ||
            header == UINT32_MAX || ((header >> 16) & 0x7fu) != 0 ||
            pointer == UINT32_MAX)
        return -1;
    pointer &= 0xffu;
    while (pointer) {
        if (pointer < 0x40 || pointer > 0xfc || (pointer & 3u))
            return -1;
        uint64_t bit = UINT64_C(1) << ((pointer - 0x40) / 4);
        if (visited & bit)
            return -1;
        visited |= bit;
        uint32_t cap = pci_read(pointer);
        if (cap == UINT32_MAX)
            return -1;
        if ((cap & 0xffu) == 0x11u) {
            if (msix_cap || pointer > 0xf4 || (cap >> 16) & MSIX_ENABLE ||
                    ((cap >> 16) & 0x7ffu) + 1u != TEST_ENTRIES)
                return -1;
            msix_cap = pointer;
        }
        pointer = (cap >> 8) & 0xffu;
    }
    if (!msix_cap)
        return -1;
    /* ivshmem: BAR0 registers, BAR1 MSI-X table; no BAR sizing writes. */
    uint32_t table = pci_read(msix_cap + 4), bar = pci_read(0x14);
    return table != UINT32_MAX && (table & 7u) == 1u &&
        bar != UINT32_MAX && (bar & ~15u) && !(bar & 1u) ? 0 : -1;
}

static int now_us(uint64_t *value) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0 || ts.tv_sec < 0 ||
            ts.tv_nsec < 0 || ts.tv_nsec >= 1000000000L)
        return -1;
    *value = (uint64_t)ts.tv_sec * UINT64_C(1000000) + ts.tv_nsec / 1000;
    return 0;
}

int main(int argc, char **argv) {
    uint16_t original_command = 0;
    int command_changed = 0, candidate = 0;
    uint64_t start, now, hardware[TEST_ENTRIES] = {0, 0};
    uint32_t counts[TEST_ENTRIES] = {0, 0};
    (void)argv;
    if (setvbuf(stdout, NULL, _IONBF, 0) != 0) {
        fail("stdout buffering", TEST_ENTRIES);
        goto cleanup;
    }
    if (argc != 1) {
        fail("no arguments accepted", TEST_ENTRIES);
        goto cleanup;
    }
    if (find_device() != 0) {
        fail("unique 1af4:1110 required (root PCI access)", TEST_ENTRIES);
        goto cleanup;
    }
    if (find_capability() != 0) {
        fail("inactive two-entry ivshmem BAR1 MSI-X required", TEST_ENTRIES);
        goto cleanup;
    }
    uint32_t command = pci_read(4);
    if (command == UINT32_MAX) {
        fail("PCI command unavailable", TEST_ENTRIES);
        goto cleanup;
    }
    original_command = (uint16_t)command;
    command_changed = 1; /* Even a failed write/readback needs restoration. */
    uint16_t test_command = (original_command | PCI_MEMORY | PCI_INTX_DISABLE) & ~PCI_MASTER;
    printf("msixtest: PCI command before=0x%04x test=0x%04x; BME disabled for the no-DMA fixture\n",
            (unsigned)original_command, (unsigned)test_command);
    if (set_command(test_command) != 0) {
        fail("PCI MSE/INTx-disable readback", TEST_ENTRIES);
        goto cleanup;
    }
    for (unsigned i = 0; i < TEST_ENTRIES; ++i) {
        test_entry_t *e = &entries[i];
        e->index = i;
        e->lease.segment = 0;
        e->lease.devid = ((uint16_t)pci_bus << 8) | ((uint16_t)pci_dev << 3) | pci_fn;
        e->lease.entry = i;
        if (control(X86_PLATFORM_MSIX_ALLOC, e) != 0) {
            fail("ALLOC", i);
            goto cleanup;
        }
        e->allocated = 1;
        if (!e->lease.token || e->lease.count != TEST_ENTRIES ||
                e->lease.vector < X86_MSIX_VECTOR_FIRST || e->lease.vector > X86_MSIX_VECTOR_LAST ||
                (e->lease.flags & (X86_MSIX_ALLOCATED | X86_MSIX_MASKED)) !=
                    (X86_MSIX_ALLOCATED | X86_MSIX_MASKED) ||
                (e->lease.flags & (X86_MSIX_ARMED | X86_MSIX_RETIRED)) ||
                (i && (e->lease.vector == entries[0].lease.vector ||
                       e->lease.token == entries[0].lease.token))) {
            fail("ALLOC response/unique lease", i);
            goto cleanup;
        }
        e->registration.handler = callback;
        e->registration.data = (ewokos_addr_t)e;
        if (sys_interrupt_setup(e->lease.vector, &e->registration) != 0) {
            fail("sys_interrupt_setup", i);
            goto cleanup;
        }
    }
    for (unsigned i = 0; i < TEST_ENTRIES; ++i) {
        if (control(X86_PLATFORM_MSIX_ARM, &entries[i]) != 0 ||
                (entries[i].lease.flags & (X86_MSIX_ALLOCATED | X86_MSIX_ARMED)) !=
                    (X86_MSIX_ALLOCATED | X86_MSIX_ARMED) ||
                (entries[i].lease.flags & (X86_MSIX_MASKED | X86_MSIX_RETIRED))) {
            fail("ARM (registration/IOMMU early+current off/DeviceTable=0 gate)", i);
            goto cleanup;
        }
    }
    if (now_us(&start) != 0) {
        fail("monotonic clock", TEST_ENTRIES);
        goto cleanup;
    }
    printf("MSIX_READY vector0=%u vector1=%u\n", entries[0].lease.vector, entries[1].lease.vector);
    while (!failed) {
        if (entries[0].callbacks >= 2 && entries[1].callbacks >= 2) {
            candidate = 1;
            break;
        }
        if (now_us(&now) != 0 || now < start) {
            fail("monotonic clock", TEST_ENTRIES);
            goto cleanup;
        }
        if (now - start >= UINT64_C(5000000)) {
            fail("real interrupt timeout (5 seconds)", TEST_ENTRIES);
            goto cleanup;
        }
        if (usleep(1000) != 0) {
            fail("driver loop usleep", TEST_ENTRIES);
            goto cleanup;
        }
    }
cleanup:
    for (unsigned i = 0; i < TEST_ENTRIES; ++i) {
        if (entries[i].allocated && (control(X86_PLATFORM_MSIX_MASK, &entries[i]) != 0 ||
                    !(entries[i].lease.flags & X86_MSIX_MASKED)))
            fail("cleanup MASK", i);
    }
    if (candidate && !failed) {
        for (unsigned i = 0; i < TEST_ENTRIES; ++i) {
            counts[i] = entries[i].callbacks;
            if (control(X86_PLATFORM_MSIX_STATUS, &entries[i]) != 0) {
                fail("STATUS", i);
                continue;
            }
            hardware[i] = entries[i].lease.received;
            if (counts[i] < 2 || hardware[i] == 0 || hardware[i] < counts[i])
                fail("STATUS physical IRQ counter/callback counts", i);
        }
    }
    for (unsigned i = 0; i < TEST_ENTRIES; ++i) {
        if (!entries[i].allocated)
            continue;
        if (control(X86_PLATFORM_MSIX_RELEASE, &entries[i]) != 0 ||
                !(entries[i].lease.flags & X86_MSIX_RETIRED) ||
                (entries[i].lease.flags & X86_MSIX_ALLOCATED))
            fail("cleanup RELEASE", i);
        else
            entries[i].allocated = 0;
    }
    if (msix_cap) {
        uint32_t cap = pci_read(msix_cap);
        if (cap == UINT32_MAX || (cap & 0xffu) != 0x11u ||
                ((cap >> 16) & MSIX_ENABLE))
            fail("cleanup function MSI-X still enabled/unreadable", TEST_ENTRIES);
    }
    if (command_changed && set_command(original_command) != 0)
        fail("cleanup PCI command restoration", TEST_ENTRIES);
    if (candidate && !failed && !entries[0].allocated && !entries[1].allocated) {
        printf("MSIX_PASS counts=%u/%u hardware=%llu/%llu\n", counts[0], counts[1],
                (unsigned long long)hardware[0], (unsigned long long)hardware[1]);
        return 0;
    }
    return 1;
}
