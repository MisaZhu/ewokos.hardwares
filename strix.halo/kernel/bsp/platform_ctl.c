/* platform_ctl.c: SYS_PLATFORM_CTL for x86.
 *
 * /bin/reboot sends op 1 (the reset ABI shared by every machine). Without a
 * board implementation the weak default in svc.c answers -1, so this board
 * could not be rebooted from userspace at all. x86 has no PSCI: pulse the
 * 8042 keyboard controller (the classic CPU reset) and fall back to the CF9
 * chipset reset-control port. A successful reset never returns. */
#include <kernel/kernel.h>
#include <kernel/proc.h>
#include <kprintf.h>
#include <kstring.h>
#include <stdint.h>
#include <x86_platform.h>
#include "arch.h"
#include "x86_bootinfo.h"

#define PLATFORM_RESET 1u

bool platform_user_mem_window_ok(ewokos_addr_t address, ewokos_addr_t bytes) {
    if (address > UINT64_MAX - bytes) return false;
    uint64_t end = address + bytes;
    if (address < 0x803B080000ULL && end > 0x803B000000ULL) return false;
    if (address < 0x803C400000ULL && end > 0x803C000000ULL) return false;
    return true;
}

static void wait_8042_input_empty(void) {
    for (int i = 0; i < 100000; i++) {
        if ((inb(0x64) & 0x02) == 0) {
            return;
        }
        io_wait();
    }
}

static void triple_fault_reset(void) {
    struct __attribute__((packed)) {
        uint16_t limit;
        uint64_t base;
    } idtr = {0, 0};
    __asm__ volatile("cli");
    __asm__ volatile("lidt %0" : : "m"(idtr));
    __asm__ volatile("int3");
    __asm__ volatile("ud2");
    for (;;) {
        __asm__ volatile("hlt");
    }
}

static void do_reset(void) {
    kout_str("x86: reset\n");
    /* Prefer a full chipset reset so PCIe endpoints (including NVMe) are
     * reset with the platform. FADT on this board describes CF9 with reset
     * value 0x06; try that first, then the Linux cold 0x02/0x0E sequence. */
    outb(0xCF9, 0x06);
    for (int i = 0; i < 1000000; i++) {
        io_wait();
    }
    uint8_t cf9 = inb(0xCF9) & (uint8_t)~0x0Eu;
    outb(0xCF9, (uint8_t)(cf9 | 0x02u));
    io_wait();
    outb(0xCF9, (uint8_t)(cf9 | 0x0Eu));
    for (int i = 0; i < 1000000; i++) {
        io_wait();
    }
    /* Fallbacks: 8042 CPU reset, then warm chipset reset, then triple fault. */
    wait_8042_input_empty();
    outb(0x64, 0xFE);
    for (int i = 0; i < 1000000; i++) {
        io_wait();
    }
    outb(0xCF9, 0x06);
    for (int i = 0; i < 1000000; i++) {
        io_wait();
    }
    triple_fault_reset();
}

static ewokos_addr_t acpi_table_read(ewokos_addr_t argument, ewokos_addr_t size) {
    if (size != sizeof(x86_acpi_table_request_t) ||
            !user_write_ok(get_current_proc(), argument, size)) return (ewokos_addr_t)-1;
    x86_acpi_table_request_t request;
    memcpy(&request, (const void *)argument, sizeof(request));
    if (request.reserved != 0 || request.capacity > X86_ACPI_TABLE_MAX_BYTES)
        return (ewokos_addr_t)-1;
    const uint8_t *data = NULL;
    uint32_t length = 0;
    if (x86_acpi_get_table(request.table, &data, &length) != 0) return (ewokos_addr_t)-1;
    if (request.capacity == 0) {
        if (request.data != 0) return (ewokos_addr_t)-1;
    } else {
        if (request.capacity < length || request.data > UINT64_MAX - length ||
                !user_write_ok(get_current_proc(), (ewokos_addr_t)request.data, length))
            return (ewokos_addr_t)-1;
        if (request.data < argument + size && argument < request.data + length)
            return (ewokos_addr_t)-1;
        memcpy((void *)(uintptr_t)request.data, data, length);
    }
    request.length = length;
    memcpy((void *)argument, &request, sizeof(request));
    return 0;
}

static ewokos_addr_t msix_control(uint32_t operation, ewokos_addr_t argument,
        ewokos_addr_t size) {
    if (size != sizeof(x86_msix_request_t) ||
            !user_read_ok(get_current_proc(), argument, size) ||
            !user_write_ok(get_current_proc(), argument, size)) return (ewokos_addr_t)-1;
    x86_msix_request_t request;
    memcpy(&request, (const void *)argument, sizeof(request));
    if (x86_msix_control(operation, &request) != 0) return (ewokos_addr_t)-1;
    memcpy((void *)argument, &request, sizeof(request));
    return 0;
}

ewokos_addr_t platform_control_arch(ewokos_addr_t op, ewokos_addr_t arg,
        ewokos_addr_t size) {
    switch (op) {
    case PLATFORM_RESET:
        do_reset();
        break;
    case X86_PLATFORM_KMSG_READ:
        if (size > X86_KMSG_MAX_BYTES)
            return (ewokos_addr_t)-1;
        if (size == 0)
            return 0;
        if (!user_write_ok(get_current_proc(), arg, size))
            return (ewokos_addr_t)-1;
        return kout_log_read((char*)arg, (uint32_t)size);
    case X86_PLATFORM_MSIX_ALLOC:
    case X86_PLATFORM_MSIX_ARM:
    case X86_PLATFORM_MSIX_MASK:
    case X86_PLATFORM_MSIX_RELEASE:
    case X86_PLATFORM_MSIX_STATUS:
        return msix_control((uint32_t)op, arg, size);
    case X86_PLATFORM_ACPI_TABLE_READ:
        return acpi_table_read(arg, size);
    case X86_PLATFORM_IOMMU_SNAPSHOT:
        if (size != sizeof(x86_iommu_snapshot_t) ||
                !user_write_ok(get_current_proc(), arg, size)) return (ewokos_addr_t)-1;
        return (ewokos_addr_t)x86_iommu_get_boot_snapshot((x86_iommu_snapshot_t *)arg);
    case X86_PLATFORM_PHYS_RAM_CHECK:
        return (ewokos_addr_t)x86_physical_ram_check(arg, size);
    case X86_PLATFORM_ECAM_INFO:
        if (size != sizeof(x86_pci_ecam_info_t) ||
                !user_write_ok(get_current_proc(), arg, size))
            return (ewokos_addr_t)-1;
        return (ewokos_addr_t)x86_pci_ecam_get_info((x86_pci_ecam_info_t *)arg);
    case X86_PLATFORM_PCI_READ32:
    case X86_PLATFORM_PCI_WRITE8:
    case X86_PLATFORM_PCI_WRITE16:
    case X86_PLATFORM_PCI_WRITE32:
        if ((arg & ~(ewokos_addr_t)0x00FFFFFFu) != 0 ||
                ((op == X86_PLATFORM_PCI_READ32 || op == X86_PLATFORM_PCI_WRITE32) && (arg & 3u)) ||
                (op == X86_PLATFORM_PCI_WRITE16 && (arg & 1u)))
            return (ewokos_addr_t)-1;
        /* SYS_PLATFORM_CTL holds the kernel lock across both port accesses. */
        outl(0xCF8, 0x80000000u | ((uint32_t)arg & ~3u));
        if (op == X86_PLATFORM_PCI_READ32)
            return inl(0xCFC);
        if (op == X86_PLATFORM_PCI_WRITE8)
            outb(0xCFC + (arg & 3u), (uint8_t)size);
        else if (op == X86_PLATFORM_PCI_WRITE16)
            outw(0xCFC + (arg & 2u), (uint16_t)size);
        else
            outl(0xCFC, (uint32_t)size);
        return 0;
    }
    return (ewokos_addr_t)-1;
}
