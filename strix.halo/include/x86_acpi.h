#ifndef X86_ACPI_H
#define X86_ACPI_H

#include <stdint.h>

#define X86_PCI_ECAM_MAX_REGIONS 32u
#define X86_ACPI_TABLE_MAX_BYTES (64u * 1024u)

int x86_acpi_table_validate(const uint8_t *data, uint32_t length,
        const char signature[4]);

typedef struct {
	uint64_t base;
	uint16_t segment;
	uint8_t start_bus;
	uint8_t end_bus;
	uint32_t reserved;
} x86_pci_ecam_region_t;

typedef struct {
	uint32_t count;
	uint32_t reserved;
	x86_pci_ecam_region_t regions[X86_PCI_ECAM_MAX_REGIONS];
} x86_pci_ecam_info_t;

/* A complete readable physical view may expire on the next callback. */
typedef const uint8_t *(*x86_acpi_read_fn)(void *ctx, uint64_t address,
		uint32_t length);

/* Found=0, malformed=-1, absent=-2; failure clears output. */
int x86_acpi_find_table(x86_acpi_read_fn read, void *ctx, uint64_t rsdp,
		const char signature[4], uint64_t *address, uint32_t *length);

/* Failure leaves the complete output unchanged. */
int x86_acpi_parse_mcfg(const uint8_t *data, uint32_t length,
		x86_pci_ecam_info_t *info);

/* MCFG bases address bus zero, not start_bus. */
int x86_pci_ecam_address(const x86_pci_ecam_region_t *region, uint16_t segment,
		uint8_t bus, uint8_t dev, uint8_t fn, uint32_t offset,
		uint64_t *address);

#endif
