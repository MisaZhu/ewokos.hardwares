#ifndef X86_IOMMU_H
#define X86_IOMMU_H

#include <stdint.h>

#define X86_IOMMU_MAX_UNITS 32u
#define X86_IOMMU_SNAPSHOT_VERSION 1u

enum x86_iommu_snapshot_flags {
	X86_IOMMU_SNAPSHOT_UNSUPPORTED_IVRS = 1u << 0
};

/* Observations only: none of these flags grants DMA isolation or IRQ readiness. */
enum x86_iommu_state_flags {
	X86_IOMMU_PCI_VERIFIED = 1u << 0,
	X86_IOMMU_MMIO_SAMPLED = 1u << 1,
	X86_IOMMU_UNSTABLE = 1u << 2,
	X86_IOMMU_EFR_TABLE_PRESENT = 1u << 3,
	X86_IOMMU_EFR_TABLE_MATCH = 1u << 4,
	X86_IOMMU_ALL_ONES = 1u << 5,
	X86_IOMMU_EFR_TABLE_MISMATCH = 1u << 6
};

/* Bitmask diagnostics; ALL_ONES is an error for control/EFR or invalid PCI data. */
enum x86_iommu_errors {
	X86_IOMMU_ERROR_NONE = 0,
	X86_IOMMU_ERROR_NO_CONFIG = 1u << 0,
	X86_IOMMU_ERROR_IDENTITY = 1u << 1,
	X86_IOMMU_ERROR_CLASS = 1u << 2,
	X86_IOMMU_ERROR_CAPABILITY = 1u << 3,
	X86_IOMMU_ERROR_BASE_CONFLICT = 1u << 4,
	X86_IOMMU_ERROR_PCI_CALLBACK = 1u << 5,
	X86_IOMMU_ERROR_MMIO_CALLBACK = 1u << 6,
	X86_IOMMU_ERROR_ALL_ONES = 1u << 7
};

typedef struct {
	uint16_t segment, devid;
	uint8_t ivhd_type, reserved0;
	uint16_t capability_offset;
	uint32_t flags, error, pci_identity, pci_class, pci_cap, pci_base_low, pci_base_high;
	uint64_t base, control, status, device_table, command_buffer, event_buffer, efr, efr2, table_efr, table_efr2;
} x86_iommu_state_t;

typedef struct {
	uint32_t version, count, flags, reserved;
	x86_iommu_state_t units[X86_IOMMU_MAX_UNITS];
} x86_iommu_snapshot_t;

/* Read-only callbacks return 0/-1. The adapter must map/qualify each physical range. */
typedef struct {
	int (*pci32)(void *context, uint16_t segment, uint16_t devid,
			uint32_t offset, uint32_t *value);
	int (*mmio64)(void *context, uint64_t address, uint64_t *value);
} x86_iommu_reader_t;

/* 0/-2 publishes bounded observations; -1 preserves output, and unit errors never imply readiness. */
int x86_iommu_capture(const uint8_t *ivrs, uint32_t length,
		const x86_iommu_reader_t *reader, void *context,
		x86_iommu_snapshot_t *snapshot);

/* table_efr fields preserve IVRS images separately from sampled EFR; check errors and stability. */
int x86_iommu_sample_unit(const x86_iommu_state_t *description,
		const x86_iommu_reader_t *reader, void *context,
		x86_iommu_state_t *sample);

/* Pure location arithmetic; neither maps nor reads a DTE. Failure changes neither output. */
int x86_iommu_dte_location(uint64_t device_table, uint16_t requester,
		uint64_t *page, uint32_t *offset);

/* A 32-byte little-endian DTE decoded as configured fields, not effective DMA/IRQ routing. */
typedef struct {
	uint64_t words[4], host_root, irq_root;
	uint32_t domain, mode, valid, translation_valid, read, write, irq_table_enable, irq_control;
} x86_iommu_dte_t;

int x86_iommu_decode_dte(const uint8_t data[32], x86_iommu_dte_t *dte);

#endif
