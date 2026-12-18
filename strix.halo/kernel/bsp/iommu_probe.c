#include <x86_iommu.h>
#include <x86_acpi_tables.h>
#include <stddef.h>

#define IOMMU_APERTURE UINT64_C(0x4000)
#define DTE_ROOT_MASK UINT64_C(0x000ffffffffff000)
#define DTE_IRQ_ROOT_MASK UINT64_C(0x000fffffffffffc0)
#define DTE_SIZE_MASK UINT64_C(0x1ff)

static void clear_bytes(void *object, size_t length) {
	uint8_t *p = object;
	for (size_t i = 0; i < length; ++i)
		p[i] = 0;
}

static void copy_bytes(void *destination, const void *source, size_t length) {
	uint8_t *d = destination;
	const uint8_t *s = source;
	for (size_t i = 0; i < length; ++i)
		d[i] = s[i];
}

static int unit_type(uint8_t type) {
	return type == 0x10 || type == 0x11 || type == 0x40;
}

static void describe_sample(const x86_iommu_state_t *description,
		x86_iommu_state_t *sample) {
	clear_bytes(sample, sizeof(*sample));
	sample->segment = description->segment;
	sample->devid = description->devid;
	sample->ivhd_type = description->ivhd_type;
	sample->capability_offset = description->capability_offset;
	sample->base = description->base;
	sample->table_efr = description->table_efr;
	sample->table_efr2 = description->table_efr2;
	if (description->ivhd_type == 0x11 || description->ivhd_type == 0x40)
		sample->flags = X86_IOMMU_EFR_TABLE_PRESENT;
}

static int read_pci(const x86_iommu_reader_t *reader, void *context,
		x86_iommu_state_t *sample, uint32_t offset, uint32_t *raw) {
	uint32_t value = 0;
	if (reader->pci32(context, sample->segment, sample->devid, offset, &value) != 0) {
		sample->error |= X86_IOMMU_ERROR_PCI_CALLBACK;
		return -1;
	}
	*raw = value;
	if (value == UINT32_MAX)
		sample->flags |= X86_IOMMU_ALL_ONES;
	return 0;
}

static int verify_pci(const x86_iommu_reader_t *reader, void *context,
		x86_iommu_state_t *sample) {
	uint32_t cap = sample->capability_offset;
	if (read_pci(reader, context, sample, 0, &sample->pci_identity) != 0 ||
			read_pci(reader, context, sample, 8, &sample->pci_class) != 0 ||
			read_pci(reader, context, sample, cap, &sample->pci_cap) != 0 ||
			read_pci(reader, context, sample, cap + 4u, &sample->pci_base_low) != 0 ||
			read_pci(reader, context, sample, cap + 8u, &sample->pci_base_high) != 0)
		return -1;

	uint32_t vendor = sample->pci_identity & 0xffffu;
	uint32_t device = sample->pci_identity >> 16;
	if (vendor != 0x1022u || device == 0 || device == 0xffffu)
		sample->error |= X86_IOMMU_ERROR_IDENTITY;
	if (sample->pci_identity == 0 || sample->pci_identity == UINT32_MAX ||
			vendor == 0xffffu || device == 0 || device == 0xffffu)
		sample->error |= X86_IOMMU_ERROR_NO_CONFIG;
	if ((sample->pci_class >> 8) != 0x080600u)
		sample->error |= X86_IOMMU_ERROR_CLASS;
	if ((sample->pci_cap & 0xffu) != 0x0fu)
		sample->error |= X86_IOMMU_ERROR_CAPABILITY;

	/* cap base bit 0 is a write lock; QEMU maps fed80000 with that bit clear. */
	uint64_t base = (((uint64_t)sample->pci_base_high << 32) |
		(uint64_t)sample->pci_base_low) & ~(IOMMU_APERTURE - 1u);
	if (base != sample->base)
		sample->error |= X86_IOMMU_ERROR_BASE_CONFLICT;
	if (sample->error) {
		if (sample->flags & X86_IOMMU_ALL_ONES)
			sample->error |= X86_IOMMU_ERROR_ALL_ONES;
		return -1;
	}
	sample->flags |= X86_IOMMU_PCI_VERIFIED;
	return 0;
}

static int read_mmio(const x86_iommu_reader_t *reader, void *context,
		x86_iommu_state_t *sample, uint64_t offset, uint64_t *raw) {
	uint64_t value = 0;
	if (offset > IOMMU_APERTURE - sizeof(value) ||
			sample->base > UINT64_MAX - IOMMU_APERTURE) {
		sample->error |= X86_IOMMU_ERROR_NO_CONFIG;
		return -1;
	}
	if (reader->mmio64(context, sample->base + offset, &value) != 0) {
		sample->error |= X86_IOMMU_ERROR_MMIO_CALLBACK;
		return -1;
	}
	*raw = value;
	if (value == UINT64_MAX) {
		sample->flags |= X86_IOMMU_ALL_ONES;
		if (offset == 0x18 || offset == 0x30)
			sample->error |= X86_IOMMU_ERROR_ALL_ONES;
	}
	return 0;
}

int x86_iommu_sample_unit(const x86_iommu_state_t *description,
		const x86_iommu_reader_t *reader, void *context,
		x86_iommu_state_t *sample) {
	if (!description || !reader || !sample)
		return -1;
	x86_iommu_state_t result;
	describe_sample(description, &result);
	int outcome = -1;
	if (!unit_type(result.ivhd_type) || !result.base ||
			(result.base & (IOMMU_APERTURE - 1u)) ||
			result.base > UINT64_MAX - IOMMU_APERTURE ||
			(result.capability_offset & 3u) || result.capability_offset > 0xff4u) {
		result.error = X86_IOMMU_ERROR_NO_CONFIG;
		goto publish;
	}
	if (!reader->pci32 || !reader->mmio64) {
		if (!reader->pci32)
			result.error |= X86_IOMMU_ERROR_PCI_CALLBACK;
		if (!reader->mmio64)
			result.error |= X86_IOMMU_ERROR_MMIO_CALLBACK;
		goto publish;
	}
	if (verify_pci(reader, context, &result) != 0)
		goto publish;

	uint64_t control_after = 0, table_after = 0;
	/* bracket the firmware-owned control/table without taking ownership or writing. */
	if (read_mmio(reader, context, &result, 0x18, &result.control) != 0 ||
			read_mmio(reader, context, &result, 0, &result.device_table) != 0 ||
			read_mmio(reader, context, &result, 0x08, &result.command_buffer) != 0 ||
			read_mmio(reader, context, &result, 0x10, &result.event_buffer) != 0 ||
			read_mmio(reader, context, &result, 0x2020, &result.status) != 0 ||
			read_mmio(reader, context, &result, 0x30, &result.efr) != 0 ||
			read_mmio(reader, context, &result, 0x1a0, &result.efr2) != 0 ||
			read_mmio(reader, context, &result, 0x18, &control_after) != 0)
		goto publish;
	if (result.control != control_after)
		result.flags |= X86_IOMMU_UNSTABLE;
	if (read_mmio(reader, context, &result, 0, &table_after) != 0)
		goto publish;
	if (result.device_table != table_after)
		result.flags |= X86_IOMMU_UNSTABLE;
	result.flags |= X86_IOMMU_MMIO_SAMPLED;
	if (result.flags & X86_IOMMU_EFR_TABLE_PRESENT) {
		if (result.efr == description->table_efr && result.efr2 == description->table_efr2)
			result.flags |= X86_IOMMU_EFR_TABLE_MATCH;
		else
			result.flags |= X86_IOMMU_EFR_TABLE_MISMATCH;
	}
	outcome = result.error ? -1 : 0;

publish:
	copy_bytes(sample, &result, sizeof(result));
	return outcome;
}

int x86_iommu_capture(const uint8_t *ivrs, uint32_t length,
		const x86_iommu_reader_t *reader, void *context,
		x86_iommu_snapshot_t *snapshot) {
	if (!reader || !reader->pci32 || !reader->mmio64 || !snapshot)
		return -1;
	int validation = x86_ivrs_validate(ivrs, length);
	if (validation == -1)
		return -1;
	x86_iommu_snapshot_t result;
	clear_bytes(&result, sizeof(result));
	result.version = X86_IOMMU_SNAPSHOT_VERSION;
	if (validation == -2)
		result.flags = X86_IOMMU_SNAPSHOT_UNSUPPORTED_IVRS;

	uint32_t cursor = 0;
	for (;;) {
		x86_ivrs_block_t block;
		int next = x86_ivrs_next_block(ivrs, length, &cursor, &block);
		if (next == 1)
			break;
		if (next != 0)
			return -1;
		if (!unit_type(block.type))
			continue;
		uint32_t index = 0;
		while (index < result.count &&
				(result.units[index].segment != block.segment ||
				 result.units[index].devid != block.device_id))
			++index;
		if (index == result.count) {
			if (result.count == X86_IOMMU_MAX_UNITS)
				return -1;
			++result.count;
		}
		x86_iommu_state_t *unit = &result.units[index];
		if (unit->ivhd_type && (unit->base != block.base ||
				unit->capability_offset != block.capability_offset))
			unit->error |= X86_IOMMU_ERROR_BASE_CONFLICT;
		if (!unit->ivhd_type || block.type > unit->ivhd_type) {
			unit->segment = block.segment;
			unit->devid = block.device_id;
			unit->ivhd_type = block.type;
			unit->capability_offset = block.capability_offset;
			unit->base = block.base;
			unit->table_efr = block.efr;
			unit->table_efr2 = block.efr2;
		}
	}

	/* finish selection before callbacks, including overflow and late malformed input. */
	for (uint32_t i = 0; i < result.count; ++i) {
		x86_iommu_state_t sampled;
		if (result.units[i].error) {
			describe_sample(&result.units[i], &sampled);
			sampled.error = result.units[i].error;
		} else {
			(void)x86_iommu_sample_unit(&result.units[i], reader, context, &sampled);
		}
		copy_bytes(&result.units[i], &sampled, sizeof(sampled));
	}
	copy_bytes(snapshot, &result, sizeof(result));
	return validation;
}

int x86_iommu_dte_location(uint64_t device_table, uint16_t requester,
		uint64_t *page, uint32_t *offset) {
	if (!page || !offset || (device_table & ~(DTE_ROOT_MASK | DTE_SIZE_MASK)))
		return -1;
	uint64_t base = device_table & DTE_ROOT_MASK;
	uint64_t bytes = ((device_table & DTE_SIZE_MASK) + 1u) * UINT64_C(4096);
	uint64_t displacement = (uint64_t)requester * 32u;
	if (!base || bytes > UINT64_C(0x200000) || base > UINT64_MAX - bytes ||
			displacement > bytes - 32u || base > UINT64_MAX - displacement)
		return -1;
	uint64_t address = base + displacement;
	uint64_t physical_page = address & ~UINT64_C(0xfff);
	uint32_t in_page = (uint32_t)(address & UINT64_C(0xfff));
	if (in_page > 4064u || (in_page & 31u))
		return -1;
	*page = physical_page;
	*offset = in_page;
	return 0;
}

static uint64_t little64(const uint8_t *data) {
	uint64_t value = 0;
	for (uint32_t i = 0; i < 8; ++i)
		value |= (uint64_t)data[i] << (8u * i);
	return value;
}

int x86_iommu_decode_dte(const uint8_t data[32], x86_iommu_dte_t *dte) {
	if (!data || !dte)
		return -1;
	x86_iommu_dte_t result;
	clear_bytes(&result, sizeof(result));
	for (uint32_t i = 0; i < 4; ++i)
		result.words[i] = little64(data + 8u * i);
	uint64_t host = result.words[0], irq = result.words[2];
	result.host_root = host & DTE_ROOT_MASK;
	result.irq_root = irq & DTE_IRQ_ROOT_MASK;
	result.domain = (uint32_t)(result.words[1] & 0xffffu);
	result.mode = (uint32_t)((host >> 9) & 7u);
	result.valid = (uint32_t)(host & 1u);
	result.translation_valid = (uint32_t)((host >> 1) & 1u);
	result.read = (uint32_t)((host >> 61) & 1u);
	result.write = (uint32_t)((host >> 62) & 1u);
	result.irq_table_enable = (uint32_t)(irq & 1u);
	result.irq_control = (uint32_t)((irq >> 60) & 3u);
	copy_bytes(dte, &result, sizeof(result));
	return 0;
}
