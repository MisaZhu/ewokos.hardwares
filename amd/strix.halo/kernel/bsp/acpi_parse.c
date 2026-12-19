#include <x86_acpi.h>

#define ACPI_HEADER_SIZE 36u
#define ACPI_TABLE_MAX_SIZE (64u * 1024u)
#define ACPI_RSDP_MAX_SIZE 4096u
#define MCFG_HEADER_SIZE 44u
#define MCFG_ENTRY_SIZE 16u
#define ECAM_BUS_SIZE (UINT64_C(1) << 20)

static uint16_t read_le16(const uint8_t *p) {
	return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t read_le32(const uint8_t *p) {
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
		((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint64_t read_le64(const uint8_t *p) {
	return (uint64_t)read_le32(p) | ((uint64_t)read_le32(p + 4) << 32);
}

static int matches(const uint8_t *p, const char *signature, uint32_t length) {
	for (uint32_t i = 0; i < length; ++i) {
		if (p[i] != (uint8_t)signature[i])
			return 0;
	}
	return 1;
}

static int checksum_ok(const uint8_t *p, uint32_t length) {
	uint8_t sum = 0;
	for (uint32_t i = 0; i < length; ++i)
		sum = (uint8_t)(sum + p[i]);
	return sum == 0;
}

int x86_acpi_table_validate(const uint8_t *data, uint32_t length,
        const char signature[4]) {
    if (!data || !signature || length < ACPI_HEADER_SIZE || length > X86_ACPI_TABLE_MAX_BYTES ||
            !matches(data, signature, 4) || read_le32(data + 4) != length ||
            !checksum_ok(data, length)) return -1;
    return 0;
}

static const uint8_t *read_view(x86_acpi_read_fn read, void *ctx,
		uint64_t address, uint32_t length) {
	/* Require a representable exclusive end before invoking the mapper. */
	if (address == 0 || length == 0 || address > UINT64_MAX - length)
		return 0;
	return read(ctx, address, length);
}

static const uint8_t *read_table(x86_acpi_read_fn read, void *ctx,
		uint64_t address, const char *signature, uint32_t *length) {
	const uint8_t *p = read_view(read, ctx, address, ACPI_HEADER_SIZE);
	if (!p || (signature && !matches(p, signature, 4)))
		return 0;
	uint32_t size = read_le32(p + 4);
	if (size < ACPI_HEADER_SIZE || size > ACPI_TABLE_MAX_SIZE)
		return 0;

	/* The header view is no longer usable after this read. */
	p = read_view(read, ctx, address, size);
	if (!p || read_le32(p + 4) != size ||
			(signature && !matches(p, signature, 4)) || !checksum_ok(p, size))
		return 0;
	*length = size;
	return p;
}

static int search_root(x86_acpi_read_fn read, void *ctx, uint64_t root,
		const char *root_signature, uint32_t entry_size,
		const char signature[4], uint64_t *address, uint32_t *length) {
	uint32_t root_length;
	if (!read_table(read, ctx, root, root_signature, &root_length) ||
			(root_length - ACPI_HEADER_SIZE) % entry_size != 0)
		return -1;

	int result = -2;
	for (uint32_t offset = ACPI_HEADER_SIZE; offset < root_length;
			offset += entry_size) {
		/* Reacquire just this entry: a leaf read may reuse the root window. */
		const uint8_t *entry = read_view(read, ctx, root + offset, entry_size);
		if (!entry) {
			result = -1;
			continue;
		}
		uint64_t leaf = entry_size == 8 ? read_le64(entry) : read_le32(entry);
		uint32_t leaf_length;
		const uint8_t *p = read_table(read, ctx, leaf, 0, &leaf_length);
		if (!p) {
			result = -1;
			continue;
		}
		if (matches(p, signature, 4)) {
			*address = leaf;
			*length = leaf_length;
			return 0;
		}
	}
	return result;
}

int x86_acpi_find_table(x86_acpi_read_fn read, void *ctx, uint64_t rsdp,
		const char signature[4], uint64_t *address, uint32_t *length) {
	if (address)
		*address = 0;
	if (length)
		*length = 0;
	if (!read || !signature || !address || !length)
		return -1;

	const uint8_t *p = read_view(read, ctx, rsdp, 20);
	if (!p || !matches(p, "RSD PTR ", 8) || !checksum_ok(p, 20))
		return -1;
	uint8_t revision = p[15];
	uint64_t rsdt = read_le32(p + 16);
	uint64_t xsdt = 0;
	if (revision >= 2) {
		p = read_view(read, ctx, rsdp, 36);
		if (!p)
			return -1;
		uint32_t size = read_le32(p + 20);
		if (size < 36 || size > ACPI_RSDP_MAX_SIZE)
			return -1;
		p = read_view(read, ctx, rsdp, size);
		if (!p || !matches(p, "RSD PTR ", 8) || p[15] != revision ||
				read_le32(p + 20) != size || !checksum_ok(p, 20) ||
				!checksum_ok(p, size))
			return -1;
		rsdt = read_le32(p + 16);
		xsdt = read_le64(p + 24);
	}

	int attempted = 0;
	int malformed = 0;
	if (xsdt) {
		attempted = 1;
		int result = search_root(read, ctx, xsdt, "XSDT", 8,
				signature, address, length);
		if (result == 0)
			return 0;
		malformed = result == -1;
	}
	if (rsdt) {
		attempted = 1;
		int result = search_root(read, ctx, rsdt, "RSDT", 4,
				signature, address, length);
		if (result == 0)
			return 0;
		if (result == -1)
			malformed = 1;
	}
	return !attempted || malformed ? -1 : -2;
}

static int ecam_bounds(const x86_pci_ecam_region_t *region,
		uint64_t *start, uint64_t *limit) {
	if (!region || !region->base || (region->base & (ECAM_BUS_SIZE - 1)) ||
			region->start_bus > region->end_bus || region->reserved != 0)
		return -1;
	uint64_t size = ((uint64_t)region->end_bus + 1) << 20;
	if (region->base > UINT64_MAX - size)
		return -1;
	*start = region->base + ((uint64_t)region->start_bus << 20);
	*limit = region->base + size;
	return 0;
}

int x86_acpi_parse_mcfg(const uint8_t *data, uint32_t length,
		x86_pci_ecam_info_t *info) {
	if (!data || !info || length < MCFG_HEADER_SIZE ||
			length > ACPI_TABLE_MAX_SIZE || !matches(data, "MCFG", 4) ||
			read_le32(data + 4) != length || !checksum_ok(data, length))
		return -1;
	for (uint32_t i = ACPI_HEADER_SIZE; i < MCFG_HEADER_SIZE; ++i) {
		if (data[i] != 0)
			return -1;
	}
	uint32_t bytes = length - MCFG_HEADER_SIZE;
	uint32_t count = bytes / MCFG_ENTRY_SIZE;
	if (bytes % MCFG_ENTRY_SIZE != 0 || count == 0 ||
			count > X86_PCI_ECAM_MAX_REGIONS)
		return -1;

	x86_pci_ecam_info_t candidate;
	uint8_t *zero = (uint8_t *)&candidate;
	for (uint32_t i = 0; i < sizeof(candidate); ++i)
		zero[i] = 0;
	candidate.count = count;
	for (uint32_t i = 0; i < count; ++i) {
		const uint8_t *p = data + MCFG_HEADER_SIZE + i * MCFG_ENTRY_SIZE;
		x86_pci_ecam_region_t *region = &candidate.regions[i];
		region->base = read_le64(p);
		region->segment = read_le16(p + 8);
		region->start_bus = p[10];
		region->end_bus = p[11];
		region->reserved = read_le32(p + 12);
		uint64_t start, limit;
		if (ecam_bounds(region, &start, &limit) != 0)
			return -1;
		for (uint32_t j = 0; j < i; ++j) {
			const x86_pci_ecam_region_t *other = &candidate.regions[j];
			if (region->segment == other->segment &&
					region->start_bus <= other->end_bus &&
					other->start_bus <= region->end_bus)
				return -1;
			/* Previously validated records have non-overflowing bounds. */
			uint64_t other_start = other->base + ((uint64_t)other->start_bus << 20);
			uint64_t other_limit = other->base + (((uint64_t)other->end_bus + 1) << 20);
			if (start < other_limit && other_start < limit)
				return -1;
		}
	}
	*info = candidate;
	return 0;
}

int x86_pci_ecam_address(const x86_pci_ecam_region_t *region, uint16_t segment,
		uint8_t bus, uint8_t dev, uint8_t fn, uint32_t offset,
		uint64_t *address) {
	if (!address)
		return -1;
	*address = 0;
	uint64_t start, limit;
	if (ecam_bounds(region, &start, &limit) != 0 ||
			segment != region->segment || bus < region->start_bus ||
			bus > region->end_bus || dev > 31 || fn > 7 ||
			offset > 0xffc || (offset & 3) != 0)
		return -1;
	uint64_t delta = ((uint64_t)bus << 20) + ((uint64_t)dev << 15) +
		((uint64_t)fn << 12) + offset;
	if (region->base > UINT64_MAX - delta)
		return -1;
	uint64_t value = region->base + delta;
	if (value < start || value > limit - 4)
		return -1;
	*address = value;
	return 0;
}
