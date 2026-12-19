#include <x86_acpi_tables.h>

#define IVRS_HEADER_SIZE 48u
#define VFCT_HEADER_SIZE 76u
#define VFCT_IMAGE_HEADER_SIZE 28u

static uint16_t le16(const uint8_t *p) {
	return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t le32(const uint8_t *p) {
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
		((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint64_t le64(const uint8_t *p) {
	return (uint64_t)le32(p) | ((uint64_t)le32(p + 4) << 32);
}

static uint32_t ivhd_header_size(uint8_t type) {
	if (type == 0x10)
		return 24;
	if (type == 0x11 || type == 0x40)
		return 40;
	return 0;
}

static int ivmd_type(uint8_t type) {
	return type == 0x20 || type == 0x21 || type == 0x22;
}

static int ivrs_block_at(const uint8_t *data, uint32_t length,
		uint32_t offset, x86_ivrs_block_t *block) {
	if (offset > length || length - offset < 6)
		return -1;
	const uint8_t *p = data + offset;
	x86_ivrs_block_t item = {0};
	item.type = p[0];
	item.flags = p[1];
	item.length = le16(p + 2);
	item.device_id = le16(p + 4);
	if (item.length < 6 || item.length > length - offset)
		return -1;
	uint32_t header = ivhd_header_size(item.type);
	if (header) {
		if (item.length < header)
			return -1;
		item.capability_offset = le16(p + 6);
		item.base = le64(p + 8);
		item.segment = le16(p + 16);
		item.info = le16(p + 18);
		item.attributes = le32(p + 20);
		if (!item.base || (item.base & UINT64_C(0xfff)) ||
				item.base > UINT64_MAX - UINT64_C(0x4000) ||
				(item.capability_offset & 3u) || item.capability_offset > 0xffc)
			return -1;
		if (header == 40) {
			item.efr = le64(p + 24);
			item.efr2 = le64(p + 32);
		}
		item.entries = p + header;
		item.entries_length = item.length - header;
	} else if (ivmd_type(item.type)) {
		if (item.length < 32)
			return -1;
		item.auxiliary = le16(p + 6);
		item.segment = le16(p + 8);
		item.memory_start = le64(p + 16);
		item.memory_length = le64(p + 24);
		if (item.memory_start > UINT64_MAX - item.memory_length)
			return -1;
	}
	/* Unknown subtables expose only the bounded common header, not invented hardware fields. */
	*block = item;
	return 0;
}

static int ivrs_device_at(const x86_ivrs_block_t *block, uint32_t offset,
		x86_ivrs_device_t *device) {
	if (offset > block->entries_length || block->entries_length - offset < 4)
		return -1;
	const uint8_t *p = block->entries + offset;
	uint32_t remaining = block->entries_length - offset;
	x86_ivrs_device_t item = {0};
	item.type = p[0];
	item.device_id = le16(p + 1);
	item.flags = p[3];
	item.length = 4u << (item.type >> 6);
	if (item.type == 0xf0) {
		if (remaining < 22 || block->type != 0x40)
			return -1;
		item.uid_length = p[21];
		item.length = 22u + item.uid_length;
	}
	if (item.length > remaining)
		return -1;
	switch (item.type) {
	case 0: case 1: case 2: case 3: case 4: case 0x40:
		item.known = 1;
		break;
	case 0x42: case 0x43:
		item.known = 1;
		item.used_id = le16(p + 5);
		break;
	case 0x46: case 0x47:
		item.known = 1;
		item.extended = le32(p + 4);
		break;
	case 0x48:
		item.known = 1;
		item.handle = p[4];
		item.used_id = le16(p + 5);
		item.variety = p[7];
		break;
	case 0xf0:
		item.hid = le64(p + 4);
		item.cid = le64(p + 12);
		item.uid_type = p[20];
		item.uid = p + 22;
		if ((item.uid_type == 0 && item.uid_length != 0) ||
				(item.uid_type == 1 && item.uid_length == 0))
			return -1;
		item.known = item.uid_type <= 2;
		break;
	default:
		break;
	}
	*device = item;
	return 0;
}

static int ivrs_devices_validate(const x86_ivrs_block_t *block) {
	uint32_t header = ivhd_header_size(block->type);
	if (!header)
		return block->entries_length == 0 ? 0 : -1;
	if (block->length < header || block->length > X86_ACPI_TABLE_MAX_BYTES ||
			block->entries_length != block->length - header ||
			(block->entries_length && !block->entries))
		return -1;
	uint32_t offset = 0;
	uint16_t range_start = 0;
	int range_open = 0;
	int unsupported = 0;
	while (offset < block->entries_length) {
		x86_ivrs_device_t item;
		if (ivrs_device_at(block, offset, &item) != 0)
			return -1;
		if (!item.known)
			unsupported = 1;
		if (item.type == 3 || item.type == 0x43 || item.type == 0x47) {
			if (range_open)
				return -1;
			range_start = item.device_id;
			range_open = 1;
		} else if (item.type == 4) {
			if (!range_open || item.device_id < range_start)
				return -1;
			range_open = 0;
		}
		offset += item.length;
	}
	if (range_open)
		return -1;
	return unsupported ? -2 : 0;
}

int x86_ivrs_validate(const uint8_t *data, uint32_t length) {
	if (length < IVRS_HEADER_SIZE ||
			x86_acpi_table_validate(data, length, "IVRS") != 0)
		return -1;
	uint32_t offset = IVRS_HEADER_SIZE;
	int unsupported = 0;
	while (offset < length) {
		x86_ivrs_block_t block;
		if (ivrs_block_at(data, length, offset, &block) != 0)
			return -1;
		if (!ivhd_header_size(block.type) && !ivmd_type(block.type))
			unsupported = 1;
		int result = ivrs_devices_validate(&block);
		if (result == -1)
			return -1;
		if (result == -2)
			unsupported = 1;
		offset += block.length;
	}
	return unsupported ? -2 : 0;
}

int x86_ivrs_next_block(const uint8_t *data, uint32_t length,
		uint32_t *cursor, x86_ivrs_block_t *block) {
	if (!cursor || !block || x86_ivrs_validate(data, length) == -1)
		return -1;
	uint32_t target = *cursor ? *cursor : IVRS_HEADER_SIZE;
	if (target < IVRS_HEADER_SIZE || target > length)
		return -1;
	/* Rewalk boundaries instead of accepting a cursor into an arbitrary payload. */
	uint32_t offset = IVRS_HEADER_SIZE;
	while (offset < target) {
		x86_ivrs_block_t skipped;
		if (ivrs_block_at(data, length, offset, &skipped) != 0)
			return -1;
		offset += skipped.length;
	}
	if (offset != target)
		return -1;
	if (offset == length)
		return 1;
	x86_ivrs_block_t item;
	if (ivrs_block_at(data, length, offset, &item) != 0)
		return -1;
	*block = item;
	*cursor = offset + item.length;
	return 0;
}

int x86_ivrs_next_device(const x86_ivrs_block_t *block,
		uint32_t *cursor, x86_ivrs_device_t *device) {
	if (!block || !cursor || !device || ivrs_devices_validate(block) == -1)
		return -1;
	uint32_t target = *cursor;
	if (target > block->entries_length)
		return -1;
	uint32_t offset = 0;
	while (offset < target) {
		x86_ivrs_device_t skipped;
		if (ivrs_device_at(block, offset, &skipped) != 0)
			return -1;
		offset += skipped.length;
	}
	if (offset != target)
		return -1;
	if (offset == block->entries_length)
		return 1;
	x86_ivrs_device_t item;
	if (ivrs_device_at(block, offset, &item) != 0)
		return -1;
	*device = item;
	*cursor = offset + item.length;
	return 0;
}

static int vfct_region_validate(const uint8_t *data, uint32_t start,
		uint32_t end) {
	uint32_t offset = start;
	while (offset < end) {
		if (end - offset < VFCT_IMAGE_HEADER_SIZE)
			return -1;
		uint32_t size = le32(data + offset + 24);
		if (size > end - offset - VFCT_IMAGE_HEADER_SIZE)
			return -1;
		offset += VFCT_IMAGE_HEADER_SIZE + size;
	}
	return 0;
}

static uint32_t vfct_region_end(uint32_t start, uint32_t other,
		uint32_t length) {
	return other > start ? other : length;
}

int x86_vfct_validate(const uint8_t *data, uint32_t length) {
	if (length < VFCT_HEADER_SIZE ||
			x86_acpi_table_validate(data, length, "VFCT") != 0)
		return -1;
	uint32_t vbios = le32(data + 52);
	uint32_t lib1 = le32(data + 56);
	if ((vbios && (vbios < VFCT_HEADER_SIZE || vbios > length)) ||
			(lib1 && (lib1 < VFCT_HEADER_SIZE || lib1 > length)) ||
			(vbios && vbios == lib1))
		return -1;
	if (vbios && vfct_region_validate(data, vbios,
			vfct_region_end(vbios, lib1, length)) != 0)
		return -1;
	if (lib1 && vfct_region_validate(data, lib1,
			vfct_region_end(lib1, vbios, length)) != 0)
		return -1;
	return 0;
}

static void vfct_image_at(const uint8_t *data, uint32_t offset,
		x86_vfct_image_t *image) {
	const uint8_t *p = data + offset;
	x86_vfct_image_t item = {0};
	item.offset = offset;
	item.bus = le32(p);
	item.device = le32(p + 4);
	item.function = le32(p + 8);
	item.vendor = le16(p + 12);
	item.product = le16(p + 14);
	item.subvendor = le16(p + 16);
	item.subsystem = le16(p + 18);
	item.revision = le32(p + 20);
	item.length = le32(p + 24);
	item.data = p + VFCT_IMAGE_HEADER_SIZE;
	*image = item;
}

int x86_vfct_next_image(const uint8_t *data, uint32_t length,
		uint32_t *cursor, x86_vfct_image_t *image) {
	if (!cursor || !image || x86_vfct_validate(data, length) != 0)
		return -1;
	uint32_t start = le32(data + 52);
	if (!start)
		return *cursor == 0 ? 1 : -1;
	uint32_t end = vfct_region_end(start, le32(data + 56), length);
	uint32_t target = *cursor ? *cursor : start;
	if (target < start || target > end)
		return -1;
	uint32_t offset = start;
	while (offset < target)
		offset += VFCT_IMAGE_HEADER_SIZE + le32(data + offset + 24);
	if (offset != target)
		return -1;
	if (offset == end)
		return 1;
	x86_vfct_image_t item;
	vfct_image_at(data, offset, &item);
	*image = item;
	*cursor = offset + VFCT_IMAGE_HEADER_SIZE + item.length;
	return 0;
}

int x86_vfct_find_image(const uint8_t *data, uint32_t length,
		uint32_t bus, uint32_t dev, uint32_t fn, uint16_t vendor,
		uint16_t product, x86_vfct_image_t *image) {
	if (!image || x86_vfct_validate(data, length) != 0)
		return -1;
	uint32_t start = le32(data + 52);
	if (!start)
		return -2;
	uint32_t end = vfct_region_end(start, le32(data + 56), length);
	x86_vfct_image_t candidate = {0};
	int found = 0;
	for (uint32_t offset = start; offset < end;) {
		x86_vfct_image_t item;
		vfct_image_at(data, offset, &item);
		if (item.length && item.bus == bus && item.device == dev &&
				item.function == fn && item.vendor == vendor && item.product == product) {
			if (found)
				return -1;
			candidate = item;
			found = 1;
		}
		offset += VFCT_IMAGE_HEADER_SIZE + item.length;
	}
	if (!found)
		return -2;
	*image = candidate;
	return 0;
}

int x86_atom_rom_validate(const uint8_t *data, uint32_t length,
		x86_atom_rom_t *rom) {
	if (!data || !rom || length < 0x4a || data[0] != 0x55 || data[1] != 0xaa)
		return -1;
	x86_atom_rom_t item = {0};
	item.header_offset = le16(data + 0x48);
	if (!item.header_offset || item.header_offset > length ||
			length - item.header_offset < 8)
		return -1;
	const uint8_t *p = data + item.header_offset;
	item.header_size = le16(p);
	if (item.header_size < 8 || item.header_size > length - item.header_offset)
		return -1;
	if (!((p[4] == 'A' && p[5] == 'T' && p[6] == 'O' && p[7] == 'M') ||
			(p[4] == 'M' && p[5] == 'O' && p[6] == 'T' && p[7] == 'A')))
		return -1;
	item.format_revision = p[2];
	item.content_revision = p[3];
	*rom = item;
	return 0;
}
