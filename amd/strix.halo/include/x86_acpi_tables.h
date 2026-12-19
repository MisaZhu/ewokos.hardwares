#ifndef X86_ACPI_TABLES_H
#define X86_ACPI_TABLES_H

#include <x86_acpi.h>

typedef struct {
	uint8_t type, flags;
	uint16_t device_id, capability_offset, segment, info, auxiliary;
	uint32_t length, attributes;
	uint64_t base, efr, efr2, memory_start, memory_length;
	const uint8_t *entries;
	uint32_t entries_length;
} x86_ivrs_block_t;

typedef struct {
	uint8_t type, flags, handle, variety, uid_type, known;
	uint16_t device_id, used_id;
	uint32_t length, extended;
	uint64_t hid, cid;
	const uint8_t *uid;
	uint32_t uid_length;
} x86_ivrs_device_t;

/* Structural support (0), malformed (-1), or bounded unknowns (-2) grants no IOMMU authority. */
int x86_ivrs_validate(const uint8_t *data, uint32_t length);
/* Cursors are byte offsets; zero starts at 48, and failures/end leave both outputs unchanged. */
int x86_ivrs_next_block(const uint8_t *data, uint32_t length,
		uint32_t *cursor, x86_ivrs_block_t *block);
/* Device offsets are relative to entries, preserving non-PCI HID and raw UID records. */
int x86_ivrs_next_device(const x86_ivrs_block_t *block,
		uint32_t *cursor, x86_ivrs_device_t *device);

typedef struct {
	uint32_t offset, bus, device, function, revision, length;
	uint16_t vendor, product, subvendor, subsystem;
	const uint8_t *data;
} x86_vfct_image_t;

int x86_vfct_validate(const uint8_t *data, uint32_t length);
/* Zero starts at VBIOS; LIB1 is validated but never returned as a VBIOS image. */
int x86_vfct_next_image(const uint8_t *data, uint32_t length,
		uint32_t *cursor, x86_vfct_image_t *image);
/* Only a unique, nonempty exact match succeeds; failures never replace the caller's output. */
int x86_vfct_find_image(const uint8_t *data, uint32_t length,
		uint32_t bus, uint32_t dev, uint32_t fn, uint16_t vendor,
		uint16_t product, x86_vfct_image_t *image);

typedef struct {
	uint32_t header_offset;
	uint16_t header_size;
	uint8_t format_revision, content_revision;
} x86_atom_rom_t;

/* ATOM/MOTA signature and bounds checks establish structure, not firmware trust or GPU readiness. */
int x86_atom_rom_validate(const uint8_t *data, uint32_t length,
		x86_atom_rom_t *rom);

#endif
