#ifndef BSP_AMDGPU_H
#define BSP_AMDGPU_H

#include <stdint.h>
#include <stdbool.h>

/* AMD amdgpu foundation for the Strix Halo Radeon 8060S (1002:1586).
 * BAR5 register window + direct register access + VRAM size. No GMC/rings/
 * PSP/DCE: the GUI runs on the UEFI GOP framebuffer via bsp_fb. */
int  bsp_amdgpu_init(void);
bool bsp_amdgpu_present(void);
uint32_t bsp_amdgpu_vram_mb(void);
/* Dword register index inside the 1 MB BAR5 window; 0xffffffff (and no write)
 * for registers past it, because the NBIO indirect window is not implemented. */
uint32_t bsp_amdgpu_rreg(uint32_t reg);
void bsp_amdgpu_wreg(uint32_t reg, uint32_t v);
/* PCI BAR0 physical base of the prefetchable VRAM/FB aperture (0 if absent). */
uint64_t bsp_amdgpu_fb_aperture_base(void);
/* GPU MC base of VRAM. BIOS may relocate BAR0 (its CPU physical base) above
 * RAM on large-memory configs; GPU engines/DCN still address VRAM from this
 * fixed GPU MC base, not from the BAR0 CPU address. */
#define BSP_AMDGPU_VRAM_MC_BASE 0x8000000000ULL
/* PCI BAR5 register window and BAR2 doorbell physical bases (0 if absent). */
uint64_t bsp_amdgpu_regbar_base(void);
uint64_t bsp_amdgpu_doorbell_base(void);

#define BSP_AMDGPU_DISCOVERY_MAX_SIZE (64u * 1024u)

typedef struct {
    uint16_t die_id;
    uint16_t hw_id;
    uint8_t instance;
    uint8_t major, minor, revision;
    uint8_t variant, sub_revision;
    uint8_t base_count;
    bool bases_64bit;
    const uint8_t *bases;
} bsp_amdgpu_ip_t;

/* Returns the validated binary size, or -1; no engine or display reset. */
int32_t bsp_amdgpu_read_discovery(void *data, uint32_t capacity);
int32_t bsp_amdgpu_discovery_validate(const void *data, uint32_t size);
/* The returned base view borrows data; -2 means no matching IP. */
int32_t bsp_amdgpu_discovery_ip(const void *data, uint32_t size, uint16_t die,
        uint16_t hw_id, uint8_t instance, bsp_amdgpu_ip_t *ip);
/* Dword register base, with ASIC-specific high bits removed for 64-bit entries. */
uint32_t bsp_amdgpu_ip_reg_base(const bsp_amdgpu_ip_t *ip, uint32_t index);

/* Locate a sub-table (e.g. GC_TABLE_ID 0x4347) inside a validated discovery
 * blob. The returned view borrows data; 0 on success, -1 if invalid/missing. */
int32_t bsp_amdgpu_discovery_table(const void *data, uint32_t size,
        uint32_t table_id, const uint8_t **table, uint32_t *table_size);

#endif
