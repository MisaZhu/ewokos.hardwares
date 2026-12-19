#ifndef BSP_AMDXDNA_H
#define BSP_AMDXDNA_H

#include <stdint.h>

typedef struct {
    uint32_t fw_major, fw_minor, fw_sub, fw_build;
    uint16_t aie_major, aie_minor;
} bsp_amdxdna_versions_t;

typedef struct {
    uint16_t row_count, row_start, dma_channel_count, lock_count, event_reg_count;
} bsp_amdxdna_tile_metadata_t;

typedef struct {
    /* Firmware column-status size, not an MMIO address stride. */
    uint32_t column_size;
    uint16_t columns, rows, aie_major, aie_minor;
    bsp_amdxdna_tile_metadata_t core, memory, shim;
} bsp_amdxdna_metadata_t;

int bsp_amdxdna_init(void);
/* Keep the contiguous, 64KB-aligned firmware buffer until fw_stop succeeds. */
int bsp_amdxdna_fw_start(uint64_t firmware_phys, uint32_t aligned_size);
int bsp_amdxdna_query_versions(bsp_amdxdna_versions_t *versions);
int bsp_amdxdna_query_metadata(bsp_amdxdna_metadata_t *metadata);
typedef struct {
    uint32_t context_id;
    uint16_t msix_id;
    uint8_t num_cq_pairs;
    uint32_t x2i_head, x2i_tail, x2i_buf, x2i_size;
    uint32_t i2x_head, i2x_tail, i2x_buf, i2x_size;
} bsp_amdxdna_ctx_t;
int bsp_amdxdna_create_context(bsp_amdxdna_ctx_t *ctx, uint8_t start_col,
        uint8_t num_col);
int bsp_amdxdna_map_host_buf(uint32_t context_id, uint64_t phys,
        uint64_t size);
/* Open the context CQ-pair mailbox and issue MSG_OP_CONFIG_CU for one PDI. */
int bsp_amdxdna_config_cu(const bsp_amdxdna_ctx_t *ctx,
        uint64_t pdi_dev_addr, uint8_t cu_func, uint32_t *status);
/* Submit a one-slot MSG_OP_CHAIN_EXEC_BUFFER_CF command list. */
int bsp_amdxdna_exec_cu_cf(const bsp_amdxdna_ctx_t *ctx,
        uint64_t chain_dev_addr, uint32_t chain_size, uint32_t count,
        uint32_t *status, uint32_t *fail_idx, uint32_t *fail_status);
/* Query MSG_OP_GET_APP_HEALTH; report is written to caller's DMA buffer. */
int bsp_amdxdna_query_app_health(uint32_t context_id, uint64_t buf_pa,
        uint32_t buf_size, uint32_t *required_size);
/* Query MSG_OP_GET_TELEMETRY; telemetry bytes are written to buf_pa. */
int bsp_amdxdna_query_telemetry(uint32_t type, uint64_t buf_pa,
        uint32_t buf_size, uint32_t *out_size, uint32_t *major,
        uint32_t *minor);
int bsp_amdxdna_query_col_status(uint64_t buf_pa, uint32_t buf_size,
        uint32_t num_cols, uint32_t aie_bitmap, uint32_t *out_size);
int bsp_amdxdna_destroy_context(uint32_t context_id);
int bsp_amdxdna_fw_stop(void);

#endif
