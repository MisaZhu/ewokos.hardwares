#ifndef E300_BSP_GPU_H
#define E300_BSP_GPU_H

#include <stdint.h>

#define BSP_GPU_HAS_DIAGNOSTICS 1

typedef struct {
    uint32_t stage;
    int32_t  err;
    uint32_t fw_size;
    uint32_t cfg_regs[8];
    uint32_t daa_reg;
    uint32_t misc_reg;
    uint64_t fwif_pa;
    uint64_t init_pa;
    uint64_t coremem_pa;
    uint64_t item_pa;
    uint32_t fw_status;
    uint32_t boot_stage;
    uint32_t resp_rd_idx;
    uint32_t resp_wr_idx;
    uint32_t resp_value;
    uint64_t resp_token;
    uint64_t mtext_pa;
    uint64_t mmu_pt_pa;
    uint32_t fw_meta_addr;
    uint32_t mmu_root_lo;
    uint32_t mmu_root_hi;
} bsp_gpu_diag_t;

/*
 * MTT E300 / M1000 iGPU bring-up backend (user-space BSP).
 *
 * bsp_gpu_init() maps the GPU cfg/daa/misc register windows, loads the
 * raw M1000 MCU firmware image, builds the FWIF/init-memory layout and the
 * MTMMU v4 three-level page table, programs the firmware config block and
 * starts the Meta firmware.
 *
 * Returns 0 when the firmware reaches the 'M' ready handshake.
 */
int bsp_gpu_init(const char *fw_path);

/* Submit a minimal MTFW_SUBMISSION_CMD_NOP CCB item and wait for its CCB
 * response (polled). Returns 0 on a DONE response. */
int bsp_gpu_submit_nop(uint32_t timeout_ms);

/* Submit a minimal GPU_NOP CCB item using a fresh MTMMU v4 root page table. */
int bsp_gpu_submit_gpu_nop(uint32_t timeout_ms);

/*
 * Load a compressed GPU job bundle (manifest.txt + bo_NNN.bin.gz) into DMA
 * memory and map every buffer at its recorded GPU virtual address through a
 * MTMMU v4 user page table. Returns 0 on success.
 */
int bsp_gpu_bundle_load(const char* dir, uint64_t pte_prot);

/* CPU pointer to the buffer mapped at gpu_va in the loaded bundle, or NULL. */
void* bsp_gpu_bundle_bo(uint64_t gpu_va);

/* Submit a CDM prebuilt submission from a loaded bundle and wait for the CCB
 * response (polled). Returns 0 on a DONE response. */
int bsp_gpu_bundle_submit(uint64_t submission_va, uint32_t submission_size,
        uint32_t queue_slot, uint32_t timeout_ms);

/* Remap a GPU VA range used by the loaded bundle to another DMA physical
   buffer. Both addresses must be 4 KiB aligned. */
int bsp_gpu_bundle_remap(uint64_t gpu_va, uint64_t phy, uint64_t size);

const bsp_gpu_diag_t *bsp_gpu_diag(void);

#endif
