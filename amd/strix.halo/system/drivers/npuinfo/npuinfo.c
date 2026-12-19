#include <bsp/bsp_amdxdna.h>
#include <ewoksys/dma.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

int main(int argc, char **argv) {
    int extended = 0;
    if (argc == 3 && strcmp(argv[2], "-x") == 0)
        extended = 1;
    else if (argc != 2) {
        fprintf(stderr, "usage: npuinfo /path/to/uncompressed-npu.sbin [-x]\n");
        return 1;
    }
    FILE *file = fopen(argv[1], "rb");
    if (!file) {
        fprintf(stderr, "npuinfo: cannot open firmware\n");
        return 1;
    }
    if (fseek(file, 0, SEEK_END) != 0) {
        fclose(file);
        return 1;
    }
    long length = ftell(file);
    if (length <= 0 || length > 0xFF0000 || fseek(file, 0, SEEK_SET) != 0) {
        fprintf(stderr, "npuinfo: invalid firmware size\n");
        fclose(file);
        return 1;
    }
    uint32_t size = ((uint32_t)length + 65535u) & ~65535u;
    ewokos_addr_t raw = dma_alloc(size + 65536u);
    if (!raw) {
        fclose(file);
        return 1;
    }
    ewokos_addr_t physical = dma_phy_addr(raw);
    if (!physical) {
        dma_free(raw);
        fclose(file);
        return 1;
    }
    uint32_t bump = (uint32_t)(0u - (uint32_t)physical) & 65535u;
    void *firmware = (void *)(raw + bump);
    memset(firmware, 0, size);
    size_t read = fread(firmware, 1, (size_t)length, file);
    int close = fclose(file);
    if (read != (size_t)length || close != 0) {
        dma_free(raw);
        return 1;
    }
    if (bsp_amdxdna_init() != 0) {
        fprintf(stderr, "npuinfo: NPU probe failed\n");
        dma_free(raw);
        return 1;
    }
    int result = bsp_amdxdna_fw_start(physical + bump, size);
    if (result == 0) {
        bsp_amdxdna_versions_t versions;
        result = bsp_amdxdna_query_versions(&versions);
        if (result == 0)
            printf("npuinfo: firmware %u.%u.%u.%u AIE %u.%u; management only, no inference\n",
                    versions.fw_major, versions.fw_minor, versions.fw_sub, versions.fw_build,
                    (unsigned)versions.aie_major, (unsigned)versions.aie_minor);
        if (result == 0) {
            bsp_amdxdna_metadata_t metadata;
            result = bsp_amdxdna_query_metadata(&metadata);
            if (result == 0) {
                printf("npuinfo: AIE array %u columns x %u rows, column-status=%u bytes, version=%u.%u\n",
                        (unsigned)metadata.columns, (unsigned)metadata.rows, metadata.column_size,
                        (unsigned)metadata.aie_major, (unsigned)metadata.aie_minor);
                const bsp_amdxdna_tile_metadata_t *tiles[] = {&metadata.core, &metadata.memory, &metadata.shim};
                const char *names[] = {"core", "memory", "shim"};
                for (uint32_t i = 0; i < 3; i++)
                    printf("npuinfo: %s rows=%u start=%u DMA-channels=%u locks=%u events=%u; no execution submitted\n",
                            names[i], (unsigned)tiles[i]->row_count, (unsigned)tiles[i]->row_start,
                            (unsigned)tiles[i]->dma_channel_count, (unsigned)tiles[i]->lock_count,
                            (unsigned)tiles[i]->event_reg_count);
            }
        }
        if (result == 0 && extended) {
            bsp_amdxdna_ctx_t ctx;
            memset(&ctx, 0, sizeof(ctx));
            int cr = bsp_amdxdna_create_context(&ctx, 0, 1);
            if (cr == 0) {
                printf("npuinfo: ctx id=%u msix=%u cq_pairs=%u x2i=%08x/%08x/%08x/%08x i2x=%08x/%08x/%08x/%08x\n",
                        (unsigned)ctx.context_id, (unsigned)ctx.msix_id,
                        (unsigned)ctx.num_cq_pairs,
                        (unsigned)ctx.x2i_head, (unsigned)ctx.x2i_tail,
                        (unsigned)ctx.x2i_buf, (unsigned)ctx.x2i_size,
                        (unsigned)ctx.i2x_head, (unsigned)ctx.i2x_tail,
                        (unsigned)ctx.i2x_buf, (unsigned)ctx.i2x_size);
                ewokos_addr_t hb_raw = dma_alloc(0x8000000u);
                if (hb_raw) {
                    ewokos_addr_t hb_pa = dma_phy_addr(hb_raw);
                    uint32_t hb_bump = (uint32_t)(0u - (uint32_t)hb_pa) & 0x3ffffffu;
                    hb_pa += hb_bump;
                    memset((void *)(uintptr_t)(hb_raw + hb_bump), 0, 0x10000u);
                    int mr = bsp_amdxdna_map_host_buf(ctx.context_id, hb_pa,
                            0x4000000u);
                    printf("npuinfo: map host buf rc=%d pa=%08x%08x size=64M align64M=1\n",
                            mr, (unsigned)(hb_pa >> 32), (unsigned)hb_pa);
                    if (mr == 0) {
                        uint32_t cu_status = 0;
                        int cr2 = bsp_amdxdna_config_cu(&ctx, 0x4000000ULL, 0,
                                &cu_status);
                        printf("npuinfo: config_cu rc=%d status=%08x pdi_dev=04000000 func=0\n",
                                cr2, (unsigned)cu_status);
                        volatile uint32_t *slot = (volatile uint32_t *)(uintptr_t)
                                (hb_raw + hb_bump + 0x1000u);
                        slot[0] = 0; /* cu_idx */
                        slot[1] = 1; /* arg_cnt */
                        slot[2] = 0; /* arg0 */
                        __sync_synchronize();
                        uint32_t ex_status = 0, fail_idx = 0, fail_status = 0;
                        int er = bsp_amdxdna_exec_cu_cf(&ctx, 0x4001000ULL,
                                12, 1, &ex_status, &fail_idx, &fail_status);
                        printf("npuinfo: exec_cu_cf rc=%d status=%08x fail_idx=%u fail_status=%08x\n",
                                er, (unsigned)ex_status, (unsigned)fail_idx,
                                (unsigned)fail_status);
                    }
                    dma_free(hb_raw);
                } else {
                    printf("npuinfo: map host buf dma_alloc failed\n");
                }
                ewokos_addr_t h_raw = dma_alloc(0x10000u);
                if (h_raw) {
                    ewokos_addr_t h_pa = dma_phy_addr(h_raw);
                    uint32_t h_bump = (uint32_t)(0u - (uint32_t)h_pa) & 0x1fffu;
                    h_pa += h_bump;
                    volatile uint32_t *hr = (volatile uint32_t *)(uintptr_t)
                            (h_raw + h_bump);
                    memset((void *)(uintptr_t)(h_raw + h_bump), 0, 8192);
                    uint32_t required = 0;
                    int ar = bsp_amdxdna_query_app_health(ctx.context_id,
                            h_pa, 8192, &required);
                    __sync_synchronize();
                    printf("npuinfo: app health rc=%d required=%u ver=%u.%u size=%u ctx=%u dpu_pc=%08x txn=%u ctx_pc=%08x fatal=%08x/%08x run=%u\n",
                            ar, (unsigned)required,
                            (unsigned)(hr[0] & 0xffffu), (unsigned)(hr[0] >> 16),
                            (unsigned)hr[1], (unsigned)hr[2],
                            (unsigned)hr[3], (unsigned)hr[4], (unsigned)hr[5],
                            (unsigned)hr[6], (unsigned)hr[7],
                            (unsigned)hr[139]);
                    memset((void *)(uintptr_t)(h_raw + h_bump), 0, 8192);
                    uint32_t tsize = 0, tmajor = 0, tminor = 0;
                    int tr = bsp_amdxdna_query_telemetry(1, h_pa, 8192,
                            &tsize, &tmajor, &tminor);
                    printf("npuinfo: telemetry rc=%d ver=%u.%u size=%u w0=%08x w1=%08x\n",
                            tr, (unsigned)tmajor, (unsigned)tminor,
                            (unsigned)tsize, (unsigned)hr[0], (unsigned)hr[1]);
                    dma_free(h_raw);
                }
                ewokos_addr_t q_raw = dma_alloc(0x4000u);
                if (q_raw) {
                    ewokos_addr_t q_pa = dma_phy_addr(q_raw);
                    uint32_t q_bump = (uint32_t)(0u - (uint32_t)q_pa) & 0x1fffu;
                    q_pa += q_bump;
                    uint32_t q_size = 0;
                    int qr = bsp_amdxdna_query_col_status(q_pa, 8192u, 1u, 1u,
                            &q_size);
                    uint32_t w0 = *(volatile uint32_t *)(uintptr_t)(q_raw + q_bump);
                    uint32_t w1 = *(volatile uint32_t *)(uintptr_t)(q_raw + q_bump + 4);
                    printf("npuinfo: col status rc=%d pa=%08x size=%u w0=%08x w1=%08x\n",
                            qr, (unsigned)q_pa, (unsigned)q_size,
                            (unsigned)w0, (unsigned)w1);
                    dma_free(q_raw);
                } else {
                    printf("npuinfo: col status dma_alloc failed\n");
                }
                int dr = bsp_amdxdna_destroy_context(ctx.context_id);
                printf("npuinfo: ctx destroy rc=%d\n", dr);
                if (dr != 0)
                    result = -1;
            } else {
                printf("npuinfo: ctx create failed rc=%d\n", cr);
            }
        }
    }
    if (result != 0)
        fprintf(stderr, "npuinfo: firmware boot/query failed\n");
    if (bsp_amdxdna_fw_stop() != 0) {
        fprintf(stderr, "npuinfo: shutdown failed; DMA buffer retained; reset required\n");
        /* PSP may still fetch the physical buffer, even after a timeout. */
        for (;;)
            usleep(1000000);
    }
    dma_free(raw);
    return result == 0 ? 0 : 1;
}
