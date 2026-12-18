#include <bsp/bsp_amdxdna.h>
#include <bsp/amdxdna_mailbox.h>
#include <bsp/x86_pio.h>
#include <ewoksys/mmio.h>
#include <ewoksys/klog.h>
#include <ewoksys/syscall.h>
#include <stdbool.h>
#include <string.h>
#include <unistd.h>

#define REG_SIZE 0x100000u
#define SRAM_SIZE 0x80000u
#define NPU_REG_VA 0x8200A00000ULL
#define NPU_SRAM_VA 0x8200C00000ULL
#define NPU_PSP_VA 0x8200E00000ULL
#define NPU_SMU_VA 0x8201000000ULL
#define SRAM_DEVICE_BASE 0x3600000u
#define MBOX_DEVICE_BASE 0x3000000u
#define FW_ALIVE 0x1E000u
#define PSP_CMD 0xAECu
#define PSP_INTR 0xA24u
#define PSP_ARG0 0x10078u
#define PSP_ARG1 0x1007Cu
#define PSP_ARG2 0x10090u
#define PSP_PWAIT 0x1003Cu
#define SMU_CMD 0x900u
#define SMU_ARG 0x9F0u
#define SMU_RESP 0x9F4u
#define MSG_SUSPEND 0x101u
#define MSG_RESUME 0x102u
#define MSG_ASSIGN_PASID 0x103u
#define MSG_QUERY_FW 0x108u
#define MSG_RUNTIME_CFG 0x10Au
#define MSG_UPDATE_PROP 0x113u
#define MSG_QUERY_AIE 0xFu
#define MSG_QUERY_METADATA 0xEu
#define MSG_CREATE_CONTEXT 0x2u
#define MSG_DESTROY_CONTEXT 0x3u
#define MSG_MAP_HOST_BUFFER 0x106u
#define MSG_CONFIG_CU 0x11u
#define MSG_CHAIN_EXEC_CF 0x12u
#define MSG_APP_HEALTH 0x114u
#define MSG_TELEMETRY 0x4u
#define MSG_QUERY_COL_STATUS 0xDu

static bool _initialized, _powered, _psp_active, _bound;
static uint32_t _protocol_major, _protocol_minor;
static amdxdna_mailbox_t _mailbox;
static amdxdna_mailbox_t _ctx_mbox;
static uint32_t _ctx_mbox_id;
static bool _ctx_mbox_active;

static uint32_t rd(ewokos_addr_t base, uint32_t offset) {
    return get32(base + offset);
}

static void wr(ewokos_addr_t base, uint32_t offset, uint32_t value) {
    put32(base + offset, value);
}

static uint16_t pci_read16(uint8_t bus, uint8_t dev, uint8_t fn, uint8_t off) {
    return (uint16_t)(x86_pci_read32(bus, dev, fn, off) >> ((off & 2) * 8));
}

static int pci_prepare(uint8_t bus, uint8_t dev, uint8_t fn) {
    uint8_t cap = 0;
    if (pci_read16(bus, dev, fn, 6) & 0x10)
        cap = (uint8_t)x86_pci_read32(bus, dev, fn, 0x34);
    for (uint32_t n = 0; cap && n < 48; n++) {
        if (cap < 0x40 || (cap & 3))
            return -1;
        uint32_t entry = x86_pci_read32(bus, dev, fn, cap);
        uint8_t type = (uint8_t)entry;
        if (type == 1) {
            if (cap > 0xF8)
                return -1;
            uint16_t pm = pci_read16(bus, dev, fn, cap + 4);
            if (pm & 3) {
                x86_pci_write16(bus, dev, fn, cap + 4, pm & ~3u);
                usleep(10000);
                if (pci_read16(bus, dev, fn, cap + 4) & 3)
                    return -1;
            }
        } else if (type == 5) {
            x86_pci_write16(bus, dev, fn, cap + 2, (uint16_t)(entry >> 16) & ~1u);
        } else if (type == 0x11) {
            x86_pci_write16(bus, dev, fn, cap + 2,
                    ((uint16_t)(entry >> 16) | 0x4000u) & ~0x8000u);
        }
        cap = (uint8_t)(entry >> 8);
    }
    if (cap)
        return -1;
    uint16_t cmd = pci_read16(bus, dev, fn, 4);
    x86_pci_write16(bus, dev, fn, 4, cmd | 0x406u);
    return 0;
}

static uint64_t pci_bar(uint8_t bus, uint8_t dev, uint8_t fn, uint8_t number) {
    uint8_t off = 0x10 + number * 4;
    uint32_t low = x86_pci_read32(bus, dev, fn, off);
    if (low == UINT32_MAX || (low & 1))
        return 0;
    uint64_t bar = low & ~15u;
    if ((low & 6) == 4) {
        if (number == 5)
            return 0;
        bar |= (uint64_t)x86_pci_read32(bus, dev, fn, off + 4) << 32;
    }
    return bar;
}

int bsp_amdxdna_init(void) {
    if (_initialized)
        return 0;
    for (uint32_t bus = 0; bus < 256; bus++) {
        for (uint8_t dev = 0; dev < 32; dev++) {
            for (uint8_t fn = 0; fn < 8; fn++) {
                uint32_t id = x86_pci_read32(bus, dev, fn, 0);
                if ((id & 0xFFFF) == 0xFFFF) {
                    if (fn == 0)
                        break;
                    continue;
                }
                if (id != 0x17F01022u)
                    continue;
                if ((x86_pci_read32(bus, dev, fn, 8) & 0xFF) != 0x11 ||
                        pci_prepare(bus, dev, fn) != 0)
                    return -1;
                const uint8_t bars[] = {0, 2, 4, 5};
                const ewokos_addr_t vas[] = {NPU_REG_VA, NPU_SRAM_VA, NPU_PSP_VA, NPU_SMU_VA};
                const uint32_t sizes[] = {REG_SIZE, SRAM_SIZE, 4096, 4096};
                for (uint32_t i = 0; i < 4; i++) {
                    uint64_t bar = pci_bar(bus, dev, fn, bars[i]);
                    if (!bar || syscall3(SYS_MEM_MAP_NOCACHE, vas[i], bar, sizes[i]) != vas[i])
                        return -1;
                }
                _initialized = true;
                klog("amdxdna: npu5 %u:%u.%u mapped; polled management only\n", bus, dev, fn);
                return 0;
            }
        }
    }
    klog("amdxdna: no supported 17f0 rev11 NPU\n");
    return -1;
}

static int wait_bit(ewokos_addr_t base, uint32_t off, uint32_t mask) {
    for (uint32_t i = 0; i <= 50; i++) {
        if (rd(base, off) & mask)
            return 0;
        if (i < 50)
            usleep(20000);
    }
    return -1;
}

static int smu_command(uint32_t command, uint32_t argument) {
    wr(NPU_SMU_VA, SMU_RESP, 0);
    wr(NPU_SMU_VA, SMU_ARG, argument);
    wr(NPU_SMU_VA, SMU_CMD, command);
    wr(NPU_SMU_VA, 0, 0);
    wr(NPU_SMU_VA, 0, 1);
    for (uint32_t i = 0; i <= 50; i++) {
        uint32_t response = rd(NPU_SMU_VA, SMU_RESP);
        if (response)
            return response == 1 ? 0 : -1;
        if (i < 50)
            usleep(20000);
    }
    klog("amdxdna: SMU cmd=%x timeout\n", command);
    return -1;
}

static int psp_command(uint32_t command, uint32_t arg0, uint32_t arg1, uint32_t arg2) {
    if (wait_bit(NPU_PSP_VA, PSP_CMD, 0x80000000u) != 0)
        return -1;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    wr(NPU_PSP_VA, PSP_CMD, command);
    wr(NPU_REG_VA, PSP_ARG0, arg0);
    wr(NPU_REG_VA, PSP_ARG1, arg1);
    wr(NPU_REG_VA, PSP_ARG2, arg2 & 0xFFFFFFu);
    wr(NPU_PSP_VA, PSP_INTR, 0);
    wr(NPU_PSP_VA, PSP_INTR, 1);
    if (wait_bit(NPU_PSP_VA, PSP_CMD, 0x80000000u) != 0) {
        klog("amdxdna: PSP cmd=%u timeout\n", command);
        return -1;
    }
    uint32_t status = rd(NPU_REG_VA, PSP_ARG0);
    if (status) {
        klog("amdxdna: PSP cmd=%u response=%x\n", command, status);
        return -1;
    }
    return 0;
}

static int bind_mailbox(void) {
    uint32_t address = 0;
    for (uint32_t i = 0; i <= 50; i++) {
        address = rd(NPU_SRAM_VA, FW_ALIVE);
        if (address)
            break;
        if (i < 50)
            usleep(20000);
    }
    if (address < SRAM_DEVICE_BASE || address - SRAM_DEVICE_BASE > SRAM_SIZE - 64 ||
            (address & 3)) {
        klog("amdxdna: firmware alive descriptor invalid or timed out\n");
        return -1;
    }
    uint32_t descriptor[16];
    for (uint32_t i = 0; i < 16; i++)
        descriptor[i] = rd(NPU_SRAM_VA, address - SRAM_DEVICE_BASE + i * 4);
    int ret = amdxdna_mailbox_init(&_mailbox, NPU_REG_VA, REG_SIZE,
            NPU_SRAM_VA, SRAM_SIZE, descriptor);
    wr(NPU_SRAM_VA, FW_ALIVE, 0);
    if (ret != 0)
        return -1;
    _protocol_major = descriptor[10];
    _protocol_minor = descriptor[11];
    _bound = true;
    return 0;
}

static int status_command(uint32_t opcode, const uint32_t *request, uint32_t size) {
    uint32_t status = UINT32_MAX;
    int ret = amdxdna_mailbox_call(&_mailbox, opcode, request, size, &status, sizeof(status));
    if (ret != sizeof(status) || status) {
        klog("amdxdna: mailbox op=%x ret=%d status=%x\n", opcode, ret, status);
        return -1;
    }
    return 0;
}

static int runtime_config(uint32_t type, uint32_t value) {
    const uint32_t request[] = {type, value, 0};
    return status_command(MSG_RUNTIME_CFG, request, sizeof(request));
}

static int suspend_firmware(void) {
    const uint32_t zero = 0;
    if (status_command(MSG_SUSPEND, &zero, sizeof(zero)) != 0)
        return -1;
    return wait_bit(NPU_REG_VA, PSP_PWAIT, 1);
}

int bsp_amdxdna_fw_start(uint64_t firmware_phys, uint32_t aligned_size) {
    if (!_initialized || _powered || _psp_active || !firmware_phys ||
            (firmware_phys & 0xFFFF) || !aligned_size || (aligned_size & 0xFFFF) ||
            aligned_size >= 0x1000000u || firmware_phys > UINT64_MAX - aligned_size)
        return -1;
    if (smu_command(4, 0) != 0)
        return -1;
    _powered = true;
    if (smu_command(3, 0) != 0)
        goto fail;
    _psp_active = true;
    if (psp_command(1, (uint32_t)firmware_phys, (uint32_t)(firmware_phys >> 32), aligned_size) != 0 ||
            psp_command(2, 1, 0, 0) != 0 || bind_mailbox() != 0)
        goto fail;
    if (runtime_config(5, 1) != 0 || runtime_config(10, 1) != 0)
        goto fail;
    const uint32_t zero = 0;
    if (status_command(MSG_ASSIGN_PASID, &zero, sizeof(zero)) != 0)
        goto fail;
    if (_protocol_major == 7 || (_protocol_major == 6 && _protocol_minor >= 15)) {
        const uint32_t property[] = {0, 0xFF, 0, 30000, 0};
        if (status_command(MSG_UPDATE_PROP, property, sizeof(property)) != 0)
            goto fail;
    }
    if (suspend_firmware() != 0 || status_command(MSG_RESUME, &zero, sizeof(zero)) != 0 ||
            smu_command(8, 0) != 0 || smu_command(7, 0) != 0)
        goto fail;
    bsp_amdxdna_versions_t versions;
    if (bsp_amdxdna_query_versions(&versions) != 0)
        goto fail;
    klog("amdxdna: firmware %u.%u.%u.%u AIE %u.%u; no inference context\n",
            versions.fw_major, versions.fw_minor, versions.fw_sub, versions.fw_build,
            (unsigned)versions.aie_major, (unsigned)versions.aie_minor);
    return 0;
fail:
    bsp_amdxdna_fw_stop();
    return -1;
}

int bsp_amdxdna_query_versions(bsp_amdxdna_versions_t *versions) {
    if (!_bound || !versions)
        return -1;
    const uint32_t zero = 0;
    uint32_t fw[5], aie[2];
    if (amdxdna_mailbox_call(&_mailbox, MSG_QUERY_FW, &zero, sizeof(zero), fw, sizeof(fw)) != sizeof(fw) ||
            fw[0] || amdxdna_mailbox_call(&_mailbox, MSG_QUERY_AIE, &zero, sizeof(zero), aie, sizeof(aie)) != sizeof(aie) ||
            aie[0])
        return -1;
    versions->fw_major = fw[1];
    versions->fw_minor = fw[2];
    versions->fw_sub = fw[3];
    versions->fw_build = fw[4];
    versions->aie_major = (uint16_t)aie[1];
    versions->aie_minor = (uint16_t)(aie[1] >> 16);
    return 0;
}

static uint16_t metadata_u16(const uint8_t *bytes) {
    return (uint16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}

int bsp_amdxdna_query_metadata(bsp_amdxdna_metadata_t *metadata) {
    if (!_bound || metadata == NULL)
        return -1;
    const uint32_t zero = 0;
    uint32_t response[12];
    if (amdxdna_mailbox_call(&_mailbox, MSG_QUERY_METADATA, &zero, sizeof(zero),
            response, sizeof(response)) != sizeof(response) || response[0] != 0)
        return -1;
    const uint8_t *bytes = (const uint8_t *)response;
    bsp_amdxdna_metadata_t candidate = {0};
    candidate.column_size = response[1];
    candidate.aie_major = metadata_u16(bytes + 8);
    candidate.aie_minor = metadata_u16(bytes + 10);
    candidate.columns = metadata_u16(bytes + 12);
    candidate.rows = metadata_u16(bytes + 14);
    if (candidate.column_size == 0 || candidate.columns == 0 || candidate.rows == 0)
        return -1;
    bsp_amdxdna_tile_metadata_t *tiles[] = {&candidate.core, &candidate.memory, &candidate.shim};
    for (uint32_t i = 0; i < 3; i++) {
        tiles[i]->row_count = metadata_u16(bytes + 16 + i * 2);
        tiles[i]->row_start = metadata_u16(bytes + 22 + i * 2);
        tiles[i]->dma_channel_count = metadata_u16(bytes + 28 + i * 2);
        tiles[i]->lock_count = metadata_u16(bytes + 34 + i * 2);
        tiles[i]->event_reg_count = metadata_u16(bytes + 40 + i * 2);
        if (tiles[i]->row_count == 0) continue;
        if (tiles[i]->row_start >= candidate.rows ||
                tiles[i]->row_count > candidate.rows - tiles[i]->row_start)
            return -1;
        for (uint32_t j = 0; j < i; j++) {
            if (tiles[j]->row_count != 0 &&
                    tiles[i]->row_start < tiles[j]->row_start + tiles[j]->row_count &&
                    tiles[j]->row_start < tiles[i]->row_start + tiles[i]->row_count)
                return -1;
        }
    }
    *metadata = candidate;
    return 0;
}

int bsp_amdxdna_create_context(bsp_amdxdna_ctx_t *ctx, uint8_t start_col,
        uint8_t num_col) {
    if (!_bound || ctx == NULL || num_col == 0)
        return -1;
    uint32_t req[7] = {0};
    req[0] = 1u; /* aie_type */
    req[1] = (uint32_t)start_col | ((uint32_t)num_col << 8);
    req[2] = 1u; /* one CQ pair requested, pasid 0 */
    req[5] = 0u; /* sec_comm_target_type */
    req[6] = 2u; /* PRIORITY_HIGH */
    uint32_t rsp[32];
    for (uint32_t i = 0; i < 32; i++)
        rsp[i] = 0;
    int ret = amdxdna_mailbox_call(&_mailbox, MSG_CREATE_CONTEXT, req,
            sizeof(req), rsp, sizeof(rsp));
    if (ret < 12 || rsp[0] != 0) {
        klog("amdxdna: create context ret=%d status=%x\n", ret,
                (unsigned)rsp[0]);
        return -1;
    }
    ctx->context_id = rsp[1];
    ctx->msix_id = (uint16_t)(rsp[2] & 0xffffu);
    ctx->num_cq_pairs = (uint8_t)((rsp[2] >> 16) & 0xffu);
    ctx->x2i_head = ret >= 16 ? rsp[3] : 0;
    ctx->x2i_tail = ret >= 20 ? rsp[4] : 0;
    ctx->x2i_buf = ret >= 24 ? rsp[5] : 0;
    ctx->x2i_size = ret >= 28 ? rsp[6] : 0;
    ctx->i2x_head = ret >= 32 ? rsp[7] : 0;
    ctx->i2x_tail = ret >= 36 ? rsp[8] : 0;
    ctx->i2x_buf = ret >= 40 ? rsp[9] : 0;
    ctx->i2x_size = ret >= 44 ? rsp[10] : 0;
    return 0;
}

int bsp_amdxdna_map_host_buf(uint32_t context_id, uint64_t phys,
        uint64_t size) {
    if (!_bound || !phys || !size)
        return -1;
    uint32_t req[5];
    req[0] = context_id;
    req[1] = (uint32_t)phys;
    req[2] = (uint32_t)(phys >> 32);
    req[3] = (uint32_t)size;
    req[4] = (uint32_t)(size >> 32);
    uint32_t rsp[4] = {0};
    int ret = amdxdna_mailbox_call(&_mailbox, MSG_MAP_HOST_BUFFER, req,
            sizeof(req), rsp, sizeof(rsp));
    if (ret < 4 || rsp[0] != 0) {
        slog("amdxdna: map host buffer ret=%d status=%x\n", ret,
                (unsigned)rsp[0]);
        return -1;
    }
    return 0;
}

static int ctx_mailbox_open(const bsp_amdxdna_ctx_t *ctx) {
    uint32_t tx_tail_reg, tx_head_reg, tx_buf;
    uint32_t rx_tail_reg, rx_head_reg, rx_buf;
    if (!_bound || ctx == NULL || !ctx->x2i_size || !ctx->i2x_size)
        return -1;
    if (_ctx_mbox_active && _ctx_mbox_id == ctx->context_id)
        return 0;
    if (ctx->x2i_head < MBOX_DEVICE_BASE ||
            ctx->x2i_tail < MBOX_DEVICE_BASE ||
            ctx->i2x_head < MBOX_DEVICE_BASE ||
            ctx->i2x_tail < MBOX_DEVICE_BASE ||
            ctx->x2i_buf < SRAM_DEVICE_BASE ||
            ctx->i2x_buf < SRAM_DEVICE_BASE)
        return -1;
    tx_head_reg = ctx->x2i_head - MBOX_DEVICE_BASE;
    tx_tail_reg = ctx->x2i_tail - MBOX_DEVICE_BASE;
    tx_buf = ctx->x2i_buf - SRAM_DEVICE_BASE;
    rx_head_reg = ctx->i2x_head - MBOX_DEVICE_BASE;
    rx_tail_reg = ctx->i2x_tail - MBOX_DEVICE_BASE;
    rx_buf = ctx->i2x_buf - SRAM_DEVICE_BASE;
    if (amdxdna_mailbox_init_channel(&_ctx_mbox, NPU_REG_VA, REG_SIZE,
            NPU_SRAM_VA, SRAM_SIZE, tx_tail_reg, tx_head_reg,
            tx_buf, ctx->x2i_size, rx_tail_reg, rx_head_reg,
            rx_buf, ctx->i2x_size) != 0) {
        klog("amdxdna: context mailbox init failed\n");
        return -1;
    }
    _ctx_mbox_id = ctx->context_id;
    _ctx_mbox_active = true;
    return 0;
}

int bsp_amdxdna_config_cu(const bsp_amdxdna_ctx_t *ctx,
        uint64_t pdi_dev_addr, uint8_t cu_func, uint32_t *status) {
    if (!_bound || ctx == NULL || status == NULL || (pdi_dev_addr & 0x7fffu))
        return -1;
    if (ctx_mailbox_open(ctx) != 0)
        return -1;
    uint32_t req[33];
    memset(req, 0, sizeof(req));
    req[0] = 1u; /* num_cus */
    uint64_t pdi = pdi_dev_addr >> 15;
    if (pdi & ~0x1ffffULL)
        return -1;
    req[1] = (uint32_t)pdi | ((uint32_t)cu_func << 17);
    uint32_t rsp[4] = {0};
    int ret = amdxdna_mailbox_call(&_ctx_mbox, MSG_CONFIG_CU, req,
            sizeof(req), rsp, sizeof(rsp));
    if (ret < 4) {
        *status = UINT32_MAX;
        klog("amdxdna: config CU transport ret=%d\n", ret);
        return -1;
    }
    *status = rsp[0];
    return rsp[0] == 0 ? 0 : -1;
}

int bsp_amdxdna_exec_cu_cf(const bsp_amdxdna_ctx_t *ctx,
        uint64_t chain_dev_addr, uint32_t chain_size, uint32_t count,
        uint32_t *status, uint32_t *fail_idx, uint32_t *fail_status) {
    if (!_bound || ctx == NULL || status == NULL || fail_idx == NULL ||
            fail_status == NULL || chain_size == 0 || count == 0)
        return -1;
    if (ctx_mailbox_open(ctx) != 0)
        return -1;
    uint32_t req[4];
    req[0] = (uint32_t)chain_dev_addr;
    req[1] = (uint32_t)(chain_dev_addr >> 32);
    req[2] = chain_size;
    req[3] = count;
    uint32_t rsp[8] = {0};
    int ret = amdxdna_mailbox_call(&_ctx_mbox, MSG_CHAIN_EXEC_CF, req,
            sizeof(req), rsp, sizeof(rsp));
    if (ret < 4) {
        *status = UINT32_MAX;
        *fail_idx = UINT32_MAX;
        *fail_status = UINT32_MAX;
        klog("amdxdna: chain exec transport ret=%d\n", ret);
        return -1;
    }
    *status = rsp[0];
    *fail_idx = ret >= 8 ? rsp[1] : UINT32_MAX;
    *fail_status = ret >= 12 ? rsp[2] : UINT32_MAX;
    return rsp[0] == 0 ? 0 : -1;
}

int bsp_amdxdna_query_app_health(uint32_t context_id, uint64_t buf_pa,
        uint32_t buf_size, uint32_t *required_size) {
    if (!_bound || !buf_pa || buf_size == 0)
        return -1;
    uint32_t req[4];
    req[0] = context_id;
    req[1] = buf_size;
    req[2] = (uint32_t)buf_pa;
    req[3] = (uint32_t)(buf_pa >> 32);
    uint32_t rsp[10] = {0};
    int ret = amdxdna_mailbox_call(&_mailbox, MSG_APP_HEALTH, req,
            sizeof(req), rsp, sizeof(rsp));
    if (ret < 8 || rsp[0] != 0) {
        slog("amdxdna: app health ret=%d status=%x\n", ret,
                (unsigned)rsp[0]);
        return -1;
    }
    if (required_size)
        *required_size = rsp[1];
    return 0;
}

int bsp_amdxdna_query_telemetry(uint32_t type, uint64_t buf_pa,
        uint32_t buf_size, uint32_t *out_size, uint32_t *major,
        uint32_t *minor) {
    if (!_bound || !buf_pa || !buf_size || type == 0 || type >= 5)
        return -1;
    uint32_t req[4];
    req[0] = type;
    req[1] = (uint32_t)buf_pa;
    req[2] = (uint32_t)(buf_pa >> 32);
    req[3] = buf_size;
    uint32_t rsp[8] = {0};
    int ret = amdxdna_mailbox_call(&_mailbox, MSG_TELEMETRY, req,
            sizeof(req), rsp, sizeof(rsp));
    if (ret < 16 || rsp[3] != 0) {
        slog("amdxdna: telemetry ret=%d status=%x size=%u\n", ret,
                (unsigned)rsp[3], (unsigned)rsp[2]);
        return -1;
    }
    if (out_size)
        *out_size = rsp[2];
    if (major)
        *major = rsp[0];
    if (minor)
        *minor = rsp[1];
    return 0;
}

int bsp_amdxdna_query_col_status(uint64_t buf_pa, uint32_t buf_size,
        uint32_t num_cols, uint32_t aie_bitmap, uint32_t *out_size) {
    if (!_bound || !buf_pa || !buf_size)
        return -1;
    uint32_t req[5];
    req[0] = (uint32_t)buf_pa;
    req[1] = (uint32_t)(buf_pa >> 32);
    req[2] = buf_size;
    req[3] = num_cols;
    req[4] = aie_bitmap;
    uint32_t rsp[4] = {0};
    int ret = amdxdna_mailbox_call(&_mailbox, MSG_QUERY_COL_STATUS, req,
            sizeof(req), rsp, sizeof(rsp));
    if (ret < 8 || rsp[0] != 0) {
        slog("amdxdna: query col status ret=%d status=%x\n", ret,
                (unsigned)rsp[0]);
        return -1;
    }
    if (out_size)
        *out_size = rsp[1];
    return 0;
}

int bsp_amdxdna_destroy_context(uint32_t context_id) {
    if (!_bound)
        return -1;
    if (_ctx_mbox_active && _ctx_mbox_id == context_id) {
        _ctx_mbox_active = false;
        _ctx_mbox_id = 0;
        _ctx_mbox.ready = false;
    }
    uint32_t req[1] = {context_id};
    uint32_t rsp[4] = {0};
    int ret = amdxdna_mailbox_call(&_mailbox, MSG_DESTROY_CONTEXT, req,
            sizeof(req), rsp, sizeof(rsp));
    if (ret < 4 || rsp[0] != 0) {
        klog("amdxdna: destroy context ret=%d status=%x\n", ret,
                (unsigned)rsp[0]);
        return -1;
    }
    return 0;
}

int bsp_amdxdna_fw_stop(void) {
    if (!_initialized)
        return -1;
    _ctx_mbox_active = false;
    _ctx_mbox_id = 0;
    if (_bound) {
        for (uint32_t type = 1; type <= 4; type++)
            if (runtime_config(type, 1) != 0)
                break;
        if (suspend_firmware() != 0)
            klog("amdxdna: suspend failed; forcing PSP shutdown\n");
        _bound = false;
    }
    int ret = 0;
    if (_psp_active) {
        if (psp_command(3, 0, 0, 0) == 0)
            _psp_active = false;
        else
            ret = -1;
    }
    if (_powered) {
        if (smu_command(8, 0) != 0 || smu_command(7, 0) != 0)
            ret = -1;
        if (smu_command(4, 0) == 0)
            _powered = false;
        else
            ret = -1;
    }
    return ret;
}
