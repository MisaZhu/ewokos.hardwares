/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "adt.h"
#include "assert.h"
#include "malloc.h"
#include "smc.h"
#include <string.h>
#include "types.h"
#include "utils.h"
#include "m4_plat.h"

#define SMC_READ_KEY         0x10
#define SMC_WRITE_KEY        0x11
#define SMC_GET_KEY_BY_INDEX 0x12
#define SMC_GET_KEY_INFO     0x13
#define SMC_INITIALIZE       0x17
#define SMC_NOTIFICATION     0x18
#define SMC_RW_KEY           0x20

#define SMC_MSG_TYPE GENMASK(7, 0)
#define SMC_MSG_ID   GENMASK(15, 12)

#define SMC_WRITE_KEY_SIZE GENMASK(23, 16)
#define SMC_WRITE_KEY_KEY  GENMASK(63, 32)

#define SMC_RESULT_RESULT GENMASK(7, 0)
#define SMC_RESULT_ID     GENMASK(15, 12)
#define SMC_RESULT_SIZE   GENMASK(31, 16)
#define SMC_RESULT_VALUE  GENMASK(63, 32)

#define SMC_NUM_IDS 16

#define SMC_ENDPOINT        0x20
#define SMC_SHMEM_SIZE      0x1000
#define SMC_SESSION_TIMEOUT (5 * USEC_PER_SEC)

struct smc_dev {
    asc_dev_t *asc;
    rtkit_dev_t *rtkit;

    u64 sram_base;
    u64 sram_size;
    void *shmem;
    u32 msgid;

    bool outstanding[SMC_NUM_IDS];
    u64 ret[SMC_NUM_IDS];
};

static int smc_handle_msg(smc_dev_t *smc, u64 msg)
{
    if (!smc->shmem) {
        if (msg && !(msg & 3) && msg >= smc->sram_base &&
            msg - smc->sram_base <= smc->sram_size - SMC_SHMEM_SIZE) {
            smc->shmem = m4_map_ram_nc(msg, SMC_SHMEM_SIZE);
            if (!smc->shmem) {
                printf("SMC: failed to map shared memory 0x%lx\n", msg);
                return -1;
            }
            return 0;
        }
        if (FIELD_GET(SMC_MSG_TYPE, msg) == SMC_NOTIFICATION)
            return 0;

        printf("SMC: invalid shared memory address 0x%lx\n", msg);
        return -1;
    }

    u8 result = FIELD_GET(SMC_RESULT_RESULT, msg);
    u8 id = FIELD_GET(SMC_RESULT_ID, msg);
    if (result == SMC_NOTIFICATION) {
        printf("SMC: Notification: 0x%08lx\n", FIELD_GET(SMC_RESULT_VALUE, msg));
        return 0;
    }
    if (!smc->outstanding[id])
        return 0;

    smc->ret[id] = msg;
    smc->outstanding[id] = false;
    return 0;
}

static int smc_work(smc_dev_t *smc)
{
    int ret;
    struct rtkit_message msg;

    while ((ret = rtkit_recv(smc->rtkit, &msg)) == 0)
        ;

    if (ret < 0) {
        printf("SMC: rtkit_recv failed!\n");
        return ret;
    }

    if (msg.ep != SMC_ENDPOINT) {
        printf("SMC: received message for unexpected endpoint 0x%02x\n", msg.ep);
        return 0;
    }

    return smc_handle_msg(smc, msg.msg);
}

static bool smc_send(smc_dev_t *smc, u64 message)
{
    struct rtkit_message msg;

    msg.ep = SMC_ENDPOINT;
    msg.msg = message;

    return rtkit_send(smc->rtkit, &msg);
}

static int smc_cmd(smc_dev_t *smc, u64 message)
{
    u8 id = smc->msgid++ & 0xF;
    assert(!smc->outstanding[id]);
    smc->outstanding[id] = true;
    rtkit_set_deadline(smc->rtkit, SMC_SESSION_TIMEOUT);

    message |= FIELD_PREP(SMC_MSG_ID, id);

    if (!smc_send(smc, message)) {
        printf("SMC: smc_cmd[0x%x] send failed\n", id);
        smc->outstanding[id] = false;
        rtkit_set_deadline(smc->rtkit, 0);
        return -1;
    }
    while (smc->outstanding[id]) {
        int ret = smc_work(smc);
        if (ret < 0) {
            smc->outstanding[id] = false;
            rtkit_set_deadline(smc->rtkit, 0);
            return ret;
        }
    }

    u64 result = smc->ret[id];
    u32 ret = FIELD_GET(SMC_RESULT_RESULT, result);
    rtkit_set_deadline(smc->rtkit, 0);
    if (ret) {
        printf("SMC: smc_cmd[0x%x] failed: %u\n", id, ret);
        return ret;
    }

    return 0;
}

void smc_release(smc_dev_t *smc)
{
    rtkit_free(smc->rtkit);
    asc_free(smc->asc);
    free(smc);
}

void smc_shutdown(smc_dev_t *smc)
{
    rtkit_quiesce(smc->rtkit);
    smc_release(smc);
}

smc_dev_t *smc_init(void)
{
    smc_dev_t *smc = calloc(1, sizeof(smc_dev_t));
    if (!smc)
        return NULL;

    smc->asc = asc_init("/arm-io/smc");
    if (!smc->asc) {
        printf("SMC: failed to initialize ASC\n");
        goto out_free;
    }

    int smc_path[8];
    int node = adt_path_offset_trace(adt, "/arm-io/smc", smc_path);
    if (node < 0 || adt_get_reg(adt, smc_path, "reg", 1, &smc->sram_base, &smc->sram_size) < 0) {
        printf("SMC: failed to get SRAM reg[1]\n");
        goto out_asc;
    }
    if (smc->sram_size < SMC_SHMEM_SIZE || smc->sram_base > UINT64_MAX - smc->sram_size) {
        printf("SMC: invalid SRAM range: base 0x%lx, size 0x%lx\n", smc->sram_base, smc->sram_size);
        goto out_asc;
    }

    smc->rtkit = rtkit_init("smc", smc->asc, NULL, NULL, NULL, true);
    if (!smc->rtkit) {
        printf("SMC: failed to initialize RTKit\n");
        goto out_asc;
    }
    rtkit_set_sram_range(smc->rtkit, smc->sram_base, smc->sram_size);
    rtkit_set_deadline(smc->rtkit, SMC_SESSION_TIMEOUT);

    if (!rtkit_boot(smc->rtkit)) {
        /* A previous client (displayd HDMI power) may have left the SMC
         * RTKit running without quiescing it.  Reattach to the existing
         * endpoint instead of failing; reset the deadline consumed by the
         * failed HELLO wait and re-issue the endpoint start/INITIALIZE. */
        printf("SMC: RTKit boot failed, reattaching to running SMC\n");
        rtkit_set_deadline(smc->rtkit, SMC_SESSION_TIMEOUT);
        if (!rtkit_start_ep(smc->rtkit, SMC_ENDPOINT))
            printf("SMC: reattach start_ep failed\n");
    } else if (!rtkit_start_ep(smc->rtkit, SMC_ENDPOINT)) {
        printf("SMC: failed start SMC endpoint\n");
        goto out_rtkit;
    }

    u64 initialize =
        FIELD_PREP(SMC_MSG_TYPE, SMC_INITIALIZE) | FIELD_PREP(SMC_MSG_ID, smc->msgid++);

    if (!smc_send(smc, initialize)) {
        printf("SMC: INITIALIZE send failed\n");
        goto out_rtkit;
    }

    while (!smc->shmem) {
        int ret = smc_work(smc);
        if (ret < 0)
            goto out_rtkit;
    }
    rtkit_set_deadline(smc->rtkit, 0);

    return smc;

out_rtkit:
    rtkit_free(smc->rtkit);
out_asc:
    asc_free(smc->asc);
out_free:
    free(smc);
    return NULL;
}

static int smc_write_key(smc_dev_t *smc, u32 key, const void *data, u32 len)
{
    if (!smc || !smc->shmem) {
        printf("SMC: shared memory unavailable\n");
        return -1;
    }
    if (data == NULL || len == 0 || len > 255)
        return -1;

    memcpy(smc->shmem, data, len);
    u64 msg = FIELD_PREP(SMC_MSG_TYPE, SMC_WRITE_KEY);
    msg |= FIELD_PREP(SMC_WRITE_KEY_SIZE, len);
    msg |= FIELD_PREP(SMC_WRITE_KEY_KEY, key);

    return smc_cmd(smc, msg);
}

int smc_write_u32(smc_dev_t *smc, u32 key, u32 value)
{
    return smc_write_key(smc, key, &value, sizeof(value));
}

int smc_write_flag(smc_dev_t *smc, u32 key, bool value)
{
    u8 flag = value ? 1 : 0;
    return smc_write_key(smc, key, &flag, sizeof(flag));
}

int smc_read_u32(smc_dev_t *smc, u32 key, u32 *value)
{
    if (!smc || !smc->shmem || !value)
        return -1;

    u8 id = smc->msgid++ & 0xF;
    assert(!smc->outstanding[id]);
    smc->outstanding[id] = true;
    rtkit_set_deadline(smc->rtkit, SMC_SESSION_TIMEOUT);

    u64 message = FIELD_PREP(SMC_MSG_TYPE, SMC_READ_KEY);
    message |= FIELD_PREP(SMC_WRITE_KEY_SIZE, 4u);
    message |= FIELD_PREP(SMC_WRITE_KEY_KEY, key);
    message |= FIELD_PREP(SMC_MSG_ID, id);

    if (!smc_send(smc, message)) {
        smc->outstanding[id] = false;
        rtkit_set_deadline(smc->rtkit, 0);
        return -1;
    }
    while (smc->outstanding[id]) {
        int ret = smc_work(smc);
        if (ret < 0) {
            smc->outstanding[id] = false;
            rtkit_set_deadline(smc->rtkit, 0);
            return ret;
        }
    }
    u64 result = smc->ret[id];
    rtkit_set_deadline(smc->rtkit, 0);
    u32 ret = FIELD_GET(SMC_RESULT_RESULT, result);
    if (ret) {
        printf("SMC: read key 0x%x failed: %u\n", key, ret);
        return (int)ret;
    }
    u32 size = FIELD_GET(SMC_RESULT_SIZE, result);
    if (size == 0 || size > 4) {
        printf("SMC: read key 0x%x bad size %u\n", key, size);
        return -1;
    }
    *value = FIELD_GET(SMC_RESULT_VALUE, result);
    return 0;
}
