#include <types.h>
#include <ctype.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <pthread.h>

#include <utils/log.h>
#include <utils/utils.h>

#include "fwil_types.h"
#include "command.h"
#include "brcm.h"
#include "core.h"
#include "chip.h"
#include "brcm_hw_ids.h"
#include "brcmu_wifi.h"
#include "fweh.h"
#include "nl80211.h"
#include "firmware.h"

extern int m4_wlan_dcmd(int ifidx, uint32_t cmd, void *buf, uint32_t len,
        int set, int32_t *fwerr, uint32_t *ret_len);
extern uint8_t* brcmf_fw_get_txcap(uint32_t* len);

#define TOE_TX_CSUM_OL      0x00000001
#define TOE_RX_CSUM_OL      0x00000002

/* For supporting multiple interfaces */
#define BRCMF_MAX_IFS   16

/* Small, medium and maximum buffer size for dcmd
 */
#define BRCMF_DCMD_SMLEN    256
#define BRCMF_DCMD_MEDLEN   1536
#define BRCMF_DCMD_MAXLEN   8192
#define WL_ESCAN_ACTION_START 1
#define WL_ESCAN_ACTION_ABORT 3
#define BRCMF_ESCAN_SYNC_ID 0x1234
/* Max stale-response skips while waiting for a dcmd completion; keeps
 * every dcmd bounded so a connect can never hang on the response path. */
#define BRCMF_BCDC_CMPLT_MAX_TRIES 4

static void brcmf_eventmask_set(int8_t *mask, uint32_t event)
{
    if ((event / 8) < BRCMF_EVENTING_MASK_LEN)
        mask[event / 8] |= (1 << (event % 8));
}

static const int8_t brcmf_eventmask_legacy[BRCMF_EVENTING_MASK_LEN] = {
    0x61, 0x15, 0x0b, 0x00, 0x02, 0x42, 0xc0, 0x11,
    0x60, 0x09, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00
};

static const char *brcmf_cmd_name(uint32_t cmd)
{
    switch (cmd) {
    case BRCMF_C_UP:
        return "UP";
    case BRCMF_C_SET_SSID:
        return "SET_SSID";
    case BRCMF_C_SCAN:
        return "SCAN";
    case BRCMF_C_SCAN_RESULTS:
        return "SCAN_RESULTS";
    case BRCMF_C_GET_REVINFO:
        return "GET_REVINFO";
    case BRCMF_C_SET_SCAN_CHANNEL_TIME:
        return "SET_SCAN_CHANNEL_TIME";
    case BRCMF_C_SET_SCAN_UNASSOC_TIME:
        return "SET_SCAN_UNASSOC_TIME";
    case BRCMF_C_SET_VAR:
        return "SET_VAR";
    case BRCMF_C_GET_VAR:
        return "GET_VAR";
    case BRCMF_C_SET_WSEC_PMK:
        return "SET_WSEC_PMK";
    default:
        return "CMD";
    }
}

static bool brcmf_fwerr_is_ignorable(uint32_t cmd, bool set, int32_t fwerr,
        const void* data)
{
    /*
     * Some 4345/43455 firmwares reject SET_ASSOC_PREFER even though normal
     * join flow works with join_pref alone. Treat this as an optional hint.
     */
    if (set && cmd == BRCMF_C_SET_ASSOC_PREFER && fwerr == -13)
        return true;
    /* BCM4388 firmware does not accept the optional join_pref hint. */
    if (set && cmd == BRCMF_C_SET_VAR && data != NULL &&
            strcmp((const char*)data, "join_pref") == 0)
        return true;
    return false;
}

/* IOCTL from host to device are limited in length. A device can only handle
 * ethernet frame size. This limitation is to be applied by protocol layer.
 */
#define BRCMF_TX_IOCTL_MAX_MSG_SIZE (1518)

#define BRCMF_AMPDU_RX_REORDER_MAXFLOWS     256

/* Length of firmware version string stored for
 * ethtool driver info which uses 32 bytes as well.
 */
#define BRCMF_DRIVER_FIRMWARE_VERSION_LEN   32

#define NDOL_MAX_ENTRIES    8

/* BCDC flag definitions */
#define BCDC_DCMD_ERROR     0x01        /* 1=cmd failed */
#define BCDC_DCMD_SET       0x02        /* 0=get, 1=set cmd */
#define BCDC_DCMD_IF_MASK   0xF000      /* I/F index */
#define BCDC_DCMD_IF_SHIFT  12
#define BCDC_DCMD_ID_MASK   0xFFFF0000  /* id an cmd pairing */
#define BCDC_DCMD_ID_SHIFT  16      /* ID Mask shift bits */
#define BCDC_DCMD_ID(flags) \
    (((flags) & BCDC_DCMD_ID_MASK) >> BCDC_DCMD_ID_SHIFT)

/*
 * BCDC header - Broadcom specific extension of CDC.
 * Used on data packets to convey priority across USB.
 */
#define BCDC_HEADER_LEN     4
#define BCDC_PROTO_VER      2   /* Protocol version */
#define BCDC_FLAG_VER_MASK  0xf0    /* Protocol version mask */
#define BCDC_FLAG_VER_SHIFT 4   /* Protocol version shift */
#define BCDC_FLAG_SUM_GOOD  0x04    /* Good RX checksums */
#define BCDC_FLAG_SUM_NEEDED    0x08    /* Dongle needs to do TX checksums */
#define BCDC_PRIORITY_MASK  0x7
#define BCDC_FLAG2_IF_MASK  0x0f    /* packet rx interface in APSTA */
#define BCDC_FLAG2_IF_SHIFT 0

#define BCDC_GET_IF_IDX(hdr) \
    ((int)((((hdr)->flags2) & BCDC_FLAG2_IF_MASK) >> BCDC_FLAG2_IF_SHIFT))
#define BCDC_SET_IF_IDX(hdr, idx) \
    ((hdr)->flags2 = (((hdr)->flags2 & ~BCDC_FLAG2_IF_MASK) | \
    ((idx) << BCDC_FLAG2_IF_SHIFT)))

struct brcmf_proto_bcdc_dcmd {
    __le32 cmd; /* dongle command value */
    __le32 len; /* lower 16: output buflen;
             * upper 16: input buflen (excludes header) */
    __le32 flags;   /* flag defns given below */
    __le32 status;  /* status code returned from the device */
};

static uint8_t proto_buf[8192];
static uint8_t temp[8192];
static uint8_t mac_addr[6];
static uint32_t reqid = 0;

/*
 * Serializes the BCDC command exchange. proto_buf/temp/reqid are shared
 * globals and the worker thread (preinit/scan/connect/housekeeping ioctls)
 * races the vdevice cmd handler thread (manual scan/connect). Without this
 * lock a concurrent ioctl clobbers the request id and both callers match
 * each other's replies. Initialized once from brcmf_sync_init() before any
 * thread issues commands.
 */
static pthread_mutex_t brcmf_cmd_mutex;

void brcmf_cmd_init(void)
{
    pthread_mutex_init(&brcmf_cmd_mutex, NULL);
}

static int
brcmf_proto_bcdc_set_dcmd(int ifidx, uint cmd,
              void *buf, uint len, int32_t *fwerr)
{
    return m4_wlan_dcmd(ifidx, cmd, buf, len, 1, fwerr, NULL);
}

static int
brcmf_proto_bcdc_query_dcmd(int ifidx, uint cmd,
                void *buf, uint len, int32_t *fwerr)
{
    uint32_t rl = 0;
    return m4_wlan_dcmd(ifidx, cmd, buf, len, 0, fwerr, &rl);
}

static int32_t
brcmf_fil_cmd_data(int ifidx, uint32_t cmd, void *data, uint32_t len, bool set)
{
    int32_t err, fwerr;
    const char *iovar_name = NULL;

    if (cmd == BRCMF_C_SET_VAR && data)
        iovar_name = (const char *)data;

    if (data != NULL)
        len = min_t(uint, len, BRCMF_DCMD_MAXLEN);

    pthread_mutex_lock(&brcmf_cmd_mutex);
    if (set)
        err = brcmf_proto_bcdc_set_dcmd(ifidx, cmd,
                       data, len, &fwerr);
    else
        err = brcmf_proto_bcdc_query_dcmd(ifidx, cmd,
                         data, len, &fwerr);
    pthread_mutex_unlock(&brcmf_cmd_mutex);

    if (err) {
        brcm_log("cmd %s(%u) failed: error=%d set=%d len=%u\n",
              brcmf_cmd_name(cmd), cmd, err, set ? 1 : 0, len);
    } else if (fwerr < 0) {
        if (brcmf_fwerr_is_ignorable(cmd, set, fwerr, data))
            return 0;
        brcm_log("cmd %s(%u) firmware error: %d set=%d len=%u\n",
              brcmf_cmd_name(cmd), cmd, fwerr, set ? 1 : 0, len);
        err = -EBADE;
    }
    return err;
}

int32_t brcmf_fil_cmd_data_set(int ifidx, uint32_t cmd, void *data, uint32_t len)
{
    int32_t err;
    err = brcmf_fil_cmd_data(ifidx, cmd, data, len, true);
    return err;
}

int32_t brcmf_fil_cmd_data_get(int ifidx, uint32_t cmd, void *data, uint32_t len)
{
    int32_t err;

    err = brcmf_fil_cmd_data(ifidx, cmd, data, len, false);

    return err;
}

int32_t brcmf_fil_cmd_int_set(int ifidx, uint32_t cmd, uint32_t data)
{
    return brcmf_fil_cmd_data(ifidx, cmd, &data, sizeof(data), true);
}

int32_t brcmf_fil_cmd_int_get(int ifidx, uint32_t cmd, uint32_t *data)
{
    int32_t err;
    __le32 data_le = cpu_to_le32(*data);

    err = brcmf_fil_cmd_data(ifidx, cmd, &data_le, sizeof(data_le), false);
    *data = le32_to_cpu(data_le);

    return err;
}

static uint32_t
brcmf_create_iovar(char *name, const char *data, uint32_t datalen,
           uint8_t *buf, uint32_t buflen)
{
    uint32_t len;

    len = strlen(name) + 1;

    if ((len + datalen) > buflen)
        return 0;

    memcpy(buf, name, len);

    /* append data onto the end of the name string */
    if (data && datalen)
        memcpy(&buf[len], data, datalen);

    return len + datalen;
}

int32_t brcmf_fil_iovar_data_set(int ifidx, char *name, const void *data,
             uint32_t len)
{
    int32_t err;
    uint32_t buflen;

    buflen = brcmf_create_iovar(name, data, len, proto_buf,
                    sizeof(proto_buf));
    if (buflen) {
        err = brcmf_fil_cmd_data(ifidx, BRCMF_C_SET_VAR, proto_buf,
                     buflen, true);
    } else {
        err = -EPERM;
        brcm_log("Creating iovar failed\n");
    }

    if (err < 0)
        brcm_log("iovar set %s failed (%d)\n", name, err);

    return err;
}

int32_t brcmf_fil_iovar_data_get(int ifidx, char *name, void *data,
             uint32_t len)
{
    int32_t err;
    uint32_t buflen;

    buflen = brcmf_create_iovar(name, data, len, proto_buf,
                    sizeof(proto_buf));
    if (buflen) {
        err = brcmf_fil_cmd_data(ifidx, BRCMF_C_GET_VAR, proto_buf,
                     buflen, false);
        if (err == 0)
            memcpy(data, proto_buf, len);
    } else {
        err = -EPERM;
        brcm_log("Creating iovar failed\n");
    }

    if (err < 0)
        brcm_log("iovar get %s failed (%d)\n", name, err);

    return err;
}


int32_t brcmf_fil_iovar_int_set(int ifidx, char *name, uint32_t data)
{
    return brcmf_fil_iovar_data_set(ifidx, name, &data, sizeof(data));
}

int32_t brcmf_fil_iovar_int_get(int ifidx, char *name, uint32_t *data)
{
    __le32 data_le = cpu_to_le32(*data);
    int32_t err;

    err = brcmf_fil_iovar_data_get(ifidx, name, &data_le, sizeof(data_le));
    if (err == 0)
        *data = le32_to_cpu(data_le);
    return err;
}

static int brcmf_c_download(int ifidx, const char* var, uint16_t flag,
                struct brcmf_dload_data_le *dload_buf,
                uint32_t len)
{
    int32_t err;

    flag |= (DLOAD_HANDLER_VER << DLOAD_FLAG_VER_SHIFT);
    dload_buf->flag = cpu_to_le16(flag);
    dload_buf->dload_type = cpu_to_le16(DL_TYPE_CLM);
    dload_buf->len = cpu_to_le32(len);
    dload_buf->crc = cpu_to_le32(0);
    len = sizeof(*dload_buf) + len;

    err = brcmf_fil_iovar_data_set(ifidx, (char*)var, dload_buf, len);

    return err;
}

static int brcmf_set_join_pref(int ifidx)
{
    struct brcmf_join_pref_params join_pref_params[2];

    join_pref_params[0].type = BRCMF_JOIN_PREF_RSSI_DELTA;
    join_pref_params[0].len = 2;
    join_pref_params[0].rssi_gain = 0x8;
    join_pref_params[0].band = 0x1;
    join_pref_params[1].type = BRCMF_JOIN_PREF_RSSI;
    join_pref_params[1].len = 2;
    join_pref_params[1].rssi_gain = 0;
    join_pref_params[1].band = 0;
    int err = brcmf_fil_iovar_data_set(0, "join_pref", &join_pref_params,
                       sizeof(join_pref_params));
    return err;
}

/* Join with specific  SSID
*/
static int brcmf_join(int ifidx, const char* ssid)
{
    struct brcmf_join_params_fixed_le {
        struct brcmf_ssid_le ssid_le;
        u8 bssid[ETH_ALEN];
        __le32 chanspec_num;
    } join_params = {0};
    int params_size = sizeof(join_params);

    int ssid_len = min(strlen(ssid), 32);
    join_params.ssid_le.SSID_len = cpu_to_le32(ssid_len);
    memcpy(&join_params.ssid_le.SSID, ssid, ssid_len);
    memset(join_params.bssid, 0xFF, ETH_ALEN);
    join_params.chanspec_num = cpu_to_le32(0);

    brcmf_set_join_pref(0);

    int err  = brcmf_fil_cmd_data_set(ifidx, BRCMF_C_SET_SSID, &join_params,
                     params_size);

    return err;
}

static int brcmf_c_download_blob(int ifidx, const uint8_t* data,
        uint32_t datalen, const char* loadvar, const char* statvar)
{
    struct brcmf_dload_data_le *chunk_buf;
    uint32_t chunk_len;
    uint32_t cumulative_len;
    uint16_t dl_flag = DL_BEGIN;
    uint32_t status;
    int32_t err = 0;

    if (!data || datalen == 0)
        return 0;

    chunk_buf = malloc(sizeof(*chunk_buf) + MAX_CHUNK_LEN);
    if (!chunk_buf)
        return -ENOMEM;

    cumulative_len = 0;
    do {
        if (datalen > MAX_CHUNK_LEN) {
            chunk_len = MAX_CHUNK_LEN;
        } else {
            chunk_len = datalen;
            dl_flag |= DL_END;
        }
        memcpy(chunk_buf->data, data + cumulative_len, chunk_len);
        err = brcmf_c_download(ifidx, loadvar, dl_flag, chunk_buf, chunk_len);
        dl_flag &= ~DL_BEGIN;
        cumulative_len += chunk_len;
        datalen -= chunk_len;
    } while ((datalen > 0) && (err == 0));

    if (err) {
        brcm_log("%s failed (%d)\n", loadvar, err);
        err = brcmf_fil_iovar_int_get(ifidx, (char*)statvar, &status);
        if (err)
            brcm_log("get %s failed (%d)\n", statvar, err);
        err = -EIO;
    }
    free(chunk_buf);
    return err;
}

static int brcmf_c_process_clm_blob(int ifidx)
{
    uint32_t datalen = 0;
    uint8_t* clm = brcmf_fw_get_clm(&datalen);
    if (!clm || datalen == 0)
        return 0;
    return brcmf_c_download_blob(ifidx, clm, datalen, "clmload", "clmload_status");
}

static int brcmf_c_process_txcap_blob(int ifidx)
{
    uint32_t datalen = 0;
    uint8_t* txcap = brcmf_fw_get_txcap(&datalen);
    if (!txcap || datalen == 0)
        return 0;
    brcm_log("wlan: TxCap blob found, loading\n");
    return brcmf_c_download_blob(ifidx, txcap, datalen, "txcapload", "txcapload_status");
}


int brcmf_c_preinit_dcmds(void)
{
    uint8_t buf[BRCMF_DCMD_SMLEN];
    uint8_t desired_mac[6];
    struct brcmf_rev_info_le revinfo;
    struct brcmf_rev_info ri;
    int32_t err = 0;
    int chip = 0;
    int chiprev = 0;

    if (brcmf_fw_get_macaddr(desired_mac)) {
        err = brcmf_fil_iovar_data_set(0, "cur_etheraddr", desired_mac,
                           sizeof(desired_mac));
        if (err < 0) {
            brcm_log("Setting cur_etheraddr failed, %d\n", err);
        } else {
            memcpy(mac_addr, desired_mac, sizeof(mac_addr));
            brcm_log("Applied cur_etheraddr override %pM\n", desired_mac);
        }
    }

    /* retreive mac address */
    err = brcmf_fil_iovar_data_get(0, "cur_etheraddr", mac_addr,
                       sizeof(mac_addr));
    if (err < 0) {
        brcm_log("Retrieving cur_etheraddr failed, %d\n", err);
        goto done;
    }
    if (brcmf_fw_get_macaddr(desired_mac) &&
        memcmp(mac_addr, desired_mac, sizeof(mac_addr)) != 0) {
        brcm_log("cur_etheraddr mismatch: want %pM got %pM\n",
                desired_mac, mac_addr);
    } else {
        brcm_log("cur_etheraddr active %pM\n", mac_addr);
    }

    err = brcmf_fil_cmd_data_get(0, BRCMF_C_GET_REVINFO,
                     &revinfo, sizeof(revinfo));
    if (err < 0) {
        brcm_log("retrieving revision info failed, %d\n", err);
        strlcpy(ri.chipname, "UNKNOWN", sizeof(ri.chipname));
    } else {
        ri.vendorid = le32_to_cpu(revinfo.vendorid);
        ri.deviceid = le32_to_cpu(revinfo.deviceid);
        ri.radiorev = le32_to_cpu(revinfo.radiorev);
        ri.corerev = le32_to_cpu(revinfo.corerev);
        ri.boardid = le32_to_cpu(revinfo.boardid);
        ri.boardvendor = le32_to_cpu(revinfo.boardvendor);
        ri.boardrev = le32_to_cpu(revinfo.boardrev);
        ri.driverrev = le32_to_cpu(revinfo.driverrev);
        ri.ucoderev = le32_to_cpu(revinfo.ucoderev);
        ri.bus = le32_to_cpu(revinfo.bus);
        ri.phytype = le32_to_cpu(revinfo.phytype);
        ri.phyrev = le32_to_cpu(revinfo.phyrev);
        ri.anarev = le32_to_cpu(revinfo.anarev);
        ri.chippkg = le32_to_cpu(revinfo.chippkg);
        ri.nvramrev = le32_to_cpu(revinfo.nvramrev);

        /* use revinfo if not known yet */
        if (!chip) {
            chip = le32_to_cpu(revinfo.chipnum);
            chiprev = le32_to_cpu(revinfo.chiprev);
        }
    }
    ri.result = err;

    if (chip)
        brcmf_chip_name(chip, chiprev,
                ri.chipname, sizeof(ri.chipname));

    /* Do any CLM downloading */
    err = brcmf_c_process_clm_blob(0);
    if (err < 0) {
        brcm_log("download CLM blob file failed, %d\n", err);
        goto done;
    }
    err = brcmf_c_process_txcap_blob(0);
    if (err < 0) {
        brcm_log("download TxCap blob file failed, %d\n", err);
        goto done;
    }

    /* query for 'ver' to get version info from firmware */
    memset(buf, 0, sizeof(buf));
    err = brcmf_fil_iovar_data_get(0, "ver", buf, sizeof(buf));
    if (err < 0) {
        brcm_log("Retrieving version information failed, %d\n", err);
        goto done;
    }
    char* ptr = (char *)buf;
    strsep(&ptr, "\n");

    /*
     * "bus:txglom" is named from the device's perspective: it controls
     * glomming of device->host SDPCM transfers, i.e. our RX path. This
     * driver has no superframe/glom-descriptor RX support, so a glommed
     * transfer either shows up as a valid header with len > MAX_RX_DATASZ
     * ("HW header length too long" + NAK/rtx churn) or, when small
     * enough, as an unparseable frame that is silently dropped. Force
     * the firmware to send frames one at a time. Not every firmware
     * implements the iovar; treat rejection as non-fatal.
     */
    /* bus:txglom is an SDIO transport iovar; PCIe msgbuf has no such var. */

    /* set mpc */
    err = brcmf_fil_iovar_int_set(0, "mpc", 1);
    if (err) {
        brcm_log("failed setting mpc\n");
        goto done;
    }

    /* Restore the broader legacy event mask that previously delivered scan
     * progress on this firmware, then force on the events the current state
     * machine still consumes explicitly.
     */
    /* BCM4388 PCIe firmware exposes only the 28-byte event_msgs_ext form. */
    {
        uint8_t evmsg[4 + 28];
        uint8_t* eventmask = evmsg + 4;
        memset(evmsg, 0, sizeof(evmsg));
        evmsg[0] = 1;      /* ver */
        evmsg[1] = 3;      /* SET_MASK */
        evmsg[2] = 28;     /* len */
        evmsg[3] = 28;     /* maxgetsize */
        memcpy(eventmask, brcmf_eventmask_legacy,
                BRCMF_EVENTING_MASK_LEN < 28 ? BRCMF_EVENTING_MASK_LEN : 28);
        brcmf_eventmask_set((int8_t*)eventmask, BRCMF_E_SET_SSID);
        brcmf_eventmask_set((int8_t*)eventmask, BRCMF_E_AUTH);
        brcmf_eventmask_set((int8_t*)eventmask, BRCMF_E_ASSOC);
        brcmf_eventmask_set((int8_t*)eventmask, BRCMF_E_DEAUTH);
        brcmf_eventmask_set((int8_t*)eventmask, BRCMF_E_DEAUTH_IND);
        brcmf_eventmask_set((int8_t*)eventmask, BRCMF_E_DISASSOC);
        brcmf_eventmask_set((int8_t*)eventmask, BRCMF_E_DISASSOC_IND);
        brcmf_eventmask_set((int8_t*)eventmask, BRCMF_E_LINK);
        brcmf_eventmask_set((int8_t*)eventmask, BRCMF_E_ROAM);
        brcmf_eventmask_set((int8_t*)eventmask, BRCMF_E_TXFAIL);
        brcmf_eventmask_set((int8_t*)eventmask, BRCMF_E_SCAN_COMPLETE);
        brcmf_eventmask_set((int8_t*)eventmask, BRCMF_E_ESCAN_RESULT);
        err = brcmf_fil_iovar_data_set(0, "event_msgs_ext", evmsg, sizeof(evmsg));
        if (err) {
            brcm_log("Set event_msgs_ext error (%d)\n", err);
            goto done;
        }
    }

    /* Setup default scan unassoc time */
    err = brcmf_fil_cmd_int_set(0, BRCMF_C_SET_SCAN_UNASSOC_TIME, 40);
    if (err) {
        brcm_log("BRCMF_C_SET_SCAN_UNASSOC_TIME error (%d)\n",
             err);
        goto done;
    }

    /*
     * BCM43430/CYW43439-class firmwares used on Pi Zero-class boards reject
     * bw_cap during early bring-up on both 43436s and 43436 image paths.
     * Keep the link setup on the firmware defaults and avoid the noisy
     * SET_VAR(-29) / bw_cap(-97) sequence.
     */
    if (chip == BRCM_CC_43430_CHIP_ID || chip == CY_CC_43439_CHIP_ID) {
        brcm_log("skip bw_cap for BCM%x/%d firmware family\n", chip, chiprev);
    } else {
        struct brcmf_fil_bwcap_le band_bwcap;

        band_bwcap.band = WLC_BAND_2G;
        band_bwcap.bw_cap = WLC_BW_CAP_40MHZ;
        err = brcmf_fil_iovar_data_set(0, "bw_cap", &band_bwcap, sizeof(band_bwcap));
        if (err < 0)
            brcm_log("set bw_cap error %d\n", err);
    }

    /* Keep bring-up on the minimal STA feature set first. Optional
     * txbf/tdls knobs can be added back after scan/connect is stable.
     */
    //set contry code to CN
    uint8_t ccreq[12] = {0x43, 0x4e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x43, 0x4e, 0x00, 0x00};
    err = brcmf_fil_iovar_data_set(0, "country", &ccreq, sizeof(ccreq));
    if (err) {
        brcm_log("Firmware rejected country setting\n");
        return err;
    }

    err = brcmf_fil_iovar_int_set(0, "bcn_timeout", 4);
    if (err) {
        brcm_log("bcn_timeout error (%d)\n", err);
    }

    err =  brcmf_fil_iovar_int_set(0, "roam_off", 1);
    if (err) {
        brcm_log("set roam error (%d)\n", err);
    }

    /*
     * Interactive traffic is very sensitive to firmware STA power save
     * latency on BCM43430/43439-class parts. Keep PM disabled here so SSH
     * stalls correlate with the SDIO path rather than sleep/wake behavior.
     */
    brcmf_fil_cmd_int_set(0, BRCMF_C_SET_PM, 0);

    err = brcmf_fil_iovar_int_set(0, "pm2_sleep_ret", 2000);
    if (err){
        brcm_log("Unable to set pm timeout, (%d)\n", err);
    }

    /* Keep preinit in plain STA mode for now. Extra AP/P2P interfaces add
     * IF events and are not needed for scan/connect bring-up.
     */

    /* Setup default scan channel time */
    err = brcmf_fil_cmd_int_set(0, BRCMF_C_SET_SCAN_CHANNEL_TIME,
                    40);
    if (err) {
        brcm_log("BRCMF_C_SET_SCAN_CHANNEL_TIME error (%d)\n",
             err);
        goto done;
    }

    /* Bring device up and keep this step visible in logs; this is a required
     * real bring-up step and must not be silently skipped during debugging.
     */
    err = brcmf_fil_cmd_int_set(0, BRCMF_C_UP, 1);
    if (err < 0) {
        brcm_log("BRCMF_C_UP error %d\n", err);
        goto done;
    }

done:
    return err;
}

static void brcmf_escan_prep(struct brcmf_scan_params_v2_le *params_le)
{
    memset(params_le, 0, BRCMF_SCAN_PARAMS_V2_FIXED_SIZE);
    params_le->version = cpu_to_le16(BRCMF_SCAN_PARAMS_VERSION_V3);
    params_le->length = cpu_to_le16(BRCMF_SCAN_PARAMS_V2_FIXED_SIZE);
    memset(params_le->bssid, 0xff, 6);
    params_le->bss_type = DOT11_BSSTYPE_ANY;
    params_le->scan_type = cpu_to_le32(BRCMF_SCANTYPE_ACTIVE);
    params_le->nprobes = cpu_to_le32(1);
    params_le->active_time = cpu_to_le32(60);
    params_le->passive_time = cpu_to_le32(60);
    params_le->home_time = cpu_to_le32(60);
    memset(&params_le->ssid_le, 0, sizeof(params_le->ssid_le));
    params_le->channel_num = cpu_to_le32(0);
}

struct brcmf_escan_req_fixed {
    __le32 version;
    __le16 action;
    __le16 sync_id;
    uint8_t params_buf[BRCMF_SCAN_PARAMS_V2_FIXED_SIZE];
};

int scan(void)
{
    int32_t params_size = sizeof(struct brcmf_escan_req_fixed);
    struct brcmf_escan_req_fixed req;
    struct brcmf_scan_params_v2_le params_tmp;
    int32_t err;
    memset(&req, 0, sizeof(req));
    memset(&params_tmp, 0, sizeof(params_tmp));
    brcmf_escan_prep(&params_tmp);
    memcpy(req.params_buf, &params_tmp, BRCMF_SCAN_PARAMS_V2_FIXED_SIZE);
    req.version = cpu_to_le32(BRCMF_ESCAN_REQ_VERSION_V3);
    req.action = cpu_to_le16(WL_ESCAN_ACTION_START);
    req.sync_id = cpu_to_le16(BRCMF_ESCAN_SYNC_ID);

    err = brcmf_fil_iovar_data_set(0, "escan", &req, params_size);
    if (err) {
        if (err == -EBUSY)
            brcm_log("system busy : escan canceled\n");
        else
            brcm_log("error (%d)\n", err);
    }
    return err;
}

/*
 * Abort an in-flight escan. The firmware defers a join started while a
 * scan is running until the (multi-second) channel sweep finishes, so a
 * connect issued on top of the periodic background scan sat in
 * "connecting" for the scan's remaining duration. Abort first; the error
 * is ignored because "no scan running" also reports one.
 */
static void brcmf_escan_abort(void)
{
    struct {
        uint32_t version;
        uint16_t action;
        uint16_t sync_id;
        struct brcmf_scan_params_v2_le params;
        uint8_t chan[2];
    } __attribute__((packed)) req;

    memset(&req, 0, sizeof(req));
    req.version = cpu_to_le32(BRCMF_ESCAN_REQ_VERSION_V3);
    req.action = cpu_to_le16(WL_ESCAN_ACTION_ABORT);
    req.sync_id = cpu_to_le16(BRCMF_ESCAN_SYNC_ID);
    req.params.version = cpu_to_le16(BRCMF_SCAN_PARAMS_VERSION_V3);
    req.params.length = cpu_to_le16(BRCMF_SCAN_PARAMS_V2_FIXED_SIZE + 2);
    req.params.channel_num = cpu_to_le32(1);
    req.chan[0] = 0xff;
    req.chan[1] = 0xff;
    brcmf_fil_iovar_data_set(0, "escan", &req, sizeof(req) - 0);
}

void get_ethaddr(char* mac){
    memcpy(mac, mac_addr, 6);
}

int brcm_mac_ready(void)
{
    static const uint8_t zero_mac[6] = {0};
    return memcmp(mac_addr, zero_mac, sizeof(zero_mac)) != 0;
}


int connect(const char*ssid, const char* pmk)
{
    int32_t err = 0;
    if(strlen(pmk) < 64){
        brcm_log("Wrong PMK lens\n");
        return -1;
    }

    /* A background escan in flight would make the firmware queue the join
     * until the channel sweep ends; abort it so the join starts now. */
    brcmf_escan_abort();

    /*
     * Reconnect path: the firmware may still hold the previous association
     * (link drop is reported via event, not torn down locally). Joining on
     * top of that stale state makes the STA emit class 2/3 frames the AP
     * no longer accepts, which answers with deauth reason 6 in a loop.
     * Always drop the old association before reprogramming the join.
     */
    brcmf_fil_cmd_data_set(0, BRCMF_C_DISASSOC, NULL, 0);

    /* Advertise a plain WPA2-PSK/AES RSN profile. Some APs reject the
     * previous PMF-capable IE during reassociation and answer with repeated
     * disassoc/link-down events before the join ever completes. */
    const char ie[22] = {0x30, 0x14, 0x01, 0x00, 0x00, 0x0f, 0xac, 0x04,
                         0x01, 0x00, 0x00, 0x0f, 0xac, 0x04, 0x01, 0x00,
                         0x00, 0x0f, 0xac, 0x02, 0x00, 0x00};

    err = brcmf_fil_iovar_data_set(0, "wpaie", ie, sizeof(ie));
    if (err) {
        brcm_log("wpaie set failed err=%d\n", err);
        return err;
    }

    err = brcmf_fil_iovar_int_set(0, "wpa_auth", WPA2_AUTH_UNSPECIFIED|WPA2_AUTH_PSK);
    if (err) {
        brcm_log("clear wpa_auth failed (%d)\n", err);
        return err;
    }

    err = brcmf_fil_iovar_int_set(0, "auth", 0);
    if (err) {
        brcm_log("set auth failed (%d)\n", err);
        return err;
    }

    err = brcmf_fil_cmd_int_set(0, BRCMF_C_SET_INFRA, 1);
    if (err) {
        brcm_log("set infra failed (%d)\n", err);
        return err;
    }

    err = brcmf_fil_iovar_int_set(0, "wsec", AES_ENABLED);
    if (err) {
        brcm_log("error (%d)\n", err);
        return err;
    }

    err = brcmf_fil_iovar_int_set(0, "wpa_auth", 0);
    if (err) {
        brcm_log("clear wpa_auth failed (%d)\n", err);
        return err;
    }

    err = brcmf_fil_iovar_int_set(0, "mfp", BRCMF_MFP_NONE);
    if (err) {
        brcm_log("set mfp=none failed (%d), continue\n", err);
    }

    err = brcmf_fil_iovar_int_set(0, "wpa_auth", WPA2_AUTH_PSK);
    if (err) {
        brcm_log("set wpa_auth failed (%d)\n", err);
        return err;
    }

    /* enable firmware supplicant for this interface */
    err = brcmf_fil_iovar_int_set(0, "sup_wpa", 1);
    if (err < 0) {
        slog("failed to enable fw supplicant\n");
        goto done;
    }

    struct brcmf_wsec_pmk_le pmk_le = {0};

    /* pass pmk */
    pmk_le.key_len = cpu_to_le16(32);
    pmk_le.flags = cpu_to_le16(0);
    to_hex(pmk, pmk_le.key, 32);

     /* store psk in firmware */
    err = brcmf_fil_cmd_data_set(0, BRCMF_C_SET_WSEC_PMK, &pmk_le, sizeof(pmk_le));
    if (err < 0){
        brcm_log("failed to change PSK in firmware\n");
        goto done;
    }


    err = brcmf_join(0, ssid);
    if (err < 0){
        brcm_log("failed to join SSID:%s\n", ssid);
        goto done;
    }
done:
    return err;
}
