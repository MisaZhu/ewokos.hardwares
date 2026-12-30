/*
 * Apple M4 BCM4388 wland vdevice (/dev/wl0).
 *
 * Matches the Raspberry Pi 5 / 8gen3 user interface: netd talks to us as a
 * char device with batched [u16 len][frame] writes, xwifi uses dev.cmd
 * help/log/state/scan/list/connect, and profiles live in
 * /etc/wlan/network.json.
 */
#include <ewoksys/vdevice.h>
#include <ewoksys/vfsc.h>
#include <ewoksys/kernel_tic.h>
#include <tinyjson/tinyjson.h>

#include <pthread.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "types.h"
#include "m4_wifi.h"
#include "utils/log.h"
#include "utils/config.h"
#include "utils/utils.h"
#include "utils/pbkdf2.h"

#define WLAN_CMD_NONE    0
#define WLAN_CMD_SCAN    1
#define WLAN_CMD_CONNECT 2

static pthread_mutex_t cmd_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_t worker_tid;
static int init_error;
static int brought_up;
static int pending_cmd;
static char cmd_ssid[33];
static char cmd_pass[65];
static char cur_ssid[33];
static int auto_started;
static uint32_t next_auto_ms;

static const char* state_name(void) {
    if (init_error)
        return "idle";
    switch (m4_wifi_link_state()) {
    case 1: return "scanning";
    case 2: return "connecting";
    case 3: return "connected";
    default: return "idle";
    }
}

static void fmt_mac(const uint8_t* m, char* out, int out_len) {
    snprintf(out, out_len, "%02x:%02x:%02x:%02x:%02x:%02x",
             m[0], m[1], m[2], m[3], m[4], m[5]);
}

static int ap_in_scan(const char* ssid) {
    int n = m4_wifi_ap_count();
    for (int i = 0; i < n; i++) {
        const struct m4_ap_info* ap = m4_wifi_ap_get(i);
        if (ap && strcmp(ap->ssid, ssid) == 0)
            return 1;
    }
    return 0;
}

static int do_scan(void) {
    m4_wifi_scan_clear();
    int ret = m4_wifi_scan_start();
    if (ret)
        return ret;
    int waited = 0;
    while (waited < 15000) {
        m4_wifi_poll();
        if (m4_wifi_scan_done())
            break;
        usleep(10000);
        waited += 10;
    }
    if (!m4_wifi_scan_done()) {
        brcm_log("wland: scan timeout ap=%d\n", m4_wifi_ap_count());
        return -2;
    }
    brcm_log("wland: scan done, %d APs\n", m4_wifi_ap_count());
    return 0;
}

static int pass_is_pmk(const char* s) {
    if (!s || strlen(s) != 64)
        return 0;
    for (int i = 0; i < 64; i++) {
        char c = s[i];
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') ||
              (c >= 'A' && c <= 'F')))
            return 0;
    }
    return 1;
}

static int do_connect(const char* ssid, const char* cred) {
    if (!ssid || !cred)
        return -1;
    if (pass_is_pmk(cred)) {
        snprintf(cur_ssid, sizeof(cur_ssid), "%s", ssid);
        return m4_wifi_connect(ssid, cred);
    }
    if (strlen(cred) < 8 || strlen(cred) > 63)
        return -1;
    unsigned char pmk[32];
    char pmk_hex[65];
    PKCS5_PBKDF2_HMAC((const unsigned char*)cred, strlen(cred),
            (const unsigned char*)ssid, strlen(ssid), 4096, 32, pmk);
    to_str(pmk_hex, pmk, 32);
    snprintf(cur_ssid, sizeof(cur_ssid), "%s", ssid);
    brcm_log("wland: joining %s\n", ssid);
    int ret = m4_wifi_connect(ssid, pmk_hex);
    brcm_log("wland: join %s ret=%d reason=%s\n", ssid, ret,
            m4_wifi_state_reason());
    if (ret != 0)
        cur_ssid[0] = 0;
    return ret;
}

static void auto_connect_step(void) {
    if (init_error)
        return;
    int st = m4_wifi_link_state();
    if (st == 3 || st == 2)
        return;
    uint32_t now = kernel_tic_ms(0);
    if ((int32_t)(now - next_auto_ms) < 0)
        return;
    next_auto_ms = now + 10000;
    if (config_get_ssid(0) == NULL)
        return;
    if (do_scan())
        return;
    for (int idx = 0; ; idx++) {
        const char* ssid = config_get_ssid(idx);
        if (!ssid)
            break;
        const char* cred = config_get_pmk(idx);
        if (!cred)
            cred = config_get_passwd(idx);
        if (!cred)
            continue;
        brcm_log("wland: auto-connect %s\n", ssid);
        if (do_connect(ssid, cred) == 0) {
            config_save_network(ssid, cred);
            return;
        }
    }
}

static void run_pending_cmd(void) {
    int cmd;
    char ssid[33], pass[65];
    pthread_mutex_lock(&cmd_mutex);
    cmd = pending_cmd;
    pending_cmd = WLAN_CMD_NONE;
    memcpy(ssid, cmd_ssid, sizeof(ssid));
    memcpy(pass, cmd_pass, sizeof(pass));
    pthread_mutex_unlock(&cmd_mutex);
    if (cmd == WLAN_CMD_SCAN) {
        if (m4_wifi_link_state() != 3)
            do_scan();
        return;
    }
    if (cmd == WLAN_CMD_CONNECT) {
        if (!ssid[0] || !pass[0])
            return;
        if (do_connect(ssid, pass) == 0)
            config_save_network(ssid, pass);
        next_auto_ms = kernel_tic_ms(0) + 10000;
    }
}

static void* wlan_worker(void* p) {
    (void)p;
    brcm_log("wland: worker running\n");
    next_auto_ms = kernel_tic_ms(0);
    while (1) {
        m4_wifi_poll();
        run_pending_cmd();
        auto_connect_step();
        usleep(2000);
    }
    return NULL;
}

static int net_read(vdevice_t* dev, int fd, int from_pid, fsinfo_t* node,
        void* buf, int size, off_t offset, void* p) {
    (void)dev; (void)fd; (void)from_pid; (void)node; (void)offset; (void)p;
    int len = m4_wifi_rx_pop(buf, size);
    return len > 0 ? len : VFS_ERR_RETRY;
}

static int net_write(vdevice_t* dev, int fd, int from_pid, fsinfo_t* node,
        const void* buf, int size, off_t offset, void* p) {
    (void)dev; (void)fd; (void)from_pid; (void)node; (void)offset; (void)p;
    if (m4_wifi_link_state() != 3)
        return VFS_ERR_RETRY;
    const uint8_t* in = (const uint8_t*)buf;
    int off = 0;
    while (off + 2 <= size) {
        int flen = in[off] | (in[off + 1] << 8);
        if (flen <= 0 || off + 2 + flen > size)
            break;
        if (!m4_wifi_tx_writable())
            break;
        if (m4_wifi_tx_enqueue(in + off + 2, flen) <= 0)
            break;
        off += 2 + flen;
    }
    return off > 0 ? off : VFS_ERR_RETRY;
}

static int net_dcntl(vdevice_t* dev, int from_pid, int cmd, proto_t* in,
        proto_t* ret, void* p) {
    (void)dev; (void)from_pid; (void)in; (void)p;
    if (cmd == 0) {
        if (!m4_wifi_mac_ready())
            return VFS_ERR_RETRY;
        uint8_t mac[6];
        m4_wifi_get_mac(mac);
        PF->add(ret, mac, 6);
    } else if (cmd == 1) {
        PF->addi(ret, m4_wifi_rx_pending());
    } else if (cmd == 2) {
        PF->addi(ret, m4_wifi_link_state());
    }
    return 0;
}

static uint32_t net_check_poll_events(vdevice_t* dev, int fd, int from_pid,
        fsinfo_t* node, void* p) {
    (void)dev; (void)fd; (void)from_pid; (void)node; (void)p;
    uint32_t events = 0;
    if (m4_wifi_rx_pending() > 0)
        events |= VFS_EVT_RD;
    if (m4_wifi_tx_writable())
        events |= VFS_EVT_WR;
    return events;
}

static char* state_json(void) {
    json_var_t* obj = json_var_new_obj(NULL, NULL);
    if (!obj)
        return NULL;
    char mac[18] = "", bssid[18] = "", auth[24] = "", cipher[16] = "";
    char ssid[33];
    int channel = 0, rssi = 0;
    pthread_mutex_lock(&cmd_mutex);
    memcpy(ssid, cur_ssid, sizeof(ssid));
    pthread_mutex_unlock(&cmd_mutex);
    uint8_t m[6];
    m4_wifi_get_mac(m);
    if (m4_wifi_mac_ready())
        fmt_mac(m, mac, sizeof(mac));
    for (int i = 0; i < m4_wifi_ap_count(); i++) {
        const struct m4_ap_info* ap = m4_wifi_ap_get(i);
        if (ap && ssid[0] && strcmp(ap->ssid, ssid) == 0) {
            fmt_mac(ap->bssid, bssid, sizeof(bssid));
            snprintf(auth, sizeof(auth), "%s", ap->auth);
            snprintf(cipher, sizeof(cipher), "%s", ap->cipher);
            channel = ap->channel;
            rssi = ap->rssi;
            break;
        }
    }
    uint32_t ev = 0, st = 0, rs = 0;
    m4_wifi_last_event(&ev, &st, &rs);
    json_var_add(obj, "state", json_var_new_str(state_name()));
    json_var_add(obj, "ok", json_var_new_bool(init_error == 0));
    json_var_add(obj, "error", json_var_new_int(init_error ? init_error : m4_wifi_last_error()));
    json_var_add(obj, "ssid", json_var_new_str(ssid));
    json_var_add(obj, "mac", json_var_new_str(mac));
    json_var_add(obj, "mac_ready", json_var_new_bool(mac[0] != 0));
    json_var_add(obj, "bssid", json_var_new_str(bssid));
    json_var_add(obj, "rssi", json_var_new_int(rssi));
    json_var_add(obj, "channel", json_var_new_int(channel));
    json_var_add(obj, "auth", json_var_new_str(auth));
    json_var_add(obj, "cipher", json_var_new_str(cipher));
    json_var_add(obj, "ip", json_var_new_str(""));
    json_var_add(obj, "ip_ready", json_var_new_bool(false));
    json_var_add(obj, "scan_ready", json_var_new_bool(m4_wifi_ap_count() > 0));
    json_var_add(obj, "reason", json_var_new_str(m4_wifi_state_reason()));
    json_var_add(obj, "event_type", json_var_new_int((int)ev));
    json_var_add(obj, "event_status", json_var_new_int((int)st));
    json_var_add(obj, "event_reason", json_var_new_int((int)rs));
    char* ret = json_var_to_cstr(obj);
    json_var_unref(obj);
    return ret;
}

static char* list_json(void) {
    json_var_t* arr = json_var_new_array();
    if (!arr)
        return NULL;
    char ssid[33];
    pthread_mutex_lock(&cmd_mutex);
    memcpy(ssid, cur_ssid, sizeof(ssid));
    pthread_mutex_unlock(&cmd_mutex);
    for (int i = 0; i < m4_wifi_ap_count(); i++) {
        const struct m4_ap_info* ap = m4_wifi_ap_get(i);
        if (!ap)
            continue;
        char bssid[18];
        fmt_mac(ap->bssid, bssid, sizeof(bssid));
        json_var_t* item = json_var_new_obj(NULL, NULL);
        json_var_add(item, "id", json_var_new_int(i));
        json_var_add(item, "ssid", json_var_new_str(ap->ssid));
        json_var_add(item, "selected",
                json_var_new_bool(ssid[0] && strcmp(ap->ssid, ssid) == 0));
        json_var_add(item, "bssid", json_var_new_str(bssid));
        json_var_add(item, "rssi", json_var_new_int(ap->rssi));
        json_var_add(item, "channel", json_var_new_int(ap->channel));
        json_var_add(item, "type", json_var_new_str(ap->type));
        json_var_add(item, "auth", json_var_new_str(ap->auth));
        json_var_add(item, "cipher", json_var_new_str(ap->cipher));
        json_var_array_add(arr, item);
    }
    char* ret = json_var_to_cstr(arr);
    json_var_unref(arr);
    return ret;
}

static char* enqueue_cmd(int cmd, const char* ssid, const char* pass) {
    char* ret = (char*)malloc(128);
    if (!ret)
        return NULL;
    pthread_mutex_lock(&cmd_mutex);
    if (pending_cmd != WLAN_CMD_NONE) {
        pthread_mutex_unlock(&cmd_mutex);
        snprintf(ret, 128, "busy: command in flight");
        return ret;
    }
    if (ssid)
        snprintf(cmd_ssid, sizeof(cmd_ssid), "%s", ssid);
    if (pass)
        snprintf(cmd_pass, sizeof(cmd_pass), "%s", pass);
    pending_cmd = cmd;
    pthread_mutex_unlock(&cmd_mutex);
    snprintf(ret, 128, cmd == WLAN_CMD_SCAN ? "scan started"
                                            : "connect started: %s",
             ssid ? ssid : "");
    return ret;
}

static char* net_dev_cmd(vdevice_t* dev, int from_pid, int argc, char** argv,
        void* p) {
    (void)dev; (void)from_pid; (void)p;
    char* ret;
    if (argc <= 0 || !argv || !argv[0])
        return NULL;
    if (!strcmp(argv[0], "help")) {
        ret = (char*)malloc(384);
        if (ret)
            snprintf(ret, 384,
                    "help: show commands\n"
                    "log: show driver log\n"
                    "state: show current wlan state in json\n"
                    "scan: trigger wifi scan\n"
                    "list: show cached scan results in json\n"
                    "connect <ssid> <passwd>: connect wifi with password\n");
        return ret;
    }
    if (!strcmp(argv[0], "log"))
        return brcm_get_log();
    if (!strcmp(argv[0], "state"))
        return state_json();
    if (!strcmp(argv[0], "scan")) {
        if (init_error) {
            ret = (char*)malloc(64);
            if (ret)
                snprintf(ret, 64, "init failed: %d", init_error);
            return ret;
        }
        return enqueue_cmd(WLAN_CMD_SCAN, NULL, NULL);
    }
    if (!strcmp(argv[0], "list"))
        return list_json();
    if (!strcmp(argv[0], "connect")) {
        if (argc < 3 || !argv[1] || !argv[2]) {
            ret = (char*)malloc(128);
            if (ret)
                snprintf(ret, 128, "usage: connect <ssid> <passwd>");
            return ret;
        }
        return enqueue_cmd(WLAN_CMD_CONNECT, argv[1], argv[2]);
    }
    ret = (char*)malloc(96);
    if (ret)
        snprintf(ret, 96, "unknown command: %s\ntry: help", argv[0]);
    return ret;
}

static int wlan_bringup(void) {
    if (brought_up)
        return 0;
    if (init_error)
        return init_error;
    pthread_mutex_init(&cmd_mutex, NULL);
    int ret = m4_wifi_init();
    if (ret != 0) {
        init_error = ret;
        brcm_log("wland: init failed %d\n", ret);
        return ret;
    }
    brought_up = 1;
    return 0;
}

static int net_mounted(vdevice_t* dev, ewokos_addr_t node, void* p) {
    (void)dev; (void)node; (void)p;
    if (wlan_bringup() != 0)
        return -1;
    config_init(NULL);
    pending_cmd = WLAN_CMD_NONE;
    if (pthread_create(&worker_tid, NULL, wlan_worker, NULL) != 0) {
        init_error = -1;
        return -1;
    }
    brcm_log("wland: started\n");
    return 0;
}

int main(int argc, char** argv) {
    vdevice_t dev;
    log_init();
    /* Hardware bring-up must finish before the IPC service goes ready;
     * otherwise ipcserv launches every later init.rd daemon concurrently. */
    (void)wlan_bringup();
    memset(&dev, 0, sizeof(dev));
    strcpy(dev.desc, "wlan");
    const char* mnt_point = argc > 1 ? argv[1] : "/dev/wl0";
    dev.mounted = net_mounted;
    dev.read = net_read;
    dev.write = net_write;
    dev.dev_cntl = net_dcntl;
    dev.check_poll_events = net_check_poll_events;
    dev.cmd = net_dev_cmd;
    device_run(&dev, mnt_point, FS_TYPE_CHAR, 0666, false);
    return 0;
}
